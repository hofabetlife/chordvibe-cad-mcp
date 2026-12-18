import { useCallback, useEffect, useRef, useState } from 'react';
import {
  CadPart,
  DestructionCache,
  DestructionFieldMode,
  DestructionSimConfig,
  FeaSimulationResult,
  FeaSurfaceMeshData,
  KinematicJoint,
  MaterialSpec,
  McpToolExecution,
  MeshGeometryData,
  QualityPreset,
  RenderMode,
} from '../types/cad';
import type { RustBridgeBundle } from '../types/ui_contracts';
import {
  buildLivePartGeometrySignature,
  buildLivePartStlCacheKey,
  EMPTY_SCENE_PRESET_ID,
  mapLiveToolsToMcpHistory,
  mapRustDagNodesToWebStudio,
  mapRustFeaSummaryToWebStudio,
  mapRustJointsToWebStudio,
  mapRustMaterialToWebStudio,
  markBakedLiveSyncMesh,
  MCP_LIVE_PRESET_ID,
  shouldAutoFitCamera,
  shouldAutoSimulateLiveSnapshot,
  upsertMaterialsList,
  type LiveFeaAnnotationJson,
  type LivePartFeaField,
  type LivePhysicsSimulation,
  type LiveSceneSnapshot,
  type LiveSyncApiResponse,
} from '../cad/live_sync_adapter';
import {
  applyLivePhysicsPoseToParts,
  hasPlayablePhysicsSimulation,
} from '../cad/live_physics_playback';
import {
  convertRustCoupledSimToDestructionCache,
  type RustCoupledSimBakeSummaryJson,
  type RustCoupledSimFrameJson,
} from '../cad/field_colormaps';
import { getMaterialById } from '../cad/materials';
import { DEFAULT_DESTRUCTION_CONFIG } from '../cad/destruction_ui_config';
import {
  createEmptyMeshGeometry,
  parseStlBuffer,
  rescaleMeshForDensity,
} from '../cad/mesh_metrics';
import {
  liveProgressToSolveStatus,
  type LiveCoupledProgressPayload,
  type LiveFemSolveStatus,
} from '../cad/coupled_sim_stream';
import {
  fetchInitialLiveSyncBootstrap,
  fetchRustPartMeshBinary,
  NativeBridgeStatus,
  probeWindowsMcpServer,
} from '../cad/native_bridge';
import {
  fetchStudioSessionFromServer,
  loadStudioSessionFromStorage,
  pickFreshestStudioSession,
  type StudioWorkspaceSession,
} from '../cad/project_persistence';
import type { RustAccuracyLevel } from '../cad/rust_scene_sync';

export interface UseLiveSyncOptions {
  bridgeStatus: NativeBridgeStatus;
  setBridgeStatus: React.Dispatch<React.SetStateAction<NativeBridgeStatus>>;
  quality: QualityPreset;
  activePresetRef: React.MutableRefObject<string>;
  partsRef: React.MutableRefObject<CadPart[]>;
  selectedPartIdRef: React.MutableRefObject<string>;
  materialsRef: React.MutableRefObject<MaterialSpec[]>;
  qualityRef: React.MutableRefObject<QualityPreset>;
  renderModeRef: React.MutableRefObject<RenderMode>;
  followLiveFrameRef: React.MutableRefObject<boolean>;
  liveFemStatusRef: React.MutableRefObject<LiveFemSolveStatus | null>;
  rustAccuracyLevel: RustAccuracyLevel;
  setRustAccuracyLevel: React.Dispatch<React.SetStateAction<RustAccuracyLevel>>;
  setNativeBakeError: React.Dispatch<React.SetStateAction<string | null>>;
  setActivePreset: React.Dispatch<React.SetStateAction<string>>;
  setRenderMode: React.Dispatch<React.SetStateAction<RenderMode>>;
  setIsSimulatingPhysics: React.Dispatch<React.SetStateAction<boolean>>;
  setParts: React.Dispatch<React.SetStateAction<CadPart[]>>;
  setSelectedPartId: React.Dispatch<React.SetStateAction<string>>;
  setJoints: React.Dispatch<React.SetStateAction<KinematicJoint[]>>;
  setMaterials: React.Dispatch<React.SetStateAction<MaterialSpec[]>>;
  setFeaResult: React.Dispatch<React.SetStateAction<FeaSimulationResult | null>>;
  setMcpHistory: React.Dispatch<React.SetStateAction<McpToolExecution[]>>;
  setFitTrigger: React.Dispatch<React.SetStateAction<number>>;
  setDestructionConfig: React.Dispatch<React.SetStateAction<DestructionSimConfig>>;
  setDestructionCache: React.Dispatch<React.SetStateAction<DestructionCache | null>>;
  setDestructionFrame: React.Dispatch<React.SetStateAction<number>>;
  setIsPlayingDestruction: React.Dispatch<React.SetStateAction<boolean>>;
  setIsDestructionCacheStale: React.Dispatch<React.SetStateAction<boolean>>;
  setDestructionFieldMode: React.Dispatch<React.SetStateAction<DestructionFieldMode>>;
  setLiveFemStatus: React.Dispatch<React.SetStateAction<LiveFemSolveStatus | null>>;
  setBakeProgressPct: React.Dispatch<React.SetStateAction<number>>;
  setBakeStageLabel: React.Dispatch<React.SetStateAction<string>>;
  setFollowLiveFrame: React.Dispatch<React.SetStateAction<boolean>>;
  loadScenePreset: (
    presetId: string,
    q?: QualityPreset,
    keepRenderMode?: RenderMode
  ) => void;
  onClearScene?: () => Promise<void> | void;
  onRestoreSessionMeta?: (session: StudioWorkspaceSession) => void;
  showToast: (text: string, type?: 'success' | 'error') => void;
}

/**
 * Manages cross-process Live MCP Sync (SSE + startup bootstrap), Rust server probing/connection,
 * STL/coupled-sim hydration, and preset switching coordination.
 */
export function useLiveSync({
  bridgeStatus,
  setBridgeStatus,
  quality,
  activePresetRef,
  partsRef,
  selectedPartIdRef,
  materialsRef,
  qualityRef: _qualityRef,
  renderModeRef,
  followLiveFrameRef,
  liveFemStatusRef,
  rustAccuracyLevel,
  setRustAccuracyLevel,
  setNativeBakeError,
  setActivePreset,
  setRenderMode,
  setIsSimulatingPhysics,
  setParts,
  setSelectedPartId,
  setJoints,
  setMaterials,
  setFeaResult,
  setMcpHistory,
  setFitTrigger,
  setDestructionConfig,
  setDestructionCache,
  setDestructionFrame,
  setIsPlayingDestruction,
  setIsDestructionCacheStale,
  setDestructionFieldMode,
  setLiveFemStatus,
  setBakeProgressPct,
  setBakeStageLabel,
  setFollowLiveFrame,
  loadScenePreset,
  onClearScene,
  onRestoreSessionMeta,
  showToast,
}: UseLiveSyncOptions) {
  const [isProbingRust, setIsProbingRust] = useState<boolean>(false);

  const [liveSyncEnabled, setLiveSyncEnabled] = useState<boolean>(() => {
    if (typeof window !== 'undefined') {
      const urlPreset = new URLSearchParams(window.location.search).get('preset');
      if (urlPreset && urlPreset !== MCP_LIVE_PRESET_ID) {
        return false;
      }
      const saved = loadStudioSessionFromStorage();
      if (saved && typeof saved.liveSyncEnabled === 'boolean') {
        return saved.liveSyncEnabled;
      }
    }
    return true;
  });
  const [liveSyncConnected, setLiveSyncConnected] = useState<boolean>(false);
  const [liveSnapshot, setLiveSnapshot] = useState<LiveSceneSnapshot | null>(
    null
  );
  const [livePhysicsSimulation, setLivePhysicsSimulation] =
    useState<LivePhysicsSimulation | null>(null);

  const liveStlCacheRef = useRef<Map<string, MeshGeometryData>>(new Map());
  const liveFeaCacheRef = useRef<
    Map<
      string,
      { surface: FeaSurfaceMeshData; annotations?: LiveFeaAnnotationJson[] }
    >
  >(new Map());
  const liveApplySeqRef = useRef<number>(0);
  const liveLastAppliedKeyRef = useRef<string>('');
  const liveSyncEnabledRef = useRef<boolean>(liveSyncEnabled);

  useEffect(() => {
    liveSyncEnabledRef.current = liveSyncEnabled;
  }, [liveSyncEnabled]);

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

  const applyLiveSnapshot = useCallback(
    async (
      snapshot: LiveSceneSnapshot,
      options?: {
        forceSwitch?: boolean;
        silent?: boolean;
        preservePreset?: string;
        preserveRenderMode?: boolean;
      }
    ) => {
      if (!snapshot || !Array.isArray(snapshot.parts) || snapshot.parts.length === 0) {
        return false;
      }

      const physSig = snapshot.physics_simulation
        ? `${snapshot.physics_simulation.step_count}:${snapshot.physics_simulation.duration_s}:${snapshot.physics_simulation.trajectories.length}`
        : 'nophys';
      const snapshotKey = `${snapshot.source}:${snapshot.revision}:${snapshot.timestamp_ms}:${physSig}:${snapshot.parts
        .map(
          (p) =>
            `${p.safe_id}@${p.revision}:${p.color ?? ''}:${p.triangle_count}:${buildLivePartGeometrySignature(p)}:${p.fea_file ? 'fea' : 'nofea'}:${
              p.fea
                ? `${p.fea.max_von_mises_mpa}:${p.fea.element_count}:${p.fea.is_stale}`
                : ''
            }`
        )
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
      const feaAnnotationsByPartId = new Map<string, LiveFeaAnnotationJson[]>();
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
        const geomSig = buildLivePartGeometrySignature(livePart);
        const stlCacheKey = buildLivePartStlCacheKey(
          livePart,
          snapshot.source,
          snapshot.timestamp_ms
        );

        let mesh: MeshGeometryData | null =
          liveStlCacheRef.current.get(stlCacheKey) ?? null;

        if (mesh) {
          mesh = markBakedLiveSyncMesh(rescaleMeshForDensity(mesh, matSpec.density));
        } else {
          try {
            const stlUrl = `/api/live-sync/stl/${encodeURIComponent(
              safeId
            )}?rev=${encodeURIComponent(String(livePart.revision))}&g=${encodeURIComponent(
              geomSig
            )}&t=${encodeURIComponent(String(snapshot.timestamp_ms))}`;
            const res = await fetch(stlUrl, { cache: 'no-store' });
            if (res.ok) {
              const buf = await res.arrayBuffer();
              if (buf.byteLength >= 84) {
                mesh = markBakedLiveSyncMesh(
                  parseStlBuffer(buf, matSpec.density, 1.0)
                );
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
          try {
            mesh = markBakedLiveSyncMesh(
              await fetchRustPartMeshBinary(livePart.id, {
                endpointUrl: bridgeStatus.endpointUrl,
                density: matSpec.density,
              })
            );
          } catch {
            mesh = null;
          }
        }

        if (!mesh) {
          mesh = createEmptyMeshGeometry(
            livePart.bounding_box_m
              ? {
                  min: livePart.bounding_box_m[0],
                  max: livePart.bounding_box_m[1],
                }
              : undefined,
            livePart.volume_m3 || 0,
            livePart.mass_kg || 0
          );
        }

        if (livePart.fea_file || livePart.fea) {
          const feaCacheKey = `${safeId}:${livePart.revision}:${livePart.fea?.element_count ?? 0}:${livePart.fea?.max_von_mises_mpa ?? 0}:${livePart.fea?.is_stale ?? false}`;
          const cachedFea = liveFeaCacheRef.current.get(feaCacheKey) ?? null;
          let feaSurface = cachedFea?.surface ?? null;
          if (cachedFea?.annotations) {
            feaAnnotationsByPartId.set(livePart.id, cachedFea.annotations);
          }
          if (!feaSurface) {
            try {
              const feaRes = await fetch(
                `/api/live-sync/fea/${encodeURIComponent(safeId)}?rev=${encodeURIComponent(
                  String(livePart.revision)
                )}&elem=${encodeURIComponent(
                  String(livePart.fea?.element_count ?? 0)
                )}&t=${encodeURIComponent(String(snapshot.timestamp_ms))}`,
                { cache: 'no-store' }
              );
              if (feaRes.ok) {
                const rawFea = (await feaRes.json()) as LivePartFeaField;
                if (
                  rawFea &&
                  Array.isArray(rawFea.positions) &&
                  Array.isArray(rawFea.normals) &&
                  Array.isArray(rawFea.indices) &&
                  Array.isArray(rawFea.vertex_stress_mpa) &&
                  rawFea.positions.length > 0 &&
                  rawFea.vertex_stress_mpa.length === rawFea.positions.length / 3
                ) {
                  feaSurface = {
                    vertices: new Float32Array(rawFea.positions),
                    normals: new Float32Array(rawFea.normals),
                    indices: new Uint32Array(rawFea.indices),
                    vertexCount: rawFea.vertex_stress_mpa.length,
                    feaStressMPa: new Float32Array(rawFea.vertex_stress_mpa),
                    feaDisplacements: new Float32Array(
                      Array.isArray(rawFea.vertex_displacements_m) &&
                        rawFea.vertex_displacements_m.length === rawFea.positions.length
                        ? rawFea.vertex_displacements_m
                        : new Array(rawFea.positions.length).fill(0)
                    ),
                    maxVonMisesMPa: rawFea.max_von_mises_mpa,
                  };
                  if (Array.isArray(rawFea.annotations)) {
                    feaAnnotationsByPartId.set(livePart.id, rawFea.annotations);
                  }
                  if (liveFeaCacheRef.current.size > 32) {
                    liveFeaCacheRef.current.clear();
                  }
                  liveFeaCacheRef.current.set(feaCacheKey, {
                    surface: feaSurface,
                    annotations: rawFea.annotations,
                  });
                }
              }
            } catch {
              // Ignore missing live FEA field sidecar
            }
          }
          if (feaSurface) {
            mesh = { ...mesh, feaSurfaceMesh: feaSurface };
          }
        }

        hydratedParts.push({
          id: livePart.id,
          name: livePart.name || livePart.id,
          materialId: mappedMat.materialId,
          colorHex: livePart.color || undefined,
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
      const feaDisplayLivePart =
        selectedLivePart?.fea
          ? selectedLivePart
          : snapshot.parts.find((p) => Boolean(p.fea && !p.fea.is_stale)) ??
            selectedLivePart;
      const mappedFea = feaDisplayLivePart
        ? mapRustFeaSummaryToWebStudio(
            feaDisplayLivePart.id,
            feaDisplayLivePart.fea,
            feaAnnotationsByPartId.get(feaDisplayLivePart.id)
          )
        : null;
      const hasAnyFreshFea = hydratedParts.some((hp) => {
        const lp = snapshot.parts.find((sp) => sp.id === hp.id);
        return Boolean(lp?.fea && !lp.fea.is_stale && hp.mesh.feaSurfaceMesh);
      });

      const mappedJoints = mapRustJointsToWebStudio(snapshot.joints);
      const simConfigForLive: DestructionSimConfig = {
        ...DEFAULT_DESTRUCTION_CONFIG,
        scenarioMode: 'impact_crush',
      };

      let autoSimCache: DestructionCache | null = null;
      const activeLiveFem = liveFemStatusRef.current;
      const isLocalStudioBakeActive = Boolean(
        activeLiveFem?.active && activeLiveFem.source !== 'live_sync'
      );
      const isLiveSyncWaitingForFrame0 = Boolean(
        activeLiveFem?.active &&
          activeLiveFem.source === 'live_sync' &&
          activeLiveFem.framesCached === 0
      );
      if (
        !isLocalStudioBakeActive &&
        !isLiveSyncWaitingForFrame0 &&
        ((snapshot.coupled_simulation && snapshot.coupled_simulation.frame_count >= 1) ||
          (activeLiveFem?.active && activeLiveFem.framesCached > 0))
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
            const expectedSimId = liveFemStatusRef.current?.active
              ? liveFemStatusRef.current.simulationId
              : null;
            const payloadSimId = payload?.summary?.simulation_id ?? null;
            const simIdMatches =
              !expectedSimId || !payloadSimId || expectedSimId === payloadSimId;
            if (
              simIdMatches &&
              payload?.summary &&
              Array.isArray(payload.frames) &&
              payload.frames.length >= 1
            ) {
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

      const playablePhysics =
        !autoSimCache && hasPlayablePhysicsSimulation(snapshot.physics_simulation)
          ? snapshot.physics_simulation
          : null;
      const initialParts = playablePhysics
        ? applyLivePhysicsPoseToParts(hydratedParts, playablePhysics, 0)
        : hydratedParts;

      setActivePreset(options?.preservePreset ?? MCP_LIVE_PRESET_ID);
      setParts(initialParts);
      setSelectedPartId(nextSelectedId);
      setJoints(mappedJoints);
      setFeaResult(mappedFea);
      setLivePhysicsSimulation(playablePhysics);
      if (playablePhysics) {
        setIsSimulatingPhysics(
          shouldAutoSimulateLiveSnapshot(snapshot, mappedJoints)
        );
      } else {
        setIsSimulatingPhysics(false);
      }

      const lastToolName = snapshot.last_tool?.tool_name ?? '';
      const lastToolOk = snapshot.last_tool?.status !== 'error';
      const isFeaTool =
        lastToolName === 'run_fea_analysis' ||
        lastToolName === 'run_fea_from_simulation' ||
        lastToolName === 'get_fea_heatmap_image';
      if (!options?.preserveRenderMode) {
        if (
          lastToolOk &&
          hasAnyFreshFea &&
          !autoSimCache &&
          (isFeaTool ||
            lastToolName === 'open_preview_window' ||
            options?.forceSwitch ||
            !wasLiveMode)
        ) {
          setRenderMode('fea_heatmap');
        } else if (
          !hasAnyFreshFea &&
          !isFeaTool &&
          lastToolName !== 'open_preview_window' &&
          renderModeRef.current === 'fea_heatmap'
        ) {
          setRenderMode('shaded');
        }
      }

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
        } else if (playablePhysics) {
          showToast(
            `MCP Физика: ${playablePhysics.step_count} шагов (${playablePhysics.duration_s.toFixed(2)} с)`
          );
        } else if (isFeaTool && mappedFea) {
          showToast(
            `MCP МКЭ: σ_max=${mappedFea.maxVonMisesMPa.toFixed(1)} МПа, запас FoS=${mappedFea.safetyFactor.toFixed(2)}`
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
    [
      activePresetRef,
      bridgeStatus.endpointUrl,
      followLiveFrameRef,
      liveFemStatusRef,
      materialsRef,
      partsRef,
      renderModeRef,
      selectedPartIdRef,
      setActivePreset,
      setDestructionCache,
      setDestructionConfig,
      setDestructionFieldMode,
      setDestructionFrame,
      setFeaResult,
      setFitTrigger,
      setIsDestructionCacheStale,
      setIsPlayingDestruction,
      setIsSimulatingPhysics,
      setJoints,
      setMaterials,
      setMcpHistory,
      setParts,
      setRenderMode,
      setSelectedPartId,
      showToast,
    ]
  );

  const clearLiveSyncState = useCallback(() => {
    liveApplySeqRef.current += 1;
    liveLastAppliedKeyRef.current = '';
    liveStlCacheRef.current.clear();
    liveFeaCacheRef.current.clear();
    setLiveSnapshot(null);
    setLivePhysicsSimulation(null);
    setLiveFemStatus(null);
  }, [setLiveFemStatus]);

  const handleUserSelectPreset = useCallback(
    async (presetId: string) => {
      if (presetId === EMPTY_SCENE_PRESET_ID) {
        if (onClearScene) {
          await onClearScene();
        } else {
          clearLiveSyncState();
          loadScenePreset(EMPTY_SCENE_PRESET_ID, quality);
        }
        return;
      }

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
      setLivePhysicsSimulation(null);
      loadScenePreset(presetId, quality);
    },
    [
      applyLiveSnapshot,
      clearLiveSyncState,
      liveSnapshot,
      loadScenePreset,
      onClearScene,
      quality,
      showToast,
    ]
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
  }, [activePresetRef, applyLiveSnapshot, liveSnapshot, showToast]);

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
    [isProbingRust, setNativeBakeError, showToast]
  );

  // Startup initialization: prefer active Live MCP Agent / resumed Rust session if present,
  // restoring saved Web Studio workspace metadata (workbench, camera projection, render mode, selection).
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
      const localSession = loadStudioSessionFromStorage();
      let savedSession: StudioWorkspaceSession | null = localSession;
      try {
        const [{ sceneData, progressData }, serverSession] = await Promise.all([
          fetchInitialLiveSyncBootstrap(),
          fetchStudioSessionFromServer(),
        ]);
        savedSession = pickFreshestStudioSession(localSession, serverSession);
        if (!cancelled && savedSession) {
          onRestoreSessionMeta?.(savedSession);
          if (typeof savedSession.liveSyncEnabled === 'boolean') {
            setLiveSyncEnabled(savedSession.liveSyncEnabled);
            liveSyncEnabledRef.current = savedSession.liveSyncEnabled;
          }
          if (savedSession.selectedPartId) {
            selectedPartIdRef.current = savedSession.selectedPartId;
          }
        }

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
            const preservePreset =
              savedSession &&
              !savedSession.liveSyncEnabled &&
              savedSession.activePreset &&
              savedSession.activePreset !== MCP_LIVE_PRESET_ID
                ? savedSession.activePreset
                : undefined;
            const applied = await applyLiveSnapshot(data.snapshot, {
              forceSwitch: true,
              silent: true,
              preservePreset,
              preserveRenderMode: Boolean(savedSession),
            });
            if (applied) {
              if (
                savedSession?.destructionFieldMode &&
                savedSession.destructionFieldMode !== 'shaded'
              ) {
                setDestructionFieldMode(savedSession.destructionFieldMode);
              }
              if (typeof savedSession?.destructionFrame === 'number') {
                setDestructionFrame(savedSession.destructionFrame);
                setIsPlayingDestruction(false);
              }
              return;
            }
          }
        }
      } catch {
        // Fallback to saved preset or default preset when backend is unreachable
      }

      if (!cancelled) {
        const fallbackPreset =
          savedSession?.activePreset &&
          savedSession.activePreset !== MCP_LIVE_PRESET_ID
            ? savedSession.activePreset
            : 'v8_piston';
        loadScenePreset(
          fallbackPreset,
          savedSession?.quality ?? 'standard',
          savedSession?.renderMode
        );
      }
    })();

    return () => {
      cancelled = true;
    };
  }, []);

  const refreshFromLiveSyncNow = useCallback(
    async (options?: {
      preservePreset?: string;
      preserveRenderMode?: boolean;
      silent?: boolean;
    }): Promise<boolean> => {
      try {
        const res = await fetch('/api/live-sync/scene', { cache: 'no-store' });
        if (!res.ok) return false;
        const data = (await res.json()) as LiveSyncApiResponse;
        if (data.active && data.snapshot && data.snapshot.parts.length > 0) {
          setLiveSnapshot(data.snapshot);
          liveLastAppliedKeyRef.current = '';
          return await applyLiveSnapshot(data.snapshot, {
            forceSwitch: true,
            silent: options?.silent ?? true,
            preservePreset: options?.preservePreset,
            preserveRenderMode: options?.preserveRenderMode,
          });
        }
        return false;
      } catch {
        return false;
      }
    },
    [applyLiveSnapshot]
  );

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
          liveSyncEnabledRef.current &&
          !(liveFemStatusRef.current?.active && liveFemStatusRef.current.source !== 'live_sync')
        ) {
          const status = liveProgressToSolveStatus(
            payload.coupledProgress,
            'live_sync'
          );
          liveFemStatusRef.current = status;
          setLiveFemStatus(status);
          setBakeProgressPct(status.progressPct);
          setBakeStageLabel(status.stageLabel);
          if (status.framesCached === 0) {
            setDestructionCache(null);
            setDestructionFrame(0);
            setIsPlayingDestruction(false);
          }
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
        // Never overwrite an active local Web Studio Rust/Web bake with disk-bus live_sync events
        if (liveFemStatusRef.current?.active && liveFemStatusRef.current.source !== 'live_sync') {
          return;
        }
        const prog: LiveCoupledProgressPayload | null | undefined =
          'progress' in raw
            ? raw.active === false
              ? null
              : raw.progress
            : typeof (raw as LiveCoupledProgressPayload)?.state === 'string'
              ? (raw as LiveCoupledProgressPayload)
              : null;
        if (!prog) {
          liveFemStatusRef.current = null;
          setLiveFemStatus(null);
          return;
        }
        const status = liveProgressToSolveStatus(prog, 'live_sync');
        if (status.active) {
          const prevSimId = liveFemStatusRef.current?.simulationId ?? null;
          liveFemStatusRef.current = status;
          setLiveFemStatus(status);
          setBakeProgressPct(status.progressPct);
          setBakeStageLabel(status.stageLabel);
          setActivePreset(MCP_LIVE_PRESET_ID);
          if (
            status.framesCached === 0 &&
            (prevSimId !== status.simulationId || !liveFemStatusRef.current?.active)
          ) {
            setDestructionCache(null);
            setDestructionFrame(0);
            setIsPlayingDestruction(false);
          }
        } else {
          liveFemStatusRef.current = null;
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
        if (!liveSyncEnabledRef.current) return;
        // Ignore disk-bus coupled_sim_frames while Web Studio itself is running a direct Rust/Web bake
        if (liveFemStatusRef.current?.active && liveFemStatusRef.current.source !== 'live_sync') {
          return;
        }
        if (data?.active === false) {
          setDestructionCache(null);
          setDestructionFrame(0);
          setIsPlayingDestruction(false);
          setIsDestructionCacheStale(false);
          return;
        }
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
        // Guard against stale coupled_sim.json arriving while a new live_sync simulation is waiting for frame 0
        if (liveFemStatusRef.current?.active) {
          const expectedSimId = liveFemStatusRef.current.simulationId;
          const incomingSimId = simPayload.summary.simulation_id ?? data?.simulation_id ?? null;
          if (expectedSimId && incomingSimId && expectedSimId !== incomingSimId) {
            return;
          }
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
      setLivePhysicsSimulation(null);
      setLiveFemStatus(null);
      liveLastAppliedKeyRef.current = '';
    });

    return () => {
      es.close();
    };
  }, [
    applyLiveSnapshot,
    followLiveFrameRef,
    materialsRef,
    partsRef,
    setActivePreset,
    setBakeProgressPct,
    setBakeStageLabel,
    setDestructionCache,
    setDestructionConfig,
    setDestructionFieldMode,
    setDestructionFrame,
    setIsDestructionCacheStale,
    setIsPlayingDestruction,
    setLiveFemStatus,
    showToast,
  ]);

  const rustBridgeBundle: RustBridgeBundle = {
    connected: bridgeStatus.connectedToWindowsExe,
    endpointUrl: bridgeStatus.endpointUrl,
    diagnosticMessage: bridgeStatus.diagnosticMessage,
    isProbing: isProbingRust,
    accuracyLevel: rustAccuracyLevel,
    onChangeAccuracyLevel: setRustAccuracyLevel,
    onConnectServer: handleConnectRustServer,
  };

  return {
    liveSyncEnabled,
    liveSyncConnected,
    liveSnapshot,
    livePhysicsSimulation,
    clearLiveSyncState,
    handleUserSelectPreset,
    handleToggleLiveSync,
    refreshFromLiveSyncNow,
    rustBridgeBundle,
  };
}
