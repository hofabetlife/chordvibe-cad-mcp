import { useCallback, useEffect, useRef, useState } from 'react';
import * as THREE from 'three';
import {
  CadPart,
  DagNode,
  DestructionCache,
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
  SectionPlaneConfig,
  ViewportLayout,
} from '../types/cad';
import { DEFAULT_SECTION_PLANE } from '../cad/section_plane';
import type {
  FeaBundle,
  PhysicsControlBundle,
  SceneBundle,
  ViewportDisplayActions,
} from '../types/ui_contracts';
import type {
  CaptureViewportOptions,
  CaptureViewportResult,
  ViewportReferenceViewsBundle,
} from '../components/CadViewport3D';
import type { CutHoleSubmitParams } from '../components/CutHoleModal';
import type { HelixFeatureSubmitParams } from '../components/HelixFeatureModal';
import {
  createDefaultReferenceViewsState,
  getReferenceSlotLabelRu,
  type ReferenceViewsState,
  type ReferenceViewSlot,
} from '../cad/reference_views';
import { getMaterialById, mergeRustMaterials } from '../cad/materials';
import {
  createEmptyMeshGeometry,
  rescaleMeshForDensity,
} from '../cad/mesh_metrics';
import {
  EMPTY_SCENE_PRESET_ID,
  mapRustDagNodesToWebStudio,
  mapRustFeaAnnotationsToConditions,
  mapRustJointsToWebStudio,
  MCP_LIVE_PRESET_ID,
  type LivePhysicsSimulation,
} from '../cad/live_sync_adapter';
import {
  applyLivePhysicsPoseToParts,
  hasPlayablePhysicsSimulation,
  resolvePhysicsPlaybackDurationSec,
} from '../cad/live_physics_playback';
import { resolveRustMaterialForPart } from '../cad/rust_scene_sync';
import {
  buildFallbackProjectFileFromStudio,
  exportProjectFromRust,
  importProjectToRust,
  triggerDownloadJson,
  type StudioWorkspaceSession,
} from '../cad/project_persistence';
import {
  executeRemoteWindowsMcpTool,
  fetchRustPartFeaField,
  fetchRustPartMeshBinary,
  fetchRustPhysicsTrajectory,
  fetchRustSceneState,
  NativeBridgeStatus,
  type NativeStlLoadOptions,
  stepRustPhysics,
  syncLiveSessionToRustEngine,
} from '../cad/native_bridge';

export function triggerDownloadBuffer(buffer: ArrayBuffer, filename: string): void {
  const blob = new Blob([buffer], { type: 'application/octet-stream' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  URL.revokeObjectURL(url);
}

export function triggerDownloadDataUrl(dataUrl: string, filename: string): void {
  const a = document.createElement('a');
  a.href = dataUrl;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
}

function serializeMeshToBinaryStl(mesh: MeshGeometryData, name: string): ArrayBuffer {
  const triCount = Math.floor(mesh.indices.length / 3);
  const buffer = new ArrayBuffer(84 + triCount * 50);
  const view = new DataView(buffer);
  const header = `MCP-CAD Binary STL: ${name}`.slice(0, 79);
  for (let i = 0; i < header.length; i++) {
    view.setUint8(i, header.charCodeAt(i));
  }
  view.setUint32(80, triCount, true);

  let offset = 84;
  for (let t = 0; t < triCount; t++) {
    const i0 = mesh.indices[t * 3] * 3;
    const i1 = mesh.indices[t * 3 + 1] * 3;
    const i2 = mesh.indices[t * 3 + 2] * 3;

    const x0 = mesh.vertices[i0], y0 = mesh.vertices[i0 + 1], z0 = mesh.vertices[i0 + 2];
    const x1 = mesh.vertices[i1], y1 = mesh.vertices[i1 + 1], z1 = mesh.vertices[i1 + 2];
    const x2 = mesh.vertices[i2], y2 = mesh.vertices[i2 + 1], z2 = mesh.vertices[i2 + 2];

    const ax = x1 - x0, ay = y1 - y0, az = z1 - z0;
    const bx = x2 - x0, by = y2 - y0, bz = z2 - z0;
    let nx = ay * bz - az * by;
    let ny = az * bx - ax * bz;
    let nz = ax * by - ay * bx;
    const nLen = Math.hypot(nx, ny, nz) || 1;
    nx /= nLen; ny /= nLen; nz /= nLen;

    view.setFloat32(offset, nx, true);
    view.setFloat32(offset + 4, ny, true);
    view.setFloat32(offset + 8, nz, true);
    offset += 12;

    view.setFloat32(offset, x0, true);
    view.setFloat32(offset + 4, y0, true);
    view.setFloat32(offset + 8, z0, true);
    offset += 12;

    view.setFloat32(offset, x1, true);
    view.setFloat32(offset + 4, y1, true);
    view.setFloat32(offset + 8, z1, true);
    offset += 12;

    view.setFloat32(offset, x2, true);
    view.setFloat32(offset + 4, y2, true);
    view.setFloat32(offset + 8, z2, true);
    offset += 12;

    view.setUint16(offset, 0, true);
    offset += 2;
  }
  return buffer;
}

function mapRustFeatureNodeToDag(n: any, idx: number): DagNode {
  const op = n?.op && typeof n.op === 'object' ? n.op : {};
  const entries = Object.entries(op);
  const [variant, body] = entries[0] ?? ['box', {}];
  const opTypeMap: Record<string, string> = {
    AddBox: 'box',
    AddCylinder: 'cylinder',
    AddSphere: 'sphere',
    AddCone: 'cone',
    AddPolygonPrism: 'polygon_prism',
    AddSpurGear: 'spur_gear',
    AddRevolve: 'revolve',
    AddWheelRim: 'wheel_rim',
    AddHelix: 'helix',
    CutHole: 'cut_hole',
    CutHelicalGroove: 'cut_helical_groove',
    BooleanUnion: 'boolean_union',
    BooleanDifference: 'boolean_difference',
    BooleanIntersection: 'boolean_intersection',
    Transform: 'transform',
    ImportedMesh: 'stl_import',
    AddSculptClaySphere: 'sculpt_clay_sphere',
    AddSculptBustBlank: 'sculpt_bust_blank',
    SubdivideMesh: 'subdivide_mesh',
    SculptStroke: 'sculpt_stroke',
  };
  return mapRustDagNodesToWebStudio([
    {
      id: String(n?.id || `node_${idx}`),
      name: String(n?.name || variant),
      op_type: opTypeMap[variant] ?? 'box',
      enabled: n?.enabled !== false,
      params:
        body && typeof body === 'object' && !Array.isArray(body)
          ? (body as Record<string, unknown>)
          : {},
    },
  ])[0];
}

export interface UseCadWorkspaceActionsOptions {
  parts: CadPart[];
  selectedPartId: string;
  selectedPart: CadPart | undefined;
  joints: KinematicJoint[];
  materials: MaterialSpec[];
  feaResult: FeaSimulationResult | null;
  physicsFrames: PhysicsTrajectoryFrame[];
  quality: QualityPreset;
  renderMode: RenderMode;
  activePreset: string;
  uiMode?: 'windows_preview' | 'studio_ide';
  activeWorkbench?: EngineeringWorkbench;
  liveSyncEnabled?: boolean;
  initialSession?: StudioWorkspaceSession | null;
  bridgeStatus: NativeBridgeStatus;
  isSimulatingPhysics: boolean;
  destructionCache: DestructionCache | null;
  livePhysicsSimulation?: LivePhysicsSimulation | null;
  setParts: React.Dispatch<React.SetStateAction<CadPart[]>>;
  setSelectedPartId: React.Dispatch<React.SetStateAction<string>>;
  setJoints: React.Dispatch<React.SetStateAction<KinematicJoint[]>>;
  setMaterials: React.Dispatch<React.SetStateAction<MaterialSpec[]>>;
  setFeaResult: React.Dispatch<React.SetStateAction<FeaSimulationResult | null>>;
  setPhysicsFrames: React.Dispatch<React.SetStateAction<PhysicsTrajectoryFrame[]>>;
  setQuality: React.Dispatch<React.SetStateAction<QualityPreset>>;
  setRenderMode: React.Dispatch<React.SetStateAction<RenderMode>>;
  setUiMode: React.Dispatch<
    React.SetStateAction<'windows_preview' | 'studio_ide'>
  >;
  setActiveWorkbench: React.Dispatch<React.SetStateAction<EngineeringWorkbench>>;
  setActivePreset: React.Dispatch<React.SetStateAction<string>>;
  setIsSimulatingPhysics: React.Dispatch<React.SetStateAction<boolean>>;
  setFitTrigger: React.Dispatch<React.SetStateAction<number>>;
  onChangeQuality: (q: QualityPreset) => void;
  setMcpHistory: React.Dispatch<React.SetStateAction<McpToolExecution[]>>;
  setIsHoleModalOpen: React.Dispatch<React.SetStateAction<boolean>>;
  setIsHelixModalOpen: React.Dispatch<React.SetStateAction<boolean>>;
  loadScenePreset: (
    presetId: string,
    q?: QualityPreset,
    keepRenderMode?: RenderMode
  ) => void;
  onCancelPendingPresetLoads?: () => void;
  onResetDestructionOnClear?: () => void;
  onClearSculptStacks?: () => void;
  onClearLiveSyncState?: () => void;
  handleLoadNativeStlUrl: (
    stlUrl: string,
    label: string,
    options?: NativeStlLoadOptions
  ) => Promise<void>;
  refreshFromLiveSyncNow?: (options?: {
    preservePreset?: string;
    preserveRenderMode?: boolean;
    silent?: boolean;
  }) => Promise<boolean>;
  onApplyLoadedWorkspaceMeta?: (
    meta: Partial<StudioWorkspaceSession>
  ) => void;
  showToast: (text: string, type?: 'success' | 'error') => void;
}

/**
 * Thin-client workspace controller forwarding CAD/FEA/Physics/MCP actions to the Rust server API.
 */
export function useCadWorkspaceActions({
  parts,
  selectedPartId,
  selectedPart,
  joints,
  materials,
  feaResult,
  physicsFrames: _physicsFrames,
  quality,
  renderMode,
  activePreset,
  uiMode = 'windows_preview',
  activeWorkbench = 'modeling',
  liveSyncEnabled = true,
  initialSession,
  bridgeStatus,
  isSimulatingPhysics,
  destructionCache,
  livePhysicsSimulation = null,
  setParts,
  setSelectedPartId,
  setJoints,
  setMaterials,
  setFeaResult,
  setPhysicsFrames: _setPhysicsFrames,
  setQuality: _setQuality,
  setRenderMode,
  setUiMode,
  setActiveWorkbench,
  setActivePreset,
  setIsSimulatingPhysics,
  setFitTrigger,
  onChangeQuality,
  setMcpHistory,
  setIsHoleModalOpen,
  setIsHelixModalOpen,
  loadScenePreset,
  onCancelPendingPresetLoads,
  onResetDestructionOnClear,
  onClearSculptStacks,
  onClearLiveSyncState,
  handleLoadNativeStlUrl,
  refreshFromLiveSyncNow,
  onApplyLoadedWorkspaceMeta,
  showToast,
}: UseCadWorkspaceActionsOptions) {
  const [showCadEdges, setShowCadEdges] = useState<boolean>(
    () => initialSession?.showCadEdges ?? false
  );
  const [showReferenceGrid, setShowReferenceGrid] = useState<boolean>(
    () => initialSession?.showReferenceGrid ?? false
  );
  const [showForceVectors, setShowForceVectors] = useState<boolean>(
    () => initialSession?.showForceVectors ?? true
  );
  const [draftFeaConditions, setDraftFeaConditions] = useState<
    FeaBoundaryCondition[]
  >([
    { region: 'min_x', type: 'fixed' },
    { region: 'max_x', type: 'force', forceVector: [0, -1200, 0] },
  ]);
  const [projectionMode, setProjectionMode] = useState<ProjectionMode>(
    () => initialSession?.projectionMode ?? 'perspective'
  );
  const [viewportLayout, setViewportLayout] = useState<ViewportLayout>(
    () => initialSession?.viewportLayout ?? 'single'
  );
  const [sectionPlane, setSectionPlane] = useState<SectionPlaneConfig>(
    DEFAULT_SECTION_PLANE
  );
  const [deformScale, setDeformScale] = useState<number>(15);
  const [fps, setFps] = useState<number>(60);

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

  const inFlightPhysicsStepRef = useRef<boolean>(false);
  const physicsBasePoseRef = useRef<
    Map<
      string,
      { pos: [number, number, number]; rot: [number, number, number] }
    >
  >(new Map());
  const [livePhysicsTimeSec, setLivePhysicsTimeSec] = useState<number>(0);
  const partsRef = useRef<CadPart[]>(parts);
  partsRef.current = parts;
  const livePhysicsTimeRef = useRef<number>(livePhysicsTimeSec);
  livePhysicsTimeRef.current = livePhysicsTimeSec;

  useEffect(() => {
    livePhysicsTimeRef.current = 0;
    setLivePhysicsTimeSec(0);
  }, [livePhysicsSimulation]);

  useEffect(() => {
    physicsBasePoseRef.current.clear();
  }, [activePreset]);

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

  const applyRustPhysicsStepResponse = useCallback(
    (bodies: Record<string, { position: [number, number, number]; quaternion: [number, number, number, number] }>) => {
      setParts((prevParts) =>
        prevParts.map((part) => {
          const body = bodies[part.id];
          if (!body || part.isFixed) return part;

          let base = physicsBasePoseRef.current.get(part.id);
          if (!base) {
            base = { pos: [...part.position], rot: [...part.rotation] };
            physicsBasePoseRef.current.set(part.id, base);
          }

          const rbPos = new THREE.Vector3(
            body.position[0],
            body.position[1],
            body.position[2]
          );
          const rbQuat = new THREE.Quaternion(
            body.quaternion[0],
            body.quaternion[1],
            body.quaternion[2],
            body.quaternion[3]
          );
          const q0 = new THREE.Quaternion().setFromEuler(
            new THREE.Euler(base.rot[0], base.rot[1], base.rot[2], 'XYZ')
          );
          const p0 = new THREE.Vector3(base.pos[0], base.pos[1], base.pos[2]);
          const worldPos = p0.applyQuaternion(rbQuat).add(rbPos);
          const worldQuat = rbQuat.clone().multiply(q0);
          const worldEuler = new THREE.Euler().setFromQuaternion(
            worldQuat,
            'XYZ'
          );

          return {
            ...part,
            position: [worldPos.x, worldPos.y, worldPos.z],
            rotation: [worldEuler.x, worldEuler.y, worldEuler.z],
          };
        })
      );
    },
    [setParts]
  );

  // 60Hz Live Kinematics Loop: plays back cached MCP `run_physics_simulation` trajectories
  // via SLERP/LERP when available, or steps Rust `POST /api/physics/step` (syncing live session first).
  useEffect(() => {
    if (!isSimulatingPhysics || destructionCache) return;

    if (
      activePreset === MCP_LIVE_PRESET_ID &&
      hasPlayablePhysicsSimulation(livePhysicsSimulation)
    ) {
      const durationSec = Math.max(
        0.016,
        resolvePhysicsPlaybackDurationSec(livePhysicsSimulation)
      );
      let rafId = 0;
      let lastTs = performance.now();
      let accTime =
        livePhysicsTimeRef.current >= durationSec
          ? 0
          : Math.max(0, livePhysicsTimeRef.current);

      const tick = (now: number) => {
        const dtSec = Math.min(0.1, Math.max(0, (now - lastTs) / 1000));
        lastTs = now;
        accTime = (accTime + dtSec) % durationSec;
        livePhysicsTimeRef.current = accTime;
        setLivePhysicsTimeSec(accTime);
        setParts((prev) =>
          applyLivePhysicsPoseToParts(prev, livePhysicsSimulation, accTime)
        );
        rafId = requestAnimationFrame(tick);
      };

      rafId = requestAnimationFrame(tick);
      return () => cancelAnimationFrame(rafId);
    }

    for (const p of partsRef.current) {
      if (!physicsBasePoseRef.current.has(p.id)) {
        physicsBasePoseRef.current.set(p.id, {
          pos: [...p.position],
          rot: [...p.rotation],
        });
      }
    }

    let cancelled = false;
    let interval: ReturnType<typeof setInterval> | null = null;

    const startStepping = () => {
      if (cancelled) return;
      interval = setInterval(() => {
        if (inFlightPhysicsStepRef.current) return;
        inFlightPhysicsStepRef.current = true;
        void stepRustPhysics(16.6667, { endpointUrl: bridgeStatus.endpointUrl })
          .then((res) => {
            applyRustPhysicsStepResponse(res.bodies);
          })
          .catch(() => {
            // Ignore transient network failures while stepping
          })
          .finally(() => {
            inFlightPhysicsStepRef.current = false;
          });
      }, 16);
    };

    if (activePreset === MCP_LIVE_PRESET_ID) {
      void syncLiveSessionToRustEngine(bridgeStatus.endpointUrl)
        .catch(() => null)
        .finally(() => {
          startStepping();
        });
    } else {
      startStepping();
    }

    return () => {
      cancelled = true;
      if (interval !== null) {
        clearInterval(interval);
      }
      inFlightPhysicsStepRef.current = false;
    };
  }, [
    activePreset,
    applyRustPhysicsStepResponse,
    bridgeStatus.endpointUrl,
    destructionCache,
    isSimulatingPhysics,
    livePhysicsSimulation,
    setParts,
  ]);

  const syncWorkspaceFromRust = useCallback(
    async (focusPartId?: string) => {
      const endpoint = bridgeStatus.endpointUrl;
      const state = await fetchRustSceneState(endpoint);
      const nextMaterials = mergeRustMaterials(state.materials, materials);
      setMaterials(nextMaterials);
      setJoints(mapRustJointsToWebStudio(state.joints));

      const existingById = new Map(partsRef.current.map((p) => [p.id, p]));
      const nextParts: CadPart[] = await Promise.all(
        state.parts.map(async (rp) => {
          const prev = existingById.get(rp.id);
          const matSpec = getMaterialById(rp.material_id, nextMaterials);
          let mesh: MeshGeometryData = prev?.mesh ?? createEmptyMeshGeometry();
          try {
            mesh = await fetchRustPartMeshBinary(rp.id, {
              endpointUrl: endpoint,
              density: matSpec.density,
            });
          } catch {
            // Keep previous mesh if binary fetch fails
          }

          let dag = prev?.dag ?? [];
          try {
            const treeRes = await executeRemoteWindowsMcpTool(
              endpoint,
              'get_feature_tree',
              { part_id: rp.id, length_unit: 'm' }
            );
            if (treeRes.ok && Array.isArray(treeRes.payload?.dag)) {
              dag = treeRes.payload.dag.map(mapRustFeatureNodeToDag);
            }
          } catch {
            // Keep previous DAG if feature tree unavailable
          }

          return {
            id: rp.id,
            name: rp.name || rp.id,
            materialId: matSpec.id,
            dag,
            mesh,
            visible: prev?.visible ?? true,
            isFixed: rp.is_fixed,
            position: [0, 0, 0],
            rotation: [0, 0, 0],
            scale: [1, 1, 1],
          };
        })
      );

      physicsBasePoseRef.current.clear();
      setParts(nextParts);

      const resolvedTargetId =
        focusPartId && nextParts.some((p) => p.id === focusPartId)
          ? focusPartId
          : nextParts.some((p) => p.id === selectedPartId)
            ? selectedPartId
            : nextParts[0]?.id || '';
      setSelectedPartId(resolvedTargetId);

      // Hydrate FEA field if available for the active part
      if (resolvedTargetId && state.fea[resolvedTargetId]) {
        const feaSummary = state.fea[resolvedTargetId];
        try {
          const field = await fetchRustPartFeaField(resolvedTargetId, endpoint);
          setParts((prev) =>
            prev.map((p) =>
              p.id === resolvedTargetId
                ? {
                    ...p,
                    mesh: {
                      ...p.mesh,
                      feaStressMPa: new Float32Array(field.vertex_stress_mpa),
                      feaDisplacements: new Float32Array(
                        field.vertex_displacements_m.flat()
                      ),
                    },
                  }
                : p
            )
          );
          setFeaResult({
            partId: resolvedTargetId,
            nodeCount: field.vertex_stress_mpa.length,
            tetrahedraCount: 0,
            maxDisplacementMm: feaSummary.max_displacement_m * 1000,
            maxVonMisesMPa: feaSummary.max_von_mises_mpa,
            minVonMisesMPa: 0,
            yieldStrengthMPa: getMaterialById(
              nextParts.find((p) => p.id === resolvedTargetId)?.materialId ||
                'steel_1045',
              nextMaterials
            ).yieldStrength / 1e6,
            safetyFactor: feaSummary.min_safety_factor,
            status:
              (field.safety_status as FeaSimulationResult['status']) || 'SAFE',
            solveTimeMs: 0,
            conditions: mapRustFeaAnnotationsToConditions(field.annotations),
            elementOrder: field.element_order === 2 ? 'TET10' : 'TET4',
          });
        } catch {
          // Ignore if FEA field not available
        }
      } else if (nextParts.length === 0) {
        setFeaResult(null);
      }

      if (state.physics?.has_simulation) {
        void fetchRustPhysicsTrajectory(endpoint).catch(() => null);
      }
    },
    [
      bridgeStatus.endpointUrl,
      materials,
      selectedPartId,
      setFeaResult,
      setJoints,
      setMaterials,
      setParts,
      setSelectedPartId,
    ]
  );

  const handleRunFea = useCallback(
    (conditions: FeaBoundaryCondition[]) => {
      const target =
        partsRef.current.find((p) => p.id === selectedPartId) ||
        partsRef.current[0];
      if (!target) return;

      const fixedFaces = conditions
        .filter((c) => c.type === 'fixed')
        .map((c) => c.region);
      const appliedForces = conditions
        .filter((c) => c.type === 'force')
        .map((c) => ({
          face_id: c.region,
          force_vector: c.forceVector || [0, -1000, 0],
        }));

      void (async () => {
        try {
          const res = await executeRemoteWindowsMcpTool(
            bridgeStatus.endpointUrl,
            'run_fea_analysis',
            {
              part_id: target.id,
              fixed_faces: fixedFaces,
              applied_forces: appliedForces,
              length_unit: 'm',
            }
          );
          if (!res.ok) {
            throw new Error(res.errorMessage || 'Rust FEA analysis failed');
          }

          const field = await fetchRustPartFeaField(
            target.id,
            bridgeStatus.endpointUrl
          );
          const payload = res.payload || {};
          const mat = getMaterialById(target.materialId, materials);

          const result: FeaSimulationResult = {
            partId: target.id,
            nodeCount: Number(
              payload.node_count ?? field.vertex_stress_mpa.length
            ),
            tetrahedraCount: Number(payload.element_count ?? 0),
            maxDisplacementMm: Number(
              payload.max_displacement_mm ?? field.max_displacement_m * 1000
            ),
            maxVonMisesMPa: Number(
              payload.max_von_mises_mpa ?? field.max_von_mises_mpa
            ),
            minVonMisesMPa: 0,
            yieldStrengthMPa: Number(
              payload.yield_strength_mpa ?? mat.yieldStrength / 1e6
            ),
            safetyFactor: Number(
              payload.safety_factor ?? field.min_safety_factor
            ),
            status:
              (field.safety_status as FeaSimulationResult['status']) ||
              (field.min_safety_factor < 1.0
                ? 'FAILURE_YIELD_EXCEEDED'
                : field.min_safety_factor < 1.5
                  ? 'WARNING_HIGH_STRESS'
                  : 'SAFE'),
            solveTimeMs: Number(payload.computation_time_ms ?? 0),
            conditions,
            elementOrder:
              Number(payload.element_order ?? field.element_order) === 2
                ? 'TET10'
                : 'TET4',
          };

          setParts((prev) =>
            prev.map((p) =>
              p.id === target.id
                ? {
                    ...p,
                    mesh: {
                      ...p.mesh,
                      feaStressMPa: new Float32Array(field.vertex_stress_mpa),
                      feaDisplacements: new Float32Array(
                        field.vertex_displacements_m.flat()
                      ),
                    },
                  }
                : p
            )
          );
          setFeaResult(result);
          setRenderMode('fea_heatmap');
          showToast(
            `МКЭ (Rust): макс. σ = ${result.maxVonMisesMPa.toFixed(1)} МПа, запас FoS = ${result.safetyFactor.toFixed(2)}`
          );
        } catch (err: any) {
          showToast(err?.message || 'Ошибка расчёта МКЭ на Rust сервере', 'error');
        }
      })();
    },
    [
      bridgeStatus.endpointUrl,
      materials,
      selectedPartId,
      setFeaResult,
      setParts,
      setRenderMode,
      showToast,
    ]
  );

  const handleExecuteMcpTool = useCallback(
    (toolName: string, params: Record<string, any>) => {
      const t0 = performance.now();

      if (toolName === 'capture_viewport') {
        const rich = captureRichFnRef.current?.(params);
        if (rich) {
          setLastCapturedCadFrame({
            dataUrl: rich.dataUrl,
            requestedSlot: rich.requestedSlot,
            matchedSlot: rich.matchedSlot,
            width: rich.width,
            height: rich.height,
          });
        }
      }

      const activeId = selectedPartId || partsRef.current[0]?.id || '';
      const resolvedParams: Record<string, any> = { ...params };
      if (resolvedParams.part_id === 'active' && activeId) {
        resolvedParams.part_id = activeId;
      }
      if (resolvedParams.part_a === 'active' && activeId) {
        resolvedParams.part_a = activeId;
      }
      if (resolvedParams.part_b === 'active' && activeId) {
        resolvedParams.part_b = activeId;
      }
      if (resolvedParams.length_unit === undefined) {
        resolvedParams.length_unit = 'm';
      }

      void (async () => {
        try {
          const res = await executeRemoteWindowsMcpTool(
            bridgeStatus.endpointUrl,
            toolName,
            resolvedParams
          );
          if (!res.ok) {
            throw new Error(res.errorMessage || `MCP tool ${toolName} failed`);
          }

          if (toolName === 'export_stl') {
            const targetId = String(resolvedParams.part_id || activeId);
            const targetPart = partsRef.current.find((p) => p.id === targetId);
            if (targetPart && targetPart.mesh.indices.length > 0) {
              const stlBuf = serializeMeshToBinaryStl(
                targetPart.mesh,
                targetPart.name
              );
              const rawName = String(
                resolvedParams.filepath ||
                  resolvedParams.file_path ||
                  `${targetId}.stl`
              );
              const filename = rawName.split('/').pop() || `${targetId}.stl`;
              triggerDownloadBuffer(stlBuf, filename);
              showToast(
                `Exported ${filename} (${stlBuf.byteLength} bytes)`
              );
            }
          }

          if (toolName === 'import_stl' && res.payload?.native_stl_url) {
            void handleLoadNativeStlUrl(
              res.payload.native_stl_url,
              String(res.payload.file_path || 'Imported STL'),
              {
                hydratePartId: String(res.payload.part_id || ''),
                materialId: String(resolvedParams.material || 'steel_1045'),
                materials,
              }
            );
          }

          await syncWorkspaceFromRust(
            typeof res.payload?.part_id === 'string'
              ? res.payload.part_id
              : undefined
          );

          const durationMs = Number(
            Math.max(0.8, performance.now() - t0).toFixed(1)
          );
          const execRecord: McpToolExecution = {
            id: `mcp_${Date.now()}`,
            timestamp: new Date().toTimeString().slice(0, 8),
            toolName,
            params: resolvedParams,
            response: res.payload,
            durationMs,
            status: 'success',
          };
          setMcpHistory((prev) => [execRecord, ...prev]);
        } catch (err: any) {
          const durationMs = Number(
            Math.max(0.5, performance.now() - t0).toFixed(1)
          );
          const errMsg = err?.message || 'MCP Tool Execution Failed';
          const execRecord: McpToolExecution = {
            id: `mcp_err_${Date.now()}`,
            timestamp: new Date().toTimeString().slice(0, 8),
            toolName,
            params: resolvedParams,
            response: { error: errMsg, rollback: 'rust_state_preserved' },
            durationMs,
            status: 'error',
          };
          setMcpHistory((prev) => [execRecord, ...prev]);
          showToast(`Rollback (${toolName}): ${errMsg}`, 'error');
        }
      })();
    },
    [
      bridgeStatus.endpointUrl,
      handleLoadNativeStlUrl,
      materials,
      selectedPartId,
      setMcpHistory,
      showToast,
      syncWorkspaceFromRust,
    ]
  );

  const refreshPartFromRust = useCallback(
    async (partId: string, nextDagOverride?: DagNode[]) => {
      const part = partsRef.current.find((p) => p.id === partId);
      if (!part) return;
      const mat = getMaterialById(part.materialId, materials);
      const [mesh, treeRes] = await Promise.all([
        fetchRustPartMeshBinary(partId, {
          endpointUrl: bridgeStatus.endpointUrl,
          density: mat.density,
        }),
        executeRemoteWindowsMcpTool(
          bridgeStatus.endpointUrl,
          'get_feature_tree',
          { part_id: partId, length_unit: 'm' }
        ).catch(() => null),
      ]);
      const dag = treeRes?.ok && Array.isArray(treeRes.payload?.dag)
        ? treeRes.payload.dag.map(mapRustFeatureNodeToDag)
        : nextDagOverride ?? part.dag;

      setParts((prev) =>
        prev.map((p) => (p.id === partId ? { ...p, dag, mesh } : p))
      );
    },
    [bridgeStatus.endpointUrl, materials, setParts]
  );

  const handleUpdateDagNodeParams = useCallback(
    (partId: string, nodeId: string, newParams: Record<string, any>) => {
      setParts((prev) =>
        prev.map((p) =>
          p.id === partId
            ? {
                ...p,
                dag: p.dag.map((n) =>
                  n.id === nodeId ? { ...n, params: newParams } : n
                ),
              }
            : p
        )
      );
      if (typeof fetch !== 'function') return;
      void (async () => {
        try {
          const res = await executeRemoteWindowsMcpTool(
            bridgeStatus.endpointUrl,
            'modify_feature',
            {
              part_id: partId,
              feature_id: nodeId,
              params: newParams,
              length_unit: 'm',
            }
          );
          if (!res.ok) {
            throw new Error(res.errorMessage || 'modify_feature failed');
          }
          await refreshPartFromRust(partId);
        } catch (err: any) {
          showToast(`Invalid parameter rollback: ${err.message}`, 'error');
          await refreshPartFromRust(partId).catch(() => null);
        }
      })();
    },
    [bridgeStatus.endpointUrl, refreshPartFromRust, setParts, showToast]
  );

  const handleToggleDagNode = useCallback(
    (partId: string, nodeId: string) => {
      const target = partsRef.current.find((p) => p.id === partId);
      const node = target?.dag.find((n) => n.id === nodeId);
      if (!node) return;
      const action = node.enabled ? 'suppress' : 'unsuppress';

      setParts((prev) =>
        prev.map((p) =>
          p.id === partId
            ? {
                ...p,
                dag: p.dag.map((n) =>
                  n.id === nodeId ? { ...n, enabled: !n.enabled } : n
                ),
              }
            : p
        )
      );
      if (typeof fetch !== 'function') return;
      void (async () => {
        try {
          const res = await executeRemoteWindowsMcpTool(
            bridgeStatus.endpointUrl,
            'manage_feature',
            { part_id: partId, feature_id: nodeId, action }
          );
          if (!res.ok) {
            throw new Error(res.errorMessage || 'manage_feature failed');
          }
          await refreshPartFromRust(partId);
        } catch (err: any) {
          showToast(err?.message || 'Не удалось переключить узел DAG', 'error');
          await refreshPartFromRust(partId).catch(() => null);
        }
      })();
    },
    [bridgeStatus.endpointUrl, refreshPartFromRust, setParts, showToast]
  );

  const handleDeleteDagNode = useCallback(
    (partId: string, nodeId: string) => {
      const target = partsRef.current.find((p) => p.id === partId);
      if (!target || target.dag.length <= 1) return;

      setParts((prev) =>
        prev.map((p) =>
          p.id === partId
            ? { ...p, dag: p.dag.filter((n) => n.id !== nodeId) }
            : p
        )
      );
      if (typeof fetch !== 'function') return;
      void (async () => {
        try {
          const res = await executeRemoteWindowsMcpTool(
            bridgeStatus.endpointUrl,
            'manage_feature',
            { part_id: partId, feature_id: nodeId, action: 'delete' }
          );
          if (!res.ok) {
            throw new Error(res.errorMessage || 'manage_feature delete failed');
          }
          await refreshPartFromRust(partId);
        } catch (err: any) {
          showToast(err?.message || 'Не удалось удалить узел DAG', 'error');
          await refreshPartFromRust(partId).catch(() => null);
        }
      })();
    },
    [bridgeStatus.endpointUrl, refreshPartFromRust, setParts, showToast]
  );

  const handleCutHoleSubmit = useCallback(
    (params: CutHoleSubmitParams) => {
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
    },
    [handleExecuteMcpTool, selectedPartId, setIsHoleModalOpen, showToast]
  );

  const handleCutHelixSubmit = useCallback(
    (params: HelixFeatureSubmitParams) => {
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
    },
    [handleExecuteMcpTool, setIsHelixModalOpen, selectedPartId, showToast]
  );

  const handleApplyTwoHoleCsgChain = useCallback(() => {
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
            length_unit: 'm',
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
            length_unit: 'm',
          },
        },
      ],
    });
    showToast(`Applied 2-Hole CSG Chain to ${active.name} (Genus +2)`);
  }, [handleExecuteMcpTool, parts, selectedPartId, showToast]);

  const handleSelectWorkbench = useCallback(
    (wb: EngineeringWorkbench) => {
      setActiveWorkbench(wb);
      setUiMode('studio_ide');
      if (wb === 'sculpting') {
        if (renderMode === 'fea_heatmap') {
          setRenderMode('shaded');
        }
        if (parts.length !== 1) {
          loadScenePreset('sculpt_clay_sphere', quality);
        }
      } else if (wb === 'fea') {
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
    },
    [
      activePreset,
      feaResult,
      handleRunFea,
      loadScenePreset,
      parts,
      quality,
      renderMode,
      selectedPart,
      selectedPartId,
      setActiveWorkbench,
      setRenderMode,
      setUiMode,
    ]
  );

  const handleOpenSculptingMode = useCallback(() => {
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
  }, [
    activePreset,
    loadScenePreset,
    quality,
    renderMode,
    setActivePreset,
    setActiveWorkbench,
    setRenderMode,
    setUiMode,
  ]);

  const handleSeekLivePhysicsTime = useCallback(
    (timeSec: number) => {
      if (!hasPlayablePhysicsSimulation(livePhysicsSimulation)) return;
      const durationSec = resolvePhysicsPlaybackDurationSec(livePhysicsSimulation);
      const clamped = Math.max(0, Math.min(durationSec, timeSec));
      livePhysicsTimeRef.current = clamped;
      setLivePhysicsTimeSec(clamped);
      setParts((prev) =>
        applyLivePhysicsPoseToParts(prev, livePhysicsSimulation, clamped)
      );
    },
    [livePhysicsSimulation, setParts]
  );

  const handleResetLivePhysics = useCallback(() => {
    setIsSimulatingPhysics(false);
    physicsBasePoseRef.current.clear();
    livePhysicsTimeRef.current = 0;
    setLivePhysicsTimeSec(0);
    if (hasPlayablePhysicsSimulation(livePhysicsSimulation)) {
      setParts((prev) =>
        applyLivePhysicsPoseToParts(prev, livePhysicsSimulation, 0)
      );
    } else {
      setParts((prev) =>
        prev.map((p) => ({
          ...p,
          position: [0, 0, 0],
          rotation: [0, 0, 0],
        }))
      );
      void executeRemoteWindowsMcpTool(
        bridgeStatus.endpointUrl,
        'reset_physics_state',
        {}
      ).catch(() => null);
    }
  }, [
    bridgeStatus.endpointUrl,
    livePhysicsSimulation,
    setIsSimulatingPhysics,
    setParts,
  ]);

  const handleStepPhysics = useCallback(() => {
    if (
      activePreset === MCP_LIVE_PRESET_ID &&
      hasPlayablePhysicsSimulation(livePhysicsSimulation)
    ) {
      const durationSec = Math.max(
        0.016,
        resolvePhysicsPlaybackDurationSec(livePhysicsSimulation)
      );
      const stepSec =
        livePhysicsSimulation.step_size_s > 0
          ? livePhysicsSimulation.step_size_s
          : 1 / 30;
      const next = (livePhysicsTimeRef.current + stepSec) % durationSec;
      handleSeekLivePhysicsTime(next);
      return;
    }
    if (inFlightPhysicsStepRef.current) return;
    inFlightPhysicsStepRef.current = true;
    void (activePreset === MCP_LIVE_PRESET_ID
      ? syncLiveSessionToRustEngine(bridgeStatus.endpointUrl).catch(() => null)
      : Promise.resolve()
    )
      .then(() =>
        stepRustPhysics(1000 / 15, { endpointUrl: bridgeStatus.endpointUrl })
      )
      .then((res) => {
        applyRustPhysicsStepResponse(res.bodies);
      })
      .catch((err: any) => {
        showToast(err?.message || 'Ошибка шага физики Rust', 'error');
      })
      .finally(() => {
        inFlightPhysicsStepRef.current = false;
      });
  }, [
    activePreset,
    applyRustPhysicsStepResponse,
    bridgeStatus.endpointUrl,
    handleSeekLivePhysicsTime,
    livePhysicsSimulation,
    showToast,
  ]);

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

  const handleAssignPartColor = useCallback(
    (partId: string, colorHex: string | null) => {
      const normalized = colorHex ? colorHex.trim().toUpperCase() : undefined;
      setParts((prev) =>
        prev.map((p) =>
          p.id === partId ? { ...p, colorHex: normalized } : p
        )
      );
      if (typeof fetch !== 'function') return;
      void executeRemoteWindowsMcpTool(
        bridgeStatus.endpointUrl,
        'update_part',
        { part_id: partId, color: normalized ?? null }
      ).catch(() => null);
    },
    [bridgeStatus.endpointUrl, setParts]
  );

  const sceneBundle: SceneBundle & { onSelectPart: (id: string) => void } = {
    parts,
    joints,
    materials,
    selectedPartId,
    selectedPart,
    onSelectPart: setSelectedPartId,
    onAssignPartColor: handleAssignPartColor,
  };

  const viewportDisplayActions: ViewportDisplayActions = {
    onChangeRenderMode: setRenderMode,
    onToggleCadEdges: () => setShowCadEdges((v) => !v),
    onToggleReferenceGrid: () => setShowReferenceGrid((v) => !v),
    onToggleForceVectors: () => setShowForceVectors((v) => !v),
    onToggleProjectionMode: () =>
      setProjectionMode((p) =>
        p === 'perspective' ? 'orthographic' : 'perspective'
      ),
    onChangeViewportLayout: setViewportLayout,
    onToggleViewportLayout: () =>
      setViewportLayout((v) => (v === 'single' ? 'quad' : 'single')),
    onFitCamera: () => setFitTrigger((c) => c + 1),
    onChangeQuality,
    onChangeSectionPlane: setSectionPlane,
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

  const physicsBundle: PhysicsControlBundle = {
    isSimulating: isSimulatingPhysics,
    onToggle: () => setIsSimulatingPhysics((prev) => !prev),
    onReset: () => {
      if (activePreset === MCP_LIVE_PRESET_ID) {
        handleResetLivePhysics();
        return;
      }
      physicsBasePoseRef.current.clear();
      void executeRemoteWindowsMcpTool(
        bridgeStatus.endpointUrl,
        'reset_physics_state',
        {}
      ).catch(() => null);
      loadScenePreset(activePreset, quality, renderMode);
    },
    onStep: handleStepPhysics,
  };

  const feaBundle: FeaBundle & {
    onRunQuickFea: NonNullable<FeaBundle['onRunQuickFea']>;
  } = {
    result: feaResult,
    deformScale,
    onChangeDeformScale: setDeformScale,
    draftConditions: draftFeaConditions,
    onChangeDraftConditions: setDraftFeaConditions,
    onRunAnalysis: (conds) => {
      setDraftFeaConditions(conds);
      handleRunFea(conds);
    },
    onRunQuickFea: (conds, label) => {
      const resolved = conds || [
        { region: 'min_x', type: 'fixed' },
        { region: 'max_x', type: 'force', forceVector: [0, -1200, 0] },
      ];
      setDraftFeaConditions(resolved);
      handleRunFea(resolved);
      if (label) {
        showToast(`Применена нагрузка: ${label}`);
      }
    },
  };

  const handleTogglePartVisibility = useCallback(
    (id: string) =>
      setParts((prev) =>
        prev.map((p) => (p.id === id ? { ...p, visible: !p.visible } : p))
      ),
    [setParts]
  );

  const handleAssignMaterial = useCallback(
    (partId: string, matId: string) => {
      const mat = getMaterialById(matId, materials);
      setParts((prev) =>
        prev.map((p) =>
          p.id === partId
            ? {
                ...p,
                materialId: matId,
                mesh: rescaleMeshForDensity(p.mesh, mat.density),
              }
            : p
        )
      );
      if (typeof fetch !== 'function') return;
      const { rustMaterialId, defineMaterialOp } = resolveRustMaterialForPart(
        matId,
        materials
      );
      void (async () => {
        if (defineMaterialOp) {
          await executeRemoteWindowsMcpTool(
            bridgeStatus.endpointUrl,
            defineMaterialOp.tool,
            defineMaterialOp.args
          ).catch(() => null);
        }
        await executeRemoteWindowsMcpTool(
          bridgeStatus.endpointUrl,
          'update_part',
          { part_id: partId, material: rustMaterialId }
        ).catch(() => null);
      })();
    },
    [bridgeStatus.endpointUrl, materials, setParts]
  );

  const handleDefineMaterial = useCallback(
    (mat: MaterialSpec) => {
      setMaterials((prev) => [...prev, mat]);
      if (typeof fetch !== 'function') return;
      void executeRemoteWindowsMcpTool(
        bridgeStatus.endpointUrl,
        'define_material',
        {
          id: mat.id,
          name: mat.name,
          density_kg_m3: mat.density,
          young_modulus_gpa: mat.youngsModulus / 1e9,
          poisson_ratio: mat.poissonsRatio,
          yield_strength_mpa: mat.yieldStrength / 1e6,
          ultimate_strength_pa: mat.ultimateStrengthPa,
          hardening_modulus_pa: mat.hardeningModulusPa,
          fracture_strain: mat.fractureStrain,
          fracture_energy_j_m2: mat.fractureEnergyJM2,
          friction_coeff: mat.frictionCoeff,
          failure_mode: mat.failureMode,
        }
      ).catch(() => null);
    },
    [bridgeStatus.endpointUrl, setMaterials]
  );

  const handleUpdateJointMotor = useCallback(
    (jointId: string, speedRpm: number, torqueNm: number, enabled: boolean) => {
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
      if (typeof fetch !== 'function') return;
      const targetVel = enabled ? (speedRpm * 2 * Math.PI) / 60 : 0;
      const maxForce = enabled ? Math.max(0.5, torqueNm) : 0;
      void executeRemoteWindowsMcpTool(
        bridgeStatus.endpointUrl,
        'set_joint_motor',
        {
          joint_id: jointId,
          target_velocity: targetVel,
          max_force: maxForce,
        }
      ).catch(() => null);
    },
    [bridgeStatus.endpointUrl, setJoints]
  );

  const handleAddJoint = useCallback(
    (j: KinematicJoint) => {
      setJoints((prev) => [...prev, j]);
      if (typeof fetch !== 'function') return;
      void executeRemoteWindowsMcpTool(
        bridgeStatus.endpointUrl,
        'create_joint',
        {
          joint_id: j.id,
          joint_type: j.type,
          part_a: !j.partA || j.partA === 'world' ? 'ground' : j.partA,
          part_b: !j.partB || j.partB === 'world' ? 'ground' : j.partB,
          anchor_a: j.anchor,
          anchor_b: j.anchorB ?? j.anchor,
          axis: j.axis,
          ratio: j.gearRatio,
          length_unit: 'm',
        }
      ).catch(() => null);
    },
    [bridgeStatus.endpointUrl, setJoints]
  );

  const handleDeleteJoint = useCallback(
    (jointId: string) => {
      setJoints((prev) => prev.filter((j) => j.id !== jointId));
      if (typeof fetch !== 'function') return;
      void executeRemoteWindowsMcpTool(
        bridgeStatus.endpointUrl,
        'manage_joint',
        { joint_id: jointId, action: 'delete' }
      ).catch(() => null);
    },
    [bridgeStatus.endpointUrl, setJoints]
  );

  const handleClearScene = useCallback(async () => {
    onCancelPendingPresetLoads?.();
    onClearLiveSyncState?.();
    onResetDestructionOnClear?.();
    onClearSculptStacks?.();

    physicsBasePoseRef.current.clear();
    livePhysicsTimeRef.current = 0;
    setLivePhysicsTimeSec(0);
    setIsSimulatingPhysics(false);
    _setPhysicsFrames([]);
    setParts([]);
    setSelectedPartId('');
    setJoints([]);
    setFeaResult(null);
    setSectionPlane(DEFAULT_SECTION_PLANE);
    setReferenceViewsState(createDefaultReferenceViewsState());
    setLastCapturedCadFrame(null);
    setActivePreset(EMPTY_SCENE_PRESET_ID);
    if (renderMode === 'fea_heatmap') {
      setRenderMode('shaded');
    }

    if (typeof fetch === 'function') {
      try {
        await executeRemoteWindowsMcpTool(
          bridgeStatus.endpointUrl,
          'clear_scene',
          {}
        ).catch(() => null);
        await fetch('/api/live-sync/clear', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ clearLegacyStl: true }),
        }).catch(() => null);
      } catch {
        // Local scene is already cleared
      }
    }

    showToast('Сцена полностью очищена');
  }, [
    _setPhysicsFrames,
    bridgeStatus.endpointUrl,
    onCancelPendingPresetLoads,
    onClearLiveSyncState,
    onClearSculptStacks,
    onResetDestructionOnClear,
    renderMode,
    setActivePreset,
    setFeaResult,
    setIsSimulatingPhysics,
    setJoints,
    setParts,
    setRenderMode,
    setSelectedPartId,
    showToast,
  ]);

  const handleSaveProjectFile = useCallback(async () => {
    const projectName =
      parts.length === 1
        ? parts[0].name || parts[0].id
        : activePreset && activePreset !== 'mcp_live_agent'
          ? activePreset
          : 'mcp-cad-project';
    const safeStem = projectName
      .toLowerCase()
      .replace(/[^a-z0-9а-яё_-]+/gi, '_')
      .replace(/^_+|_+$/g, '') || 'mcp_cad_project';

    const workspaceMeta: Partial<StudioWorkspaceSession> = {
      version: 1,
      savedAtMs: Date.now(),
      uiMode,
      activeWorkbench,
      activePreset,
      quality,
      renderMode,
      projectionMode,
      viewportLayout,
      showCadEdges,
      showReferenceGrid,
      showForceVectors,
      selectedPartId,
      liveSyncEnabled,
    };

    try {
      const rustProject = await exportProjectFromRust(
        bridgeStatus.endpointUrl,
        projectName
      );
      if (rustProject && Array.isArray(rustProject.parts)) {
        const payload = {
          ...rustProject,
          workspace_meta: workspaceMeta,
        };
        triggerDownloadJson(payload, `${safeStem}.mcpcad.json`);
        const simCount = Array.isArray(
          (rustProject.coupled_simulations as { simulations?: unknown[] } | undefined)
            ?.simulations
        )
          ? (
              rustProject.coupled_simulations as { simulations: unknown[] }
            ).simulations.length
          : 0;
        const feaCount =
          rustProject.fea &&
          typeof rustProject.fea === 'object' &&
          (rustProject.fea as { reports?: Record<string, unknown> }).reports
            ? Object.keys(
                (rustProject.fea as { reports: Record<string, unknown> }).reports
              ).length
            : 0;
        const details: string[] = [`${rustProject.parts.length} дет.`];
        if (feaCount > 0) details.push(`МКЭ: ${feaCount}`);
        if (simCount > 0) details.push(`симуляций: ${simCount}`);
        showToast(`Проект сохранён (${details.join(', ')})`);
        return;
      }
    } catch {
      // Fall through to studio fallback export
    }

    const fallback = buildFallbackProjectFileFromStudio({
      projectName,
      parts,
      materials,
      joints,
      feaResult,
      workspaceMeta,
    });
    triggerDownloadJson(fallback, `${safeStem}.mcpcad.json`);
    showToast(`Проект сохранён локально (${parts.length} дет.)`);
  }, [
    activePreset,
    activeWorkbench,
    bridgeStatus.endpointUrl,
    feaResult,
    joints,
    liveSyncEnabled,
    materials,
    parts,
    projectionMode,
    quality,
    renderMode,
    selectedPartId,
    showCadEdges,
    showReferenceGrid,
    showForceVectors,
    showToast,
    uiMode,
    viewportLayout,
  ]);

  const handleLoadProjectFile = useCallback(
    async (file: File) => {
      try {
        const rawText = await file.text();
        const parsed = JSON.parse(rawText) as Record<string, unknown>;
        if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) {
          throw new Error('Файл не является корректным JSON-проектом');
        }

        const res = await importProjectToRust(bridgeStatus.endpointUrl, parsed);
        const meta =
          (res.workspace_meta && typeof res.workspace_meta === 'object'
            ? res.workspace_meta
            : null) ??
          (parsed.workspace_meta && typeof parsed.workspace_meta === 'object'
            ? (parsed.workspace_meta as Partial<StudioWorkspaceSession>)
            : null);

        if (meta) {
          onApplyLoadedWorkspaceMeta?.(meta);
        }

        const hydrated = await refreshFromLiveSyncNow?.({
          preservePreset:
            typeof meta?.activePreset === 'string'
              ? meta.activePreset
              : undefined,
          preserveRenderMode: Boolean(meta?.renderMode),
          silent: true,
        });

        if (!hydrated && Array.isArray((res as { parts?: unknown[] }).parts)) {
          const stateSnap = await fetchRustSceneState(bridgeStatus.endpointUrl);
          if (Array.isArray(stateSnap.materials)) {
            setMaterials((prev) => mergeRustMaterials(stateSnap.materials, prev));
          }
        }

        setFitTrigger((c) => c + 1);
        const partsCount = res.parts_count ?? 0;
        const feaCount = res.fea_reports_count ?? 0;
        const coupledCount = res.coupled_simulations_count ?? 0;
        const summaryBits = [`${partsCount} дет.`];
        if (feaCount > 0) summaryBits.push(`МКЭ: ${feaCount}`);
        if (coupledCount > 0) summaryBits.push(`симуляций: ${coupledCount}`);
        showToast(
          `Проект загружен: ${res.project || file.name} (${summaryBits.join(', ')})`
        );
      } catch (err: any) {
        showToast(
          err?.message || 'Не удалось загрузить файл проекта',
          'error'
        );
      }
    },
    [
      bridgeStatus.endpointUrl,
      onApplyLoadedWorkspaceMeta,
      refreshFromLiveSyncNow,
      setFitTrigger,
      setMaterials,
      showToast,
    ]
  );

  return {
    showCadEdges,
    setShowCadEdges,
    showReferenceGrid,
    setShowReferenceGrid,
    showForceVectors,
    setShowForceVectors,
    projectionMode,
    setProjectionMode,
    viewportLayout,
    setViewportLayout,
    sectionPlane,
    setSectionPlane,
    fps,
    captureFnRef,
    captureRichFnRef,
    sceneBundle,
    viewportDisplayActions,
    viewportCallbacks,
    physicsBundle,
    feaBundle,
    referenceViewsBundle,
    handleRunFea,
    handleExecuteMcpTool,
    handleUpdateDagNodeParams,
    handleToggleDagNode,
    handleDeleteDagNode,
    handleCutHoleSubmit,
    handleCutHelixSubmit,
    handleApplyTwoHoleCsgChain,
    handleSelectWorkbench,
    handleOpenSculptingMode,
    handleStepPhysics,
    livePhysicsTimeSec,
    handleSeekLivePhysicsTime,
    handleResetLivePhysics,
    handleTogglePartVisibility,
    handleAssignMaterial,
    handleAssignPartColor,
    handleDefineMaterial,
    handleUpdateJointMotor,
    handleAddJoint,
    handleDeleteJoint,
    handleClearScene,
    handleSaveProjectFile,
    handleLoadProjectFile,
  };
}
