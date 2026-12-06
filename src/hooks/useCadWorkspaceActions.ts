import { useCallback, useEffect, useRef, useState } from 'react';
import {
  CadPart,
  DestructionCache,
  EngineeringWorkbench,
  FeaBoundaryCondition,
  FeaSimulationResult,
  KinematicJoint,
  MaterialSpec,
  McpToolExecution,
  PhysicsTrajectoryFrame,
  ProjectionMode,
  QualityPreset,
  RenderMode,
  ViewportLayout,
} from '../types/cad';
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
import { getMaterialById } from '../cad/materials';
import { evaluateFeatureTree } from '../cad/primitives';
import { runLinearFeaSolver } from '../cad/fea_solver';
import { stepKinematicsAssembly } from '../cad/kinematics';
import { executeMcpToolOnEngineState } from '../cad/mcp_dispatcher';
import {
  executeRemoteWindowsMcpTool,
  NativeBridgeStatus,
  type NativeStlLoadOptions,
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
  bridgeStatus: NativeBridgeStatus;
  isSimulatingPhysics: boolean;
  destructionCache: DestructionCache | null;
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
  handleLoadNativeStlUrl: (
    stlUrl: string,
    label: string,
    options?: NativeStlLoadOptions
  ) => Promise<void>;
  showToast: (text: string, type?: 'success' | 'error') => void;
}

/**
 * Manages CAD operations (MCP tool execution, DAG edits, FEA runs, 60Hz kinematics stepping,
 * workbench navigation, viewport display state/bundles, and reference views capture/persistence).
 */
export function useCadWorkspaceActions({
  parts,
  selectedPartId,
  selectedPart,
  joints,
  materials,
  feaResult,
  physicsFrames,
  quality,
  renderMode,
  activePreset,
  bridgeStatus,
  isSimulatingPhysics,
  destructionCache,
  setParts,
  setSelectedPartId,
  setJoints,
  setMaterials,
  setFeaResult,
  setPhysicsFrames,
  setQuality,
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
  handleLoadNativeStlUrl,
  showToast,
}: UseCadWorkspaceActionsOptions) {
  const [showCadEdges, setShowCadEdges] = useState<boolean>(false);
  const [showReferenceGrid, setShowReferenceGrid] = useState<boolean>(false);
  const [projectionMode, setProjectionMode] =
    useState<ProjectionMode>('perspective');
  const [viewportLayout, setViewportLayout] =
    useState<ViewportLayout>('single');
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

  // 60Hz Live Kinematics Loop (automatically paused when destruction cache is active)
  useEffect(() => {
    if (!isSimulatingPhysics || destructionCache) return;
    const interval = setInterval(() => {
      setParts((prevParts) => {
        const res = stepKinematicsAssembly(prevParts, joints, 1 / 60);
        setJoints(res.updatedJoints);
        return res.updatedParts;
      });
    }, 16);
    return () => clearInterval(interval);
  }, [isSimulatingPhysics, joints, destructionCache, setJoints, setParts]);

  const handleRunFea = useCallback(
    (conditions: FeaBoundaryCondition[]) => {
      const target = parts.find((p) => p.id === selectedPartId) || parts[0];
      if (!target) return;
      const mat = getMaterialById(target.materialId, materials);
      const { result, stressMPa, displacements } = runLinearFeaSolver(
        target,
        mat,
        conditions
      );

      setParts((prev) =>
        prev.map((p) =>
          p.id === target.id
            ? {
                ...p,
                mesh: {
                  ...p.mesh,
                  feaStressMPa: stressMPa,
                  feaDisplacements: displacements,
                },
              }
            : p
        )
      );
      setFeaResult(result);
      setRenderMode('fea_heatmap');
      showToast(
        `МКЭ: макс. σ = ${result.maxVonMisesMPa.toFixed(1)} МПа, запас FoS = ${result.safetyFactor.toFixed(2)}`
      );
    },
    [materials, parts, selectedPartId, setFeaResult, setParts, setRenderMode, showToast]
  );

  const handleExecuteMcpTool = useCallback(
    (toolName: string, params: Record<string, any>) => {
      const t0 = performance.now();
      try {
        const snapshot = {
          parts,
          selectedPartId,
          joints,
          materials,
          feaResult,
          physicsFrames,
          quality,
          renderMode,
          referenceViews: referenceViewsState,
        };
        const { nextState, response, exportedStlBuffer } =
          executeMcpToolOnEngineState(
            snapshot,
            toolName,
            params,
            (opts) => {
              const rich = captureRichFnRef.current?.(opts);
              if (rich) {
                setLastCapturedCadFrame({
                  dataUrl: rich.dataUrl,
                  requestedSlot: rich.requestedSlot,
                  matchedSlot: rich.matchedSlot,
                  width: rich.width,
                  height: rich.height,
                });
                return rich.dataUrl;
              }
              return captureFnRef.current?.(opts) ?? null;
            }
          );

        setParts(nextState.parts);
        setSelectedPartId(nextState.selectedPartId);
        setJoints(nextState.joints);
        setMaterials(nextState.materials);
        setFeaResult(nextState.feaResult);
        setPhysicsFrames(nextState.physicsFrames);
        setQuality(nextState.quality);
        setRenderMode(nextState.renderMode);

        // If connected to local Windows mcp-cad-server.exe daemon, mirror the RPC call in real time
        if (bridgeStatus.mode === 'windows_exe_connected') {
          executeRemoteWindowsMcpTool(
            bridgeStatus.endpointUrl,
            toolName,
            params
          ).catch(() => {
            // Non-blocking sync with local Windows daemon
          });
        }

        if (exportedStlBuffer) {
          triggerDownloadBuffer(
            exportedStlBuffer.buffer,
            exportedStlBuffer.filename
          );
          showToast(
            `Exported ${exportedStlBuffer.filename} (${exportedStlBuffer.buffer.byteLength} bytes)`
          );
        }

        // If import_stl specified a nativeStlUrl, fetch and hydrate the real STL buffer asynchronously
        // onto the specific imported part without overwriting other scene parts or part metadata.
        if (toolName === 'import_stl' && response.native_stl_url) {
          const importedPart = nextState.parts.find(
            (p) => p.id === response.part_id
          );
          void handleLoadNativeStlUrl(
            response.native_stl_url,
            importedPart?.name || response.file_path || 'Imported STL',
            {
              hydratePartId: String(response.part_id),
              materialId:
                importedPart?.materialId ||
                String(params.material || 'steel_1045'),
              materials: nextState.materials,
            }
          );
        }

        const durationMs = Number(
          Math.max(0.8, performance.now() - t0).toFixed(1)
        );
        const execRecord: McpToolExecution = {
          id: `mcp_${Date.now()}`,
          timestamp: new Date().toTimeString().slice(0, 8),
          toolName,
          params,
          response,
          durationMs,
          status: 'success',
        };
        setMcpHistory((prev) => [execRecord, ...prev]);
      } catch (err: any) {
        const durationMs = Number(
          Math.max(0.5, performance.now() - t0).toFixed(1)
        );
        const errMsg = err.message || 'MCP Tool Execution Failed';
        const execRecord: McpToolExecution = {
          id: `mcp_err_${Date.now()}`,
          timestamp: new Date().toTimeString().slice(0, 8),
          toolName,
          params,
          response: { error: errMsg, rollback: 'transactional_state_preserved' },
          durationMs,
          status: 'error',
        };
        setMcpHistory((prev) => [execRecord, ...prev]);
        showToast(`Rollback (${toolName}): ${errMsg}`, 'error');
      }
    },
    [
      bridgeStatus.endpointUrl,
      bridgeStatus.mode,
      feaResult,
      handleLoadNativeStlUrl,
      joints,
      materials,
      parts,
      physicsFrames,
      quality,
      referenceViewsState,
      renderMode,
      selectedPartId,
      setFeaResult,
      setJoints,
      setMaterials,
      setMcpHistory,
      setParts,
      setPhysicsFrames,
      setQuality,
      setRenderMode,
      setSelectedPartId,
      showToast,
    ]
  );

  const handleUpdateDagNodeParams = useCallback(
    (partId: string, nodeId: string, newParams: Record<string, any>) => {
      try {
        setParts((prev) =>
          prev.map((p) => {
            if (p.id !== partId) return p;
            const nextDag = p.dag.map((n) =>
              n.id === nodeId ? { ...n, params: newParams } : n
            );
            const mat = getMaterialById(p.materialId, materials);
            const nextMesh = evaluateFeatureTree(
              nextDag,
              quality,
              mat.density,
              p.mesh
            );
            return { ...p, dag: nextDag, mesh: nextMesh };
          })
        );
      } catch (err: any) {
        showToast(`Invalid parameter rollback: ${err.message}`, 'error');
      }
    },
    [materials, quality, setParts, showToast]
  );

  const handleToggleDagNode = useCallback(
    (partId: string, nodeId: string) => {
      setParts((prev) =>
        prev.map((p) => {
          if (p.id !== partId) return p;
          const nextDag = p.dag.map((n) =>
            n.id === nodeId ? { ...n, enabled: !n.enabled } : n
          );
          const mat = getMaterialById(p.materialId, materials);
          const nextMesh = evaluateFeatureTree(
            nextDag,
            quality,
            mat.density,
            p.mesh
          );
          return { ...p, dag: nextDag, mesh: nextMesh };
        })
      );
    },
    [materials, quality, setParts]
  );

  const handleDeleteDagNode = useCallback(
    (partId: string, nodeId: string) => {
      setParts((prev) =>
        prev.map((p) => {
          if (p.id !== partId || p.dag.length <= 1) return p;
          const nextDag = p.dag.filter((n) => n.id !== nodeId);
          const mat = getMaterialById(p.materialId, materials);
          const nextMesh = evaluateFeatureTree(
            nextDag,
            quality,
            mat.density,
            p.mesh
          );
          return { ...p, dag: nextDag, mesh: nextMesh };
        })
      );
    },
    [materials, quality, setParts]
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
        // If current scene is a multi-part mechanism or empty, load the high-poly ZBrush clay sphere
        if (parts.length !== 1) {
          loadScenePreset('sculpt_clay_sphere', quality);
        }
      } else if (wb === 'fea') {
        // If no FEA result is computed yet on the active part, run a default cantilever check so the user immediately sees stress telemetry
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

  const handleStepPhysics = useCallback(() => {
    setParts((prevParts) => {
      const res = stepKinematicsAssembly(prevParts, joints, 1 / 15);
      setJoints(res.updatedJoints);
      return res.updatedParts;
    });
  }, [joints, setJoints, setParts]);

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

  const sceneBundle: SceneBundle & { onSelectPart: (id: string) => void } = {
    parts,
    joints,
    materials,
    selectedPartId,
    selectedPart,
    onSelectPart: setSelectedPartId,
  };

  const viewportDisplayActions: ViewportDisplayActions = {
    onChangeRenderMode: setRenderMode,
    onToggleCadEdges: () => setShowCadEdges((v) => !v),
    onToggleReferenceGrid: () => setShowReferenceGrid((v) => !v),
    onToggleProjectionMode: () =>
      setProjectionMode((p) =>
        p === 'perspective' ? 'orthographic' : 'perspective'
      ),
    onChangeViewportLayout: setViewportLayout,
    onToggleViewportLayout: () =>
      setViewportLayout((v) => (v === 'single' ? 'quad' : 'single')),
    onFitCamera: () => setFitTrigger((c) => c + 1),
    onChangeQuality,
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
    onReset: () => loadScenePreset(activePreset, quality, renderMode),
    onStep: handleStepPhysics,
  };

  const feaBundle: FeaBundle & {
    onRunQuickFea: NonNullable<FeaBundle['onRunQuickFea']>;
  } = {
    result: feaResult,
    deformScale,
    onChangeDeformScale: setDeformScale,
    onRunAnalysis: handleRunFea,
    onRunQuickFea: (conds, label) => {
      handleRunFea(
        conds || [
          { region: 'min_x', type: 'fixed' },
          { region: 'max_x', type: 'force', forceVector: [0, -1200, 0] },
        ]
      );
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
                mesh: evaluateFeatureTree(p.dag, quality, mat.density, p.mesh),
              }
            : p
        )
      );
    },
    [materials, quality, setParts]
  );

  const handleDefineMaterial = useCallback(
    (mat: MaterialSpec) => setMaterials((prev) => [...prev, mat]),
    [setMaterials]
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
    },
    [setJoints]
  );

  const handleAddJoint = useCallback(
    (j: KinematicJoint) => setJoints((prev) => [...prev, j]),
    [setJoints]
  );

  const handleDeleteJoint = useCallback(
    (jointId: string) =>
      setJoints((prev) => prev.filter((j) => j.id !== jointId)),
    [setJoints]
  );

  return {
    showCadEdges,
    setShowCadEdges,
    showReferenceGrid,
    projectionMode,
    setProjectionMode,
    viewportLayout,
    setViewportLayout,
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
    handleTogglePartVisibility,
    handleAssignMaterial,
    handleDefineMaterial,
    handleUpdateJointMotor,
    handleAddJoint,
    handleDeleteJoint,
  };
}
