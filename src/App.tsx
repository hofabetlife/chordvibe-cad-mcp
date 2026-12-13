import React, { useState, useEffect, useCallback, useRef } from 'react';
import {
  CadPart,
  EngineeringWorkbench,
  FeaSimulationResult,
  KinematicJoint,
  MaterialSpec,
  McpToolExecution,
  PhysicsTrajectoryFrame,
  QualityPreset,
  RenderMode,
} from './types/cad';
import { DEFAULT_MATERIALS, mergeRustMaterials } from './cad/materials';
import { type RightInspectorTab } from './components/CadRightSidebar';
import { PreviewWindowView } from './components/PreviewWindowView';
import { StudioIdeView } from './components/StudioIdeView';
import {
  DEFAULT_BRIDGE_STATUS,
  fetchRustSceneState,
  getWindowsWgpuArtifactUrl,
  GOLDEN_WINDOWS_MAPPINGS,
  type NativeBridgeStatus,
  resolveInitialPresetId,
  subscribeRustSceneEvents,
} from './cad/native_bridge';
import { useDestructionSim } from './hooks/useDestructionSim';
import { useSculpting } from './hooks/useSculpting';
import { useScenePresets } from './hooks/useScenePresets';
import { useLiveSync } from './hooks/useLiveSync';
import { useCadWorkspaceActions } from './hooks/useCadWorkspaceActions';
import { useStudioHotkeys } from './hooks/useStudioHotkeys';

export function App() {
  const [uiMode, setUiMode] = useState<'windows_preview' | 'studio_ide'>(() => {
    if (typeof window !== 'undefined') {
      const viewParam = new URLSearchParams(window.location.search).get('view');
      if (viewParam === 'studio' || viewParam === 'ide') {
        return 'studio_ide';
      }
    }
    return 'windows_preview';
  });
  const [activeWorkbench, setActiveWorkbench] =
    useState<EngineeringWorkbench>('modeling');
  const [showLeftPanel, setShowLeftPanel] = useState<boolean>(() =>
    typeof window === 'undefined' ? true : window.innerWidth >= 1024
  );
  const [showRightPanel, setShowRightPanel] = useState<boolean>(() =>
    typeof window === 'undefined' ? true : window.innerWidth >= 1024
  );
  const [externalInspectorTab] = useState<RightInspectorTab | null>('optimizer');
  const [activePreset, setActivePreset] = useState<string>(() =>
    resolveInitialPresetId(
      typeof window !== 'undefined' ? window.location.search : '',
      'v8_piston'
    )
  );
  const [quality, setQuality] = useState<QualityPreset>('standard');
  const [renderMode, setRenderMode] = useState<RenderMode>('shaded');
  const [fitTrigger, setFitTrigger] = useState<number>(1);
  const [bridgeStatus, setBridgeStatus] =
    useState<NativeBridgeStatus>(DEFAULT_BRIDGE_STATUS);

  const [materials, setMaterials] = useState<MaterialSpec[]>(DEFAULT_MATERIALS);
  const [parts, setParts] = useState<CadPart[]>([]);
  const [selectedPartId, setSelectedPartId] = useState<string>('');
  const [joints, setJoints] = useState<KinematicJoint[]>([]);
  const [physicsFrames, setPhysicsFrames] = useState<PhysicsTrajectoryFrame[]>(
    []
  );
  const [isSimulatingPhysics, setIsSimulatingPhysics] =
    useState<boolean>(false);
  const [feaResult, setFeaResult] = useState<FeaSimulationResult | null>(null);

  const [isHoleModalOpen, setIsHoleModalOpen] = useState<boolean>(false);
  const [isHelixModalOpen, setIsHelixModalOpen] = useState<boolean>(false);
  const [isHelpOpen, setIsHelpOpen] = useState<boolean>(false);
  const [toastBanner, setToastBanner] = useState<{
    type: 'success' | 'error';
    text: string;
  } | null>(null);

  const [mcpHistory, setMcpHistory] = useState<McpToolExecution[]>([
    {
      id: 'init_1',
      timestamp: '00:00:00',
      toolName: 'add_feature_primitive',
      params: {
        part_id: 'spur_gear_1',
        primitive_type: 'spur_gear',
        params: {
          teeth: 20,
          module: 2.0,
          bore_diameter: 0.012,
          keyway_width: 0.004,
        },
      },
      response: { status: 'ok', watertight: true, euler_genus: 1 },
      durationMs: 4.2,
      status: 'success',
    },
  ]);

  const showToast = useCallback(
    (text: string, type: 'success' | 'error' = 'success') => {
      setToastBanner({ text, type });
    },
    []
  );

  useEffect(() => {
    if (!toastBanner) return;
    const t = setTimeout(() => setToastBanner(null), 3500);
    return () => clearTimeout(t);
  }, [toastBanner]);

  const activePresetRef = useRef<string>(activePreset);
  const partsRef = useRef<CadPart[]>(parts);
  const selectedPartIdRef = useRef<string>(selectedPartId);
  const materialsRef = useRef<MaterialSpec[]>(materials);
  const qualityRef = useRef<QualityPreset>(quality);
  const loadScenePresetRef = useRef<
    (presetId: string, q?: QualityPreset, keepRenderMode?: RenderMode) => void
  >(() => {});

  useEffect(() => {
    activePresetRef.current = activePreset;
  }, [activePreset]);
  useEffect(() => {
    partsRef.current = parts;
  }, [parts]);
  useEffect(() => {
    selectedPartIdRef.current = selectedPartId;
  }, [selectedPartId]);
  useEffect(() => {
    materialsRef.current = materials;
  }, [materials]);
  useEffect(() => {
    qualityRef.current = quality;
  }, [quality]);

  // Sync authoritative Rust material palette & subscribe to /api/events channel
  useEffect(() => {
    if (typeof fetch !== 'function' || !bridgeStatus.connectedToWindowsExe) {
      return;
    }
    const ac = new AbortController();
    void fetchRustSceneState(bridgeStatus.endpointUrl, ac.signal)
      .then((state) => {
        if (!ac.signal.aborted && Array.isArray(state.materials)) {
          setMaterials((prev) => mergeRustMaterials(state.materials, prev));
        }
      })
      .catch(() => null);

    const sub = subscribeRustSceneEvents(bridgeStatus.endpointUrl, {
      onStateChanged: () => {
        if (ac.signal.aborted) return;
        void fetchRustSceneState(bridgeStatus.endpointUrl, ac.signal)
          .then((state) => {
            if (!ac.signal.aborted && Array.isArray(state.materials)) {
              setMaterials((prev) => mergeRustMaterials(state.materials, prev));
            }
          })
          .catch(() => null);
      },
    });

    return () => {
      ac.abort();
      sub.close();
    };
  }, [bridgeStatus.connectedToWindowsExe, bridgeStatus.endpointUrl]);

  const destructionSim = useDestructionSim({
    parts,
    joints,
    materials,
    quality,
    activePreset,
    bridgeStatus,
    setIsSimulatingPhysics,
    setUiMode,
    setActiveWorkbench,
    onLoadScenePreset: (id, q) => loadScenePresetRef.current(id, q),
    showToast,
  });

  const sculpting = useSculpting({
    parts,
    selectedPartId,
    materials,
    quality,
    bridgeStatus,
    setParts,
    setActivePreset,
    onLoadScenePreset: (id, q) => loadScenePresetRef.current(id, q),
    showToast,
  });

  const scenePresets = useScenePresets({
    activePreset,
    setActivePreset,
    endpointUrl: bridgeStatus.endpointUrl,
    parts,
    partsRef,
    materials,
    materialsRef,
    quality,
    renderMode,
    setParts,
    setSelectedPartId,
    setJoints,
    setFeaResult,
    setIsSimulatingPhysics,
    setQuality,
    setRenderMode,
    setFitTrigger,
    onResetDestructionOnPreset: destructionSim.resetForPresetLoad,
    onClearSculptStacks: sculpting.clearSculptStacks,
    showToast,
  });

  loadScenePresetRef.current = scenePresets.loadScenePreset;

  const liveSync = useLiveSync({
    bridgeStatus,
    setBridgeStatus,
    quality,
    activePresetRef,
    partsRef,
    selectedPartIdRef,
    materialsRef,
    qualityRef,
    followLiveFrameRef: destructionSim.followLiveFrameRef,
    liveFemStatusRef: destructionSim.liveFemStatusRef,
    rustAccuracyLevel: destructionSim.rustAccuracyLevel,
    setRustAccuracyLevel: destructionSim.setRustAccuracyLevel,
    setNativeBakeError: destructionSim.setNativeBakeError,
    setActivePreset,
    setIsSimulatingPhysics,
    setParts,
    setSelectedPartId,
    setJoints,
    setMaterials,
    setFeaResult,
    setMcpHistory,
    setFitTrigger,
    setDestructionConfig: destructionSim.setDestructionConfig,
    setDestructionCache: destructionSim.setDestructionCache,
    setDestructionFrame: destructionSim.setDestructionFrame,
    setIsPlayingDestruction: destructionSim.setIsPlayingDestruction,
    setIsDestructionCacheStale: destructionSim.setIsDestructionCacheStale,
    setDestructionFieldMode: destructionSim.setDestructionFieldMode,
    setLiveFemStatus: destructionSim.setLiveFemStatus,
    setBakeProgressPct: destructionSim.setBakeProgressPct,
    setBakeStageLabel: destructionSim.setBakeStageLabel,
    setFollowLiveFrame: destructionSim.setFollowLiveFrame,
    loadScenePreset: scenePresets.loadScenePreset,
    showToast,
  });

  const selectedPart = parts.find((p) => p.id === selectedPartId) || parts[0];

  const cadActions = useCadWorkspaceActions({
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
    destructionCache: destructionSim.destructionCache,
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
    onChangeQuality: scenePresets.handleChangeQuality,
    setMcpHistory,
    setIsHoleModalOpen,
    setIsHelixModalOpen,
    loadScenePreset: scenePresets.loadScenePreset,
    handleLoadNativeStlUrl: scenePresets.handleLoadNativeStlUrl,
    showToast,
  });

  useStudioHotkeys({
    destructionCache: destructionSim.destructionCache,
    onCycleQuality: scenePresets.cycleQualityPreset,
    onTogglePlayDestruction: destructionSim.handleTogglePlayDestruction,
    onToggleSimulatingPhysics: () => setIsSimulatingPhysics((prev) => !prev),
    onStepDestructionFrame: destructionSim.handleStepDestructionFrame,
    onToggleProjectionMode: () =>
      cadActions.setProjectionMode((prev) =>
        prev === 'perspective' ? 'orthographic' : 'perspective'
      ),
    onFitCamera: () => setFitTrigger((c) => c + 1),
    onToggleUiMode: () =>
      setUiMode((prev) =>
        prev === 'windows_preview' ? 'studio_ide' : 'windows_preview'
      ),
    onToggleViewportLayout: () =>
      cadActions.setViewportLayout((prev) =>
        prev === 'single' ? 'quad' : 'single'
      ),
    onChangeRenderMode: setRenderMode,
    onToggleHelp: () => setIsHelpOpen((prev) => !prev),
  });

  const activeWindowsArtifactUrl = getWindowsWgpuArtifactUrl(
    activePreset,
    renderMode
  );
  const hasCompiledStlMapping = Boolean(
    GOLDEN_WINDOWS_MAPPINGS[activePreset]?.compiledStlUrl
  );

  if (uiMode === 'windows_preview') {
    return (
      <PreviewWindowView
        activePreset={activePreset}
        liveSnapshot={liveSync.liveSnapshot}
        liveSyncEnabled={liveSync.liveSyncEnabled}
        renderMode={renderMode}
        projectionMode={cadActions.projectionMode}
        viewportLayout={cadActions.viewportLayout}
        showCadEdges={cadActions.showCadEdges}
        quality={quality}
        isSimulatingPhysics={isSimulatingPhysics}
        hasCompiledStlMapping={hasCompiledStlMapping}
        useCompiledRustStl={scenePresets.useCompiledRustStl}
        parts={parts}
        selectedPart={selectedPart}
        selectedPartId={selectedPartId}
        fitTrigger={fitTrigger}
        activeWindowsArtifactUrl={activeWindowsArtifactUrl}
        isHelpOpen={isHelpOpen}
        toastBanner={toastBanner}
        sceneBundle={cadActions.sceneBundle}
        viewportDisplayActions={cadActions.viewportDisplayActions}
        feaBundle={cadActions.feaBundle}
        viewportDestructionProps={destructionSim.viewportDestructionProps}
        viewportCallbacks={cadActions.viewportCallbacks}
        referenceViewsBundle={cadActions.referenceViewsBundle}
        destructionBakeState={destructionSim.destructionBakeState}
        destructionPlaybackState={destructionSim.destructionPlaybackState}
        destructionVisualState={destructionSim.destructionVisualState}
        destructionActions={destructionSim.destructionActions}
        captureFnRef={cadActions.captureFnRef}
        onSelectPreset={liveSync.handleUserSelectPreset}
        onChangeRenderMode={setRenderMode}
        onToggleProjectionMode={() =>
          cadActions.setProjectionMode((prev) =>
            prev === 'perspective' ? 'orthographic' : 'perspective'
          )
        }
        onToggleSimulatingPhysics={() =>
          setIsSimulatingPhysics((prev) => !prev)
        }
        onFitCamera={() => setFitTrigger((c) => c + 1)}
        onChangeQuality={scenePresets.handleChangeQuality}
        onToggleCadEdges={() => cadActions.setShowCadEdges((v) => !v)}
        onToggleLiveSync={liveSync.handleToggleLiveSync}
        onToggleRustStlSource={scenePresets.handleToggleRustStlSource}
        onExecuteMcpTool={cadActions.handleExecuteMcpTool}
        onOpenHelp={() => setIsHelpOpen(true)}
        onCloseHelp={() => setIsHelpOpen(false)}
        onOpenSculptingMode={cadActions.handleOpenSculptingMode}
        onOpenDestructionMode={destructionSim.handleOpenDestructionMode}
        onSwitchToStudioIde={() => setUiMode('studio_ide')}
        onBakeDestructionCache={destructionSim.handleBakeDestructionCache}
        showToast={showToast}
      />
    );
  }

  return (
    <StudioIdeView
      activeWorkbench={activeWorkbench}
      activePreset={activePreset}
      quality={quality}
      renderMode={renderMode}
      showCadEdges={cadActions.showCadEdges}
      showReferenceGrid={cadActions.showReferenceGrid}
      projectionMode={cadActions.projectionMode}
      viewportLayout={cadActions.viewportLayout}
      parts={parts}
      selectedPart={selectedPart}
      selectedPartId={selectedPartId}
      materials={materials}
      joints={joints}
      showLeftPanel={showLeftPanel}
      showRightPanel={showRightPanel}
      externalInspectorTab={externalInspectorTab}
      liveSyncEnabled={liveSync.liveSyncEnabled}
      liveSyncConnected={liveSync.liveSyncConnected}
      liveSnapshot={liveSync.liveSnapshot}
      isSimulatingPhysics={isSimulatingPhysics}
      fps={cadActions.fps}
      activeToolsCount={bridgeStatus.activeToolsCount}
      fitTrigger={fitTrigger}
      activeWindowsArtifactUrl={activeWindowsArtifactUrl}
      hasCompiledStlMapping={hasCompiledStlMapping}
      useCompiledRustStl={scenePresets.useCompiledRustStl}
      mcpHistory={mcpHistory}
      isHoleModalOpen={isHoleModalOpen}
      isHelixModalOpen={isHelixModalOpen}
      isHelpOpen={isHelpOpen}
      toastBanner={toastBanner}
      sceneBundle={cadActions.sceneBundle}
      viewportDisplayActions={cadActions.viewportDisplayActions}
      viewportCallbacks={cadActions.viewportCallbacks}
      physicsBundle={cadActions.physicsBundle}
      feaBundle={cadActions.feaBundle}
      destructionBundle={destructionSim.destructionBundle}
      destructionBakeState={destructionSim.destructionBakeState}
      destructionPlaybackState={destructionSim.destructionPlaybackState}
      destructionVisualState={destructionSim.destructionVisualState}
      destructionActions={destructionSim.destructionActions}
      viewportDestructionProps={destructionSim.viewportDestructionProps}
      rustBridgeBundle={liveSync.rustBridgeBundle}
      sculptingBundle={sculpting.sculptingBundle}
      referenceViewsBundle={cadActions.referenceViewsBundle}
      captureFnRef={cadActions.captureFnRef}
      onSelectWorkbench={cadActions.handleSelectWorkbench}
      onSelectPresetFromDropdown={liveSync.handleUserSelectPreset}
      onSelectPresetDirect={scenePresets.loadScenePreset}
      onChangeQuality={scenePresets.handleChangeQuality}
      onImportStlFile={scenePresets.handleImportStlFile}
      onLoadNativeStlUrl={scenePresets.handleLoadNativeStlUrl}
      onToggleLeftPanel={() =>
        setShowLeftPanel((v) => {
          const next = !v;
          if (next && typeof window !== 'undefined' && window.innerWidth < 1024) {
            setShowRightPanel(false);
          }
          return next;
        })
      }
      onToggleRightPanel={() =>
        setShowRightPanel((v) => {
          const next = !v;
          if (next && typeof window !== 'undefined' && window.innerWidth < 1024) {
            setShowLeftPanel(false);
          }
          return next;
        })
      }
      onSwitchToPreviewWindow={() => setUiMode('windows_preview')}
      onOpenHelp={() => setIsHelpOpen(true)}
      onCloseHelp={() => setIsHelpOpen(false)}
      onToggleLiveSync={liveSync.handleToggleLiveSync}
      onExecuteMcpTool={cadActions.handleExecuteMcpTool}
      onAddPrimitive={scenePresets.handleAddPrimitive}
      onOpenCutHoleModal={() => setIsHoleModalOpen(true)}
      onCloseCutHoleModal={() => setIsHoleModalOpen(false)}
      onSubmitCutHole={cadActions.handleCutHoleSubmit}
      onOpenHelicalModal={() => setIsHelixModalOpen(true)}
      onCloseHelicalModal={() => setIsHelixModalOpen(false)}
      onSubmitCutHelix={cadActions.handleCutHelixSubmit}
      onApplyTwoHoleCsgChain={cadActions.handleApplyTwoHoleCsgChain}
      onToggleRustStlSource={scenePresets.handleToggleRustStlSource}
      onSelectPart={setSelectedPartId}
      onTogglePartVisibility={cadActions.handleTogglePartVisibility}
      onUpdateDagNodeParams={cadActions.handleUpdateDagNodeParams}
      onToggleDagNode={cadActions.handleToggleDagNode}
      onDeleteDagNode={cadActions.handleDeleteDagNode}
      onAssignMaterial={cadActions.handleAssignMaterial}
      onDefineMaterial={cadActions.handleDefineMaterial}
      onUpdateJointMotor={cadActions.handleUpdateJointMotor}
      onAddJoint={cadActions.handleAddJoint}
      onDeleteJoint={cadActions.handleDeleteJoint}
      showToast={showToast}
    />
  );
}
export default App;
