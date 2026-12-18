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
import {
  resolveInitialUiMode,
  toggleResponsiveSidePanel,
  useInitialStudioSession,
  useProjectSessionPersistence,
} from './hooks/useProjectSessionPersistence';
import type { StudioWorkspaceSession } from './cad/project_persistence';

export function App() {
  const initialSession = useInitialStudioSession();

  const [uiMode, setUiMode] = useState<'windows_preview' | 'studio_ide'>(() =>
    resolveInitialUiMode(initialSession)
  );
  const [activeWorkbench, setActiveWorkbench] = useState<EngineeringWorkbench>(() => initialSession?.activeWorkbench ?? 'modeling');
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
      initialSession?.activePreset ?? 'v8_piston'
    )
  );
  const [quality, setQuality] = useState<QualityPreset>(
    initialSession?.quality ?? 'standard'
  );
  const [renderMode, setRenderMode] = useState<RenderMode>(
    initialSession?.renderMode ?? 'shaded'
  );
  const [fitTrigger, setFitTrigger] = useState<number>(1);
  const [bridgeStatus, setBridgeStatus] =
    useState<NativeBridgeStatus>(DEFAULT_BRIDGE_STATUS);

  const [materials, setMaterials] = useState<MaterialSpec[]>(DEFAULT_MATERIALS);
  const [parts, setParts] = useState<CadPart[]>([]);
  const [selectedPartId, setSelectedPartId] = useState<string>(
    initialSession?.selectedPartId ?? ''
  );
  const [joints, setJoints] = useState<KinematicJoint[]>([]);
  const [physicsFrames, setPhysicsFrames] = useState<PhysicsTrajectoryFrame[]>([]);
  const [isSimulatingPhysics, setIsSimulatingPhysics] = useState<boolean>(false);
  const [feaResult, setFeaResult] = useState<FeaSimulationResult | null>(null);

  const [isHoleModalOpen, setIsHoleModalOpen] = useState<boolean>(false);
  const [isHelixModalOpen, setIsHelixModalOpen] = useState<boolean>(false);
  const [isHelpOpen, setIsHelpOpen] = useState<boolean>(false);
  const [toastBanner, setToastBanner] = useState<{
    type: 'success' | 'error';
    text: string;
  } | null>(null);

  const [mcpHistory, setMcpHistory] = useState<McpToolExecution[]>([]);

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
  const renderModeRef = useRef<RenderMode>(renderMode);
  const loadScenePresetRef = useRef<
    (presetId: string, q?: QualityPreset, keepRenderMode?: RenderMode) => void
  >(() => {});

  activePresetRef.current = activePreset;
  partsRef.current = parts;
  selectedPartIdRef.current = selectedPartId;
  materialsRef.current = materials;
  qualityRef.current = quality;
  renderModeRef.current = renderMode;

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

  const applyWorkspaceMetaRef = useRef<
    (meta: Partial<StudioWorkspaceSession>, markHydrated?: boolean) => void
  >(() => {});
  const clearSceneRef = useRef<() => Promise<void>>(async () => {});

  const liveSync = useLiveSync({
    bridgeStatus, setBridgeStatus, quality, activePresetRef, partsRef, selectedPartIdRef,
    materialsRef, qualityRef, renderModeRef,
    followLiveFrameRef: destructionSim.followLiveFrameRef,
    liveFemStatusRef: destructionSim.liveFemStatusRef,
    rustAccuracyLevel: destructionSim.rustAccuracyLevel,
    setRustAccuracyLevel: destructionSim.setRustAccuracyLevel,
    setNativeBakeError: destructionSim.setNativeBakeError,
    setActivePreset, setRenderMode, setIsSimulatingPhysics, setParts, setSelectedPartId,
    setJoints, setMaterials, setFeaResult, setMcpHistory, setFitTrigger,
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
    onClearScene: () => clearSceneRef.current(),
    onRestoreSessionMeta: (s) => applyWorkspaceMetaRef.current(s, true),
    showToast,
  });

  const selectedPart = parts.find((p) => p.id === selectedPartId) || parts[0];

  const cadActions = useCadWorkspaceActions({
    parts, selectedPartId, selectedPart, joints, materials, feaResult, physicsFrames,
    quality, renderMode, activePreset, uiMode, activeWorkbench,
    liveSyncEnabled: liveSync.liveSyncEnabled,
    initialSession, bridgeStatus, isSimulatingPhysics,
    destructionCache: destructionSim.destructionCache,
    livePhysicsSimulation: liveSync.livePhysicsSimulation,
    setParts, setSelectedPartId, setJoints, setMaterials, setFeaResult, setPhysicsFrames,
    setQuality, setRenderMode, setUiMode, setActiveWorkbench, setActivePreset,
    setIsSimulatingPhysics, setFitTrigger, setMcpHistory, setIsHoleModalOpen, setIsHelixModalOpen,
    onChangeQuality: scenePresets.handleChangeQuality,
    loadScenePreset: scenePresets.loadScenePreset,
    onCancelPendingPresetLoads: scenePresets.cancelPendingPresetLoads,
    onResetDestructionOnClear: () => destructionSim.resetForPresetLoad({ subMode: 'kinematics' }),
    onClearSculptStacks: sculpting.clearSculptStacks,
    onClearLiveSyncState: liveSync.clearLiveSyncState,
    handleLoadNativeStlUrl: scenePresets.handleLoadNativeStlUrl,
    refreshFromLiveSyncNow: liveSync.refreshFromLiveSyncNow,
    onApplyLoadedWorkspaceMeta: (meta) => applyWorkspaceMetaRef.current(meta),
    showToast,
  });

  const { applyWorkspaceMeta } = useProjectSessionPersistence({
    uiMode, activeWorkbench, activePreset, quality, renderMode,
    projectionMode: cadActions.projectionMode,
    viewportLayout: cadActions.viewportLayout,
    showCadEdges: cadActions.showCadEdges,
    showReferenceGrid: cadActions.showReferenceGrid,
    showForceVectors: cadActions.showForceVectors,
    selectedPartId,
    liveSyncEnabled: liveSync.liveSyncEnabled,
    destructionFieldMode: destructionSim.destructionVisualState.fieldMode,
    destructionFrame: destructionSim.destructionBakeState.currentFrame,
    selectedPartIdRef,
    setUiMode, setActiveWorkbench, setQuality, setRenderMode, setSelectedPartId,
    setProjectionMode: cadActions.setProjectionMode,
    setViewportLayout: cadActions.setViewportLayout,
      setShowCadEdges: cadActions.setShowCadEdges,
      setShowReferenceGrid: cadActions.setShowReferenceGrid,
      setShowForceVectors: cadActions.setShowForceVectors,
    });
  applyWorkspaceMetaRef.current = applyWorkspaceMeta;
  clearSceneRef.current = cadActions.handleClearScene;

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
        livePhysicsSimulation={liveSync.livePhysicsSimulation}
        livePhysicsTimeSec={cadActions.livePhysicsTimeSec}
        onSeekLivePhysicsTime={cadActions.handleSeekLivePhysicsTime}
        onResetLivePhysics={cadActions.handleResetLivePhysics}
        renderMode={renderMode}
        projectionMode={cadActions.projectionMode}
        viewportLayout={cadActions.viewportLayout}
        showCadEdges={cadActions.showCadEdges}
        showForceVectors={cadActions.showForceVectors}
        sectionPlane={cadActions.sectionPlane}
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
        onToggleProjectionMode={() => cadActions.setProjectionMode((p) => (p === 'perspective' ? 'orthographic' : 'perspective'))}
        onToggleSimulatingPhysics={() => setIsSimulatingPhysics((prev) => !prev)}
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
        onClearScene={() => void cadActions.handleClearScene()}
        onSaveProject={() => void cadActions.handleSaveProjectFile()}
        onLoadProjectFile={(file) => void cadActions.handleLoadProjectFile(file)}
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
      showForceVectors={cadActions.showForceVectors}
      projectionMode={cadActions.projectionMode}
      viewportLayout={cadActions.viewportLayout}
      sectionPlane={cadActions.sectionPlane}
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
      livePhysicsSimulation={liveSync.livePhysicsSimulation}
      livePhysicsTimeSec={cadActions.livePhysicsTimeSec}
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
      onToggleLeftPanel={() => toggleResponsiveSidePanel(setShowLeftPanel, setShowRightPanel)}
      onToggleRightPanel={() => toggleResponsiveSidePanel(setShowRightPanel, setShowLeftPanel)}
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
      onClearScene={() => void cadActions.handleClearScene()}
      onSaveProject={() => void cadActions.handleSaveProjectFile()}
      onLoadProjectFile={(file) => void cadActions.handleLoadProjectFile(file)}
      showToast={showToast}
    />
  );
}
export default App;
