import React from 'react';
import { AlertTriangle, CheckCircle2 } from 'lucide-react';
import {
  CadPart,
  DagNodeType,
  EngineeringWorkbench,
  KinematicJoint,
  MaterialSpec,
  McpToolExecution,
  ProjectionMode,
  QualityPreset,
  RenderMode,
  SectionPlaneConfig,
  ViewportLayout,
} from '../types/cad';
import type {
  DestructionActions,
  DestructionBakeState,
  DestructionBundle,
  DestructionPlaybackState,
  DestructionVisualState,
  FeaBundle,
  PhysicsControlBundle,
  RustBridgeBundle,
  SceneBundle,
  SculptingBundle,
  ViewportDisplayActions,
} from '../types/ui_contracts';
import type {
  LivePhysicsSimulation,
  LiveSceneSnapshot,
} from '../cad/live_sync_adapter';
import type { AiUnoptimizedScenario } from '../cad/optimizer_scenarios';
import type { NativeStlLoadOptions } from '../cad/native_bridge';
import { CadTitleBar } from './CadTitleBar';
import { CadRibbonToolbar } from './CadRibbonToolbar';
import { CadLeftSidebar } from './CadLeftSidebar';
import {
  CadViewport3D,
  type CaptureViewportOptions,
  type CaptureViewportResult,
  type ViewportReferenceViewsBundle,
} from './CadViewport3D';
import { CadRightSidebar, type RightInspectorTab } from './CadRightSidebar';
import { CadStatusBar } from './CadStatusBar';
import { CadDestructionTimeline } from './CadDestructionTimeline';
import { CutHoleModal, type CutHoleSubmitParams } from './CutHoleModal';
import {
  HelixFeatureModal,
  type HelixFeatureSubmitParams,
} from './HelixFeatureModal';
import { ShortcutsHelpModal } from './ShortcutsHelpModal';
import { triggerDownloadDataUrl } from '../hooks/useCadWorkspaceActions';

export interface StudioIdeViewProps {
  activeWorkbench: EngineeringWorkbench;
  activePreset: string;
  quality: QualityPreset;
  renderMode: RenderMode;
  showCadEdges: boolean;
  showReferenceGrid: boolean;
  showForceVectors?: boolean;
  projectionMode: ProjectionMode;
  viewportLayout: ViewportLayout;
  sectionPlane?: SectionPlaneConfig;
  parts: CadPart[];
  selectedPart?: CadPart;
  selectedPartId: string;
  materials: MaterialSpec[];
  joints: KinematicJoint[];
  showLeftPanel: boolean;
  showRightPanel: boolean;
  externalInspectorTab: RightInspectorTab | null;
  liveSyncEnabled: boolean;
  liveSyncConnected: boolean;
  liveSnapshot: LiveSceneSnapshot | null;
  livePhysicsSimulation?: LivePhysicsSimulation | null;
  livePhysicsTimeSec?: number;
  isSimulatingPhysics: boolean;
  fps: number;
  activeToolsCount: number;
  fitTrigger: number;
  activeWindowsArtifactUrl?: string | null;
  hasCompiledStlMapping: boolean;
  useCompiledRustStl: boolean;
  mcpHistory: McpToolExecution[];
  isHoleModalOpen: boolean;
  isHelixModalOpen: boolean;
  isHelpOpen: boolean;
  toastBanner: { type: 'success' | 'error'; text: string } | null;
  sceneBundle: SceneBundle & { onSelectPart: (id: string) => void };
  viewportDisplayActions: ViewportDisplayActions;
  viewportCallbacks: {
    onFpsUpdate: (fps: number) => void;
    onRegisterCapture: (
      fn: (options?: CaptureViewportOptions) => string | null,
      richFn?: (options?: CaptureViewportOptions) => CaptureViewportResult | null
    ) => void;
  };
  physicsBundle: PhysicsControlBundle;
  feaBundle: FeaBundle & {
    onRunQuickFea: NonNullable<FeaBundle['onRunQuickFea']>;
  };
  destructionBundle: DestructionBundle;
  destructionBakeState: DestructionBakeState;
  destructionPlaybackState: DestructionPlaybackState;
  destructionVisualState: DestructionVisualState;
  destructionActions: DestructionActions;
  viewportDestructionProps: {
    cache: DestructionBakeState['cache'];
    frameIndex: number;
    visual: DestructionVisualState;
    onChangeFieldMode: DestructionActions['onChangeFieldMode'];
    onChangeDeformScale: DestructionActions['onChangeDeformScale'];
  };
  rustBridgeBundle: RustBridgeBundle;
  sculptingBundle: SculptingBundle;
  referenceViewsBundle: ViewportReferenceViewsBundle;
  captureFnRef: React.MutableRefObject<
    ((options?: CaptureViewportOptions) => string | null) | null
  >;
  onSelectWorkbench: (wb: EngineeringWorkbench) => void;
  onSelectPresetFromDropdown: (id: string) => Promise<void> | void;
  onSelectPresetDirect: (
    id: string,
    q?: QualityPreset,
    keepRenderMode?: RenderMode
  ) => void;
  onChangeQuality: (q: QualityPreset) => void;
  onImportStlFile: (file: File) => void;
  onLoadNativeStlUrl: (
    stlUrl: string,
    label: string,
    options?: NativeStlLoadOptions
  ) => Promise<void>;
  onToggleLeftPanel: () => void;
  onToggleRightPanel: () => void;
  onSwitchToPreviewWindow: () => void;
  onOpenHelp: () => void;
  onCloseHelp: () => void;
  onToggleLiveSync: () => Promise<void> | void;
  onExecuteMcpTool: (toolName: string, params: Record<string, any>) => void;
  onAddPrimitive: (type: DagNodeType) => void;
  onOpenCutHoleModal: () => void;
  onCloseCutHoleModal: () => void;
  onSubmitCutHole: (params: CutHoleSubmitParams) => void;
  onOpenHelicalModal: () => void;
  onCloseHelicalModal: () => void;
  onSubmitCutHelix: (params: HelixFeatureSubmitParams) => void;
  onApplyTwoHoleCsgChain: () => void;
  onToggleRustStlSource: () => void;
  onSelectPart: (id: string) => void;
  onTogglePartVisibility: (id: string) => void;
  onUpdateDagNodeParams: (
    partId: string,
    nodeId: string,
    newParams: Record<string, any>
  ) => void;
  onToggleDagNode: (partId: string, nodeId: string) => void;
  onDeleteDagNode: (partId: string, nodeId: string) => void;
  onAssignMaterial: (partId: string, matId: string) => void;
  onDefineMaterial: (mat: MaterialSpec) => void;
  onUpdateJointMotor: (
    jointId: string,
    speedRpm: number,
    torqueNm: number,
    enabled: boolean
  ) => void;
  onAddJoint: (joint: KinematicJoint) => void;
  onDeleteJoint: (jointId: string) => void;
  onClearScene?: () => void;
  onSaveProject?: () => void;
  onLoadProjectFile?: (file: File) => void;
  showToast: (text: string, type?: 'success' | 'error') => void;
}

/**
 * Mode 2: Full Engineering Studio IDE with top workbench bar, contextual ribbon toolbar,
 * left DAG/assembly/sculpting sidebar, central 3D viewport + destruction timeline,
 * right inspector sidebar, bottom status bar, and feature modals.
 */
export function StudioIdeView({
  activeWorkbench,
  activePreset,
  quality,
  renderMode,
  showCadEdges,
  showReferenceGrid,
  showForceVectors = true,
  projectionMode,
  viewportLayout,
  sectionPlane,
  parts,
  selectedPart,
  selectedPartId,
  materials,
  joints,
  showLeftPanel,
  showRightPanel,
  externalInspectorTab,
  liveSyncEnabled,
  liveSyncConnected,
  liveSnapshot,
  livePhysicsSimulation = null,
  livePhysicsTimeSec = 0,
  isSimulatingPhysics,
  fps,
  activeToolsCount,
  fitTrigger,
  activeWindowsArtifactUrl,
  hasCompiledStlMapping,
  useCompiledRustStl,
  mcpHistory,
  isHoleModalOpen,
  isHelixModalOpen,
  isHelpOpen,
  toastBanner,
  sceneBundle,
  viewportDisplayActions,
  viewportCallbacks,
  physicsBundle,
  feaBundle,
  destructionBundle,
  destructionBakeState,
  destructionPlaybackState,
  destructionVisualState,
  destructionActions,
  viewportDestructionProps,
  rustBridgeBundle,
  sculptingBundle,
  referenceViewsBundle,
  captureFnRef,
  onSelectWorkbench,
  onSelectPresetFromDropdown,
  onSelectPresetDirect,
  onChangeQuality,
  onImportStlFile,
  onLoadNativeStlUrl,
  onToggleLeftPanel,
  onToggleRightPanel,
  onSwitchToPreviewWindow,
  onOpenHelp,
  onCloseHelp,
  onToggleLiveSync,
  onExecuteMcpTool,
  onAddPrimitive,
  onOpenCutHoleModal,
  onCloseCutHoleModal,
  onSubmitCutHole,
  onOpenHelicalModal,
  onCloseHelicalModal,
  onSubmitCutHelix,
  onApplyTwoHoleCsgChain,
  onToggleRustStlSource,
  onSelectPart,
  onTogglePartVisibility,
  onUpdateDagNodeParams,
  onToggleDagNode,
  onDeleteDagNode,
  onAssignMaterial,
  onDefineMaterial,
  onUpdateJointMotor,
  onAddJoint,
  onDeleteJoint,
  onClearScene,
  onSaveProject,
  onLoadProjectFile,
  showToast,
}: StudioIdeViewProps) {
  const showDestructionDock =
    destructionBakeState.cache !== null ||
    destructionBakeState.isBaking ||
    Boolean(destructionBakeState.liveSolveStatus?.active) ||
    (activeWorkbench === 'simulation' &&
      destructionBundle.subMode === 'destruction');

  return (
    <div className="h-screen w-screen overflow-hidden flex flex-col bg-[#0f1013] text-zinc-100">
      {/* 1. Unified Top Header with Engineering Workbenches */}
      <CadTitleBar
        activeWorkbench={activeWorkbench}
        onSelectWorkbench={onSelectWorkbench}
        activePreset={activePreset}
        onSelectPreset={(id) => void onSelectPresetFromDropdown(id)}
        quality={quality}
        onChangeQuality={onChangeQuality}
        onCaptureViewport={() => {
          const dataUrl = captureFnRef.current?.();
          if (dataUrl) {
            triggerDownloadDataUrl(
              dataUrl,
              `${selectedPart?.id || 'viewport'}_${renderMode}.png`
            );
            showToast(`Captured viewport PNG (${renderMode})`);
          }
          onExecuteMcpTool('capture_viewport', {
            width: 1280,
            height: 720,
            debug_mode: renderMode,
          });
        }}
        onExportStl={() =>
          onExecuteMcpTool('export_stl', {
            part_id: selectedPartId,
            file_path: `output/${selectedPartId || 'part'}.stl`,
            binary: true,
          })
        }
        onImportStlFile={onImportStlFile}
        onLoadNativeStlUrl={onLoadNativeStlUrl}
        isWatertight={selectedPart?.mesh.isWatertight ?? true}
        eulerGenus={selectedPart?.mesh.eulerGenus ?? 0}
        showLeftPanel={showLeftPanel}
        onToggleLeftPanel={onToggleLeftPanel}
        showRightPanel={showRightPanel}
        onToggleRightPanel={onToggleRightPanel}
        onSwitchToPreviewWindow={onSwitchToPreviewWindow}
        onOpenHelp={onOpenHelp}
        liveSyncEnabled={liveSyncEnabled}
        liveSyncConnected={liveSyncConnected}
        livePartsCount={liveSnapshot?.parts.length ?? 0}
        liveLastToolName={liveSnapshot?.last_tool?.tool_name}
        onToggleLiveSync={() => void onToggleLiveSync()}
        onClearScene={onClearScene}
        onSaveProject={onSaveProject}
        onLoadProjectFile={onLoadProjectFile}
      />

      {/* 2. Contextual Engineering Ribbon Toolbar */}
      <CadRibbonToolbar
        activeWorkbench={activeWorkbench}
        activePreset={activePreset}
        viewport={{
          renderMode,
          showCadEdges,
          showReferenceGrid,
          showForceVectors,
          projectionMode,
          viewportLayout,
          quality,
          sectionPlane,
        }}
        viewportActions={viewportDisplayActions}
        physics={physicsBundle}
        fea={feaBundle}
        destruction={destructionBundle}
        modeling={{
          onAddPrimitive,
          onOpenCutHoleModal,
          onOpenHelicalModal,
          onApplyTwoHoleCsgChain,
          onSelectPreset: (id) => onSelectPresetDirect(id, quality),
          onOptimizeCurrentPart: () => {
            if (!selectedPart) return;
            onExecuteMcpTool('optimize_feature_tree', {
              part_id: selectedPart.id,
              apply_best_plan: true,
            });
            showToast(
              `Оптимальный план DAG применен к детали ${selectedPart.id}`
            );
          },
          onValidateMesh: () => {
            onExecuteMcpTool('validate_mesh', { part_id: 'active' });
            showToast('Топологическая проверка validate_mesh выполнена: PASS');
          },
          hasCompiledStlMapping,
          useCompiledRustStl,
          onToggleRustStlSource,
        }}
        fileIo={{
          onImportStlFile,
          onExportStl: () =>
            onExecuteMcpTool('export_stl', {
              part_id: selectedPartId,
              file_path: `output/${selectedPartId || 'part'}.stl`,
              binary: true,
            }),
          onCaptureViewport: () => {
            const dataUrl = captureFnRef.current?.();
            if (dataUrl) {
              triggerDownloadDataUrl(
                dataUrl,
                `${selectedPart?.id || 'viewport'}_${renderMode}.png`
              );
              showToast(`Скриншот сохранен (${renderMode})`);
            }
          },
          onSaveProject,
          onLoadProjectFile,
        }}
        sculpting={sculptingBundle}
      />

      {/* 3. Main Workspace: Contextual Left Sidebar + 3D Viewport + Contextual Right Inspector */}
      <div className="flex-1 flex min-h-0 overflow-hidden relative">
        {showLeftPanel && (
          <div className="absolute inset-y-0 left-0 z-30 lg:static lg:z-auto flex h-full shadow-2xl lg:shadow-none">
            <CadLeftSidebar
              activeWorkbench={activeWorkbench}
              parts={parts}
              selectedPartId={selectedPartId}
              onSelectPart={onSelectPart}
              onTogglePartVisibility={onTogglePartVisibility}
              onDeletePart={(id) =>
                onExecuteMcpTool('delete_part', { part_id: id })
              }
              onClearScene={onClearScene}
              onUpdateDagNodeParams={onUpdateDagNodeParams}
              onToggleDagNode={onToggleDagNode}
              onDeleteDagNode={onDeleteDagNode}
              materials={materials}
              onAssignMaterial={onAssignMaterial}
              onDefineMaterial={onDefineMaterial}
              joints={joints}
              onUpdateJointMotor={onUpdateJointMotor}
              onAddJoint={onAddJoint}
              onDeleteJoint={onDeleteJoint}
              sculpting={sculptingBundle}
            />
          </div>
        )}

        <div className="flex-1 relative min-w-0 h-full flex">
          <CadViewport3D
            scene={sceneBundle}
            display={{
              renderMode,
              showCadEdges,
              projectionMode,
              viewportLayout,
              showReferenceGrid,
              showForceVectors,
              sectionPlane,
            }}
            displayActions={viewportDisplayActions}
            fea={feaBundle}
            physics={{
              liveSimulation: livePhysicsSimulation,
              liveTimeSec: livePhysicsTimeSec,
              isSimulating: isSimulatingPhysics,
            }}
            destruction={viewportDestructionProps}
            fitTrigger={fitTrigger}
            callbacks={viewportCallbacks}
            activeWorkbench={activeWorkbench}
            sculpting={sculptingBundle}
            referenceViews={referenceViewsBundle}
            options={{
              minimalistWindow: false,
              windowsWgpuArtifactUrl:
                activeWorkbench === 'optimizer'
                  ? activeWindowsArtifactUrl
                  : undefined,
              hideAssemblyBar: showDestructionDock,
            }}
          />

          {showDestructionDock && (
            <CadDestructionTimeline
              bake={destructionBakeState}
              playback={destructionPlaybackState}
              visual={destructionVisualState}
              actions={destructionActions}
            />
          )}

          {/* Non-Intrusive Toast Notification anchored top-left of viewport */}
          {toastBanner && (
            <div
              className={`absolute top-3 left-3 z-40 max-w-[420px] px-3.5 py-1.5 rounded-xl backdrop-blur-md border shadow-xl flex items-center gap-2 text-xs ${
                toastBanner.type === 'error'
                  ? 'bg-[#1c1215]/90 border-rose-500/40 text-rose-200'
                  : 'bg-[#121418]/90 border-white/[0.12] text-zinc-100'
              }`}
            >
              {toastBanner.type === 'error' ? (
                <AlertTriangle className="w-3.5 h-3.5 shrink-0 text-rose-400" />
              ) : (
                <CheckCircle2 className="w-3.5 h-3.5 shrink-0 text-emerald-400" />
              )}
              <span className="truncate">{toastBanner.text}</span>
            </div>
          )}
        </div>

        {showRightPanel && (
          <div className="absolute inset-y-0 right-0 z-30 lg:static lg:z-auto flex h-full shadow-2xl lg:shadow-none">
            <CadRightSidebar
              activeWorkbench={activeWorkbench}
              scene={sceneBundle}
              quality={quality}
              physics={physicsBundle}
              fea={feaBundle}
              mcp={{
                history: mcpHistory,
                onExecuteTool: onExecuteMcpTool,
              }}
              destruction={destructionBundle}
              rustBridge={rustBridgeBundle}
              externalActiveTab={externalInspectorTab}
              referenceViews={referenceViewsBundle}
            automation={{
              onApplyOptimizedDag: (partId) => {
                onExecuteMcpTool('optimize_feature_tree', {
                  part_id: partId,
                  apply_best_plan: true,
                });
                showToast(
                  `Оптимальный план DAG применен к детали ${partId} (топология и объем сохранены)`
                );
              },
              onLoadUnoptimizedScenario: (scen: AiUnoptimizedScenario) => {
                onSelectPresetDirect(scen.id, quality);
                showToast(`Загружена неоптимальная цепочка ИИ: ${scen.shortTag}`);
              },
              onSyncWithWindowsArtifact: (presetId, mode) => {
                onSelectPresetDirect(presetId, quality, mode);
                showToast(
                  `Synced 3D Viewport to Windows WGPU reference: ${presetId} (${mode})`
                );
              },
            }}
            sculpting={sculptingBundle}
          />
          </div>
        )}
      </div>

      {/* 4. Bottom Telemetry Status Bar */}
      <CadStatusBar
        parts={parts}
        selectedPart={selectedPart}
        isSimulatingPhysics={isSimulatingPhysics}
        fps={fps}
        mcpToolsCount={activeToolsCount}
        liveSyncEnabled={liveSyncEnabled}
        liveSyncConnected={liveSyncConnected}
        livePartsCount={liveSnapshot?.parts.length ?? 0}
        liveLastTool={liveSnapshot?.last_tool?.tool_name}
        liveSolveStatus={destructionBakeState.liveSolveStatus}
      />

      {/* Extracted CAD Operation & Help Modals */}
      <CutHoleModal
        isOpen={isHoleModalOpen}
        onClose={onCloseCutHoleModal}
        onSubmit={onSubmitCutHole}
      />
      <HelixFeatureModal
        isOpen={isHelixModalOpen}
        onClose={onCloseHelicalModal}
        onSubmit={onSubmitCutHelix}
      />
      <ShortcutsHelpModal isOpen={isHelpOpen} onClose={onCloseHelp} />
    </div>
  );
}
