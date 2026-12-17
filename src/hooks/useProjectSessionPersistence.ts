import { useCallback, useEffect, useRef } from 'react';
import {
  loadStudioSessionFromStorage,
  pushStudioSessionToServer,
  saveStudioSessionToStorage,
  type StudioWorkspaceSession,
} from '../cad/project_persistence';
import type {
  DestructionFieldMode,
  EngineeringWorkbench,
  ProjectionMode,
  QualityPreset,
  RenderMode,
  ViewportLayout,
} from '../types/cad';

export function resolveInitialUiMode(
  initialSession: StudioWorkspaceSession | null
): 'windows_preview' | 'studio_ide' {
  if (typeof window !== 'undefined') {
    const viewParam = new URLSearchParams(window.location.search).get('view');
    if (viewParam === 'studio' || viewParam === 'ide') return 'studio_ide';
    if (viewParam === 'preview') return 'windows_preview';
  }
  return initialSession?.uiMode ?? 'windows_preview';
}

export function toggleResponsiveSidePanel(
  setPrimary: React.Dispatch<React.SetStateAction<boolean>>,
  setOther: React.Dispatch<React.SetStateAction<boolean>>
): void {
  setPrimary((v) => {
    const next = !v;
    if (next && typeof window !== 'undefined' && window.innerWidth < 1024) {
      setOther(false);
    }
    return next;
  });
}

export interface UseProjectSessionPersistenceOptions {
  uiMode: 'windows_preview' | 'studio_ide';
  activeWorkbench: EngineeringWorkbench;
  activePreset: string;
  quality: QualityPreset;
  renderMode: RenderMode;
  projectionMode: ProjectionMode;
  viewportLayout: ViewportLayout;
  showCadEdges: boolean;
  showReferenceGrid: boolean;
  showForceVectors?: boolean;
  selectedPartId: string;
  liveSyncEnabled: boolean;
  destructionFieldMode: DestructionFieldMode;
  destructionFrame: number;
  selectedPartIdRef: React.MutableRefObject<string>;
  setUiMode: React.Dispatch<
    React.SetStateAction<'windows_preview' | 'studio_ide'>
  >;
  setActiveWorkbench: React.Dispatch<React.SetStateAction<EngineeringWorkbench>>;
  setQuality: React.Dispatch<React.SetStateAction<QualityPreset>>;
  setRenderMode: React.Dispatch<React.SetStateAction<RenderMode>>;
  setProjectionMode: React.Dispatch<React.SetStateAction<ProjectionMode>>;
  setViewportLayout: React.Dispatch<React.SetStateAction<ViewportLayout>>;
  setShowCadEdges: React.Dispatch<React.SetStateAction<boolean>>;
  setShowReferenceGrid: React.Dispatch<React.SetStateAction<boolean>>;
  setShowForceVectors?: React.Dispatch<React.SetStateAction<boolean>>;
  setSelectedPartId: React.Dispatch<React.SetStateAction<string>>;
}

/**
 * Synchronously reads the initial browser session once before first render.
 */
export function useInitialStudioSession(): StudioWorkspaceSession | null {
  const ref = useRef<StudioWorkspaceSession | null | undefined>(undefined);
  if (ref.current === undefined) {
    ref.current = loadStudioSessionFromStorage();
  }
  return ref.current;
}

/**
 * Auto-saves Web Studio workspace state (mode, workbench, render mode, projection, selection, etc.)
 * to browser localStorage and server `.mcp_live/studio_workspace.json` so work resumes across reloads.
 */
export function useProjectSessionPersistence({
  uiMode,
  activeWorkbench,
  activePreset,
  quality,
  renderMode,
  projectionMode,
  viewportLayout,
  showCadEdges,
  showReferenceGrid,
  showForceVectors = true,
  selectedPartId,
  liveSyncEnabled,
  destructionFieldMode,
  destructionFrame,
  selectedPartIdRef,
  setUiMode,
  setActiveWorkbench,
  setQuality,
  setRenderMode,
  setProjectionMode,
  setViewportLayout,
  setShowCadEdges,
  setShowReferenceGrid,
  setShowForceVectors,
  setSelectedPartId,
}: UseProjectSessionPersistenceOptions) {
  const sessionHydratedRef = useRef<boolean>(false);

  const applyWorkspaceMeta = useCallback(
    (meta: Partial<StudioWorkspaceSession>, markHydrated = false) => {
      if (markHydrated) {
        sessionHydratedRef.current = true;
      }
      const viewParam =
        typeof window !== 'undefined'
          ? new URLSearchParams(window.location.search).get('view')
          : null;
      if (
        !viewParam &&
        (meta.uiMode === 'windows_preview' || meta.uiMode === 'studio_ide')
      ) {
        setUiMode(meta.uiMode);
      }
      if (meta.activeWorkbench) setActiveWorkbench(meta.activeWorkbench);
      if (meta.quality) setQuality(meta.quality);
      if (meta.renderMode) setRenderMode(meta.renderMode);
      if (meta.projectionMode) setProjectionMode(meta.projectionMode);
      if (meta.viewportLayout) setViewportLayout(meta.viewportLayout);
      if (typeof meta.showCadEdges === 'boolean') {
        setShowCadEdges(meta.showCadEdges);
      }
      if (typeof meta.showReferenceGrid === 'boolean') {
        setShowReferenceGrid(meta.showReferenceGrid);
      }
      if (typeof meta.showForceVectors === 'boolean') {
        setShowForceVectors?.(meta.showForceVectors);
      }
      if (typeof meta.selectedPartId === 'string' && meta.selectedPartId) {
        setSelectedPartId(meta.selectedPartId);
        selectedPartIdRef.current = meta.selectedPartId;
      }
    },
    [
      selectedPartIdRef,
      setActiveWorkbench,
      setProjectionMode,
      setQuality,
      setRenderMode,
      setSelectedPartId,
      setShowCadEdges,
      setShowReferenceGrid,
      setShowForceVectors,
      setUiMode,
      setViewportLayout,
    ]
  );

  useEffect(() => {
    const timer = setTimeout(() => {
      sessionHydratedRef.current = true;
    }, 1500);
    return () => clearTimeout(timer);
  }, []);

  useEffect(() => {
    if (!sessionHydratedRef.current) return;
    const session: StudioWorkspaceSession = {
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
      destructionFieldMode,
      destructionFrame,
    };
    saveStudioSessionToStorage(session);
    const debounceTimer = setTimeout(() => {
      void pushStudioSessionToServer(session);
    }, 450);
    return () => clearTimeout(debounceTimer);
  }, [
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
    destructionFieldMode,
    destructionFrame,
  ]);

  return { applyWorkspaceMeta };
}
