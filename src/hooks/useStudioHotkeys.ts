import { useEffect } from 'react';
import { DestructionCache, RenderMode } from '../types/cad';

export interface UseStudioHotkeysOptions {
  destructionCache: DestructionCache | null;
  onCycleQuality: () => void;
  onTogglePlayDestruction: () => void;
  onToggleSimulatingPhysics: () => void;
  onStepDestructionFrame: (delta: number) => void;
  onToggleProjectionMode: () => void;
  onFitCamera: () => void;
  onToggleUiMode: () => void;
  onToggleViewportLayout: () => void;
  onChangeRenderMode: (mode: RenderMode) => void;
  onToggleHelp: () => void;
}

/**
 * Binds global keyboard shortcuts matching the native Windows WGPU viewer
 * (Q = Quality, P = Play/Pause, Arrows = Frame step, O = Ortho/Persp,
 * R/F = Reset camera, 1-7 = Shaders, Tab = UI mode, Space = Viewport layout, F1 = Help).
 */
export function useStudioHotkeys({
  destructionCache,
  onCycleQuality,
  onTogglePlayDestruction,
  onToggleSimulatingPhysics,
  onStepDestructionFrame,
  onToggleProjectionMode,
  onFitCamera,
  onToggleUiMode,
  onToggleViewportLayout,
  onChangeRenderMode,
  onToggleHelp,
}: UseStudioHotkeysOptions): void {
  useEffect(() => {
    const handleKeyDown = (e: KeyboardEvent) => {
      if (
        e.target instanceof HTMLInputElement ||
        e.target instanceof HTMLTextAreaElement ||
        e.target instanceof HTMLSelectElement
      ) {
        return;
      }
      if (e.code === 'KeyQ') {
        e.preventDefault();
        onCycleQuality();
      } else if (e.code === 'KeyP') {
        e.preventDefault();
        if (destructionCache) {
          onTogglePlayDestruction();
        } else {
          onToggleSimulatingPhysics();
        }
      } else if (e.code === 'ArrowLeft' && destructionCache) {
        e.preventDefault();
        onStepDestructionFrame(-1);
      } else if (e.code === 'ArrowRight' && destructionCache) {
        e.preventDefault();
        onStepDestructionFrame(1);
      } else if (e.code === 'KeyO') {
        e.preventDefault();
        onToggleProjectionMode();
      } else if (e.code === 'KeyF' || e.code === 'KeyR') {
        e.preventDefault();
        onFitCamera();
      } else if (e.code === 'Tab') {
        e.preventDefault();
        onToggleUiMode();
      } else if (e.code === 'Space') {
        e.preventDefault();
        onToggleViewportLayout();
      } else if (e.key === '1') {
        onChangeRenderMode('shaded');
      } else if (e.key === '2') {
        onChangeRenderMode('flat_shading');
      } else if (e.key === '3') {
        onChangeRenderMode('wireframe');
      } else if (e.key === '4') {
        onChangeRenderMode('normals');
      } else if (e.key === '5') {
        onChangeRenderMode('backfaces');
      } else if (e.key === '6') {
        onChangeRenderMode('boundary_edges');
      } else if (e.key === '7') {
        onChangeRenderMode('fea_heatmap');
      } else if (e.code === 'F1') {
        e.preventDefault();
        onToggleHelp();
      }
    };
    window.addEventListener('keydown', handleKeyDown);
    return () => window.removeEventListener('keydown', handleKeyDown);
  }, [
    destructionCache,
    onChangeRenderMode,
    onCycleQuality,
    onFitCamera,
    onStepDestructionFrame,
    onToggleHelp,
    onTogglePlayDestruction,
    onToggleProjectionMode,
    onToggleSimulatingPhysics,
    onToggleUiMode,
    onToggleViewportLayout,
  ]);
}
