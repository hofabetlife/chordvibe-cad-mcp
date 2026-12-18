import { useCallback, useState } from 'react';
import {
  CadPart,
  DagNode,
  MaterialSpec,
  MeshGeometryData,
  QualityPreset,
} from '../types/cad';
import type { SculptingBundle } from '../types/ui_contracts';
import { getMaterialById } from '../cad/materials';
import {
  DEFAULT_SCULPT_BRUSH_CONFIG,
  resolveSculptDyntopoConfig,
  SCULPT_BRUSH_CATALOG,
  SculptBrushConfig,
  SculptBrushType,
  SculptDyntopoConfig,
  SculptStrokePoint,
  SculptSymmetryConfig,
} from '../cad/sculpt_ui_catalog';
import {
  executeRemoteWindowsMcpTool,
  fetchRustPartMeshBinary,
  NativeBridgeStatus,
} from '../cad/native_bridge';

interface SculptHistoryEntry {
  partId: string;
  dag: DagNode[];
  mesh: MeshGeometryData;
  featureId?: string;
}

export interface UseSculptingOptions {
  parts: CadPart[];
  selectedPartId: string;
  materials: MaterialSpec[];
  quality: QualityPreset;
  bridgeStatus: NativeBridgeStatus;
  setParts: React.Dispatch<React.SetStateAction<CadPart[]>>;
  setActivePreset: React.Dispatch<React.SetStateAction<string>>;
  onLoadScenePreset: (presetId: string, q?: QualityPreset) => void;
  showToast: (text: string, type?: 'success' | 'error') => void;
}

/**
 * Manages Z-Sculpt brush configuration, DynaTopo settings, stroke commit/subdivide operations
 * executed on the Rust MCP server, and undo/redo history stacks.
 */
export function useSculpting({
  parts,
  selectedPartId,
  materials,
  quality,
  bridgeStatus,
  setParts,
  setActivePreset,
  onLoadScenePreset,
  showToast,
}: UseSculptingOptions) {
  const [sculptConfig, setSculptConfig] = useState<SculptBrushConfig>({
    ...DEFAULT_SCULPT_BRUSH_CONFIG,
    autoSubdivide: true,
  });
  const [sculptUndoStack, setSculptUndoStack] = useState<SculptHistoryEntry[]>(
    []
  );
  const [sculptRedoStack, setSculptRedoStack] = useState<SculptHistoryEntry[]>(
    []
  );
  const [sculptStrokeCount, setSculptStrokeCount] = useState<number>(0);

  const clearSculptStacks = useCallback(() => {
    setSculptUndoStack([]);
    setSculptRedoStack([]);
    setSculptStrokeCount(0);
  }, []);

  const sculptingBundle: SculptingBundle = {
    config: sculptConfig,
    canUndo: sculptUndoStack.length > 0,
    canRedo: sculptRedoStack.length > 0,
    strokeCount: sculptStrokeCount,
    onChangeConfig: (next) =>
      setSculptConfig((prev) => ({ ...prev, ...next })),
    onSelectBrush: (brush: SculptBrushType) =>
      setSculptConfig((prev) => ({ ...prev, brush })),
    onChangeSymmetry: (next: Partial<SculptSymmetryConfig>) =>
      setSculptConfig((prev) => ({
        ...prev,
        symmetry: { ...prev.symmetry, ...next },
      })),
    onChangeDyntopo: (next: Partial<SculptDyntopoConfig>) =>
      setSculptConfig((prev) => {
        const current = resolveSculptDyntopoConfig(prev);
        return {
          ...prev,
          dyntopo: resolveSculptDyntopoConfig({
            ...prev,
            dyntopo: { ...current, ...next },
          }),
        };
      }),
    onCreateClayPreset: (preset) => {
      const id =
        preset === 'clay_sphere' ? 'sculpt_clay_sphere' : 'sculpt_bust_blank';
      setActivePreset(id);
      onLoadScenePreset(id, quality);
      showToast(
        preset === 'clay_sphere'
          ? 'Создан шар скульптурной глины DynaMesh'
          : 'Создана скульптурная заготовка бюста Z-Bust'
      );
    },
    onSubdivideMesh: (iterations = 1, smoothFactor = 0.12) => {
      const target = parts.find((p) => p.id === selectedPartId) || parts[0];
      if (!target) return;
      const mat = getMaterialById(target.materialId, materials);
      setSculptUndoStack((prev) => [
        ...prev.slice(-19),
        { partId: target.id, dag: target.dag, mesh: target.mesh },
      ]);
      setSculptRedoStack([]);

      void (async () => {
        try {
          const res = await executeRemoteWindowsMcpTool(
            bridgeStatus.endpointUrl,
            'subdivide_mesh',
            {
              part_id: target.id,
              iterations,
              smooth_factor: smoothFactor,
              length_unit: 'm',
            }
          );
          if (!res.ok) {
            throw new Error(res.errorMessage || 'subdivide_mesh failed');
          }
          const nextMesh = await fetchRustPartMeshBinary(target.id, {
            endpointUrl: bridgeStatus.endpointUrl,
            density: mat.density,
          });
          const featureId = String(
            res.payload?.feature_id || `subdiv_${target.dag.length + 1}`
          );
          const nextDag: DagNode[] = [
            ...target.dag,
            {
              id: featureId,
              name: `DynaMesh Уплотнение ×${Math.pow(4, iterations)}`,
              type: 'subdivide_mesh',
              params: { iterations, smooth_factor: smoothFactor },
              enabled: true,
            },
          ];
          setParts((prev) =>
            prev.map((p) =>
              p.id === target.id ? { ...p, mesh: nextMesh, dag: nextDag } : p
            )
          );
          showToast(
            `DynaMesh: сетка уплотнена до ${nextMesh.triangleCount.toLocaleString('ru-RU')} треугольников`
          );
        } catch (err: any) {
          showToast(
            err?.message || 'Ошибка уплотнения сетки на Rust сервере',
            'error'
          );
        }
      })();
    },
    onCommitStroke: (
      points: SculptStrokePoint[],
      effectiveCfg?: SculptBrushConfig
    ) => {
      const target = parts.find((p) => p.id === selectedPartId) || parts[0];
      if (!target || points.length === 0) return;
      const cfg = effectiveCfg || sculptConfig;
      const resolvedDyntopo = resolveSculptDyntopoConfig(cfg);
      const mat = getMaterialById(target.materialId, materials);
      setSculptUndoStack((prev) => [
        ...prev.slice(-19),
        { partId: target.id, dag: target.dag, mesh: target.mesh },
      ]);
      setSculptRedoStack([]);

      const brushMeta =
        SCULPT_BRUSH_CATALOG.find((b) => b.id === cfg.brush) ||
        SCULPT_BRUSH_CATALOG[0];

      void (async () => {
        try {
          const res = await executeRemoteWindowsMcpTool(
            bridgeStatus.endpointUrl,
            'sculpt_stroke',
            {
              part_id: target.id,
              brush: cfg.brush,
              radius_mm: cfg.radiusMm,
              strength: cfg.strength,
              invert: cfg.invert,
              falloff: cfg.falloff,
              symmetry_x: cfg.symmetry.x,
              symmetry_y: cfg.symmetry.y,
              symmetry_z: cfg.symmetry.z,
              radial_count: cfg.symmetry.radialCount,
              auto_subdivide: cfg.autoSubdivide,
              dyntopo_enabled: resolvedDyntopo.enabled,
              dyntopo_mode: resolvedDyntopo.mode,
              dyntopo_detail_ratio: resolvedDyntopo.detailRatio,
              dyntopo_constant_mm: resolvedDyntopo.constantDetailMm,
              dyntopo_split_factor: resolvedDyntopo.splitFactor,
              dyntopo_collapse_factor: resolvedDyntopo.collapseFactor,
              points,
              length_unit: 'm',
            }
          );
          if (!res.ok) {
            throw new Error(res.errorMessage || 'sculpt_stroke failed');
          }
          const nextMesh = await fetchRustPartMeshBinary(target.id, {
            endpointUrl: bridgeStatus.endpointUrl,
            density: mat.density,
          });
          const featureId = String(
            res.payload?.feature_id || `sculpt_${target.dag.length + 1}`
          );
          const nextDag: DagNode[] = [
            ...target.dag,
            {
              id: featureId,
              name: `${brushMeta.nameRu.split(' (')[0]} (${cfg.invert ? 'ZSub' : 'ZAdd'}, R=${cfg.radiusMm}мм)`,
              type: 'sculpt_stroke',
              params: {
                brush: cfg.brush,
                radius_mm: cfg.radiusMm,
                strength: cfg.strength,
                invert: cfg.invert,
                falloff: cfg.falloff,
                symmetry_x: cfg.symmetry.x,
                symmetry_y: cfg.symmetry.y,
                symmetry_z: cfg.symmetry.z,
                radial_count: cfg.symmetry.radialCount,
                auto_subdivide: cfg.autoSubdivide,
                dyntopo_enabled: resolvedDyntopo.enabled,
                dyntopo_mode: resolvedDyntopo.mode,
                dyntopo_detail_ratio: resolvedDyntopo.detailRatio,
                dyntopo_constant_mm: resolvedDyntopo.constantDetailMm,
                dyntopo_split_factor: resolvedDyntopo.splitFactor,
                dyntopo_collapse_factor: resolvedDyntopo.collapseFactor,
                points,
              },
              enabled: true,
            },
          ];
          setParts((prev) =>
            prev.map((p) =>
              p.id === target.id ? { ...p, mesh: nextMesh, dag: nextDag } : p
            )
          );
          setSculptStrokeCount((c) => c + 1);
        } catch (err: any) {
          showToast(
            err?.message || 'Ошибка скульптинга на Rust сервере',
            'error'
          );
        }
      })();
    },
    onUndoStroke: () => {
      if (sculptUndoStack.length === 0) return;
      const last = sculptUndoStack[sculptUndoStack.length - 1];
      const currentPart = parts.find((p) => p.id === last.partId);
      if (currentPart) {
        const addedNode = currentPart.dag[currentPart.dag.length - 1];
        setSculptRedoStack((prev) => [
          ...prev,
          {
            partId: currentPart.id,
            dag: currentPart.dag,
            mesh: currentPart.mesh,
            featureId: addedNode?.id,
          },
        ]);
        setParts((prev) =>
          prev.map((p) =>
            p.id === last.partId ? { ...p, dag: last.dag, mesh: last.mesh } : p
          )
        );
        if (addedNode?.id && typeof fetch === 'function') {
          void executeRemoteWindowsMcpTool(
            bridgeStatus.endpointUrl,
            'manage_feature',
            { part_id: currentPart.id, feature_id: addedNode.id, action: 'suppress' }
          ).catch(() => null);
        }
      }
      setSculptUndoStack((prev) => prev.slice(0, -1));
    },
    onRedoStroke: () => {
      if (sculptRedoStack.length === 0) return;
      const next = sculptRedoStack[sculptRedoStack.length - 1];
      const currentPart = parts.find((p) => p.id === next.partId);
      if (currentPart) {
        setSculptUndoStack((prev) => [
          ...prev,
          {
            partId: currentPart.id,
            dag: currentPart.dag,
            mesh: currentPart.mesh,
          },
        ]);
        setParts((prev) =>
          prev.map((p) =>
            p.id === next.partId ? { ...p, dag: next.dag, mesh: next.mesh } : p
          )
        );
        if (next.featureId && typeof fetch === 'function') {
          void executeRemoteWindowsMcpTool(
            bridgeStatus.endpointUrl,
            'manage_feature',
            { part_id: currentPart.id, feature_id: next.featureId, action: 'unsuppress' }
          ).catch(() => null);
        }
      }
      setSculptRedoStack((prev) => prev.slice(0, -1));
    },
  };

  return {
    clearSculptStacks,
    sculptingBundle,
  };
}
