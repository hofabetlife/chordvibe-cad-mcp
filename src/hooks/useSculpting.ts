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
  applySculptStrokeToMesh,
  subdivideMeshWatertight,
} from '../cad/primitives';
import {
  DEFAULT_SCULPT_BRUSH_CONFIG,
  resolveSculptDyntopoConfig,
  SCULPT_BRUSH_CATALOG,
  SculptBrushConfig,
  SculptBrushType,
  SculptDyntopoConfig,
  SculptStrokePoint,
  SculptSymmetryConfig,
} from '../cad/sculpt_engine';
import {
  executeRemoteWindowsMcpTool,
  NativeBridgeStatus,
} from '../cad/native_bridge';

interface SculptHistoryEntry {
  partId: string;
  dag: DagNode[];
  mesh: MeshGeometryData;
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
 * Manages Z-Sculpt brush configuration, DynaTopo settings, stroke commit/subdivide operations,
 * undo/redo history stacks, and optional Rust daemon mirroring.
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
      if (bridgeStatus.mode === 'windows_exe_connected') {
        const endpoint = bridgeStatus.endpointUrl;
        void (async () => {
          try {
            await executeRemoteWindowsMcpTool(endpoint, 'set_units', {
              length_unit: 'm',
            });
            await executeRemoteWindowsMcpTool(endpoint, 'delete_part', {
              part_id: id,
            }).catch(() => null);
            await executeRemoteWindowsMcpTool(endpoint, 'create_part', {
              part_id: id,
              name:
                preset === 'clay_sphere'
                  ? 'Шар глины DynaMesh'
                  : 'Скульптурный бюст Z-Bust',
              material: 'steel_carbon_aisi1045',
            });
            await executeRemoteWindowsMcpTool(endpoint, 'add_feature_primitive', {
              part_id: id,
              primitive_type: id,
              params:
                preset === 'clay_sphere'
                  ? { radius: 0.036, subdivisions: 4 }
                  : { scale: 0.036, subdivisions: 4 },
              length_unit: 'm',
            });
          } catch {
            // Non-blocking sync with local Windows daemon
          }
        })();
      }
      showToast(
        preset === 'clay_sphere'
          ? 'Создан шар скульптурной глины DynaMesh (5120 тр.)'
          : 'Создана скульптурная заготовка бюста Z-Bust (5120 тр.)'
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
      const nextMesh = subdivideMeshWatertight(
        target.mesh,
        iterations,
        smoothFactor,
        mat.density
      );
      const featureId = `subdiv_${target.dag.length + 1}`;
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
      if (bridgeStatus.mode === 'windows_exe_connected') {
        executeRemoteWindowsMcpTool(bridgeStatus.endpointUrl, 'subdivide_mesh', {
          part_id: target.id,
          iterations,
          smooth_factor: smoothFactor,
          length_unit: 'm',
        }).catch(() => {
          // Non-blocking sync with local Windows daemon
        });
      }
      showToast(
        `DynaMesh: сетка уплотнена до ${nextMesh.triangleCount.toLocaleString('ru-RU')} треугольников`
      );
    },
    onCommitStroke: (
      points: SculptStrokePoint[],
      effectiveCfg?: SculptBrushConfig,
      committedMesh?: MeshGeometryData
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
      const nextMesh =
        committedMesh ??
        applySculptStrokeToMesh(target.mesh, points, cfg, mat.density);
      const brushMeta =
        SCULPT_BRUSH_CATALOG.find((b) => b.id === cfg.brush) ||
        SCULPT_BRUSH_CATALOG[0];
      const featureId = `sculpt_${target.dag.length + 1}`;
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
      if (bridgeStatus.mode === 'windows_exe_connected') {
        executeRemoteWindowsMcpTool(bridgeStatus.endpointUrl, 'sculpt_stroke', {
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
        }).catch(() => {
          // Non-blocking sync with local Windows daemon
        });
      }
      setSculptStrokeCount((c) => c + 1);
    },
    onUndoStroke: () => {
      if (sculptUndoStack.length === 0) return;
      const last = sculptUndoStack[sculptUndoStack.length - 1];
      const currentPart = parts.find((p) => p.id === last.partId);
      if (currentPart) {
        setSculptRedoStack((prev) => [
          ...prev,
          {
            partId: currentPart.id,
            dag: currentPart.dag,
            mesh: currentPart.mesh,
          },
        ]);
        setParts((prev) =>
          prev.map((p) =>
            p.id === last.partId ? { ...p, dag: last.dag, mesh: last.mesh } : p
          )
        );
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
      }
      setSculptRedoStack((prev) => prev.slice(0, -1));
    },
  };

  return {
    clearSculptStacks,
    sculptingBundle,
  };
}
