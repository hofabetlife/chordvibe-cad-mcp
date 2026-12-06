import { useCallback, useEffect, useRef, useState } from 'react';
import {
  CadPart,
  DagNodeType,
  DestructionSimConfig,
  FeaSimulationResult,
  KinematicJoint,
  MaterialSpec,
  QualityPreset,
  RenderMode,
  SimulationSubMode,
} from '../types/cad';
import { getMaterialById } from '../cad/materials';
import {
  createBoxMesh,
  createConeMesh,
  createCylinderMesh,
  createHelixMesh,
  createPolygonPrismMesh,
  createRevolveMesh,
  createSphereMesh,
  createSpurGearMesh,
  createWheelRimMesh,
  evaluateFeatureTree,
  parseStlBuffer,
} from '../cad/primitives';
import {
  appendPartWithUniqueId,
  appendUploadedStlPart,
  buildStandaloneNativeStlPart,
  buildUploadedStlPart,
  GOLDEN_WINDOWS_MAPPINGS,
  hydrateImportedStlPartInScene,
  loadCachedRustStlMesh,
  type NativeStlLoadOptions,
  resolveIndexedPartId,
  resolveNativeStlMaterialSpec,
} from '../cad/native_bridge';
import {
  buildScenePresetData,
  NATIVE_STL_MATERIAL_BY_URL,
} from '../cad/scene_presets';

export interface UseScenePresetsOptions {
  activePreset: string;
  setActivePreset: React.Dispatch<React.SetStateAction<string>>;
  parts: CadPart[];
  partsRef?: React.MutableRefObject<CadPart[]>;
  materials: MaterialSpec[];
  materialsRef: React.MutableRefObject<MaterialSpec[]>;
  quality: QualityPreset;
  renderMode: RenderMode;
  setParts: React.Dispatch<React.SetStateAction<CadPart[]>>;
  setSelectedPartId: React.Dispatch<React.SetStateAction<string>>;
  setJoints: React.Dispatch<React.SetStateAction<KinematicJoint[]>>;
  setFeaResult: React.Dispatch<React.SetStateAction<FeaSimulationResult | null>>;
  setIsSimulatingPhysics: React.Dispatch<React.SetStateAction<boolean>>;
  setQuality: React.Dispatch<React.SetStateAction<QualityPreset>>;
  setRenderMode: React.Dispatch<React.SetStateAction<RenderMode>>;
  setFitTrigger: React.Dispatch<React.SetStateAction<number>>;
  onResetDestructionOnPreset: (overrides?: {
    config?: DestructionSimConfig;
    subMode?: SimulationSubMode;
  }) => void;
  onClearSculptStacks: () => void;
  showToast: (text: string, type?: 'success' | 'error') => void;
}

/**
 * Builds a primitive `CadPart` with a collision-free `id` resolved against
 * `existingParts` and any `extraExistingIds` (P5-T119).
 */
export function buildPrimitivePart(
  type: DagNodeType,
  quality: QualityPreset,
  existingParts: readonly CadPart[],
  extraExistingIds?: Iterable<string>
): CadPart {
  const takenIds = new Set<string>(existingParts.map((p) => p.id));
  if (extraExistingIds) {
    for (const id of extraExistingIds) {
      takenIds.add(id);
    }
  }
  const id = resolveIndexedPartId(type, takenIds, existingParts.length + 1);
  const suffixMatch = id.match(/_(\d+)$/);
  const displayIndex = suffixMatch
    ? Number(suffixMatch[1])
    : existingParts.length + 1;

  let mesh = createBoxMesh(0.06, 0.04, 0.04);
  let params: Record<string, any> = { width: 0.06, height: 0.04, depth: 0.04 };

  if (type === 'cylinder') {
    mesh = createCylinderMesh(0.025, 0.07, quality);
    params = { radius: 0.025, height: 0.07 };
  } else if (type === 'sphere') {
    mesh = createSphereMesh(0.032, quality);
    params = { radius: 0.032 };
  } else if (type === 'cone') {
    mesh = createConeMesh(0.03, 0.008, 0.065, quality);
    params = { radius_bottom: 0.03, radius_top: 0.008, height: 0.065 };
  } else if (type === 'polygon_prism') {
    mesh = createPolygonPrismMesh(6, 0.009815, 0.008, 0.0008);
    params = {
      sides: 6,
      width_across_flats: 0.017,
      height: 0.008,
      chamfer_radius: 0.0008,
    };
  } else if (type === 'spur_gear') {
    mesh = createSpurGearMesh(20, 2.0, 20, 0.012, 0.01, 0.022, 0.006, 0.003, 0.0015);
    params = {
      teeth: 20,
      module: 2.0,
      pressure_angle_deg: 20,
      face_width: 0.012,
      bore_diameter: 0.01,
      hub_diameter: 0.022,
      hub_length: 0.006,
      keyway_width: 0.003,
      keyway_depth: 0.0015,
    };
  } else if (type === 'revolve') {
    const profile: [number, number][] = [
      [0.01, -0.02],
      [0.03, -0.02],
      [0.03, 0.02],
      [0.01, 0.02],
    ];
    mesh = createRevolveMesh(profile, 180, quality);
    params = { profile, angle_deg: 180 };
  } else if (type === 'wheel_rim') {
    mesh = createWheelRimMesh(0.4, 0.18, 5, 0.12, 0.06, 5, 0.09, 0.014, 0.022, 0.025);
    params = {
      rim_diameter: 0.4,
      rim_width: 0.18,
      spoke_count: 5,
      hub_diameter: 0.12,
      hub_bore_diameter: 0.06,
      bolt_holes_count: 5,
      bolt_circle_diameter: 0.09,
      bolt_hole_diameter: 0.014,
      spoke_thickness: 0.022,
      offset: 0.025,
    };
  } else if (type === 'helix') {
    mesh = createHelixMesh(0.0175, 0.0025, 0.012, 0.06, 1, true, quality);
    params = {
      helix_radius: 0.0175,
      wire_radius: 0.0025,
      pitch: 0.012,
      height: 0.06,
      turns: 5,
      starts: 1,
      is_right_hand: true,
    };
  }

  const offset = (existingParts.length % 3) * 0.065;
  return {
    id,
    name: `${type.toUpperCase()} #${displayIndex}`,
    materialId: 'steel_1045',
    dag: [
      {
        id: `node_${Date.now()}`,
        name: `Base ${type}`,
        type,
        params,
        enabled: true,
      },
    ],
    mesh,
    visible: true,
    position: [offset, 0, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
  };
}

/**
 * Manages parametric preset loading, compiled Rust STL hydration,
 * local STL file import, primitive creation, and tessellation quality cycling.
 */
export function useScenePresets({
  activePreset,
  setActivePreset,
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
  onResetDestructionOnPreset,
  onClearSculptStacks,
  showToast,
}: UseScenePresetsOptions) {
  const [useCompiledRustStl, setUseCompiledRustStl] = useState<boolean>(false);
  const pendingImportIdsRef = useRef<Set<string>>(new Set());

  useEffect(() => {
    pendingImportIdsRef.current.clear();
  }, [parts]);

  // Load Native Windows Rust STL from /output/*.stl centered at [0, 0, 0]
  // or asynchronously hydrate a specific MCP `import_stl` part without wiping the scene.
  const handleLoadNativeStlUrl = useCallback(
    async (stlUrl: string, label: string, options?: NativeStlLoadOptions) => {
      try {
        const activeMaterials =
          options?.materials && options.materials.length > 0
            ? options.materials
            : materialsRef.current.length > 0
              ? materialsRef.current
              : materials;
        const resolved = resolveNativeStlMaterialSpec(
          stlUrl,
          activeMaterials,
          options?.materialId
        );
        const parsedMesh = await loadCachedRustStlMesh(stlUrl, resolved.density);

        if (options?.hydratePartId) {
          const targetPartId = options.hydratePartId;
          const latestMaterials =
            materialsRef.current.length >= activeMaterials.length
              ? materialsRef.current
              : activeMaterials;
          setParts(
            (prev) =>
              hydrateImportedStlPartInScene(
                prev,
                targetPartId,
                stlUrl,
                parsedMesh,
                latestMaterials
              ).parts
          );
          setFitTrigger((c) => c + 1);
          showToast(
            `Hydrated STL for ${targetPartId}: ${stlUrl} (${parsedMesh.triangleCount.toLocaleString()} triangles)`
          );
          return;
        }

        const newPart = buildStandaloneNativeStlPart(
          stlUrl,
          label,
          parsedMesh,
          resolved.materialId,
          resolved.partId
        );
        setParts([newPart]);
        setSelectedPartId(newPart.id);
        setJoints([
          {
            id: 'joint_stl_spin',
            name: 'Inspection Turntable',
            type: 'revolute',
            partA: 'world',
            partB: newPart.id,
            anchor: [0, 0, 0],
            axis: [0, 0, 1],
            motorSpeedRpm: 30,
            motorTorqueNm: 25,
            motorEnabled: true,
            currentAngleRad: 0,
          },
        ]);
        setFitTrigger((c) => c + 1);
        showToast(
          `Loaded compiled Windows STL: ${stlUrl} (${parsedMesh.triangleCount.toLocaleString()} triangles)`
        );
      } catch (err: any) {
        showToast(err.message || 'Failed to load STL', 'error');
      }
    },
    [materials, materialsRef, setFitTrigger, setJoints, setParts, setSelectedPartId, showToast]
  );

  // Load any of the Engineering & QA Presets (with 100% Windows WGPU Z-axis parity)
  const loadScenePreset = useCallback(
    (
      presetId: string,
      q: QualityPreset = quality,
      keepRenderMode?: RenderMode,
      preferRustStl: boolean = useCompiledRustStl
    ) => {
      setActivePreset(presetId);
      setIsSimulatingPhysics(false);
      setFeaResult(null);

      const built = buildScenePresetData(presetId, q, materials);

      onResetDestructionOnPreset({
        config: built?.destructionConfigOverride,
        subMode: built?.simulationSubModeOverride,
      });

      if (keepRenderMode) {
        setRenderMode(keepRenderMode);
      } else if (built?.renderModeOverride) {
        setRenderMode(built.renderModeOverride);
      } else if (renderMode === 'fea_heatmap') {
        setRenderMode('shaded');
      }

      if (built) {
        setParts(built.parts);
        setSelectedPartId(built.selectedPartId);
        setJoints(built.joints);
        setFeaResult(built.feaResult);
        if (built.clearSculptStacks) {
          onClearSculptStacks();
        }
      }

      setFitTrigger((c) => c + 1);

      // Optional binary STL load from /output/*.stl when Rust STL kernel mode is explicitly enabled
      if (preferRustStl && GOLDEN_WINDOWS_MAPPINGS[presetId]?.stlUrl) {
        const mapping = GOLDEN_WINDOWS_MAPPINGS[presetId];
        if (mapping.stlUrl) {
          void handleLoadNativeStlUrl(
            mapping.stlUrl,
            mapping.titleRu || mapping.title,
            {
              materialId: NATIVE_STL_MATERIAL_BY_URL[mapping.stlUrl],
              materials,
            }
          );
        }
      }
    },
    [
      handleLoadNativeStlUrl,
      materials,
      onClearSculptStacks,
      onResetDestructionOnPreset,
      quality,
      renderMode,
      setFeaResult,
      setFitTrigger,
      setIsSimulatingPhysics,
      setJoints,
      setParts,
      setRenderMode,
      setSelectedPartId,
      useCompiledRustStl,
    ]
  );

  const handleImportStlFile = useCallback(
    async (file: File) => {
      try {
        const buffer = await file.arrayBuffer();
        const parsedMesh = parseStlBuffer(buffer, 7850, 1.0);
        const currentParts = partsRef?.current ?? parts;
        const knownIds = new Set<string>(currentParts.map((p) => p.id));
        for (const id of pendingImportIdsRef.current) {
          knownIds.add(id);
        }
        const newPart = buildUploadedStlPart(
          file.name,
          parsedMesh,
          undefined,
          knownIds
        );
        pendingImportIdsRef.current.add(newPart.id);
        setParts((prev) => appendUploadedStlPart(prev, newPart));
        setSelectedPartId(newPart.id);
        setFitTrigger((c) => c + 1);
        showToast(
          `Imported ${file.name} (${parsedMesh.triangleCount.toLocaleString()} triangles)`
        );
      } catch (err: any) {
        showToast(err.message || 'Failed to parse STL file', 'error');
      }
    },
    [parts, partsRef, setFitTrigger, setParts, setSelectedPartId, showToast]
  );

  const handleAddPrimitive = useCallback(
    (type: DagNodeType) => {
      const currentParts = partsRef?.current ?? parts;
      const newPart = buildPrimitivePart(
        type,
        quality,
        currentParts,
        pendingImportIdsRef.current
      );
      pendingImportIdsRef.current.add(newPart.id);
      setParts((prev) => appendPartWithUniqueId(prev, newPart));
      setSelectedPartId(newPart.id);
      setFitTrigger((c) => c + 1);
    },
    [parts, partsRef, quality, setFitTrigger, setParts, setSelectedPartId]
  );

  const handleChangeQuality = useCallback(
    (q: QualityPreset) => {
      setQuality(q);
      setParts((prev) =>
        prev.map((p) => {
          const mat = getMaterialById(p.materialId, materials);
          return {
            ...p,
            mesh: evaluateFeatureTree(p.dag, q, mat.density, p.mesh),
          };
        })
      );
    },
    [materials, setParts, setQuality]
  );

  const cycleQualityPreset = useCallback(() => {
    setQuality((prev) => {
      const next: QualityPreset =
        prev === 'draft' ? 'standard' : prev === 'standard' ? 'fine' : 'draft';
      setParts((currParts) =>
        currParts.map((p) => {
          if (p.nativeStlUrl && p.dag.length === 1) {
            return p;
          }
          const mat = getMaterialById(p.materialId, materials);
          return {
            ...p,
            mesh: evaluateFeatureTree(p.dag, next, mat.density, p.mesh),
          };
        })
      );
      return next;
    });
  }, [materials, setParts, setQuality]);

  const handleToggleRustStlSource = useCallback(() => {
    const nextVal = !useCompiledRustStl;
    setUseCompiledRustStl(nextVal);
    loadScenePreset(activePreset, quality, renderMode, nextVal);
  }, [activePreset, loadScenePreset, quality, renderMode, useCompiledRustStl]);

  return {
    useCompiledRustStl,
    loadScenePreset,
    handleLoadNativeStlUrl,
    handleImportStlFile,
    handleAddPrimitive,
    handleChangeQuality,
    cycleQualityPreset,
    handleToggleRustStlSource,
  };
}
