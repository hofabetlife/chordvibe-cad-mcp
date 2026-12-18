import { useCallback, useEffect, useRef, useState } from 'react';
import {
  CadPart,
  DagNode,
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
  createEmptyMeshGeometry,
  rescaleMeshForDensity,
} from '../cad/mesh_metrics';
import {
  appendPartWithUniqueId,
  appendUploadedStlPart,
  buildStandaloneNativeStlPart,
  buildUploadedStlPart,
  executeRemoteWindowsMcpTool,
  fetchRustPartFeaField,
  fetchRustPartMeshBinary,
  GOLDEN_WINDOWS_MAPPINGS,
  hydrateImportedStlPartInScene,
  importStlBytesToRust,
  loadCachedRustStlMesh,
  type NativeStlLoadOptions,
  resolveIndexedPartId,
  resolveNativeStlMaterialSpec,
  resolveUniquePartId,
} from '../cad/native_bridge';
import {
  EMPTY_SCENE_PRESET_ID,
  mapRustDagNodesToWebStudio,
} from '../cad/live_sync_adapter';
import {
  mapDagNodeToRustOperation,
  resolveRustMaterialForPart,
  type RustMcpOperation,
} from '../cad/rust_scene_sync';
import {
  buildScenePresetData,
  NATIVE_STL_MATERIAL_BY_URL,
} from '../cad/scene_presets';

export function mapQualityPresetToRust(
  q: QualityPreset
): 'coarse' | 'medium' | 'fine' {
  if (q === 'draft') return 'coarse';
  if (q === 'fine') return 'fine';
  return 'medium';
}

function mapRustGetFeatureTreeToDag(
  payload: any,
  fallbackDag: DagNode[]
): DagNode[] {
  const rawDag = payload?.dag;
  if (!Array.isArray(rawDag) || rawDag.length === 0) return fallbackDag;
  return mapRustDagNodesToWebStudio(
    rawDag.map((n: any, idx: number) => {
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
      return {
        id: String(n?.id || fallbackDag[idx]?.id || `node_${idx}`),
        name: String(n?.name || fallbackDag[idx]?.name || variant),
        op_type: opTypeMap[variant] ?? fallbackDag[idx]?.type ?? 'box',
        enabled: n?.enabled !== false,
        params:
          body && typeof body === 'object' && !Array.isArray(body)
            ? (body as Record<string, unknown>)
            : fallbackDag[idx]?.params ?? {},
      };
    })
  );
}

export interface UseScenePresetsOptions {
  activePreset: string;
  setActivePreset: React.Dispatch<React.SetStateAction<string>>;
  endpointUrl?: string;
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
 * Builds a declarative primitive `CadPart` with a collision-free `id` resolved against
 * `existingParts` and any `extraExistingIds` (P5-T119). Mesh is hydrated by Rust.
 */
export function buildPrimitivePart(
  type: DagNodeType,
  _quality: QualityPreset,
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

  let params: Record<string, any> = { width: 0.06, height: 0.04, depth: 0.04 };

  if (type === 'cylinder') {
    params = { radius: 0.025, height: 0.07 };
  } else if (type === 'sphere') {
    params = { radius: 0.032 };
  } else if (type === 'cone') {
    params = { radius_bottom: 0.03, radius_top: 0.008, height: 0.065 };
  } else if (type === 'polygon_prism') {
    params = {
      sides: 6,
      width_across_flats: 0.017,
      height: 0.008,
      chamfer_radius: 0.0008,
    };
  } else if (type === 'spur_gear') {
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
    params = { profile, angle_deg: 180 };
  } else if (type === 'wheel_rim') {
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
    mesh: createEmptyMeshGeometry(),
    visible: true,
    position: [offset, 0, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
  };
}

/**
 * Manages parametric preset loading, compiled Rust STL hydration,
 * local STL file import, primitive creation, and tessellation quality cycling
 * directly against the Rust `mcp-cad-server` HTTP/MCP API.
 */
export function useScenePresets({
  activePreset,
  setActivePreset,
  endpointUrl = '',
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
  const presetSeqRef = useRef<number>(0);

  useEffect(() => {
    pendingImportIdsRef.current.clear();
  }, [parts]);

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

  const loadScenePreset = useCallback(
    (
      presetId: string,
      q: QualityPreset = quality,
      keepRenderMode?: RenderMode,
      preferRustStl: boolean = useCompiledRustStl
    ) => {
      const seq = ++presetSeqRef.current;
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
          return;
        }
      }

      if (!built || typeof fetch !== 'function') {
        return;
      }

      if (presetId === EMPTY_SCENE_PRESET_ID) {
        void executeRemoteWindowsMcpTool(endpointUrl, 'clear_scene', {}).catch(
          () => null
        );
        return;
      }

      void (async () => {
        try {
          const listRes = await executeRemoteWindowsMcpTool(
            endpointUrl,
            'list_parts',
            { length_unit: 'm' }
          ).catch(() => null);
          const deleteOps: RustMcpOperation[] = [];
          if (listRes?.ok && Array.isArray(listRes.payload?.parts)) {
            for (const existing of listRes.payload.parts) {
              const existingId = existing?.id ?? existing?.part_id;
              if (typeof existingId === 'string' && existingId.length > 0) {
                deleteOps.push({
                  tool: 'delete_part',
                  args: { part_id: existingId },
                });
              }
            }
          }
          const ops: RustMcpOperation[] = [
            ...deleteOps,
            { tool: 'set_units', args: { length_unit: 'm' } },
          ];
          const definedCustom = new Set<string>();
          const rustQuality = mapQualityPresetToRust(q);

          for (const part of built.parts) {
            const { rustMaterialId, defineMaterialOp } =
              resolveRustMaterialForPart(part.materialId, materials);
            if (defineMaterialOp && !definedCustom.has(rustMaterialId)) {
              definedCustom.add(rustMaterialId);
              ops.push(defineMaterialOp);
            }
            ops.push({
              tool: 'create_part',
              args: {
                part_id: part.id,
                name: part.name,
                material: rustMaterialId,
                is_fixed: Boolean(part.isFixed),
              },
            });
            for (const node of part.dag) {
              const op = mapDagNodeToRustOperation(part.id, node);
              if (op) ops.push(op);
            }
            ops.push({
              tool: 'tessellate_part',
              args: { part_id: part.id, quality: rustQuality },
            });
          }

          const batchRes = await executeRemoteWindowsMcpTool(
            endpointUrl,
            'batch_cad_operations',
            {
              operations: ops.map((o) => ({ tool: o.tool, params: o.args })),
            }
          );
          if (!batchRes.ok) {
            throw new Error(batchRes.errorMessage || 'batch_cad_operations failed');
          }
          if (seq !== presetSeqRef.current) return;

          // Fetch local-space binary meshes + authoritative Rust UUID DAGs
          const hydrated = await Promise.all(
            built.parts.map(async (part) => {
              const mat = getMaterialById(part.materialId, materials);
              const [mesh, treeRes] = await Promise.all([
                fetchRustPartMeshBinary(part.id, {
                  endpointUrl,
                  density: mat.density,
                }),
                executeRemoteWindowsMcpTool(endpointUrl, 'get_feature_tree', {
                  part_id: part.id,
                  length_unit: 'm',
                }).catch(() => null),
              ]);
              const dag = treeRes?.ok
                ? mapRustGetFeatureTreeToDag(treeRes.payload, part.dag)
                : part.dag;
              return { ...part, dag, mesh };
            })
          );
          if (seq !== presetSeqRef.current) return;

          // Apply world placement transforms & create kinematic joints in Rust
          const assemblyOps: RustMcpOperation[] = [];
          for (const part of hydrated) {
            const hasPos = part.position.some((v) => Math.abs(v) > 1e-9);
            const hasRot = part.rotation.some((v) => Math.abs(v) > 1e-9);
            const hasScale = part.scale.some((v) => Math.abs(v - 1) > 1e-6);
            if (hasPos || hasRot || hasScale) {
              const tArgs: Record<string, unknown> = {
                part_id: part.id,
                length_unit: 'm',
              };
              if (hasPos) tArgs.translation = part.position;
              if (hasRot) {
                tArgs.rotation_deg = part.rotation.map(
                  (r) => (r * 180) / Math.PI
                );
              }
              if (hasScale) tArgs.scale = part.scale;
              assemblyOps.push({ tool: 'transform_part', args: tArgs });
            }
          }
          for (const joint of built.joints) {
            const partA =
              !joint.partA || joint.partA === 'world' ? 'ground' : joint.partA;
            const partB =
              !joint.partB || joint.partB === 'world' ? 'ground' : joint.partB;
            const jArgs: Record<string, unknown> = {
              joint_id: joint.id,
              joint_type: joint.type,
              part_a: partA,
              part_b: partB,
              length_unit: 'm',
              anchor_a: joint.anchor,
              anchor_b: joint.anchorB ?? joint.anchor,
              axis: joint.axis,
            };
            if (joint.type === 'gear' && joint.gearRatio !== undefined) {
              jArgs.ratio = joint.gearRatio;
            }
            assemblyOps.push({ tool: 'create_joint', args: jArgs });
            if (
              joint.motorEnabled &&
              (joint.type === 'revolute' || joint.type === 'prismatic')
            ) {
              const targetVel =
                joint.type === 'prismatic'
                  ? joint.motorLinearSpeedMs ?? 0
                  : (joint.motorSpeedRpm * 2 * Math.PI) / 60;
              assemblyOps.push({
                tool: 'set_joint_motor',
                args: {
                  joint_id: joint.id,
                  target_velocity: targetVel,
                  max_force: Math.max(0.5, joint.motorTorqueNm || 20),
                },
              });
            }
          }
          if (assemblyOps.length > 0) {
            await executeRemoteWindowsMcpTool(
              endpointUrl,
              'batch_cad_operations',
              {
                operations: assemblyOps.map((o) => ({
                  tool: o.tool,
                  params: o.args,
                })),
              }
            ).catch(() => null);
          }
          if (seq !== presetSeqRef.current) return;

          // Run initial FEA if preset defines FEA boundary conditions (e.g. bracket_fea)
          let nextFeaResult: FeaSimulationResult | null = null;
          if (built.feaConditions && hydrated.length > 0) {
            const target = hydrated[0];
            const fixedFaces = built.feaConditions
              .filter((c) => c.type === 'fixed')
              .map((c) => c.region);
            const appliedForces = built.feaConditions
              .filter((c) => c.type === 'force')
              .map((c) => ({
                face_id: c.region,
                force_vector: c.forceVector || [0, -1000, 0],
              }));
            const feaRes = await executeRemoteWindowsMcpTool(
              endpointUrl,
              'run_fea_analysis',
              {
                part_id: target.id,
                fixed_faces: fixedFaces,
                applied_forces: appliedForces,
                length_unit: 'm',
              }
            );
            if (feaRes.ok && seq === presetSeqRef.current) {
              const field = await fetchRustPartFeaField(target.id, endpointUrl);
              if (seq !== presetSeqRef.current) return;
              target.mesh = {
                ...target.mesh,
                feaStressMPa: new Float32Array(field.vertex_stress_mpa),
                feaDisplacements: new Float32Array(
                  field.vertex_displacements_m.flat()
                ),
              };
              const p = feaRes.payload || {};
              nextFeaResult = {
                partId: target.id,
                nodeCount: Number(p.node_count ?? field.vertex_stress_mpa.length),
                tetrahedraCount: Number(p.element_count ?? 0),
                maxDisplacementMm: Number(
                  p.max_displacement_mm ?? field.max_displacement_m * 1000
                ),
                maxVonMisesMPa: Number(
                  p.max_von_mises_mpa ?? field.max_von_mises_mpa
                ),
                minVonMisesMPa: 0,
                yieldStrengthMPa: Number(p.yield_strength_mpa ?? 276),
                safetyFactor: Number(
                  p.safety_factor ?? field.min_safety_factor
                ),
                status:
                  (field.safety_status as FeaSimulationResult['status']) ||
                  'SAFE',
                solveTimeMs: Number(p.computation_time_ms ?? 0),
                conditions: built.feaConditions,
                elementOrder:
                  Number(p.element_order ?? field.element_order) === 2
                    ? 'TET10'
                    : 'TET4',
              };
            }
          }

          if (seq !== presetSeqRef.current) return;
          setParts(hydrated);
          if (nextFeaResult) {
            setFeaResult(nextFeaResult);
          }
          setFitTrigger((c) => c + 1);
        } catch (err: any) {
          if (seq === presetSeqRef.current) {
            showToast(
              err?.message || `Rust не смог построить пресет ${presetId}`,
              'error'
            );
          }
        }
      })();
    },
    [
      endpointUrl,
      handleLoadNativeStlUrl,
      materials,
      onClearSculptStacks,
      onResetDestructionOnPreset,
      quality,
      renderMode,
      setActivePreset,
      setFeaResult,
      setFitTrigger,
      setIsSimulatingPhysics,
      setJoints,
      setParts,
      setRenderMode,
      setSelectedPartId,
      showToast,
      useCompiledRustStl,
    ]
  );

  const handleImportStlFile = useCallback(
    async (file: File) => {
      try {
        const buffer = await file.arrayBuffer();
        const currentParts = partsRef?.current ?? parts;
        const knownIds = new Set<string>(currentParts.map((p) => p.id));
        for (const id of pendingImportIdsRef.current) {
          knownIds.add(id);
        }
        const basePartId =
          file.name.replace(/\.stl$/i, '').trim() || `stl_${Date.now()}`;
        const partId = resolveUniquePartId(basePartId, knownIds);
        pendingImportIdsRef.current.add(partId);

        const imported = await importStlBytesToRust(buffer, {
          name: file.name,
          material: 'steel_1045',
          partId,
          stlUnit: 'm',
          endpointUrl,
        });

        const mesh = await fetchRustPartMeshBinary(imported.part_id, {
          endpointUrl,
          density: 7850,
        });

        const newPart = buildUploadedStlPart(
          file.name,
          mesh,
          imported.part_id,
          knownIds
        );
        newPart.id = imported.part_id;
        setParts((prev) => appendUploadedStlPart(prev, newPart));
        setSelectedPartId(newPart.id);
        setFitTrigger((c) => c + 1);
        showToast(
          `Imported ${file.name} (${mesh.triangleCount.toLocaleString()} triangles)`
        );
      } catch (err: any) {
        showToast(err.message || 'Failed to import STL file', 'error');
      }
    },
    [endpointUrl, parts, partsRef, setFitTrigger, setParts, setSelectedPartId, showToast]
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

      if (typeof fetch !== 'function') return;
      void (async () => {
        try {
          const mat = getMaterialById(newPart.materialId, materialsRef.current);
          const { rustMaterialId } = resolveRustMaterialForPart(
            newPart.materialId,
            materialsRef.current
          );
          const ops: RustMcpOperation[] = [
            { tool: 'set_units', args: { length_unit: 'm' } },
            {
              tool: 'create_part',
              args: {
                part_id: newPart.id,
                name: newPart.name,
                material: rustMaterialId,
                is_fixed: false,
              },
            },
          ];
          const primOp = mapDagNodeToRustOperation(newPart.id, newPart.dag[0]);
          if (primOp) ops.push(primOp);
          ops.push({
            tool: 'tessellate_part',
            args: {
              part_id: newPart.id,
              quality: mapQualityPresetToRust(quality),
            },
          });

          const res = await executeRemoteWindowsMcpTool(
            endpointUrl,
            'batch_cad_operations',
            { operations: ops.map((o) => ({ tool: o.tool, params: o.args })) }
          );
          if (!res.ok) {
            throw new Error(res.errorMessage || 'Failed creating primitive');
          }
          const [mesh, treeRes] = await Promise.all([
            fetchRustPartMeshBinary(newPart.id, {
              endpointUrl,
              density: mat.density,
            }),
            executeRemoteWindowsMcpTool(endpointUrl, 'get_feature_tree', {
              part_id: newPart.id,
              length_unit: 'm',
            }).catch(() => null),
          ]);
          const nextDag = treeRes?.ok
            ? mapRustGetFeatureTreeToDag(treeRes.payload, newPart.dag)
            : newPart.dag;

          if (newPart.position.some((v) => Math.abs(v) > 1e-9)) {
            await executeRemoteWindowsMcpTool(endpointUrl, 'transform_part', {
              part_id: newPart.id,
              translation: newPart.position,
              length_unit: 'm',
            }).catch(() => null);
          }

          setParts((prev) =>
            prev.map((p) =>
              p.id === newPart.id ? { ...p, mesh, dag: nextDag } : p
            )
          );
          setFitTrigger((c) => c + 1);
        } catch (err: any) {
          showToast(
            err?.message || `Ошибка создания примитива ${type}`,
            'error'
          );
        }
      })();
    },
    [
      endpointUrl,
      materialsRef,
      parts,
      partsRef,
      quality,
      setFitTrigger,
      setParts,
      setSelectedPartId,
      showToast,
    ]
  );

  const reTessellateAllParts = useCallback(
    async (nextQ: QualityPreset) => {
      if (typeof fetch !== 'function') return;
      const rustQuality = mapQualityPresetToRust(nextQ);
      const currentParts = partsRef?.current ?? parts;
      const updatedMeshes = new Map<string, CadPart['mesh']>();

      await Promise.all(
        currentParts.map(async (p) => {
          if (p.nativeStlUrl && p.dag.length === 1) return;
          try {
            const mat = getMaterialById(p.materialId, materialsRef.current);
            const tRes = await executeRemoteWindowsMcpTool(
              endpointUrl,
              'tessellate_part',
              { part_id: p.id, quality: rustQuality }
            );
            if (!tRes.ok) return;
            const mesh = await fetchRustPartMeshBinary(p.id, {
              endpointUrl,
              density: mat.density,
            });
            updatedMeshes.set(
              p.id,
              rescaleMeshForDensity(mesh, mat.density)
            );
          } catch {
            // Keep existing mesh if part is not synced on Rust
          }
        })
      );

      if (updatedMeshes.size > 0) {
        setParts((prev) =>
          prev.map((p) => {
            const nextMesh = updatedMeshes.get(p.id);
            return nextMesh ? { ...p, mesh: nextMesh } : p;
          })
        );
      }
    },
    [endpointUrl, materialsRef, parts, partsRef, setParts]
  );

  const handleChangeQuality = useCallback(
    (q: QualityPreset) => {
      setQuality(q);
      void reTessellateAllParts(q);
    },
    [reTessellateAllParts, setQuality]
  );

  const cycleQualityPreset = useCallback(() => {
    setQuality((prev) => {
      const next: QualityPreset =
        prev === 'draft' ? 'standard' : prev === 'standard' ? 'fine' : 'draft';
      void reTessellateAllParts(next);
      return next;
    });
  }, [reTessellateAllParts, setQuality]);

  const handleToggleRustStlSource = useCallback(() => {
    const nextVal = !useCompiledRustStl;
    setUseCompiledRustStl(nextVal);
    loadScenePreset(activePreset, quality, renderMode, nextVal);
  }, [activePreset, loadScenePreset, quality, renderMode, useCompiledRustStl]);

  const cancelPendingPresetLoads = useCallback(() => {
    presetSeqRef.current += 1;
    pendingImportIdsRef.current.clear();
  }, []);

  return {
    useCompiledRustStl,
    loadScenePreset,
    cancelPendingPresetLoads,
    handleLoadNativeStlUrl,
    handleImportStlFile,
    handleAddPrimitive,
    handleChangeQuality,
    cycleQualityPreset,
    handleToggleRustStlSource,
  };
}
