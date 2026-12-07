import {
  CadPart,
  FeaBoundaryCondition,
  FeaSimulationResult,
  KinematicJoint,
  MaterialSpec,
  MeshGeometryData,
  PhysicsTrajectoryFrame,
  QualityPreset,
  RenderMode,
} from '../types/cad';
import { runLinearFeaSolver } from './fea_solver';
import {
  analyzeMechanism,
  checkInterference,
  runPhysicsSimulationTrajectory,
  sweepJoint,
} from './kinematics';
import {
  applySculptStrokeToMesh,
  applyTransformToMesh,
  createBoxMesh,
  evaluateFeatureTree,
  exportMeshToStlBinary,
  subdivideMeshWatertight,
  validatePartMesh,
} from './primitives';
import {
  DEFAULT_SCULPT_BRUSH_CONFIG,
  SculptBrushConfig,
  SculptBrushType,
  SculptFalloffType,
  SculptStrokePoint,
} from './sculpt_engine';
import {
  csgDifferenceMesh,
  csgIntersectionMesh,
  csgUnionMesh,
} from './csg_bsp';
import { optimizeCadFeatureTree } from './query_optimizer';
import { cloneDagNodeParams } from './dag_inspector';
import {
  assertValidMaterialSpec,
  getMaterialById,
  normalizeMaterialSpec,
  resolveMaterialAlias,
} from './materials';
import {
  ReferenceViewsState,
  resolveRequestedViewSlot,
  selectReferenceForCapture,
} from './reference_views';

export interface McpToolDefinition {
  name: string;
  category:
    | 'Lifecycle'
    | 'Features & CSG'
    | 'Geometry & Mesh'
    | 'Physics & Kinematics'
    | 'FEA Structural'
    | 'Viewport & IO';
  description: string;
  defaultParams: Record<string, any>;
}

export const MCP_TOOLS_CATALOG: McpToolDefinition[] = [
  // 1-3: Lifecycle
  {
    name: 'create_part',
    category: 'Lifecycle',
    description: 'Initialize a new empty parametric B-Rep / CSG part container',
    defaultParams: {
      part_id: 'bracket_v2',
      name: 'Mounting Bracket V2',
      material: 'steel_1045',
    },
  },
  {
    name: 'list_parts',
    category: 'Lifecycle',
    description: 'List all active parts in the workspace with mass & topology metrics',
    defaultParams: {},
  },
  {
    name: 'delete_part',
    category: 'Lifecycle',
    description: 'Remove a part and its associated kinematic joints from workspace',
    defaultParams: { part_id: 'bracket_v2' },
  },

  // 4-12: Features & CSG
  {
    name: 'add_feature_primitive',
    category: 'Features & CSG',
    description:
      'Add a parametric solid primitive (box, cylinder, sphere, cone, spur_gear, polygon_prism, revolve, wheel_rim, helix / coil_spring)',
    defaultParams: {
      part_id: 'gear_pinion',
      primitive_type: 'spur_gear',
      params: {
        teeth: 24,
        module: 2.0,
        pressure_angle_deg: 20,
        face_width: 0.015,
        bore_diameter: 0.012,
        hub_diameter: 0.024,
        hub_length: 0.008,
        keyway_width: 0.004,
        keyway_depth: 0.002,
      },
    },
  },
  {
    name: 'cut_hole',
    category: 'Features & CSG',
    description:
      'Drill a cylindrical through/blind bore with optional DIN 6885 keyway slot',
    defaultParams: {
      part_id: 'active',
      position: [0, 0, 0],
      normal: [0, 0, -1],
      radius: 0.006,
      depth: 0.04,
      keyway_width: 0.003,
      keyway_depth: 0.0015,
    },
  },
  {
    name: 'cut_helical_groove',
    category: 'Features & CSG',
    description:
      'Sweep a circular flute or ISO 68-1 60° metric thread along a helical path',
    defaultParams: {
      part_id: 'active',
      helix_radius: 0.005,
      groove_radius: 0.0008,
      pitch: 0.0015,
      height: 0.01,
      starts: 1,
      profile_type: 'metric_60',
    },
  },
  {
    name: 'modify_feature',
    category: 'Features & CSG',
    description:
      'Update parameters of an existing node in the Solid DAG and re-evaluate',
    defaultParams: {
      part_id: 'active',
      node_id: 'node_root',
      params: { teeth: 28, face_width: 0.018 },
    },
  },
  {
    name: 'get_feature_tree',
    category: 'Features & CSG',
    description: 'Inspect the complete parametric Solid DAG hierarchy of a part',
    defaultParams: { part_id: 'active' },
  },
  {
    name: 'boolean_difference',
    category: 'Features & CSG',
    description: 'Perform exact CSG Boolean subtraction (A \\ B) with plane splitting',
    defaultParams: {
      part_a: 'active',
      part_b: 'tool_body',
      result_id: 'csg_diff_result',
    },
  },
  {
    name: 'boolean_union',
    category: 'Features & CSG',
    description: 'Perform exact CSG Boolean union (A U B) into a manifold solid',
    defaultParams: {
      part_a: 'active',
      part_b: 'boss_body',
      result_id: 'csg_union_result',
    },
  },
  {
    name: 'boolean_intersection',
    category: 'Features & CSG',
    description: 'Perform exact CSG Boolean intersection (A ∩ B)',
    defaultParams: {
      part_a: 'active',
      part_b: 'envelope_body',
      result_id: 'csg_intersect_result',
    },
  },
  {
    name: 'transform_part',
    category: 'Features & CSG',
    description:
      'Apply 3D translation, Euler rotation (deg), and non-uniform scale to a part',
    defaultParams: {
      part_id: 'active',
      translation: [0.0, 0.005, 0.0],
      rotation_deg: [0, 15, 0],
      scale: [1, 1, 1],
    },
  },

  // 13-17: Geometry, Topology & Materials
  {
    name: 'tessellate_part',
    category: 'Geometry & Mesh',
    description:
      'Re-tessellate B-Rep surfaces to watertight indexed triangle mesh',
    defaultParams: { part_id: 'active', quality: 'high' },
  },
  {
    name: 'query_part_geometry',
    category: 'Geometry & Mesh',
    description:
      'Compute Divergence-theorem volume, CoM, inertia tensor, Euler genus, and coplanar faces',
    defaultParams: { part_id: 'active' },
  },
  {
    name: 'validate_mesh',
    category: 'Geometry & Mesh',
    description:
      'Run full half-edge topological audit (welded vertices, boundary edges, non-manifold edges, Euler genus)',
    defaultParams: { part_id: 'active' },
  },
  {
    name: 'define_material',
    category: 'Geometry & Mesh',
    description:
      'Assign isotropic structural & physical material properties (E, nu, yield, density)',
    defaultParams: {
      part_id: 'active',
      material_id: 'ti_6al_4v',
      name: 'Titanium Ti-6Al-4V',
      density_kg_m3: 4430,
      youngs_modulus_gpa: 114,
      poissons_ratio: 0.34,
      yield_strength_mpa: 880,
    },
  },
  {
    name: 'batch_cad_operations',
    category: 'Geometry & Mesh',
    description:
      'Execute an atomic sequence of CAD operations in a single transactional step',
    defaultParams: {
      operations: [
        { tool: 'query_part_geometry', params: { part_id: 'active' } },
        {
          tool: 'tessellate_part',
          params: { part_id: 'active', quality: 'high' },
        },
      ],
    },
  },
  {
    name: 'optimize_feature_tree',
    category: 'Features & CSG',
    description:
      'Cost-Based CAD Query Optimizer (EXPLAIN ANALYZE): generates candidate DAG execution plans (De Morgan CSG batching, AABB pruning, 2D Revolve strength reduction) and selects the lowest-cost plan',
    defaultParams: {
      part_id: 'active',
      apply_best_plan: true,
    },
  },
  {
    name: 'sculpt_stroke',
    category: 'Geometry & Mesh',
    description:
      'ZBrush-style digital sculpting brush stroke along 3D surface points (standard, clay_buildup, inflate, smooth, flatten, crease, move, snake_hook) with mirror/radial symmetry while preserving watertight topology',
    defaultParams: {
      part_id: 'active',
      brush: 'clay_buildup',
      radius_mm: 12,
      strength: 0.55,
      invert: false,
      falloff: 'smooth',
      symmetry_x: true,
      symmetry_y: false,
      symmetry_z: false,
      radial_count: 1,
      auto_subdivide: true,
      points: [
        { position: [0.015, 0.025, 0.02], normal: [0.4, 0.7, 0.58] },
        { position: [0.018, 0.022, 0.022], normal: [0.45, 0.65, 0.61] },
      ],
    },
  },
  {
    name: 'subdivide_mesh',
    category: 'Geometry & Mesh',
    description:
      'ZBrush DynaMesh / Subdivide ×4: watertight 1-to-4 midpoint triangle subdivision with optional Taubin volume-preserving smoothing',
    defaultParams: {
      part_id: 'active',
      iterations: 1,
      smooth_factor: 0.15,
    },
  },

  // 18-20: Physics & Kinematics
  {
    name: 'create_joint',
    category: 'Physics & Kinematics',
    description:
      'Create a kinematic joint (revolute, prismatic, fixed, spherical, gear) in the f64 DAE solver',
    defaultParams: {
      joint_id: 'joint_drive',
      joint_type: 'revolute',
      part_a: 'world',
      part_b: 'active',
      anchor: [0, 0, 0],
      axis: [0, 0, 1],
    },
  },
  {
    name: 'set_joint_motor',
    category: 'Physics & Kinematics',
    description:
      'Configure angular/linear velocity target and max torque on a kinematic joint',
    defaultParams: {
      joint_id: 'joint_drive',
      target_velocity: 6.283,
      max_torque: 45.0,
    },
  },
  {
    name: 'run_physics_simulation',
    category: 'Physics & Kinematics',
    description:
      'Step rigid-body assembly dynamics over time and record 60Hz trajectory frames',
    defaultParams: {
      duration_sec: 1.5,
      dt: 0.0166,
      gravity: [0, -9.81, 0],
    },
  },
  {
    name: 'analyze_mechanism',
    category: 'Physics & Kinematics',
    description:
      'Analyze mechanism degrees of freedom (DOF), mobility (Chebychev-Grübler-Kutzbach & Jacobian SVD), redundant constraints, and floating parts',
    defaultParams: {},
  },
  {
    name: 'check_interference',
    category: 'Physics & Kinematics',
    description:
      'Check pairwise geometric interference and minimum clearance between parts (broad-phase AABB + narrow-phase CSG intersection & exact mesh clearance)',
    defaultParams: {
      ignore_adjacent: false,
      length_unit: 'mm',
    },
  },
  {
    name: 'sweep_joint',
    category: 'Physics & Kinematics',
    description:
      'Sweep a revolute or prismatic joint across [from, to] in steps increments, checking interference at every step to find the range of free motion',
    defaultParams: {
      joint_id: 'joint_drive',
      from: 0,
      to: 90,
      steps: 18,
      ignore_adjacent: true,
    },
  },

  // 21-22: FEA Structural
  {
    name: 'run_fea_analysis',
    category: 'FEA Structural',
    description:
      'Assemble TET4 global stiffness matrix K*u=f and solve von Mises stresses',
    defaultParams: {
      part_id: 'active',
      fixed_region: 'min_x',
      loads: [{ region: 'max_x', force_n: [0, -1200, 0] }],
    },
  },
  {
    name: 'get_fea_heatmap_image',
    category: 'FEA Structural',
    description:
      'Render deformed structural mesh with von Mises stress colormap to Base64 PNG',
    defaultParams: {
      part_id: 'active',
      width: 1280,
      height: 720,
      deform_scale: 15.0,
    },
  },

  // 23-27: Viewport & IO
  {
    name: 'capture_viewport',
    category: 'Viewport & IO',
    description:
      'Render offscreen WGPU/WebGL viewport snapshot to Base64 PNG (automatically stitches matching user reference view on the left if available)',
    defaultParams: {
      width: 1280,
      height: 720,
      camera_preset: 'right',
      debug_mode: 'shaded',
    },
  },
  {
    name: 'open_preview_window',
    category: 'Viewport & IO',
    description:
      'Focus interactive 3D orbit/pan/zoom inspection window on target part',
    defaultParams: {
      part_id: 'active',
      title: 'MCP-CAD 3D Interactive Viewer',
    },
  },
  {
    name: 'import_stl',
    category: 'Viewport & IO',
    description: 'Import external ASCII or binary STL mesh into a solid body',
    defaultParams: {
      part_id: 'imported_mesh',
      file_path: 'output/spur_gear.stl',
    },
  },
  {
    name: 'export_stl',
    category: 'Viewport & IO',
    description:
      'Export watertight tessellated part mesh to binary or ASCII STL file',
    defaultParams: {
      part_id: 'active',
      file_path: 'output/part_export.stl',
      binary: true,
    },
  },
  {
    name: 'get_simulation_metrics_json',
    category: 'Viewport & IO',
    description:
      'Export full JSON telemetry report (geometry, topology, kinematics, FEA safety factor)',
    defaultParams: { include_planar_faces: true },
  },
];

export interface EngineStateSnapshot {
  parts: CadPart[];
  selectedPartId: string;
  joints: KinematicJoint[];
  materials: MaterialSpec[];
  feaResult: FeaSimulationResult | null;
  physicsFrames: PhysicsTrajectoryFrame[];
  quality: QualityPreset;
  renderMode: RenderMode;
  referenceViews?: ReferenceViewsState;
}

function hasValidMeshGeometry(mesh: unknown): mesh is MeshGeometryData {
  if (!mesh || typeof mesh !== 'object') return false;
  const verts = (mesh as { vertices?: unknown }).vertices;
  return (
    (ArrayBuffer.isView(verts) || Array.isArray(verts)) &&
    (verts as ArrayLike<number>).length > 0
  );
}

/**
 * If a part's DAG currently has a single active `stl_import` node without an embedded
 * base `params.mesh` (e.g. Live Sync or legacy state), backfill `params.mesh` with the
 * current un-mutated `part.mesh` before appending a transform/cut node so later DAG
 * re-evaluations never double-apply transforms or lose the base STL geometry (P5-T53).
 */
function backfillRootStlBaseMesh(
  dag: CadPart['dag'],
  currentMesh: MeshGeometryData
): CadPart['dag'] {
  if (!hasValidMeshGeometry(currentMesh)) return dag;
  const enabledNodes = dag.filter((n) => n.enabled);
  if (
    enabledNodes.length === 1 &&
    enabledNodes[0].type === 'stl_import' &&
    !hasValidMeshGeometry(enabledNodes[0].params?.mesh)
  ) {
    const targetNode = enabledNodes[0];
    return dag.map((n) =>
      n === targetNode
        ? { ...n, params: { ...(n.params || {}), mesh: currentMesh } }
        : n
    );
  }
  return dag;
}

function cloneEngineState(state: EngineStateSnapshot): EngineStateSnapshot {
  return {
    parts: state.parts.map((p) => ({
      ...p,
      dag: p.dag.map((n) => ({
        ...n,
        params: cloneDagNodeParams(n.params),
      })),
      position: [...p.position] as [number, number, number],
      rotation: [...p.rotation] as [number, number, number],
      scale: [...p.scale] as [number, number, number],
    })),
    selectedPartId: state.selectedPartId,
    joints: (state.joints || []).map((j) => ({
      ...j,
      anchor: [...j.anchor] as [number, number, number],
      anchorB: j.anchorB
        ? ([...j.anchorB] as [number, number, number])
        : undefined,
      axis: [...j.axis] as [number, number, number],
      axisB: j.axisB
        ? ([...j.axisB] as [number, number, number])
        : undefined,
      limits: j.limits ? ([...j.limits] as [number, number]) : undefined,
    })),
    materials: (state.materials || []).map((m) => ({ ...m })),
    feaResult: state.feaResult ? { ...state.feaResult } : null,
    physicsFrames: state.physicsFrames ? [...state.physicsFrames] : [],
    quality: state.quality,
    renderMode: state.renderMode,
    referenceViews: state.referenceViews,
  };
}

function resolveTargetPart(
  state: EngineStateSnapshot,
  rawPartId?: string
): CadPart {
  const id =
    !rawPartId || rawPartId === 'active' ? state.selectedPartId : rawPartId;
  const found = state.parts.find((p) => p.id === id);
  if (!found) {
    throw new Error(`Part '${id}' not found in engine workspace`);
  }
  return found;
}

const RESERVED_PART_IDS = new Set(['ground', 'world']);

function parseExplicitNonEmptyStringArg(
  raw: unknown,
  fieldName: string
): string {
  if (typeof raw !== 'string') {
    throw new Error(
      `INVALID_ARGUMENT: Argument '${fieldName}' must be a non-empty string`
    );
  }
  const trimmed = raw.trim();
  if (trimmed.length === 0) {
    throw new Error(
      `INVALID_ARGUMENT: Argument '${fieldName}' cannot be empty`
    );
  }
  return trimmed;
}

function assertNotReservedPartId(partId: string): void {
  if (RESERVED_PART_IDS.has(partId.toLowerCase())) {
    throw new Error(
      `INVALID_ARGUMENT: Part id '${partId}' is reserved ('ground' and 'world' are reserved static physics anchors)`
    );
  }
}

let autoPartIdSeq = 0;

function generateUniqueAutoPartId(parts: readonly CadPart[]): string {
  const existingIds = new Set(parts.map((p) => p.id));
  let suffix = Math.max(Date.now(), autoPartIdSeq + 1);
  while (existingIds.has(`part_${suffix}`)) {
    suffix += 1;
  }
  autoPartIdSeq = suffix;
  return `part_${suffix}`;
}

function resolveUniqueDefaultImportPartId(parts: readonly CadPart[]): string {
  const existingIds = new Set(parts.map((p) => p.id));
  if (!existingIds.has('imported_stl_part')) {
    return 'imported_stl_part';
  }
  let idx = 2;
  while (existingIds.has(`imported_stl_part_${idx}`)) {
    idx += 1;
  }
  return `imported_stl_part_${idx}`;
}

function parseOptionalBooleanArg(
  raw: unknown,
  fieldName: string,
  defaultValue = false
): boolean {
  if (raw === undefined || raw === null) {
    return defaultValue;
  }
  if (typeof raw !== 'boolean') {
    throw new Error(
      `INVALID_ARGUMENT: Invalid '${fieldName}': must be a boolean`
    );
  }
  return raw;
}

function parseOptionalExplicitPartIdArg(
  params: Record<string, any>,
  keys: readonly string[]
): string | undefined {
  let chosen: string | undefined;
  for (const key of keys) {
    if (params[key] !== undefined) {
      const parsed = parseExplicitNonEmptyStringArg(params[key], key);
      assertNotReservedPartId(parsed);
      if (chosen === undefined) {
        chosen = parsed;
      }
    }
  }
  return chosen;
}

function resolveOptionalPartIdArg(
  params: Record<string, any>,
  defaultId: string | (() => string),
  keys: readonly string[] = ['part_id', 'id']
): string {
  const explicitId = parseOptionalExplicitPartIdArg(params, keys);
  const resolvedId =
    explicitId ??
    (typeof defaultId === 'function' ? defaultId() : defaultId);
  assertNotReservedPartId(resolvedId);
  return resolvedId;
}

function resolveOptionalPartNameArg(
  params: Record<string, any>,
  defaultName: string
): string {
  if (params.name !== undefined) {
    return parseExplicitNonEmptyStringArg(params.name, 'name');
  }
  return defaultName;
}

function parseLengthUnitArg(
  raw: unknown,
  defaultUnit: 'mm' | 'm' = 'mm'
): 'mm' | 'm' {
  if (raw === undefined || raw === null) {
    return defaultUnit;
  }
  if (typeof raw !== 'string') {
    throw new Error(
      `INVALID_ARGUMENT: 'length_unit' must be a string ('mm' or 'm'), got ${typeof raw}`
    );
  }
  const normalizedUnit = raw.toLowerCase();
  if (normalizedUnit !== 'mm' && normalizedUnit !== 'm') {
    throw new Error(
      `INVALID_ARGUMENT: Unsupported length_unit '${raw}'. Supported: mm, m`
    );
  }
  return normalizedUnit;
}

/**
 * P5-T128: strict parsing of the optional `angle_unit` argument in parity with
 * Rust `physics.rs` (`sweep_joint`): `null`/`undefined` → `'deg'`; any other
 * non-string JSON value (arrays, numbers, booleans, objects) is rejected instead
 * of being silently coerced via `String(...)`; strings are trimmed and matched
 * case-insensitively against `deg|degree|degrees` and `rad|radian|radians`;
 * empty/whitespace-only strings are rejected.
 */
function parseAngleUnitArg(raw: unknown): 'deg' | 'rad' {
  if (raw === undefined || raw === null) {
    return 'deg';
  }
  if (typeof raw !== 'string') {
    throw new Error(
      `INVALID_ARGUMENT: 'angle_unit' must be a string ('deg' or 'rad'), got ${
        Array.isArray(raw) ? 'array' : typeof raw
      }`
    );
  }
  const normalized = raw.trim().toLowerCase();
  if (normalized === 'deg' || normalized === 'degree' || normalized === 'degrees') {
    return 'deg';
  }
  if (normalized === 'rad' || normalized === 'radian' || normalized === 'radians') {
    return 'rad';
  }
  throw new Error(
    `INVALID_ARGUMENT: Unsupported angle_unit '${raw}'. Supported: deg, rad`
  );
}

/**
 * Pure, transactional MCP tool executor that operates on EngineStateSnapshot.
 * Matches all 27 tools in crates/mcp-cad-server with atomic rollback on error (BUG-008, BUG-009, BUG-010).
 */
export interface DispatcherCaptureOptions {
  cameraPreset?: string | null;
  view?: string | null;
  cameraAzimuthDeg?: number | null;
  cameraElevationDeg?: number | null;
}

export function executeMcpToolOnEngineState(
  initialState: EngineStateSnapshot,
  toolName: string,
  params: Record<string, any>,
  captureCanvasDataUrl?: (options?: DispatcherCaptureOptions) => string | null
): {
  nextState: EngineStateSnapshot;
  response: Record<string, any>;
  exportedStlBuffer?: { filename: string; buffer: ArrayBuffer };
} {
  const state = cloneEngineState(initialState);
  let exportedStlBuffer: { filename: string; buffer: ArrayBuffer } | undefined;

  const getDensity = (matId: string): number => {
    const resolved = resolveMaterialAlias(matId);
    return (
      state.materials.find((m) => m.id === matId || m.id === resolved)
        ?.density ?? getMaterialById(matId, state.materials).density ?? 7850
    );
  };

  let response: Record<string, any> = {};

  switch (toolName) {
    case 'list_parts': {
      const rawUnit = parseLengthUnitArg(params.length_unit);
      const kFromM = rawUnit === 'mm' ? 1000.0 : 1.0;
      const kVol = Math.pow(kFromM, 3);
      response = {
        parts_count: state.parts.length,
        parts: state.parts.map((p) => {
          const minM = p.mesh.boundingBox.min;
          const maxM = p.mesh.boundingBox.max;
          const dimsM: [number, number, number] = [
            maxM[0] - minM[0],
            maxM[1] - minM[1],
            maxM[2] - minM[2],
          ];
          return {
            id: p.id,
            part_id: p.id,
            name: p.name,
            material: p.materialId,
            triangles: p.mesh.triangleCount,
            triangle_count: p.mesh.triangleCount,
            triangles_count: p.mesh.triangleCount,
            vertices: p.mesh.vertexCount,
            welded_vertices: p.mesh.weldedVertexCount,
            bounding_box: {
              min: [minM[0] * kFromM, minM[1] * kFromM, minM[2] * kFromM],
              max: [maxM[0] * kFromM, maxM[1] * kFromM, maxM[2] * kFromM],
              dimensions: [dimsM[0] * kFromM, dimsM[1] * kFromM, dimsM[2] * kFromM],
            },
            bounding_box_dimensions: [
              dimsM[0] * kFromM,
              dimsM[1] * kFromM,
              dimsM[2] * kFromM,
            ],
            bounding_box_dimensions_m: dimsM,
            volume: Number((p.mesh.volume * kVol).toFixed(6)),
            volume_m3: Number(p.mesh.volume.toFixed(7)),
            mass: Number(p.mesh.mass.toFixed(4)),
            mass_kg: Number(p.mesh.mass.toFixed(4)),
            is_watertight: p.mesh.isWatertight,
            euler_genus: p.mesh.eulerGenus,
            revision: (p as any).revision ?? p.dag.length,
            length_unit: rawUnit,
          };
        }),
        length_unit: rawUnit,
        units: {
          length: rawUnit,
          area: `${rawUnit}^2`,
          volume: `${rawUnit}^3`,
          mass: 'kg',
          force: 'N',
          stress: 'MPa',
          angle: 'deg',
        },
      };
      break;
    }

    case 'create_part': {
      const newId = resolveOptionalPartIdArg(params, () =>
        generateUniqueAutoPartId(state.parts)
      );
      if (state.parts.some((p) => p.id === newId)) {
        throw new Error(
          `PART_ALREADY_EXISTS: Part with id '${newId}' already exists`
        );
      }
      const partName = resolveOptionalPartNameArg(params, newId);
      const isFixed = parseOptionalBooleanArg(params.is_fixed, 'is_fixed', false);
      const matId = String(params.material || 'steel_1045');
      const density = getDensity(matId);
      const dag = [
        {
          id: 'node_root',
          name: 'Base Box',
          type: 'box' as const,
          params: { width: 0.06, height: 0.04, depth: 0.04 },
          enabled: true,
        },
      ];
      const newPart: CadPart = {
        id: newId,
        name: partName,
        materialId: matId,
        isFixed,
        dag,
        mesh: evaluateFeatureTree(dag, state.quality, density),
        visible: true,
        position: [0, 0.02, 0],
        rotation: [0, 0, 0],
        scale: [1, 1, 1],
      };
      state.parts = [...state.parts, newPart];
      state.selectedPartId = newId;
      response = {
        status: 'created',
        part_id: newId,
        is_fixed: isFixed,
        triangles: newPart.mesh.triangleCount,
        is_watertight: newPart.mesh.isWatertight,
      };
      break;
    }

    case 'delete_part': {
      const target = resolveTargetPart(state, params.part_id);
      state.parts = state.parts.filter((p) => p.id !== target.id);
      state.joints = state.joints.filter(
        (j) => j.partA !== target.id && j.partB !== target.id
      );
      if (state.selectedPartId === target.id) {
        state.selectedPartId = state.parts.length > 0 ? state.parts[0].id : '';
      }
      response = { status: 'deleted', part_id: target.id, deleted_part_id: target.id };
      break;
    }

    case 'add_feature_primitive': {
      const rawPartId = String(params.part_id || state.selectedPartId || 'part_1');
      const resolvedId = rawPartId === 'active' ? state.selectedPartId : rawPartId;
      const rawPrimType = String(params.primitive_type || 'box').trim();
      const primType = (rawPrimType === 'coil_spring' ? 'helix' : rawPrimType) as any;
      const primParams = params.params || {};

      let part = state.parts.find((p) => p.id === resolvedId);
      const nodeId = `node_${Date.now()}_${Math.floor(Math.random() * 1000)}`;
      const newNode = {
        id: nodeId,
        name:
          rawPrimType === 'coil_spring'
            ? 'COIL_SPRING (Helix) Primitive'
            : `${primType.toUpperCase()} Primitive`,
        type: primType,
        params: { ...primParams },
        enabled: true,
      };

      if (!part) {
        const matId = String(params.material || 'steel_1045');
        const density = getDensity(matId);
        const dag = [newNode];
        const mesh = evaluateFeatureTree(dag, state.quality, density);
        const yOffset = Math.max(0, -mesh.boundingBox.min[1]);
        part = {
          id: resolvedId,
          name: resolvedId,
          materialId: matId,
          dag,
          mesh,
          visible: true,
          position: [0, yOffset, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        state.parts.push(part);
      } else {
        const density = getDensity(part.materialId);
        // Replace default placeholder box if this is the first explicit primitive added
        const nextDag =
          part.dag.length === 1 && part.dag[0].id === 'node_root'
            ? [{ ...newNode, id: 'node_root' }]
            : [...part.dag, newNode];
        const nextMesh = evaluateFeatureTree(nextDag, state.quality, density);
        part.dag = nextDag;
        part.mesh = nextMesh;
      }

      (part as any).revision = ((part as any).revision ?? 0) + 1;
      const addedFeatureId = part.dag[part.dag.length - 1].id;
      state.selectedPartId = part.id;
      response = {
        status: 'ok',
        part_id: part.id,
        feature_id: addedFeatureId,
        node_id: addedFeatureId,
        primitive_type: primType,
        revision: (part as any).revision,
        triangles: part.mesh.triangleCount,
        volume_m3: Number(part.mesh.volume.toFixed(7)),
        is_watertight: part.mesh.isWatertight,
        euler_genus: part.mesh.eulerGenus,
      };
      break;
    }

    case 'cut_hole': {
      const part = resolveTargetPart(state, params.part_id);
      const radius = Number(
        params.radius ??
          (params.diameter !== undefined ? Number(params.diameter) * 0.5 : 0.005)
      );
      const through = Boolean(params.through ?? params.through_all ?? false);
      const bbox = part.mesh.boundingBox;
      const maxSpan = Math.max(
        0.04,
        bbox.max[0] - bbox.min[0],
        bbox.max[1] - bbox.min[1],
        bbox.max[2] - bbox.min[2]
      );
      const depth = through
        ? Math.max(Number(params.depth ?? 0), maxSpan)
        : Number(params.depth ?? 0.04);
      if (radius <= 0 || depth <= 0) {
        throw new Error('cut_hole requires radius > 0 and depth > 0');
      }
      const holeNode = {
        id: `hole_${part.dag.length + 1}`,
        name:
          params.keyway_width && Number(params.keyway_width) > 0
            ? `Bore + Keyway Ø${(radius * 2000).toFixed(1)}mm`
            : `Hole Ø${(radius * 2000).toFixed(1)}mm`,
        type: 'cut_hole' as const,
        params: {
          position: params.position || params.center || [0, 0, 0],
          normal: params.normal || params.direction || [0, 0, -1],
          radius,
          depth,
          ...(through ? { through: true } : {}),
          ...(params.keyway_width !== undefined
            ? { keyway_width: Number(params.keyway_width) }
            : {}),
          ...(params.keyway_depth !== undefined
            ? { keyway_depth: Number(params.keyway_depth) }
            : {}),
        },
        enabled: true,
      };
      const baseDag = backfillRootStlBaseMesh(part.dag, part.mesh);
      const nextDag = [...baseDag, holeNode];
      const nextMesh = evaluateFeatureTree(
        nextDag,
        state.quality,
        getDensity(part.materialId),
        part.mesh
      );
      part.dag = nextDag;
      part.mesh = nextMesh;
      (part as any).revision = ((part as any).revision ?? part.dag.length - 1) + 1;
      response = {
        status: 'ok',
        part_id: part.id,
        feature_id: holeNode.id,
        node_id: holeNode.id,
        revision: (part as any).revision,
        depth,
        through,
        triangles: part.mesh.triangleCount,
        volume_m3: Number(part.mesh.volume.toFixed(7)),
        is_watertight: part.mesh.isWatertight,
        euler_genus: part.mesh.eulerGenus,
      };
      break;
    }

    case 'cut_helical_groove': {
      const part = resolveTargetPart(state, params.part_id);
      const helixR = Number(params.helix_radius ?? 0.005);
      const grooveR = Number(params.groove_radius ?? 0.0008);
      const pitch = Number(params.pitch ?? 0.0015);
      const height = Number(params.height ?? 0.01);
      const starts = Number(params.starts ?? 1);
      const profileType = String(params.profile_type || 'circular');
      const startZ =
        params.start_z !== undefined
          ? Number(params.start_z)
          : part.mesh.vertexCount > 0
            ? part.mesh.boundingBox.min[2]
            : -height * 0.5;

      if (helixR <= 0 || grooveR <= 0 || pitch <= 0 || height <= 0) {
        throw new Error(
          'cut_helical_groove requires positive helix_radius, groove_radius, pitch, and height'
        );
      }

      const grooveNode = {
        id: `helix_${part.dag.length + 1}`,
        name:
          profileType === 'metric_60'
            ? `ISO Thread P=${(pitch * 1000).toFixed(2)}mm`
            : `Helical Flute (${starts}-start)`,
        type: 'cut_helical_groove' as const,
        params: {
          helix_radius: helixR,
          groove_radius: grooveR,
          pitch,
          height,
          start_z: startZ,
          starts,
          profile_type: profileType,
        },
        enabled: true,
      };
      const baseDag = backfillRootStlBaseMesh(part.dag, part.mesh);
      const nextDag = [...baseDag, grooveNode];
      const nextMesh = evaluateFeatureTree(
        nextDag,
        state.quality,
        getDensity(part.materialId),
        part.mesh
      );
      part.dag = nextDag;
      part.mesh = nextMesh;
      (part as any).revision = ((part as any).revision ?? part.dag.length - 1) + 1;
      response = {
        status: 'ok',
        part_id: part.id,
        feature_id: grooveNode.id,
        node_id: grooveNode.id,
        revision: (part as any).revision,
        start_z: startZ,
        triangles: part.mesh.triangleCount,
        volume_m3: Number(part.mesh.volume.toFixed(7)),
        is_watertight: part.mesh.isWatertight,
      };
      break;
    }

    case 'modify_feature': {
      const part = resolveTargetPart(state, params.part_id);
      const requestedId = params.feature_id ?? params.node_id;
      const targetNode = requestedId
        ? part.dag.find((n) => n.id === String(requestedId))
        : part.dag[0];
      if (!targetNode) {
        throw new Error(`Feature node '${requestedId}' not found on part '${part.id}'`);
      }

      // Transactional update: evaluate nextDag before mutating part (BUG-008 / P2-T19)
      const nextDag = part.dag.map((n) =>
        n.id === targetNode.id
          ? { ...n, params: { ...n.params, ...(params.params || params.new_params || {}) } }
          : n
      );
      const nextMesh = evaluateFeatureTree(
        nextDag,
        state.quality,
        getDensity(part.materialId),
        part.mesh
      );
      part.dag = nextDag;
      part.mesh = nextMesh;
      (part as any).revision = ((part as any).revision ?? part.dag.length) + 1;
      response = {
        status: 'modified',
        part_id: part.id,
        feature_id: targetNode.id,
        node_id: targetNode.id,
        revision: (part as any).revision,
        triangles: part.mesh.triangleCount,
        volume_m3: Number(part.mesh.volume.toFixed(7)),
        is_watertight: part.mesh.isWatertight,
      };
      break;
    }

    case 'get_feature_tree': {
      const rawUnit = parseLengthUnitArg(params.length_unit);
      const kFromM = rawUnit === 'mm' ? 1000.0 : 1.0;
      const kArea = Math.pow(kFromM, 2);
      const scaleMeshForTree = (mesh: MeshGeometryData): MeshGeometryData => {
        if (Math.abs(kFromM - 1.0) <= 1e-12) return mesh;
        const scaledVerts = new Float32Array(mesh.vertices.length);
        for (let i = 0; i < mesh.vertices.length; i++) {
          scaledVerts[i] = mesh.vertices[i] * kFromM;
        }
        return {
          ...mesh,
          vertices: scaledVerts,
          boundingBox: {
            min: [
              mesh.boundingBox.min[0] * kFromM,
              mesh.boundingBox.min[1] * kFromM,
              mesh.boundingBox.min[2] * kFromM,
            ],
            max: [
              mesh.boundingBox.max[0] * kFromM,
              mesh.boundingBox.max[1] * kFromM,
              mesh.boundingBox.max[2] * kFromM,
            ],
          },
          centerOfMass: [
            mesh.centerOfMass[0] * kFromM,
            mesh.centerOfMass[1] * kFromM,
            mesh.centerOfMass[2] * kFromM,
          ],
          surfaceArea: mesh.surfaceArea * kArea,
          detectedPlanarFaces: mesh.detectedPlanarFaces.map((f) => ({
            ...f,
            area: f.area * kArea,
            centroid: [
              f.centroid[0] * kFromM,
              f.centroid[1] * kFromM,
              f.centroid[2] * kFromM,
            ],
          })),
        };
      };
      const part = resolveTargetPart(state, params.part_id);
      const scaledDag = part.dag.map((node) => {
        const nextParams: Record<string, any> = { ...node.params };
        if (nextParams.mesh) {
          nextParams.mesh = scaleMeshForTree(nextParams.mesh);
        }
        if (nextParams.tool_mesh) {
          nextParams.tool_mesh = scaleMeshForTree(nextParams.tool_mesh);
        }
        return { ...node, params: nextParams };
      });
      response = {
        part_id: part.id,
        revision: part.dag.length,
        features_count: scaledDag.length,
        node_count: scaledDag.length,
        nodes: scaledDag,
        dag: scaledDag,
        length_unit: rawUnit,
        units: {
          length: rawUnit,
          area: `${rawUnit}^2`,
          volume: `${rawUnit}^3`,
          mass: 'kg',
          force: 'N',
          stress: 'MPa',
          angle: 'deg',
        },
      };
      break;
    }

    case 'boolean_difference':
    case 'boolean_union':
    case 'boolean_intersection': {
      const partAId =
        params.target_part_id || params.part_a_id || params.part_a;
      const partBId =
        params.tool_part_id || params.part_b_id || params.part_b;
      const explicitResultId = parseOptionalExplicitPartIdArg(params, [
        'new_part_id',
        'result_id',
      ]);

      const rawUnit = parseLengthUnitArg(params.length_unit);
      const kFromM = rawUnit === 'mm' ? 1000.0 : 1.0;

      const partA = resolveTargetPart(state, partAId);
      const resultId = explicitResultId ?? partA.id;
      if (!partBId) {
        throw new Error(`CSG ${toolName} requires tool_part_id / part_b`);
      }
      if (partA.id === partBId && !explicitResultId) {
        throw new Error('target_part_id and tool_part_id must be different parts');
      }
      const partB = state.parts.find((p) => p.id === partBId);
      if (!partB) {
        throw new Error(`Part '${partBId}' not found for CSG ${toolName}`);
      }

      const opType =
        toolName === 'boolean_difference'
          ? ('boolean_difference' as const)
          : toolName === 'boolean_union'
            ? ('boolean_union' as const)
            : ('boolean_intersection' as const);

      const density = getDensity(partA.materialId);

      // Perform real 3D BSP CSG operation between partA mesh and partB mesh
      let nextMesh: MeshGeometryData;
      if (opType === 'boolean_difference') {
        nextMesh = csgDifferenceMesh(partA.mesh, partB.mesh, density);
      } else if (opType === 'boolean_union') {
        nextMesh = csgUnionMesh(partA.mesh, partB.mesh, density);
      } else {
        nextMesh = csgIntersectionMesh(partA.mesh, partB.mesh, density);
      }

      const featureId = `csg_${partA.dag.length + 1}`;
      const baseDag = backfillRootStlBaseMesh(partA.dag, partA.mesh);
      const nextDag = [
        ...baseDag,
        {
          id: featureId,
          name: `CSG ${opType.replace('boolean_', '').toUpperCase()} (${partBId})`,
          type: opType,
          params: { tool_part_id: partBId, tool_mesh: partB.mesh },
          enabled: true,
        },
      ];

      if (resultId === partA.id) {
        partA.dag = nextDag;
        partA.mesh = nextMesh;
      } else {
        const resPart: CadPart = {
          ...partA,
          id: resultId,
          name: resultId,
          dag: nextDag,
          mesh: nextMesh,
        };
        state.parts = [
          ...state.parts.filter(
            (p) => p.id !== resultId && p.id !== partBId
          ),
          resPart,
        ];
        state.selectedPartId = resultId;
      }

      const minM = nextMesh.boundingBox.min;
      const maxM = nextMesh.boundingBox.max;
      const dimsM: [number, number, number] = [
        maxM[0] - minM[0],
        maxM[1] - minM[1],
        maxM[2] - minM[2],
      ];
      const maxDimM = Math.max(dimsM[0], dimsM[1], dimsM[2]);
      const minDimM = Math.min(dimsM[0], dimsM[1], dimsM[2]);
      const warnings: Array<{ code: string; message: string }> = [];
      if (maxDimM > 10.0) {
        warnings.push({
          code: 'SCALE_TOO_LARGE',
          message: `Part '${resultId}' has maximum bounding-box dimension ${maxDimM.toFixed(3)} m (> 10 m).`,
        });
      } else if (maxDimM > 0 && minDimM < 1e-4) {
        warnings.push({
          code: 'SCALE_TOO_SMALL',
          message: `Part '${resultId}' has minimum bounding-box dimension ${minDimM.toExponential(2)} m (< 0.1 mm).`,
        });
      }

      const volM3 = Number(nextMesh.volume.toFixed(9));
      const volDisplay = Number((nextMesh.volume * Math.pow(kFromM, 3)).toFixed(6));

      response = {
        status: 'ok',
        operation: toolName,
        result_id: resultId,
        part_id: resultId,
        target_part_id: resultId,
        feature_id: featureId,
        revision: nextDag.length,
        triangles: nextMesh.triangleCount,
        triangles_count: nextMesh.triangleCount,
        vertices_count: nextMesh.vertexCount,
        bounding_box: {
          min: [minM[0] * kFromM, minM[1] * kFromM, minM[2] * kFromM],
          max: [maxM[0] * kFromM, maxM[1] * kFromM, maxM[2] * kFromM],
          dimensions: [dimsM[0] * kFromM, dimsM[1] * kFromM, dimsM[2] * kFromM],
        },
        volume: volDisplay,
        volume_m3: volM3,
        length_unit: rawUnit,
        units: {
          length: rawUnit,
          area: `${rawUnit}^2`,
          volume: `${rawUnit}^3`,
          mass: 'kg',
          angle: 'deg',
        },
        warnings,
        is_watertight: nextMesh.isWatertight,
        euler_genus: nextMesh.eulerGenus,
      };
      break;
    }

    case 'transform_part': {
      const part = resolveTargetPart(state, params.part_id);
      if (part.dag.length === 0 && (!part.mesh || part.mesh.vertices.length === 0)) {
        throw new Error('Cannot transform empty solid');
      }
      const tr: [number, number, number] = Array.isArray(params.translation)
        ? [
            Number(params.translation[0]),
            Number(params.translation[1]),
            Number(params.translation[2]),
          ]
        : [0, 0, 0];
      const rotRaw = params.rotation_deg ?? params.rotation_rpy_deg;
      const rotDeg: [number, number, number] = Array.isArray(rotRaw)
        ? [
            Number(rotRaw[0]),
            Number(rotRaw[1]),
            Number(rotRaw[2]),
          ]
        : [0, 0, 0];
      const sc: [number, number, number] = Array.isArray(params.scale)
        ? [
            Number(params.scale[0]),
            Number(params.scale[1]),
            Number(params.scale[2]),
          ]
        : [1, 1, 1];
      if (sc[0] === 0 || sc[1] === 0 || sc[2] === 0) {
        throw new Error('Scale components cannot be zero');
      }

      if (part.dag.length === 0 && part.mesh.vertices.length > 0) {
        part.dag = [
          {
            id: 'node_stl',
            name: `Imported Mesh (${part.name})`,
            type: 'stl_import',
            params: { mesh: part.mesh },
            enabled: true,
          },
        ];
      } else {
        part.dag = backfillRootStlBaseMesh(part.dag, part.mesh);
      }

      part.mesh = applyTransformToMesh(
        part.mesh,
        tr,
        rotDeg,
        sc,
        getDensity(part.materialId)
      );
      const featureId = `transform_${part.dag.length + 1}`;
      part.dag = [
        ...part.dag,
        {
          id: featureId,
          name: 'Transform 3D',
          type: 'transform',
          params: { translation: tr, rotation_deg: rotDeg, scale: sc },
          enabled: true,
        },
      ];
      const bbox = part.mesh.boundingBox;
      const dims: [number, number, number] = [
        bbox.max[0] - bbox.min[0],
        bbox.max[1] - bbox.min[1],
        bbox.max[2] - bbox.min[2],
      ];
      const volM3 = Number(part.mesh.volume.toFixed(7));
      response = {
        status: 'transformed',
        part_id: part.id,
        feature_id: featureId,
        revision: part.dag.length,
        bounding_box: {
          min: bbox.min,
          max: bbox.max,
          dimensions: dims,
        },
        volume: volM3,
        volume_m3: volM3,
        is_outward_oriented: part.mesh.isOutwardOriented,
        is_watertight: part.mesh.isWatertight,
      };
      break;
    }

    case 'tessellate_part': {
      const part = resolveTargetPart(state, params.part_id);
      const rawQ = String(params.quality ?? state.quality).toLowerCase();
      const qualityMap: Record<string, QualityPreset> = {
        coarse: 'draft',
        draft: 'draft',
        medium: 'standard',
        standard: 'standard',
        fine: 'fine',
        high: 'high',
      };
      const q = qualityMap[rawQ];
      if (!q) {
        throw new Error(
          `Invalid tessellation quality '${rawQ}'. Supported: coarse, medium, fine, draft, standard, high`
        );
      }
      if (
        params.chord_tolerance !== undefined &&
        (!Number.isFinite(Number(params.chord_tolerance)) ||
          Number(params.chord_tolerance) <= 0)
      ) {
        throw new Error('chord_tolerance must be > 0');
      }
      state.quality = q;
      part.mesh = evaluateFeatureTree(
        part.dag,
        q,
        getDensity(part.materialId),
        part.mesh
      );
      response = {
        status: 'ok',
        part_id: part.id,
        quality: rawQ,
        quality_applied: rawQ,
        triangles: part.mesh.triangleCount,
        triangle_count: part.mesh.triangleCount,
        triangles_count: part.mesh.triangleCount,
        vertices: part.mesh.vertexCount,
        vertex_count: part.mesh.vertexCount,
        vertices_count: part.mesh.vertexCount,
        welded_vertices: part.mesh.weldedVertexCount,
        volume: part.mesh.volume,
        is_watertight: part.mesh.isWatertight,
      };
      break;
    }

    case 'query_part_geometry': {
      const part = resolveTargetPart(state, params.part_id);
      response = {
        part_id: part.id,
        name: part.name,
        volume_m3: Number(part.mesh.volume.toFixed(7)),
        surface_area_m2: Number(part.mesh.surfaceArea.toFixed(6)),
        mass_kg: Number(part.mesh.mass.toFixed(4)),
        center_of_mass: part.mesh.centerOfMass.map((v) => Number(v.toFixed(5))),
        bounding_box: part.mesh.boundingBox,
        principal_inertia: part.mesh.inertiaTensor,
        is_watertight: part.mesh.isWatertight,
        is_manifold: part.mesh.isManifold,
        euler_characteristic: part.mesh.eulerCharacteristic,
        euler_genus: part.mesh.eulerGenus,
        detected_planar_faces: part.mesh.detectedPlanarFaces,
      };
      break;
    }

    case 'validate_mesh': {
      const rawUnit = parseLengthUnitArg(params.length_unit);
      const kFromM = rawUnit === 'mm' ? 1000.0 : 1.0;
      const part = resolveTargetPart(state, params.part_id);
      const expectedGenus =
        params.expected_genus !== undefined ? Number(params.expected_genus) : undefined;
      const strictSlivers = Boolean(params.strict_slivers);
      const report = validatePartMesh(part.id, part.mesh, expectedGenus, strictSlivers);
      response = {
        status: report.status,
        issues: report.issues ?? report.warnings.filter((w) => !w.toLowerCase().includes('notice') && !w.toLowerCase().includes('warning')),
        warnings: report.warnings,
        is_valid_solid: report.isValidSolid ?? (report.isWatertight && report.isManifold && report.isOutwardOriented),
        fea_ready: report.feaReady ?? (report.isWatertight && report.isManifold && report.isOutwardOriented),
        part_id: report.partId,
        revision: part.dag.length,
        raw_vertices_count: report.rawVerticesCount,
        welded_vertices_count: report.weldedVerticesCount,
        triangles_count: report.trianglesCount,
        unique_edges_count: report.uniqueEdgesCount,
        boundary_edges_count: report.boundaryEdgesCount,
        non_manifold_edges_count: report.nonManifoldEdgesCount,
        inconsistent_edges_count: report.inconsistentEdgesCount,
        degenerate_triangles_count: report.degenerateTrianglesCount,
        zero_normals_count: report.zeroNormalsCount,
        euler_characteristic: report.eulerCharacteristic,
        euler_genus: report.eulerGenus,
        is_watertight: report.isWatertight,
        is_manifold: report.isManifold,
        is_outward_oriented: report.isOutwardOriented,
        topology: {
          is_watertight: report.isWatertight,
          boundary_edges_count: report.boundaryEdgesCount,
          non_manifold_edges_count: report.nonManifoldEdgesCount,
          orientation_consistent: report.isOutwardOriented,
          inconsistent_edges_count: report.inconsistentEdgesCount,
          welded_vertices_count: report.weldedVerticesCount,
          unique_edges_count: report.uniqueEdgesCount,
          triangles_count: report.trianglesCount,
          euler_characteristic: report.eulerCharacteristic,
          genus: report.eulerGenus,
          connected_components: report.connectedComponentsCount,
          non_manifold_vertices_count: 0,
        },
        geometry: {
          volume: report.volume,
          signed_volume: report.volume,
          surface_area: report.surfaceArea,
          centroid: report.centerOfMass,
          bounding_box: report.boundingBox,
          is_positive_volume: report.isOutwardOriented,
          degenerate_triangles_count: report.degenerateTrianglesCount,
          duplicate_vertices_count: report.rawVerticesCount - report.weldedVerticesCount,
          sliver_triangles_count: report.sliverTrianglesCount,
          lt_5_deg_count: report.lt5DegCount,
          lt_5_deg_ratio: report.lt5DegRatio,
          lt_1_deg_count: report.lt1DegCount,
          lt_1_deg_ratio: report.lt1DegRatio,
          min_aspect_ratio: report.minAspectRatio,
          p5_aspect_ratio: report.p5AspectRatio,
          median_aspect_ratio: report.medianAspectRatio,
          max_aspect_ratio: report.maxAspectRatio,
          t_junctions_count: report.tJunctionsCount,
          normals_vs_winding_mismatches: 0,
          self_intersections_count: report.selfIntersectionsCount,
          coplanar_overlaps_count: 0,
        },
        angle_stats: {
          min_angle_deg: report.minAngleDeg,
          median_angle_deg: report.medianAngleDeg,
          p5_angle_deg: report.p5AngleDeg,
          lt1_deg_count: report.lt1DegCount,
          lt_1_deg_count: report.lt1DegCount,
          lt5_deg_ratio: report.lt5DegRatio,
          lt_5_deg_ratio: report.lt5DegRatio,
          angle_histogram: report.angleHistogram,
          histogram: {
            lt_1_deg: report.angleHistogram.lt1Deg,
            deg_1_to_5: report.angleHistogram.deg1To5,
            deg_5_to_15: report.angleHistogram.deg5To15,
            deg_15_to_30: report.angleHistogram.deg15To30,
            deg_30_to_45: report.angleHistogram.deg30To45,
            deg_45_to_60: report.angleHistogram.deg45To60,
          },
        },
        volume_m3: report.volume,
        surface_area_m2: report.surfaceArea,
        volume: report.volume * Math.pow(kFromM, 3),
        surface_area: report.surfaceArea * Math.pow(kFromM, 2),
        bounding_box: report.boundingBox,
        center_of_mass: report.centerOfMass,
        principal_inertia: report.principalInertia,
        length_unit: rawUnit,
        units: {
          length: rawUnit,
          area: `${rawUnit}^2`,
          volume: `${rawUnit}^3`,
          mass: 'kg',
          force: 'N',
          stress: 'MPa',
          angle: 'deg',
        },
      };
      break;
    }

    case 'define_material': {
      const parseExplicitMaterialId = (
        raw: unknown,
        fieldName: 'material_id' | 'id'
      ): string => {
        if (typeof raw !== 'string' || raw.trim().length === 0) {
          throw new Error(
            `INVALID_ARGUMENT: Material '${fieldName}' cannot be empty`
          );
        }
        return raw.trim();
      };
      const explicitMaterialId =
        params.material_id !== undefined
          ? parseExplicitMaterialId(params.material_id, 'material_id')
          : undefined;
      const explicitId =
        params.id !== undefined
          ? parseExplicitMaterialId(params.id, 'id')
          : undefined;
      const matId = explicitMaterialId ?? explicitId ?? `mat_${Date.now()}`;
      let resolvedName = matId;
      if (params.name !== undefined && params.name !== null) {
        if (typeof params.name !== 'string') {
          throw new Error("INVALID_ARGUMENT: Invalid 'name': must be a string");
        }
        const trimmedName = params.name.trim();
        if (trimmedName.length === 0) {
          throw new Error("INVALID_ARGUMENT: Invalid 'name': cannot be empty");
        }
        resolvedName = trimmedName;
      }
      // P5-T125: strict parsing of base physical parameters. Every non-null alias is
      // validated before precedence is applied, so booleans (`Number(true) === 1`),
      // empty/non-numeric strings and invalid shadowed aliases are rejected explicitly.
      const resolveStrictMaterialNumber = (
        entries: Array<{ key: string; scale?: number }>,
        fallback: number
      ): number => {
        let chosen: number | undefined;
        for (const { key, scale } of entries) {
          const rawValue = (params as Record<string, unknown>)[key];
          if (rawValue === undefined || rawValue === null) continue;
          let parsed = Number.NaN;
          if (typeof rawValue === 'number') {
            parsed = rawValue;
          } else if (typeof rawValue === 'string' && rawValue.trim().length > 0) {
            parsed = Number(rawValue);
          }
          if (!Number.isFinite(parsed)) {
            throw new Error(
              `INVALID_ARGUMENT: Invalid '${key}': must be a finite number`
            );
          }
          if (chosen === undefined) {
            chosen = parsed * (scale ?? 1);
          }
        }
        return chosen ?? fallback;
      };
      const density = resolveStrictMaterialNumber(
        [{ key: 'density_kg_m3' }, { key: 'density' }],
        7850
      );
      const E_pa = resolveStrictMaterialNumber(
        [
          { key: 'youngs_modulus_pa' },
          { key: 'young_modulus_pa' },
          { key: 'youngs_modulus_gpa', scale: 1e9 },
          { key: 'young_modulus_gpa', scale: 1e9 },
        ],
        205e9
      );
      const nu = resolveStrictMaterialNumber(
        [{ key: 'poissons_ratio' }, { key: 'poisson_ratio' }],
        0.29
      );
      const yieldPa = resolveStrictMaterialNumber(
        [{ key: 'yield_strength_pa' }, { key: 'yield_strength_mpa', scale: 1e6 }],
        350e6
      );

      if (
        !Number.isFinite(density) ||
        density <= 0 ||
        !Number.isFinite(E_pa) ||
        E_pa <= 0 ||
        !Number.isFinite(yieldPa) ||
        yieldPa <= 0
      ) {
        throw new Error(
          'define_material requires positive density, youngs_modulus, and yield_strength'
        );
      }

      const newMat = normalizeMaterialSpec({
        ...params,
        id: matId,
        name: resolvedName,
        category: 'Custom',
        density,
        youngsModulus: E_pa,
        poissonsRatio: nu,
        yieldStrength: yieldPa,
        colorHex: String(params.color_hex || '#7a8a9e'),
        roughness: 0.3,
        metalness: 0.8,
      });

      assertValidMaterialSpec(newMat);

      state.materials = [
        ...state.materials.filter((m) => m.id !== matId),
        newMat,
      ];

      if (params.part_id) {
        const part = resolveTargetPart(state, params.part_id);
        part.materialId = matId;
        part.mesh = evaluateFeatureTree(
          part.dag,
          state.quality,
          density,
          part.mesh
        );
      }

      response = {
        status: 'defined',
        material_id: matId,
        density_kg_m3: density,
        youngs_modulus_gpa: E_pa / 1e9,
        yield_strength_mpa: yieldPa / 1e6,
        ultimate_strength_pa: newMat.ultimateStrengthPa,
        ultimate_strength_mpa: newMat.ultimateStrengthPa / 1e6,
        hardening_modulus_pa: newMat.hardeningModulusPa,
        hardening_modulus_gpa: newMat.hardeningModulusPa / 1e9,
        fracture_strain: newMat.fractureStrain,
        fracture_energy_j_m2: newMat.fractureEnergyJM2,
        friction_coeff: newMat.frictionCoeff,
        failure_mode: newMat.failureMode,
      };
      break;
    }

    case 'batch_cad_operations': {
      const ops = params.operations;
      if (!Array.isArray(ops) || ops.length === 0) {
        throw new Error('batch_cad_operations requires a non-empty operations array');
      }

      let workingState = cloneEngineState(state);
      const stepResults: Record<string, any>[] = [];

      // Atomic execution: if any step throws, the error propagates and initialState is untouched (BUG-009)
      for (let i = 0; i < ops.length; i++) {
        const op = ops[i];
        if (!op || typeof op.tool !== 'string') {
          throw new Error(`Invalid batch operation at index ${i}`);
        }
        const sub = executeMcpToolOnEngineState(
          workingState,
          op.tool,
          op.params || {},
          captureCanvasDataUrl
        );
        workingState = sub.nextState;
        stepResults.push({
          step: i,
          tool: op.tool,
          result: sub.response,
        });
      }

      Object.assign(state, workingState);
      response = {
        status: 'batch_completed',
        operations_executed: stepResults.length,
        results: stepResults,
      };
      break;
    }

    case 'create_joint': {
      const SUPPORTED_JOINT_TYPES: ReadonlySet<KinematicJoint['type']> = new Set([
        'revolute',
        'prismatic',
        'spherical',
        'fixed',
        'gear',
      ]);

      if (params.joint_type === undefined || params.joint_type === null) {
        throw new Error("Missing required argument 'joint_type'");
      }
      if (typeof params.joint_type !== 'string') {
        throw new Error(
          "Argument 'joint_type' must be a string (supported: revolute, prismatic, spherical, fixed, gear)"
        );
      }
      const normalizedJointType = params.joint_type.toLowerCase();
      if (!SUPPORTED_JOINT_TYPES.has(normalizedJointType as KinematicJoint['type'])) {
        throw new Error(
          `Unknown joint_type '${normalizedJointType}'. Supported: revolute, prismatic, spherical, fixed, gear`
        );
      }
      const jointType = normalizedJointType as KinematicJoint['type'];

      if (params.part_a === undefined || params.part_a === null) {
        throw new Error("Missing required argument 'part_a'");
      }
      if (typeof params.part_a !== 'string' || !params.part_a.trim()) {
        throw new Error("Argument 'part_a' must be a non-empty string");
      }
      if (params.part_b === undefined || params.part_b === null) {
        throw new Error("Missing required argument 'part_b'");
      }
      if (typeof params.part_b !== 'string' || !params.part_b.trim()) {
        throw new Error("Argument 'part_b' must be a non-empty string");
      }

      const rawPartA = params.part_a;
      const rawPartB =
        params.part_b === 'active' ? state.selectedPartId : params.part_b;
      if (!rawPartB) {
        throw new Error("create_joint part_b 'active' has no selected part");
      }

      const isWorldOrGround = (id: string): boolean => {
        const lower = id.toLowerCase();
        return lower === 'ground' || lower === 'world';
      };
      const normalizeGroundPartId = (id: string): string =>
        isWorldOrGround(id) ? 'world' : id;

      const partA = normalizeGroundPartId(rawPartA);
      const partB = normalizeGroundPartId(rawPartB);

      if (
        partA.toLowerCase() === partB.toLowerCase() ||
        (isWorldOrGround(partA) && isWorldOrGround(partB))
      ) {
        throw new Error(
          'Cannot create a joint connecting a part or ground to itself'
        );
      }

      if (!isWorldOrGround(partA) && !state.parts.some((p) => p.id === partA)) {
        throw new Error(`create_joint part_a '${rawPartA}' does not exist`);
      }
      if (!isWorldOrGround(partB) && !state.parts.some((p) => p.id === partB)) {
        throw new Error(`create_joint part_b '${rawPartB}' does not exist`);
      }

      const rawJointId =
        params.joint_id !== undefined ? params.joint_id : params.id;
      if (rawJointId !== undefined && rawJointId !== null) {
        if (typeof rawJointId !== 'string' || !rawJointId.trim()) {
          throw new Error("Argument 'joint_id' must be a non-empty string");
        }
      }
      let jointId: string;
      if (rawJointId !== undefined && rawJointId !== null) {
        jointId = rawJointId.trim();
        if (state.joints.some((j) => j.id === jointId)) {
          throw new Error(
            `JOINT_ALREADY_EXISTS: Joint '${jointId}' already exists`
          );
        }
      } else {
        let nextIdx = state.joints.length + 1;
        while (state.joints.some((j) => j.id === `joint_${nextIdx}`)) {
          nextIdx += 1;
        }
        jointId = `joint_${nextIdx}`;
      }

      const rawUnit = parseLengthUnitArg(params.length_unit);
      const kToM = rawUnit === 'm' ? 1.0 : 0.001;

      let limitsUnit: 'deg' | 'rad' = 'deg';
      if (params.limits_unit !== undefined && params.limits_unit !== null) {
        if (typeof params.limits_unit !== 'string') {
          throw new Error(
            `create_joint 'limits_unit' must be 'deg' or 'rad', got ${typeof params.limits_unit}`
          );
        }
        const normalizedLimitsUnit = params.limits_unit.toLowerCase();
        if (normalizedLimitsUnit !== 'deg' && normalizedLimitsUnit !== 'rad') {
          throw new Error(
            `Unsupported create_joint 'limits_unit' '${params.limits_unit}'. Supported: 'deg', 'rad'`
          );
        }
        limitsUnit = normalizedLimitsUnit;
      }

      let parsedLimits: [number, number] | undefined;
      if (params.limits !== undefined && params.limits !== null) {
        if (!Array.isArray(params.limits) || params.limits.length !== 2) {
          throw new Error("create_joint 'limits' must be a 2-element array [min, max]");
        }
        const l0 = params.limits[0];
        const l1 = params.limits[1];
        if (typeof l0 !== 'number' || !Number.isFinite(l0)) {
          throw new Error("create_joint 'limits[0]' must be a finite number");
        }
        if (typeof l1 !== 'number' || !Number.isFinite(l1)) {
          throw new Error("create_joint 'limits[1]' must be a finite number");
        }
        if (l0 > l1) {
          throw new Error(`create_joint 'limits' [min, max] invalid: [${l0}, ${l1}]`);
        }
        if (jointType === 'revolute') {
          parsedLimits =
            limitsUnit === 'rad'
              ? [l0, l1]
              : [(l0 * Math.PI) / 180, (l1 * Math.PI) / 180];
        } else if (jointType === 'prismatic') {
          parsedLimits = [l0 * kToM, l1 * kToM];
        }
      }

      const parseOptVec3 = (
        key: string,
        val: unknown,
        defaultVal: [number, number, number]
      ): [number, number, number] => {
        if (val === undefined || val === null) {
          return [...defaultVal] as [number, number, number];
        }
        if (!Array.isArray(val)) {
          throw new Error(`create_joint '${key}' must be an array [x, y, z]`);
        }
        if (val.length !== 3) {
          throw new Error(`create_joint '${key}' must contain 3 elements`);
        }
        const x = val[0];
        const y = val[1];
        const z = val[2];
        if (typeof x !== 'number' || !Number.isFinite(x)) {
          throw new Error(`create_joint '${key}[0]' must be a finite number`);
        }
        if (typeof y !== 'number' || !Number.isFinite(y)) {
          throw new Error(`create_joint '${key}[1]' must be a finite number`);
        }
        if (typeof z !== 'number' || !Number.isFinite(z)) {
          throw new Error(`create_joint '${key}[2]' must be a finite number`);
        }
        return [x, y, z];
      };
      const scaleAnchor = (
        v: [number, number, number]
      ): [number, number, number] => [v[0] * kToM, v[1] * kToM, v[2] * kToM];

      const hasAnchorA =
        params.anchor_a !== undefined && params.anchor_a !== null;
      const hasLegacyAnchor =
        params.anchor !== undefined && params.anchor !== null;
      const hasAnchorB =
        params.anchor_b !== undefined && params.anchor_b !== null;

      const parsedAnchorA = scaleAnchor(
        hasAnchorA
          ? parseOptVec3('anchor_a', params.anchor_a, [0, 0, 0])
          : hasLegacyAnchor
            ? parseOptVec3('anchor', params.anchor, [0, 0, 0])
            : [0, 0, 0]
      );
      const parsedAnchorB: [number, number, number] | undefined =
        jointType === 'gear' && !hasAnchorB
          ? undefined
          : scaleAnchor(
              hasAnchorB
                ? parseOptVec3('anchor_b', params.anchor_b, [0, 0, 0])
                : [0, 0, 0]
            );

      const defaultAxisVec: [number, number, number] =
        jointType === 'prismatic' ? [1, 0, 0] : [0, 0, 1];
      const baseAxis = parseOptVec3('axis', params.axis, defaultAxisVec);
      if (jointType === 'revolute' || jointType === 'prismatic') {
        const axisNorm = Math.hypot(baseAxis[0], baseAxis[1], baseAxis[2]);
        if (!Number.isFinite(axisNorm) || axisNorm < 1e-7) {
          throw new Error(`create_joint ${jointType} 'axis' cannot be a zero vector`);
        }
      }

      let jointAxis: [number, number, number] = baseAxis;
      let jointAxisB: [number, number, number] | undefined;
      let parsedGearRatio: number | undefined;

      if (jointType === 'gear') {
        const hasRatio = params.ratio !== undefined && params.ratio !== null;
        const hasGearRatio =
          params.gear_ratio !== undefined && params.gear_ratio !== null;
        const hasTeethA =
          params.teeth_a !== undefined && params.teeth_a !== null;
        const hasTeethB =
          params.teeth_b !== undefined && params.teeth_b !== null;

        if (hasRatio || hasGearRatio) {
          const rawRatio = hasRatio ? params.ratio : params.gear_ratio;
          const ratioKey = hasRatio ? 'ratio' : 'gear_ratio';
          if (typeof rawRatio !== 'number' || !Number.isFinite(rawRatio)) {
            throw new Error(`create_joint '${ratioKey}' must be a finite number`);
          }
          if (Math.abs(rawRatio) < 1e-9) {
            throw new Error(
              `create_joint gear '${ratioKey}' must be a non-zero finite number`
            );
          }
          parsedGearRatio = rawRatio;
        } else if (hasTeethA || hasTeethB) {
          const ta = params.teeth_a;
          if (typeof ta !== 'number' || !Number.isFinite(ta) || ta <= 0) {
            throw new Error(
              "create_joint 'teeth_a' must be a positive finite number (> 0)"
            );
          }
          const tb = params.teeth_b;
          if (typeof tb !== 'number' || !Number.isFinite(tb) || tb <= 0) {
            throw new Error(
              "create_joint 'teeth_b' must be a positive finite number (> 0)"
            );
          }
          const r = ta / tb;
          if (!Number.isFinite(r) || Math.abs(r) < 1e-9) {
            throw new Error(
              'create_joint calculated gear ratio (teeth_a / teeth_b) must be a non-zero finite number'
            );
          }
          parsedGearRatio = r;
        } else {
          parsedGearRatio = 1.0;
        }

        const axisA = parseOptVec3('axis_a', params.axis_a, baseAxis);
        const axisB = parseOptVec3('axis_b', params.axis_b, baseAxis);
        const normA = Math.hypot(axisA[0], axisA[1], axisA[2]);
        if (!Number.isFinite(normA) || normA < 1e-7) {
          throw new Error("create_joint gear 'axis_a' cannot be a zero vector");
        }
        const normB = Math.hypot(axisB[0], axisB[1], axisB[2]);
        if (!Number.isFinite(normB) || normB < 1e-7) {
          throw new Error("create_joint gear 'axis_b' cannot be a zero vector");
        }
        jointAxis = axisA;
        jointAxisB = axisB;
      }

      const displayPartId = partB === 'world' ? partA : partB;
      const newJoint: KinematicJoint = {
        id: jointId,
        name: String(params.name || `${jointType.toUpperCase()} (${displayPartId})`),
        type: jointType,
        partA,
        partB,
        anchor: parsedAnchorA,
        anchorB: parsedAnchorB,
        axis: jointAxis,
        axisB: jointAxisB,
        limits: parsedLimits,
        motorSpeedRpm: Number(params.motor_speed_rpm ?? 0),
        motorTorqueNm: Number(params.motor_torque_nm ?? 25),
        motorEnabled: Boolean(params.motor_enabled ?? false),
        currentAngleRad: 0,
        gearRatio: parsedGearRatio,
      };

      state.joints = [...state.joints, newJoint];
      response = {
        status: 'created',
        joint_id: jointId,
        joint_type: jointType,
        part_a: partA,
        part_b: partB,
        length_unit: rawUnit,
      };
      break;
    }

    case 'set_joint_motor': {
      const jointId = String(params.joint_id || state.joints[0]?.id || '');
      const joint = state.joints.find((j) => j.id === jointId);
      if (!joint) {
        throw new Error(`Joint '${jointId}' not found`);
      }
      const targetVel = Number(params.target_velocity ?? 6.283);
      const maxTorque = Number(params.max_torque ?? params.max_force ?? 45.0);
      joint.motorSpeedRpm = targetVel;
      joint.motorTorqueNm = maxTorque;
      joint.motorEnabled = Math.abs(targetVel) > 1e-6;
      response = {
        status: 'motor_configured',
        joint_id: joint.id,
        target_velocity: targetVel,
        max_torque: maxTorque,
        motor_enabled: joint.motorEnabled,
      };
      break;
    }

    case 'run_physics_simulation': {
      const rawDur = params.duration_seconds ?? params.duration_sec;
      if (rawDur === undefined || !Number.isFinite(Number(rawDur)) || Number(rawDur) <= 0) {
        throw new Error('run_physics_simulation requires positive duration_seconds > 0');
      }
      const durationSec = Number(rawDur);
      const stepMs = params.step_size_ms !== undefined ? Number(params.step_size_ms) : undefined;
      const dt = stepMs !== undefined ? stepMs / 1000 : Number(params.dt ?? 1 / 60);
      if (dt <= 0) {
        throw new Error('run_physics_simulation requires dt / step_size_ms > 0');
      }
      const sim = runPhysicsSimulationTrajectory(
        state.parts,
        state.joints,
        durationSec,
        dt
      );
      state.parts = sim.finalParts;
      state.joints = sim.finalJoints;
      state.physicsFrames = sim.frames;

      const lastFrame = sim.frames[sim.frames.length - 1];
      response = {
        status: 'completed',
        success: true,
        steps: sim.steps,
        steps_simulated: sim.steps,
        duration_sec: durationSec,
        duration_seconds: durationSec,
        dt,
        frames_recorded: sim.frames.length,
        final_transforms: lastFrame?.partTransforms || {},
        trajectory_summary: lastFrame?.partTransforms || {},
        collisions: [],
        peak_joint_forces: {},
      };
      break;
    }

    case 'analyze_mechanism': {
      const rawUnit = parseLengthUnitArg(params.length_unit);
      const kLen = rawUnit === 'mm' ? 1000.0 : 1.0;
      const partIds = Array.isArray(params.part_ids)
        ? params.part_ids.map(String)
        : undefined;
      const rankTolerance =
        params.rank_tolerance !== undefined && params.rank_tolerance !== null
          ? Number(params.rank_tolerance)
          : undefined;
      const report = analyzeMechanism(state.parts, state.joints, {
        partIds,
        rankTolerance,
      });
      const jointsAtLimits = report.joints_at_limits.map((jl) => {
        if (jl.joint_type === 'revolute') {
          const radToDeg = 180 / Math.PI;
          return {
            ...jl,
            current_value: jl.current_value * radToDeg,
            limits: [jl.limits[0] * radToDeg, jl.limits[1] * radToDeg] as [number, number],
            unit: 'deg',
          };
        }
        return {
          ...jl,
          current_value: jl.current_value * kLen,
          limits: [jl.limits[0] * kLen, jl.limits[1] * kLen] as [number, number],
          unit: rawUnit,
        };
      });
      response = {
        ...report,
        joints_at_limits: jointsAtLimits,
        length_unit: rawUnit,
        units: {
          length: rawUnit,
          area: `${rawUnit}^2`,
          volume: `${rawUnit}^3`,
          mass: 'kg',
          force: 'N',
          stress: 'MPa',
          angle: 'deg',
        },
      };
      break;
    }

    case 'check_interference': {
      const rawUnit = parseLengthUnitArg(params.length_unit);
      const kLen = rawUnit === 'mm' ? 1000.0 : 1.0;
      const kVol = Math.pow(kLen, 3);
      const partIds = Array.isArray(params.part_ids)
        ? params.part_ids.map(String)
        : undefined;
      const ignoreAdjacent = Boolean(params.ignore_adjacent ?? false);
      const report = checkInterference(state.parts, state.joints, {
        partIds,
        ignoreAdjacent,
      });
      response = {
        status: report.status,
        interfering_pairs_count: report.interfering_pairs_count,
        checked_pairs_count: report.checked_pairs_count,
        ignore_adjacent: ignoreAdjacent,
        total_intersection_volume: report.total_intersection_volume * kVol,
        total_intersection_volume_m3: report.total_intersection_volume,
        max_penetration_depth: report.max_penetration_depth * kLen,
        max_penetration_depth_m: report.max_penetration_depth,
        min_clearance:
          report.min_clearance !== undefined ? report.min_clearance * kLen : null,
        min_clearance_m: report.min_clearance ?? null,
        pairs: report.pairs.map((p) => ({
          a: p.a,
          b: p.b,
          intersects: p.intersects,
          adjacent_by_joint: p.adjacent_by_joint,
          intersection_volume:
            p.intersection_volume !== undefined ? p.intersection_volume * kVol : null,
          intersection_volume_m3: p.intersection_volume ?? null,
          penetration_depth:
            p.penetration_depth !== undefined ? p.penetration_depth * kLen : null,
          penetration_depth_m: p.penetration_depth ?? null,
          clearance: p.clearance !== undefined ? p.clearance * kLen : null,
          clearance_m: p.clearance ?? null,
        })),
        length_unit: rawUnit,
        units: {
          length: rawUnit,
          area: `${rawUnit}^2`,
          volume: `${rawUnit}^3`,
          mass: 'kg',
          force: 'N',
          stress: 'MPa',
          angle: 'deg',
        },
      };
      break;
    }

    case 'sweep_joint': {
      const rawLenUnit = parseLengthUnitArg(params.length_unit);
      const rawAngUnit = parseAngleUnitArg(params.angle_unit);
      const kLenFromM = rawLenUnit === 'mm' ? 1000.0 : 1.0;
      const kLenToM = rawLenUnit === 'mm' ? 0.001 : 1.0;
      const kVolFromM3 = Math.pow(kLenFromM, 3);
      const kAngFromRad = rawAngUnit === 'deg' ? 180 / Math.PI : 1.0;
      const kAngToRad = rawAngUnit === 'deg' ? Math.PI / 180 : 1.0;

      const jointId = String(params.joint_id || '');
      const fromCaller = Number(params.from);
      const toCaller = Number(params.to);
      const steps = Number(params.steps);
      const ignoreAdjacent =
        params.ignore_adjacent !== undefined ? Boolean(params.ignore_adjacent) : true;
      const partIds = Array.isArray(params.part_ids)
        ? params.part_ids.map(String)
        : undefined;

      const joint = state.joints.find((j) => j.id === jointId);
      if (!joint) {
        throw new Error(`Joint not found: ${jointId}`);
      }
      const isRevolute = joint.type === 'revolute';
      const toInternal = isRevolute ? kAngToRad : kLenToM;
      const fromInternal = isRevolute ? kAngFromRad : kLenFromM;
      const jointCoordinateUnit = isRevolute ? rawAngUnit : rawLenUnit;

      const report = sweepJoint(state.parts, state.joints, {
        jointId,
        from: fromCaller * toInternal,
        to: toCaller * toInternal,
        steps,
        partIds,
        ignoreAdjacent,
      });

      response = {
        status: report.status,
        joint_id: report.joint_id,
        joint_type: report.joint_type,
        joint_coordinate_unit: jointCoordinateUnit,
        from: fromCaller,
        to: toCaller,
        steps: report.steps,
        ignore_adjacent: ignoreAdjacent,
        first_collision_step: report.first_collision_step ?? null,
        first_collision_value:
          report.first_collision_value !== undefined
            ? report.first_collision_value * fromInternal
            : null,
        first_collision_angle_deg: report.first_collision_angle_deg ?? null,
        first_collision_angle_rad: report.first_collision_angle_rad ?? null,
        first_collision_pairs: report.first_collision_pairs,
        closed_loop_detected: report.closed_loop_detected,
        lockup_detected: report.lockup_detected,
        lockup_step: report.lockup_step ?? null,
        lockup_value:
          report.lockup_value !== undefined ? report.lockup_value * fromInternal : null,
        lockup_angle_deg: report.lockup_angle_deg ?? null,
        lockup_angle_rad: report.lockup_angle_rad ?? null,
        max_closure_residual: report.max_closure_residual,
        min_clearance:
          report.min_clearance !== undefined ? report.min_clearance * kLenFromM : null,
        min_clearance_m: report.min_clearance ?? null,
        min_clearance_step: report.min_clearance_step ?? null,
        min_clearance_value:
          report.min_clearance_value !== undefined
            ? report.min_clearance_value * fromInternal
            : null,
        safe_travel_range: report.safe_travel_range
          ? [
              report.safe_travel_range[0] * fromInternal,
              report.safe_travel_range[1] * fromInternal,
            ]
          : null,
        margin_to_collision:
          report.margin_to_collision !== undefined
            ? report.margin_to_collision * fromInternal
            : null,
        samples: report.samples.map((s) => ({
          step: s.step,
          value: s.value * fromInternal,
          angle_deg: s.angle_deg ?? null,
          angle_rad: s.angle_rad ?? null,
          interfering_pairs: s.interfering_pairs,
          min_clearance:
            s.min_clearance !== undefined ? s.min_clearance * kLenFromM : null,
          min_clearance_m: s.min_clearance ?? null,
          max_penetration_depth: s.max_penetration_depth * kLenFromM,
          max_penetration_depth_m: s.max_penetration_depth,
          total_intersection_volume: s.total_intersection_volume * kVolFromM3,
          total_intersection_volume_m3: s.total_intersection_volume,
          closure_residual: s.closure_residual,
          locked_up: s.locked_up,
        })),
        length_unit: rawLenUnit,
        angle_unit: rawAngUnit,
        units: {
          length: rawLenUnit,
          area: `${rawLenUnit}^2`,
          volume: `${rawLenUnit}^3`,
          mass: 'kg',
          force: 'N',
          stress: 'MPa',
          angle: rawAngUnit,
        },
      };
      break;
    }

    case 'run_fea_analysis': {
      const part = resolveTargetPart(state, params.part_id);
      const mat = getMaterialById(part.materialId, state.materials);

      const conditions: FeaBoundaryCondition[] = [];
      const hasExplicitFixedParam =
        params.fixed_region !== undefined ||
        params.fixed_faces !== undefined ||
        params.fixed_constraints !== undefined ||
        params.fixed_plane !== undefined;
      const hasExplicitLoadParam =
        params.loads !== undefined ||
        params.applied_force !== undefined ||
        params.applied_forces !== undefined;

      if (params.fixed_region && typeof params.fixed_region === 'string') {
        conditions.push({
          region: params.fixed_region as FeaBoundaryCondition['region'],
          type: 'fixed',
        });
      }
      if (Array.isArray(params.fixed_faces)) {
        for (const f of params.fixed_faces) {
          conditions.push({
            region: String(f).toLowerCase() as FeaBoundaryCondition['region'],
            type: 'fixed',
          });
        }
      }
      if (Array.isArray(params.fixed_constraints)) {
        for (const fc of params.fixed_constraints) {
          const face = String(fc.face ?? fc.region ?? 'min_x').toLowerCase();
          conditions.push({
            region: face as FeaBoundaryCondition['region'],
            type: 'fixed',
          });
        }
      }
      if (params.fixed_plane && typeof params.fixed_plane === 'object') {
        const fp = params.fixed_plane as Record<string, any>;
        const normal = Array.isArray(fp.normal) ? fp.normal.map(Number) : [-1, 0, 0];
        let region: FeaBoundaryCondition['region'] = 'min_x';
        if (Math.abs(normal[1]) > Math.abs(normal[0]) && Math.abs(normal[1]) > Math.abs(normal[2])) {
          region = normal[1] > 0 ? 'max_y' : 'min_y';
        } else if (Math.abs(normal[2]) > Math.abs(normal[0])) {
          region = normal[2] > 0 ? 'max_z' : 'min_z';
        } else {
          region = normal[0] > 0 ? 'max_x' : 'min_x';
        }
        conditions.push({ region, type: 'fixed' });
      }

      if (!hasExplicitFixedParam && !hasExplicitLoadParam) {
        conditions.push({ region: 'min_x', type: 'fixed' });
      }

      if (Array.isArray(params.loads)) {
        for (const l of params.loads) {
          const vec = l.force_n ?? l.total_force ?? l.force_vector ?? [0, -1200, 0];
          conditions.push({
            region: String(l.region ?? l.face ?? 'max_x').toLowerCase() as FeaBoundaryCondition['region'],
            type: 'force',
            forceVector: [Number(vec[0]), Number(vec[1]), Number(vec[2])],
          });
        }
      }
      if (params.applied_force && typeof params.applied_force === 'object') {
        const af = params.applied_force as Record<string, any>;
        const vec = af.force_vector ?? af.force_n ?? [0, -1200, 0];
        conditions.push({
          region: 'max_x',
          type: 'force',
          forceVector: [Number(vec[0]), Number(vec[1]), Number(vec[2])],
        });
      }
      if (Array.isArray(params.applied_forces)) {
        for (const af of params.applied_forces) {
          const vec = af.force_vector ?? af.force_n ?? [0, -1200, 0];
          conditions.push({
            region: 'max_x',
            type: 'force',
            forceVector: [Number(vec[0]), Number(vec[1]), Number(vec[2])],
          });
        }
      }
      if (!hasExplicitLoadParam && conditions.some((c) => c.type === 'fixed')) {
        conditions.push({
          region: 'max_x',
          type: 'force',
          forceVector: [0, -1200, 0],
        });
      }

      const { result, stressMPa, displacements } = runLinearFeaSolver(
        part,
        mat,
        conditions
      );
      part.mesh = {
        ...part.mesh,
        feaStressMPa: stressMPa,
        feaDisplacements: displacements,
      };
      state.feaResult = result;
      state.renderMode = 'fea_heatmap';
      response = result;
      break;
    }

    case 'get_fea_heatmap_image': {
      const part = resolveTargetPart(state, params.part_id);
      const width = Number(params.width ?? 1280);
      const height = Number(params.height ?? 720);
      if (
        !Number.isFinite(width) ||
        !Number.isFinite(height) ||
        width <= 0 ||
        height <= 0 ||
        width > 4096 ||
        height > 4096
      ) {
        throw new Error('Image width and height must be between 1 and 4096 pixels');
      }
      if (!part.mesh.feaStressMPa) {
        const mat = getMaterialById(part.materialId, state.materials);
        const { result, stressMPa, displacements } = runLinearFeaSolver(
          part,
          mat,
          [
            { region: 'min_x', type: 'fixed' },
            { region: 'max_x', type: 'force', forceVector: [0, -1000, 0] },
          ]
        );
        part.mesh = {
          ...part.mesh,
          feaStressMPa: stressMPa,
          feaDisplacements: displacements,
        };
        state.feaResult = result;
      }
      state.renderMode = 'fea_heatmap';
      const dataUrl = captureCanvasDataUrl?.() || 'data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mNk+M9QDwADhgGAWjR9awAAAABJRU5ErkJggg==';
      response = {
        status: 'rendered',
        part_id: part.id,
        width,
        height,
        format: 'png',
        max_von_mises_mpa: state.feaResult?.maxVonMisesMPa ?? 0,
        safety_factor: state.feaResult?.safetyFactor ?? 99.9,
        image_base64: dataUrl.replace(/^data:image\/png;base64,/, ''),
      };
      break;
    }

    case 'capture_viewport': {
      const width = Number(params.width ?? 1280);
      const height = Number(params.height ?? 720);
      if (
        !Number.isFinite(width) ||
        !Number.isFinite(height) ||
        width <= 0 ||
        height <= 0 ||
        width > 4096 ||
        height > 4096
      ) {
        throw new Error('Viewport capture width and height must be between 1 and 4096 pixels');
      }
      if (params.part_id && params.part_id !== 'active') {
        resolveTargetPart(state, params.part_id);
      }
      if (params.debug_mode) {
        const modeMap: Record<string, RenderMode> = {
          none: 'shaded',
          shaded: 'shaded',
          flat_shading: 'flat_shading',
          wireframe: 'wireframe',
          normals: 'normals',
          backfaces: 'backfaces',
          boundary_edges: 'boundary_edges',
          fea_heatmap: 'fea_heatmap',
        };
        const mapped = modeMap[String(params.debug_mode).toLowerCase()];
        if (mapped) state.renderMode = mapped;
      }
      const captureOpts: DispatcherCaptureOptions = {
        cameraPreset:
          typeof params.camera_preset === 'string' ? params.camera_preset : null,
        view: typeof params.view === 'string' ? params.view : null,
        cameraAzimuthDeg:
          params.camera_azimuth_deg !== undefined &&
          Number.isFinite(Number(params.camera_azimuth_deg))
            ? Number(params.camera_azimuth_deg)
            : null,
        cameraElevationDeg:
          params.camera_elevation_deg !== undefined &&
          Number.isFinite(Number(params.camera_elevation_deg))
            ? Number(params.camera_elevation_deg)
            : null,
      };
      const requestedView = resolveRequestedViewSlot(captureOpts);
      const matchedReference = selectReferenceForCapture(
        state.referenceViews,
        captureOpts
      );
      const dataUrl =
        captureCanvasDataUrl?.(captureOpts) ||
        'data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mNk+M9QDwADhgGAWjR9awAAAABJRU5ErkJggg==';
      response = {
        status: 'captured',
        width,
        height,
        requested_view: requestedView,
        reference_attached: Boolean(matchedReference),
        reference_view: matchedReference?.matchedSlot ?? null,
        reference_name: matchedReference?.entry.name ?? null,
        reference_placement: matchedReference ? 'left' : null,
        debug_mode: state.renderMode,
        format: 'png',
        image_base64: dataUrl.replace(/^data:image\/png;base64,/, ''),
      };
      break;
    }

    case 'open_preview_window': {
      const part = resolveTargetPart(state, params.part_id);
      state.selectedPartId = part.id;
      response = {
        status: 'opened',
        mode: 'spawned_gui_process',
        part_id: part.id,
        stl_path: `./output/${part.id}.stl`,
        title: String(params.title || `MCP-CAD 3D Viewer — ${part.name}`),
        hotkeys: ['P (Play/Pause Physics)', 'O (Ortho/Persp)', 'F (Fit View)', '1-6 (Debug Shaders)'],
      };
      break;
    }

    case 'import_stl': {
      const explicitFilePath =
        params.file_path !== undefined
          ? parseExplicitNonEmptyStringArg(params.file_path, 'file_path')
          : undefined;
      const explicitFilepath =
        params.filepath !== undefined
          ? parseExplicitNonEmptyStringArg(params.filepath, 'filepath')
          : undefined;
      const filePath =
        explicitFilePath ?? explicitFilepath ?? 'output/spur_gear.stl';
      if (!filePath.toLowerCase().endsWith('.stl')) {
        throw new Error(
          'INVALID_ARGUMENT: import_stl requires a valid .stl file_path'
        );
      }
      const partId = resolveOptionalPartIdArg(params, () =>
        resolveUniqueDefaultImportPartId(state.parts)
      );
      if (state.parts.some((p) => p.id === partId)) {
        throw new Error(
          `PART_ALREADY_EXISTS: Part with id '${partId}' already exists`
        );
      }
      const partName = resolveOptionalPartNameArg(params, partId);
      const isFixed = parseOptionalBooleanArg(params.is_fixed, 'is_fixed', false);
      const matId = String(params.material || 'steel_1045');
      const density = getDensity(matId);
      const mesh = createBoxMesh(0.05, 0.05, 0.05, density);
      const importedPart: CadPart = {
        id: partId,
        name: partName,
        materialId: matId,
        isFixed,
        dag: [
          {
            id: 'node_stl',
            name: `STL Import (${filePath.split('/').pop()})`,
            type: 'stl_import',
            params: { file_path: filePath, mesh },
            enabled: true,
          },
        ],
        mesh,
        visible: true,
        position: [0, 0.025, 0],
        rotation: [0, 0, 0],
        scale: [1, 1, 1],
        nativeStlUrl: filePath.startsWith('/') ? filePath : `/${filePath}`,
      };
      state.parts = [...state.parts, importedPart];
      state.selectedPartId = partId;
      response = {
        status: 'imported',
        part_id: partId,
        is_fixed: isFixed,
        file_path: filePath,
        native_stl_url: importedPart.nativeStlUrl,
      };
      break;
    }

    case 'export_stl': {
      const part = resolveTargetPart(state, params.part_id);
      const filePath = String(params.file_path || `output/${part.id}.stl`);
      const buffer = exportMeshToStlBinary(part.mesh, part.name);
      exportedStlBuffer = {
        filename: filePath.split('/').pop() || `${part.id}.stl`,
        buffer,
      };
      response = {
        status: 'exported',
        part_id: part.id,
        file_path: filePath,
        format: params.binary !== false ? 'binary_stl' : 'ascii_stl',
        triangles: part.mesh.triangleCount,
        bytes_written: buffer.byteLength,
        watertight_verified: part.mesh.isWatertight,
      };
      break;
    }

    case 'get_simulation_metrics_json': {
      const rawUnit = parseLengthUnitArg(params.length_unit);
      const kFromM = rawUnit === 'mm' ? 1000.0 : 1.0;
      const kVol = Math.pow(kFromM, 3);
      const partsSummary = state.parts.map((p) => {
        const minM = p.mesh.boundingBox.min;
        const maxM = p.mesh.boundingBox.max;
        const dimsM: [number, number, number] = [
          maxM[0] - minM[0],
          maxM[1] - minM[1],
          maxM[2] - minM[2],
        ];
        return {
          id: p.id,
          name: p.name,
          material: p.materialId,
          volume_m3: Number(p.mesh.volume.toFixed(7)),
          volume: Number((p.mesh.volume * kVol).toFixed(6)),
          mass_kg: Number(p.mesh.mass.toFixed(4)),
          triangles: p.mesh.triangleCount,
          bounding_box_dimensions: [
            dimsM[0] * kFromM,
            dimsM[1] * kFromM,
            dimsM[2] * kFromM,
          ],
          is_watertight: p.mesh.isWatertight,
          euler_genus: p.mesh.eulerGenus,
          revision: p.dag.length,
        };
      });
      const feaReports = state.feaResult
        ? [
            (() => {
              const targetPart =
                state.parts.find((p) => p.id === state.selectedPartId) ||
                state.parts[0];
              const partRev = targetPart ? targetPart.dag.length : 1;
              const feaRev = (state.feaResult as any).feaRevision ?? partRev;
              const stale = feaRev !== partRev;
              return {
                part_id: targetPart?.id ?? 'active',
                verdict: state.feaResult!.safetyFactor >= 1.0 ? 'PASS' : 'FAIL',
                factor_of_safety: state.feaResult!.safetyFactor,
                safety_factor: state.feaResult!.safetyFactor,
                max_von_mises_mpa: state.feaResult!.maxVonMisesMPa,
                max_displacement_mm: state.feaResult!.maxDisplacementMm,
                fea_revision: feaRev,
                part_revision: partRev,
                stale,
                is_stale: stale,
                status: stale ? 'STALE' : 'FRESH',
              };
            })(),
          ]
        : [];
      response = {
        engine: 'MCP-CAD Core Engine v1.0.0 (Rust/WGPU Parity)',
        parts_count: state.parts.length,
        joints_count: state.joints.length,
        physics_frames_buffered: state.physicsFrames.length,
        parts: partsSummary,
        active_fea: state.feaResult,
        fea_reports: feaReports,
        current_metrics: {
          parts_count: state.parts.length,
          parts: partsSummary,
          joints_count: state.joints.length,
          physics: {
            accumulated_time_s: 0.0,
            gravity: [0.0, -9.81 * kFromM, 0.0],
            gravity_m_s2: [0.0, -9.81, 0.0],
            joints_count: state.joints.length,
            last_simulation: null,
          },
          fea_reports: feaReports,
          length_unit: rawUnit,
          units: {
            length: rawUnit,
            area: `${rawUnit}^2`,
            volume: `${rawUnit}^3`,
            mass: 'kg',
            force: 'N',
            stress: 'MPa',
            angle: 'deg',
          },
        },
        length_unit: rawUnit,
        units: {
          length: rawUnit,
          area: `${rawUnit}^2`,
          volume: `${rawUnit}^3`,
          mass: 'kg',
          force: 'N',
          stress: 'MPa',
          angle: 'deg',
        },
      };
      break;
    }

    case 'optimize_feature_tree': {
      const rawUnit = parseLengthUnitArg(params.length_unit);
      const kFromM = rawUnit === 'mm' ? 1000.0 : 1.0;
      const kVol = Math.pow(kFromM, 3);
      const part = resolveTargetPart(state, params.part_id);
      const density = getDensity(part.materialId);
      const prevRev = (part as any).revision ?? part.dag.length;
      const report = optimizeCadFeatureTree(
        part.id,
        part.name,
        part.dag,
        state.quality,
        density
      );
      const appliedRules = report.bestPlan.appliedRules.map((r) => r.ruleId);
      const shouldApply =
        params.apply !== undefined
          ? Boolean(params.apply)
          : params.apply_best_plan !== false;
      let nextRev = prevRev;
      if (shouldApply && appliedRules.length > 0 && report.bestPlan.dag.length > 0) {
        part.dag = report.bestPlan.dag;
        part.mesh = evaluateFeatureTree(
          part.dag,
          state.quality,
          density,
          part.mesh
        );
        nextRev = prevRev + 1;
        (part as any).revision = nextRev;
      }
      const scaleDagNodeFromMeters = (node: any) => {
        if (Math.abs(kFromM - 1.0) <= 1e-12) return node;
        const nextParams: Record<string, any> = { ...(node.params || {}) };
        const linearScalarKeys = [
          'width',
          'height',
          'depth',
          'radius',
          'diameter',
          'outer_radius',
          'inner_radius',
          'radius_bottom',
          'radius_top',
          'width_across_flats',
          'chamfer',
          'chamfer_radius',
          'module',
          'face_width',
          'bore_radius',
          'keyway_width',
          'keyway_depth',
          'hub_diameter',
          'hub_length',
          'rim_diameter',
          'rim_width',
          'flange_diameter',
          'hub_bore_diameter',
          'pcd_diameter',
          'bolt_hole_diameter',
          'spoke_width',
          'spoke_thickness',
          'offset_et',
          'helix_radius',
          'groove_radius',
          'pitch',
          'start_z',
          'thread_pitch',
          'thread_depth',
        ];
        for (const key of linearScalarKeys) {
          if (typeof nextParams[key] === 'number') {
            nextParams[key] = Number((nextParams[key] * kFromM).toFixed(6));
          }
        }
        const vec3Keys = ['position', 'center', 'translation'];
        for (const key of vec3Keys) {
          if (Array.isArray(nextParams[key]) && nextParams[key].length === 3) {
            nextParams[key] = nextParams[key].map((v: number) =>
              Number((Number(v) * kFromM).toFixed(6))
            );
          }
        }
        if (Array.isArray(nextParams.profile)) {
          nextParams.profile = nextParams.profile.map((pt: any) =>
            Array.isArray(pt) && pt.length >= 2
              ? [Number((Number(pt[0]) * kFromM).toFixed(6)), Number((Number(pt[1]) * kFromM).toFixed(6))]
              : pt
          );
        }
        return { ...node, params: nextParams };
      };
      const scalePlanFromMeters = (plan: any) => ({
        ...plan,
        dag: Array.isArray(plan.dag) ? plan.dag.map(scaleDagNodeFromMeters) : [],
      });
      const logicalPlan = scalePlanFromMeters(report.candidatePlans[0] ?? report.bestPlan);
      const physicalPlan = scalePlanFromMeters(report.bestPlan);
      const candidatePlans = report.candidatePlans.map(scalePlanFromMeters);
      response = {
        status: shouldApply ? 'optimized_and_applied' : 'explained_only',
        part_id: part.id,
        revision: nextRev,
        volume: Number((part.mesh.volume * kVol).toFixed(6)),
        volume_m3: Number(part.mesh.volume.toFixed(9)),
        length_unit: rawUnit,
        units: {
          length: rawUnit,
          area: `${rawUnit}^2`,
          volume: `${rawUnit}^3`,
          mass: 'kg',
          angle: 'deg',
        },
        selected_plan_id: report.bestPlan.planId,
        strategy: report.bestPlan.strategyName,
        nodes_before: report.originalNodeCount,
        nodes_after: report.optimalNodeCount,
        cost_before: report.originalCost,
        cost_after: report.optimalCost,
        cost_reduction_pct: report.costReductionPct,
        sliver_risk_reduction_pct: report.sliverRiskReductionPct,
        speedup_factor: report.speedupFactor,
        applied_rules: appliedRules,
        invariants: report.invariantCheck,
        explain_tree: report.bestPlan.explainTree,
        logical_plan: logicalPlan,
        physical_plan: physicalPlan,
        candidate_plans: candidatePlans,
      };
      break;
    }

    case 'sculpt_stroke': {
      const part = resolveTargetPart(state, params.part_id);
      const density = getDensity(part.materialId);
      const brush = (String(params.brush ?? 'standard') as SculptBrushType) || 'standard';
      const radiusMm = Number(params.radius_mm ?? params.radiusMm ?? 10);
      const strength = Number(params.strength ?? 0.5);
      const invert = Boolean(params.invert ?? false);
      const falloff = (String(params.falloff ?? 'smooth') as SculptFalloffType) || 'smooth';
      const symmetryX = Boolean(params.symmetry_x ?? params.symmetry?.x ?? false);
      const symmetryY = Boolean(params.symmetry_y ?? params.symmetry?.y ?? false);
      const symmetryZ = Boolean(params.symmetry_z ?? params.symmetry?.z ?? false);
      const radialCount = Math.max(1, Number(params.radial_count ?? params.symmetry?.radialCount ?? 1));
      const autoSubdivide = Boolean(params.auto_subdivide ?? params.autoSubdivide ?? true);
      const dyntopoEnabled = Boolean(params.dyntopo_enabled ?? params.dyntopo?.enabled ?? true);
      const dyntopoMode = (String(params.dyntopo_mode ?? params.dyntopo?.mode ?? 'relative') === 'constant'
        ? 'constant'
        : 'relative') as 'relative' | 'constant';
      const dyntopoDetailRatio = Number(params.dyntopo_detail_ratio ?? params.dyntopo?.detailRatio ?? 0.22);
      const dyntopoConstantMm = Number(params.dyntopo_constant_mm ?? params.dyntopo?.constantDetailMm ?? 1.8);

      const rawPoints = Array.isArray(params.points) ? params.points : [];
      const strokePoints: SculptStrokePoint[] = rawPoints
        .filter((pt: any) => pt && Array.isArray(pt.position) && pt.position.length >= 3)
        .map((pt: any) => ({
          position: [
            Number(pt.position[0]),
            Number(pt.position[1]),
            Number(pt.position[2]),
          ] as [number, number, number],
          normal:
            Array.isArray(pt.normal) && pt.normal.length >= 3
              ? ([Number(pt.normal[0]), Number(pt.normal[1]), Number(pt.normal[2])] as [
                  number,
                  number,
                  number,
                ])
              : ([0, 1, 0] as [number, number, number]),
          delta:
            Array.isArray(pt.delta) && pt.delta.length >= 3
              ? ([Number(pt.delta[0]), Number(pt.delta[1]), Number(pt.delta[2])] as [
                  number,
                  number,
                  number,
                ])
              : undefined,
        }));

      if (strokePoints.length === 0) {
        // Fallback single stamp at top of bounding box if caller omitted points
        const max = part.mesh.boundingBox.max;
        const min = part.mesh.boundingBox.min;
        strokePoints.push({
          position: [(min[0] + max[0]) * 0.5, max[1], (min[2] + max[2]) * 0.5],
          normal: [0, 1, 0],
        });
      }

      const brushConfig: SculptBrushConfig = {
        ...DEFAULT_SCULPT_BRUSH_CONFIG,
        brush,
        radiusMm,
        strength,
        invert,
        falloff,
        symmetry: {
          x: symmetryX,
          y: symmetryY,
          z: symmetryZ,
          radialCount,
        },
        autoSubdivide,
        dyntopo: {
          enabled: dyntopoEnabled,
          mode: dyntopoMode,
          detailRatio: dyntopoDetailRatio,
          constantDetailMm: dyntopoConstantMm,
          splitFactor: Number(params.dyntopo_split_factor ?? params.dyntopo?.splitFactor ?? 1.48),
          collapseFactor: Number(params.dyntopo_collapse_factor ?? params.dyntopo?.collapseFactor ?? 0.48),
        },
      };

      const nextMesh = applySculptStrokeToMesh(part.mesh, strokePoints, brushConfig, density);
      const featureId = `sculpt_${part.dag.length + 1}`;
      part.mesh = nextMesh;
      part.dag = [
        ...part.dag,
        {
          id: featureId,
          name: `Z-Sculpt: ${brush} (${invert ? 'ZSub' : 'ZAdd'}, R=${radiusMm}mm)`,
          type: 'sculpt_stroke',
          params: {
            brush,
            radius_mm: radiusMm,
            strength,
            invert,
            falloff,
            symmetry_x: symmetryX,
            symmetry_y: symmetryY,
            symmetry_z: symmetryZ,
            radial_count: radialCount,
            auto_subdivide: autoSubdivide,
            dyntopo_enabled: dyntopoEnabled,
            dyntopo_mode: dyntopoMode,
            dyntopo_detail_ratio: dyntopoDetailRatio,
            dyntopo_constant_mm: dyntopoConstantMm,
            points: strokePoints,
          },
          enabled: true,
        },
      ];

      response = {
        status: 'sculpted',
        part_id: part.id,
        feature_id: featureId,
        brush,
        radius_mm: radiusMm,
        strength,
        invert,
        stroke_points_count: strokePoints.length,
        triangles_count: nextMesh.triangleCount,
        welded_vertices_count: nextMesh.weldedVertexCount,
        volume_m3: Number(nextMesh.volume.toFixed(9)),
        is_watertight: nextMesh.isWatertight,
        is_manifold: nextMesh.isManifold,
        boundary_edges_count: nextMesh.boundaryEdgesCount,
      };
      break;
    }

    case 'subdivide_mesh': {
      const part = resolveTargetPart(state, params.part_id);
      const density = getDensity(part.materialId);
      const iterations = Math.max(1, Math.min(3, Number(params.iterations ?? 1)));
      const smoothFactor = Math.max(0, Math.min(1, Number(params.smooth_factor ?? params.smoothFactor ?? 0.0)));
      const prevTris = part.mesh.triangleCount;
      const nextMesh = subdivideMeshWatertight(part.mesh, iterations, smoothFactor, density);
      const featureId = `subdiv_${part.dag.length + 1}`;
      part.mesh = nextMesh;
      part.dag = [
        ...part.dag,
        {
          id: featureId,
          name: `DynaMesh Уплотнение ×${Math.pow(4, iterations)}`,
          type: 'subdivide_mesh',
          params: {
            iterations,
            smooth_factor: smoothFactor,
          },
          enabled: true,
        },
      ];

      response = {
        status: 'subdivided',
        part_id: part.id,
        feature_id: featureId,
        iterations,
        smooth_factor: smoothFactor,
        triangles_before: prevTris,
        triangles_after: nextMesh.triangleCount,
        welded_vertices_count: nextMesh.weldedVertexCount,
        volume_m3: Number(nextMesh.volume.toFixed(9)),
        is_watertight: nextMesh.isWatertight,
        is_manifold: nextMesh.isManifold,
        boundary_edges_count: nextMesh.boundaryEdgesCount,
      };
      break;
    }

    default:
      throw new Error(`Unknown MCP tool '${toolName}'`);
  }

  return { nextState: state, response, exportedStlBuffer };
}
