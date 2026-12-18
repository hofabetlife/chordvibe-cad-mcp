import type {
  DagNode,
  DagNodeType,
  FeaBoundaryCondition,
  FeaSimulationResult,
  KinematicJoint,
  MaterialFailureMode,
  MaterialSpec,
  McpToolExecution,
  MeshGeometryData,
} from '../types/cad.ts';
import {
  DEFAULT_MATERIALS,
  resolveMaterialAlias,
} from './materials.ts';

export const MCP_LIVE_PRESET_ID = '__mcp_live__';
export const EMPTY_SCENE_PRESET_ID = '__empty_scene__';

export interface LiveToolEvent {
  tool_name: string;
  status: string;
  summary: string;
  timestamp_ms: number;
  duration_ms: number;
  params_preview?: Record<string, unknown> | null;
}

export interface LiveDagNode {
  id: string;
  name: string;
  op_type: string;
  enabled: boolean;
  params: Record<string, unknown>;
}

export interface LivePartFeaSummary {
  max_von_mises_mpa: number;
  yield_strength_mpa: number;
  safety_factor: number;
  max_displacement_mm: number;
  verdict: string;
  node_count: number;
  element_count: number;
  element_order: number;
  is_stale: boolean;
}

export interface LiveMaterialInfo {
  name: string;
  youngs_modulus_gpa: number;
  poissons_ratio: number;
  yield_strength_mpa: number;
  density_kg_m3: number;
  failure_mode: string;
  ultimate_strength_pa?: number | null;
  hardening_modulus_pa?: number | null;
  fracture_strain?: number | null;
  fracture_energy_j_m2?: number | null;
  friction_coeff?: number | null;
}

export interface LiveFeaAnnotationJson {
  kind: 'force_vector' | 'fixed_constraint' | 'joint_axis' | string;
  origin?: [number, number, number];
  direction?: [number, number, number];
  label?: string | null;
  position?: [number, number, number];
  normal?: [number, number, number];
  axis?: [number, number, number];
  joint_kind?: string;
}

export interface LivePartFeaField {
  part_id: string;
  part_revision: number;
  fea_revision: number;
  is_stale: boolean;
  max_von_mises_mpa: number;
  min_von_mises_mpa: number;
  yield_strength_mpa: number;
  safety_factor: number;
  max_displacement_mm: number;
  verdict: string;
  element_order: number;
  node_count: number;
  element_count: number;
  positions: number[];
  normals: number[];
  indices: number[];
  vertex_stress_mpa: number[];
  vertex_displacements_m: number[];
  annotations?: LiveFeaAnnotationJson[];
}

export interface LiveScenePart {
  id: string;
  safe_id: string;
  name: string;
  revision: number;
  is_fixed: boolean;
  color?: string | null;
  effective_color?: string | null;
  material: LiveMaterialInfo;
  triangle_count: number;
  vertex_count: number;
  volume_m3: number;
  mass_kg: number;
  bounding_box_m: [[number, number, number], [number, number, number]];
  mesh_hash?: string | null;
  stl_file?: string | null;
  fea_file?: string | null;
  dag: LiveDagNode[];
  fea?: LivePartFeaSummary | null;
}

export interface LiveSceneJoint {
  id: string;
  part_a: string;
  part_b: string;
  joint_type: string;
  anchor_a_m?: [number, number, number] | null;
  anchor_b_m?: [number, number, number] | null;
  axis?: [number, number, number] | null;
  axis_b?: [number, number, number] | null;
  limits?: [number, number] | null;
  ratio?: number | null;
  motor_target_velocity?: number | null;
  motor_max_force?: number | null;
}

export interface LivePhysicsSample {
  time_s: number;
  position_m: [number, number, number];
  orientation_quat: [number, number, number, number];
  linear_velocity_m_s: [number, number, number];
  angular_velocity_rad_s: [number, number, number];
}

export interface LivePhysicsPartTrajectory {
  part_id: string;
  samples: LivePhysicsSample[];
}

export interface LivePhysicsCollision {
  time_s: number;
  body_a: string;
  body_b: string;
  event_type: string;
  contact_normal?: [number, number, number] | null;
  max_impulse?: number | null;
}

export interface LivePhysicsJointReactionSample {
  time_s: number;
  force_on_a_n: [number, number, number];
  torque_on_a_nm: [number, number, number];
}

export interface LivePhysicsJointReactionSeries {
  joint_id: string;
  peak_force_on_a_n: [number, number, number];
  peak_torque_on_a_nm: [number, number, number];
  samples: LivePhysicsJointReactionSample[];
}

export interface LivePhysicsSimulation {
  success: boolean;
  duration_s: number;
  step_count: number;
  step_size_s: number;
  peak_joint_forces: Record<string, number>;
  joint_reactions?: LivePhysicsJointReactionSeries[];
  collisions: LivePhysicsCollision[];
  trajectories: LivePhysicsPartTrajectory[];
}

export interface LiveCoupledSimulationSummary {
  simulation_id: string;
  accuracy_level: string;
  duration_s: number;
  frame_count: number;
  peak_von_mises_mpa: number;
  peak_damage: number;
  detached_fragments_count: number;
  events_count: number;
  data_file: string;
}

export interface LiveSceneSnapshot {
  schema_version: string;
  revision: number;
  timestamp_ms: number;
  pid: number;
  source: string;
  length_unit: string;
  last_tool?: LiveToolEvent | null;
  recent_tools: LiveToolEvent[];
  parts: LiveScenePart[];
  joints: LiveSceneJoint[];
  physics_simulation?: LivePhysicsSimulation | null;
  coupled_simulation?: LiveCoupledSimulationSummary | null;
}

export type LiveSyncSourceKind = 'manifest' | 'legacy_stl' | 'rust_http' | 'none';

export interface LiveSyncApiResponse {
  active: boolean;
  sourceKind: LiveSyncSourceKind;
  snapshot: LiveSceneSnapshot | null;
}

const VALID_DAG_NODE_TYPES: ReadonlySet<DagNodeType> = new Set<DagNodeType>([
  'box',
  'cylinder',
  'sphere',
  'cone',
  'polygon_prism',
  'spur_gear',
  'revolve',
  'wheel_rim',
  'helix',
  'cut_hole',
  'cut_helical_groove',
  'boolean_union',
  'boolean_difference',
  'boolean_intersection',
  'transform',
  'stl_import',
  'sculpt_clay_sphere',
  'sculpt_bust_blank',
  'subdivide_mesh',
  'sculpt_stroke',
]);

export function sanitizeLivePartId(partId: string): string {
  const sanitized = String(partId || '').replace(/[^a-zA-Z0-9_-]/g, '_');
  return sanitized.length > 0 ? sanitized : 'part';
}

/**
 * Marks a parsed Rust Live-Sync STL mesh as already evaluated across its Rust DAG
 * so `evaluateFeatureTree` rescales density without re-running `transform`/`cut_hole`
 * when `stl_import` lacks an embedded `params.mesh` (P5-T99).
 */
export function markBakedLiveSyncMesh(
  mesh: MeshGeometryData
): MeshGeometryData {
  return mesh.isBakedLiveSyncMesh ? mesh : { ...mesh, isBakedLiveSyncMesh: true };
}

function materialNumbersMatch(a: number, b: number): boolean {
  if (!Number.isFinite(a) || !Number.isFinite(b)) return false;
  return Math.abs(a - b) <= 1e-12 + 1e-9 * Math.max(Math.abs(a), Math.abs(b));
}

function normalizeLiveFailureMode(rawMode: unknown): MaterialFailureMode | null {
  if (typeof rawMode !== 'string') return null;
  const trimmed = rawMode.trim().toLowerCase();
  if (trimmed === 'ductile' || trimmed === 'brittle') {
    return trimmed;
  }
  return null;
}

function hasMaterialPropertyDivergence(
  info: LiveMaterialInfo,
  existing: MaterialSpec
): boolean {
  const incomingDensity = Number(info.density_kg_m3);
  const incomingE = Number(info.youngs_modulus_gpa) * 1e9;
  const incomingNu = Number(info.poissons_ratio);
  const incomingYield = Number(info.yield_strength_mpa) * 1e6;
  const incomingMode = normalizeLiveFailureMode(info.failure_mode);

  if (
    !materialNumbersMatch(incomingDensity, existing.density) ||
    !materialNumbersMatch(incomingE, existing.youngsModulus) ||
    !materialNumbersMatch(incomingNu, existing.poissonsRatio) ||
    !materialNumbersMatch(incomingYield, existing.yieldStrength)
  ) {
    return true;
  }

  if (incomingMode !== null && incomingMode !== existing.failureMode) {
    return true;
  }

  if (
    info.ultimate_strength_pa != null &&
    !materialNumbersMatch(
      Number(info.ultimate_strength_pa),
      existing.ultimateStrengthPa
    )
  ) {
    return true;
  }
  if (
    info.hardening_modulus_pa != null &&
    !materialNumbersMatch(
      Number(info.hardening_modulus_pa),
      existing.hardeningModulusPa
    )
  ) {
    return true;
  }
  if (
    info.fracture_strain != null &&
    !materialNumbersMatch(Number(info.fracture_strain), existing.fractureStrain)
  ) {
    return true;
  }
  if (
    info.fracture_energy_j_m2 != null &&
    !materialNumbersMatch(
      Number(info.fracture_energy_j_m2),
      existing.fractureEnergyJM2
    )
  ) {
    return true;
  }
  if (
    info.friction_coeff != null &&
    !materialNumbersMatch(Number(info.friction_coeff), existing.frictionCoeff)
  ) {
    return true;
  }

  return false;
}

export function upsertMaterialsList(
  existing: readonly MaterialSpec[],
  updates: readonly MaterialSpec[]
): MaterialSpec[] {
  if (updates.length === 0) return existing as MaterialSpec[];
  const next = [...existing];
  let changed = false;

  for (const mat of updates) {
    const idx = next.findIndex((m) => m.id === mat.id);
    if (idx >= 0) {
      next[idx] = mat;
      changed = true;
    } else {
      next.push(mat);
      changed = true;
    }
  }

  return changed ? next : (existing as MaterialSpec[]);
}

function finitePositiveOr(
  raw: unknown,
  fallback: number,
  minValue = 1e-12
): number {
  const num = Number(raw);
  return Number.isFinite(num) && num >= minValue ? num : fallback;
}

function finiteNonNegativeOr(raw: unknown, fallback: number): number {
  const num = Number(raw);
  return Number.isFinite(num) && num >= 0 ? num : fallback;
}

function buildDirectMaterialSpec(params: {
  id: string;
  name: string;
  category: MaterialSpec['category'];
  info: LiveMaterialInfo;
  fallback?: MaterialSpec;
  preserveFallbackNonlinear?: boolean;
}): MaterialSpec {
  const { id, name, category, info, fallback, preserveFallbackNonlinear } = params;
  const density = finitePositiveOr(
    info.density_kg_m3,
    fallback?.density ?? 7850,
    1e-6
  );
  const youngsModulus =
    finitePositiveOr(
      Number(info.youngs_modulus_gpa) * 1e9,
      fallback?.youngsModulus ?? 205e9,
      1e3
    );
  const rawNu = Number(info.poissons_ratio);
  const poissonsRatio =
    Number.isFinite(rawNu) && rawNu > 0 && rawNu < 0.5
      ? rawNu
      : fallback?.poissonsRatio ?? 0.29;
  const yieldStrength = finitePositiveOr(
    Number(info.yield_strength_mpa) * 1e6,
    fallback?.yieldStrength ?? 350e6,
    1e3
  );
  const failureMode: MaterialFailureMode =
    normalizeLiveFailureMode(info.failure_mode) ??
    fallback?.failureMode ??
    'ductile';

  const defaultUlt =
    failureMode === 'brittle' ? yieldStrength : yieldStrength * 1.35;
  const defaultHardening =
    failureMode === 'brittle' ? 0 : youngsModulus * 0.008;
  const defaultStrain = failureMode === 'brittle' ? 0.002 : 0.16;
  const defaultEnergy = failureMode === 'brittle' ? 50 : 20_000;
  const defaultFriction = 0.25;

  const ultimateStrengthPa = Math.max(
    yieldStrength,
    finitePositiveOr(
      info.ultimate_strength_pa,
      preserveFallbackNonlinear && fallback
        ? fallback.ultimateStrengthPa
        : defaultUlt,
      yieldStrength
    )
  );
  const hardeningModulusPa = finiteNonNegativeOr(
    info.hardening_modulus_pa,
    preserveFallbackNonlinear && fallback
      ? fallback.hardeningModulusPa
      : defaultHardening
  );
  const fractureStrain = finitePositiveOr(
    info.fracture_strain,
    preserveFallbackNonlinear && fallback
      ? fallback.fractureStrain
      : defaultStrain,
    1e-6
  );
  const fractureEnergyJM2 = finitePositiveOr(
    info.fracture_energy_j_m2,
    preserveFallbackNonlinear && fallback
      ? fallback.fractureEnergyJM2
      : defaultEnergy,
    1e-6
  );
  const frictionCoeff = finiteNonNegativeOr(
    info.friction_coeff,
    preserveFallbackNonlinear && fallback
      ? fallback.frictionCoeff
      : defaultFriction
  );

  return {
    id,
    name,
    category,
    density,
    youngsModulus,
    poissonsRatio,
    yieldStrength,
    ultimateStrengthPa,
    hardeningModulusPa,
    fractureStrain,
    fractureEnergyJM2,
    frictionCoeff,
    failureMode,
    colorHex: fallback?.colorHex ?? '#7a8a9e',
    roughness: fallback?.roughness ?? 0.32,
    metalness: fallback?.metalness ?? 0.8,
  };
}

export function mapRustMaterialToWebStudio(
  info: LiveMaterialInfo | undefined | null,
  existingMaterials: readonly MaterialSpec[] = DEFAULT_MATERIALS
): { materialId: string; customMaterial?: MaterialSpec } {
  if (!info || !info.name) {
    return { materialId: 'steel_1045' };
  }

  const resolvedAlias = resolveMaterialAlias(info.name);
  const normalizedId = sanitizeLivePartId(info.name.toLowerCase());
  const existing =
    existingMaterials.find(
      (m) =>
        m.id === info.name ||
        m.id === resolvedAlias ||
        m.name.toLowerCase() === info.name.toLowerCase()
    ) ?? existingMaterials.find((m) => m.id === normalizedId);

  if (existing) {
    if (!hasMaterialPropertyDivergence(info, existing)) {
      return { materialId: existing.id };
    }

    const incomingE = Number(info.youngs_modulus_gpa) * 1e9;
    const incomingYield = Number(info.yield_strength_mpa) * 1e6;
    const incomingMode =
      normalizeLiveFailureMode(info.failure_mode) ?? existing.failureMode;
    const preserveExistingPhase5Fallbacks =
      incomingMode === existing.failureMode &&
      materialNumbersMatch(incomingE, existing.youngsModulus) &&
      materialNumbersMatch(incomingYield, existing.yieldStrength);

    const updatedMaterial = buildDirectMaterialSpec({
      id: existing.id,
      name: existing.category === 'Custom' ? info.name : existing.name,
      category: existing.category,
      info,
      fallback: existing,
      preserveFallbackNonlinear: preserveExistingPhase5Fallbacks,
    });

    return {
      materialId: existing.id,
      customMaterial: updatedMaterial,
    };
  }

  const customMaterial = buildDirectMaterialSpec({
    id: normalizedId,
    name: info.name,
    category: 'Custom',
    info,
  });

  return {
    materialId: customMaterial.id,
    customMaterial,
  };
}

export function mapRustDagNodesToWebStudio(
  nodes: readonly LiveDagNode[] | undefined | null,
  fallbackLabel = 'MCP Live Geometry'
): DagNode[] {
  if (!nodes || nodes.length === 0) {
    return [
      {
        id: 'live_stl_0',
        name: fallbackLabel,
        type: 'stl_import',
        params: { source: 'mcp_live_sync' },
        enabled: true,
      },
    ];
  }

  return nodes.map((node, index) => {
    const rawType = String(node.op_type || 'stl_import') as DagNodeType;
    const mappedType: DagNodeType = VALID_DAG_NODE_TYPES.has(rawType)
      ? rawType
      : 'stl_import';

    const params =
      node.params && typeof node.params === 'object' && !Array.isArray(node.params)
        ? { ...node.params }
        : {};

    return {
      id: node.id || `live_node_${index}`,
      name: node.name || `${mappedType} #${index + 1}`,
      type: mappedType,
      params,
      enabled: node.enabled !== false,
    };
  });
}

export function mapRustJointsToWebStudio(
  joints: readonly LiveSceneJoint[] | undefined | null
): KinematicJoint[] {
  if (!joints || joints.length === 0) return [];

  return joints.map((joint) => {
    const rawType = String(joint.joint_type || 'revolute').toLowerCase();
    const type: KinematicJoint['type'] =
      rawType === 'prismatic' ||
      rawType === 'fixed' ||
      rawType === 'spherical' ||
      rawType === 'gear'
        ? rawType
        : 'revolute';

    const rawTargetVel =
      typeof joint.motor_target_velocity === 'number' &&
      Number.isFinite(joint.motor_target_velocity)
        ? joint.motor_target_velocity
        : 0;

    const motorSpeedRpm =
      type === 'prismatic'
        ? 0
        : Number(((rawTargetVel * 60) / (2 * Math.PI)).toFixed(2));
    const motorLinearSpeedMs = type === 'prismatic' ? rawTargetVel : undefined;
    const motorTorqueNm =
      typeof joint.motor_max_force === 'number' &&
      Number.isFinite(joint.motor_max_force)
        ? joint.motor_max_force
        : 0;

    return {
      id: joint.id,
      name: `${joint.id} (${type})`,
      type,
      partA: joint.part_a || 'world',
      partB: joint.part_b,
      anchor: joint.anchor_a_m ? [...joint.anchor_a_m] : [0, 0, 0],
      anchorB: joint.anchor_b_m ? [...joint.anchor_b_m] : undefined,
      axis: joint.axis ? [...joint.axis] : [0, 0, 1],
      axisB: joint.axis_b ? [...joint.axis_b] : undefined,
      limits: joint.limits ? [...joint.limits] : undefined,
      motorSpeedRpm,
      motorLinearSpeedMs,
      motorTorqueNm,
      motorEnabled:
        Math.abs(rawTargetVel) > 1e-6 ||
        (type === 'prismatic' && motorTorqueNm > 0),
      currentAngleRad: 0,
      gearRatio: typeof joint.ratio === 'number' ? joint.ratio : undefined,
    };
  });
}

export function mapRustFeaAnnotationsToConditions(
  annotations: readonly LiveFeaAnnotationJson[] | undefined | null
): FeaBoundaryCondition[] {
  if (!annotations || annotations.length === 0) return [];
  const out: FeaBoundaryCondition[] = [];
  for (const ann of annotations) {
    if (!ann || typeof ann !== 'object') continue;
    if (
      ann.kind === 'fixed_constraint' &&
      Array.isArray(ann.position) &&
      ann.position.length === 3 &&
      ann.position.every((n) => typeof n === 'number' && Number.isFinite(n))
    ) {
      out.push({
        region: 'point',
        type: 'fixed',
        position: [ann.position[0], ann.position[1], ann.position[2]],
      });
    } else if (
      ann.kind === 'force_vector' &&
      Array.isArray(ann.origin) &&
      ann.origin.length === 3 &&
      ann.origin.every((n) => typeof n === 'number' && Number.isFinite(n)) &&
      Array.isArray(ann.direction) &&
      ann.direction.length === 3 &&
      ann.direction.every((n) => typeof n === 'number' && Number.isFinite(n))
    ) {
      const mag = Math.hypot(
        ann.direction[0],
        ann.direction[1],
        ann.direction[2]
      );
      if (mag > 1e-9) {
        out.push({
          region: 'point',
          type: 'force',
          position: [ann.origin[0], ann.origin[1], ann.origin[2]],
          forceVector: [
            ann.direction[0],
            ann.direction[1],
            ann.direction[2],
          ],
        });
      }
    }
  }
  return out;
}

export function mapRustFeaSummaryToWebStudio(
  partId: string,
  fea: LivePartFeaSummary | undefined | null,
  annotations?: readonly LiveFeaAnnotationJson[] | null
): FeaSimulationResult | null {
  if (!fea) return null;

  const upperVerdict = String(fea.verdict || '').toUpperCase();
  let status: FeaSimulationResult['status'] = 'SAFE';
  if (
    upperVerdict.includes('FAIL') ||
    upperVerdict.includes('YIELD') ||
    fea.safety_factor < 1.0
  ) {
    status = 'FAILURE_YIELD_EXCEEDED';
  } else if (upperVerdict.includes('WARN') || fea.safety_factor < 1.5) {
    status = 'WARNING_HIGH_STRESS';
  }

  return {
    partId,
    nodeCount: fea.node_count,
    tetrahedraCount: fea.element_count,
    maxDisplacementMm: fea.max_displacement_mm,
    maxVonMisesMPa: fea.max_von_mises_mpa,
    minVonMisesMPa: 0,
    yieldStrengthMPa: fea.yield_strength_mpa,
    safetyFactor: fea.safety_factor,
    status,
    solveTimeMs: 0,
    conditions: mapRustFeaAnnotationsToConditions(annotations),
    elementOrder: fea.element_order === 2 ? 'TET10' : 'TET4',
    warnings: fea.is_stale
      ? ['Результаты МКЭ устарели после изменения геометрии агентом']
      : undefined,
  };
}

export function formatTimestampMsToClock(timestampMs: number): string {
  if (!Number.isFinite(timestampMs) || timestampMs <= 0) {
    return '00:00:00';
  }
  const d = new Date(timestampMs);
  if (Number.isNaN(d.getTime())) return '00:00:00';
  const hh = String(d.getHours()).padStart(2, '0');
  const mm = String(d.getMinutes()).padStart(2, '0');
  const ss = String(d.getSeconds()).padStart(2, '0');
  return `${hh}:${mm}:${ss}`;
}

export function mapLiveToolsToMcpHistory(
  tools: readonly LiveToolEvent[] | undefined | null
): McpToolExecution[] {
  if (!tools || tools.length === 0) return [];

  return tools.map((event, idx) => ({
    id: `live_mcp_${event.timestamp_ms}_${idx}_${event.tool_name}`,
    timestamp: formatTimestampMsToClock(event.timestamp_ms),
    toolName: event.tool_name,
    params:
      event.params_preview && typeof event.params_preview === 'object'
        ? { ...event.params_preview }
        : {},
    response: {
      status: event.status,
      summary: event.summary,
      source: 'mcp_live_agent',
    },
    durationMs: Number.isFinite(event.duration_ms)
      ? Number(event.duration_ms.toFixed(1))
      : 0,
    status: event.status === 'error' ? 'error' : 'success',
  }));
}

/**
 * Decides whether applying a live snapshot should trigger camera auto-fit.
 * Auto-fits when entering live mode or when the set of part IDs changes,
 * while preserving the user's manual orbit camera during incremental tweaks.
 */
export function shouldAutoFitCamera(
  prevPartIds: readonly string[],
  nextPartIds: readonly string[],
  wasLiveMode: boolean
): boolean {
  if (!wasLiveMode) return true;
  if (prevPartIds.length !== nextPartIds.length) return true;
  const prevSorted = [...prevPartIds].sort();
  const nextSorted = [...nextPartIds].sort();
  for (let i = 0; i < prevSorted.length; i++) {
    if (prevSorted[i] !== nextSorted[i]) return true;
  }
  return false;
}

const SIM_TRIGGER_TOOLS = new Set([
  'run_physics_simulation',
  'bake_coupled_simulation',
  'set_joint_motor',
  'sweep_joint',
]);

/**
 * Builds a deterministic geometry signature for a live scene part so Web Studio
 * invalidates cached STL meshes whenever a part is deleted and recreated with
 * the same `part_id`, `revision`, and `triangle_count`.
 */
export function buildLivePartGeometrySignature(
  livePart: Pick<
    LiveScenePart,
    'mesh_hash' | 'bounding_box_m' | 'volume_m3' | 'vertex_count'
  >
): string {
  if (typeof livePart.mesh_hash === 'string' && livePart.mesh_hash.length > 0) {
    return `h:${livePart.mesh_hash}`;
  }
  const bb = livePart.bounding_box_m;
  const bbSig =
    Array.isArray(bb) &&
    bb.length === 2 &&
    Array.isArray(bb[0]) &&
    Array.isArray(bb[1])
      ? [...bb[0], ...bb[1]]
          .map((v) => (Number.isFinite(v) ? v.toFixed(6) : '0'))
          .join(',')
      : '';
  const volSig = Number.isFinite(livePart.volume_m3)
    ? livePart.volume_m3.toExponential(6)
    : '0';
  return `v:${livePart.vertex_count ?? 0}:bb:${bbSig}:vol:${volSig}`;
}

/**
 * Builds the in-memory STL cache key for a live scene part.
 */
export function buildLivePartStlCacheKey(
  livePart: LiveScenePart,
  snapshotSource: string,
  snapshotTimestampMs: number
): string {
  const safeId = livePart.safe_id || livePart.id;
  const geomSig = buildLivePartGeometrySignature(livePart);
  return `${safeId}:${livePart.revision}:${livePart.triangle_count}:${geomSig}:${
    snapshotSource === 'legacy_preview_stl' ? snapshotTimestampMs : ''
  }`;
}

/**
 * Decides whether a live MCP agent snapshot should automatically hydrate and play
 * an interactive simulation/destruction timeline rather than freezing as a static image.
 */
export function shouldAutoSimulateLiveSnapshot(
  snapshot: LiveSceneSnapshot,
  joints: readonly KinematicJoint[]
): boolean {
  if (snapshot.coupled_simulation && snapshot.coupled_simulation.frame_count > 1) {
    return true;
  }
  if (
    snapshot.physics_simulation &&
    snapshot.physics_simulation.trajectories.some((t) => t.samples.length > 1)
  ) {
    return true;
  }
  if (
    snapshot.last_tool &&
    SIM_TRIGGER_TOOLS.has(snapshot.last_tool.tool_name)
  ) {
    return true;
  }
  if (
    snapshot.recent_tools?.some((t) => SIM_TRIGGER_TOOLS.has(t.tool_name))
  ) {
    return true;
  }
  if (
    joints.some(
      (j) =>
        j.motorEnabled ||
        Math.abs(j.motorTorqueNm) > 0 ||
        (j.type === 'prismatic' && Boolean(j.limits))
    )
  ) {
    return true;
  }
  return false;
}
