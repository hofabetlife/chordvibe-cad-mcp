import type { MeshGeometryData } from '../types/cad';
import { computeMeshMetrics } from './mesh_metrics';
import {
  DynamicSculptMesh,
  type DyntopoPassStats,
  type DyntopoRemeshParams,
  packEdgeKey,
} from './sculpt_dyntopo';

export type SculptBrushType =
  | 'standard'
  | 'clay_buildup'
  | 'inflate'
  | 'smooth'
  | 'flatten'
  | 'crease'
  | 'move'
  | 'snake_hook';

export type SculptFalloffType = 'smooth' | 'linear' | 'sharp' | 'plateau';

export type SculptMatcapId =
  | 'zbrush_red_wax'
  | 'terracotta_clay'
  | 'plastiline_grey'
  | 'bronze_patina'
  | 'skin_ceramic'
  | 'cad_pbr';

export interface SculptSymmetryConfig {
  x: boolean;
  y: boolean;
  z: boolean;
  radialCount: number; // 1 = off, 2..16 = radial symmetry around Z axis
}

export interface SculptDyntopoConfig {
  /** Enable local adaptive dynamic topology remeshing during sculpting */
  enabled: boolean;
  /** 'relative' scales detail with brush radius; 'constant' uses fixed edge length in mm */
  mode: 'relative' | 'constant';
  /** Target edge length as fraction of brush radius (e.g. 0.22 => ~2.2mm at R=10mm) */
  detailRatio: number;
  /** Fixed target edge length in mm when mode === 'constant' */
  constantDetailMm: number;
  /** Hysteresis upper multiplier (split edges longer than target * splitFactor) */
  splitFactor: number;
  /** Hysteresis lower multiplier (collapse edges shorter than target * collapseFactor) */
  collapseFactor: number;
}

export interface SculptBrushConfig {
  brush: SculptBrushType;
  /** Brush radius in millimeters (UI units). Converted to meters (radiusMm * 0.001) in engine */
  radiusMm: number;
  /** Z Intensity in [0.01 .. 1.0] */
  strength: number;
  /** False = ZAdd (push out / build), True = ZSub (carve in / dig) */
  invert: boolean;
  /** Radial falloff curve profile */
  falloff: SculptFalloffType;
  /** Mirror & radial symmetry settings */
  symmetry: SculptSymmetryConfig;
  /** Legacy flag kept for DAG/MCP compatibility; triggers initial coarse CAD subdivision */
  autoSubdivide: boolean;
  /** Dynamic Topology (Dyntopo) adaptive split/collapse/flip configuration */
  dyntopo?: SculptDyntopoConfig;
  /** Active ZBrush MatCap / clay shading preset */
  clayMatcap: SculptMatcapId;
  /** Overlay wireframe (Polyframe Shift+F in ZBrush) */
  wireframeOverlay: boolean;
}

export interface SculptStrokePoint {
  /** Hit position in part-local SI meters [x, y, z] */
  position: [number, number, number];
  /** Outward surface normal at hit point [nx, ny, nz] */
  normal: [number, number, number];
  /** Drag delta vector in part-local SI meters [dx, dy, dz] (used by Move, Snake Hook, Crease) */
  delta?: [number, number, number];
}

export interface SculptBrushMetadata {
  id: SculptBrushType;
  nameRu: string;
  zbrushName: string;
  hotkey: string;
  descriptionRu: string;
}

export const SCULPT_BRUSH_CATALOG: SculptBrushMetadata[] = [
  {
    id: 'standard',
    nameRu: 'Стандарт (Standard)',
    zbrushName: 'B-S-T',
    hotkey: '1',
    descriptionRu:
      'Классическая кисть: плавное наращивание (ZAdd) или вдавливание (ZSub) вдоль усреднённой нормали с адаптивной сеткой.',
  },
  {
    id: 'clay_buildup',
    nameRu: 'Наращивание глины (Clay Buildup)',
    zbrushName: 'B-C-B',
    hotkey: '2',
    descriptionRu:
      'Наложение плоских слоёв скульптурной глины с выраженным плато для быстрого набора объёма.',
  },
  {
    id: 'inflate',
    nameRu: 'Раздувание (Inflate)',
    zbrushName: 'B-I-N',
    hotkey: '3',
    descriptionRu:
      'Расширение или сжатие объёма вдоль собственных нормалей каждой вершины без потери плотности сетки.',
  },
  {
    id: 'smooth',
    nameRu: 'Сглаживание (Smooth)',
    zbrushName: 'Shift',
    hotkey: '4',
    descriptionRu:
      'Сохраняющее объём сглаживание Таубина и перестройка треугольников (Delaunay) без разрыва швов.',
  },
  {
    id: 'flatten',
    nameRu: 'Выравнивание (Trim Dynamic / Flatten)',
    zbrushName: 'B-T-D',
    hotkey: '5',
    descriptionRu:
      'Срезание и полировка поверхности к локальной усреднённой плоскости под курсором (фаски, грани).',
  },
  {
    id: 'crease',
    nameRu: 'Складка / Шов (DamStandard)',
    zbrushName: 'B-D-S',
    hotkey: '6',
    descriptionRu:
      'Прорезание острых канавок и складок со стягиванием краёв и авто-уточнением топологии вдоль шва.',
  },
  {
    id: 'move',
    nameRu: 'Перемещение (Move Topological)',
    zbrushName: 'B-M-V',
    hotkey: '7',
    descriptionRu:
      'Свободный захват и перетягивание участка формы в пространстве с авто-добавлением полигонов на растяжении.',
  },
  {
    id: 'snake_hook',
    nameRu: 'Вытягивание (Snake Hook)',
    zbrushName: 'B-S-H',
    hotkey: '8',
    descriptionRu:
      'Бесконечное вытягивание рогов, отростков и деталей в пустое пространство с динамической тесселяцией Dyntopo.',
  },
];

export const SCULPT_MATCAP_CATALOG: {
  id: SculptMatcapId;
  nameRu: string;
  colorHex: string;
  roughness: number;
  metalness: number;
  emissiveHex: string;
  sheenHex: string;
}[] = [
  {
    id: 'zbrush_red_wax',
    nameRu: 'Red Wax (Красный воск ZBrush)',
    colorHex: '#a8342a',
    roughness: 0.34,
    metalness: 0.06,
    emissiveHex: '#280705',
    sheenHex: '#ff8a73',
  },
  {
    id: 'terracotta_clay',
    nameRu: 'Terracotta (Терракотовая глина)',
    colorHex: '#bc6240',
    roughness: 0.56,
    metalness: 0.04,
    emissiveHex: '#1c0b05',
    sheenHex: '#f0a686',
  },
  {
    id: 'plastiline_grey',
    nameRu: 'Sculpt Grey (Серый пластилин)',
    colorHex: '#7d8691',
    roughness: 0.42,
    metalness: 0.08,
    emissiveHex: '#0d1014',
    sheenHex: '#cbd5e1',
  },
  {
    id: 'bronze_patina',
    nameRu: 'Bronze Patina (Литая бронза)',
    colorHex: '#947043',
    roughness: 0.28,
    metalness: 0.65,
    emissiveHex: '#140e06',
    sheenHex: '#ffd8a8',
  },
  {
    id: 'skin_ceramic',
    nameRu: 'Ivory Ceramic (Слоновая кость)',
    colorHex: '#dccab9',
    roughness: 0.32,
    metalness: 0.03,
    emissiveHex: '#1f1712',
    sheenHex: '#fff5ec',
  },
  {
    id: 'cad_pbr',
    nameRu: 'CAD PBR (Инженерный материал)',
    colorHex: '#64748b',
    roughness: 0.35,
    metalness: 0.75,
    emissiveHex: '#000000',
    sheenHex: '#94a3b8',
  },
];

export const DEFAULT_SCULPT_DYNTOPO_CONFIG: SculptDyntopoConfig = {
  enabled: true,
  mode: 'relative',
  detailRatio: 0.22,
  constantDetailMm: 1.8,
  splitFactor: 1.48,
  collapseFactor: 0.48,
};

export const DEFAULT_SCULPT_BRUSH_CONFIG: SculptBrushConfig = {
  brush: 'standard',
  radiusMm: 10,
  strength: 0.5,
  invert: false,
  falloff: 'smooth',
  symmetry: {
    x: true,
    y: false,
    z: false,
    radialCount: 1,
  },
  autoSubdivide: true,
  dyntopo: { ...DEFAULT_SCULPT_DYNTOPO_CONFIG },
  clayMatcap: 'zbrush_red_wax',
  wireframeOverlay: false,
};

/**
 * Resolves effective Dyntopo configuration (applying defaults when omitted).
 */
export function resolveSculptDyntopoConfig(
  config: SculptBrushConfig
): SculptDyntopoConfig {
  const base = DEFAULT_SCULPT_DYNTOPO_CONFIG;
  const d = config.dyntopo;
  if (!d) return { ...base };
  const splitFactor = Math.max(1.25, Math.min(2.4, d.splitFactor ?? base.splitFactor));
  // Guarantee hysteresis band L_max >= 2.15 * L_min so splits and collapses never oscillate
  const maxAllowedCollapse = splitFactor / 2.2;
  const collapseFactor = Math.max(
    0.2,
    Math.min(maxAllowedCollapse, d.collapseFactor ?? base.collapseFactor)
  );
  return {
    enabled: d.enabled ?? base.enabled,
    mode: d.mode ?? base.mode,
    detailRatio: Math.max(0.08, Math.min(0.6, d.detailRatio ?? base.detailRatio)),
    constantDetailMm: Math.max(
      0.35,
      Math.min(12, d.constantDetailMm ?? base.constantDetailMm)
    ),
    splitFactor,
    collapseFactor,
  };
}

/**
 * Computes target edge length in meters (and hysteresis bounds L_min, L_max) for Dyntopo.
 */
export function computeDyntopoEdgeThresholds(config: SculptBrushConfig): {
  targetEdgeM: number;
  lMinM: number;
  lMaxM: number;
  dyntopo: SculptDyntopoConfig;
} {
  const dyntopo = resolveSculptDyntopoConfig(config);
  const radiusM = Math.max(0.001, config.radiusMm * 0.001);
  const rawTargetM =
    dyntopo.mode === 'constant'
      ? dyntopo.constantDetailMm * 0.001
      : radiusM * dyntopo.detailRatio;
  const targetEdgeM = Math.max(0.00035, Math.min(0.015, rawTargetM));
  return {
    targetEdgeM,
    lMinM: targetEdgeM * dyntopo.collapseFactor,
    lMaxM: targetEdgeM * dyntopo.splitFactor,
    dyntopo,
  };
}

/**
 * Evaluates normalized brush falloff curve for normalized distance t = dist / radius in [0, 1].
 */
export function evaluateSculptFalloff(t: number, falloff: SculptFalloffType): number {
  if (t >= 1 || t < 0) return 0;
  switch (falloff) {
    case 'linear':
      return 1 - t;
    case 'sharp': {
      const u = 1 - t;
      return u * u * u;
    }
    case 'plateau': {
      if (t < 0.45) return 1;
      const u = (1 - t) / 0.55;
      return u * u * (3 - 2 * u);
    }
    case 'smooth':
    default: {
      // Smooth Hermite cubic polynomial (1 - t^2)^2
      const u = 1 - t * t;
      return u * u;
    }
  }
}

/**
 * Expands a single stroke point into all active mirror (X/Y/Z) and radial symmetry points.
 */
export function expandSymmetryStrokePoints(
  point: SculptStrokePoint,
  symmetry: SculptSymmetryConfig
): SculptStrokePoint[] {
  const results: SculptStrokePoint[] = [
    {
      position: [...point.position],
      normal: [...point.normal],
      delta: point.delta ? [...point.delta] : undefined,
    },
  ];

  const mirrorAxes: { axis: 0 | 1 | 2; enabled: boolean }[] = [
    { axis: 0, enabled: symmetry.x },
    { axis: 1, enabled: symmetry.y },
    { axis: 2, enabled: symmetry.z },
  ];

  for (const { axis, enabled } of mirrorAxes) {
    if (!enabled) continue;
    const currentLen = results.length;
    for (let i = 0; i < currentLen; i++) {
      const src = results[i];
      if (Math.abs(src.position[axis]) < 1e-7) continue;
      const pos: [number, number, number] = [...src.position];
      const norm: [number, number, number] = [...src.normal];
      pos[axis] = -pos[axis];
      norm[axis] = -norm[axis];
      let delta: [number, number, number] | undefined;
      if (src.delta) {
        delta = [...src.delta];
        delta[axis] = -delta[axis];
      }
      results.push({ position: pos, normal: norm, delta });
    }
  }

  const radialCount = Math.max(1, Math.min(24, Math.floor(symmetry.radialCount || 1)));
  if (radialCount > 1) {
    const basePoints = [...results];
    results.length = 0;
    for (const base of basePoints) {
      for (let k = 0; k < radialCount; k++) {
        if (k === 0) {
          results.push(base);
          continue;
        }
        const angle = (2 * Math.PI * k) / radialCount;
        const c = Math.cos(angle);
        const s = Math.sin(angle);
        const [x, y, z] = base.position;
        const [nx, ny, nz] = base.normal;
        const pos: [number, number, number] = [x * c - y * s, x * s + y * c, z];
        const norm: [number, number, number] = [nx * c - ny * s, nx * s + ny * c, nz];
        let delta: [number, number, number] | undefined;
        if (base.delta) {
          const [dx, dy, dz] = base.delta;
          delta = [dx * c - dy * s, dx * s + dy * c, dz];
        }
        results.push({ position: pos, normal: norm, delta });
      }
    }
  }

  return results;
}

/**
 * Welded mesh topology structure that groups coincident raw vertices (across UV / hard-normal seams)
 * so sculpting never tears seams or breaks watertightness.
 */
export interface WeldedSculptTopology {
  weldedCount: number;
  /** Welded vertex coordinates [x, y, z, ...] in meters */
  weldedPositions: Float64Array;
  /** Smooth area-weighted outward normals at each welded vertex [nx, ny, nz, ...] */
  weldedNormals: Float64Array;
  /** Maps raw vertex index -> welded vertex index */
  rawToWelded: Uint32Array;
  /** Maps welded vertex index -> list of raw vertex indices */
  weldedToRaw: number[][];
  /** Triangles expressed in welded vertex indices (length = triangleCount * 3) */
  weldedTriangles: Uint32Array;
  /** 1-ring neighbor welded indices for each welded vertex (for Taubin/Laplacian smoothing) */
  neighbors: number[][];
}

export function buildWeldedSculptTopology(
  vertices: Float32Array,
  indices: Uint32Array
): WeldedSculptTopology {
  const rawVertexCount = vertices.length / 3;
  let minX = Infinity,
    minY = Infinity,
    minZ = Infinity;
  let maxX = -Infinity,
    maxY = -Infinity,
    maxZ = -Infinity;

  for (let i = 0; i < vertices.length; i += 3) {
    const x = vertices[i];
    const y = vertices[i + 1];
    const z = vertices[i + 2];
    if (x < minX) minX = x;
    if (y < minY) minY = y;
    if (z < minZ) minZ = z;
    if (x > maxX) maxX = x;
    if (y > maxY) maxY = y;
    if (z > maxZ) maxZ = z;
  }

  const diag = Number.isFinite(minX)
    ? Math.max(1e-6, Math.hypot(maxX - minX, maxY - minY, maxZ - minZ))
    : 1.0;
  const tol = Math.max(1e-9, Math.min(1e-6, diag * 1e-6));
  const invTol = 1 / tol;

  const weldMap = new Map<string, number>();
  const rawToWelded = new Uint32Array(rawVertexCount);
  const weldedToRaw: number[][] = [];
  const posList: number[] = [];
  let weldedCount = 0;

  for (let i = 0; i < rawVertexCount; i++) {
    const x = vertices[i * 3];
    const y = vertices[i * 3 + 1];
    const z = vertices[i * 3 + 2];
    const kx = Math.round(x * invTol);
    const ky = Math.round(y * invTol);
    const kz = Math.round(z * invTol);
    const key = `${kx}_${ky}_${kz}`;
    let wIdx = weldMap.get(key);
    if (wIdx === undefined) {
      wIdx = weldedCount++;
      weldMap.set(key, wIdx);
      posList.push(x, y, z);
      weldedToRaw.push([i]);
    } else {
      weldedToRaw[wIdx].push(i);
    }
    rawToWelded[i] = wIdx;
  }

  const weldedPositions = new Float64Array(posList);
  const weldedNormals = new Float64Array(weldedCount * 3);
  const weldedTriangles = new Uint32Array(indices.length);
  const neighborSets: Set<number>[] = Array.from(
    { length: weldedCount },
    () => new Set<number>()
  );

  for (let i = 0; i < indices.length; i += 3) {
    const w0 = rawToWelded[indices[i]];
    const w1 = rawToWelded[indices[i + 1]];
    const w2 = rawToWelded[indices[i + 2]];
    weldedTriangles[i] = w0;
    weldedTriangles[i + 1] = w1;
    weldedTriangles[i + 2] = w2;

    if (w0 !== w1 && w1 !== w2 && w2 !== w0) {
      neighborSets[w0].add(w1);
      neighborSets[w0].add(w2);
      neighborSets[w1].add(w0);
      neighborSets[w1].add(w2);
      neighborSets[w2].add(w0);
      neighborSets[w2].add(w1);
    }
  }

  const neighbors = neighborSets.map((s) => Array.from(s));
  recomputeWeldedNormals(weldedPositions, weldedTriangles, weldedNormals);

  return {
    weldedCount,
    weldedPositions,
    weldedNormals,
    rawToWelded,
    weldedToRaw,
    weldedTriangles,
    neighbors,
  };
}

export function recomputeWeldedNormals(
  weldedPositions: Float64Array,
  weldedTriangles: Uint32Array,
  outWeldedNormals: Float64Array
): void {
  outWeldedNormals.fill(0);
  for (let i = 0; i < weldedTriangles.length; i += 3) {
    const i0 = weldedTriangles[i] * 3;
    const i1 = weldedTriangles[i + 1] * 3;
    const i2 = weldedTriangles[i + 2] * 3;

    const ax = weldedPositions[i0];
    const ay = weldedPositions[i0 + 1];
    const az = weldedPositions[i0 + 2];
    const bx = weldedPositions[i1] - ax;
    const by = weldedPositions[i1 + 1] - ay;
    const bz = weldedPositions[i1 + 2] - az;
    const cx = weldedPositions[i2] - ax;
    const cy = weldedPositions[i2 + 1] - ay;
    const cz = weldedPositions[i2 + 2] - az;

    // Area-weighted face normal
    const nx = by * cz - bz * cy;
    const ny = bz * cx - bx * cz;
    const nz = bx * cy - by * cx;

    outWeldedNormals[i0] += nx;
    outWeldedNormals[i0 + 1] += ny;
    outWeldedNormals[i0 + 2] += nz;

    outWeldedNormals[i1] += nx;
    outWeldedNormals[i1 + 1] += ny;
    outWeldedNormals[i1 + 2] += nz;

    outWeldedNormals[i2] += nx;
    outWeldedNormals[i2 + 1] += ny;
    outWeldedNormals[i2 + 2] += nz;
  }

  for (let i = 0; i < outWeldedNormals.length; i += 3) {
    const nx = outWeldedNormals[i];
    const ny = outWeldedNormals[i + 1];
    const nz = outWeldedNormals[i + 2];
    const len = Math.hypot(nx, ny, nz);
    if (len > 1e-12) {
      outWeldedNormals[i] = nx / len;
      outWeldedNormals[i + 1] = ny / len;
      outWeldedNormals[i + 2] = nz / len;
    } else {
      outWeldedNormals[i] = 0;
      outWeldedNormals[i + 1] = 1;
      outWeldedNormals[i + 2] = 0;
    }
  }
}

/**
 * Squared distance from point `p` to 3D segment `(a, b)`. Used to detect coarse triangles
 * passing through a small brush sphere even if their corner vertices are outside `radiusM`.
 */
function pointToSegmentDistSq(
  px: number,
  py: number,
  pz: number,
  ax: number,
  ay: number,
  az: number,
  bx: number,
  by: number,
  bz: number
): number {
  const abx = bx - ax;
  const aby = by - ay;
  const abz = bz - az;
  const abLenSq = abx * abx + aby * aby + abz * abz;
  if (abLenSq < 1e-20) {
    return (px - ax) ** 2 + (py - ay) ** 2 + (pz - az) ** 2;
  }
  const t = Math.max(
    0,
    Math.min(1, ((px - ax) * abx + (py - ay) * aby + (pz - az) * abz) / abLenSq)
  );
  const qx = ax + t * abx;
  const qy = ay + t * aby;
  const qz = az + t * abz;
  return (px - qx) ** 2 + (py - qy) ** 2 + (pz - qz) ** 2;
}

/**
 * Stateful interactive sculpting stroke session that combines brush deformation with
 * real-time Dynamic Topology (Dyntopo) edge splitting/collapsing/flipping/relaxation.
 * Shared identically by the live 3D viewport and deterministic DAG/MCP stroke replay.
 */
export interface SculptStrokeSession {
  dynMesh: DynamicSculptMesh;
  config: SculptBrushConfig;
  stampCount: number;
  lastDyntopoStats: DyntopoPassStats;
  /** For `move` brush: locked vertex weights & symmetry branch assignment, updated across splits/collapses */
  moveGrabWeights: Map<number, number>;
  moveGrabBranch: Map<number, number>;
  /** Reusable scratch array for O(brush) spatial grid vertex queries */
  candidateVertsBuf: number[];
  /** Padding radius around brush for coarse-edge pre-refinement */
  coarseEdgePadM: number;
}

export function createSculptStrokeSessionFromBuffers(
  vertices: Float32Array,
  indices: Uint32Array,
  config: SculptBrushConfig
): SculptStrokeSession {
  const topo = buildWeldedSculptTopology(vertices, indices);
  const dynMesh = new DynamicSculptMesh(
    topo.weldedPositions,
    topo.weldedNormals,
    topo.weldedTriangles,
    vertices.length / 3,
    topo.weldedToRaw
  );
  const radiusM = Math.max(0.0005, config.radiusMm * 0.001);
  dynMesh.ensureSpatialGrid(Math.max(0.0025, radiusM * 0.45));
  return {
    dynMesh,
    config,
    stampCount: 0,
    lastDyntopoStats: {
      splits: 0,
      collapses: 0,
      flips: 0,
      activeTriangles: dynMesh.activeTriangleCount,
      activeVertices: dynMesh.activeVertexCount,
    },
    moveGrabWeights: new Map(),
    moveGrabBranch: new Map(),
    candidateVertsBuf: [],
    coarseEdgePadM: 0,
  };
}

export function createSculptStrokeSessionFromMesh(
  mesh: MeshGeometryData,
  config: SculptBrushConfig
): SculptStrokeSession {
  return createSculptStrokeSessionFromBuffers(mesh.vertices, mesh.indices, config);
}

function preRefineCoarseEdgesUnderBrush(
  session: SculptStrokeSession,
  stamps: SculptStrokePoint[],
  radiusM: number,
  remeshParams: DyntopoRemeshParams,
  lMaxSq: number
): Set<number> {
  const { dynMesh } = session;
  const radiusSq = radiusM * radiusM;
  const pos = dynMesh.pos;
  const maxTris = remeshParams.maxTriangles ?? 80000;
  const preRegion = new Set<number>();

  // On the very first stamp (or if mesh has very long edges > 2.5*L_max), measure max edge / scan once;
  // on subsequent drag stamps, query ONLY local triangles near each brush stamp via spatial hash grid!
  const useFullScan = session.stampCount === 0 || session.coarseEdgePadM > radiusM * 1.8;
  const lMax = Math.sqrt(lMaxSq);
  const padRadius = Math.max(radiusM + lMax * 2.5, session.coarseEdgePadM);
  const localCand = session.candidateVertsBuf;
  const seenTris = new Set<number>();

  const checkAndCollectEdge = (
    va: number,
    vb: number,
    candidateEdges: Map<number, { u: number; v: number; lenSq: number }>
  ) => {
    const u = va < vb ? va : vb;
    const v = va < vb ? vb : va;
    const key = packEdgeKey(u, v);
    if (candidateEdges.has(key)) return;

    const lenSq = dynMesh.edgeDistSq(u, v);
    if (session.stampCount === 0 && lenSq > session.coarseEdgePadM * session.coarseEdgePadM) {
      session.coarseEdgePadM = Math.min(0.15, Math.sqrt(lenSq));
    }
    if (lenSq <= lMaxSq) return;

    const u3 = u * 3;
    const v3 = v * 3;
    for (let s = 0; s < stamps.length; s++) {
      const [cx, cy, cz] = stamps[s].position;
      if (
        pointToSegmentDistSq(
          cx,
          cy,
          cz,
          pos[u3],
          pos[u3 + 1],
          pos[u3 + 2],
          pos[v3],
          pos[v3 + 1],
          pos[v3 + 2]
        ) <= radiusSq
      ) {
        candidateEdges.set(key, { u, v, lenSq });
        return;
      }
    }
  };

  for (let round = 0; round < 2; round++) {
    if (dynMesh.activeTriangleCount >= maxTris) break;
    const candidateEdges = new Map<number, { u: number; v: number; lenSq: number }>();

    if (useFullScan && round === 0) {
      for (let t = 0; t < dynMesh.triActive.length; t++) {
        if (!dynMesh.triActive[t]) continue;
        const t3 = t * 3;
        const a = dynMesh.tris[t3];
        const b = dynMesh.tris[t3 + 1];
        const c = dynMesh.tris[t3 + 2];
        checkAndCollectEdge(a, b, candidateEdges);
        checkAndCollectEdge(b, c, candidateEdges);
        checkAndCollectEdge(c, a, candidateEdges);
      }
    } else {
      seenTris.clear();
      for (let s = 0; s < stamps.length; s++) {
        const [cx, cy, cz] = stamps[s].position;
        dynMesh.queryVerticesInBox(
          cx - padRadius,
          cy - padRadius,
          cz - padRadius,
          cx + padRadius,
          cy + padRadius,
          cz + padRadius,
          localCand
        );
        for (let i = 0; i < localCand.length; i++) {
          const v = localCand[i];
          const inc = dynMesh.vertTris[v];
          for (let j = 0; j < inc.length; j++) {
            const tId = inc[j];
            if (seenTris.has(tId) || !dynMesh.triActive[tId]) continue;
            seenTris.add(tId);
            const t3 = tId * 3;
            const a = dynMesh.tris[t3];
            const b = dynMesh.tris[t3 + 1];
            const c = dynMesh.tris[t3 + 2];
            checkAndCollectEdge(a, b, candidateEdges);
            checkAndCollectEdge(b, c, candidateEdges);
            checkAndCollectEdge(c, a, candidateEdges);
          }
        }
      }
    }

    if (candidateEdges.size === 0) break;
    const sorted = Array.from(candidateEdges.values()).sort((a, b) => b.lenSq - a.lenSq);
    let splits = 0;
    for (let i = 0; i < sorted.length && splits < 400; i++) {
      if (dynMesh.activeTriangleCount >= maxTris) break;
      const { u, v } = sorted[i];
      if (!dynMesh.vertActive[u] || !dynMesh.vertActive[v]) continue;
      if (dynMesh.edgeDistSq(u, v) <= lMaxSq) continue;
      const m = dynMesh.splitEdge(u, v, remeshParams);
      if (m >= 0) {
        preRegion.add(u);
        preRegion.add(v);
        preRegion.add(m);
        splits++;
      }
    }
    if (splits === 0) break;
  }

  if (preRegion.size > 0) {
    dynMesh.recomputeNormals(preRegion);
  }
  return preRegion;
}

/**
 * Applies one brush stamp (with symmetry + Dyntopo adaptive remeshing) onto `session`.
 * Returns `{ affectedCount, topologyChanged }`.
 */
export function stepSculptStrokeSession(
  session: SculptStrokeSession,
  point: SculptStrokePoint
): { affectedCount: number; topologyChanged: boolean } {
  const { dynMesh, config } = session;
  const radiusM = Math.max(0.0005, config.radiusMm * 0.001);
  const radiusSq = radiusM * radiusM;
  const strength = Math.max(0.01, Math.min(1.0, config.strength));
  const sign = config.invert ? -1 : 1;

  const stamps = expandSymmetryStrokePoints(point, config.symmetry);
  const { targetEdgeM, dyntopo } = computeDyntopoEdgeThresholds(config);
  const lMax = targetEdgeM * dyntopo.splitFactor;
  const lMaxSq = lMax * lMax;

  const remeshParams: DyntopoRemeshParams = {
    targetEdgeM,
    splitFactor: dyntopo.splitFactor,
    collapseFactor: dyntopo.collapseFactor,
    symmetryX: config.symmetry.x,
    symmetryY: config.symmetry.y,
    symmetryZ: config.symmetry.z,
    maxTriangles: 80000,
    maxSplitsPerPass: 800,
    maxCollapsesPerPass: 500,
    relaxStrength:
      config.brush === 'crease'
        ? 0.08
        : config.brush === 'snake_hook' || config.brush === 'move'
          ? 0.14
          : 0.22,
    vertexWeights: config.brush === 'move' ? session.moveGrabWeights : undefined,
    vertexBranches: config.brush === 'move' ? session.moveGrabBranch : undefined,
  };

  const wasTopoModifiedBefore = dynMesh.topologyModified;
  dynMesh.topologyModified = false;

  dynMesh.ensureSpatialGrid(Math.max(0.0025, radiusM * 0.45));

  // Pre-refine coarse edges passing through the brush before deformation (except Move initial grab)
  const remeshRegion = new Set<number>();
  if (dyntopo.enabled && config.brush !== 'move') {
    const pre = preRefineCoarseEdgesUnderBrush(
      session,
      stamps,
      radiusM,
      remeshParams,
      lMaxSq
    );
    for (const v of pre) remeshRegion.add(v);
  }

  const pos = dynMesh.pos;
  const norm = dynMesh.norm;
  const candBuf = session.candidateVertsBuf;
  let totalAffected = 0;

  // Special handling for Move: lock grabbed island on first stamp and drag cohesively
  if (config.brush === 'move') {
    if (session.stampCount === 0) {
      if (dyntopo.enabled) {
        const pre = preRefineCoarseEdgesUnderBrush(
          session,
          stamps,
          radiusM,
          remeshParams,
          lMaxSq
        );
        for (const v of pre) remeshRegion.add(v);
      }
      const bestDistSq = new Map<number, number>();
      for (let bIdx = 0; bIdx < stamps.length; bIdx++) {
        const [cx, cy, cz] = stamps[bIdx].position;
        dynMesh.queryVerticesInBox(
          cx - radiusM,
          cy - radiusM,
          cz - radiusM,
          cx + radiusM,
          cy + radiusM,
          cz + radiusM,
          candBuf
        );
        for (let ci = 0; ci < candBuf.length; ci++) {
          const v = candBuf[ci];
          if (!dynMesh.vertActive[v]) continue;
          const i3 = v * 3;
          const dx = pos[i3] - cx;
          const dy = pos[i3 + 1] - cy;
          const dz = pos[i3 + 2] - cz;
          const dSq = dx * dx + dy * dy + dz * dz;
          if (dSq >= radiusSq) continue;
          const wgt = evaluateSculptFalloff(Math.sqrt(dSq) / radiusM, config.falloff);
          if (wgt <= 1e-5) continue;
          const prevBest = bestDistSq.get(v);
          if (prevBest === undefined || dSq < prevBest) {
            bestDistSq.set(v, dSq);
            session.moveGrabWeights.set(v, wgt);
            session.moveGrabBranch.set(v, bIdx);
          }
        }
      }
    }

    const moveScale = Math.min(1.35, 0.55 + strength * 0.85);
    const hasDelta =
      point.delta &&
      Math.hypot(point.delta[0], point.delta[1], point.delta[2]) > 1e-8;

    // Fallback impulse if caller invokes single-point Move without drag delta (e.g. unit test)
    const fallbackPush = !hasDelta && session.stampCount === 0;

    if (hasDelta || fallbackPush) {
      for (const [v, wgt] of session.moveGrabWeights) {
        if (!dynMesh.vertActive[v]) continue;
        const branchIdx = session.moveGrabBranch.get(v) ?? 0;
        const st = stamps[Math.min(branchIdx, stamps.length - 1)];
        const delta: [number, number, number] = hasDelta
          ? (st.delta ?? [0, 0, 0])
          : [
              st.normal[0] * sign * radiusM * 0.25,
              st.normal[1] * sign * radiusM * 0.25,
              st.normal[2] * sign * radiusM * 0.25,
            ];

        const i3 = v * 3;
        let dx = delta[0] * moveScale * wgt;
        let dy = delta[1] * moveScale * wgt;
        let dz = delta[2] * moveScale * wgt;

        // Lock vertices lying on active symmetry planes so the mirror seam stays watertight
        if (config.symmetry.x && Math.abs(pos[i3]) < 1e-5) dx = 0;
        if (config.symmetry.y && Math.abs(pos[i3 + 1]) < 1e-5) dy = 0;
        if (config.symmetry.z && Math.abs(pos[i3 + 2]) < 1e-5) dz = 0;

        pos[i3] += dx;
        pos[i3 + 1] += dy;
        pos[i3 + 2] += dz;
        remeshRegion.add(v);
        totalAffected++;
      }
    }
  } else {
    // All surface / tip-tracking brushes
    for (let sIdx = 0; sIdx < stamps.length; sIdx++) {
      const stamp = stamps[sIdx];
      const [cx, cy, cz] = stamp.position;
      let [snx, sny, snz] = stamp.normal;
      const nLen = Math.hypot(snx, sny, snz) || 1;
      snx /= nLen;
      sny /= nLen;
      snz /= nLen;

      const affectedIndices: number[] = [];
      const affectedWeights: number[] = [];

      let avgNx = 0,
        avgNy = 0,
        avgNz = 0;
      let avgPx = 0,
        avgPy = 0,
        avgPz = 0;
      let weightSum = 0;

      dynMesh.queryVerticesInBox(
        cx - radiusM,
        cy - radiusM,
        cz - radiusM,
        cx + radiusM,
        cy + radiusM,
        cz + radiusM,
        candBuf
      );

      for (let ci = 0; ci < candBuf.length; ci++) {
        const v = candBuf[ci];
        if (!dynMesh.vertActive[v]) continue;
        const i3 = v * 3;
        const vx = pos[i3];
        const vy = pos[i3 + 1];
        const vz = pos[i3 + 2];

        const dx = vx - cx;
        const dy = vy - cy;
        const dz = vz - cz;
        const distSq = dx * dx + dy * dy + dz * dz;
        if (distSq >= radiusSq) continue;

        const dist = Math.sqrt(distSq);
        const t = dist / radiusM;
        const falloffWeight = evaluateSculptFalloff(
          t,
          config.brush === 'clay_buildup'
            ? 'plateau'
            : config.brush === 'crease'
              ? 'sharp'
              : config.falloff
        );
        if (falloffWeight <= 1e-6) continue;

        affectedIndices.push(v);
        affectedWeights.push(falloffWeight);
        remeshRegion.add(v);

        avgNx += norm[i3] * falloffWeight;
        avgNy += norm[i3 + 1] * falloffWeight;
        avgNz += norm[i3 + 2] * falloffWeight;
        avgPx += vx * falloffWeight;
        avgPy += vy * falloffWeight;
        avgPz += vz * falloffWeight;
        weightSum += falloffWeight;
      }

      if (affectedIndices.length === 0) continue;
      totalAffected += affectedIndices.length;

      const avgNLen = Math.hypot(avgNx, avgNy, avgNz);
      if (avgNLen > 1e-8) {
        avgNx /= avgNLen;
        avgNy /= avgNLen;
        avgNz /= avgNLen;
      } else {
        avgNx = snx;
        avgNy = sny;
        avgNz = snz;
      }

      if (weightSum > 1e-8) {
        avgPx /= weightSum;
        avgPy /= weightSum;
        avgPz /= weightSum;
      } else {
        avgPx = cx;
        avgPy = cy;
        avgPz = cz;
      }

      switch (config.brush) {
        case 'standard': {
          const dispMag = sign * radiusM * 0.11 * strength;
          for (let k = 0; k < affectedIndices.length; k++) {
            const v = affectedIndices[k];
            const wgt = affectedWeights[k];
            const i3 = v * 3;
            pos[i3] += avgNx * dispMag * wgt;
            pos[i3 + 1] += avgNy * dispMag * wgt;
            pos[i3 + 2] += avgNz * dispMag * wgt;
          }
          break;
        }

        case 'clay_buildup': {
          const layerOffset = sign * radiusM * 0.13 * strength;
          const planePx = avgPx + avgNx * layerOffset;
          const planePy = avgPy + avgNy * layerOffset;
          const planePz = avgPz + avgNz * layerOffset;

          for (let k = 0; k < affectedIndices.length; k++) {
            const v = affectedIndices[k];
            const wgt = affectedWeights[k];
            const i3 = v * 3;
            const vx = pos[i3];
            const vy = pos[i3 + 1];
            const vz = pos[i3 + 2];

            const distToPlane =
              (planePx - vx) * avgNx +
              (planePy - vy) * avgNy +
              (planePz - vz) * avgNz;

            if ((sign > 0 && distToPlane > 0) || (sign < 0 && distToPlane < 0)) {
              const step = distToPlane * Math.min(0.85, strength * 0.95) * wgt;
              pos[i3] += avgNx * step;
              pos[i3 + 1] += avgNy * step;
              pos[i3 + 2] += avgNz * step;
            }
          }
          break;
        }

        case 'inflate': {
          const dispMag = sign * radiusM * 0.11 * strength;
          for (let k = 0; k < affectedIndices.length; k++) {
            const v = affectedIndices[k];
            const wgt = affectedWeights[k];
            const i3 = v * 3;
            pos[i3] += norm[i3] * dispMag * wgt;
            pos[i3 + 1] += norm[i3 + 1] * dispMag * wgt;
            pos[i3 + 2] += norm[i3 + 2] * dispMag * wgt;
          }
          break;
        }

        case 'flatten': {
          const planeShift = config.invert ? -radiusM * 0.07 * strength : 0;
          const targetPx = avgPx + avgNx * planeShift;
          const targetPy = avgPy + avgNy * planeShift;
          const targetPz = avgPz + avgNz * planeShift;

          for (let k = 0; k < affectedIndices.length; k++) {
            const v = affectedIndices[k];
            const wgt = affectedWeights[k];
            const i3 = v * 3;
            const vx = pos[i3];
            const vy = pos[i3 + 1];
            const vz = pos[i3 + 2];
            const signedHeight =
              (vx - targetPx) * avgNx +
              (vy - targetPy) * avgNy +
              (vz - targetPz) * avgNz;
            const factor = Math.min(0.95, strength * 1.1) * wgt;
            pos[i3] -= avgNx * signedHeight * factor;
            pos[i3 + 1] -= avgNy * signedHeight * factor;
            pos[i3 + 2] -= avgNz * signedHeight * factor;
          }
          break;
        }

        case 'crease': {
          const grooveDepth = -sign * radiusM * 0.13 * strength;
          const pinchStrength = 0.22 * strength;
          for (let k = 0; k < affectedIndices.length; k++) {
            const v = affectedIndices[k];
            const wgt = affectedWeights[k];
            const i3 = v * 3;
            const vx = pos[i3];
            const vy = pos[i3 + 1];
            const vz = pos[i3 + 2];

            const toCx = cx - vx;
            const toCy = cy - vy;
            const toCz = cz - vz;
            const dotN = toCx * avgNx + toCy * avgNy + toCz * avgNz;
            const tangX = toCx - dotN * avgNx;
            const tangY = toCy - dotN * avgNy;
            const tangZ = toCz - dotN * avgNz;

            pos[i3] += avgNx * grooveDepth * wgt + tangX * pinchStrength * wgt;
            pos[i3 + 1] += avgNy * grooveDepth * wgt + tangY * pinchStrength * wgt;
            pos[i3 + 2] += avgNz * grooveDepth * wgt + tangZ * pinchStrength * wgt;
          }
          break;
        }

        case 'snake_hook': {
          const delta = stamp.delta ?? [0, 0, 0];
          const deltaMag = Math.hypot(delta[0], delta[1], delta[2]);
          const dirX =
            deltaMag > 1e-7
              ? delta[0]
              : avgNx * sign * radiusM * 0.22;
          const dirY =
            deltaMag > 1e-7
              ? delta[1]
              : avgNy * sign * radiusM * 0.22;
          const dirZ =
            deltaMag > 1e-7
              ? delta[2]
              : avgNz * sign * radiusM * 0.22;
          const hookScale = deltaMag > 1e-7 ? Math.min(1.25, 0.65 + strength * 0.6) : strength;

          for (let k = 0; k < affectedIndices.length; k++) {
            const v = affectedIndices[k];
            const wgt = affectedWeights[k];
            const i3 = v * 3;
            let dx = dirX * hookScale * wgt;
            let dy = dirY * hookScale * wgt;
            let dz = dirZ * hookScale * wgt;

            if (config.symmetry.x && Math.abs(pos[i3]) < 1e-5) dx = 0;
            if (config.symmetry.y && Math.abs(pos[i3 + 1]) < 1e-5) dy = 0;
            if (config.symmetry.z && Math.abs(pos[i3 + 2]) < 1e-5) dz = 0;

            pos[i3] += dx;
            pos[i3 + 1] += dy;
            pos[i3 + 2] += dz;
          }
          break;
        }

        case 'smooth': {
          // Two-pass Taubin volume-preserving smoothing (lambda = +0.48, mu = -0.50)
          const lambdas = [0.48 * strength, -0.5 * strength];
          const tempCoords = new Float64Array(affectedIndices.length * 3);

          for (const factor of lambdas) {
            for (let k = 0; k < affectedIndices.length; k++) {
              const v = affectedIndices[k];
              const wgt = affectedWeights[k];
              const i3 = v * 3;
              const nbrs = dynMesh.getNeighbors(v);
              if (nbrs.length === 0) {
                tempCoords[k * 3] = pos[i3];
                tempCoords[k * 3 + 1] = pos[i3 + 1];
                tempCoords[k * 3 + 2] = pos[i3 + 2];
                continue;
              }
              let sumX = 0,
                sumY = 0,
                sumZ = 0;
              for (let n = 0; n < nbrs.length; n++) {
                const ni3 = nbrs[n] * 3;
                sumX += pos[ni3];
                sumY += pos[ni3 + 1];
                sumZ += pos[ni3 + 2];
              }
              const invN = 1 / nbrs.length;
              const lapX = sumX * invN - pos[i3];
              const lapY = sumY * invN - pos[i3 + 1];
              const lapZ = sumZ * invN - pos[i3 + 2];

              const step = factor * wgt;
              let nx = pos[i3] + lapX * step;
              let ny = pos[i3 + 1] + lapY * step;
              let nz = pos[i3 + 2] + lapZ * step;

              if (config.symmetry.x && Math.abs(pos[i3]) < 1e-5) nx = 0;
              if (config.symmetry.y && Math.abs(pos[i3 + 1]) < 1e-5) ny = 0;
              if (config.symmetry.z && Math.abs(pos[i3 + 2]) < 1e-5) nz = 0;

              tempCoords[k * 3] = nx;
              tempCoords[k * 3 + 1] = ny;
              tempCoords[k * 3 + 2] = nz;
            }

            for (let k = 0; k < affectedIndices.length; k++) {
              const i3 = affectedIndices[k] * 3;
              pos[i3] = tempCoords[k * 3];
              pos[i3 + 1] = tempCoords[k * 3 + 1];
              pos[i3 + 2] = tempCoords[k * 3 + 2];
            }
          }
          break;
        }
      }
    }
  }

  // Post-deformation Dyntopo adaptive remeshing (Split stretched edges, Collapse compressed edges, Flip slivers, Relax)
  if (dyntopo.enabled && remeshRegion.size > 0) {
    if (config.brush === 'smooth') {
      // Smooth brush only relaxes/flips and gently collapses ultra-dense pockets without splitting
      session.lastDyntopoStats = dynMesh.remeshLocalRegion(remeshRegion, {
        ...remeshParams,
        splitFactor: 99,
        collapseFactor: Math.min(0.4, dyntopo.collapseFactor),
        relaxStrength: 0.28 * strength,
      });
    } else {
      session.lastDyntopoStats = dynMesh.remeshLocalRegion(
        remeshRegion,
        remeshParams
      );
    }
  } else if (remeshRegion.size > 0) {
    // Fixed-topology fallback: refresh 1-ring smooth normals & keep spatial grid synced
    const nRegion = new Set<number>(remeshRegion);
    for (const v of remeshRegion) {
      if (!dynMesh.vertActive[v]) continue;
      for (const nb of dynMesh.getNeighbors(v)) nRegion.add(nb);
    }
    dynMesh.recomputeNormals(nRegion);
    dynMesh.updateVerticesInGrid(remeshRegion);
  }

  session.stampCount++;
  const topologyChanged = dynMesh.topologyModified;
  if (wasTopoModifiedBefore) {
    dynMesh.topologyModified = true;
  }

  return {
    affectedCount: totalAffected,
    topologyChanged,
  };
}

export function finishSculptStrokeSession(
  session: SculptStrokeSession,
  density: number = 7850
): MeshGeometryData {
  const { vertices, normals, indices } = session.dynMesh.exportCompactBuffers();
  return computeMeshMetrics(vertices, normals, indices, density, undefined, {
    skipPlanarFaces: true,
  });
}

/**
 * Legacy helper: Applies a single brush stamp (and its symmetric counterparts) in-place onto a `WeldedSculptTopology`
 * without changing topology. Kept for external callers/tests needing fixed-topology deformation.
 */
export function applySculptStampToTopology(
  topo: WeldedSculptTopology,
  point: SculptStrokePoint,
  config: SculptBrushConfig
): number {
  const dynMesh = new DynamicSculptMesh(
    topo.weldedPositions,
    topo.weldedNormals,
    topo.weldedTriangles
  );
  const fixedConfig: SculptBrushConfig = {
    ...config,
    dyntopo: { ...resolveSculptDyntopoConfig(config), enabled: false },
  };
  const session: SculptStrokeSession = {
    dynMesh,
    config: fixedConfig,
    stampCount: 0,
    lastDyntopoStats: {
      splits: 0,
      collapses: 0,
      flips: 0,
      activeTriangles: dynMesh.activeTriangleCount,
      activeVertices: dynMesh.activeVertexCount,
    },
    moveGrabWeights: new Map(),
    moveGrabBranch: new Map(),
    candidateVertsBuf: [],
    coarseEdgePadM: 0,
  };
  const res = stepSculptStrokeSession(session, point);
  for (let i = 0; i < topo.weldedPositions.length; i++) {
    topo.weldedPositions[i] = dynMesh.pos[i];
    topo.weldedNormals[i] = dynMesh.norm[i];
  }
  return res.affectedCount;
}

/**
 * Copies deformed welded positions & smooth normals back into raw Float32Array vertex/normal buffers.
 */
export function syncWeldedTopologyToRawBuffers(
  topo: WeldedSculptTopology,
  outVertices: Float32Array,
  outNormals: Float32Array
): void {
  const { weldedCount, weldedPositions, weldedNormals, weldedToRaw } = topo;
  for (let w = 0; w < weldedCount; w++) {
    const w3 = w * 3;
    const px = weldedPositions[w3];
    const py = weldedPositions[w3 + 1];
    const pz = weldedPositions[w3 + 2];
    const nx = weldedNormals[w3];
    const ny = weldedNormals[w3 + 1];
    const nz = weldedNormals[w3 + 2];

    const rawList = weldedToRaw[w];
    for (let r = 0; r < rawList.length; r++) {
      const r3 = rawList[r] * 3;
      outVertices[r3] = px;
      outVertices[r3 + 1] = py;
      outVertices[r3 + 2] = pz;
      outNormals[r3] = nx;
      outNormals[r3 + 1] = ny;
      outNormals[r3 + 2] = nz;
    }
  }
}

/**
 * Applies a complete multi-point sculpting stroke (with Dyntopo when enabled) to a `MeshGeometryData`
 * and returns a validated, watertight `MeshGeometryData` with updated physical metrics.
 */
export function applySculptStrokeToMesh(
  mesh: MeshGeometryData,
  strokePoints: SculptStrokePoint[],
  config: SculptBrushConfig,
  density: number = 7850
): MeshGeometryData {
  if (!strokePoints || strokePoints.length === 0) {
    return mesh;
  }

  let workingMesh = mesh;
  const dyntopoCfg = resolveSculptDyntopoConfig(config);
  if (!dyntopoCfg.enabled && config.autoSubdivide && workingMesh.triangleCount < 25000) {
    if (workingMesh.triangleCount < 1500) {
      workingMesh = subdivideMeshWatertight(workingMesh, 2, 0.1, density);
    } else if (workingMesh.triangleCount < 6000) {
      workingMesh = subdivideMeshWatertight(workingMesh, 1, 0.05, density);
    }
  }

  const session = createSculptStrokeSessionFromMesh(workingMesh, config);
  for (const pt of strokePoints) {
    stepSculptStrokeSession(session, pt);
  }

  return finishSculptStrokeSession(session, density);
}

/**
 * Watertight 1-to-4 midpoint triangle subdivision (ZBrush DynaMesh / Subdivide equivalent).
 * Splits every triangle into 4 child triangles using shared welded edge midpoints so that
 * any closed manifold mesh remains 100% watertight (`boundaryEdgesCount === 0`, `isManifold === true`).
 * Optional `smoothFactor` in [0..1] applies a volume-preserving Taubin smoothing pass after subdivision.
 */
export function subdivideMeshWatertight(
  mesh: MeshGeometryData,
  iterations: number = 1,
  smoothFactor: number = 0.0,
  density: number = 7850
): MeshGeometryData {
  const safeIterations = Math.max(1, Math.min(3, Math.floor(iterations)));
  let topo = buildWeldedSculptTopology(mesh.vertices, mesh.indices);

  for (let iter = 0; iter < safeIterations; iter++) {
    // Safety cap: avoid exceeding 120k triangles in interactive browser session
    const currentTriCount = topo.weldedTriangles.length / 3;
    if (currentTriCount >= 80000 && iter > 0) {
      break;
    }

    const oldWeldedCount = topo.weldedCount;
    const oldPos = topo.weldedPositions;
    const oldTris = topo.weldedTriangles;

    const newPosList: number[] = Array.from(oldPos);
    let nextWeldedIdx = oldWeldedCount;
    const edgeMidpointMap = new Map<string, number>();

    const getOrCreateMidpoint = (u: number, v: number): number => {
      const a = u < v ? u : v;
      const b = u < v ? v : u;
      const key = `${a}_${b}`;
      let mid = edgeMidpointMap.get(key);
      if (mid === undefined) {
        mid = nextWeldedIdx++;
        edgeMidpointMap.set(key, mid);
        const a3 = a * 3;
        const b3 = b * 3;
        newPosList.push(
          0.5 * (oldPos[a3] + oldPos[b3]),
          0.5 * (oldPos[a3 + 1] + oldPos[b3 + 1]),
          0.5 * (oldPos[a3 + 2] + oldPos[b3 + 2])
        );
      }
      return mid;
    };

    const newTris = new Uint32Array(oldTris.length * 4);
    let tOut = 0;

    for (let i = 0; i < oldTris.length; i += 3) {
      const a = oldTris[i];
      const b = oldTris[i + 1];
      const c = oldTris[i + 2];

      const mab = getOrCreateMidpoint(a, b);
      const mbc = getOrCreateMidpoint(b, c);
      const mca = getOrCreateMidpoint(c, a);

      // 4 consistently CCW-oriented sub-triangles
      newTris[tOut++] = a;
      newTris[tOut++] = mab;
      newTris[tOut++] = mca;

      newTris[tOut++] = b;
      newTris[tOut++] = mbc;
      newTris[tOut++] = mab;

      newTris[tOut++] = c;
      newTris[tOut++] = mca;
      newTris[tOut++] = mbc;

      newTris[tOut++] = mab;
      newTris[tOut++] = mbc;
      newTris[tOut++] = mca;
    }

    const newWeldedPositions = new Float64Array(newPosList);
    const newWeldedNormals = new Float64Array(nextWeldedIdx * 3);
    const neighborSets: Set<number>[] = Array.from(
      { length: nextWeldedIdx },
      () => new Set<number>()
    );

    for (let i = 0; i < newTris.length; i += 3) {
      const w0 = newTris[i];
      const w1 = newTris[i + 1];
      const w2 = newTris[i + 2];
      neighborSets[w0].add(w1);
      neighborSets[w0].add(w2);
      neighborSets[w1].add(w0);
      neighborSets[w1].add(w2);
      neighborSets[w2].add(w0);
      neighborSets[w2].add(w1);
    }

    const neighbors = neighborSets.map((s) => Array.from(s));

    // Optional volume-preserving Taubin smoothing pass
    if (smoothFactor > 1e-4) {
      const clampedSmooth = Math.min(1.0, Math.max(0, smoothFactor));
      const factors = [0.45 * clampedSmooth, -0.47 * clampedSmooth];
      const tempPos = new Float64Array(newWeldedPositions.length);

      for (const factor of factors) {
        for (let w = 0; w < nextWeldedIdx; w++) {
          const i3 = w * 3;
          const nbrs = neighbors[w];
          if (!nbrs || nbrs.length === 0) {
            tempPos[i3] = newWeldedPositions[i3];
            tempPos[i3 + 1] = newWeldedPositions[i3 + 1];
            tempPos[i3 + 2] = newWeldedPositions[i3 + 2];
            continue;
          }
          let sx = 0,
            sy = 0,
            sz = 0;
          for (let n = 0; n < nbrs.length; n++) {
            const n3 = nbrs[n] * 3;
            sx += newWeldedPositions[n3];
            sy += newWeldedPositions[n3 + 1];
            sz += newWeldedPositions[n3 + 2];
          }
          const inv = 1 / nbrs.length;
          tempPos[i3] = newWeldedPositions[i3] + (sx * inv - newWeldedPositions[i3]) * factor;
          tempPos[i3 + 1] =
            newWeldedPositions[i3 + 1] + (sy * inv - newWeldedPositions[i3 + 1]) * factor;
          tempPos[i3 + 2] =
            newWeldedPositions[i3 + 2] + (sz * inv - newWeldedPositions[i3 + 2]) * factor;
        }
        newWeldedPositions.set(tempPos);
      }
    }

    recomputeWeldedNormals(newWeldedPositions, newTris, newWeldedNormals);

    const weldedToRaw: number[][] = Array.from({ length: nextWeldedIdx }, (_, idx) => [idx]);
    const rawToWelded = new Uint32Array(nextWeldedIdx);
    for (let i = 0; i < nextWeldedIdx; i++) rawToWelded[i] = i;

    topo = {
      weldedCount: nextWeldedIdx,
      weldedPositions: newWeldedPositions,
      weldedNormals: newWeldedNormals,
      rawToWelded,
      weldedToRaw,
      weldedTriangles: newTris,
      neighbors,
    };
  }

  const outVertices = new Float32Array(topo.weldedPositions);
  const outNormals = new Float32Array(topo.weldedNormals);
  const outIndices = new Uint32Array(topo.weldedTriangles);

  return computeMeshMetrics(outVertices, outNormals, outIndices, density);
}

/**
 * Generates an isotropic subdivided Icosphere (ZBrush DynaMesh Polysphere equivalent).
 * Every triangle is equilateral with zero polar pinching, 100% watertight and manifold.
 */
export function createSculptClaySphereMesh(
  radiusM: number = 0.035,
  subdivisions: number = 4,
  density: number = 1800
): MeshGeometryData {
  const t = (1 + Math.sqrt(5)) / 2;
  const baseVerts: [number, number, number][] = [
    [-1, t, 0],
    [1, t, 0],
    [-1, -t, 0],
    [1, -t, 0],
    [0, -1, t],
    [0, 1, t],
    [0, -1, -t],
    [0, 1, -t],
    [t, 0, -1],
    [t, 0, 1],
    [-t, 0, -1],
    [-t, 0, 1],
  ].map(([x, y, z]) => {
    const len = Math.hypot(x, y, z);
    return [(x / len) * radiusM, (y / len) * radiusM, (z / len) * radiusM];
  });

  let tris: [number, number, number][] = [
    [0, 11, 5],
    [0, 5, 1],
    [0, 1, 7],
    [0, 7, 10],
    [0, 10, 11],
    [1, 5, 9],
    [5, 11, 4],
    [11, 10, 2],
    [10, 7, 6],
    [7, 1, 8],
    [3, 9, 4],
    [3, 4, 2],
    [3, 2, 6],
    [3, 6, 8],
    [3, 8, 9],
    [4, 9, 5],
    [2, 4, 11],
    [6, 2, 10],
    [8, 6, 7],
    [9, 8, 1],
  ];

  const verts = [...baseVerts];
  const safeSubdiv = Math.max(1, Math.min(5, Math.floor(subdivisions)));

  for (let s = 0; s < safeSubdiv; s++) {
    const midCache = new Map<string, number>();
    const getMid = (i1: number, i2: number): number => {
      const a = i1 < i2 ? i1 : i2;
      const b = i1 < i2 ? i2 : i1;
      const key = `${a}_${b}`;
      let idx = midCache.get(key);
      if (idx === undefined) {
        const v1 = verts[a];
        const v2 = verts[b];
        const mx = 0.5 * (v1[0] + v2[0]);
        const my = 0.5 * (v1[1] + v2[1]);
        const mz = 0.5 * (v1[2] + v2[2]);
        const len = Math.hypot(mx, my, mz) || 1;
        idx = verts.length;
        verts.push([(mx / len) * radiusM, (my / len) * radiusM, (mz / len) * radiusM]);
        midCache.set(key, idx);
      }
      return idx;
    };

    const nextTris: [number, number, number][] = [];
    for (const [a, b, c] of tris) {
      const ab = getMid(a, b);
      const bc = getMid(b, c);
      const ca = getMid(c, a);
      nextTris.push([a, ab, ca], [b, bc, ab], [c, ca, bc], [ab, bc, ca]);
    }
    tris = nextTris;
  }

  const vertices = new Float32Array(verts.length * 3);
  const normals = new Float32Array(verts.length * 3);
  for (let i = 0; i < verts.length; i++) {
    const [x, y, z] = verts[i];
    vertices[i * 3] = x;
    vertices[i * 3 + 1] = y;
    vertices[i * 3 + 2] = z;
    const len = Math.hypot(x, y, z) || 1;
    normals[i * 3] = x / len;
    normals[i * 3 + 1] = y / len;
    normals[i * 3 + 2] = z / len;
  }

  const indices = new Uint32Array(tris.length * 3);
  for (let i = 0; i < tris.length; i++) {
    indices[i * 3] = tris[i][0];
    indices[i * 3 + 1] = tris[i][1];
    indices[i * 3 + 2] = tris[i][2];
  }

  return computeMeshMetrics(vertices, normals, indices, density, 0);
}

/**
 * Generates an organic ZBrush-style Head/Bust clay blank from an isotropic subdivided icosphere
 * with gentle anatomical proportions (cranium, jaw taper, neck base), 100% watertight.
 */
export function createSculptBustBlankMesh(
  scaleM: number = 0.036,
  subdivisions: number = 4,
  density: number = 1800
): MeshGeometryData {
  const sphere = createSculptClaySphereMesh(scaleM, subdivisions, density);
  const vertices = new Float32Array(sphere.vertices.length);
  const normals = new Float32Array(sphere.normals.length);

  for (let i = 0; i < sphere.vertices.length; i += 3) {
    const x = sphere.vertices[i];
    const y = sphere.vertices[i + 1];
    const z = sphere.vertices[i + 2];

    const ny = y / scaleM; // [-1, 1] vertical
    const nz = z / scaleM; // [-1, 1] front/back

    // Cranium widening at top, jaw narrowing in lower front, neck cylinder below
    let sx = 0.86;
    let sy = 1.18;
    let sz = 0.96;

    if (ny < -0.2) {
      const t = Math.min(1, (-0.2 - ny) / 0.8);
      sx *= 1 - 0.25 * t;
      sz *= 1 - 0.18 * t;
    } else {
      sx *= 1 + 0.06 * ny;
    }

    // Subtle chin protrusion on +Z lower half
    const chinBoost =
      ny < 0 && ny > -0.65 && nz > 0.2
        ? 0.12 * scaleM * nz * (1 - Math.abs(ny + 0.32) / 0.35)
        : 0;

    vertices[i] = x * sx;
    vertices[i + 1] = y * sy;
    vertices[i + 2] = z * sz + Math.max(0, chinBoost);
  }

  const topo = buildWeldedSculptTopology(vertices, sphere.indices);
  syncWeldedTopologyToRawBuffers(topo, vertices, normals);

  return computeMeshMetrics(vertices, normals, new Uint32Array(sphere.indices), density, 0);
}
