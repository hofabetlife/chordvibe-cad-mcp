import type { MeshGeometryData } from '../types/cad';

export type DagInspectorEntry =
  | {
      kind: 'number';
      key: string;
      value: number;
    }
  | {
      kind: 'vec3';
      key: string;
      value: [number, number, number];
    }
  | {
      kind: 'mesh_summary';
      key: string;
      summary: string;
      title: string;
      triangleCount: number;
      vertexCount: number;
    }
  | {
      kind: 'readonly';
      key: string;
      displayValue: string;
    };

const INTERNAL_BINARY_MESH_KEYS = new Set(['mesh', 'tool_mesh']);

/**
 * Detects whether a DAG node parameter value is an internal binary `MeshGeometryData`
 * buffer (containing `Float32Array` / `Uint32Array` arrays or mesh geometry metrics).
 */
export function isBinaryMeshGeometry(
  value: unknown
): value is Partial<MeshGeometryData> & Record<string, unknown> {
  if (!value || typeof value !== 'object' || Array.isArray(value)) {
    return false;
  }
  const obj = value as Record<string, unknown>;
  if (
    ArrayBuffer.isView(obj.vertices) ||
    ArrayBuffer.isView(obj.normals) ||
    ArrayBuffer.isView(obj.indices)
  ) {
    return true;
  }
  if (
    typeof obj.triangleCount === 'number' &&
    typeof obj.vertexCount === 'number' &&
    'vertices' in obj
  ) {
    return true;
  }
  return false;
}

/**
 * Formats a compact, zero-serialization summary (`<T>Δ · <V>V`) for an internal
 * `MeshGeometryData` object without calling `JSON.stringify` on typed arrays.
 */
export function formatMeshGeometrySummary(value: unknown): {
  summary: string;
  title: string;
  triangleCount: number;
  vertexCount: number;
} | null {
  if (!value || typeof value !== 'object' || Array.isArray(value)) {
    return null;
  }
  const obj = value as Record<string, unknown>;
  const verticesLen =
    ArrayBuffer.isView(obj.vertices) && 'length' in obj.vertices
      ? Number((obj.vertices as Float32Array).length)
      : Array.isArray(obj.vertices)
        ? obj.vertices.length
        : 0;
  const indicesLen =
    ArrayBuffer.isView(obj.indices) && 'length' in obj.indices
      ? Number((obj.indices as Uint32Array).length)
      : Array.isArray(obj.indices)
        ? obj.indices.length
        : 0;

  const vertexCount =
    typeof obj.vertexCount === 'number' && Number.isFinite(obj.vertexCount)
      ? Math.max(0, Math.round(obj.vertexCount))
      : Math.floor(verticesLen / 3);
  const triangleCount =
    typeof obj.triangleCount === 'number' && Number.isFinite(obj.triangleCount)
      ? Math.max(0, Math.round(obj.triangleCount))
      : indicesLen > 0
        ? Math.floor(indicesLen / 3)
        : Math.floor(verticesLen / 9);

  return {
    summary: `${triangleCount}Δ · ${vertexCount}V`,
    title: `Внутренний буфер сетки: ${triangleCount} треуг., ${vertexCount} верш.`,
    triangleCount,
    vertexCount,
  };
}

/**
 * Safely formats arbitrary non-numeric DAG parameters for compact display,
 * guaranteeing that `ArrayBufferView` typed arrays and nested `MeshGeometryData`
 * objects are never dumped through raw `JSON.stringify`.
 */
export function formatSafeDagParamValue(value: unknown): string {
  if (ArrayBuffer.isView(value)) {
    const ctorName = value.constructor?.name || 'TypedArray';
    const len =
      'length' in value
        ? Number((value as { length: number }).length)
        : value.byteLength;
    return `${ctorName}[${len}]`;
  }
  if (isBinaryMeshGeometry(value)) {
    const info = formatMeshGeometrySummary(value);
    if (info) return info.summary;
  }
  try {
    return JSON.stringify(value, (_k, nested) => {
      if (ArrayBuffer.isView(nested)) {
        const ctorName = nested.constructor?.name || 'TypedArray';
        const len =
          'length' in nested
            ? Number((nested as { length: number }).length)
            : nested.byteLength;
        return `[${ctorName}(${len})]`;
      }
      if (isBinaryMeshGeometry(nested)) {
        const info = formatMeshGeometrySummary(nested);
        return info ? `[Mesh ${info.summary}]` : '[Mesh]';
      }
      return nested;
    });
  } catch {
    return String(value);
  }
}

/**
 * Converts `DagNode.params` into inspector entries for `CadLeftSidebar`,
 * replacing internal binary mesh buffers (`mesh`, `tool_mesh`, or any `MeshGeometryData`)
 * with compact geometry summaries and guarding against expensive typed-array JSON dumps.
 */
export function buildDagInspectorEntries(
  params: Record<string, unknown> | undefined | null
): DagInspectorEntry[] {
  if (!params || typeof params !== 'object') {
    return [];
  }

  const entries: DagInspectorEntry[] = [];
  for (const [key, val] of Object.entries(params)) {
    if (val === undefined) {
      continue;
    }

    if (INTERNAL_BINARY_MESH_KEYS.has(key) || isBinaryMeshGeometry(val)) {
      if (val === null) {
        continue;
      }
      const meshInfo = formatMeshGeometrySummary(val);
      if (meshInfo) {
        entries.push({
          kind: 'mesh_summary',
          key,
          ...meshInfo,
        });
      }
      continue;
    }

    if (typeof val === 'number' && Number.isFinite(val)) {
      entries.push({
        kind: 'number',
        key,
        value: val,
      });
      continue;
    }

    if (
      Array.isArray(val) &&
      val.length === 3 &&
      typeof val[0] === 'number' &&
      Number.isFinite(val[0]) &&
      typeof val[1] === 'number' &&
      Number.isFinite(val[1]) &&
      typeof val[2] === 'number' &&
      Number.isFinite(val[2])
    ) {
      entries.push({
        kind: 'vec3',
        key,
        value: [val[0], val[1], val[2]],
      });
      continue;
    }

    entries.push({
      kind: 'readonly',
      key,
      displayValue: formatSafeDagParamValue(val),
    });
  }

  return entries;
}

function cloneDagParamValue(val: unknown): unknown {
  if (val === null || val === undefined || typeof val !== 'object') {
    return val;
  }
  if (ArrayBuffer.isView(val)) {
    return val;
  }
  if (isBinaryMeshGeometry(val)) {
    return val;
  }
  if (Array.isArray(val)) {
    return val.map((item) => cloneDagParamValue(item));
  }
  const clonedObj: Record<string, unknown> = {};
  for (const [k, v] of Object.entries(val as Record<string, unknown>)) {
    if (v !== undefined) {
      clonedObj[k] = cloneDagParamValue(v);
    }
  }
  return clonedObj;
}

/**
 * Deep-clones `DagNode.params` while preserving `TypedArray` buffers and
 * `MeshGeometryData` instances (`params.mesh`, `params.tool_mesh`) without
 * destructive or expensive `JSON.parse(JSON.stringify(...))` round-trips.
 */
export function cloneDagNodeParams(
  params: Record<string, any> | undefined | null
): Record<string, any> {
  if (!params || typeof params !== 'object') {
    return {};
  }
  const cloned: Record<string, any> = {};
  for (const [key, val] of Object.entries(params)) {
    if (val !== undefined) {
      cloned[key] = cloneDagParamValue(val);
    }
  }
  return cloned;
}

