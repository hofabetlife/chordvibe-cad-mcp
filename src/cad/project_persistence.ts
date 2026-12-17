import type {
  CadPart,
  DestructionFieldMode,
  EngineeringWorkbench,
  FeaSimulationResult,
  KinematicJoint,
  MaterialSpec,
  ProjectionMode,
  QualityPreset,
  RenderMode,
  ViewportLayout,
} from '../types/cad';
import { getMaterialById } from './materials';
import { createEmptyMeshGeometry } from './mesh_metrics';

export const STUDIO_SESSION_STORAGE_KEY = 'mcp_cad_studio_session_v1';

export interface StudioWorkspaceSession {
  version: 1;
  savedAtMs: number;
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
  destructionFieldMode?: DestructionFieldMode;
  destructionFrame?: number;
}

export interface ProjectImportResponse {
  status: string;
  schema_version?: string;
  project?: string;
  saved_at_ms?: number | null;
  parts_count?: number;
  joints_count?: number;
  materials_count?: number;
  fea_reports_count?: number;
  has_physics_simulation?: boolean;
  coupled_simulations_count?: number;
  length_unit?: string;
  workspace_meta?: Partial<StudioWorkspaceSession> | null;
}

const VALID_UI_MODES = new Set(['windows_preview', 'studio_ide']);
const VALID_WORKBENCHES = new Set<EngineeringWorkbench>([
  'modeling',
  'sculpting',
  'fea',
  'simulation',
  'optimizer',
]);
const VALID_QUALITIES = new Set<QualityPreset>(['draft', 'standard', 'fine']);
const VALID_RENDER_MODES = new Set<RenderMode>([
  'shaded',
  'flat_shading',
  'wireframe',
  'normals',
  'backfaces',
  'boundary_edges',
  'fea_heatmap',
]);
const VALID_PROJECTIONS = new Set<ProjectionMode>([
  'perspective',
  'orthographic',
]);
const VALID_LAYOUTS = new Set<ViewportLayout>(['single', 'quad']);

function isRecord(v: unknown): v is Record<string, unknown> {
  return Boolean(v) && typeof v === 'object' && !Array.isArray(v);
}

/**
 * Validates and normalizes a raw session object read from `localStorage` or `/api/studio/session`.
 */
export function parseStudioWorkspaceSession(
  raw: unknown
): StudioWorkspaceSession | null {
  if (!isRecord(raw)) return null;
  if (raw.version !== 1 && raw.version !== undefined) return null;

  const uiMode =
    typeof raw.uiMode === 'string' && VALID_UI_MODES.has(raw.uiMode)
      ? (raw.uiMode as 'windows_preview' | 'studio_ide')
      : 'windows_preview';
  const activeWorkbench =
    typeof raw.activeWorkbench === 'string' &&
    VALID_WORKBENCHES.has(raw.activeWorkbench as EngineeringWorkbench)
      ? (raw.activeWorkbench as EngineeringWorkbench)
      : 'modeling';
  const activePreset =
    typeof raw.activePreset === 'string' && raw.activePreset.trim().length > 0
      ? raw.activePreset.trim()
      : 'v8_piston';
  const quality =
    typeof raw.quality === 'string' &&
    VALID_QUALITIES.has(raw.quality as QualityPreset)
      ? (raw.quality as QualityPreset)
      : 'standard';
  const renderMode =
    typeof raw.renderMode === 'string' &&
    VALID_RENDER_MODES.has(raw.renderMode as RenderMode)
      ? (raw.renderMode as RenderMode)
      : 'shaded';
  const projectionMode =
    typeof raw.projectionMode === 'string' &&
    VALID_PROJECTIONS.has(raw.projectionMode as ProjectionMode)
      ? (raw.projectionMode as ProjectionMode)
      : 'perspective';
  const viewportLayout =
    typeof raw.viewportLayout === 'string' &&
    VALID_LAYOUTS.has(raw.viewportLayout as ViewportLayout)
      ? (raw.viewportLayout as ViewportLayout)
      : 'single';

  return {
    version: 1,
    savedAtMs:
      typeof raw.savedAtMs === 'number' && Number.isFinite(raw.savedAtMs)
        ? raw.savedAtMs
        : Date.now(),
    uiMode,
    activeWorkbench,
    activePreset,
    quality,
    renderMode,
    projectionMode,
    viewportLayout,
    showCadEdges: typeof raw.showCadEdges === 'boolean' ? raw.showCadEdges : true,
    showReferenceGrid:
      typeof raw.showReferenceGrid === 'boolean' ? raw.showReferenceGrid : true,
    showForceVectors:
      typeof raw.showForceVectors === 'boolean' ? raw.showForceVectors : true,
    selectedPartId:
      typeof raw.selectedPartId === 'string' ? raw.selectedPartId : '',
    liveSyncEnabled:
      typeof raw.liveSyncEnabled === 'boolean' ? raw.liveSyncEnabled : true,
    destructionFieldMode:
      typeof raw.destructionFieldMode === 'string'
        ? (raw.destructionFieldMode as DestructionFieldMode)
        : undefined,
    destructionFrame:
      typeof raw.destructionFrame === 'number' &&
      Number.isFinite(raw.destructionFrame)
        ? Math.max(0, Math.floor(raw.destructionFrame))
        : undefined,
  };
}

export function saveStudioSessionToStorage(
  session: StudioWorkspaceSession
): void {
  if (typeof window === 'undefined') return;
  try {
    window.localStorage.setItem(
      STUDIO_SESSION_STORAGE_KEY,
      JSON.stringify(session)
    );
  } catch {
    // Ignore storage quota or private-mode exceptions
  }
}

export function loadStudioSessionFromStorage(): StudioWorkspaceSession | null {
  if (typeof window === 'undefined') return null;
  try {
    const raw = window.localStorage.getItem(STUDIO_SESSION_STORAGE_KEY);
    if (!raw) return null;
    return parseStudioWorkspaceSession(JSON.parse(raw));
  } catch {
    return null;
  }
}

export function clearStudioSessionFromStorage(): void {
  if (typeof window === 'undefined') return;
  try {
    window.localStorage.removeItem(STUDIO_SESSION_STORAGE_KEY);
  } catch {
    // Ignore
  }
}

export async function pushStudioSessionToServer(
  session: StudioWorkspaceSession
): Promise<void> {
  if (typeof fetch !== 'function') return;
  try {
    await fetch('/api/studio/session', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(session),
    });
  } catch {
    // Ignore offline/network errors
  }
}

export async function fetchStudioSessionFromServer(): Promise<StudioWorkspaceSession | null> {
  if (typeof fetch !== 'function') return null;
  try {
    const res = await fetch('/api/studio/session', { cache: 'no-store' });
    if (!res.ok) return null;
    const data = (await res.json()) as {
      exists?: boolean;
      session?: unknown;
    };
    if (!data?.exists || !data.session) return null;
    return parseStudioWorkspaceSession(data.session);
  } catch {
    return null;
  }
}

/**
 * Picks the freshest valid workspace session between browser localStorage and server disk storage.
 */
export function pickFreshestStudioSession(
  local: StudioWorkspaceSession | null,
  remote: StudioWorkspaceSession | null
): StudioWorkspaceSession | null {
  if (local && remote) {
    return remote.savedAtMs >= local.savedAtMs ? remote : local;
  }
  return remote ?? local;
}

function resolveProjectApiBase(endpointUrl: string): string {
  const trimmed = endpointUrl.trim().replace(/\/+$/, '');
  if (!trimmed || trimmed.startsWith('/')) {
    return '';
  }
  return trimmed;
}

export async function exportProjectFromRust(
  endpointUrl: string,
  projectName?: string
): Promise<Record<string, unknown> | null> {
  if (typeof fetch !== 'function') return null;
  const base = resolveProjectApiBase(endpointUrl);
  const qs = projectName?.trim()
    ? `?project_name=${encodeURIComponent(projectName.trim())}`
    : '';
  const url = `${base}/api/project/export${qs}`;
  try {
    const res = await fetch(url, { cache: 'no-store' });
    if (!res.ok) return null;
    const data = (await res.json()) as unknown;
    return isRecord(data) ? data : null;
  } catch {
    return null;
  }
}

export async function importProjectToRust(
  endpointUrl: string,
  projectPayload: Record<string, unknown>
): Promise<ProjectImportResponse> {
  const base = resolveProjectApiBase(endpointUrl);
  const res = await fetch(`${base}/api/project/import`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(projectPayload),
  });
  const text = await res.text();
  let parsed: Record<string, unknown> = {};
  try {
    parsed = JSON.parse(text) as Record<string, unknown>;
  } catch {
    // non-JSON response
  }
  if (!res.ok) {
    const errMsg =
      typeof parsed.message === 'string'
        ? parsed.message
        : typeof parsed.error === 'string'
          ? parsed.error
          : `HTTP ${res.status}`;
    throw new Error(errMsg);
  }
  return parsed as unknown as ProjectImportResponse;
}

/**
 * Builds a `schema_version = "1.0.0"` fallback project file from Web Studio state
 * when the Rust server is unreachable.
 */
export function buildFallbackProjectFileFromStudio(params: {
  projectName: string;
  parts: CadPart[];
  materials: MaterialSpec[];
  joints: KinematicJoint[];
  feaResult: FeaSimulationResult | null;
  workspaceMeta: Partial<StudioWorkspaceSession>;
}): Record<string, unknown> {
  const { projectName, parts, materials, joints, feaResult, workspaceMeta } =
    params;

  const customMaterials = materials.map((m) => ({
    name: m.id,
    youngs_modulus_pa: m.youngsModulus,
    poissons_ratio: m.poissonsRatio,
    yield_strength_pa: m.yieldStrength,
    density_kg_m3: m.density,
    description: m.name,
  }));

  const serializedParts = parts.map((p) => {
    const mat = getMaterialById(p.materialId, materials);
    return {
      id: p.id,
      name: p.name,
      material: {
        name: mat.id,
        youngs_modulus_pa: mat.youngsModulus,
        poissons_ratio: mat.poissonsRatio,
        yield_strength_pa: mat.yieldStrength,
        density_kg_m3: mat.density,
        description: mat.name,
      },
      dag: {
        nodes: p.dag.map((n) => ({
          id: n.id,
          name: n.name,
          op: { [n.type]: n.params },
          enabled: n.enabled,
        })),
      },
      is_fixed: Boolean(p.isFixed),
      ...(p.colorHex ? { color: p.colorHex } : {}),
      revision: 1,
    };
  });

  return {
    schema_version: '1.0.0',
    project: projectName || 'MCP-CAD Project',
    saved_at_ms: Date.now(),
    length_unit: 'mm',
    materials: customMaterials,
    parts: serializedParts,
    joints: joints.map((j) => ({
      id: j.id,
      part_a: j.partA || 'ground',
      part_b: j.partB || 'ground',
      joint_type: j.type,
      anchor: j.anchor,
      axis: j.axis,
      motor: j.motorEnabled
        ? {
            target_velocity: (j.motorSpeedRpm * 2 * Math.PI) / 60,
            max_force: j.motorTorqueNm,
          }
        : undefined,
    })),
    studio_fea_summary: feaResult ?? undefined,
    workspace_meta: workspaceMeta,
  };
}

/**
 * Triggers a JSON file download in the browser.
 */
export function triggerDownloadJson(data: unknown, filename: string): void {
  if (typeof document === 'undefined') return;
  const jsonText = JSON.stringify(data, null, 2);
  const blob = new Blob([jsonText], { type: 'application/json' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename.endsWith('.json') ? filename : `${filename}.json`;
  a.click();
  URL.revokeObjectURL(url);
}

/**
 * Builds placeholder CadPart entries from an offline ProjectFile if Rust is disconnected.
 */
export function extractFallbackPartsCount(
  projectJson: Record<string, unknown>
): number {
  return Array.isArray(projectJson.parts) ? projectJson.parts.length : 0;
}

export function createPlaceholderPartFromJson(
  rawPart: Record<string, unknown>,
  index: number
): CadPart {
  const id =
    typeof rawPart.id === 'string' && rawPart.id.trim()
      ? rawPart.id
      : `part_${index + 1}`;
  const name =
    typeof rawPart.name === 'string' && rawPart.name.trim()
      ? rawPart.name
      : id;
  const matObj = isRecord(rawPart.material) ? rawPart.material : null;
  const materialId =
    typeof rawPart.material === 'string'
      ? rawPart.material
      : matObj && typeof matObj.name === 'string'
        ? matObj.name
        : 'steel_structural_aisi1020';
  return {
    id,
    name,
    materialId,
    dag: [],
    mesh: createEmptyMeshGeometry(),
    isFixed: Boolean(rawPart.is_fixed),
    visible: true,
    position: [0, 0, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
  };
}
