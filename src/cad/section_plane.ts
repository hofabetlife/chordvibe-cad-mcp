import type { CadPart, SectionPlaneConfig } from '../types/cad';

export const SECTION_CAP_COLORS: { hex: string; label: string }[] = [
  { hex: '#f97316', label: 'Оранжевый' },
  { hex: '#06b6d4', label: 'Бирюзовый' },
  { hex: '#f43f5e', label: 'Малиновый' },
  { hex: '#22c55e', label: 'Изумрудный' },
  { hex: '#eab308', label: 'Янтарный' },
];

export const DEFAULT_SECTION_PLANE: SectionPlaneConfig = {
  enabled: false,
  axis: 'x',
  positionPct: 50,
  inverted: false,
  capColorHex: '#f97316',
  capColorMode: 'part',
};

/**
 * Normalizes a `#RGB`, `#RRGGBB`, or `#RRGGBBAA` CSS hex string into `#rrggbb` for Three.js `Color`.
 */
export function normalizeOpaqueHexColor(hex?: string | null): string | null {
  if (!hex) return null;
  const trimmed = hex.trim();
  if (/^#[0-9a-fA-F]{6}$/.test(trimmed)) {
    return trimmed.toLowerCase();
  }
  if (/^#[0-9a-fA-F]{8}$/.test(trimmed)) {
    return trimmed.slice(0, 7).toLowerCase();
  }
  if (/^#[0-9a-fA-F]{3}$/.test(trimmed)) {
    const [, r, g, b] = trimmed;
    return `#${r}${r}${g}${g}${b}${b}`.toLowerCase();
  }
  return null;
}

/**
 * Resolves the section cap fill color for a part: prefers the part's explicit color
 * if set, then its material display color, then `fallbackHex`.
 */
export function resolvePartSectionCapColorHex(
  partColorHex?: string | null,
  materialColorHex?: string | null,
  fallbackHex = DEFAULT_SECTION_PLANE.capColorHex
): string {
  return (
    normalizeOpaqueHexColor(partColorHex) ??
    normalizeOpaqueHexColor(materialColorHex) ??
    normalizeOpaqueHexColor(fallbackHex) ??
    '#f97316'
  );
}

export interface SceneWorldBounds {
  min: [number, number, number];
  max: [number, number, number];
  center: [number, number, number];
  diag: number;
}

export interface ComputedSectionPlane {
  normal: [number, number, number];
  point: [number, number, number];
  constant: number;
  coordMm: number;
  minMm: number;
  maxMm: number;
}

/**
 * Computes the axis-aligned world bounding box across all visible CAD parts.
 */
export function computePartsWorldBounds(parts: CadPart[]): SceneWorldBounds | null {
  const visible = parts.filter((p) => p.visible);
  if (visible.length === 0) return null;

  let minX = Infinity;
  let minY = Infinity;
  let minZ = Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;
  let maxZ = -Infinity;

  for (const p of visible) {
    const b = p.mesh.boundingBox;
    const sx = Math.abs(p.scale[0]);
    const sy = Math.abs(p.scale[1]);
    const sz = Math.abs(p.scale[2]);
    const px = p.position[0];
    const py = p.position[1];
    const pz = p.position[2];

    minX = Math.min(minX, px + b.min[0] * sx);
    minY = Math.min(minY, py + b.min[1] * sy);
    minZ = Math.min(minZ, pz + b.min[2] * sz);
    maxX = Math.max(maxX, px + b.max[0] * sx);
    maxY = Math.max(maxY, py + b.max[1] * sy);
    maxZ = Math.max(maxZ, pz + b.max[2] * sz);
  }

  if (
    !Number.isFinite(minX) ||
    !Number.isFinite(minY) ||
    !Number.isFinite(minZ) ||
    !Number.isFinite(maxX) ||
    !Number.isFinite(maxY) ||
    !Number.isFinite(maxZ)
  ) {
    return null;
  }

  const dx = maxX - minX;
  const dy = maxY - minY;
  const dz = maxZ - minZ;

  return {
    min: [minX, minY, minZ],
    max: [maxX, maxY, maxZ],
    center: [0.5 * (minX + maxX), 0.5 * (minY + maxY), 0.5 * (minZ + maxZ)],
    diag: Math.sqrt(dx * dx + dy * dy + dz * dz),
  };
}

/**
 * Resolves a Three.js world-space clipping plane (`normal · p + constant >= 0` kept)
 * from normalized slider percentage and axis/inversion settings.
 */
export function computeSectionWorldPlane(
  bounds: SceneWorldBounds | null,
  config: SectionPlaneConfig
): ComputedSectionPlane {
  const safeBounds: SceneWorldBounds = bounds ?? {
    min: [-0.05, -0.05, -0.05],
    max: [0.05, 0.05, 0.05],
    center: [0, 0, 0],
    diag: 0.1732,
  };

  const axisIdx = config.axis === 'x' ? 0 : config.axis === 'y' ? 1 : 2;
  const minV = safeBounds.min[axisIdx];
  const maxV = safeBounds.max[axisIdx];
  const span = Math.max(1e-6, maxV - minV);

  const clampedPct = Number.isFinite(config.positionPct)
    ? Math.max(0, Math.min(100, config.positionPct))
    : 50;
  // Tiny inset [0.002..0.998] avoids coplanar boundary face z-fighting at 0% and 100%,
  // while mapping 50% to exact midpoint 0.500.
  const t = 0.002 + 0.996 * (clampedPct / 100);
  const cutCoord = minV + span * t;

  const sign = config.inverted ? 1 : -1;
  const normal: [number, number, number] = [0, 0, 0];
  normal[axisIdx] = sign;

  const point: [number, number, number] = [
    safeBounds.center[0],
    safeBounds.center[1],
    safeBounds.center[2],
  ];
  point[axisIdx] = cutCoord;

  // Plane equation: normal · p + constant = 0 => constant = -normal · point
  const constant = -sign * cutCoord;

  return {
    normal,
    point,
    constant,
    coordMm: cutCoord * 1000,
    minMm: minV * 1000,
    maxMm: maxV * 1000,
  };
}
