import test from 'node:test';
import assert from 'node:assert/strict';
import {
  computePartsWorldBounds,
  computeSectionWorldPlane,
  DEFAULT_SECTION_PLANE,
  normalizeOpaqueHexColor,
  resolvePartSectionCapColorHex,
  SECTION_CAP_COLORS,
} from '../section_plane';
import { createEmptyMeshGeometry } from '../mesh_metrics';
import type { CadPart } from '../../types/cad';

function makeTestPart(
  id: string,
  min: [number, number, number],
  max: [number, number, number],
  position: [number, number, number] = [0, 0, 0],
  scale: [number, number, number] = [1, 1, 1],
  visible = true
): CadPart {
  const mesh = createEmptyMeshGeometry();
  mesh.boundingBox = { min, max };
  return {
    id,
    name: id,
    visible,
    materialId: 'steel_1045',
    position,
    rotation: [0, 0, 0],
    scale,
    dag: [],
    mesh,
  };
}

test('computePartsWorldBounds aggregates visible parts with position and scale', () => {
  const p1 = makeTestPart('p1', [-0.01, -0.02, -0.03], [0.01, 0.02, 0.03], [0.02, 0, 0]);
  const p2 = makeTestPart('p2', [0, 0, 0], [0.05, 0.05, 0.05], [0, 0, 0], [2, 1, 1]);
  const hidden = makeTestPart('hidden', [-1, -1, -1], [1, 1, 1], [0, 0, 0], [1, 1, 1], false);

  const bounds = computePartsWorldBounds([p1, p2, hidden]);
  assert.ok(bounds);
  assert.ok(Math.abs(bounds.min[0] - 0.0) < 1e-9);
  assert.ok(Math.abs(bounds.max[0] - 0.1) < 1e-9);
  assert.ok(Math.abs(bounds.min[1] - -0.02) < 1e-9);
  assert.ok(Math.abs(bounds.max[1] - 0.05) < 1e-9);
});

test('computeSectionWorldPlane maps midpoint, axes, and inversion accurately', () => {
  const bounds = computePartsWorldBounds([
    makeTestPart('box', [-0.05, -0.02, -0.01], [0.05, 0.06, 0.03]),
  ]);

  const midX = computeSectionWorldPlane(bounds, {
    ...DEFAULT_SECTION_PLANE,
    enabled: true,
    axis: 'x',
    positionPct: 50,
    inverted: false,
  });
  assert.deepEqual(midX.normal, [-1, 0, 0]);
  assert.ok(Math.abs(midX.coordMm - 0) < 1e-6);
  assert.ok(Math.abs(midX.constant - 0) < 1e-6);

  const y75Inv = computeSectionWorldPlane(bounds, {
    ...DEFAULT_SECTION_PLANE,
    enabled: true,
    axis: 'y',
    positionPct: 75,
    inverted: true,
  });
  assert.deepEqual(y75Inv.normal, [0, 1, 0]);
  // min=-20mm, max=60mm, span=80mm, t=0.002+0.996*0.75=0.749 -> -20 + 80*0.749 = 39.92mm
  assert.ok(Math.abs(y75Inv.coordMm - 39.92) < 1e-4);
  assert.ok(Math.abs(y75Inv.constant - -0.03992) < 1e-6);

  assert.ok(SECTION_CAP_COLORS.length >= 4);
  assert.equal(DEFAULT_SECTION_PLANE.enabled, false);
  assert.equal(DEFAULT_SECTION_PLANE.capColorMode, 'part');
});

test('resolvePartSectionCapColorHex prefers part color, then material color, then fallback', () => {
  assert.equal(normalizeOpaqueHexColor('#f97316'), '#f97316');
  assert.equal(normalizeOpaqueHexColor('#AABBCC80'), '#aabbcc');
  assert.equal(normalizeOpaqueHexColor('#3af'), '#33aaff');
  assert.equal(normalizeOpaqueHexColor('invalid'), null);

  assert.equal(
    resolvePartSectionCapColorHex('#ef4444', '#8b9bb4', '#f97316'),
    '#ef4444'
  );
  assert.equal(
    resolvePartSectionCapColorHex('#22c55e80', '#8b9bb4', '#f97316'),
    '#22c55e'
  );
  assert.equal(
    resolvePartSectionCapColorHex(undefined, '#d4af37', '#f97316'),
    '#d4af37'
  );
  assert.equal(
    resolvePartSectionCapColorHex(undefined, undefined, '#f97316'),
    '#f97316'
  );
});
