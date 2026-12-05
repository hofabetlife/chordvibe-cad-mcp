import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import React from 'react';
import { renderToStaticMarkup } from 'react-dom/server';
import { QaArtifactPreview } from '../../components/CadRightSidebar';
import {
  areSameJointEndpoints,
  buildValidatedJointSpec,
  CreateJointForm,
  generateUniqueJointId,
  validateNewJointEndpoints,
} from '../../components/CadLeftSidebar';
import { createBoxMesh } from '../primitives';
import type { CadPart, KinematicJoint } from '../../types/cad';
import {
  dagDisplayToRawValue,
  dagRawToDisplayValue,
  formatBoundingBoxMm,
  formatDagParamLabel,
  formatDagReadonlyValue,
  formatMassMetric,
  getDagParamDisplaySpec,
  pluralizeRu,
} from '../ui_formatters';
import {
  RUST_MCP_TOOLS_COUNT,
  TS_MCP_TOOLS_COUNT,
  probeWindowsMcpServer,
  resolveInitialPresetId,
} from '../native_bridge';
import { optimizeCadFeatureTree } from '../query_optimizer';
import { ENGINEERING_WORKBENCHES, FEA_QUICK_LOAD_PRESETS } from '../workbenches';

test('formatDagParamLabel maps known snake_case keys to clean Russian labels', () => {
  assert.equal(formatDagParamLabel('angle_deg'), 'Угол вращения');
  assert.equal(formatDagParamLabel('segments'), 'Сегментов');
  assert.equal(formatDagParamLabel('center'), 'Центр');
  assert.equal(formatDagParamLabel('normal'), 'Нормаль');
  assert.equal(formatDagParamLabel('radius'), 'Радиус');
  assert.equal(formatDagParamLabel('custom_offset_x'), 'Custom offset x');
});

test('P5-T92: DAG parameter display spec converts SI meters to mm while preserving mm, deg, and dimensionless params', () => {
  // Meter-stored linear parameters -> mm (x1000)
  assert.equal(getDagParamDisplaySpec('radius').unit, 'мм');
  assert.equal(getDagParamDisplaySpec('radius').scaleToDisplay, 1000);
  assert.equal(dagRawToDisplayValue('radius', 0.028), 28);
  assert.equal(dagDisplayToRawValue('radius', 28), 0.028);
  assert.equal(dagRawToDisplayValue('height', 0.0115), 11.5);
  assert.equal(dagDisplayToRawValue('height', 11.5), 0.0115);
  assert.equal(dagRawToDisplayValue('center', -0.0425), -42.5);
  assert.equal(dagDisplayToRawValue('center', -42.5), -0.0425);
  assert.equal(dagRawToDisplayValue('translation', 0.06), 60);
  assert.equal(dagDisplayToRawValue('translation', 60), 0.06);

  // Already-mm parameter (`module` on spur_gear) must NOT be scaled by 1000
  assert.equal(getDagParamDisplaySpec('module').unit, 'мм');
  assert.equal(getDagParamDisplaySpec('module').scaleToDisplay, 1);
  assert.equal(dagRawToDisplayValue('module', 2.0), 2);
  assert.equal(dagDisplayToRawValue('module', 2.5), 2.5);

  // Angular parameters -> deg (x1)
  assert.equal(getDagParamDisplaySpec('angle_deg').unit, '°');
  assert.equal(dagRawToDisplayValue('angle_deg', 360), 360);
  assert.equal(dagDisplayToRawValue('rotation_deg', 45), 45);

  // Dimensionless / count / unit vector parameters -> no unit (x1)
  assert.equal(getDagParamDisplaySpec('teeth').unit, undefined);
  assert.equal(getDagParamDisplaySpec('normal').unit, undefined);
  assert.equal(getDagParamDisplaySpec('scale').unit, undefined);
  assert.equal(dagRawToDisplayValue('teeth', 20), 20);
  assert.equal(dagDisplayToRawValue('normal', -1), -1);
});

test('formatDagReadonlyValue summarizes 2D point arrays cleanly instead of raw JSON', () => {
  const profile = [
    [0.0425, 0],
    [0.0425, 0.038],
    [0.039, 0.038],
  ];
  assert.equal(formatDagReadonlyValue('profile', profile, '[[0.0425,0]]'), '3 точки');
  assert.equal(formatDagReadonlyValue('is_right_hand', true, 'true'), 'Да');
  assert.equal(formatDagReadonlyValue('is_right_hand', false, 'false'), 'Нет');
  assert.equal(
    formatDagReadonlyValue('profile_type', 'metric_60', '"metric_60"'),
    'Метрическая 60° (ISO)'
  );
});

test('pluralizeRu handles Russian grammatical cases correctly', () => {
  assert.equal(pluralizeRu(1, 'точка', 'точки', 'точек'), 'точка');
  assert.equal(pluralizeRu(2, 'точка', 'точки', 'точек'), 'точки');
  assert.equal(pluralizeRu(5, 'точка', 'точки', 'точек'), 'точек');
  assert.equal(pluralizeRu(11, 'точка', 'точки', 'точек'), 'точек');
  assert.equal(pluralizeRu(21, 'точка', 'точки', 'точек'), 'точка');
});

test('formatBoundingBoxMm and formatMassMetric format engineering units cleanly', () => {
  assert.equal(
    formatBoundingBoxMm([-0.0425, -0.0425, 0], [0.0425, 0.0425, 0.065]),
    '85.0 × 85.0 × 65.0 мм'
  );
  assert.equal(formatMassMetric(0.38977), '389.8 г');
  assert.equal(formatMassMetric(2.456), '2.46 кг');
});

test('P5-T93: resolveInitialPresetId defaults to v8_piston and respects ?preset=', () => {
  assert.equal(resolveInitialPresetId(''), 'v8_piston');
  assert.equal(resolveInitialPresetId('?view=studio'), 'v8_piston');
  assert.equal(resolveInitialPresetId('?view=studio&preset=kirsch_plate'), 'kirsch_plate');
  assert.equal(resolveInitialPresetId('?preset=%20%20'), 'v8_piston');
});

test('P5-T93: probeWindowsMcpServer deduplicates concurrent startup probes', async () => {
  const originalFetch = globalThis.fetch;
  let calls = 0;
  globalThis.fetch = (async () => {
    calls += 1;
    await new Promise((r) => setTimeout(r, 15));
    return new Response(
      JSON.stringify({ healthy: false, cargoAvailable: true, binaryExists: false }),
      { status: 200, headers: { 'Content-Type': 'application/json' } }
    );
  }) as typeof fetch;

  try {
    const [a, b] = await Promise.all([
      probeWindowsMcpServer('', false),
      probeWindowsMcpServer('', false),
    ]);
    assert.equal(calls, 1);
    assert.equal(a.connectedToWindowsExe, false);
    assert.equal(b.connectedToWindowsExe, false);
  } finally {
    globalThis.fetch = originalFetch;
  }
});

test('P5-T95 & P5-T96: metadata, workbenches, and optimizer messages have clean Russian localization and up-to-date engine descriptions', () => {
  const root = process.cwd();
  const indexHtml = fs.readFileSync(path.join(root, 'index.html'), 'utf-8');
  const metadataJson = fs.readFileSync(path.join(root, 'metadata.json'), 'utf-8');
  assert.match(indexHtml, /<html lang="ru"/);
  assert.doesNotMatch(indexHtml, /Rapier3D/i);
  assert.doesNotMatch(metadataJson, /Rapier3D/i);

  const feaWb = ENGINEERING_WORKBENCHES.find((w) => w.id === 'fea');
  assert.ok(feaWb && feaWb.subtitle.includes('TET10'));

  const kirschPreset = FEA_QUICK_LOAD_PRESETS.find((p) => p.id === 'kirsch_tension');
  assert.ok(kirschPreset && kirschPreset.label.includes('Кирша'));
  assert.ok(!kirschPreset.label.includes('Кирсча'));

  const report = optimizeCadFeatureTree(
    'p1',
    'Test Box',
    [
      {
        id: 'n1',
        name: 'Box',
        type: 'box',
        params: { width: 0.1, height: 0.1, depth: 0.04 },
        enabled: true,
      },
      {
        id: 'n2',
        name: 'Shift +',
        type: 'transform',
        params: { translation: [0.02, 0, 0], rotation_deg: [0, 0, 0], scale: [1, 1, 1] },
        enabled: true,
      },
      {
        id: 'n3',
        name: 'Shift -',
        type: 'transform',
        params: { translation: [-0.02, 0, 0], rotation_deg: [0, 0, 0], scale: [1, 1, 1] },
        enabled: true,
      },
      {
        id: 'n4',
        name: 'Hole 1',
        type: 'cut_hole',
        params: { position: [0, 0, 0], normal: [0, -1, 0], radius: 0.01, depth: 0.04 },
        enabled: true,
      },
      {
        id: 'n5',
        name: 'Hole 1 dup',
        type: 'cut_hole',
        params: { position: [0, 0, 0], normal: [0, -1, 0], radius: 0.01, depth: 0.04 },
        enabled: true,
      },
    ],
    'standard',
    7850
  );

  const descriptions = report.bestPlan.appliedRules.map((r) => r.description).join('\n');
  assert.ok(descriptions.length > 0);
  assert.match(descriptions, /Свёрнуты 2 матричные трансформации/);
  assert.match(descriptions, /1 дублирующее\/промежуточное 3D CSG-вычитание/);
  assert.match(descriptions, /1 отверстие сгруппировано/);
  assert.doesNotMatch(descriptions, /Свернуто 2 матричных трансформаций/);
  assert.doesNotMatch(descriptions, /1 дублирующих/);
  assert.doesNotMatch(descriptions, /1 отверстий/);
});

test('P5-T66: optimizer workbench subtitle dynamically reflects RUST_MCP_TOOLS_COUNT and TS_MCP_TOOLS_COUNT', () => {
  const optimizerWb = ENGINEERING_WORKBENCHES.find((w) => w.id === 'optimizer');
  assert.ok(optimizerWb);
  assert.ok(
    optimizerWb.subtitle.includes(`${RUST_MCP_TOOLS_COUNT} Rust / ${TS_MCP_TOOLS_COUNT} TS`),
    `Expected optimizer subtitle to include "${RUST_MCP_TOOLS_COUNT} Rust / ${TS_MCP_TOOLS_COUNT} TS", got "${optimizerWb.subtitle}"`
  );
  assert.doesNotMatch(optimizerWb.subtitle, /\b(28|41|43)\s*Rust\b/);
  assert.doesNotMatch(optimizerWb.subtitle, /\b31\s*TS\b/);
});

test('P5-T68: QaArtifactPreview renders <img> when available and clean fallback without broken img on error', () => {
  const imgUrl = '/qa/artifacts/spur_gear_hub_keyway_shaded.png';
  const okHtml = renderToStaticMarkup(
    React.createElement(QaArtifactPreview, {
      artifactImgUrl: imgUrl,
      title: 'Шестерня со ступицей и пазом DIN 6885',
      shaderMode: 'shaded',
      imgError: false,
      onImageError: () => {},
    })
  );
  assert.match(okHtml, /<img\b/);
  assert.match(okHtml, /src="\/qa\/artifacts\/spur_gear_hub_keyway_shaded\.png"/);
  assert.doesNotMatch(okHtml, /data-testid="qa-artifact-fallback"/);

  const fallbackHtml = renderToStaticMarkup(
    React.createElement(QaArtifactPreview, {
      artifactImgUrl: imgUrl,
      title: 'Шестерня со ступицей и пазом DIN 6885',
      shaderMode: 'shaded',
      imgError: true,
      onImageError: () => {},
    })
  );
  assert.doesNotMatch(fallbackHtml, /<img\b/);
  assert.match(fallbackHtml, /data-testid="qa-artifact-fallback"/);
  assert.match(fallbackHtml, /Эталонный PNG не найден/);
  assert.match(fallbackHtml, /\/qa\/artifacts\/spur_gear_hub_keyway_shaded\.png/);
  assert.match(fallbackHtml, /qa_wide_scan/);

  const sidebarSrc = fs.readFileSync(
    path.join(process.cwd(), 'src', 'components', 'CadRightSidebar.tsx'),
    'utf-8'
  );
  assert.match(sidebarSrc, /const \[imgError, setImgError\] = useState\(false\);/);
  assert.match(
    sidebarSrc,
    /useEffect\(\(\) => \{\s*setImgError\(false\);\s*\}, \[artifactImgUrl\]\);/
  );
  assert.match(sidebarSrc, /onImageError=\{\(\) => setImgError\(true\)\}/);
  assert.match(sidebarSrc, /onError=\{onImageError\}/);
});

test('P5-T77: CadLeftSidebar joint creation form blocks self-connection (partA === partB) and generates collision-free joint IDs', () => {
  const makePart = (id: string, name: string, position: [number, number, number]): CadPart => ({
    id,
    name,
    materialId: 'steel_carbon_aisi1045',
    dag: [],
    mesh: createBoxMesh(0.05, 0.05, 0.05, 7850),
    visible: true,
    position,
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
  });

  const part1 = makePart('part_shaft', 'Вал привода', [0.01, 0.02, 0.03]);
  const part2 = makePart('part_gear', 'Шестерня', [0.08, 0, 0]);
  const parts = [part1, part2];

  // 1. Self-connection detection (exact, case-insensitive, world/ground aliases)
  assert.equal(areSameJointEndpoints('part_shaft', 'part_shaft'), true);
  assert.equal(areSameJointEndpoints('part_shaft', 'PART_SHAFT'), true);
  assert.equal(areSameJointEndpoints('world', 'ground'), true);
  assert.equal(areSameJointEndpoints('world', 'part_shaft'), false);
  assert.equal(areSameJointEndpoints('part_shaft', 'part_gear'), false);

  // 2. Endpoint validation rejects self-connection, missing parts, and empty scenes
  assert.match(
    validateNewJointEndpoints('part_shaft', 'part_shaft', parts) ?? '',
    /Нельзя соединить звено с самим собой/
  );
  assert.match(
    validateNewJointEndpoints('part_shaft', 'part_shaft', [part1]) ?? '',
    /Нельзя соединить звено с самим собой/
  );
  assert.match(
    validateNewJointEndpoints('world', 'part_shaft', []) ?? '',
    /Добавьте хотя бы одну деталь/
  );
  assert.match(
    validateNewJointEndpoints('missing_part', 'part_shaft', parts) ?? '',
    /звено A отсутствует/
  );
  assert.match(
    validateNewJointEndpoints('world', 'missing_part', parts) ?? '',
    /звено B отсутствует/
  );
  assert.equal(validateNewJointEndpoints('world', 'part_shaft', parts), null);
  assert.equal(validateNewJointEndpoints('part_shaft', 'part_gear', parts), null);

  // 3. Collision-free joint.id generation across rapid sequential creations and pre-existing IDs
  const accumulated: KinematicJoint[] = [
    {
      id: 'joint_2',
      name: 'Existing',
      type: 'revolute',
      partA: 'world',
      partB: 'part_shaft',
      anchor: [0, 0, 0],
      axis: [0, 0, 1],
      motorSpeedRpm: 30,
      motorTorqueNm: 45,
      motorEnabled: true,
      currentAngleRad: 0,
    },
  ];
  assert.equal(generateUniqueJointId(accumulated), 'joint_3');

  const seenIds = new Set<string>(accumulated.map((j) => j.id));
  for (let i = 0; i < 50; i += 1) {
    const built = buildValidatedJointSpec({
      jointType: 'revolute',
      partA: i % 2 === 0 ? 'ground' : 'part_shaft',
      partB: i % 2 === 0 ? 'part_shaft' : 'part_gear',
      axis: 'Z',
      rpm: 45,
      parts,
      existingJoints: accumulated,
    });
    assert.equal(built.ok, true);
    if (built.ok) {
      assert.equal(seenIds.has(built.joint.id), false, `Duplicate joint ID: ${built.joint.id}`);
      seenIds.add(built.joint.id);
      accumulated.push(built.joint);
      if (i % 2 === 0) {
        assert.equal(built.joint.partA, 'world');
        assert.deepEqual(built.joint.anchor, [0.01, 0.02, 0.03]);
      }
    }
  }
  assert.equal(seenIds.size, 51);

  // 4. buildValidatedJointSpec rejects self-connection
  const rejected = buildValidatedJointSpec({
    jointType: 'fixed',
    partA: 'part_shaft',
    partB: 'part_shaft',
    axis: 'X',
    rpm: 0,
    parts,
    existingJoints: accumulated,
  });
  assert.equal(rejected.ok, false);

  // 5. CreateJointForm SSR rendering: blocks submit and disables matching option in Звено B
  const selfConnError = validateNewJointEndpoints('part_shaft', 'part_shaft', [part1]);
  const blockedHtml = renderToStaticMarkup(
    React.createElement(CreateJointForm, {
      parts: [part1],
      jointType: 'revolute',
      partA: 'part_shaft',
      partB: 'part_shaft',
      axis: 'Z',
      rpm: 45,
      validationError: selfConnError,
      onChangeJointType: () => {},
      onChangePartA: () => {},
      onChangePartB: () => {},
      onChangeAxis: () => {},
      onChangeRpm: () => {},
      onSubmit: () => {},
    })
  );
  assert.match(blockedHtml, /data-testid="create-joint-error"/);
  assert.match(blockedHtml, /Нельзя соединить звено с самим собой/);
  assert.match(blockedHtml, /<button type="submit"[^>]*disabled=""/);
  assert.match(blockedHtml, /<option value="part_shaft"[^>]*disabled=""/);

  const validHtml = renderToStaticMarkup(
    React.createElement(CreateJointForm, {
      parts,
      jointType: 'revolute',
      partA: 'part_shaft',
      partB: 'part_gear',
      axis: 'Z',
      rpm: 45,
      validationError: null,
      onChangeJointType: () => {},
      onChangePartA: () => {},
      onChangePartB: () => {},
      onChangeAxis: () => {},
      onChangeRpm: () => {},
      onSubmit: () => {},
    })
  );
  assert.doesNotMatch(validHtml, /data-testid="create-joint-error"/);
  assert.doesNotMatch(validHtml, /<button type="submit"[^>]*disabled=""/);
  assert.match(validHtml, /<option value="part_shaft" disabled=""/);
  assert.doesNotMatch(validHtml, /<option value="part_gear"[^>]*disabled=""/);

  const leftSidebarSrc = fs.readFileSync(
    path.join(process.cwd(), 'src', 'components', 'CadLeftSidebar.tsx'),
    'utf-8'
  );
  assert.doesNotMatch(leftSidebarSrc, /joint_\$\{Date\.now\(\)/);
});
