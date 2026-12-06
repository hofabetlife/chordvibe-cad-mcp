import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import React from 'react';
import { renderToStaticMarkup } from 'react-dom/server';
import { QaArtifactPreview } from '../../components/CadRightSidebar';
import {
  areSameJointEndpoints,
  buildCustomMaterialSpec,
  buildValidatedJointSpec,
  CreateJointForm,
  generateUniqueCustomMaterialId,
  generateUniqueJointId,
  slugifyMaterialName,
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
import { buildScenePresetData } from '../scene_presets';
import { DEFAULT_MATERIALS } from '../materials';
import { DEFAULT_DESTRUCTION_CONFIG } from '../destruction_engine';
import { createDefaultReferenceViewsState } from '../reference_views';
import { DEFAULT_SCULPT_BRUSH_CONFIG } from '../sculpt_engine';
import { PreviewWindowView } from '../../components/PreviewWindowView';
import { StudioIdeView } from '../../components/StudioIdeView';
import App from '../../App';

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

test('P5-T97: App.tsx is a thin container (<500 lines) and decomposed presets/views render cleanly in SSR', () => {
  const repoRoot = process.cwd();
  const appSrc = fs.readFileSync(path.join(repoRoot, 'src', 'App.tsx'), 'utf-8');
  const appLineCount = appSrc.split(/\r?\n/).length;
  assert.ok(
    appLineCount < 500,
    `Expected src/App.tsx to be < 500 lines after decomposition, got ${appLineCount}`
  );
  for (const expectedRef of [
    'useLiveSync',
    'useDestructionSim',
    'useScenePresets',
    'useStudioHotkeys',
    'useSculpting',
    'useCadWorkspaceActions',
    'PreviewWindowView',
    'StudioIdeView',
  ]) {
    assert.ok(
      appSrc.includes(expectedRef),
      `src/App.tsx must wire ${expectedRef}`
    );
  }

  // 1. Pure preset builder preserves key parametric, FEA, destruction, sculpt, and AI-unopt presets
  const piston = buildScenePresetData('v8_piston', 'draft', DEFAULT_MATERIALS);
  assert.ok(piston && piston.parts.length === 1 && piston.selectedPartId === 'piston_01');
  const feaPreset = buildScenePresetData('bracket_fea', 'draft', DEFAULT_MATERIALS);
  assert.ok(feaPreset && feaPreset.feaResult && feaPreset.renderModeOverride === 'fea_heatmap');
  const clashPreset = buildScenePresetData('gears_clash_destruction', 'draft', DEFAULT_MATERIALS);
  assert.ok(
    clashPreset &&
      clashPreset.parts.length === 3 &&
      clashPreset.simulationSubModeOverride === 'destruction' &&
      clashPreset.destructionConfigOverride?.scenarioMode === 'counter_clash'
  );
  const sculptPreset = buildScenePresetData('sculpt_clay_sphere', 'draft', DEFAULT_MATERIALS);
  assert.ok(sculptPreset && sculptPreset.clearSculptStacks === true);
  const aiPreset = buildScenePresetData('ai_unopt_bushing', 'draft', DEFAULT_MATERIALS);
  assert.ok(aiPreset && aiPreset.parts.length === 1);
  assert.equal(buildScenePresetData('nonexistent_preset_xyz', 'draft', DEFAULT_MATERIALS), null);

  // 2. SSR render of PreviewWindowView, StudioIdeView, and App root
  const parts = piston.parts;
  const selectedPart = parts[0];
  const noop = () => {};
  const asyncNoop = async () => {};
  const dummyRef = { current: null };
  const bakeState = {
    config: DEFAULT_DESTRUCTION_CONFIG,
    cache: null,
    currentFrame: 0,
    isBaking: false,
    bakeProgressPct: 0,
    bakeStageLabel: '',
    liveSolveStatus: null,
    isCacheStale: false,
    canCancelBake: false,
    nativeBakeError: null,
  };
  const visualState = {
    fieldMode: 'shaded' as const,
    deformScale: 1 as const,
    showStressGlow: true,
    showSparks: true,
  };
  const playbackState = {
    isPlaying: false,
    playbackSpeed: 0.5 as const,
    loopEnabled: true,
    followLiveFrame: true,
  };
  const destructionActions = {
    onChangeFieldMode: noop,
    onChangeDeformScale: noop,
    onChangeConfig: noop,
    onSelectScenario: noop,
    onBakeCache: noop,
    onCancelBake: noop,
    onClearCache: noop,
    onSeekFrame: noop,
    onTogglePlay: noop,
    onStepFrame: noop,
    onChangeSpeed: noop,
    onToggleLoop: noop,
    onToggleStressGlow: noop,
    onToggleSparks: noop,
    onToggleFollowLive: noop,
    onExportCacheJson: noop,
    onDismissNativeBakeError: noop,
  };
  const sceneBundle = {
    parts,
    joints: [],
    materials: DEFAULT_MATERIALS,
    selectedPartId: selectedPart.id,
    selectedPart,
    onSelectPart: noop,
  };
  const displayActions = {
    onChangeRenderMode: noop,
    onToggleCadEdges: noop,
    onToggleReferenceGrid: noop,
    onToggleProjectionMode: noop,
    onChangeViewportLayout: noop,
    onToggleViewportLayout: noop,
    onFitCamera: noop,
    onChangeQuality: noop,
  };
  const feaBundle = {
    result: null,
    deformScale: 15,
    onChangeDeformScale: noop,
    onRunAnalysis: noop,
    onRunQuickFea: noop,
  };
  const referenceViewsBundle = {
    state: createDefaultReferenceViewsState(),
    onChangeState: noop,
    lastCapturedFrame: null,
    onNotifyPhotoDropped: noop,
    onRequestCaptureView: noop,
  };

  const previewHtml = renderToStaticMarkup(
    React.createElement(PreviewWindowView, {
      activePreset: 'v8_piston',
      liveSnapshot: null,
      liveSyncEnabled: true,
      renderMode: 'shaded',
      projectionMode: 'perspective',
      viewportLayout: 'single',
      showCadEdges: false,
      quality: 'standard',
      isSimulatingPhysics: false,
      hasCompiledStlMapping: true,
      useCompiledRustStl: false,
      parts,
      selectedPart,
      selectedPartId: selectedPart.id,
      fitTrigger: 1,
      activeWindowsArtifactUrl: null,
      isHelpOpen: false,
      toastBanner: null,
      sceneBundle,
      viewportDisplayActions: displayActions,
      feaBundle,
      viewportDestructionProps: {
        cache: null,
        frameIndex: 0,
        visual: visualState,
        onChangeFieldMode: noop,
        onChangeDeformScale: noop,
      },
      viewportCallbacks: { onFpsUpdate: noop, onRegisterCapture: noop },
      referenceViewsBundle,
      destructionBakeState: bakeState,
      destructionPlaybackState: playbackState,
      destructionVisualState: visualState,
      destructionActions,
      captureFnRef: dummyRef,
      onSelectPreset: asyncNoop,
      onChangeRenderMode: noop,
      onToggleProjectionMode: noop,
      onToggleSimulatingPhysics: noop,
      onFitCamera: noop,
      onChangeQuality: noop,
      onToggleCadEdges: noop,
      onToggleLiveSync: asyncNoop,
      onToggleRustStlSource: noop,
      onExecuteMcpTool: noop,
      onOpenHelp: noop,
      onCloseHelp: noop,
      onOpenSculptingMode: noop,
      onOpenDestructionMode: noop,
      onSwitchToStudioIde: noop,
      onBakeDestructionCache: noop,
      showToast: noop,
    })
  );
  assert.match(previewHtml, /MCP-CAD/);
  assert.match(previewHtml, /Поршень ДВС V8/);
  assert.match(previewHtml, /Студия/);
  assert.doesNotMatch(previewHtml, /raw_stl_spur_gear/);

  const studioHtml = renderToStaticMarkup(
    React.createElement(StudioIdeView, {
      activeWorkbench: 'modeling',
      activePreset: 'v8_piston',
      quality: 'standard',
      renderMode: 'shaded',
      showCadEdges: false,
      showReferenceGrid: false,
      projectionMode: 'perspective',
      viewportLayout: 'single',
      parts,
      selectedPart,
      selectedPartId: selectedPart.id,
      materials: DEFAULT_MATERIALS,
      joints: [],
      showLeftPanel: true,
      showRightPanel: true,
      externalInspectorTab: 'optimizer',
      liveSyncEnabled: true,
      liveSyncConnected: false,
      liveSnapshot: null,
      isSimulatingPhysics: false,
      fps: 60,
      activeToolsCount: TS_MCP_TOOLS_COUNT,
      fitTrigger: 1,
      activeWindowsArtifactUrl: null,
      hasCompiledStlMapping: true,
      useCompiledRustStl: false,
      mcpHistory: [],
      isHoleModalOpen: false,
      isHelixModalOpen: false,
      isHelpOpen: false,
      toastBanner: null,
      sceneBundle,
      viewportDisplayActions: displayActions,
      viewportCallbacks: { onFpsUpdate: noop, onRegisterCapture: noop },
      physicsBundle: { isSimulating: false, onToggle: noop, onReset: noop, onStep: noop },
      feaBundle,
      destructionBundle: {
        subMode: 'kinematics',
        onChangeSubMode: noop,
        bake: bakeState,
        visual: visualState,
        playback: playbackState,
        actions: destructionActions,
      },
      destructionBakeState: bakeState,
      destructionPlaybackState: playbackState,
      destructionVisualState: visualState,
      destructionActions,
      viewportDestructionProps: {
        cache: null,
        frameIndex: 0,
        visual: visualState,
        onChangeFieldMode: noop,
        onChangeDeformScale: noop,
      },
      rustBridgeBundle: {
        connected: false,
        endpointUrl: '',
        isProbing: false,
        accuracyLevel: 'standard',
        onChangeAccuracyLevel: noop,
        onConnectServer: asyncNoop,
      },
      sculptingBundle: {
        config: DEFAULT_SCULPT_BRUSH_CONFIG,
        canUndo: false,
        canRedo: false,
        strokeCount: 0,
        onChangeConfig: noop,
        onSelectBrush: noop,
        onChangeSymmetry: noop,
        onChangeDyntopo: noop,
        onSubdivideMesh: noop,
        onCreateClayPreset: noop,
        onCommitStroke: noop,
        onUndoStroke: noop,
        onRedoStroke: noop,
      },
      referenceViewsBundle,
      captureFnRef: dummyRef,
      onSelectWorkbench: noop,
      onSelectPresetFromDropdown: asyncNoop,
      onSelectPresetDirect: noop,
      onChangeQuality: noop,
      onImportStlFile: noop,
      onLoadNativeStlUrl: asyncNoop,
      onToggleLeftPanel: noop,
      onToggleRightPanel: noop,
      onSwitchToPreviewWindow: noop,
      onOpenHelp: noop,
      onCloseHelp: noop,
      onToggleLiveSync: asyncNoop,
      onExecuteMcpTool: noop,
      onAddPrimitive: noop,
      onOpenCutHoleModal: noop,
      onCloseCutHoleModal: noop,
      onSubmitCutHole: noop,
      onOpenHelicalModal: noop,
      onCloseHelicalModal: noop,
      onSubmitCutHelix: noop,
      onApplyTwoHoleCsgChain: noop,
      onToggleRustStlSource: noop,
      onSelectPart: noop,
      onTogglePartVisibility: noop,
      onUpdateDagNodeParams: noop,
      onToggleDagNode: noop,
      onDeleteDagNode: noop,
      onAssignMaterial: noop,
      onDefineMaterial: noop,
      onUpdateJointMotor: noop,
      onAddJoint: noop,
      onDeleteJoint: noop,
      showToast: noop,
    })
  );
  assert.match(studioHtml, /Моделирование/);
  assert.match(studioHtml, /V8 Racing Piston/);

  const appHtml = renderToStaticMarkup(React.createElement(App));
  assert.match(appHtml, /MCP-CAD/);
  assert.match(appHtml, /Студия/);
});

test('P5-T116: CadLeftSidebar custom material ID generation transliterates non-ASCII names and avoids collisions', () => {
  // 1. Slugification with ASCII, Cyrillic transliteration, accented Latin, and deterministic fallback
  assert.equal(slugifyMaterialName('Inconel 718'), 'inconel_718');
  assert.equal(slugifyMaterialName('Свой сплав'), 'svoy_splav');
  assert.equal(slugifyMaterialName('Титан ВТ6'), 'titan_vt6');
  assert.equal(slugifyMaterialName('Acier Trempé №1'), 'acier_trempe_no1');
  assert.equal(slugifyMaterialName('!!!'), 'alloy');
  assert.equal(slugifyMaterialName('   '), 'alloy');
  assert.equal(slugifyMaterialName('合金'), 'alloy');

  // 2. Collision-free ID generation against existing materials (case-insensitive)
  assert.equal(generateUniqueCustomMaterialId('Inconel 718', DEFAULT_MATERIALS), 'custom_inconel_718');
  assert.equal(
    generateUniqueCustomMaterialId('Inconel 718', [
      ...DEFAULT_MATERIALS,
      { id: 'custom_inconel_718' },
      { id: 'CUSTOM_INCONEL_718_2' },
    ]),
    'custom_inconel_718_3'
  );
  assert.equal(
    generateUniqueCustomMaterialId('Свой сплав', [{ id: 'custom_svoy_splav' }]),
    'custom_svoy_splav_2'
  );
  assert.equal(
    generateUniqueCustomMaterialId('合金', [{ id: 'custom_alloy' }]),
    'custom_alloy_2'
  );

  // 3. Rapid sequential creations in buildCustomMaterialSpec never collide
  const mats = [...DEFAULT_MATERIALS];
  const seenIds = new Set(mats.map((m) => m.id));
  for (let i = 0; i < 30; i += 1) {
    const spec = buildCustomMaterialSpec({
      name: i % 3 === 0 ? 'Inconel 718' : i % 3 === 1 ? 'Свой сплав' : '合金',
      density: 8190,
      youngsModulusGpa: 200,
      poissonsRatio: 0.29,
      yieldStrengthMpa: 1035,
      colorHex: '#8b95a5',
      existingMaterials: mats,
    });
    assert.equal(seenIds.has(spec.id), false, `Duplicate material ID: ${spec.id}`);
    assert.doesNotMatch(spec.id, /^custom___/);
    seenIds.add(spec.id);
    mats.push(spec);
  }
  assert.equal(seenIds.size, DEFAULT_MATERIALS.length + 30);

  // 4. Whitespace name falls back cleanly to 'Свой сплав' and NaN numbers clamp safely
  const blankNameSpec = buildCustomMaterialSpec({
    name: '   ',
    density: Number.NaN,
    youngsModulusGpa: Number.NaN,
    poissonsRatio: 0.8,
    yieldStrengthMpa: 0,
    colorHex: '#123456',
    existingMaterials: DEFAULT_MATERIALS,
  });
  assert.equal(blankNameSpec.name, 'Свой сплав');
  assert.equal(blankNameSpec.id, 'custom_svoy_splav');
  assert.equal(blankNameSpec.density, 7850);
  assert.equal(blankNameSpec.youngsModulus, 200e9);
  assert.equal(blankNameSpec.poissonsRatio, 0.49);
  assert.equal(blankNameSpec.yieldStrength, 1e6);

  // 5. Static check: CadLeftSidebar no longer truncates Date.now() to 3 digits for custom material IDs
  const leftSidebarSrc = fs.readFileSync(
    path.join(process.cwd(), 'src', 'components', 'CadLeftSidebar.tsx'),
    'utf-8'
  );
  assert.doesNotMatch(leftSidebarSrc, /Date\.now\(\)\.toString\(\)\.slice\(-3\)/);
});
