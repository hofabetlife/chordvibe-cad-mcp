import test from 'node:test';
import assert from 'node:assert/strict';
import {
  buildFallbackProjectFileFromStudio,
  parseStudioWorkspaceSession,
  pickFreshestStudioSession,
  type StudioWorkspaceSession,
} from '../project_persistence.ts';
import { DEFAULT_MATERIALS } from '../materials.ts';
import { createEmptyMeshGeometry } from '../mesh_metrics.ts';
import { EMPTY_SCENE_PRESET_ID } from '../live_sync_adapter.ts';
import { buildScenePresetData } from '../scene_presets.ts';

test('parseStudioWorkspaceSession validates fields and applies safe defaults', () => {
  assert.equal(parseStudioWorkspaceSession(null), null);
  assert.equal(parseStudioWorkspaceSession({ version: 99 }), null);

  const parsed = parseStudioWorkspaceSession({
    version: 1,
    savedAtMs: 1700000000000,
    uiMode: 'studio_ide',
    activeWorkbench: 'fea',
    activePreset: 'bracket_fea',
    quality: 'fine',
    renderMode: 'fea_heatmap',
    projectionMode: 'orthographic',
    viewportLayout: 'quad',
    showCadEdges: true,
    showReferenceGrid: true,
    selectedPartId: 'bracket_1',
    liveSyncEnabled: false,
    destructionFieldMode: 'damage',
    destructionFrame: 12.9,
  });

  assert.ok(parsed);
  assert.equal(parsed.uiMode, 'studio_ide');
  assert.equal(parsed.activeWorkbench, 'fea');
  assert.equal(parsed.activePreset, 'bracket_fea');
  assert.equal(parsed.quality, 'fine');
  assert.equal(parsed.renderMode, 'fea_heatmap');
  assert.equal(parsed.projectionMode, 'orthographic');
  assert.equal(parsed.viewportLayout, 'quad');
  assert.equal(parsed.showCadEdges, true);
  assert.equal(parsed.showReferenceGrid, true);
  assert.equal(parsed.selectedPartId, 'bracket_1');
  assert.equal(parsed.liveSyncEnabled, false);
  assert.equal(parsed.destructionFieldMode, 'damage');
  assert.equal(parsed.destructionFrame, 12);
});

test('pickFreshestStudioSession selects newer timestamp between local and server', () => {
  const older: StudioWorkspaceSession = {
    version: 1,
    savedAtMs: 1000,
    uiMode: 'windows_preview',
    activeWorkbench: 'modeling',
    activePreset: 'v8_piston',
    quality: 'standard',
    renderMode: 'shaded',
    projectionMode: 'perspective',
    viewportLayout: 'single',
    showCadEdges: false,
    showReferenceGrid: false,
    selectedPartId: 'p1',
    liveSyncEnabled: true,
  };
  const newer: StudioWorkspaceSession = {
    ...older,
    savedAtMs: 2000,
    uiMode: 'studio_ide',
    activeWorkbench: 'simulation',
    selectedPartId: 'p2',
  };

  assert.equal(pickFreshestStudioSession(older, newer)?.selectedPartId, 'p2');
  assert.equal(pickFreshestStudioSession(newer, older)?.selectedPartId, 'p2');
  assert.equal(pickFreshestStudioSession(older, null)?.selectedPartId, 'p1');
  assert.equal(pickFreshestStudioSession(null, newer)?.selectedPartId, 'p2');
});

test('buildFallbackProjectFileFromStudio produces schema_version 1.0.0 project JSON', () => {
  const proj = buildFallbackProjectFileFromStudio({
    projectName: 'Offline Bracket',
    parts: [
      {
        id: 'bracket_1',
        name: 'Bracket',
        materialId: DEFAULT_MATERIALS[0].id,
        dag: [
          {
            id: 'node_1',
            name: 'Base Box',
            type: 'box',
            enabled: true,
            params: { width: 0.1, height: 0.05, depth: 0.02 },
          },
        ],
        mesh: createEmptyMeshGeometry(),
        isFixed: true,
        visible: true,
        position: [0, 0, 0],
        rotation: [0, 0, 0],
        scale: [1, 1, 1],
      },
    ],
    materials: DEFAULT_MATERIALS,
    joints: [],
    feaResult: null,
    workspaceMeta: {
      uiMode: 'studio_ide',
      activeWorkbench: 'fea',
      selectedPartId: 'bracket_1',
    },
  });

  assert.equal(proj.schema_version, '1.0.0');
  assert.equal(proj.project, 'Offline Bracket');
  assert.equal(Array.isArray(proj.parts), true);
  assert.equal((proj.parts as unknown[]).length, 1);
  assert.deepEqual(
    (proj.workspace_meta as { selectedPartId: string }).selectedPartId,
    'bracket_1'
  );
});

test('EMPTY_SCENE_PRESET_ID builds an empty scene and persists in workspace session', () => {
  const emptyPreset = buildScenePresetData(
    EMPTY_SCENE_PRESET_ID,
    'standard',
    DEFAULT_MATERIALS
  );
  assert.ok(emptyPreset);
  assert.deepEqual(emptyPreset.parts, []);
  assert.equal(emptyPreset.selectedPartId, '');
  assert.deepEqual(emptyPreset.joints, []);
  assert.equal(emptyPreset.feaResult, null);
  assert.equal(emptyPreset.renderModeOverride, 'shaded');
  assert.equal(emptyPreset.simulationSubModeOverride, 'kinematics');
  assert.equal(emptyPreset.clearSculptStacks, true);

  const parsed = parseStudioWorkspaceSession({
    version: 1,
    savedAtMs: 1700000000000,
    uiMode: 'windows_preview',
    activeWorkbench: 'modeling',
    activePreset: EMPTY_SCENE_PRESET_ID,
    quality: 'standard',
    renderMode: 'shaded',
    projectionMode: 'perspective',
    viewportLayout: 'single',
    showCadEdges: false,
    showReferenceGrid: false,
    selectedPartId: '',
    liveSyncEnabled: true,
  });
  assert.ok(parsed);
  assert.equal(parsed.activePreset, EMPTY_SCENE_PRESET_ID);
  assert.equal(parsed.selectedPartId, '');
});
