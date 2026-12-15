import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { LiveSyncStore, isSafeLivePartId } from '../live_sync_store';

function makeMinimalBinaryStl(triCount = 1): Buffer {
  const buf = Buffer.alloc(84 + triCount * 50, 0);
  buf.write('MCP-CAD TEST STL', 0, 'ascii');
  buf.writeUInt32LE(triCount, 80);
  // Triangle 0 vertices: (0,0,0), (1,0,0), (0,1,0)
  buf.writeFloatLE(0, 84 + 12);
  buf.writeFloatLE(0, 84 + 16);
  buf.writeFloatLE(0, 84 + 20);
  buf.writeFloatLE(1, 84 + 24);
  buf.writeFloatLE(0, 84 + 28);
  buf.writeFloatLE(0, 84 + 32);
  buf.writeFloatLE(0, 84 + 36);
  buf.writeFloatLE(1, 84 + 40);
  buf.writeFloatLE(0, 84 + 44);
  return buf;
}

test('LiveSyncStore handles empty state, pushSnapshot, STL streaming, heartbeat, and clear', () => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), 'mcp-live-store-test-'));
  const tempLive = path.join(root, 'os_temp_live');
  const legacyStl = path.join(root, 'output', '_mcp_preview_live.stl');

  try {
    const store = new LiveSyncStore({
      workspaceRoot: root,
      tempLiveDir: tempLive,
      legacyStlPath: legacyStl,
    });

    const empty = store.readCurrentScene();
    assert.equal(empty.active, false);
    assert.equal(empty.sourceKind, 'none');
    assert.equal(empty.snapshot, null);

    let updateCount = 0;
    let clearCount = 0;
    store.on('update', () => {
      updateCount += 1;
    });
    store.on('clear', () => {
      clearCount += 1;
    });

    const stlBuf = makeMinimalBinaryStl(2);
    const pushed = store.pushSnapshot({
      source: 'test_agent',
      timestamp_ms: 1_700_000_000_000,
      last_tool: {
        tool_name: 'add_feature_primitive',
        status: 'success',
        summary: 'Created coil spring',
        timestamp_ms: 1_700_000_000_000,
        duration_ms: 8.5,
      },
      parts: [
        {
          id: 'spring_1',
          name: 'Coil Spring',
          triangle_count: 2,
          vertex_count: 6,
          stl_base64: stlBuf.toString('base64'),
          dag: [
            {
              id: 'n1',
              name: 'Helix',
              op_type: 'helix',
              enabled: true,
              params: { helix_radius: 0.0175 },
            },
          ],
        },
      ],
    });

    assert.equal(pushed.parts.length, 1);
    assert.equal(updateCount, 1);

    const active = store.readCurrentScene();
    assert.equal(active.active, true);
    assert.equal(active.sourceKind, 'manifest');
    assert.equal(active.snapshot?.parts[0].id, 'spring_1');

    const loadedStl = store.readPartStlBuffer('spring_1');
    assert.ok(loadedStl);
    assert.equal(loadedStl.byteLength, stlBuf.byteLength);

    // Path traversal rejection
    assert.equal(isSafeLivePartId('../etc/passwd'), false);
    assert.equal(isSafeLivePartId('spring..1'), false);
    assert.equal(store.readPartStlBuffer('../scene'), null);

    // Heartbeat file written to both workspace and temp dirs
    store.writeStudioHeartbeat(2);
    const hbPath = path.join(store.getWorkspaceLiveDir(), 'studio_heartbeat.json');
    assert.equal(fs.existsSync(hbPath), true);
    const hb = JSON.parse(fs.readFileSync(hbPath, 'utf8'));
    assert.equal(hb.connected_clients, 2);

    // Clear removes scene and emits clear event
    store.clearSnapshot(true);
    assert.equal(clearCount, 1);
    assert.equal(store.readCurrentScene().active, false);
  } finally {
    fs.rmSync(root, { recursive: true, force: true });
  }
});

test('LiveSyncStore falls back to legacy output/_mcp_preview_live.stl and picks freshest source across directories', () => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), 'mcp-live-legacy-test-'));
  const tempLive = path.join(root, 'os_temp_live');
  const legacyStl = path.join(root, 'output', '_mcp_preview_live.stl');

  try {
    fs.mkdirSync(path.dirname(legacyStl), { recursive: true });
    const legacyBuf = makeMinimalBinaryStl(3);
    fs.writeFileSync(legacyStl, legacyBuf);

    const store = new LiveSyncStore({
      workspaceRoot: root,
      tempLiveDir: tempLive,
      legacyStlPath: legacyStl,
    });

    const fromLegacy = store.readCurrentScene();
    assert.equal(fromLegacy.active, true);
    assert.equal(fromLegacy.sourceKind, 'legacy_stl');
    assert.equal(fromLegacy.snapshot?.parts[0].id, 'mcp_preview_live');
    assert.equal(fromLegacy.snapshot?.parts[0].triangle_count, 3);

    const legacyBytes = store.readPartStlBuffer('mcp_preview_live');
    assert.ok(legacyBytes);
    assert.equal(legacyBytes.byteLength, legacyBuf.byteLength);

    // Now write a fresher manifest into tempLiveDir ONLY (simulating Antigravity spawned from arbitrary CWD)
    fs.mkdirSync(path.join(tempLive, 'parts'), { recursive: true });
    const newerStl = makeMinimalBinaryStl(5);
    fs.writeFileSync(path.join(tempLive, 'parts', 'gear_from_temp.stl'), newerStl);
    const newerTs = Date.now() + 60_000;
    fs.writeFileSync(
      path.join(tempLive, 'scene.json'),
      JSON.stringify({
        schema_version: '1.0.0',
        revision: 7,
        timestamp_ms: newerTs,
        pid: 4242,
        source: 'stdio',
        length_unit: 'm',
        recent_tools: [],
        parts: [
          {
            id: 'gear_from_temp',
            safe_id: 'gear_from_temp',
            name: 'Gear From Temp',
            revision: 1,
            is_fixed: false,
            material: {
              name: 'steel_carbon_aisi1045',
              youngs_modulus_gpa: 205,
              poissons_ratio: 0.29,
              yield_strength_mpa: 350,
              density_kg_m3: 7850,
              failure_mode: 'ductile',
            },
            triangle_count: 5,
            vertex_count: 15,
            volume_m3: 0.001,
            mass_kg: 7.85,
            bounding_box_m: [
              [0, 0, 0],
              [0.1, 0.1, 0.1],
            ],
            stl_file: 'parts/gear_from_temp.stl',
            dag: [],
          },
        ],
        joints: [],
      })
    );

    const freshest = store.readCurrentScene();
    assert.equal(freshest.active, true);
    assert.equal(freshest.sourceKind, 'manifest');
    assert.equal(freshest.snapshot?.parts[0].id, 'gear_from_temp');

    const tempStlBytes = store.readPartStlBuffer('gear_from_temp');
    assert.ok(tempStlBytes);
    assert.equal(tempStlBytes.byteLength, newerStl.byteLength);
  } finally {
    fs.rmSync(root, { recursive: true, force: true });
  }
});

test('LiveSyncStore streams coupled_progress and coupled_frames independently of scene.json', () => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), 'mcp-live-coupled-test-'));
  const tempLive = path.join(root, 'os_temp_live');
  const legacyStl = path.join(root, 'output', '_mcp_preview_live.stl');

  try {
    const store = new LiveSyncStore({
      workspaceRoot: root,
      tempLiveDir: tempLive,
      legacyStlPath: legacyStl,
    });

    let progressEvents = 0;
    let framesEvents = 0;
    let lastProgressPct = 0;
    let lastFrameCount = 0;

    store.on('coupled_progress', (p: { progress_pct: number }) => {
      progressEvents += 1;
      lastProgressPct = p.progress_pct;
    });
    store.on('coupled_frames', (f: { frame_count: number }) => {
      framesEvents += 1;
      lastFrameCount = f.frame_count;
    });

    // Stream step 1 (35% with 2 cached frames) without scene.json present yet
    store.pushCoupledSimProgress(
      {
        job_id: 'job_live_1',
        simulation_id: 'sim_live_1',
        state: 'running',
        accuracy_level: 'standard',
        part_ids: ['gear_1'],
        total_time_s: 0.1,
        current_time_s: 0.035,
        progress_pct: 35,
        step_count: 140,
        frame_count: 6,
        frames_cached: 2,
        latest_frame_index: 1,
        current_dt_s: 0.00025,
        bisections: 0,
        eroded_elements: 0,
        detached_fragments: 0,
        max_von_mises_mpa: 310,
        elapsed_ms: 3500,
        estimated_remaining_ms: 6500,
        stage_label: 'HHT-α FEM · шаг 140',
        updated_at_ms: 1_700_000_001_000,
      },
      {
        summary: { simulation_id: 'sim_live_1', duration_s: 0.1, frame_count: 2 },
        frames: [
          { simulation_id: 'sim_live_1', frame_index: 0, total_frames: 6, time_s: 0, parts: [] },
          { simulation_id: 'sim_live_1', frame_index: 1, total_frames: 6, time_s: 0.02, parts: [] },
        ],
      }
    );

    assert.equal(progressEvents, 1);
    assert.equal(framesEvents, 1);
    assert.equal(lastProgressPct, 35);
    assert.equal(lastFrameCount, 2);

    const readProg = store.readCoupledSimProgress();
    assert.ok(readProg);
    assert.equal(readProg.state, 'running');
    assert.equal(readProg.estimated_remaining_ms, 6500);

    // Standalone readCoupledSimJson works even when scene.json has not been written yet
    const readSim = store.readCoupledSimJson() as { frames?: unknown[] } | null;
    assert.ok(readSim);
    assert.equal(readSim.frames?.length, 2);

    // Clear cleans up coupled_sim_progress.json and coupled_sim.json
    store.clearSnapshot();
    assert.equal(store.readCoupledSimProgress(), null);
    assert.equal(store.readCoupledSimJson(), null);
  } finally {
    fs.rmSync(root, { recursive: true, force: true });
  }
});

test('LiveSyncStore.clearCoupledSimCache removes stale simulation files while preserving scene geometry', () => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), 'mcp-live-clear-coupled-test-'));
  const tempLive = path.join(root, 'os_temp_live');
  const legacyStl = path.join(root, 'output', '_mcp_preview_live.stl');

  try {
    const store = new LiveSyncStore({
      workspaceRoot: root,
      tempLiveDir: tempLive,
      legacyStlPath: legacyStl,
    });

    const stl = makeMinimalBinaryStl(3);
    store.pushSnapshot({
      parts: [
        {
          id: 'gear_left',
          name: 'Gear Left',
          triangle_count: 3,
          stl_base64: stl.toString('base64'),
        },
      ],
      coupled_simulation: {
        simulation_id: 'sim_old',
        accuracy_level: 'ultra',
        duration_s: 0.1,
        frame_count: 2,
        peak_von_mises_mpa: 120,
        peak_damage: 0,
        detached_fragments_count: 0,
        events_count: 0,
        data_file: 'coupled_sim.json',
      },
      coupled_sim_payload: {
        summary: { simulation_id: 'sim_old', duration_s: 0.1, frame_count: 2 },
        frames: [{ simulation_id: 'sim_old', frame_index: 0, total_frames: 2, time_s: 0, parts: [] }],
      },
    });

    assert.ok(store.readCoupledSimJson());
    assert.equal(store.readCurrentScene().snapshot?.coupled_simulation?.simulation_id, 'sim_old');

    const clearedFramesEvents: Array<{ active?: boolean; frame_count?: number }> = [];
    store.on('coupled_frames', (evt: { active?: boolean; frame_count?: number }) => {
      clearedFramesEvents.push(evt);
    });

    store.clearCoupledSimCache();

    // Coupled simulation payload is cleared, emitted as inactive, and stripped from scene metadata
    assert.equal(store.readCoupledSimJson(), null);
    assert.equal(store.readCoupledSimProgress(), null);
    assert.equal(clearedFramesEvents.length, 1);
    assert.equal(clearedFramesEvents[0]?.active, false);
    assert.equal(clearedFramesEvents[0]?.frame_count, 0);

    // Scene geometry and STL remain intact
    const sceneAfter = store.readCurrentScene();
    assert.equal(sceneAfter.active, true);
    assert.equal(sceneAfter.snapshot?.parts.length, 1);
    assert.equal(sceneAfter.snapshot?.coupled_simulation, null);
    assert.ok(store.readPartStlBuffer('gear_left'));
  } finally {
    fs.rmSync(root, { recursive: true, force: true });
  }
});

test('LiveSyncStore reads and cleans up per-part .fea.json field payloads safely', () => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), 'mcp-live-fea-store-test-'));
  const tempLive = path.join(root, 'os_temp_live');
  const legacyStl = path.join(root, 'output', '_mcp_preview_live.stl');

  try {
    const store = new LiveSyncStore({
      workspaceRoot: root,
      tempLiveDir: tempLive,
      legacyStlPath: legacyStl,
    });

    const stl = makeMinimalBinaryStl(1);
    store.pushSnapshot({
      parts: [
        {
          id: 'plate_1',
          name: 'Plate 1',
          triangle_count: 1,
          stl_base64: stl.toString('base64'),
          fea_file: 'parts/plate_1.fea.json',
        },
      ],
    });

    const feaPath = path.join(store.getWorkspaceLiveDir(), 'parts', 'plate_1.fea.json');
    fs.mkdirSync(path.dirname(feaPath), { recursive: true });
    fs.writeFileSync(
      feaPath,
      JSON.stringify({
        part_id: 'plate_1',
        max_von_mises_mpa: 113.56,
        positions: [0, 0, 0, 1, 0, 0, 0, 1, 0],
        normals: [0, 0, 1, 0, 0, 1, 0, 0, 1],
        indices: [0, 1, 2],
        vertex_stress_mpa: [0, 50, 113.56],
        vertex_displacements_m: [0, 0, 0, 0, 0, 0, 0, 0, 0],
      })
    );

    const loaded = store.readPartFeaField('plate_1') as { max_von_mises_mpa?: number } | null;
    assert.ok(loaded);
    assert.equal(loaded.max_von_mises_mpa, 113.56);
    assert.equal(store.readPartFeaField('../scene'), null);

    store.clearSnapshot(true);
    assert.equal(fs.existsSync(feaPath), false);
    assert.equal(store.readPartFeaField('plate_1'), null);
  } finally {
    fs.rmSync(root, { recursive: true, force: true });
  }
});

