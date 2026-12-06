import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { describe, it } from 'node:test';

import {
  DEFAULT_RUST_MCP_PORT,
  buildUniqueTempStlPath,
  resolveConfinedStaticFile,
  resolveRustMcpPort,
  resolveServerHost,
} from '../server_security';
import {
  type EngineStateSnapshot,
  executeMcpToolOnEngineState,
} from '../../cad/mcp_dispatcher';
import { DEFAULT_MATERIALS } from '../../cad/materials';
import { loadCachedRustStlMesh } from '../../cad/native_bridge';

function createEmptyEngineState(): EngineStateSnapshot {
  return {
    parts: [],
    selectedPartId: '',
    joints: [],
    materials: DEFAULT_MATERIALS,
    feaResult: null,
    physicsFrames: [],
    quality: 'standard',
    renderMode: 'shaded',
  };
}

describe('Server security, port alignment, and asset confinement (P5-T86..P5-T90)', () => {
  it('P5-T86: resolves default Rust MCP port to 8080 and validates overrides', () => {
    assert.equal(DEFAULT_RUST_MCP_PORT, 8080);
    assert.equal(resolveRustMcpPort(undefined), 8080);
    assert.equal(resolveRustMcpPort(''), 8080);
    assert.equal(resolveRustMcpPort('8085'), 8085);
    assert.equal(resolveRustMcpPort('0'), 8080);
    assert.equal(resolveRustMcpPort('70000'), 8080);
    assert.equal(resolveRustMcpPort('not-a-port'), 8080);
  });

  it('P5-T88: defaults Express bind host to 127.0.0.1 locally and 0.0.0.0 in containers', () => {
    assert.equal(resolveServerHost({}), '127.0.0.1');
    assert.equal(resolveServerHost({ K_SERVICE: 'studio-dev' }), '0.0.0.0');
    assert.equal(resolveServerHost({ DOCKER: '1' }), '0.0.0.0');
    assert.equal(resolveServerHost({ HOST: '127.0.0.1', K_SERVICE: 'studio-dev' }), '127.0.0.1');
  });

  it('P5-T87: confines /output and /qa/artifacts paths strictly inside base directory', () => {
    const baseDir = path.resolve('/tmp/mcp-cad-test-base/output');
    const valid = resolveConfinedStaticFile(baseDir, 'spur_gear.stl');
    assert.equal(valid, path.resolve(baseDir, 'spur_gear.stl'));

    const nested = resolveConfinedStaticFile(baseDir, 'subdir/render.png');
    assert.equal(nested, path.resolve(baseDir, 'subdir', 'render.png'));

    assert.equal(resolveConfinedStaticFile(baseDir, '../package.json'), null);
    assert.equal(resolveConfinedStaticFile(baseDir, '%2e%2e/package.json'), null);
    assert.equal(resolveConfinedStaticFile(baseDir, 'a/../../etc/passwd'), null);
    assert.equal(resolveConfinedStaticFile(baseDir, 'bad\0.stl'), null);
    assert.equal(resolveConfinedStaticFile(baseDir, 'a\\..\\secret.stl'), null);
    assert.equal(resolveConfinedStaticFile(baseDir, ''), null);
  });

  it('P5-T88: generates unique temporary STL paths strictly inside workspace .mcp-cad-tmp', () => {
    const root = path.resolve('/tmp/mcp-cad-workspace');
    const a = buildUniqueTempStlPath(root, 'gear_1');
    const b = buildUniqueTempStlPath(root, 'gear_1');
    assert.notEqual(a, b, 'Concurrent requests for the same partId must get unique temp files');
    assert.ok(a.startsWith(path.resolve(root, '.mcp-cad-tmp') + path.sep));
    assert.ok(a.endsWith('.stl'));

    const sanitized = buildUniqueTempStlPath(root, '../../etc/passwd');
    assert.ok(sanitized.startsWith(path.resolve(root, '.mcp-cad-tmp') + path.sep));
    assert.ok(!sanitized.includes('..'));
  });

  it('P5-T87: loadCachedRustStlMesh rejects HTML fallback responses cleanly', async () => {
    const originalFetch = globalThis.fetch;
    globalThis.fetch = (async () =>
      new Response('<!doctype html><html><body>SPA</body></html>', {
        status: 200,
        headers: { 'Content-Type': 'text/html; charset=utf-8' },
      })) as typeof fetch;

    try {
      await assert.rejects(
        () => loadCachedRustStlMesh('/output/nonexistent_html_test.stl', 7850),
        /STL file not found.*HTML/i
      );
    } finally {
      globalThis.fetch = originalFetch;
    }
  });

  it('P5-T89: TS capture_viewport and get_fea_heatmap_image reject dimensions > 4096 or <= 0', () => {
    const s0 = createEmptyEngineState();
    const s1 = executeMcpToolOnEngineState(s0, 'create_part', {
      part_id: 'box_1',
      name: 'Box',
    }).nextState;
    const s2 = executeMcpToolOnEngineState(s1, 'add_feature_primitive', {
      part_id: 'box_1',
      primitive_type: 'box',
      width: 20,
      height: 20,
      depth: 20,
    }).nextState;

    assert.throws(
      () =>
        executeMcpToolOnEngineState(s2, 'capture_viewport', {
          width: 4097,
          height: 600,
        }),
      /between 1 and 4096/
    );
    assert.throws(
      () =>
        executeMcpToolOnEngineState(s2, 'get_fea_heatmap_image', {
          part_id: 'box_1',
          width: 800,
          height: 10000,
        }),
      /between 1 and 4096/
    );
  });

  it('P5-T86..P5-T90: static contract verification on server.ts, App.tsx, and Rust security modules', () => {
    const repoRoot = process.cwd();
    const serverTs = fs.readFileSync(path.join(repoRoot, 'server.ts'), 'utf8');
    assert.ok(!serverTs.includes('/api/git/'), 'Unused /api/git/* routes must be removed');
    assert.ok(!serverTs.includes('/api/rust/test'), 'Unused /api/rust/test route must be removed');
    assert.ok(!serverTs.includes('hofabetlife'), 'Personal GitHub identity must not exist in server.ts');
    assert.ok(!serverTs.includes('|| 8081'), 'Legacy port 8081 fallback must be removed');

    const uiPresetSources = [
      'src/App.tsx',
      'src/components/PreviewWindowView.tsx',
      'src/components/StudioIdeView.tsx',
      'src/hooks/useScenePresets.ts',
      'src/cad/scene_presets.ts',
    ];
    for (const relPath of uiPresetSources) {
      const content = fs.readFileSync(path.join(repoRoot, relPath), 'utf8');
      assert.ok(
        !content.includes('raw_stl_spur_gear'),
        `Static raw_stl_* presets must be removed from ${relPath}`
      );
    }

    const sseRs = fs.readFileSync(
      path.join(repoRoot, 'crates/mcp-cad-server/src/sse.rs'),
      'utf8'
    );
    assert.ok(
      !sseRs.includes('CorsLayer::permissive()'),
      'CorsLayer::permissive() must not remain in sse.rs'
    );
  });
});
