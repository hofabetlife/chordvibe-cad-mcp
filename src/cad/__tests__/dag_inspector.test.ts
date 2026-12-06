import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import {
  buildDagInspectorEntries,
  cloneDagNodeParams,
  formatMeshGeometrySummary,
  formatSafeDagParamValue,
  isBinaryMeshGeometry,
} from '../dag_inspector';
import { createBoxMesh } from '../primitives';
import {
  RUST_MCP_TOOLS_COUNT,
  buildStandaloneNativeStlPart,
} from '../native_bridge';

describe('DAG Node Inspector Parameter Formatting (P5-T42)', () => {
  it('replaces stl_import params.mesh and boolean params.tool_mesh with compact summaries without JSON.stringify dumps', () => {
    const cubeMesh = createBoxMesh(0.1, 0.1, 0.1, 7850);
    const stlPart = buildStandaloneNativeStlPart(
      '/output/test_cube.stl',
      'Test Cube',
      cubeMesh,
      'steel_1045',
      'test_cube'
    );
    const stlNode = stlPart.dag[0];
    assert.equal(stlNode.type, 'stl_import');
    assert.ok(isBinaryMeshGeometry(stlNode.params.mesh));

    const entries = buildDagInspectorEntries(stlNode.params);
    assert.equal(entries.length, 3);
    assert.deepEqual(entries[0], {
      kind: 'readonly',
      key: 'file_path',
      displayValue: '"/output/test_cube.stl"',
    });
    assert.deepEqual(entries[1], {
      kind: 'number',
      key: 'triangles',
      value: cubeMesh.triangleCount,
    });
    assert.equal(entries[2].kind, 'mesh_summary');
    if (entries[2].kind === 'mesh_summary') {
      assert.equal(entries[2].key, 'mesh');
      assert.equal(
        entries[2].summary,
        `${cubeMesh.triangleCount}Δ · ${cubeMesh.vertexCount}V`
      );
      assert.equal(entries[2].triangleCount, cubeMesh.triangleCount);
      assert.equal(entries[2].vertexCount, cubeMesh.vertexCount);
      assert.ok(!entries[2].summary.includes('vertices'));
      assert.ok(!entries[2].summary.includes('{"0"'));
    }

    // Boolean tool_mesh is also summarized cleanly instead of dumping typed arrays
    const boolEntries = buildDagInspectorEntries({
      tool_part_id: 'cutter_1',
      tool_mesh: cubeMesh,
    });
    assert.equal(boolEntries.length, 2);
    assert.deepEqual(boolEntries[0], {
      kind: 'readonly',
      key: 'tool_part_id',
      displayValue: '"cutter_1"',
    });
    assert.equal(boolEntries[1].kind, 'mesh_summary');
    if (boolEntries[1].kind === 'mesh_summary') {
      assert.equal(boolEntries[1].key, 'tool_mesh');
      assert.equal(
        boolEntries[1].summary,
        `${cubeMesh.triangleCount}Δ · ${cubeMesh.vertexCount}V`
      );
    }
  });

  it('guards raw TypedArrays and nested MeshGeometryData against JSON.stringify dumps', () => {
    const rawVec = new Float32Array([1, 2, 3, 4, 5, 6]);
    assert.equal(formatSafeDagParamValue(rawVec), 'Float32Array[6]');

    const cubeMesh = createBoxMesh(0.05, 0.05, 0.05, 2700);
    const nested = formatSafeDagParamValue({
      label: 'cached',
      snapshot: cubeMesh,
      raw: rawVec,
    });
    assert.ok(
      nested.includes(`[Mesh ${cubeMesh.triangleCount}Δ · ${cubeMesh.vertexCount}V]`)
    );
    assert.ok(nested.includes('[Float32Array(6)]'));
    assert.ok(!nested.includes('"0":'));
  });

  it('preserves standard number, vec3, boolean, and string params and skips null/undefined binary buffers', () => {
    const entries = buildDagInspectorEntries({
      width: 0.08,
      position: [0.01, -0.02, 0.03],
      through: true,
      profile_type: 'metric_60',
      mesh: null,
      unused: undefined,
    });

    assert.deepEqual(entries, [
      { kind: 'number', key: 'width', value: 0.08 },
      { kind: 'vec3', key: 'position', value: [0.01, -0.02, 0.03] },
      { kind: 'readonly', key: 'through', displayValue: 'true' },
      { kind: 'readonly', key: 'profile_type', displayValue: '"metric_60"' },
    ]);
  });

  it('skips all null optional DAG parameters such as position and rotation_deg (P5-T118)', () => {
    const entries = buildDagInspectorEntries({
      width: 0.08,
      height: 0,
      depth: 0.04,
      position: null,
      rotation_deg: null,
      axis: null,
      through: false,
      tool_mesh: null,
      unused: undefined,
    });

    assert.deepEqual(entries, [
      { kind: 'number', key: 'width', value: 0.08 },
      { kind: 'number', key: 'height', value: 0 },
      { kind: 'number', key: 'depth', value: 0.04 },
      { kind: 'readonly', key: 'through', displayValue: 'false' },
    ]);
  });

  it('derives triangle and vertex counts from typed-array lengths when metadata counts are absent', () => {
    const minimalMesh = {
      vertices: new Float32Array(27), // 9 vertices
      indices: new Uint32Array(9), // 3 triangles
    };
    assert.equal(isBinaryMeshGeometry(minimalMesh), true);
    const info = formatMeshGeometrySummary(minimalMesh);
    assert.ok(info);
    assert.equal(info.triangleCount, 3);
    assert.equal(info.vertexCount, 9);
    assert.equal(info.summary, '3Δ · 9V');
  });

  it('guards non-finite numbers and plain-object corrupted mesh params safely', () => {
    const entries = buildDagInspectorEntries({
      broken_num: Number.NaN,
      broken_vec: [1, Number.POSITIVE_INFINITY, 3],
      mesh: { vertices: { '0': 0.1, '1': 0.2 }, triangleCount: 12, vertexCount: 24 },
    });

    assert.equal(entries.length, 3);
    assert.equal(entries[0].kind, 'readonly');
    assert.equal(entries[1].kind, 'readonly');
    assert.deepEqual(entries[2], {
      kind: 'mesh_summary',
      key: 'mesh',
      summary: '12Δ · 24V',
      title: 'Внутренний буфер сетки: 12 треуг., 24 верш.',
      triangleCount: 12,
      vertexCount: 24,
    });
  });

  it('verifies CadLeftSidebar and CadRightSidebar UI contracts for P5-T42', () => {
    const leftSrc = fs.readFileSync(
      path.resolve(process.cwd(), 'src/components/CadLeftSidebar.tsx'),
      'utf8'
    );
    const rightSrc = fs.readFileSync(
      path.resolve(process.cwd(), 'src/components/CadRightSidebar.tsx'),
      'utf8'
    );

    assert.ok(
      leftSrc.includes('buildDagInspectorEntries(node.params)'),
      'CadLeftSidebar must render node.params via buildDagInspectorEntries'
    );
    assert.ok(
      !leftSrc.includes('{JSON.stringify(val)}'),
      'CadLeftSidebar must not dump raw node.params values via JSON.stringify(val)'
    );

    assert.equal(RUST_MCP_TOOLS_COUNT, 45);
    assert.ok(
      rightSrc.includes("import { RUST_MCP_TOOLS_COUNT } from '../cad/native_bridge';"),
      'CadRightSidebar must import RUST_MCP_TOOLS_COUNT from native_bridge'
    );
    assert.ok(
      rightSrc.includes('({RUST_MCP_TOOLS_COUNT} Rust)'),
      'CadRightSidebar must interpolate RUST_MCP_TOOLS_COUNT instead of hardcoding 41 Rust'
    );
    assert.ok(
      !rightSrc.includes('(41 Rust)'),
      'CadRightSidebar must not contain stale hardcoded (41 Rust) counter'
    );
  });

  it('cloneDagNodeParams preserves TypedArray buffers and MeshGeometryData while deep-cloning plain objects/arrays (P5-T67)', () => {
    const stlMesh = createBoxMesh(0.08, 0.05, 0.04, 7850);
    const toolMesh = createBoxMesh(0.02, 0.02, 0.06, 7850);
    const extraTyped = new Float32Array([1.5, -2.5, 3.5]);
    const sourceParams = {
      mesh: stlMesh,
      tool_mesh: toolMesh,
      translation: [0.01, 0.02, 0.03],
      profile: [
        [0.01, -0.02],
        [0.02, 0.02],
      ],
      nested: {
        weights: extraTyped,
        meta: { label: 'orig' },
      },
      omitted: undefined,
    };

    const cloned = cloneDagNodeParams(sourceParams);
    assert.ok(cloned.mesh.vertices instanceof Float32Array);
    assert.ok(cloned.mesh.normals instanceof Float32Array);
    assert.ok(cloned.mesh.indices instanceof Uint32Array);
    assert.equal(cloned.mesh.vertices, stlMesh.vertices);

    assert.ok(cloned.tool_mesh.vertices instanceof Float32Array);
    assert.ok(cloned.tool_mesh.normals instanceof Float32Array);
    assert.ok(cloned.tool_mesh.indices instanceof Uint32Array);
    assert.equal(cloned.tool_mesh.indices, toolMesh.indices);

    assert.ok(cloned.nested.weights instanceof Float32Array);
    assert.equal(cloned.nested.weights, extraTyped);
    assert.equal('omitted' in cloned, false);

    // Plain arrays and objects must be deep-cloned so mutating cloned does not mutate source
    cloned.translation[0] = 999;
    cloned.profile[0][0] = 999;
    cloned.nested.meta.label = 'mutated';
    assert.equal(sourceParams.translation[0], 0.01);
    assert.equal(sourceParams.profile[0][0], 0.01);
    assert.equal(sourceParams.nested.meta.label, 'orig');

    const optimizerSrc = fs.readFileSync(
      path.resolve(process.cwd(), 'src/cad/query_optimizer.ts'),
      'utf8'
    );
    assert.ok(
      !optimizerSrc.includes('JSON.parse(JSON.stringify'),
      'src/cad/query_optimizer.ts must not use JSON.parse(JSON.stringify(...)) to clone DAG params'
    );
    assert.ok(
      optimizerSrc.includes('cloneDagNodeParams'),
      'src/cad/query_optimizer.ts must use cloneDagNodeParams'
    );
  });
});

