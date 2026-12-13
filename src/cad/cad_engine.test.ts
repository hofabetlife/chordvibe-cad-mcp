import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import {
  DEFAULT_MATERIALS,
  MATERIALS_LIBRARY,
  getMaterialById,
  mergeRustMaterials,
  resolveMaterialAlias,
  resolveMaterialVisual,
} from './materials';
import {
  computeMeshMetrics,
  createEmptyMeshGeometry,
  parseStlBuffer,
  rescaleMeshForDensity,
} from './mesh_metrics';
import {
  DEFAULT_BRIDGE_STATUS,
  GOLDEN_WINDOWS_MAPPINGS,
  MCPM_BINARY_MAGIC,
  RUST_MCP_TOOLS_COUNT,
  TS_MCP_TOOLS_COUNT,
  appendPartWithUniqueId,
  appendUploadedStlPart,
  buildStandaloneNativeStlPart,
  buildUploadedStlPart,
  decodeMcpmMeshBuffer,
  getWindowsWgpuArtifactUrl,
  hydrateImportedStlPartInScene,
  resolveIndexedPartId,
  resolveNativeStlMaterialSpec,
  resolveUniquePartId,
} from './native_bridge';
import { DEFAULT_MCP_TOOLS_CATALOG } from './mcp_catalog_ui';
import {
  AI_UNOPTIMIZED_SCENARIOS,
  mapRustOptimizationReport,
} from './optimizer_scenarios';
import {
  DEFAULT_SCULPT_BRUSH_CONFIG,
  SCULPT_BRUSH_CATALOG,
  SCULPT_MATCAP_CATALOG,
  computeDyntopoEdgeThresholds,
} from './sculpt_ui_catalog';
import { buildPrimitivePart } from '../hooks/useScenePresets';
import { ENGINEERING_WORKBENCHES } from './workbenches';
import type { MeshGeometryData } from '../types/cad';

function makeTestBoxMesh(
  w = 0.04,
  h = 0.04,
  d = 0.04,
  density = 7850
): MeshGeometryData {
  const hw = w / 2;
  const hh = h / 2;
  const hd = d / 2;
  const vertices = new Float32Array([
    -hw, -hh, -hd, hw, -hh, -hd, hw, hh, -hd, -hw, hh, -hd,
    -hw, -hh, hd, hw, -hh, hd, hw, hh, hd, -hw, hh, hd,
  ]);
  const normals = new Float32Array(24);
  for (let i = 0; i < 8; i++) {
    const x = vertices[i * 3];
    const y = vertices[i * 3 + 1];
    const z = vertices[i * 3 + 2];
    const len = Math.hypot(x, y, z) || 1;
    normals[i * 3] = x / len;
    normals[i * 3 + 1] = y / len;
    normals[i * 3 + 2] = z / len;
  }
  const indices = new Uint32Array([
    0, 2, 1, 0, 3, 2,
    4, 5, 6, 4, 6, 7,
    0, 1, 5, 0, 5, 4,
    2, 3, 7, 2, 7, 6,
    0, 4, 7, 0, 7, 3,
    1, 2, 6, 1, 6, 5,
  ]);
  return computeMeshMetrics(vertices, normals, indices, density);
}

function buildBinaryStl(mesh: MeshGeometryData, headerText = 'test'): ArrayBuffer {
  const triCount = Math.floor(mesh.indices.length / 3);
  const buf = new ArrayBuffer(84 + triCount * 50);
  const view = new DataView(buf);
  for (let i = 0; i < Math.min(79, headerText.length); i++) {
    view.setUint8(i, headerText.charCodeAt(i));
  }
  view.setUint32(80, triCount, true);
  let off = 84;
  for (let t = 0; t < triCount; t++) {
    view.setFloat32(off, 0, true);
    view.setFloat32(off + 4, 0, true);
    view.setFloat32(off + 8, 1, true);
    off += 12;
    for (let v = 0; v < 3; v++) {
      const vi = mesh.indices[t * 3 + v] * 3;
      view.setFloat32(off, mesh.vertices[vi], true);
      view.setFloat32(off + 4, mesh.vertices[vi + 1], true);
      view.setFloat32(off + 8, mesh.vertices[vi + 2], true);
      off += 12;
    }
    off += 2;
  }
  return buf;
}

describe('Web Studio Thin Client Adapter & Bridge Suite', () => {
  it('resolves materials, aliases, PBR visuals, and merges Rust material definitions', () => {
    assert.ok(MATERIALS_LIBRARY.length >= 10);
    assert.equal(resolveMaterialAlias('aluminum_6061_t6'), 'alu_6061');
    assert.equal(resolveMaterialAlias('steel_carbon_aisi1045'), 'steel_1045');

    const alu = getMaterialById('aluminum_6061_t6', DEFAULT_MATERIALS);
    assert.equal(alu.id, 'alu_6061');
    assert.equal(alu.density, 2700);

    const visual = resolveMaterialVisual('brass_c360', DEFAULT_MATERIALS);
    assert.equal(visual.colorHex, '#d4af37');

    const merged = mergeRustMaterials(
      [
        {
          name: 'TiAl Custom',
          density_kg_m3: 4100,
          young_modulus_gpa: 165,
          poisson_ratio: 0.28,
          yield_strength_mpa: 620,
          failure_mode: 'ductile',
        },
      ],
      DEFAULT_MATERIALS
    );
    assert.equal(merged.length, DEFAULT_MATERIALS.length + 1);
    const custom = getMaterialById('tial_custom', merged);
    assert.equal(custom.density, 4100);
    assert.equal(custom.youngsModulus, 165e9);
  });

  it('computes mesh metrics, rescales density, parses binary STL, and decodes MCPM binary buffers', () => {
    const box = makeTestBoxMesh(0.1, 0.05, 0.02, 7850);
    assert.equal(box.isWatertight, true);
    assert.equal(box.boundaryEdgesCount, 0);
    assert.ok(Math.abs(box.volume - 0.0001) < 1e-7);

    const aluBox = rescaleMeshForDensity(box, 2700);
    assert.ok(Math.abs(aluBox.mass - 0.27) < 1e-4);

    const stlBuf = buildBinaryStl(box, 'test_box');
    const parsed = parseStlBuffer(stlBuf, 7850, 1.0);
    assert.equal(parsed.triangleCount, 12);
    assert.equal(parsed.isWatertight, true);

    // Pack an MCPM buffer and decode it
    const vCount = box.vertexCount;
    const iCount = box.indices.length;
    const mcpm = new ArrayBuffer(16 + vCount * 24 + iCount * 4);
    const view = new DataView(mcpm);
    view.setUint32(0, MCPM_BINARY_MAGIC, true);
    view.setUint32(4, vCount, true);
    view.setUint32(8, iCount, true);
    view.setUint32(12, 0, true);
    new Float32Array(mcpm, 16, vCount * 3).set(box.vertices);
    new Float32Array(mcpm, 16 + vCount * 12, vCount * 3).set(box.normals);
    new Uint32Array(mcpm, 16 + vCount * 24, iCount).set(box.indices);

    const decoded = decodeMcpmMeshBuffer(mcpm, 7850);
    assert.equal(decoded.triangleCount, 12);
    assert.equal(decoded.isWatertight, true);

    const empty = createEmptyMeshGeometry();
    assert.equal(empty.triangleCount, 0);
  });

  it('validates Windows WGPU mappings, STL part hydration, and unique ID generation', () => {
    assert.equal(
      getWindowsWgpuArtifactUrl('spur_gear', 'shaded'),
      '/qa/artifacts/spur_gear_hub_keyway_shaded.png'
    );
    assert.equal(
      getWindowsWgpuArtifactUrl('wheel_rim', 'normals'),
      '/qa/artifacts/wheel_rim_5spoke_normals.png'
    );
    assert.ok(GOLDEN_WINDOWS_MAPPINGS.v8_piston.stlUrl);
    assert.equal(DEFAULT_BRIDGE_STATUS.activeToolsCount, TS_MCP_TOOLS_COUNT);
    assert.equal(RUST_MCP_TOOLS_COUNT, 45);
    assert.ok(DEFAULT_MCP_TOOLS_CATALOG.length >= 35);
    assert.ok(ENGINEERING_WORKBENCHES.length >= 4);

    assert.equal(resolveUniquePartId('box', ['box', 'box_2']), 'box_3');
    assert.equal(resolveIndexedPartId('cylinder', ['cylinder_1'], 1), 'cylinder_2');

    const stlMeta = resolveNativeStlMaterialSpec('/output/car_rim.stl', DEFAULT_MATERIALS);
    assert.equal(stlMeta.materialId, 'alu_6061');
    assert.equal(stlMeta.density, 2700);

    const box = makeTestBoxMesh(0.05, 0.05, 0.05, 7850);
    const standalone = buildStandaloneNativeStlPart(
      '/output/spur_gear.stl',
      'Spur Gear',
      box,
      'steel_1045'
    );
    assert.equal(standalone.id, 'spur_gear');

    const uploaded = buildUploadedStlPart('bracket.stl', box, undefined, ['bracket']);
    assert.equal(uploaded.id, 'bracket_2');

    const appended = appendUploadedStlPart([standalone], uploaded);
    assert.equal(appended.length, 2);

    const prim = buildPrimitivePart('box', 'standard', appended);
    const afterPrim = appendPartWithUniqueId(appended, prim);
    assert.equal(afterPrim.length, 3);

    const hydrated = hydrateImportedStlPartInScene(
      [standalone],
      'spur_gear',
      '/output/spur_gear.stl',
      box,
      DEFAULT_MATERIALS
    );
    assert.ok(hydrated.hydratedPart);
    assert.equal(hydrated.hydratedPart?.mesh.triangleCount, 12);
  });

  it('provides UI catalogs for Sculpting and Query Optimizer scenario mapping', () => {
    assert.ok(SCULPT_BRUSH_CATALOG.length >= 8);
    assert.ok(SCULPT_MATCAP_CATALOG.length >= 6);
    const thresh = computeDyntopoEdgeThresholds(DEFAULT_SCULPT_BRUSH_CONFIG);
    assert.ok(thresh.lMinM < thresh.targetEdgeM && thresh.targetEdgeM < thresh.lMaxM);

    assert.ok(AI_UNOPTIMIZED_SCENARIOS.length >= 3);
    const mapped = mapRustOptimizationReport({
      part_id: 'bushing',
      part_name: 'Bushing',
      logical_nodes_count: 4,
      physical_nodes_count: 1,
      logical_cost: 100,
      physical_cost: 20,
      cost_reduction_pct: 80,
      speedup_factor: 5,
      candidate_plans: [
        {
          plan_id: 'p0',
          plan_name: 'Logical',
          is_selected: false,
          dag: [],
          applied_rules: [],
          cost: { total_cost_score: 100, estimated_time_ms: 25, sliver_risk_score: 40 },
          explain_tree: [],
        },
        {
          plan_id: 'p1',
          plan_name: 'Physical',
          is_selected: true,
          dag: [{ id: 'n1', name: 'Revolve', op: { AddRevolve: { angle_deg: 360 } }, enabled: true }],
          applied_rules: [
            {
              rule_id: 'R4_COAXIAL_REVOLVE_REDUCTION',
              rule_name: 'Coaxial Revolve',
              description: 'Collapsed into 2D revolve',
              nodes_before: 4,
              nodes_after: 1,
              cost_delta: 80,
            },
          ],
          cost: { total_cost_score: 20, estimated_time_ms: 5, sliver_risk_score: 5 },
          explain_tree: ['Revolve'],
        },
      ],
    });
    assert.equal(mapped.bestPlan.planId, 'p1');
    assert.equal(mapped.bestPlan.dag[0].type, 'revolve');
    assert.equal(mapped.costReductionPct, 80);
  });
});
