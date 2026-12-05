import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import {
  applySculptStrokeToMesh,
  computeDyntopoEdgeThresholds,
  createSculptBustBlankMesh,
  createSculptClaySphereMesh,
  createSculptStrokeSessionFromMesh,
  DEFAULT_SCULPT_BRUSH_CONFIG,
  expandSymmetryStrokePoints,
  finishSculptStrokeSession,
  resolveSculptDyntopoConfig,
  SCULPT_BRUSH_CATALOG,
  stepSculptStrokeSession,
  subdivideMeshWatertight,
} from '../sculpt_engine';
import { analyzeMeshTopology } from '../mesh_metrics';
import { createBoxMesh, evaluateFeatureTree } from '../primitives';
import { executeMcpToolOnEngineState } from '../mcp_dispatcher';
import { MATERIALS_LIBRARY } from '../materials';
import type { DagNode } from '../../types/cad';

describe('ZBrush Sculpting Engine & MCP Integration', () => {
  it('creates watertight isotropic clay sphere and bust blank meshes', () => {
    const sphere = createSculptClaySphereMesh(0.035, 3, 1800);
    assert.equal(sphere.isWatertight, true, 'Clay sphere must be watertight');
    assert.equal(sphere.isManifold, true, 'Clay sphere must be manifold');
    assert.equal(sphere.isOutwardOriented, true, 'Clay sphere must have outward normals');
    assert.equal(sphere.boundaryEdgesCount, 0);
    assert.equal(sphere.triangleCount, 20 * Math.pow(4, 3)); // 1280 triangles

    const bust = createSculptBustBlankMesh(0.036, 3, 1800);
    assert.equal(bust.isWatertight, true, 'Bust blank must be watertight');
    assert.equal(bust.isManifold, true, 'Bust blank must be manifold');
    assert.equal(bust.boundaryEdgesCount, 0);
  });

  it('subdivides CAD box and clay sphere meshes 1-to-4 while preserving watertightness', () => {
    const box = createBoxMesh(0.04, 0.04, 0.04, 7850);
    assert.equal(box.isWatertight, true);
    const prevTris = box.triangleCount;

    const subdivBox = subdivideMeshWatertight(box, 2, 0.0, 7850);
    assert.equal(subdivBox.triangleCount, prevTris * 16);
    assert.equal(subdivBox.isWatertight, true, 'Subdivided box must stay watertight across hard-normal seams');
    assert.equal(subdivBox.isManifold, true);
    assert.equal(subdivBox.boundaryEdgesCount, 0);
    // Volume of planar box with 0 smoothing should remain invariant
    assert.ok(Math.abs(subdivBox.volume - box.volume) / box.volume < 1e-4);
  });

  it('applies all 8 ZBrush brushes while preserving 100% watertight manifold topology', () => {
    const baseSphere = createSculptClaySphereMesh(0.035, 3, 1800);
    const baseVolume = baseSphere.volume;

    const strokePoints = [
      {
        position: [0.0, 0.035, 0.0] as [number, number, number],
        normal: [0.0, 1.0, 0.0] as [number, number, number],
        delta: [0.004, 0.006, 0.0] as [number, number, number],
      },
      {
        position: [0.008, 0.034, 0.0] as [number, number, number],
        normal: [0.23, 0.97, 0.0] as [number, number, number],
        delta: [0.004, 0.006, 0.0] as [number, number, number],
      },
    ];

    for (const brushMeta of SCULPT_BRUSH_CATALOG) {
      const sculpted = applySculptStrokeToMesh(
        baseSphere,
        strokePoints,
        {
          ...DEFAULT_SCULPT_BRUSH_CONFIG,
          brush: brushMeta.id,
          radiusMm: 14,
          strength: 0.6,
          invert: false,
          symmetry: { x: true, y: false, z: false, radialCount: 1 },
        },
        1800
      );

      assert.equal(
        sculpted.isWatertight,
        true,
        `Brush '${brushMeta.id}' must preserve watertight topology`
      );
      assert.equal(
        sculpted.isManifold,
        true,
        `Brush '${brushMeta.id}' must preserve manifold topology`
      );
      assert.equal(sculpted.boundaryEdgesCount, 0);
    }

    // Verify ZAdd increases volume and ZSub decreases volume for standard brush
    const added = applySculptStrokeToMesh(
      baseSphere,
      strokePoints,
      {
        ...DEFAULT_SCULPT_BRUSH_CONFIG,
        brush: 'standard',
        radiusMm: 15,
        strength: 0.7,
        invert: false,
      },
      1800
    );
    const subtracted = applySculptStrokeToMesh(
      baseSphere,
      strokePoints,
      {
        ...DEFAULT_SCULPT_BRUSH_CONFIG,
        brush: 'standard',
        radiusMm: 15,
        strength: 0.7,
        invert: true,
      },
      1800
    );

    assert.ok(added.volume > baseVolume, 'ZAdd standard brush should increase solid volume');
    assert.ok(subtracted.volume < baseVolume, 'ZSub standard brush should decrease solid volume');
  });

  it('expands mirror (X/Y/Z) and radial symmetry points accurately', () => {
    const pt = {
      position: [0.02, 0.01, 0.005] as [number, number, number],
      normal: [1, 0, 0] as [number, number, number],
    };
    const expanded = expandSymmetryStrokePoints(pt, {
      x: true,
      y: true,
      z: false,
      radialCount: 4,
    });
    // 2 (X mirror) * 2 (Y mirror) * 4 (radial spokes) = 16 stamps
    assert.equal(expanded.length, 16);
  });

  it('evaluates DAG feature tree with sculpt_clay_sphere, subdivide_mesh, and sculpt_stroke (Dyntopo & fixed)', () => {
    const dagFixed: DagNode[] = [
      {
        id: 'root_clay',
        name: 'Clay Sphere',
        type: 'sculpt_clay_sphere',
        params: { radius: 0.03, subdivisions: 2 },
        enabled: true,
      },
      {
        id: 'subdiv_1',
        name: 'DynaMesh x4',
        type: 'subdivide_mesh',
        params: { iterations: 1, smooth_factor: 0.1 },
        enabled: true,
      },
      {
        id: 'stroke_1',
        name: 'Clay Buildup Fixed',
        type: 'sculpt_stroke',
        params: {
          brush: 'clay_buildup',
          radius_mm: 12,
          strength: 0.65,
          invert: false,
          symmetry_x: true,
          auto_subdivide: false,
          dyntopo_enabled: false,
          points: [{ position: [0.015, 0.025, 0.0], normal: [0.5, 0.86, 0.0] }],
        },
        enabled: true,
      },
    ];

    const evalFixed = evaluateFeatureTree(dagFixed, 'standard', 1800);
    assert.equal(evalFixed.isWatertight, true);
    assert.equal(evalFixed.triangleCount, 20 * Math.pow(4, 3)); // 1280 tris with Dyntopo off

    const dagDyntopo: DagNode[] = [
      dagFixed[0],
      dagFixed[1],
      {
        ...dagFixed[2],
        params: {
          ...dagFixed[2].params,
          dyntopo_enabled: true,
        },
      },
    ];
    const evalDyntopo = evaluateFeatureTree(dagDyntopo, 'standard', 1800);
    assert.equal(evalDyntopo.isWatertight, true);
    assert.equal(evalDyntopo.isManifold, true);
    assert.ok(
      evalDyntopo.triangleCount > evalFixed.triangleCount,
      'Dyntopo DAG stroke should locally subdivide under the brush'
    );
  });

  it('executes sculpt_stroke and subdivide_mesh via MCP tool dispatcher', () => {
    const initialPart = {
      id: 'clay_part',
      name: 'Z-Sculpt Clay Blank',
      materialId: 'steel_1045',
      dag: [
        {
          id: 'root_clay',
          name: 'Clay Sphere',
          type: 'sculpt_clay_sphere' as const,
          params: { radius: 0.035, subdivisions: 2 },
          enabled: true,
        },
      ],
      mesh: createSculptClaySphereMesh(0.035, 2, 7850),
      visible: true,
      position: [0, 0, 0] as [number, number, number],
      rotation: [0, 0, 0] as [number, number, number],
      scale: [1, 1, 1] as [number, number, number],
    };

    const engineState = {
      parts: [initialPart],
      selectedPartId: 'clay_part',
      joints: [],
      materials: MATERIALS_LIBRARY,
      quality: 'standard' as const,
      renderMode: 'shaded' as const,
      feaResult: null,
      physicsFrames: [],
    };

    const subdivRes = executeMcpToolOnEngineState(engineState, 'subdivide_mesh', {
      part_id: 'clay_part',
      iterations: 1,
      smooth_factor: 0.1,
    });

    assert.equal(subdivRes.response.status, 'subdivided');
    assert.equal(subdivRes.response.is_watertight, true);
    assert.equal(subdivRes.response.triangles_after, initialPart.mesh.triangleCount * 4);

    const strokeRes = executeMcpToolOnEngineState(
      subdivRes.nextState,
      'sculpt_stroke',
      {
        part_id: 'clay_part',
        brush: 'clay_buildup',
        radius_mm: 14,
        strength: 0.6,
        invert: false,
        symmetry_x: true,
        points: [
          { position: [0.015, 0.031, 0.005], normal: [0.42, 0.88, 0.15] },
          { position: [0.018, 0.029, 0.008], normal: [0.51, 0.82, 0.22] },
        ],
      }
    );

    assert.equal(strokeRes.response.status, 'sculpted');
    assert.equal(strokeRes.response.is_watertight, true);
    assert.equal(strokeRes.response.boundary_edges_count, 0);
  });

  it('enforces safe hysteresis ratio L_max / L_min > 2.0 to prevent split/collapse oscillation', () => {
    const resolved = resolveSculptDyntopoConfig({
      ...DEFAULT_SCULPT_BRUSH_CONFIG,
      dyntopo: {
        enabled: true,
        mode: 'relative',
        detailRatio: 0.2,
        constantDetailMm: 2.0,
        splitFactor: 1.4,
        collapseFactor: 0.9, // unsafe value close to splitFactor
      },
    });
    assert.ok(
      resolved.splitFactor / resolved.collapseFactor >= 2.15,
      'Hysteresis ratio must stay >= 2.15 to prevent oscillation'
    );

    const bounds = computeDyntopoEdgeThresholds({
      ...DEFAULT_SCULPT_BRUSH_CONFIG,
      radiusMm: 10,
      dyntopo: resolved,
    });
    assert.ok(bounds.lMaxM > 2.1 * bounds.lMinM);
  });

  it('supports long 20-step Snake Hook pulling with adaptive tessellation and clean triangle quality', () => {
    const base = createSculptClaySphereMesh(0.035, 3, 1800); // 1280 tris
    const cfg = {
      ...DEFAULT_SCULPT_BRUSH_CONFIG,
      brush: 'snake_hook' as const,
      radiusMm: 11,
      strength: 0.85,
      symmetry: { x: true, y: false, z: false, radialCount: 1 },
      dyntopo: {
        enabled: true,
        mode: 'relative' as const,
        detailRatio: 0.24,
        constantDetailMm: 2.0,
        splitFactor: 1.48,
        collapseFactor: 0.48,
      },
    };

    const session = createSculptStrokeSessionFromMesh(base, cfg);
    // Pull outward +Y and +X across 20 incremental stamps (~8cm horn far outside 3.5cm sphere)
    let px = 0.014;
    let py = 0.032;
    let pz = 0.004;
    const stepDelta: [number, number, number] = [0.0012, 0.0036, 0.0004];

    let totalSplits = 0;
    for (let s = 0; s < 20; s++) {
      stepSculptStrokeSession(session, {
        position: [px, py, pz],
        normal: [0.3, 0.95, 0.05],
        delta: stepDelta,
      });
      totalSplits += session.lastDyntopoStats.splits;
      px += stepDelta[0];
      py += stepDelta[1];
      pz += stepDelta[2];
    }

    const sculpted = finishSculptStrokeSession(session, 1800);
    const topo = analyzeMeshTopology(
      sculpted.vertices,
      sculpted.normals,
      sculpted.indices
    );

    assert.ok(totalSplits > 40, `Expected Dyntopo splits during extreme pull, got ${totalSplits}`);
    assert.ok(
      sculpted.triangleCount > base.triangleCount + 120,
      `Triangle count should grow locally (${base.triangleCount} -> ${sculpted.triangleCount})`
    );
    assert.ok(
      sculpted.boundingBox.max[1] > 0.075,
      `Horn tip should stretch well outside original sphere radius 0.035m, got maxY=${sculpted.boundingBox.max[1]}`
    );
    assert.equal(topo.isWatertight, true, 'Stretched horn must remain 100% watertight');
    assert.equal(topo.isManifold, true, 'Stretched horn must remain 2-manifold');
    assert.equal(topo.boundaryEdgesCount, 0);
    assert.equal(topo.degenerateTrianglesCount, 0);
    assert.equal(topo.eulerCharacteristic, 2, 'Closed sphere topology must keep Euler characteristic 2');
    assert.ok(
      topo.p5AngleDeg > 15,
      `Adaptive flips & relaxation must prevent sliver triangles (p5AngleDeg=${topo.p5AngleDeg})`
    );
    assert.ok(
      Math.abs(sculpted.boundingBox.max[0] + sculpted.boundingBox.min[0]) < 1e-4,
      'X-mirror symmetry must remain balanced'
    );
  });

  it('collapses dense edges on compression/coarsening without losing manifoldness', () => {
    // Start with a relatively fine clay sphere (subdiv 4 -> 5120 tris, avg edge ~4mm)
    const fine = createSculptClaySphereMesh(0.035, 4, 1800);
    const coarseCfg = {
      ...DEFAULT_SCULPT_BRUSH_CONFIG,
      brush: 'smooth' as const,
      radiusMm: 18,
      strength: 0.7,
      symmetry: { x: false, y: false, z: false, radialCount: 1 },
      dyntopo: {
        enabled: true,
        mode: 'constant' as const,
        detailRatio: 0.25,
        constantDetailMm: 9.0, // lMin = 9 * 0.45 ~ 4.05mm -> triggers manifold edge collapses
        splitFactor: 1.48,
        collapseFactor: 0.45,
      },
    };

    const session = createSculptStrokeSessionFromMesh(fine, coarseCfg);
    stepSculptStrokeSession(session, {
      position: [0, 0.035, 0],
      normal: [0, 1, 0],
    });
    const collapses = session.lastDyntopoStats.collapses;
    const coarsened = finishSculptStrokeSession(session, 1800);

    assert.ok(collapses > 0, `Expected manifold edge collapses when compressed/coarsened, got ${collapses}`);
    assert.ok(coarsened.triangleCount < fine.triangleCount, 'Collapsing dense edges should reduce triangle count');
    assert.equal(coarsened.isWatertight, true);
    assert.equal(coarsened.isManifold, true);
    assert.equal(coarsened.boundaryEdgesCount, 0);
  });

  it('subdivides stretched region during multi-step Move brush drag and preserves X-symmetry seam', () => {
    const base = createSculptClaySphereMesh(0.035, 3, 1800);
    const moveCfg = {
      ...DEFAULT_SCULPT_BRUSH_CONFIG,
      brush: 'move' as const,
      radiusMm: 14,
      strength: 0.85,
      symmetry: { x: true, y: false, z: false, radialCount: 1 },
      dyntopo: {
        enabled: true,
        mode: 'relative' as const,
        detailRatio: 0.22,
        constantDetailMm: 2.0,
        splitFactor: 1.48,
        collapseFactor: 0.48,
      },
    };

    const session = createSculptStrokeSessionFromMesh(base, moveCfg);
    // Grab directly near the symmetry seam (x=0, y=0.035, z=0) and pull upward in Y
    let py = 0.035;
    for (let s = 0; s < 10; s++) {
      stepSculptStrokeSession(session, {
        position: [0, py, 0],
        normal: [0, 1, 0],
        delta: [0, 0.004, 0],
      });
      py += 0.004;
    }

    const moved = finishSculptStrokeSession(session, 1800);
    assert.ok(moved.triangleCount > base.triangleCount, 'Move stretch must trigger local Dyntopo splits');
    assert.equal(moved.isWatertight, true);
    assert.equal(moved.isManifold, true);
    assert.ok(moved.boundingBox.max[1] > 0.06, 'Move brush should pull surface smoothly outward');
    assert.ok(
      Math.abs(moved.boundingBox.max[0] + moved.boundingBox.min[0]) < 1e-4,
      'Symmetry seam must stay centered at x = 0'
    );
  });

  it('propagates Move brush symmetry branch across Dyntopo splits on off-seam drags without tearing', () => {
    const base = createSculptClaySphereMesh(0.035, 3, 1800);
    const moveCfg = {
      ...DEFAULT_SCULPT_BRUSH_CONFIG,
      brush: 'move' as const,
      radiusMm: 12,
      strength: 0.8,
      symmetry: { x: true, y: false, z: false, radialCount: 1 },
      dyntopo: {
        enabled: true,
        mode: 'relative' as const,
        detailRatio: 0.22,
        constantDetailMm: 2.0,
        splitFactor: 1.48,
        collapseFactor: 0.48,
      },
    };

    const session = createSculptStrokeSessionFromMesh(base, moveCfg);
    let px = 0.022;
    let py = -0.014;
    const pz = 0.022;
    const stepDelta: [number, number, number] = [0.0022, -0.0032, 0.0012];

    for (let s = 0; s < 14; s++) {
      stepSculptStrokeSession(session, {
        position: [px, py, pz],
        normal: [0.6, -0.4, 0.6],
        delta: stepDelta,
      });
      px += stepDelta[0];
      py += stepDelta[1];
    }

    const moved = finishSculptStrokeSession(session, 1800);
    const topo = analyzeMeshTopology(moved.vertices, moved.normals, moved.indices);
    assert.ok(moved.triangleCount > base.triangleCount);
    assert.equal(topo.isWatertight, true);
    assert.equal(topo.isManifold, true);
    assert.equal(topo.degenerateTrianglesCount, 0);
    assert.ok(
      topo.p5AngleDeg > 15,
      `Symmetric off-seam Move pull must preserve clean angles (p5AngleDeg=${topo.p5AngleDeg})`
    );
    assert.ok(
      Math.abs(moved.boundingBox.max[0] + moved.boundingBox.min[0]) < 1e-4,
      'Mirrored off-seam Move protrusions must remain strictly X-symmetric'
    );
  });
});

