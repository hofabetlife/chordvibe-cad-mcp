import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import {
  applyHolesToMesh,
  applyTransformToMesh,
  createBoxMesh,
  createConeMesh,
  createCylinderMesh,
  createPolygonPrismMesh,
  createRevolveMesh,
  createSphereMesh,
  createSpurGearMesh,
  createWheelRimMesh,
  evaluateFeatureTree,
  isAxisAlignedBoxMesh,
  exportMeshToStlBinary,
  parseStlBuffer,
  rescaleMeshForDensity,
  validatePartMesh,
} from './primitives';
import { runLinearFeaSolver } from './fea_solver';
import { analyzeMechanism, stepKinematicsAssembly } from './kinematics';
import { mapRustJointsToWebStudio } from './live_sync_adapter';
import {
  DEFAULT_MATERIALS,
  MATERIALS_LIBRARY,
  assertValidMaterialSpec,
  getMaterialById,
  normalizeMaterialSpec,
  resolveMaterialAlias,
  validateMaterialSpec,
} from './materials';
import {
  EngineStateSnapshot,
  MCP_TOOLS_CATALOG,
  executeMcpToolOnEngineState,
} from './mcp_dispatcher';
import {
  AI_UNOPTIMIZED_SCENARIOS,
  getBaseBoundingHalfExtents,
  isEquivalenceVerified,
  optimizeCadFeatureTree,
} from './query_optimizer';
import {
  DEFAULT_BRIDGE_STATUS,
  GOLDEN_WINDOWS_MAPPINGS,
  RUST_MCP_TOOLS_COUNT,
  TS_MCP_TOOLS_COUNT,
  appendPartWithUniqueId,
  appendUploadedStlPart,
  buildStandaloneNativeStlPart,
  buildUploadedStlPart,
  getWindowsWgpuArtifactUrl,
  hydrateImportedStlPartInScene,
  resolveIndexedPartId,
  resolveNativeStlMaterialSpec,
  resolveUniquePartId,
} from './native_bridge';
import { buildPrimitivePart } from '../hooks/useScenePresets';
import { detectPressAssembly } from './press_simulation';
import { ENGINEERING_WORKBENCHES } from './workbenches';
import { buildDagInspectorEntries } from './dag_inspector';
import {
  mapRustDagNodesToWebStudio,
  markBakedLiveSyncMesh,
} from './live_sync_adapter';

describe('MCP-CAD Core Geometry & Topological Verification Suite', () => {
  it('verifies Z-axis parity with Rust mcp-cad-core and Windows WGPU golden artifacts', () => {
    // 1. Hex Prism Chamfer along Z-axis (z in [-0.009, +0.009])
    const outerR = 0.024 / Math.sqrt(3);
    const hexChamfer = createPolygonPrismMesh(6, outerR, 0.018, 0.002, 7850);
    assert.equal(hexChamfer.isWatertight, true);
    assert.equal(hexChamfer.boundaryEdgesCount, 0);
    assert.ok(Math.abs(hexChamfer.boundingBox.min[2] - -0.009) < 1e-4);
    assert.ok(Math.abs(hexChamfer.boundingBox.max[2] - 0.009) < 1e-4);

    // 2. Partial Revolve 180 deg closed rectangular annular profile around Z-axis
    const rectProfile: [number, number][] = [
      [0.01, -0.02],
      [0.03, -0.02],
      [0.03, 0.02],
      [0.01, 0.02],
    ];
    const rev180 = createRevolveMesh(rectProfile, 180, 'standard', 7850);
    assert.equal(rev180.isWatertight, true);
    assert.equal(rev180.boundaryEdgesCount, 0);
    assert.equal(rev180.isOutwardOriented, true);
    assert.ok(Math.abs(rev180.boundingBox.min[2] - -0.02) < 1e-4);
    assert.ok(Math.abs(rev180.boundingBox.max[2] - 0.02) < 1e-4);

    // 3. 5-Spoke Wheel Rim with 5 bolt through-holes (genus 11, Z-axis width 0.18 -> [-0.09, +0.09])
    const rim = createWheelRimMesh(
      0.4,
      0.18,
      5,
      0.12,
      0.06,
      5,
      0.09,
      0.014,
      0.022,
      0.025
    );
    assert.equal(rim.isWatertight, true);
    assert.equal(rim.boundaryEdgesCount, 0);
    assert.equal(rim.eulerGenus, 11);
    assert.ok(Math.abs(rim.boundingBox.min[2] - -0.09) < 1e-3);
    assert.ok(Math.abs(rim.boundingBox.max[2] - 0.09) < 1e-3);

    // 4. Unified Bridge mappings for Windows WGPU artifacts and compiled STLs
    assert.equal(
      getWindowsWgpuArtifactUrl('spur_gear', 'shaded'),
      '/qa/artifacts/spur_gear_hub_keyway_shaded.png'
    );
    assert.equal(
      getWindowsWgpuArtifactUrl('wheel_rim', 'normals'),
      '/qa/artifacts/wheel_rim_5spoke_normals.png'
    );
    assert.equal(
      GOLDEN_WINDOWS_MAPPINGS['spur_gear'].compiledStlUrl,
      '/output/spur_gear.stl'
    );
  });

  it('computes exact Box volume, surface area, 6 planar faces, and watertight genus 0', () => {
    const w = 0.1,
      h = 0.05,
      d = 0.04;
    const mesh = createBoxMesh(w, h, d, 7850);
    const expectedVol = w * h * d;
    const expectedArea = 2 * (w * h + h * d + w * d);

    assert.ok(Math.abs(mesh.volume - expectedVol) / expectedVol < 1e-4);
    assert.ok(Math.abs(mesh.surfaceArea - expectedArea) / expectedArea < 1e-4);
    assert.equal(mesh.isWatertight, true);
    assert.equal(mesh.boundaryEdgesCount, 0);
    assert.equal(mesh.nonManifoldEdgesCount, 0);
    assert.equal(mesh.eulerGenus, 0);
    assert.equal(mesh.detectedPlanarFaces.length, 6);
  });

  it('computes watertight Cylinder, Sphere, and Cone within analytical tolerances', () => {
    const cyl = createCylinderMesh(0.03, 0.08, 'high', 7850);
    const expectedCylVol = Math.PI * 0.03 * 0.03 * 0.08;
    assert.ok(Math.abs(cyl.volume - expectedCylVol) / expectedCylVol < 0.005);
    assert.equal(cyl.isWatertight, true);
    assert.equal(cyl.eulerGenus, 0);

    const sph = createSphereMesh(0.04, 'high', 7850);
    const expectedSphVol = (4 / 3) * Math.PI * Math.pow(0.04, 3);
    assert.ok(Math.abs(sph.volume - expectedSphVol) / expectedSphVol < 0.015);
    assert.equal(sph.isWatertight, true);
    assert.equal(sph.eulerGenus, 0);

    const cone = createConeMesh(0.03, 0.01, 0.06, 'high', 7850);
    const expectedConeVol =
      (Math.PI * 0.06 * (0.03 * 0.03 + 0.03 * 0.01 + 0.01 * 0.01)) / 3;
    assert.ok(Math.abs(cone.volume - expectedConeVol) / expectedConeVol < 0.01);
    assert.equal(cone.isWatertight, true);
    assert.equal(cone.eulerGenus, 0);
  });

  it('validates DIN 934 chamfered Polygon Prism & M10 Nut (BUG-005)', () => {
    assert.throws(() => createPolygonPrismMesh(2, 0.01, 0.01, 0.001));

    const hexSolid = createPolygonPrismMesh(6, 0.0098, 0.008, 0.0008, 7850);
    assert.equal(hexSolid.isWatertight, true);
    assert.equal(hexSolid.boundaryEdgesCount, 0);
    assert.equal(hexSolid.eulerGenus, 0);

    const hexNut = createPolygonPrismMesh(
      6,
      0.0098,
      0.008,
      0.0008,
      7850,
      0.0042,
      0.0015,
      0.0008
    );
    assert.equal(hexNut.isWatertight, true);
    assert.equal(hexNut.boundaryEdgesCount, 0);
    assert.equal(hexNut.eulerGenus, 1);
  });

  it('constructs watertight Involute Spur Gear with hub, bore, and keyway (BUG-002)', () => {
    const gear = createSpurGearMesh(
      20,
      2.0,
      20,
      0.015,
      0.012,
      0.024,
      0.008,
      0.004,
      0.002,
      7850
    );
    assert.equal(gear.isWatertight, true);
    assert.equal(gear.boundaryEdgesCount, 0);
    assert.equal(gear.nonManifoldEdgesCount, 0);
    assert.equal(gear.eulerGenus, 1);
    assert.ok(gear.volume > 1e-6);
  });

  it('constructs watertight Partial Revolve (180 deg) with consistent outward normals (BUG-003)', () => {
    const profile: [number, number][] = [
      [0.015, -0.02],
      [0.025, 0.0],
      [0.018, 0.02],
    ];
    const rev180 = createRevolveMesh(profile, 180, 'standard', 7850);
    const rev360 = createRevolveMesh(profile, 360, 'standard', 7850);

    assert.equal(rev180.isWatertight, true);
    assert.equal(rev180.boundaryEdgesCount, 0);
    assert.equal(rev180.inconsistentEdgesCount, 0);
    assert.equal(rev180.isOutwardOriented, true);
    assert.equal(rev180.eulerGenus, 0);
    assert.ok(Math.abs(rev180.volume * 2 - rev360.volume) / rev360.volume < 0.02);
  });

  it('constructs watertight 5-spoke Wheel Rim (BUG-004)', () => {
    const rim = createWheelRimMesh(0.4572, 0.2159, 5, 0.15, 0.065, 5);
    assert.equal(rim.isWatertight, true);
    assert.equal(rim.boundaryEdgesCount, 0);
    assert.equal(rim.nonManifoldEdgesCount, 0);
    assert.equal(rim.eulerGenus, 11);
  });

  it('cuts chained through-holes into a Box and increments Euler genus to 2 (BUG-006)', () => {
    const baseBox = createBoxMesh(0.1, 0.04, 0.02, 7850);
    const perforated = applyHolesToMesh(baseBox, [
      {
        position: [-0.025, 0, 0],
        normal: [0, 0, -1],
        radius: 0.008,
        depth: 0.025,
      },
      {
        position: [0.025, 0, 0],
        normal: [0, 0, -1],
        radius: 0.008,
        depth: 0.025,
      },
    ]);
    assert.equal(perforated.isWatertight, true);
    assert.equal(perforated.boundaryEdgesCount, 0);
    assert.equal(perforated.eulerGenus, 2);
    assert.ok(perforated.volume < baseBox.volume);
  });

  it('reverses triangle winding on negative scale transform so signed volume remains outward (BUG-007)', () => {
    const cyl = createCylinderMesh(0.02, 0.05, 'standard', 7850);
    const mirrored = applyTransformToMesh(
      cyl,
      [0, 0, 0],
      [0, 0, 0],
      [-1, 1, 1],
      7850
    );
    assert.equal(mirrored.isOutwardOriented, true);
    assert.equal(mirrored.isWatertight, true);
    assert.ok(Math.abs(mirrored.volume - cyl.volume) / cyl.volume < 1e-4);
  });

  it('round-trips Binary STL export and import cleanly', () => {
    const box = createBoxMesh(0.06, 0.04, 0.02, 7850);
    const buf = exportMeshToStlBinary(box, 'test_box');
    const parsed = parseStlBuffer(buf, 7850);
    assert.equal(parsed.triangleCount, box.triangleCount);
    assert.equal(parsed.isWatertight, true);
    assert.ok(Math.abs(parsed.volume - box.volume) / box.volume < 1e-4);
  });

  it('solves Cantilever Beam FEA deflection and von Mises stress accurately with 3D TET4 PCG solver', () => {
    const beamMesh = createBoxMesh(0.2, 0.02, 0.02, 7850);
    const steel = DEFAULT_MATERIALS[0];
    const part = {
      id: 'beam',
      name: 'Cantilever Beam',
      materialId: steel.id,
      dag: [],
      mesh: beamMesh,
      visible: true,
      position: [0, 0, 0] as [number, number, number],
      rotation: [0, 0, 0] as [number, number, number],
      scale: [1, 1, 1] as [number, number, number],
    };

    // 3-grid convergence check: coarse -> medium -> fine monotonically increases deflection towards analytical
    const coarse = runLinearFeaSolver(part, steel, [
      { region: 'min_x', type: 'fixed' },
      { region: 'max_x', type: 'force', forceVector: [0, -1000, 0] },
    ], 'coarse');
    const medium = runLinearFeaSolver(part, steel, [
      { region: 'min_x', type: 'fixed' },
      { region: 'max_x', type: 'force', forceVector: [0, -1000, 0] },
    ], 'medium');
    const fine = runLinearFeaSolver(part, steel, [
      { region: 'min_x', type: 'fixed' },
      { region: 'max_x', type: 'force', forceVector: [0, -1000, 0] },
    ], 'fine');

    assert.ok(coarse.result.maxDisplacementMm > 0.2);
    assert.ok(medium.result.maxDisplacementMm > coarse.result.maxDisplacementMm);
    assert.ok(fine.result.maxDisplacementMm > medium.result.maxDisplacementMm);
    assert.ok(fine.result.maxVonMisesMPa > medium.result.maxVonMisesMPa);
    assert.ok(fine.result.safetyFactor > 2.0);
    assert.ok(fine.result.tetQuality !== undefined);
    assert.ok(fine.result.discretizationWarning?.includes('shear locking'));
  });

  it('enforces exact Gear Mesh kinematic velocity ratio w2/w1 = -0.5', () => {
    const g1Mesh = createSpurGearMesh(20, 2.0, 20, 0.015, 0.01, 0.02, 0.005, 0, 0);
    const g2Mesh = createSpurGearMesh(40, 2.0, 20, 0.015, 0.012, 0.028, 0.005, 0, 0);
    const parts = [
      {
        id: 'gear_1',
        name: 'Pinion Z=20',
        materialId: 'steel_1045',
        dag: [{ id: 'g1', name: 'G1', type: 'spur_gear' as const, params: { teeth: 20 }, enabled: true }],
        mesh: g1Mesh,
        visible: true,
        position: [0, 0, 0] as [number, number, number],
        rotation: [0, 0, 0] as [number, number, number],
        scale: [1, 1, 1] as [number, number, number],
      },
      {
        id: 'gear_2',
        name: 'Gear Z=40',
        materialId: 'steel_1045',
        dag: [{ id: 'g2', name: 'G2', type: 'spur_gear' as const, params: { teeth: 40 }, enabled: true }],
        mesh: g2Mesh,
        visible: true,
        position: [0.06, 0, 0] as [number, number, number],
        rotation: [0, 0, 0] as [number, number, number],
        scale: [1, 1, 1] as [number, number, number],
      },
    ];
    const joints = [
      {
        id: 'j1',
        name: 'Drive',
        type: 'revolute' as const,
        partA: 'world',
        partB: 'gear_1',
        anchor: [0, 0, 0] as [number, number, number],
        axis: [0, 0, 1] as [number, number, number],
        motorSpeedRpm: 6.283185, // rad/s
        motorTorqueNm: 50,
        motorEnabled: true,
        currentAngleRad: 0,
      },
    ];

    const stepped = stepKinematicsAssembly(parts, joints, 0.1);
    const w1 = stepped.angularVelocities['gear_1'][2];
    const w2 = stepped.angularVelocities['gear_2'][2];
    assert.ok(Math.abs(w2 / w1 - -0.5) < 1e-5);
  });

  it('enforces transactional rollback on modify_feature and batch_cad_operations (BUG-008, BUG-009, BUG-010)', () => {
    const initialState: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    const s1 = executeMcpToolOnEngineState(initialState, 'add_feature_primitive', {
      part_id: 'hex_part',
      primitive_type: 'polygon_prism',
      params: { sides: 6, outer_radius: 0.01, height: 0.01, chamfer_radius: 0.001 },
    }).nextState;

    assert.equal(s1.parts.length, 1);

    // BUG-008: modify_feature with invalid sides=2 must throw and preserve s1 untouched
    assert.throws(() =>
      executeMcpToolOnEngineState(s1, 'modify_feature', {
        part_id: 'hex_part',
        node_id: 'node_root',
        params: { sides: 2 },
      })
    );
    assert.equal(s1.parts[0].dag[0].params.sides, 6);

    // BUG-009: batch_cad_operations with failing second step must roll back first step
    assert.throws(() =>
      executeMcpToolOnEngineState(s1, 'batch_cad_operations', {
        operations: [
          {
            tool: 'create_part',
            params: { part_id: 'temp_part', name: 'Should Rollback' },
          },
          {
            tool: 'add_feature_primitive',
            params: {
              part_id: 'temp_part',
              primitive_type: 'box',
              params: { width: -5, height: 1, depth: 1 },
            },
          },
        ],
      })
    );
    assert.equal(s1.parts.length, 1);

    // BUG-010: capture_viewport rejects 0x0 and open_preview_window rejects nonexistent part_id
    assert.throws(() =>
      executeMcpToolOnEngineState(s1, 'capture_viewport', {
        width: 0,
        height: 720,
      })
    );
    assert.throws(() =>
      executeMcpToolOnEngineState(s1, 'open_preview_window', {
        part_id: 'ghost_part_999',
      })
    );
  });

  it('optimizes coaxial 3D CSG bushing DAG into 1-pass 2D Annular Revolve via Cost-Based Optimizer', () => {
    const bushingScen = AI_UNOPTIMIZED_SCENARIOS[0];
    const report = optimizeCadFeatureTree(
      bushingScen.id,
      bushingScen.title,
      bushingScen.dag,
      'standard',
      bushingScen.density
    );

    assert.equal(report.originalNodeCount, 5);
    assert.equal(report.optimalNodeCount, 1);
    assert.equal(report.bestPlan.dag[0].type, 'revolve');
    assert.ok(report.costReductionPct > 70);
    assert.equal(report.bestPlan.costBreakdown.sliverRiskScore, 0);
    assert.equal(report.invariantCheck.watertightAfter, true);
    assert.equal(report.invariantCheck.genusBefore, 1);
    assert.equal(report.invariantCheck.genusAfter, 1);
    assert.equal(report.invariantCheck.equivalenceVerified, true);
  });

  it('applies De Morgan CSG batching, AABB out-of-bounds culling, and duplicate bore elimination on perforated plate', () => {
    const plateScen = AI_UNOPTIMIZED_SCENARIOS[1];
    const report = optimizeCadFeatureTree(
      plateScen.id,
      plateScen.title,
      plateScen.dag,
      'standard',
      plateScen.density
    );

    assert.equal(report.originalNodeCount, 8);
    // Remaining optimal nodes: 1 base box + 2 distinct in-bounds through-holes = 3 nodes
    assert.equal(report.optimalNodeCount, 3);
    assert.ok(report.costReductionPct > 65);
    assert.equal(report.invariantCheck.watertightAfter, true);
    assert.equal(report.invariantCheck.genusBefore, 2);
    assert.equal(report.invariantCheck.genusAfter, 2);
    assert.equal(report.invariantCheck.equivalenceVerified, true);
  });

  it('fuses PolygonPrism + Coaxial Bore + Metric Thread via Kernel Pushdown and executes optimize_feature_tree MCP tool', () => {
    const nutScen = AI_UNOPTIMIZED_SCENARIOS[2];
    const report = optimizeCadFeatureTree(
      nutScen.id,
      nutScen.title,
      nutScen.dag,
      'standard',
      nutScen.density
    );

    assert.equal(report.originalNodeCount, 5);
    assert.equal(report.optimalNodeCount, 1);
    assert.equal(report.bestPlan.dag[0].type, 'polygon_prism');
    assert.equal(report.invariantCheck.watertightAfter, true);
    assert.equal(report.invariantCheck.genusAfter, 1);

    // Verify MCP tool execution
    const initialState: EngineStateSnapshot = {
      parts: [
        {
          id: nutScen.id,
          name: nutScen.title,
          materialId: nutScen.materialId,
          dag: nutScen.dag,
          mesh: createPolygonPrismMesh(6, 0.0098, 0.008, 0.0012, 7850, 0.00425, 0.0015, 0.0008),
          visible: true,
          position: [0, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        },
      ],
      selectedPartId: nutScen.id,
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    const { nextState, response } = executeMcpToolOnEngineState(
      initialState,
      'optimize_feature_tree',
      { part_id: nutScen.id, apply_best_plan: true }
    );
    assert.equal(response.status, 'optimized_and_applied');
    assert.equal(nextState.parts[0].dag.length, 1);
    assert.equal(nextState.parts[0].mesh.isWatertight, true);
  });

  it('validates logical Engineering Workbenches and FEA quick load presets', async () => {
    const {
      ENGINEERING_WORKBENCHES,
      FEA_QUICK_LOAD_PRESETS,
      getWorkbenchMetadata,
      buildBoundaryConditionsFromPreset,
    } = await import('./workbenches');

    assert.equal(ENGINEERING_WORKBENCHES.length, 5);
    assert.deepEqual(
      ENGINEERING_WORKBENCHES.map((w) => w.id),
      ['modeling', 'sculpting', 'fea', 'simulation', 'optimizer']
    );

    const feaMeta = getWorkbenchMetadata('fea');
    assert.equal(feaMeta.id, 'fea');
    assert.ok(feaMeta.label.includes('Нагрузки'));

    assert.equal(FEA_QUICK_LOAD_PRESETS.length, 5);
    const conds = buildBoundaryConditionsFromPreset('axial_tension');
    assert.equal(conds.length, 2);
    assert.equal(conds[0].type, 'fixed');
    assert.equal(conds[0].region, 'min_x');
    assert.equal(conds[1].type, 'force');
    assert.deepEqual(conds[1].forceVector, [2500, 0, 0]);
  });


  it('verifies BUG-015: 33 TS MCP tools catalog including validate_mesh, mechanism tools, sculpting tools, and gear joint schema parity', () => {
    assert.equal(MCP_TOOLS_CATALOG.length, 33);
    assert.ok(MCP_TOOLS_CATALOG.some((t) => t.name === 'validate_mesh'));
    assert.ok(MCP_TOOLS_CATALOG.some((t) => t.name === 'analyze_mechanism'));
    assert.ok(MCP_TOOLS_CATALOG.some((t) => t.name === 'check_interference'));
    assert.ok(MCP_TOOLS_CATALOG.some((t) => t.name === 'sweep_joint'));
    assert.ok(MCP_TOOLS_CATALOG.some((t) => t.name === 'sculpt_stroke'));
    assert.ok(MCP_TOOLS_CATALOG.some((t) => t.name === 'subdivide_mesh'));

    const initialState: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    const s1 = executeMcpToolOnEngineState(initialState, 'add_feature_primitive', {
      part_id: 'pinion',
      primitive_type: 'spur_gear',
      params: { teeth: 20, module_mm: 2.0, bore_radius: 0.005 },
    }).nextState;
    const s2 = executeMcpToolOnEngineState(s1, 'add_feature_primitive', {
      part_id: 'wheel',
      primitive_type: 'spur_gear',
      params: { teeth: 40, module_mm: 2.0, bore_radius: 0.006 },
    }).nextState;

    const { nextState: s3, response } = executeMcpToolOnEngineState(s2, 'create_joint', {
      joint_type: 'gear',
      part_a: 'pinion',
      part_b: 'wheel',
      ratio: -0.5,
    });
    assert.equal(response.status, 'created');
    assert.equal(s3.joints.length, 1);

    const meshVal = executeMcpToolOnEngineState(s3, 'validate_mesh', {
      part_id: 'pinion',
      expected_genus: 1,
    }).response;
    assert.equal(meshVal.status, 'PASS');
  });

  it('verifies BUG-016: revolve profile validation (r<0, angle>360, self-intersection) and tessellate_part schema', () => {
    // 1. Negative radius r < 0 must throw
    assert.throws(() =>
      createRevolveMesh(
        [
          [-0.01, -0.02],
          [0.03, -0.02],
          [0.03, 0.02],
        ],
        360,
        'standard',
        7850
      )
    );

    // 2. Angle > 360 must throw
    assert.throws(() =>
      createRevolveMesh(
        [
          [0.01, -0.02],
          [0.03, -0.02],
          [0.03, 0.02],
        ],
        720,
        'standard',
        7850
      )
    );

    // 3. Self-intersecting figure-8 profile must throw
    assert.throws(() =>
      createRevolveMesh(
        [
          [0.01, -0.02],
          [0.03, 0.02],
          [0.01, 0.02],
          [0.03, -0.02],
        ],
        360,
        'standard',
        7850
      )
    );

    // 4. tessellate_part accepts 'coarse', 'medium', 'fine' and rejects invalid quality or chord_tolerance <= 0
    const baseState: EngineStateSnapshot = {
      parts: [
        {
          id: 'cyl_1',
          name: 'Cylinder',
          materialId: 'steel_1045',
          dag: [
            {
              id: 'n1',
              name: 'Cyl',
              type: 'cylinder',
              params: { radius: 0.02, height: 0.05 },
              enabled: true,
            },
          ],
          mesh: createCylinderMesh(0.02, 0.05, 'standard', 7850),
          visible: true,
          position: [0, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        },
      ],
      selectedPartId: 'cyl_1',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    const fineRes = executeMcpToolOnEngineState(baseState, 'tessellate_part', {
      part_id: 'cyl_1',
      quality: 'fine',
      chord_tolerance: 0.0005,
    });
    assert.equal(fineRes.response.status, 'ok');
    assert.equal(fineRes.nextState.quality, 'fine');

    assert.throws(() =>
      executeMcpToolOnEngineState(baseState, 'tessellate_part', {
        part_id: 'cyl_1',
        quality: 'ultra_invalid',
      })
    );
    assert.throws(() =>
      executeMcpToolOnEngineState(baseState, 'tessellate_part', {
        part_id: 'cyl_1',
        chord_tolerance: -0.001,
      })
    );
  });

  it('verifies BUG-017: FEA unconstrained model rejection, zero-load zero-response, and Axial Rod Tension benchmark', () => {
    // 1. Axial Rod Tension benchmark: L = 1.0 m, A = 0.01 x 0.01 m^2 = 1e-4 m^2, E = 200 GPa, F = 2000 N along X
    // Analytical: dL = F*L / (E*A) = 2000 * 1.0 / (200e9 * 1e-4) = 1e-4 m = 0.100 mm
    // Analytical: sigma = F / A = 2000 / 1e-4 = 20e6 Pa = 20.0 MPa
    const rodMesh = createBoxMesh(1.0, 0.01, 0.01, 7850);
    const steel200GPa = {
      ...DEFAULT_MATERIALS[0],
      youngsModulus: 200e9,
      yieldStrength: 250e6,
    };
    const rodPart = {
      id: 'axial_rod',
      name: 'Axial Rod 1m',
      materialId: steel200GPa.id,
      dag: [],
      mesh: rodMesh,
      visible: true,
      position: [0, 0, 0] as [number, number, number],
      rotation: [0, 0, 0] as [number, number, number],
      scale: [1, 1, 1] as [number, number, number],
    };

    const axialOut = runLinearFeaSolver(rodPart, steel200GPa, [
      { region: 'min_x', type: 'fixed' },
      { region: 'max_x', type: 'force', forceVector: [2000, 0, 0] },
    ]);
    // 3D TET4 with Poisson contraction (nu = 0.29) and fixed face lateral constraint exhibits slight boundary stiffening (0.097 mm vs 0.100 mm 1D rod)
    assert.ok(Math.abs(axialOut.result.maxDisplacementMm - 0.1) < 0.005);
    assert.ok(Math.abs(axialOut.result.maxVonMisesMPa - 20.0) < 0.5);

    // 2. Zero load [0, 0, 0] must yield exactly 0 displacement and 0 von Mises stress
    const zeroOut = runLinearFeaSolver(rodPart, steel200GPa, [
      { region: 'min_x', type: 'fixed' },
      { region: 'max_x', type: 'force', forceVector: [0, 0, 0] },
    ]);
    assert.equal(zeroOut.result.maxDisplacementMm, 0);
    assert.equal(zeroOut.result.maxVonMisesMPa, 0);

    // 3. Unconstrained model (no fixed boundary condition) must throw
    assert.throws(() =>
      runLinearFeaSolver(rodPart, steel200GPa, [
        { region: 'max_x', type: 'force', forceVector: [1000, 0, 0] },
      ])
    );

    // 4. Kirsch Stress Concentration on Plate with Hole: F_x = 10 kN on 0.2 x 0.1 x 0.01 plate with d=0.03 hole
    // Net area A_net = 7e-4 m^2 => nominal stress = 14.28 MPa.
    // Kirsch concentration Kt produces peak stress > nominal stress.
    const plateMesh = applyHolesToMesh(
      createBoxMesh(0.2, 0.1, 0.01, 7850),
      [{ position: [0, 0, 0], normal: [0, 0, 1], radius: 0.015, depth: 0.02 }]
    );
    const platePart = {
      id: 'plate_hole',
      name: 'Kirsch Plate',
      materialId: steel200GPa.id,
      dag: [],
      mesh: plateMesh,
      visible: true,
      position: [0, 0, 0] as [number, number, number],
      rotation: [0, 0, 0] as [number, number, number],
      scale: [1, 1, 1] as [number, number, number],
    };
    const kirschOut = runLinearFeaSolver(platePart, steel200GPa, [
      { region: 'min_x', type: 'fixed' },
      { region: 'max_x', type: 'force', forceVector: [10000, 0, 0] },
    ], 'medium');
    assert.ok(kirschOut.result.maxVonMisesMPa > 14.28, 'Peak stress must exceed nominal stress at hole boundary');
  });

  it('executes 50 deterministic seeded DAG fuzzing chains (2-6 ops each) with 0 panics and 100% watertight manifold output', () => {
    let seed = 0x20261101;
    const nextRand = () => {
      seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
      return seed / 0x100000000;
    };

    for (let chainIdx = 0; chainIdx < 50; chainIdx++) {
      let state: EngineStateSnapshot = {
        parts: [],
        selectedPartId: '',
        joints: [],
        materials: [...DEFAULT_MATERIALS],
        feaResult: null,
        physicsFrames: [],
        quality: 'standard',
        renderMode: 'shaded',
      };

      const partId = `fuzz_part_${chainIdx}`;
      const baseChoice = chainIdx % 5;
      if (baseChoice === 0) {
        state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
          part_id: partId,
          primitive_type: 'box',
          params: {
            width: 0.08 + nextRand() * 0.06,
            height: 0.06 + nextRand() * 0.04,
            depth: 0.08 + nextRand() * 0.06,
          },
        }).nextState;
      } else if (baseChoice === 1) {
        state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
          part_id: partId,
          primitive_type: 'cylinder',
          params: {
            radius: 0.03 + nextRand() * 0.02,
            height: 0.06 + nextRand() * 0.04,
          },
        }).nextState;
      } else if (baseChoice === 2) {
        state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
          part_id: partId,
          primitive_type: 'polygon_prism',
          params: {
            sides: 6 + (chainIdx % 3) * 2,
            outer_radius: 0.025 + nextRand() * 0.015,
            height: 0.03 + nextRand() * 0.02,
            chamfer_radius: 0.002,
          },
        }).nextState;
      } else if (baseChoice === 3) {
        state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
          part_id: partId,
          primitive_type: 'spur_gear',
          params: {
            teeth: 12 + (chainIdx % 12),
            module_mm: 2.0,
            face_width: 0.015,
            bore_radius: 0.006,
            hub_radius: 0.012,
            hub_Length: 0.005,
            keyway_width: 0.003,
            keyway_depth: 0.0015,
          },
        }).nextState;
      } else {
        state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
          part_id: partId,
          primitive_type: 'wheel_rim',
          params: {
            outer_radius: 0.22,
            rim_width: 0.12,
            spokes: 5 + (chainIdx % 4),
          },
        }).nextState;
      }

      const extraOps = 1 + (chainIdx % 4);
      for (let step = 0; step < extraOps; step++) {
        if (step % 2 === 0 && baseChoice <= 2) {
          state = executeMcpToolOnEngineState(state, 'cut_hole', {
            part_id: partId,
            radius: 0.004 + nextRand() * 0.003,
            depth: 0.15,
            offset_x: (nextRand() - 0.5) * 0.01,
            offset_z: (nextRand() - 0.5) * 0.01,
          }).nextState;
        } else {
          const sx = step === 1 && chainIdx % 7 === 0 ? -1 : 1;
          state = executeMcpToolOnEngineState(state, 'transform_part', {
            part_id: partId,
            translation: [nextRand() * 0.01, nextRand() * 0.01, 0],
            rotation_deg: [0, 0, Math.round(nextRand() * 45)],
            scale: [sx, 1, 1],
          }).nextState;
        }
      }

      const mesh = state.parts[0].mesh;
      assert.equal(mesh.isWatertight, true, `Chain ${chainIdx} must be watertight`);
      assert.equal(mesh.boundaryEdgesCount, 0, `Chain ${chainIdx} must have 0 boundary edges`);
      assert.equal(mesh.nonManifoldEdgesCount, 0, `Chain ${chainIdx} must have 0 non-manifold edges`);
      assert.equal(mesh.degenerateTrianglesCount, 0, `Chain ${chainIdx} must have 0 degenerate triangles`);
      assert.equal(mesh.isOutwardOriented, true, `Chain ${chainIdx} must have outward normals`);
      assert.ok(mesh.volume > 0, `Chain ${chainIdx} must have positive volume`);
    }
  });

  it('verifies BUG-018: zero <1 deg slivers and <=1% <5 deg slivers across all primitives, CSG chains, and SKEPTIC stress tests', () => {
    const cases = [
      { name: 'box', mesh: createBoxMesh(0.1, 0.04, 0.05, 7850), expectedGenus: 0 },
      { name: 'cylinder_std', mesh: createCylinderMesh(0.025, 0.08, 'standard', 7850), expectedGenus: 0 },
      { name: 'cylinder_fine', mesh: createCylinderMesh(0.025, 0.08, 'fine', 7850), expectedGenus: 0 },
      { name: 'sphere_std', mesh: createSphereMesh(0.035, 'standard', 7850), expectedGenus: 0 },
      { name: 'cone_sharp', mesh: createConeMesh(0.03, 0.0, 0.07, 'standard', 7850), expectedGenus: 0 },
      { name: 'cone_frustum', mesh: createConeMesh(0.035, 0.015, 0.06, 'standard', 7850), expectedGenus: 0 },
      {
        name: 'polygon_prism_hex',
        mesh: createPolygonPrismMesh(6, 0.024 / Math.sqrt(3), 0.018, 0.002, 7850, 0.005, 0.0015, 0.0008),
        expectedGenus: 1,
      },
      {
        name: 'spur_gear_20t',
        mesh: createSpurGearMesh(20, 2.0, 20, 0.015, 0.006, 0.024, 0.008, 0.004, 0.002, 7850),
        expectedGenus: 1,
      },
      {
        name: 'spur_gear_42t_m1_stress',
        mesh: createSpurGearMesh(42, 1.0, 20, 0.012, 0.005, 0.018, 0.006, 0.003, 0.0015, 7850),
        expectedGenus: 1,
      },
      {
        name: 'revolve_partial_180',
        mesh: createRevolveMesh(
          [
            [0.01, -0.02],
            [0.03, -0.02],
            [0.03, 0.02],
            [0.01, 0.02],
          ],
          180,
          'standard',
          7850
        ),
        expectedGenus: 0,
      },
      {
        name: 'wheel_rim_5spoke',
        mesh: createWheelRimMesh(0.4572, 0.2159, 5, 0.15, 0.065, 5),
        expectedGenus: 11,
      },
      {
        name: 'wheel_rim_10spoke_stress',
        mesh: createWheelRimMesh(0.4572, 0.2159, 10, 0.15, 0.065, 5),
        expectedGenus: 16,
      },
      {
        name: 'csg_chain_two_holes',
        mesh: applyHolesToMesh(createBoxMesh(0.1, 0.04, 0.05, 7850), [
          { position: [-0.025, 0, 0], normal: [0, 0, -1], radius: 0.01, depth: 0.05 },
          { position: [0.025, 0, 0], normal: [0, 0, -1], radius: 0.01, depth: 0.05 },
        ]),
        expectedGenus: 2,
      },
    ];

    for (const c of cases) {
      const report = validatePartMesh(c.name, c.mesh, c.expectedGenus);
      assert.equal(report.isWatertight, true, `${c.name} must be watertight`);
      assert.equal(report.boundaryEdgesCount, 0, `${c.name} must have 0 boundary edges`);
      assert.equal(report.nonManifoldEdgesCount, 0, `${c.name} must have 0 non-manifold edges`);
      assert.equal(report.inconsistentEdgesCount, 0, `${c.name} must have 0 inconsistent edges`);
      assert.equal(report.isOutwardOriented, true, `${c.name} must be outward oriented`);
      assert.equal(report.eulerGenus, c.expectedGenus, `${c.name} genus mismatch`);
      assert.equal(report.lt1DegCount, 0, `${c.name} must have 0 triangles < 1 deg`);
      assert.ok(
        report.lt5DegRatio <= 0.01,
        `${c.name} <5 deg ratio (${report.lt5DegRatio}) must be <= 1%`
      );
      assert.equal(report.status, 'PASS', `${c.name} must pass strict mesh validation`);
    }

    // SKEPTIC negative verification: anisotropic scale [1, 1, 0.002] on a cylinder stretches triangles into <1 deg slivers
    // and MUST be caught and rejected by the strict sliver quality gate!
    const squashed = applyTransformToMesh(
      createCylinderMesh(0.025, 0.08, 'standard', 7850),
      [0, 0, 0],
      [0, 0, 0],
      [1, 1, 0.002],
      7850
    );
    const squashedDefaultReport = validatePartMesh('squashed_cyl', squashed);
    assert.equal(squashedDefaultReport.status, 'PASS');
    assert.ok(squashedDefaultReport.warnings.length > 0);
    const squashedReport = validatePartMesh('squashed_cyl', squashed, undefined, true);
    assert.ok(squashedReport.lt5DegRatio > 0.01 || squashedReport.lt1DegCount > 0);
    assert.equal(squashedReport.status, 'FAIL', 'Sliver-contaminated mesh must fail strict validation gate');
  });

  it('verifies BUG-020: Rust vs TS parity for 3D CSG booleans, transactional modify_feature rollback, and validate_mesh nested fields', () => {
    const initialState: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    // 1. Create Part A (Box 0.1 x 0.1 x 0.1 at origin, volume = 0.001 m^3)
    const s1 = executeMcpToolOnEngineState(initialState, 'add_feature_primitive', {
      part_id: 'box_a',
      primitive_type: 'box',
      params: { width: 0.1, height: 0.1, depth: 0.1 },
    }).nextState;

    // 2. Create Part B (Box 0.1 x 0.1 x 0.1 shifted by dx=0.05)
    const s2 = executeMcpToolOnEngineState(s1, 'add_feature_primitive', {
      part_id: 'box_b',
      primitive_type: 'box',
      params: { width: 0.1, height: 0.1, depth: 0.1 },
    }).nextState;
    const s3 = executeMcpToolOnEngineState(s2, 'transform_part', {
      part_id: 'box_b',
      translation: [0.05, 0, 0],
    }).nextState;

    // 3. Test 3D CSG Boolean Difference (A \ B)
    const diffRes = executeMcpToolOnEngineState(s3, 'boolean_difference', {
      part_a_id: 'box_a',
      part_b_id: 'box_b',
      new_part_id: 'part_diff',
    });
    assert.equal(diffRes.response.status, 'ok');
    const partDiff = diffRes.nextState.parts.find((p) => p.id === 'part_diff');
    assert.ok(partDiff, 'part_diff must be created in engine state');
    // Volume: Part A is 0.001 m^3, overlap is 0.05 * 0.1 * 0.1 = 0.0005 m^3. Result = 0.0005 m^3
    assert.ok(
      Math.abs(partDiff.mesh.volume - 0.0005) < 1e-5,
      `Expected difference volume 0.0005, got ${partDiff.mesh.volume}`
    );
    assert.equal(partDiff.mesh.isWatertight, true, 'CSG difference must be watertight');
    assert.equal(partDiff.mesh.boundaryEdgesCount, 0, 'CSG difference must have 0 boundary edges');

    // 4. Test 3D CSG Boolean Intersection (A ∩ B)
    const interRes = executeMcpToolOnEngineState(s3, 'boolean_intersection', {
      part_a_id: 'box_a',
      part_b_id: 'box_b',
      new_part_id: 'part_inter',
    });
    assert.equal(interRes.response.status, 'ok');
    const partInter = interRes.nextState.parts.find((p) => p.id === 'part_inter');
    assert.ok(partInter, 'part_inter must be created');
    assert.ok(
      Math.abs(partInter.mesh.volume - 0.0005) < 1e-5,
      `Expected intersection volume 0.0005, got ${partInter.mesh.volume}`
    );
    assert.equal(partInter.mesh.isWatertight, true, 'CSG intersection must be watertight');
    assert.equal(partInter.mesh.boundaryEdgesCount, 0, 'CSG intersection must have 0 boundary edges');

    // 5. Test 3D CSG Boolean Union (A ∪ B)
    const unionRes = executeMcpToolOnEngineState(s3, 'boolean_union', {
      part_a_id: 'box_a',
      part_b_id: 'box_b',
      new_part_id: 'part_union',
    });
    assert.equal(unionRes.response.status, 'ok');
    const partUnion = unionRes.nextState.parts.find((p) => p.id === 'part_union');
    assert.ok(partUnion, 'part_union must be created');
    // Union volume: 0.001 + 0.001 - 0.0005 = 0.0015 m^3
    assert.ok(
      Math.abs(partUnion.mesh.volume - 0.0015) < 1e-5,
      `Expected union volume 0.0015, got ${partUnion.mesh.volume}`
    );
    assert.equal(partUnion.mesh.isWatertight, true, 'CSG union must be watertight');
    assert.equal(partUnion.mesh.boundaryEdgesCount, 0, 'CSG union must have 0 boundary edges');

    // 6. Test modify_feature transactional rollback on invalid params
    const boxBefore = JSON.stringify(s1.parts[0]);
    assert.throws(() =>
      executeMcpToolOnEngineState(s1, 'modify_feature', {
        part_id: 'box_a',
        node_id: s1.parts[0].dag[0].id,
        params: { width: -0.05 }, // invalid negative dimension
      })
    );
    const boxAfter = JSON.stringify(s1.parts[0]);
    assert.equal(boxBefore, boxAfter, 'Original part state must remain unchanged after failed modify_feature');

    // 7. Test unified validate_mesh nested fields parity
    const valRes = executeMcpToolOnEngineState(diffRes.nextState, 'validate_mesh', {
      part_id: 'part_diff',
    }).response;
    assert.equal(valRes.status, 'PASS');
    // Top level
    assert.equal(valRes.is_watertight, true);
    assert.equal(valRes.boundary_edges_count, 0);
    assert.equal(valRes.non_manifold_edges_count, 0);
    // Nested topology
    assert.ok(valRes.topology, 'Must contain nested topology');
    assert.equal(valRes.topology.is_watertight, true);
    assert.equal(valRes.topology.boundary_edges_count, 0);
    // Nested geometry
    assert.ok(valRes.geometry, 'Must contain nested geometry');
    assert.ok(Math.abs(valRes.geometry.volume - 0.0005) < 1e-5);
    assert.ok(Array.isArray(valRes.geometry.centroid));
    assert.ok(valRes.geometry.bounding_box);
    // Nested angle stats
    assert.ok(valRes.angle_stats, 'Must contain nested angle_stats');
    assert.equal(valRes.angle_stats.lt1_deg_count, 0);
    assert.ok(valRes.angle_stats.angle_histogram);

    // 8. SKEPTIC challenges:
    // SKEPTIC 1: Boolean operation with non-existent part must fail cleanly
    assert.throws(() =>
      executeMcpToolOnEngineState(s3, 'boolean_difference', {
        part_a_id: 'box_a',
        part_b_id: 'ghost_part_404',
      })
    );
    // SKEPTIC 2: Mid-chain modification rollback on part with multiple nodes
    const chained = executeMcpToolOnEngineState(s1, 'cut_hole', {
      part_id: 'box_a',
      position: [0, 0, 0],
      normal: [0, 0, -1],
      radius: 0.01,
      depth: 0.1,
    }).nextState;
    const chainedSnap = JSON.stringify(chained.parts[0]);
    assert.throws(() =>
      executeMcpToolOnEngineState(chained, 'modify_feature', {
        part_id: 'box_a',
        node_id: chained.parts[0].dag[1].id,
        params: { radius: -0.02 },
      })
    );
    assert.equal(JSON.stringify(chained.parts[0]), chainedSnap);
    // SKEPTIC 3: Slicing identical overlapping meshes in boolean difference (A \ A)
    const selfDiff = executeMcpToolOnEngineState(s1, 'boolean_difference', {
      part_a_id: 'box_a',
      part_b_id: 'box_a',
      new_part_id: 'empty_solid',
    });
    // Self difference produces empty geometry or 0 volume
    const emptyMesh = selfDiff.nextState.parts.find((p) => p.id === 'empty_solid')?.mesh;
    assert.ok(emptyMesh);
    assert.ok(emptyMesh.volume < 1e-7 || emptyMesh.triangleCount === 0);
  });

  it('verifies BUG-021: 45 Rust / 33 TS MCP tools documentation & contract parity across README, setup guides, architecture, PROJECT_CONTEXT, and API reference', () => {
    // 1. Verify exactly 33 tools in TS catalog with unique names (28 baseline + 3 kinematics + 2 sculpting tools)
    assert.equal(MCP_TOOLS_CATALOG.length, 33, 'Catalog must contain exactly 33 TS tools');
    const catalogNames = new Set(MCP_TOOLS_CATALOG.map((t) => t.name));
    assert.equal(catalogNames.size, 33, 'All 33 tool names must be unique');
    assert.equal(TS_MCP_TOOLS_COUNT, 33, 'TS_MCP_TOOLS_COUNT must equal 33');
    assert.equal(RUST_MCP_TOOLS_COUNT, 45, 'RUST_MCP_TOOLS_COUNT must equal 45');
    assert.equal(DEFAULT_BRIDGE_STATUS.activeToolsCount, 33, 'DEFAULT_BRIDGE_STATUS must report 33 TS tools in hybrid mode');

    // Expected 28 baseline tools + 3 kinematics tools + 2 sculpting tools in TS catalog
    const EXPECTED_28_TOOLS = [
      'create_part',
      'list_parts',
      'delete_part',
      'add_feature_primitive',
      'cut_hole',
      'cut_helical_groove',
      'modify_feature',
      'get_feature_tree',
      'boolean_difference',
      'boolean_union',
      'boolean_intersection',
      'transform_part',
      'tessellate_part',
      'query_part_geometry',
      'validate_mesh',
      'define_material',
      'batch_cad_operations',
      'create_joint',
      'set_joint_motor',
      'run_physics_simulation',
      'run_fea_analysis',
      'get_fea_heatmap_image',
      'capture_viewport',
      'export_stl',
      'get_simulation_metrics_json',
      'open_preview_window',
      'import_stl',
      'optimize_feature_tree',
    ];
    const EXPECTED_33_TS_TOOLS = [
      ...EXPECTED_28_TOOLS,
      'analyze_mechanism',
      'check_interference',
      'sweep_joint',
      'sculpt_stroke',
      'subdivide_mesh',
    ];
    const EXPECTED_45_RUST_TOOLS = [
      ...EXPECTED_33_TS_TOOLS,
      'set_units',
      'save_project',
      'load_project',
      'set_requirements',
      'check_requirements',
      'get_scene_summary',
      'get_part_load_cases',
      'run_fea_from_simulation',
      'check_gear_strength',
      'apply_recipe',
      'bake_coupled_simulation',
      'query_simulation_frame',
    ];

    for (const tool of EXPECTED_33_TS_TOOLS) {
      assert.ok(catalogNames.has(tool), `Missing tool '${tool}' in MCP catalog`);
    }

    // 2. Automated Contract check against README.md (all 45 Rust MCP tools)
    const readmeContent = fs.readFileSync(path.resolve(process.cwd(), 'README.md'), 'utf-8');
    assert.ok(readmeContent.includes('45 Tools'), 'README.md must state 45 Tools');
    assert.ok(readmeContent.includes('45 инструмент'), 'README.md must state 45 инструмент');
    for (const tool of EXPECTED_45_RUST_TOOLS) {
      assert.ok(
        readmeContent.includes(`\`${tool}\``),
        `README.md missing documented entry for tool '${tool}'`
      );
    }
    assert.ok(readmeContent.includes('is_fixed'), 'README must document is_fixed parameter');
    assert.ok(readmeContent.includes('gear'), 'README must document gear joint');
    assert.ok(readmeContent.includes('debug_mode'), 'README must document debug_mode parameter');

    // 3. Automated Contract check against docs/CLAUDE_DESKTOP_SETUP.md (all 45 Rust MCP tools)
    const claudeContent = fs.readFileSync(path.resolve(process.cwd(), 'docs/CLAUDE_DESKTOP_SETUP.md'), 'utf-8');
    assert.ok(claudeContent.includes('45 инженерных инструментов'), 'Claude setup must state 45 tools');
    for (const tool of EXPECTED_45_RUST_TOOLS) {
      assert.ok(
        claudeContent.includes(`\`${tool}\``),
        `docs/CLAUDE_DESKTOP_SETUP.md missing tool '${tool}'`
      );
    }

    // 4. Automated Contract check against docs/ANTIGRAVITY_SETUP.md
    const antigravityContent = fs.readFileSync(path.resolve(process.cwd(), 'docs/ANTIGRAVITY_SETUP.md'), 'utf-8');
    assert.ok(
      antigravityContent.includes('45 инженерных инструментов'),
      'Antigravity setup must state 45 tools'
    );

    // 5. Automated Contract check against docs/ARCHITECTURE.md
    const archContent = fs.readFileSync(path.resolve(process.cwd(), 'docs/ARCHITECTURE.md'), 'utf-8');
    assert.ok(archContent.includes('45 инструмента MCP') || archContent.includes('45 инструментов MCP'), 'ARCHITECTURE.md must state 45 MCP tools');
    assert.ok(archContent.includes('45 строгого JSON-Schema') || archContent.includes('45 строгих JSON-Schema'), 'ARCHITECTURE.md must state 45 JSON-Schema tool definitions');
    assert.ok(archContent.includes('Gear'), 'ARCHITECTURE.md must document Gear joint');
    assert.ok(archContent.includes('WheelRim'), 'ARCHITECTURE.md must document WheelRim primitive');
    assert.ok(archContent.includes('SpurGear'), 'ARCHITECTURE.md must document SpurGear primitive');
    assert.ok(archContent.includes('src/cad'), 'ARCHITECTURE.md must document TypeScript CAD layer');

    // 6. Automated Contract check against docs/MCP_API_REFERENCE.md and PROJECT_CONTEXT.md (all 45 Rust tools)
    const apiRefContent = fs.readFileSync(path.resolve(process.cwd(), 'docs/MCP_API_REFERENCE.md'), 'utf-8');
    const projectCtxContent = fs.readFileSync(path.resolve(process.cwd(), 'PROJECT_CONTEXT.md'), 'utf-8');
    for (const tool of EXPECTED_45_RUST_TOOLS) {
      assert.ok(
        apiRefContent.includes(`\`${tool}\``),
        `docs/MCP_API_REFERENCE.md missing tool '${tool}'`
      );
      assert.ok(
        projectCtxContent.includes(`\`${tool}\``),
        `PROJECT_CONTEXT.md missing tool '${tool}'`
      );
    }

    // 7. Verify TS workbenches metadata reflects current tool counts without stale hardcoded counts ('28', '41 Rust', '43 Rust')
    const optimizerBench = ENGINEERING_WORKBENCHES.find((w) => w.id === 'optimizer');
    assert.ok(optimizerBench);
    assert.ok(!optimizerBench.subtitle.includes('28'), 'Optimizer workbench subtitle must not contain stale 28 count');
    assert.ok(!optimizerBench.subtitle.includes('41 Rust'), 'Optimizer workbench subtitle must not contain stale 41 Rust count');
    assert.ok(!optimizerBench.subtitle.includes('43 Rust'), 'Optimizer workbench subtitle must not contain stale 43 Rust count');
    assert.ok(
      optimizerBench.subtitle.includes(`${RUST_MCP_TOOLS_COUNT} Rust`),
      `Optimizer workbench subtitle must include "${RUST_MCP_TOOLS_COUNT} Rust"`
    );
    assert.ok(
      optimizerBench.subtitle.includes(`${TS_MCP_TOOLS_COUNT} TS`),
      `Optimizer workbench subtitle must include "${TS_MCP_TOOLS_COUNT} TS"`
    );
  });

  it('verifies BUG-022: comprehensive coverage in physics (all joints, limits, 0s/10s), STL I/O edge cases, mid-chain modify_feature, and CSG degeneracies', () => {
    // 1. Physics Coverage: All joint types (revolute, prismatic, spherical, fixed, gear) with limits
    const state0: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    const sP1 = executeMcpToolOnEngineState(state0, 'create_part', {
      part_id: 'base',
      is_fixed: true,
      material: 'steel_structural_aisi1020',
    }).nextState;
    const sP2 = executeMcpToolOnEngineState(sP1, 'create_part', {
      part_id: 'arm',
      is_fixed: false,
      material: 'aluminum_6061_t6',
    }).nextState;
    const sP3 = executeMcpToolOnEngineState(sP2, 'create_part', {
      part_id: 'slider',
      is_fixed: false,
      material: 'aluminum_6061_t6',
    }).nextState;

    // Revolute joint with limits (explicit SI radians & meters)
    const jRev = executeMcpToolOnEngineState(sP3, 'create_joint', {
      joint_type: 'revolute',
      part_a: 'base',
      part_b: 'arm',
      anchor_a: [0, 0, 0],
      anchor_b: [0, 0, 0],
      axis: [0, 0, 1],
      limits: [-Math.PI / 2, Math.PI / 2],
      limits_unit: 'rad',
      length_unit: 'm',
    }).nextState;

    // Prismatic joint with limits (explicit SI meters)
    const jPrism = executeMcpToolOnEngineState(jRev, 'create_joint', {
      joint_type: 'prismatic',
      part_a: 'arm',
      part_b: 'slider',
      anchor_a: [0, 0, 0],
      anchor_b: [0, 0, 0],
      axis: [1, 0, 0],
      limits: [-0.05, 0.05],
      length_unit: 'm',
    }).nextState;

    // Spherical joint (explicit SI meters)
    const jSph = executeMcpToolOnEngineState(jPrism, 'create_joint', {
      joint_type: 'spherical',
      part_a: 'base',
      part_b: 'arm',
      anchor_a: [0, 0, 0.1],
      anchor_b: [0, 0, 0],
      length_unit: 'm',
    }).nextState;
    assert.deepEqual(jSph.joints[2].anchor, [0, 0, 0.1]);
    assert.deepEqual(jSph.joints[2].anchorB, [0, 0, 0]);

    // Fixed joint
    const jFix = executeMcpToolOnEngineState(jSph, 'create_joint', {
      joint_type: 'fixed',
      part_a: 'base',
      part_b: 'slider',
    }).nextState;

    // Gear joint with ratio
    const jGear = executeMcpToolOnEngineState(jFix, 'create_joint', {
      joint_type: 'gear',
      part_a: 'arm',
      part_b: 'slider',
      ratio: -2.5,
    }).nextState;
    assert.equal(jGear.joints.length, 5);
    assert.equal(jGear.joints[4].anchorB, undefined);

    // Physics duration rejection: 0s or negative must throw
    assert.throws(
      () =>
        executeMcpToolOnEngineState(jGear, 'run_physics_simulation', {
          duration_seconds: 0,
        }),
      /duration_seconds > 0/
    );
    assert.throws(
      () =>
        executeMcpToolOnEngineState(jGear, 'run_physics_simulation', {
          duration_seconds: -2.0,
        }),
      /duration_seconds > 0/
    );

    // Physics long run: 10.0 seconds simulation runs without divergence
    const sim10 = executeMcpToolOnEngineState(jGear, 'run_physics_simulation', {
      duration_seconds: 10.0,
      step_size_ms: 16.6667,
    });
    assert.equal(sim10.response.success, true);
    assert.ok(sim10.response.steps_simulated >= 500);
    assert.ok(Array.isArray(sim10.response.collisions));

    // 2. STL I/O Edge Cases
    // A. Empty buffer (0 bytes) must throw
    assert.throws(
      () => parseStlBuffer(new ArrayBuffer(0)),
      /STL buffer is empty/
    );

    // B. Truncated binary buffer (84 bytes claiming 100 triangles, but missing triangle records)
    const truncatedBuf = new ArrayBuffer(84 + 10);
    const truncView = new DataView(truncatedBuf);
    truncView.setUint32(80, 100, true); // claims 100 triangles
    assert.throws(
      () => parseStlBuffer(truncatedBuf),
      /Corrupt|Truncated/
    );

    // C. Corrupt ASCII buffer (header without valid vertices)
    const emptyAscii = new TextEncoder().encode('solid empty_model\nendsolid empty_model').buffer;
    assert.throws(
      () => parseStlBuffer(emptyAscii),
      /zero valid triangle vertices/
    );

    // D. Corrupt non-ASCII arbitrary noise buffer
    const noise = new Uint8Array([0xde, 0xad, 0xbe, 0xef, 0x01, 0x02, 0x03]).buffer;
    assert.throws(
      () => parseStlBuffer(noise),
      /Corrupt/
    );

    // E. Binary STL round-trip geometry loop (box volume within 0.01%)
    const originalBox = createBoxMesh(0.12, 0.08, 0.05, 7850);
    const exportedStl = exportMeshToStlBinary(originalBox, 'part_roundtrip');
    const importedBox = parseStlBuffer(exportedStl, 7850);
    assert.ok(
      Math.abs(importedBox.volume - originalBox.volume) / originalBox.volume < 1e-4,
      'STL round-trip volume preservation'
    );
    assert.equal(importedBox.isWatertight, true);
    assert.equal(importedBox.boundaryEdgesCount, 0);

    // 3. Mid-chain modify_feature on 5-node DAG
    const chainBox = executeMcpToolOnEngineState(state0, 'add_feature_primitive', {
      part_id: 'multi_node_part',
      primitive_type: 'box',
      params: { width: 0.15, height: 0.05, depth: 0.08 },
    }).nextState;
    const c1 = executeMcpToolOnEngineState(chainBox, 'cut_hole', {
      part_id: 'multi_node_part',
      position: [-0.04, 0, 0],
      normal: [0, 0, -1],
      radius: 0.006,
      depth: 0.08,
    }).nextState;
    const c2 = executeMcpToolOnEngineState(c1, 'cut_hole', {
      part_id: 'multi_node_part',
      position: [0, 0, 0],
      normal: [0, 0, -1],
      radius: 0.005,
      depth: 0.08,
    }).nextState;
    const c3 = executeMcpToolOnEngineState(c2, 'cut_hole', {
      part_id: 'multi_node_part',
      position: [0.04, 0, 0],
      normal: [0, 0, -1],
      radius: 0.006,
      depth: 0.08,
    }).nextState;
    const c4 = executeMcpToolOnEngineState(c3, 'transform_part', {
      part_id: 'multi_node_part',
      translation: [0, 0.01, 0],
    }).nextState;

    const initialVol = c4.parts[0].mesh.volume;
    const targetHoleId = c4.parts[0].dag[2].id; // Hole 2 in the middle
    // Enlarge Hole 2 radius from 0.005 to 0.009
    const modified = executeMcpToolOnEngineState(c4, 'modify_feature', {
      part_id: 'multi_node_part',
      node_id: targetHoleId,
      params: { radius: 0.009 },
    }).nextState;

    const modifiedMesh = modified.parts[0].mesh;
    assert.ok(
      modifiedMesh.volume < initialVol,
      'Mid-chain hole enlargement must decrease solid volume'
    );
    assert.equal(modifiedMesh.eulerGenus, 3, 'All 3 holes must persist downstream');
    assert.equal(modifiedMesh.isWatertight, true);
    assert.equal(modifiedMesh.boundaryEdgesCount, 0);

    // 4. CSG Boolean Edge Cases
    const boxA = executeMcpToolOnEngineState(state0, 'add_feature_primitive', {
      part_id: 'cube_a',
      primitive_type: 'box',
      params: { width: 0.08, height: 0.08, depth: 0.08 },
    }).nextState;

    // A \ A: Self-difference produces empty solid
    const diffAA = executeMcpToolOnEngineState(boxA, 'boolean_difference', {
      part_a_id: 'cube_a',
      part_b_id: 'cube_a',
      new_part_id: 'res_diff_aa',
    });
    const meshAA = diffAA.nextState.parts.find((p) => p.id === 'res_diff_aa')?.mesh;
    assert.ok(meshAA);
    assert.ok(meshAA.volume < 1e-7 || meshAA.triangleCount === 0);

    // A ∪ A: Self-union preserves exact volume
    const unionAA = executeMcpToolOnEngineState(boxA, 'boolean_union', {
      part_a_id: 'cube_a',
      part_b_id: 'cube_a',
      new_part_id: 'res_union_aa',
    });
    const meshUnionAA = unionAA.nextState.parts.find((p) => p.id === 'res_union_aa')?.mesh;
    assert.ok(meshUnionAA);
    assert.ok(Math.abs(meshUnionAA.volume - boxA.parts[0].mesh.volume) < 1e-5);
    assert.equal(meshUnionAA.isWatertight, true);

    // Disjoint A and B (dx = 1.0 m)
    const boxBDisjoint = executeMcpToolOnEngineState(boxA, 'add_feature_primitive', {
      part_id: 'cube_disjoint',
      primitive_type: 'box',
      params: { width: 0.08, height: 0.08, depth: 0.08 },
    }).nextState;
    const boxBDisjointTrans = executeMcpToolOnEngineState(boxBDisjoint, 'transform_part', {
      part_id: 'cube_disjoint',
      translation: [1.0, 0, 0],
    }).nextState;

    // Disjoint difference A \ B = A
    const diffDisjoint = executeMcpToolOnEngineState(boxBDisjointTrans, 'boolean_difference', {
      part_a_id: 'cube_a',
      part_b_id: 'cube_disjoint',
      new_part_id: 'res_diff_disjoint',
    });
    const meshDiffDisjoint = diffDisjoint.nextState.parts.find((p) => p.id === 'res_diff_disjoint')?.mesh;
    assert.ok(meshDiffDisjoint);
    assert.ok(Math.abs(meshDiffDisjoint.volume - boxA.parts[0].mesh.volume) < 1e-5);

    // Disjoint intersection A ∩ B = 0
    const interDisjoint = executeMcpToolOnEngineState(boxBDisjointTrans, 'boolean_intersection', {
      part_a_id: 'cube_a',
      part_b_id: 'cube_disjoint',
      new_part_id: 'res_inter_disjoint',
    });
    const meshInterDisjoint = interDisjoint.nextState.parts.find((p) => p.id === 'res_inter_disjoint')?.mesh;
    assert.ok(meshInterDisjoint);
    assert.ok(meshInterDisjoint.volume < 1e-7 || meshInterDisjoint.triangleCount === 0);
  });

  it('verifies BUG-023: expanded DAG fuzzer across 5 seeds x 200 chains (1000 chains up to 10 ops) with 0 panics and watertight manifold topology', () => {
    const SEEDS = [101, 202, 303, 404, 505];
    const CHAINS_PER_SEED = 200;
    let totalChainsTested = 0;

    for (const seed of SEEDS) {
      let lcg = seed;
      const nextRand = () => {
        lcg = (lcg * 1664525 + 1013904223) >>> 0;
        return lcg / 4294967296;
      };

      for (let c = 0; c < CHAINS_PER_SEED; c++) {
        totalChainsTested++;
        const partId = `fuzz_s${seed}_c${c}`;
        let state: EngineStateSnapshot = {
          parts: [],
          selectedPartId: '',
          joints: [],
          materials: [...DEFAULT_MATERIALS],
          feaResult: null,
          physicsFrames: [],
          quality: 'draft',
          renderMode: 'shaded',
        };

        const basePrimType =
          c % 4 === 0
            ? 'box'
            : c % 4 === 1
              ? 'cylinder'
              : c % 4 === 2
                ? 'cone'
                : 'polygon_prism';

        state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
          part_id: partId,
          primitive_type: basePrimType,
          params: {
            width: 0.08 + nextRand() * 0.04,
            height: 0.06 + nextRand() * 0.04,
            depth: 0.08 + nextRand() * 0.04,
            radius: 0.03 + nextRand() * 0.02,
            radius_bottom: 0.03 + nextRand() * 0.02,
            radius_top: 0.015,
            sides: 6,
            outer_radius: 0.035,
          },
        }).nextState;

        // Chain up to 6 extra operations
        const chainLen = 1 + (c % 6);
        for (let step = 0; step < chainLen; step++) {
          if (step % 2 === 0 && (basePrimType === 'box' || basePrimType === 'cylinder')) {
            state = executeMcpToolOnEngineState(state, 'cut_hole', {
              part_id: partId,
              radius: 0.004 + nextRand() * 0.003,
              depth: 0.12,
              offset_x: (nextRand() - 0.5) * 0.01,
              offset_z: (nextRand() - 0.5) * 0.01,
            }).nextState;
          } else {
            const sx = step === 1 && c % 11 === 0 ? -1 : 1;
            state = executeMcpToolOnEngineState(state, 'transform_part', {
              part_id: partId,
              translation: [nextRand() * 0.01, nextRand() * 0.01, 0],
              rotation_deg: [0, 0, Math.round(nextRand() * 45)],
              scale: [sx, 1, 1],
            }).nextState;
          }
        }

        const mesh = state.parts[0].mesh;
        assert.equal(mesh.isWatertight, true, `Fuzzer chain ${partId} must be watertight`);
        assert.equal(mesh.boundaryEdgesCount, 0, `Fuzzer chain ${partId} must have 0 boundary edges`);
        assert.equal(mesh.nonManifoldEdgesCount, 0, `Fuzzer chain ${partId} must have 0 non-manifold edges`);
        assert.equal(mesh.degenerateTrianglesCount, 0, `Fuzzer chain ${partId} must have 0 degenerate triangles`);
        assert.equal(mesh.isOutwardOriented, true, `Fuzzer chain ${partId} must have outward normals`);
        assert.ok(mesh.volume > 0, `Fuzzer chain ${partId} must have positive volume`);
      }
    }

    assert.equal(totalChainsTested, 1000, 'Exactly 1,000 fuzzer chains must be executed');
  });

  it('supports P2-T13 custom joint_id, cut_hole through: true, revolve.inner_radius, polygon_prism aliases, and material ID aliases', () => {
    let state: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    // 1. Annular bushing via revolve with 2-point profile + inner_radius and brass_c36000 alias
    state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 't07_bushing',
      material: 'brass_c36000',
      primitive_type: 'revolve',
      params: {
        profile: [
          [0.035, -0.04],
          [0.035, 0.04],
        ],
        inner_radius: 0.015,
        angle_deg: 360,
      },
    }).nextState;
    const bushing = state.parts.find((p) => p.id === 't07_bushing')!;
    assert.equal(bushing.mesh.isWatertight, true);
    assert.equal(bushing.mesh.eulerGenus, 1);

    // 2. Hex nut M10 with polygon_prism (outer_radius/chamfer_radius) + cut_hole (through: true)
    state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 't08_nut_m10',
      material: 'steel_high_strength_4140',
      primitive_type: 'polygon_prism',
      params: {
        sides: 6,
        outer_radius: 0.0098,
        height: 0.008,
        chamfer_radius: 0.0008,
      },
    }).nextState;
    state = executeMcpToolOnEngineState(state, 'cut_hole', {
      part_id: 't08_nut_m10',
      position: [0, 0, 0],
      normal: [0, 0, -1],
      radius: 0.00425,
      through: true,
    }).nextState;
    const nut = state.parts.find((p) => p.id === 't08_nut_m10')!;
    assert.equal(nut.mesh.isWatertight, true);
    assert.equal(nut.mesh.eulerGenus, 1);

    // 3. Custom joint_id in create_joint + set_joint_motor
    const jRes = executeMcpToolOnEngineState(state, 'create_joint', {
      joint_id: 'j_custom_bushing',
      joint_type: 'revolute',
      part_a: 'ground',
      part_b: 't07_bushing',
      axis: [0, 0, 1],
    });
    state = jRes.nextState;
    assert.equal(jRes.response.joint_id, 'j_custom_bushing');

    const mRes = executeMcpToolOnEngineState(state, 'set_joint_motor', {
      joint_id: 'j_custom_bushing',
      target_velocity: 6.283185,
      max_force: 120.0,
    });
    assert.equal(mRes.response.status, 'motor_configured');
    assert.equal(mRes.response.joint_id, 'j_custom_bushing');
  });

  it('supports P2-T15 small wheel_rim (< 140 mm) without clamp panic and prismatic joint motor actuation', () => {
    let state: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    for (const [rimD, rimW] of [
      [0.05, 0.025],
      [0.10, 0.05],
      [0.12, 0.06],
    ]) {
      const partId = `small_rim_${Math.round(rimD * 1000)}mm`;
      state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
        part_id: partId,
        primitive_type: 'wheel_rim',
        params: {
          rim_diameter: rimD,
          rim_width: rimW,
          bolt_holes_count: 5,
          spokes_count: 5,
        },
      }).nextState;
      const part = state.parts.find((p) => p.id === partId)!;
      assert.equal(part.mesh.isWatertight, true, `${partId} must be watertight`);
      assert.equal(part.mesh.boundaryEdgesCount, 0);
      assert.equal(part.mesh.nonManifoldEdgesCount, 0);
      assert.equal(part.mesh.eulerGenus, 11);
    }

    state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 'slider_carriage',
      primitive_type: 'box',
      params: { width: 0.04, height: 0.04, depth: 0.04 },
    }).nextState;

    // Default length_unit is 'mm' (matches Rust create_joint contract: [-500, 500] mm -> [-0.5, 0.5] m)
    const jPrism = executeMcpToolOnEngineState(state, 'create_joint', {
      joint_id: 'j_prism_p2_t15',
      joint_type: 'prismatic',
      part_a: 'ground',
      part_b: 'slider_carriage',
      axis: [1, 0, 0],
      limits: [-500, 500],
    });
    assert.equal(jPrism.response.length_unit, 'mm');
    state = jPrism.nextState;
    const prismJoint = state.joints.find((j) => j.id === 'j_prism_p2_t15')!;
    assert.deepEqual(prismJoint.limits, [-0.5, 0.5]);

    state = executeMcpToolOnEngineState(state, 'set_joint_motor', {
      joint_id: 'j_prism_p2_t15',
      target_velocity: 1.5,
      max_force: 300.0,
    }).nextState;

    const simRes = executeMcpToolOnEngineState(state, 'run_physics_simulation', {
      duration_seconds: 0.4,
      dt: 0.01,
    });
    state = simRes.nextState;
    const sliderAfter = state.parts.find((p) => p.id === 'slider_carriage')!;
    assert.ok(
      sliderAfter.position[0] > 0.3,
      `Expected slider_carriage to move > 0.3 m along +X under prismatic motor, got ${sliderAfter.position[0]}`
    );

    assert.throws(() => {
      executeMcpToolOnEngineState(state, 'create_joint', {
        joint_type: 'revolute',
        part_a: 'ground',
        part_b: 'slider_carriage',
        limits: [45.0, -45.0],
      });
    }, /limits/);
  });

  it('verifies P2-T19: transactional rollback of part.dag/part.mesh in modify_feature and auto start_z alignment in cut_helical_groove', () => {
    let state: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    // 1. Create M10x1.5 hex nut (height = 0.008 m centered at z = 0 => z in [-0.004, +0.004])
    state = executeMcpToolOnEngineState(state, 'create_part', {
      part_id: 'p2_t19_nut',
      name: 'M10x1.5 Hex Nut',
      material: 'steel_4140',
    }).nextState;

    const prismRes = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 'p2_t19_nut',
      primitive_type: 'polygon_prism',
      params: {
        sides: 6,
        outer_radius: 0.0098,
        height: 0.008,
        chamfer_radius: 0.0008,
      },
    });
    state = prismRes.nextState;
    const prismNodeId = String(prismRes.response.node_id);

    state = executeMcpToolOnEngineState(state, 'cut_hole', {
      part_id: 'p2_t19_nut',
      position: [0, 0, 0],
      normal: [0, 0, -1],
      radius: 0.00425,
      through: true,
    }).nextState;

    // 2. Call cut_helical_groove WITHOUT start_z -> must auto-align to bottom face (-0.004 m)
    const grooveRes = executeMcpToolOnEngineState(state, 'cut_helical_groove', {
      part_id: 'p2_t19_nut',
      helix_radius: 0.005,
      groove_radius: 0.00075,
      pitch: 0.0015,
      height: 0.008,
      starts: 1,
      profile_type: 'metric_60',
    });
    state = grooveRes.nextState;

    assert.ok(
      Math.abs(Number(grooveRes.response.start_z) - -0.004) < 1e-6,
      `Expected omitted start_z to auto-align to -0.004 m, got ${grooveRes.response.start_z}`
    );
    const nutBefore = state.parts.find((p) => p.id === 'p2_t19_nut')!;
    assert.equal(nutBefore.mesh.isWatertight, true);
    assert.ok(
      Math.abs(Number(nutBefore.dag[2].params.start_z) - -0.004) < 1e-6
    );
    const origVolume = nutBefore.mesh.volume;
    const origDagJson = JSON.stringify(nutBefore.dag);

    // 3. Attempt invalid modify_feature (negative height) using feature_id -> must throw and leave part.dag & part.mesh intact
    assert.throws(() => {
      executeMcpToolOnEngineState(state, 'modify_feature', {
        part_id: 'p2_t19_nut',
        feature_id: prismNodeId,
        params: { height: -0.005 },
      });
    });

    const nutAfter = state.parts.find((p) => p.id === 'p2_t19_nut')!;
    assert.equal(nutAfter.mesh.volume, origVolume);
    assert.equal(JSON.stringify(nutAfter.dag), origDagJson);
  });

  it('verifies P2-T26: boolean_difference/union/intersection return revision, bounding_box, volume, warnings, and respect length_unit', () => {
    let state: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 'target_p2t26',
      primitive_type: 'box',
      params: { width: 0.02, height: 0.02, depth: 0.02 },
    }).nextState;

    state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 'tool_p2t26',
      primitive_type: 'box',
      params: { width: 0.01, height: 0.01, depth: 0.01 },
    }).nextState;

    const diffRes = executeMcpToolOnEngineState(state, 'boolean_difference', {
      target_part_id: 'target_p2t26',
      tool_part_id: 'tool_p2t26',
      length_unit: 'm',
    });
    state = diffRes.nextState;

    assert.equal(diffRes.response.target_part_id, 'target_p2t26');
    assert.equal(diffRes.response.part_id, 'target_p2t26');
    assert.equal(diffRes.response.revision, 2);
    assert.equal(diffRes.response.length_unit, 'm');
    assert.equal(diffRes.response.units.volume, 'm^3');
    assert.ok(diffRes.response.volume > 6.5e-6 && diffRes.response.volume < 7.5e-6);
    assert.equal(diffRes.response.volume, diffRes.response.volume_m3);
    assert.ok(Array.isArray(diffRes.response.bounding_box.dimensions));
    assert.ok(Math.abs(diffRes.response.bounding_box.dimensions[0] - 0.02) < 1e-4);
    assert.equal(diffRes.response.warnings.length, 0);

    const unionRes = executeMcpToolOnEngineState(state, 'boolean_union', {
      target_part_id: 'target_p2t26',
      tool_part_id: 'tool_p2t26',
      length_unit: 'mm',
    });
    state = unionRes.nextState;

    assert.equal(unionRes.response.revision, 3);
    assert.equal(unionRes.response.length_unit, 'mm');
    assert.equal(unionRes.response.units.volume, 'mm^3');
    assert.ok(Math.abs(unionRes.response.volume - 8000) < 50);
    assert.ok(Math.abs(unionRes.response.bounding_box.dimensions[0] - 20.0) < 0.1);
    assert.equal(unionRes.response.warnings.length, 0);

    const interRes = executeMcpToolOnEngineState(state, 'boolean_intersection', {
      target_part_id: 'target_p2t26',
      tool_part_id: 'tool_p2t26',
    });
    assert.equal(interRes.response.revision, 4);
    assert.equal(interRes.response.length_unit, 'mm');
    assert.ok(Math.abs(interRes.response.volume - 1000) < 50);
    assert.ok(Math.abs(interRes.response.bounding_box.dimensions[0] - 10.0) < 0.1);
    assert.equal(interRes.response.warnings.length, 0);
  });

  it('verifies P2-T27: get_simulation_metrics_json length_unit & fea staleness, and optimize_feature_tree revision when applied_rules is empty', () => {
    let state: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 'box_p2t27',
      primitive_type: 'box',
      params: { width: 0.1, height: 0.02, depth: 0.02 },
    }).nextState;

    state = executeMcpToolOnEngineState(state, 'run_fea_analysis', {
      part_id: 'box_p2t27',
      fixed_faces: ['min_x'],
      applied_forces: [{ face: 'max_x', force_vector: [0, -200, 0] }],
    }).nextState;
    (state.feaResult as any).feaRevision = 1;

    // 1. No-op optimize_feature_tree keeps revision == 1
    const optNoop = executeMcpToolOnEngineState(state, 'optimize_feature_tree', {
      part_id: 'box_p2t27',
      apply: true,
      length_unit: 'm',
    });
    state = optNoop.nextState;
    assert.equal(optNoop.response.applied_rules.length, 0);
    assert.equal(optNoop.response.revision, 1);
    assert.equal(optNoop.response.length_unit, 'm');

    // 2. get_simulation_metrics_json respects length_unit override and reports stale == false
    const metricsM = executeMcpToolOnEngineState(state, 'get_simulation_metrics_json', {
      length_unit: 'm',
    });
    assert.equal(metricsM.response.length_unit, 'm');
    assert.equal(metricsM.response.fea_reports[0].fea_revision, 1);
    assert.equal(metricsM.response.fea_reports[0].part_revision, 1);
    assert.equal(metricsM.response.fea_reports[0].stale, false);
    assert.equal(metricsM.response.fea_reports[0].status, 'FRESH');

    // 3. Mutate part -> get_simulation_metrics_json reports stale == true
    state = executeMcpToolOnEngineState(state, 'transform_part', {
      part_id: 'box_p2t27',
      translation: [0.01, 0, 0],
    }).nextState;

    const metricsMm = executeMcpToolOnEngineState(state, 'get_simulation_metrics_json', {});
    assert.equal(metricsMm.response.length_unit, 'mm');
    assert.equal(metricsMm.response.fea_reports[0].fea_revision, 1);
    assert.equal(metricsMm.response.fea_reports[0].part_revision, 2);
    assert.equal(metricsMm.response.fea_reports[0].stale, true);
    assert.equal(metricsMm.response.fea_reports[0].status, 'STALE');
  });

  it('verifies P2-T29: list_parts respects length_unit override and rejects invalid length_unit', () => {
    let state: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 'part_p2t29',
      primitive_type: 'box',
      params: { width: 0.1, height: 0.04, depth: 0.02 },
    }).nextState;

    const listMm = executeMcpToolOnEngineState(state, 'list_parts', {});
    assert.equal(listMm.response.length_unit, 'mm');
    assert.equal(listMm.response.units.volume, 'mm^3');
    assert.equal(listMm.response.parts_count, 1);
    assert.ok(Math.abs(listMm.response.parts[0].bounding_box_dimensions[0] - 100.0) < 1e-4);
    assert.ok(Math.abs(listMm.response.parts[0].volume - 80000.0) < 1.0);

    const listM = executeMcpToolOnEngineState(state, 'list_parts', {
      length_unit: 'm',
    });
    assert.equal(listM.response.length_unit, 'm');
    assert.equal(listM.response.units.volume, 'm^3');
    assert.ok(Math.abs(listM.response.parts[0].bounding_box_dimensions[0] - 0.1) < 1e-6);
    assert.ok(Math.abs(listM.response.parts[0].volume - 8.0e-5) < 1e-8);

    assert.throws(() => {
      executeMcpToolOnEngineState(state, 'list_parts', {
        length_unit: 'inch',
      });
    }, /length_unit/);
  });

  it('verifies P2-T30: import_stl supports file_path alias, part_id, and is_fixed in dispatcher', () => {
    let state: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    const imp1 = executeMcpToolOnEngineState(state, 'import_stl', {
      file_path: 'output/bracket.stl',
      part_id: 'fixed_imported_plate',
      name: 'Fixed Plate',
      is_fixed: true,
      material: 'aluminum_6061_t6',
    });

    assert.equal(imp1.response.status, 'imported');
    assert.equal(imp1.response.part_id, 'fixed_imported_plate');
    assert.equal(imp1.response.file_path, 'output/bracket.stl');
    assert.equal(imp1.response.is_fixed, true);

    const importedPart = imp1.nextState.parts.find(
      (p) => p.id === 'fixed_imported_plate',
    );
    assert.ok(importedPart);
    assert.equal(importedPart?.isFixed, true);
    assert.equal(importedPart?.name, 'Fixed Plate');
    assert.equal(importedPart?.materialId, 'aluminum_6061_t6');

    // Test with filepath alias
    const imp2 = executeMcpToolOnEngineState(imp1.nextState, 'import_stl', {
      filepath: 'output/sensor.stl',
      part_id: 'dynamic_sensor',
      is_fixed: false,
    });
    assert.equal(imp2.response.status, 'imported');
    assert.equal(imp2.response.part_id, 'dynamic_sensor');
    assert.equal(imp2.response.is_fixed, false);
    const dynPart = imp2.nextState.parts.find((p) => p.id === 'dynamic_sensor');
    assert.ok(dynPart);
    assert.equal(dynPart?.isFixed, false);
  });

  it('verifies P2-T32: get_feature_tree & validate_mesh metadata and get_simulation_metrics_json gravity scaling and joints_count', () => {
    let state: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 'part_p2t32',
      primitive_type: 'box',
      params: { width: 0.05, height: 0.03, depth: 0.02 },
    }).nextState;

    // 1. get_feature_tree metadata
    const treeMm = executeMcpToolOnEngineState(state, 'get_feature_tree', {
      part_id: 'part_p2t32',
    });
    assert.equal(treeMm.response.part_id, 'part_p2t32');
    assert.equal(treeMm.response.revision, 1);
    assert.equal(treeMm.response.features_count, 1);
    assert.equal(treeMm.response.length_unit, 'mm');

    const treeM = executeMcpToolOnEngineState(state, 'get_feature_tree', {
      part_id: 'part_p2t32',
      length_unit: 'm',
    });
    assert.equal(treeM.response.length_unit, 'm');

    // 2. validate_mesh metadata
    const valMm = executeMcpToolOnEngineState(state, 'validate_mesh', {
      part_id: 'part_p2t32',
    });
    assert.equal(valMm.response.part_id, 'part_p2t32');
    assert.equal(valMm.response.revision, 1);
    assert.equal(valMm.response.length_unit, 'mm');
    assert.equal(valMm.response.status, 'PASS');

    const valM = executeMcpToolOnEngineState(state, 'validate_mesh', {
      part_id: 'part_p2t32',
      length_unit: 'm',
    });
    assert.equal(valM.response.length_unit, 'm');
    assert.equal(valM.response.revision, 1);

    // 3. get_simulation_metrics_json: gravity scaling and joints_count
    const metricsMm = executeMcpToolOnEngineState(state, 'get_simulation_metrics_json', {});
    assert.equal(metricsMm.response.current_metrics.joints_count, 0);
    assert.equal(metricsMm.response.current_metrics.physics.joints_count, 0);
    assert.equal(metricsMm.response.current_metrics.physics.gravity[1], -9810.0);
    assert.equal(metricsMm.response.current_metrics.physics.gravity_m_s2[1], -9.81);

    const metricsM = executeMcpToolOnEngineState(state, 'get_simulation_metrics_json', {
      length_unit: 'm',
    });
    assert.equal(metricsM.response.current_metrics.physics.gravity[1], -9.81);
    assert.equal(metricsM.response.current_metrics.physics.gravity_m_s2[1], -9.81);
  });

  it('verifies P2-T33: transform_part works on imported STL parts and parts with empty DAG', () => {
    let state: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    // 1. Import an STL part
    const imp = executeMcpToolOnEngineState(state, 'import_stl', {
      filepath: 'output/bracket.stl',
      part_id: 'imp_p2t33',
      name: 'Imported Bracket',
    });
    state = imp.nextState;

    // 2. Transform the imported STL part
    const tr1 = executeMcpToolOnEngineState(state, 'transform_part', {
      part_id: 'imp_p2t33',
      translation: [0.1, -0.05, 0.02],
      scale: [2, 2, 2],
    });
    assert.equal(tr1.response.status, 'transformed');
    assert.equal(tr1.response.part_id, 'imp_p2t33');
    assert.equal(tr1.response.revision, 2);
    assert.ok(tr1.response.bounding_box);
    assert.ok(Math.abs(tr1.response.volume_m3 - 0.001) < 1e-5);

    // 3. Clear DAG nodes on a part with a valid mesh and verify transform_part auto-seeds ImportedMesh
    state = {
      ...tr1.nextState,
      parts: tr1.nextState.parts.map((p) =>
        p.id === 'imp_p2t33' ? { ...p, dag: [] } : p
      ),
    };
    const tr2 = executeMcpToolOnEngineState(state, 'transform_part', {
      part_id: 'imp_p2t33',
      translation: [0.05, 0, 0],
    });
    assert.equal(tr2.response.status, 'transformed');
    assert.equal(tr2.response.revision, 2);
    assert.equal(tr2.nextState.parts[0].dag.length, 2);
    assert.equal(tr2.nextState.parts[0].dag[0].type, 'stl_import');
  });

  it('verifies P2-T34: get_feature_tree scales embedded mesh operands (ImportedMesh and Boolean*Mesh) according to length_unit', () => {
    let state: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    // 1. Import STL part (box 0.05 x 0.05 x 0.05 m -> 50 x 50 x 50 mm)
    const imp = executeMcpToolOnEngineState(state, 'import_stl', {
      filepath: 'output/bracket.stl',
      part_id: 'imp_p2t34',
      name: 'Imported Bracket',
    });
    state = imp.nextState;

    // 2. Add a tool part and perform boolean_difference
    const addTool = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 'tool_p2t34',
      primitive_type: 'box',
      params: { width: 0.02, height: 0.02, depth: 0.06 },
    });
    state = addTool.nextState;

    const diff = executeMcpToolOnEngineState(state, 'boolean_difference', {
      target_part_id: 'imp_p2t34',
      tool_part_id: 'tool_p2t34',
    });
    state = diff.nextState;

    // 3. Query get_feature_tree in mm vs m
    const treeMm = executeMcpToolOnEngineState(state, 'get_feature_tree', {
      part_id: 'imp_p2t34',
      length_unit: 'mm',
    });
    const treeM = executeMcpToolOnEngineState(state, 'get_feature_tree', {
      part_id: 'imp_p2t34',
      length_unit: 'm',
    });

    const impMeshMm = treeMm.response.dag[0].params.mesh;
    const impMeshM = treeM.response.dag[0].params.mesh;
    assert.ok(Math.abs(impMeshMm.boundingBox.max[0] - 25.0) < 1e-4);
    assert.ok(Math.abs(impMeshM.boundingBox.max[0] - 0.025) < 1e-6);

    const toolMeshMm = treeMm.response.dag[1].params.tool_mesh;
    const toolMeshM = treeM.response.dag[1].params.tool_mesh;
    assert.ok(Math.abs(toolMeshMm.boundingBox.max[2] - 30.0) < 1e-4);
    assert.ok(Math.abs(toolMeshM.boundingBox.max[2] - 0.03) < 1e-6);
  });

  it('verifies P2-T35: add_feature_primitive, cut_hole, modify_feature, and cut_helical_groove return part_id, feature_id, revision, and cut_hole depth', () => {
    let state: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    const addRes = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 'part_p2t35',
      primitive_type: 'cylinder',
      params: { radius: 0.02, height: 0.08, segments: 24 },
    });
    state = addRes.nextState;
    assert.equal(addRes.response.part_id, 'part_p2t35');
    assert.ok(addRes.response.feature_id);
    assert.equal(addRes.response.revision, 1);

    const modRes = executeMcpToolOnEngineState(state, 'modify_feature', {
      part_id: 'part_p2t35',
      feature_id: addRes.response.feature_id,
      params: { height: 0.1 },
    });
    state = modRes.nextState;
    assert.equal(modRes.response.part_id, 'part_p2t35');
    assert.equal(modRes.response.feature_id, addRes.response.feature_id);
    assert.equal(modRes.response.revision, 2);

    const holeRes = executeMcpToolOnEngineState(state, 'cut_hole', {
      part_id: 'part_p2t35',
      position: [0, 0, 0.05],
      normal: [0, 0, -1],
      radius: 0.006,
      through: true,
    });
    state = holeRes.nextState;
    assert.equal(holeRes.response.part_id, 'part_p2t35');
    assert.ok(holeRes.response.feature_id);
    assert.equal(holeRes.response.through, true);
    assert.ok(Math.abs(holeRes.response.depth - 0.1) < 1e-6);
    assert.equal(holeRes.response.revision, 3);

    const grooveRes = executeMcpToolOnEngineState(state, 'cut_helical_groove', {
      part_id: 'part_p2t35',
      helix_radius: 0.02,
      groove_radius: 0.001,
      pitch: 0.01,
      height: 0.04,
    });
    assert.equal(grooveRes.response.part_id, 'part_p2t35');
    assert.ok(grooveRes.response.feature_id);
    assert.equal(grooveRes.response.revision, 4);
  });

  it('verifies P4-T6: workbenches and MCP tools catalog reference f64 DAE solver without legacy 3rd-party engine labels', () => {
    const legacyPattern = new RegExp('rap' + 'ier', 'i');
    const simWb = ENGINEERING_WORKBENCHES.find((w) => w.id === 'simulation');
    assert.ok(simWb, 'simulation workbench must exist');
    assert.ok(
      simWb.subtitle.includes('f64 DAE'),
      `simulation workbench subtitle should mention f64 DAE, got: ${simWb.subtitle}`
    );
    assert.ok(
      !legacyPattern.test(simWb.subtitle),
      `simulation workbench subtitle must not mention legacy engine, got: ${simWb.subtitle}`
    );

    for (const tool of MCP_TOOLS_CATALOG) {
      assert.ok(
        !legacyPattern.test(tool.description),
        `MCP tool '${tool.name}' description must not mention legacy engine, got: ${tool.description}`
      );
    }
  });

  it('verifies P5-T1: all 10 standard materials carry valid J2 plasticity, fracture, and friction constants', () => {
    const requiredIds = [
      'steel_1045',
      'steel_structural_aisi1020',
      'steel_4140',
      'alu_6061',
      'ti_6al_4v',
      'brass_c360',
      'pla_3d',
      'petg_3d',
      'nylon_pa12',
      'borosilicate_glass',
    ];
    assert.equal(MATERIALS_LIBRARY.length, 10);

    for (const id of requiredIds) {
      const mat = getMaterialById(id);
      assert.equal(mat.id, id, `Expected material '${id}' in MATERIALS_LIBRARY`);
      const check = validateMaterialSpec(mat);
      assert.equal(
        check.valid,
        true,
        `Material '${id}' failed physical invariant validation: ${check.errors.join('; ')}`
      );
      assert.ok(mat.ultimateStrengthPa >= mat.yieldStrength);
      assert.ok(mat.hardeningModulusPa >= 0);
      assert.ok(mat.fractureStrain > 0);
      assert.ok(mat.fractureEnergyJM2 > 0);
      assert.ok(mat.frictionCoeff >= 0);
      assert.ok(mat.poissonsRatio > 0 && mat.poissonsRatio < 0.5);
    }

    // Physical class ordering checks
    const steel1020 = getMaterialById('steel_structural_aisi1020');
    const steel1045 = getMaterialById('steel_1045');
    const steel4140 = getMaterialById('steel_4140');
    const glass = getMaterialById('borosilicate_glass');
    assert.ok(steel4140.yieldStrength > steel1045.yieldStrength);
    assert.ok(steel1045.yieldStrength > steel1020.yieldStrength);
    assert.equal(steel4140.failureMode, 'ductile');
    assert.equal(glass.failureMode, 'brittle');
    assert.equal(glass.hardeningModulusPa, 0);
    assert.ok(steel4140.fractureEnergyJM2 > 1000 * glass.fractureEnergyJM2);
    assert.equal(getMaterialById('pyrex').id, 'borosilicate_glass');
    assert.equal(getMaterialById('glass').id, 'borosilicate_glass');
  });

  it('verifies P5-T11: steel_1045 and steel_structural_aisi1020 are distinct and all 10 presets match Rust MaterialRegistry exactly', () => {
    const steel1045 = getMaterialById('steel_1045');
    const steel1020 = getMaterialById('steel_structural_aisi1020');
    assert.equal(steel1045.id, 'steel_1045');
    assert.equal(steel1020.id, 'steel_structural_aisi1020');
    assert.equal(steel1045.yieldStrength, 350e6);
    assert.equal(steel1045.ultimateStrengthPa, 585e6);
    assert.equal(steel1045.hardeningModulusPa, 1.8e9);
    assert.equal(steel1045.fractureStrain, 0.16);
    assert.equal(steel1020.yieldStrength, 250e6);
    assert.equal(steel1020.ultimateStrengthPa, 420e6);
    assert.equal(steel1020.hardeningModulusPa, 1.2e9);
    assert.equal(steel1020.fractureStrain, 0.22);

    assert.equal(resolveMaterialAlias('steel_carbon_aisi1045'), 'steel_1045');
    assert.equal(resolveMaterialAlias('AISI 1045'), 'steel_1045');
    assert.equal(resolveMaterialAlias('steel_1020'), 'steel_structural_aisi1020');
    assert.equal(resolveMaterialAlias('AISI 1020'), 'steel_structural_aisi1020');
    assert.equal(resolveMaterialAlias('steel'), 'steel_structural_aisi1020');

    // Cross-check all standard presets and aliases directly against Rust crates/mcp-cad-core/src/material.rs
    const rustMaterialPath = path.resolve(
      process.cwd(),
      'crates/mcp-cad-core/src/material.rs'
    );
    const rustSrc = fs.readFileSync(rustMaterialPath, 'utf8');

    const regStart = rustSrc.indexOf('fn register_presets(&mut self)');
    const regEnd = rustSrc.indexOf('pub fn resolve_alias', regStart);
    assert.ok(regStart >= 0 && regEnd > regStart, 'Could not locate register_presets in material.rs');
    const regBody = rustSrc.slice(regStart, regEnd);

    const parseRustFloat = (s: string): number => Number(s.replace(/_/g, '').trim());
    const presetRegex =
      /Material::new\(\s*"([^"]+)",\s*([\d._eE+-]+),\s*([\d._eE+-]+),\s*([\d._eE+-]+),\s*([\d._eE+-]+),\s*"[^"]*",?\s*\)\s*\.with_nonlinear_properties\(\s*([\d._eE+-]+),\s*([\d._eE+-]+),\s*([\d._eE+-]+),\s*([\d._eE+-]+),\s*([\d._eE+-]+),\s*FailureMode::(Ductile|Brittle),?\s*\)/g;

    interface RustMatParsed {
      name: string;
      youngsModulusPa: number;
      poissonsRatio: number;
      yieldStrengthPa: number;
      densityKgM3: number;
      ultimateStrengthPa: number;
      hardeningModulusPa: number;
      fractureStrain: number;
      fractureEnergyJM2: number;
      frictionCoeff: number;
      failureMode: 'ductile' | 'brittle';
    }

    const rustPresets = new Map<string, RustMatParsed>();
    for (const match of regBody.matchAll(presetRegex)) {
      const parsed: RustMatParsed = {
        name: match[1],
        youngsModulusPa: parseRustFloat(match[2]) * 1e9,
        poissonsRatio: parseRustFloat(match[3]),
        yieldStrengthPa: parseRustFloat(match[4]) * 1e6,
        densityKgM3: parseRustFloat(match[5]),
        ultimateStrengthPa: parseRustFloat(match[6]),
        hardeningModulusPa: parseRustFloat(match[7]),
        fractureStrain: parseRustFloat(match[8]),
        fractureEnergyJM2: parseRustFloat(match[9]),
        frictionCoeff: parseRustFloat(match[10]),
        failureMode: match[11].toLowerCase() as 'ductile' | 'brittle',
      };
      rustPresets.set(parsed.name, parsed);
    }

    assert.equal(
      rustPresets.size,
      MATERIALS_LIBRARY.length,
      `Rust preset count (${rustPresets.size}) must equal TS MATERIALS_LIBRARY length (${MATERIALS_LIBRARY.length})`
    );

    const assertClose = (label: string, a: number, b: number) => {
      const scale = Math.max(Math.abs(a), Math.abs(b), 1);
      assert.ok(
        Math.abs(a - b) <= 1e-9 * scale,
        `Rust/TS mismatch on ${label}: Rust=${a} vs TS=${b}`
      );
    };

    const matchedTsIds = new Set<string>();
    for (const [rustId, rustMat] of rustPresets.entries()) {
      const tsMat = getMaterialById(rustId);
      assert.ok(
        !matchedTsIds.has(tsMat.id),
        `Rust preset '${rustId}' collided with already-mapped TS preset '${tsMat.id}'`
      );
      matchedTsIds.add(tsMat.id);

      assertClose(`${rustId}.density`, rustMat.densityKgM3, tsMat.density);
      assertClose(`${rustId}.youngsModulus`, rustMat.youngsModulusPa, tsMat.youngsModulus);
      assertClose(`${rustId}.poissonsRatio`, rustMat.poissonsRatio, tsMat.poissonsRatio);
      assertClose(`${rustId}.yieldStrength`, rustMat.yieldStrengthPa, tsMat.yieldStrength);
      assertClose(`${rustId}.ultimateStrengthPa`, rustMat.ultimateStrengthPa, tsMat.ultimateStrengthPa);
      assertClose(`${rustId}.hardeningModulusPa`, rustMat.hardeningModulusPa, tsMat.hardeningModulusPa);
      assertClose(`${rustId}.fractureStrain`, rustMat.fractureStrain, tsMat.fractureStrain);
      assertClose(`${rustId}.fractureEnergyJM2`, rustMat.fractureEnergyJM2, tsMat.fractureEnergyJM2);
      assertClose(`${rustId}.frictionCoeff`, rustMat.frictionCoeff, tsMat.frictionCoeff);
      assert.equal(
        rustMat.failureMode,
        tsMat.failureMode,
        `Rust/TS failureMode mismatch for ${rustId}`
      );
    }

    // Verify every alias defined in Rust resolve_alias resolves to the physically identical preset in TS
    const aliasEnd = rustSrc.indexOf('pub fn register(', regEnd);
    assert.ok(aliasEnd > regEnd, 'Could not locate end of resolve_alias in material.rs');
    const aliasBody = rustSrc.slice(regEnd, aliasEnd);
    const armRegex = /((?:"[^"]+"\s*\|\s*)*"[^"]+")\s*=>\s*(?:\{\s*)?"([^"]+)"/g;
    let checkedRustAliases = 0;
    for (const arm of aliasBody.matchAll(armRegex)) {
      const targetRustId = arm[2];
      const rustMat = rustPresets.get(targetRustId);
      assert.ok(rustMat, `Rust alias target '${targetRustId}' not found in register_presets`);
      for (const aliasMatch of arm[1].matchAll(/"([^"]+)"/g)) {
        const alias = aliasMatch[1];
        const tsMat = getMaterialById(alias);
        assertClose(`alias(${alias}).yieldStrength`, rustMat.yieldStrengthPa, tsMat.yieldStrength);
        assertClose(`alias(${alias}).ultimateStrengthPa`, rustMat.ultimateStrengthPa, tsMat.ultimateStrengthPa);
        assertClose(`alias(${alias}).hardeningModulusPa`, rustMat.hardeningModulusPa, tsMat.hardeningModulusPa);
        assertClose(`alias(${alias}).fractureStrain`, rustMat.fractureStrain, tsMat.fractureStrain);
        checkedRustAliases++;
      }
    }
    assert.ok(
      checkedRustAliases >= 50,
      `Expected full Rust resolve_alias coverage, checked only ${checkedRustAliases} aliases`
    );
  });

  it('verifies P5-T1: validateMaterialSpec rejects invariant violations and normalizeMaterialSpec supports legacy payloads', () => {
    const base = getMaterialById('steel_1045');
    assert.equal(validateMaterialSpec(base).valid, true);

    assert.equal(
      validateMaterialSpec({ ...base, ultimateStrengthPa: base.yieldStrength * 0.8 }).valid,
      false
    );
    assert.equal(validateMaterialSpec({ ...base, hardeningModulusPa: -1 }).valid, false);
    assert.equal(validateMaterialSpec({ ...base, fractureStrain: 0 }).valid, false);
    assert.equal(validateMaterialSpec({ ...base, fractureEnergyJM2: -5 }).valid, false);
    assert.equal(validateMaterialSpec({ ...base, poissonsRatio: 0.5 }).valid, false);
    assert.equal(validateMaterialSpec({ ...base, poissonsRatio: 0 }).valid, false);
    assert.equal(validateMaterialSpec({ ...base, frictionCoeff: -0.05 }).valid, false);

    // Legacy 6-field material (high yield titanium without Phase 5 fields)
    const legacy = normalizeMaterialSpec({
      id: 'legacy_ti',
      name: 'Legacy Titanium',
      category: 'Metal',
      density: 4430,
      youngsModulus: 114e9,
      poissonsRatio: 0.34,
      yieldStrength: 880e6,
    });
    assert.equal(validateMaterialSpec(legacy).valid, true);
    assert.ok(legacy.ultimateStrengthPa >= 880e6);
    assert.equal(legacy.failureMode, 'ductile');

    // Rust snake_case JSON payload compatibility
    const fromRust = normalizeMaterialSpec({
      name: 'borosilicate_glass',
      density_kg_m3: 2500,
      youngs_modulus_gpa: 64,
      poissons_ratio: 0.2,
      yield_strength_mpa: 120,
      ultimate_strength_pa: 120e6,
      hardening_modulus_pa: 0,
      fracture_strain: 0.002,
      fracture_energy_j_m2: 8.5,
      friction_coeff: 0.18,
      failure_mode: 'brittle',
    });
    assert.equal(validateMaterialSpec(fromRust).valid, true);
    assert.equal(fromRust.failureMode, 'brittle');
    assert.equal(fromRust.fractureEnergyJM2, 8.5);
  });

  it('verifies P5-T20: alias and Rust canonical material IDs resolve to matching library cards for UI highlighting', () => {
    const cases: Array<[string, string]> = [
      ['al_6061', 'alu_6061'],
      ['aluminum_6061_t6', 'alu_6061'],
      ['steel_carbon_aisi1045', 'steel_1045'],
      ['AISI 1045', 'steel_1045'],
      ['steel_1020', 'steel_structural_aisi1020'],
      ['steel_high_strength_4140', 'steel_4140'],
      ['pyrex', 'borosilicate_glass'],
      ['glass', 'borosilicate_glass'],
      ['titanium_grade5_ti6al4v', 'ti_6al_4v'],
      ['brass', 'brass_c360'],
    ];

    for (const [partMaterialId, expectedCardId] of cases) {
      const activeMaterial = getMaterialById(partMaterialId, MATERIALS_LIBRARY);
      const matchedCards = MATERIALS_LIBRARY.filter(
        (mat) => activeMaterial.id === mat.id
      );
      assert.equal(
        matchedCards.length,
        1,
        `Expected exactly 1 highlighted card for '${partMaterialId}', got ${matchedCards.length}`
      );
      assert.equal(matchedCards[0].id, expectedCardId);
    }

    // Verify CadLeftSidebar uses activeMaterial.id === mat.id rather than raw selectedPart.materialId === mat.id
    const sidebarPath = path.resolve(
      process.cwd(),
      'src/components/CadLeftSidebar.tsx'
    );
    const sidebarSrc = fs.readFileSync(sidebarPath, 'utf8');
    assert.ok(
      sidebarSrc.includes('activeMaterial?.id === mat.id') ||
        sidebarSrc.includes('activeMaterial.id === mat.id'),
      'CadLeftSidebar must compare activeMaterial.id === mat.id to highlight alias-assigned materials'
    );
    assert.equal(
      sidebarSrc.includes('selectedPart.materialId === mat.id'),
      false,
      'CadLeftSidebar must not use direct selectedPart.materialId === mat.id comparison'
    );
  });

  it('verifies P5-T28: run_fea_analysis, get_fea_heatmap_image, and CadViewport3D FEM surface meshes resolve material aliases via getMaterialById', () => {
    const baseState: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    // Create two identical cantilevers: one with canonical 'steel_1045' (E=205 GPa, sy=350 MPa)
    // and one with alias 'pyrex' -> 'borosilicate_glass' (E=64 GPa, sy=120 MPa)
    const { nextState: s1 } = executeMcpToolOnEngineState(baseState, 'create_part', {
      part_id: 'beam_steel',
      name: 'Beam Steel',
      material: 'steel_1045',
    });
    const { nextState: s2 } = executeMcpToolOnEngineState(s1, 'create_part', {
      part_id: 'beam_pyrex',
      name: 'Beam Pyrex',
      material: 'pyrex',
    });
    const { nextState: s3 } = executeMcpToolOnEngineState(s2, 'create_part', {
      part_id: 'beam_al_rust',
      name: 'Beam Al Rust ID',
      material: 'aluminum_6061_t6',
    });

    const feaSteel = executeMcpToolOnEngineState(s3, 'run_fea_analysis', {
      part_id: 'beam_steel',
      fixed_region: 'min_x',
      loads: [{ region: 'max_x', force_vector: [0, -1200, 0] }],
    }).response;

    const feaPyrex = executeMcpToolOnEngineState(s3, 'run_fea_analysis', {
      part_id: 'beam_pyrex',
      fixed_region: 'min_x',
      loads: [{ region: 'max_x', force_vector: [0, -1200, 0] }],
    }).response;

    const feaAl = executeMcpToolOnEngineState(s3, 'run_fea_analysis', {
      part_id: 'beam_al_rust',
      fixed_region: 'min_x',
      loads: [{ region: 'max_x', force_vector: [0, -1200, 0] }],
    }).response;

    // Pyrex has E = 64 GPa vs Steel 1045 E = 205 GPa (~3.2x larger displacement) and sy = 120 MPa vs 350 MPa
    assert.equal(feaSteel.yieldStrengthMPa, 350);
    assert.equal(feaPyrex.yieldStrengthMPa, 120);
    assert.equal(feaAl.yieldStrengthMPa, 276);
    assert.ok(
      feaPyrex.maxDisplacementMm > feaSteel.maxDisplacementMm * 2.5,
      `Expected pyrex (E=64 GPa) displacement (${feaPyrex.maxDisplacementMm} mm) to be >2.5x steel_1045 (${feaSteel.maxDisplacementMm} mm)`
    );
    assert.ok(
      feaAl.maxDisplacementMm > feaSteel.maxDisplacementMm * 2.5,
      `Expected aluminum_6061_t6 (E=68.9 GPa) displacement (${feaAl.maxDisplacementMm} mm) to be >2.5x steel_1045 (${feaSteel.maxDisplacementMm} mm)`
    );
    assert.ok(
      feaPyrex.safetyFactor < feaSteel.safetyFactor * 0.5,
      `Expected pyrex (sy=120 MPa) safety factor (${feaPyrex.safetyFactor}) to be <0.5x steel_1045 (${feaSteel.safetyFactor})`
    );

    // Verify get_fea_heatmap_image on a part without cached feaStressMPa also resolves alias 'pyrex'
    const heatmapPyrex = executeMcpToolOnEngineState(
      s3,
      'get_fea_heatmap_image',
      { part_id: 'beam_pyrex' }
    ).response;
    const heatmapSteel = executeMcpToolOnEngineState(
      s3,
      'get_fea_heatmap_image',
      { part_id: 'beam_steel' }
    ).response;
    assert.ok(
      heatmapPyrex.safety_factor < heatmapSteel.safety_factor * 0.5,
      `Expected get_fea_heatmap_image for 'pyrex' (${heatmapPyrex.safety_factor}) to use sy=120 MPa instead of falling back to steel_1045 (${heatmapSteel.safety_factor})`
    );

    // Verify custom material defined via define_material still resolves cleanly
    const { nextState: sCustom } = executeMcpToolOnEngineState(
      s3,
      'define_material',
      {
        material_id: 'custom_soft_rubber',
        density_kg_m3: 1100,
        youngs_modulus_gpa: 1.0,
        poissons_ratio: 0.45,
        yield_strength_mpa: 25,
        part_id: 'beam_steel',
      }
    );
    const feaCustom = executeMcpToolOnEngineState(sCustom, 'run_fea_analysis', {
      part_id: 'beam_steel',
    }).response;
    assert.equal(feaCustom.yieldStrengthMPa, 25);
    assert.ok(
      feaCustom.maxDisplacementMm > feaSteel.maxDisplacementMm * 50,
      `Expected custom 1 GPa material displacement (${feaCustom.maxDisplacementMm} mm) to scale with custom E`
    );

    // Verify CadViewport3D resolves FEM surface material properties via getMaterialById
    const viewportPath = path.resolve(
      process.cwd(),
      'src/components/CadViewport3D.tsx'
    );
    const viewportSrc = fs.readFileSync(viewportPath, 'utf8');
    assert.ok(
      viewportSrc.includes('getMaterialById(partObj.materialId, materials)'),
      'CadViewport3D must resolve FEM surface material aliases via getMaterialById(partObj.materialId, materials)'
    );
    assert.equal(
      viewportSrc.includes('materials.find((m) => m.id === partObj?.materialId)'),
      false,
      'CadViewport3D must not use raw materials.find((m) => m.id === partObj?.materialId)'
    );
    assert.equal(getMaterialById('pyrex', MATERIALS_LIBRARY).colorHex, '#dbeafe');
    assert.equal(
      getMaterialById('aluminum_6061_t6', MATERIALS_LIBRARY).colorHex,
      '#c4cdd6'
    );
  });

  it('verifies P5-T27: docs/MCP_API_REFERENCE.md define_material section matches Rust inputSchema and response properties', () => {
    const modRs = fs.readFileSync(
      path.resolve(process.cwd(), 'crates/mcp-cad-server/src/tools/mod.rs'),
      'utf8'
    );
    const cadRs = fs.readFileSync(
      path.resolve(process.cwd(), 'crates/mcp-cad-server/src/tools/cad.rs'),
      'utf8'
    );
    const apiRef = fs.readFileSync(
      path.resolve(process.cwd(), 'docs/MCP_API_REFERENCE.md'),
      'utf8'
    );

    // 1. Extract define_material input_schema properties & required fields from Rust mod.rs
    const schemaMatch = modRs.match(
      /name:\s*"define_material"\.to_string\(\)[\s\S]*?"properties":\s*\{([\s\S]*?)\n\s*\},\s*\n\s*"required":\s*\[([\s\S]*?)\]/
    );
    assert.ok(schemaMatch, 'Could not locate define_material input_schema in mod.rs');

    const rustInputParams = Array.from(
      schemaMatch[1].matchAll(/^\s*"([a-z0-9_]+)":\s*\{/gm),
      (m) => m[1]
    );
    const rustRequiredParams = new Set(
      Array.from(schemaMatch[2].matchAll(/"([a-z0-9_]+)"/g), (m) => m[1])
    );
    assert.ok(
      rustInputParams.length >= 13,
      `Expected >= 13 define_material schema params in mod.rs, found ${rustInputParams.length}`
    );
    assert.ok(rustRequiredParams.size === 5, 'Expected 5 required params in define_material');

    // 2. Extract define_material response "properties" keys from Rust cad.rs
    const cadRespMatch = cadRs.match(
      /"status":\s*"material_registered"[\s\S]*?"properties":\s*\{([\s\S]*?)\n\s*\},/
    );
    assert.ok(cadRespMatch, 'Could not locate define_material response JSON in cad.rs');
    const rustResponseProps = Array.from(
      cadRespMatch[1].matchAll(/^\s*"([a-z0-9_]+)":/gm),
      (m) => m[1]
    );
    assert.ok(
      rustResponseProps.length >= 14,
      `Expected >= 14 response properties in cad.rs define_material, found ${rustResponseProps.length}`
    );

    // 3. Extract section ### 25. `define_material` from docs/MCP_API_REFERENCE.md
    const secStart = apiRef.indexOf('### 25. `define_material`');
    const secEnd = apiRef.indexOf('### 26. `batch_cad_operations`');
    assert.ok(secStart !== -1 && secEnd > secStart, 'Could not isolate section 25 in MCP_API_REFERENCE.md');
    const section = apiRef.slice(secStart, secEnd);

    // Verify every Rust inputSchema parameter is documented in the parameters table with matching required flag
    const tableRowRe = /^\|\s*`([a-z0-9_]+)`\s*\|\s*(?:\\.|[^|])+\|\s*([^|]+)\|/gm;
    const docTable = new Map<string, string>();
    for (const m of section.matchAll(tableRowRe)) {
      docTable.set(m[1], m[2].trim());
    }

    for (const param of rustInputParams) {
      assert.ok(
        docTable.has(param),
        `docs/MCP_API_REFERENCE.md define_material table is missing Rust schema parameter '${param}'`
      );
      const reqCell = docTable.get(param)!;
      if (rustRequiredParams.has(param)) {
        assert.ok(
          reqCell.includes('Да'),
          `Parameter '${param}' must be marked required ('Да') in MCP_API_REFERENCE.md, got '${reqCell}'`
        );
      } else {
        assert.ok(
          reqCell.includes('Нет'),
          `Parameter '${param}' must be marked optional ('Нет') in MCP_API_REFERENCE.md, got '${reqCell}'`
        );
      }
    }

    // 4. Parse both JSON code blocks (request and response) in section 25
    const jsonBlocks = Array.from(section.matchAll(/```json\n([\s\S]*?)\n```/g), (m) => m[1]);
    assert.equal(jsonBlocks.length, 2, 'Expected exactly 2 JSON example blocks (request and response)');

    const reqObj = JSON.parse(jsonBlocks[0]);
    const respEnvelope = JSON.parse(jsonBlocks[1]);
    assert.equal(reqObj.params.name, 'define_material');

    const reqArgs = reqObj.params.arguments as Record<string, unknown>;
    const respPayload = JSON.parse(respEnvelope.result.content[0].text) as {
      status: string;
      material_id: string;
      properties: Record<string, unknown>;
      units: Record<string, unknown>;
    };

    assert.equal(respPayload.status, 'material_registered');
    assert.equal(respPayload.material_id, reqArgs.id);
    assert.ok(respPayload.units && respPayload.units.length === 'mm', 'Response example must include units metadata');

    for (const propKey of rustResponseProps) {
      assert.ok(
        Object.prototype.hasOwnProperty.call(respPayload.properties, propKey),
        `Response example in MCP_API_REFERENCE.md is missing properties.${propKey}`
      );
    }

    // 5. Verify example arguments satisfy physical material invariants and match response conversions
    const normalizedExample = normalizeMaterialSpec({
      id: String(reqArgs.id),
      name: String(reqArgs.name),
      youngsModulus: Number(reqArgs.young_modulus_gpa) * 1e9,
      poissonsRatio: Number(reqArgs.poisson_ratio),
      yieldStrength: Number(reqArgs.yield_strength_mpa) * 1e6,
      density: Number(reqArgs.density_kg_m3),
      ultimate_strength_mpa: reqArgs.ultimate_strength_mpa,
      hardening_modulus_pa: reqArgs.hardening_modulus_pa,
      fracture_strain: reqArgs.fracture_strain,
      fracture_energy_j_m2: reqArgs.fracture_energy_j_m2,
      friction_coeff: reqArgs.friction_coeff,
      failure_mode: reqArgs.failure_mode,
    });
    const validation = validateMaterialSpec(normalizedExample);
    assert.equal(
      validation.valid,
      true,
      `Example material in MCP_API_REFERENCE.md violates invariants: ${validation.errors.join('; ')}`
    );
    assert.equal(respPayload.properties.ultimate_strength_mpa, reqArgs.ultimate_strength_mpa);
    assert.equal(
      respPayload.properties.ultimate_strength_pa,
      Number(reqArgs.ultimate_strength_mpa) * 1e6
    );
    assert.equal(respPayload.properties.hardening_modulus_pa, reqArgs.hardening_modulus_pa);
    assert.equal(
      respPayload.properties.hardening_modulus_gpa,
      Number(reqArgs.hardening_modulus_pa) / 1e9
    );
    assert.equal(respPayload.properties.fracture_strain, reqArgs.fracture_strain);
    assert.equal(respPayload.properties.fracture_energy_j_m2, reqArgs.fracture_energy_j_m2);
    assert.equal(respPayload.properties.friction_coeff, reqArgs.friction_coeff);
    assert.equal(respPayload.properties.failure_mode, reqArgs.failure_mode);
  });

  it('verifies P5-T29: import_stl computes mesh mass and inertia from params.material density for presets, aliases, and custom materials', () => {
    const baseState: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    const expectedVolume = 0.05 * 0.05 * 0.05; // 1.25e-4 m^3

    const assertPartMass = (part: any, expectedDensity: number, label: string) => {
      assert.ok(
        Math.abs(part.mesh.mass - part.mesh.volume * expectedDensity) < 1e-12,
        `Expected ${label} exact mass = volume * ${expectedDensity} (${part.mesh.volume * expectedDensity}), got ${part.mesh.mass}`
      );
      assert.ok(
        Math.abs(part.mesh.mass - expectedVolume * expectedDensity) < 1e-6,
        `Expected ${label} nominal mass ${expectedVolume * expectedDensity}, got ${part.mesh.mass}`
      );
    };

    // 1. Default material ('steel_1045', density = 7850 kg/m^3)
    const impDefault = executeMcpToolOnEngineState(baseState, 'import_stl', {
      file_path: 'output/default_block.stl',
      part_id: 'stl_default',
    });
    const partDefault = impDefault.nextState.parts.find((p) => p.id === 'stl_default');
    assert.ok(partDefault, 'stl_default should be imported');
    assert.equal(partDefault.materialId, 'steel_1045');
    assertPartMass(partDefault, 7850, 'steel_1045');

    // 2. Direct preset ID 'alu_6061' (density = 2700 kg/m^3)
    const impAlu = executeMcpToolOnEngineState(impDefault.nextState, 'import_stl', {
      file_path: 'output/alu_bracket.stl',
      part_id: 'stl_alu',
      material: 'alu_6061',
    });
    const partAlu = impAlu.nextState.parts.find((p) => p.id === 'stl_alu');
    assert.ok(partAlu, 'stl_alu should be imported');
    assert.equal(partAlu.materialId, 'alu_6061');
    assertPartMass(partAlu, 2700, 'alu_6061');

    // 3. Alias 'pyrex' -> 'borosilicate_glass' (density = 2500 kg/m^3)
    const impPyrex = executeMcpToolOnEngineState(impAlu.nextState, 'import_stl', {
      file_path: 'output/glass_bulb.stl',
      part_id: 'stl_pyrex',
      material: 'pyrex',
    });
    const partPyrex = impPyrex.nextState.parts.find((p) => p.id === 'stl_pyrex');
    assert.ok(partPyrex, 'stl_pyrex should be imported');
    assert.equal(partPyrex.materialId, 'pyrex');
    assertPartMass(partPyrex, 2500, 'pyrex');

    // 4. Canonical Rust ID alias 'aluminum_6061_t6' -> 'alu_6061' (density = 2700 kg/m^3)
    const impRustAl = executeMcpToolOnEngineState(impPyrex.nextState, 'import_stl', {
      file_path: 'output/rust_al_housing.stl',
      part_id: 'stl_rust_al',
      material: 'aluminum_6061_t6',
    });
    const partRustAl = impRustAl.nextState.parts.find((p) => p.id === 'stl_rust_al');
    assert.ok(partRustAl, 'stl_rust_al should be imported');
    assert.equal(partRustAl.materialId, 'aluminum_6061_t6');
    assertPartMass(partRustAl, 2700, 'aluminum_6061_t6');

    // 5. Custom material registered via define_material (density = 1500 kg/m^3)
    const { nextState: stateWithCustom } = executeMcpToolOnEngineState(
      impRustAl.nextState,
      'define_material',
      {
        material_id: 'custom_cfrp_1500',
        density_kg_m3: 1500,
        youngs_modulus_gpa: 70,
        poissons_ratio: 0.3,
        yield_strength_mpa: 450,
      }
    );
    const impCustom = executeMcpToolOnEngineState(stateWithCustom, 'import_stl', {
      file_path: 'output/cfrp_rib.stl',
      part_id: 'stl_cfrp',
      material: 'custom_cfrp_1500',
    });
    const partCustom = impCustom.nextState.parts.find((p) => p.id === 'stl_cfrp');
    assert.ok(partCustom, 'stl_cfrp should be imported');
    assert.equal(partCustom.materialId, 'custom_cfrp_1500');
    assertPartMass(partCustom, 1500, 'custom_cfrp_1500');

    // Verify inertia tensor scales linearly with density as well
    assert.ok(
      Math.abs(partPyrex.mesh.inertiaTensor[0] / partDefault.mesh.inertiaTensor[0] - 2500 / 7850) < 1e-9,
      'Expected inertiaTensor to scale proportionally with assigned material density'
    );

    // Verify list_parts reports consistent mass_kg for all imported parts
    const listed = executeMcpToolOnEngineState(impCustom.nextState, 'list_parts', {}).response;
    const byId = new Map<string, any>(listed.parts.map((p: any) => [p.part_id, p]));
    assert.equal(byId.get('stl_default').mass_kg, Number((expectedVolume * 7850).toFixed(4)));
    assert.equal(byId.get('stl_alu').mass_kg, Number((expectedVolume * 2700).toFixed(4)));
    assert.equal(byId.get('stl_pyrex').mass_kg, Number((expectedVolume * 2500).toFixed(4)));
    assert.equal(byId.get('stl_rust_al').mass_kg, Number((expectedVolume * 2700).toFixed(4)));
    assert.equal(byId.get('stl_cfrp').mass_kg, Number((expectedVolume * 1500).toFixed(4)));
  });

  it('verifies P5-T30: create_joint prismatic limits honor default mm and explicit m length_unit consistently with Rust contract', () => {
    const makeSliderState = (): EngineStateSnapshot => {
      let state: EngineStateSnapshot = {
        parts: [],
        selectedPartId: '',
        joints: [],
        materials: [...DEFAULT_MATERIALS],
        feaResult: null,
        physicsFrames: [],
        quality: 'standard',
        renderMode: 'shaded',
      };
      state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
        part_id: 'slider_p5_t30',
        primitive_type: 'box',
        params: { width: 0.04, height: 0.04, depth: 0.04 },
      }).nextState;
      return state;
    };

    // 1. Default length_unit ('mm'): limits [-500, 500] mm -> internal [-0.5, 0.5] m
    let stateMm = makeSliderState();
    const resMm = executeMcpToolOnEngineState(stateMm, 'create_joint', {
      joint_id: 'j_prism_mm',
      joint_type: 'prismatic',
      part_a: 'ground',
      part_b: 'slider_p5_t30',
      axis: [1, 0, 0],
      limits: [-500, 500],
    });
    assert.equal(resMm.response.length_unit, 'mm');
    stateMm = resMm.nextState;
    assert.deepEqual(stateMm.joints[0].limits, [-0.5, 0.5]);

    stateMm = executeMcpToolOnEngineState(stateMm, 'set_joint_motor', {
      joint_id: 'j_prism_mm',
      target_velocity: 1.5,
      max_force: 300.0,
    }).nextState;
    stateMm = executeMcpToolOnEngineState(stateMm, 'run_physics_simulation', {
      duration_seconds: 0.4,
      dt: 0.01,
    }).nextState;
    const sliderMm = stateMm.parts.find((p) => p.id === 'slider_p5_t30')!;
    assert.ok(
      Math.abs(sliderMm.position[0] - 0.5) < 1e-6,
      `Expected slider to clamp at +0.5 m with limits [-500, 500] mm, got ${sliderMm.position[0]}`
    );

    // 2. Explicit length_unit ('m'): limits [-0.5, 0.5] m -> internal [-0.5, 0.5] m
    let stateM = makeSliderState();
    const resM = executeMcpToolOnEngineState(stateM, 'create_joint', {
      joint_id: 'j_prism_m',
      joint_type: 'prismatic',
      part_a: 'ground',
      part_b: 'slider_p5_t30',
      axis: [1, 0, 0],
      limits: [-0.5, 0.5],
      length_unit: 'm',
    });
    assert.equal(resM.response.length_unit, 'm');
    stateM = resM.nextState;
    assert.deepEqual(stateM.joints[0].limits, [-0.5, 0.5]);

    stateM = executeMcpToolOnEngineState(stateM, 'set_joint_motor', {
      joint_id: 'j_prism_m',
      target_velocity: 1.5,
      max_force: 300.0,
    }).nextState;
    stateM = executeMcpToolOnEngineState(stateM, 'run_physics_simulation', {
      duration_seconds: 0.4,
      dt: 0.01,
    }).nextState;
    const sliderM = stateM.parts.find((p) => p.id === 'slider_p5_t30')!;
    assert.ok(
      Math.abs(sliderM.position[0] - 0.5) < 1e-6,
      `Expected slider to clamp at +0.5 m with length_unit='m' limits [-0.5, 0.5], got ${sliderM.position[0]}`
    );

    // 3. Default length_unit ('mm') with small sub-millimeter limits [-0.5, 0.5] -> [-0.0005, 0.0005] m
    const resSubMm = executeMcpToolOnEngineState(makeSliderState(), 'create_joint', {
      joint_id: 'j_prism_submm',
      joint_type: 'prismatic',
      part_a: 'ground',
      part_b: 'slider_p5_t30',
      axis: [1, 0, 0],
      limits: [-0.5, 0.5],
    });
    assert.ok(
      Math.abs(resSubMm.nextState.joints[0].limits![0] - -0.0005) < 1e-12 &&
        Math.abs(resSubMm.nextState.joints[0].limits![1] - 0.0005) < 1e-12,
      `Expected [-0.5, 0.5] in default mm to convert to [-0.0005, 0.0005] m, got ${JSON.stringify(resSubMm.nextState.joints[0].limits)}`
    );

    // 4. Unsupported length_unit must be rejected (matches Rust state.resolve_length_unit)
    assert.throws(
      () =>
        executeMcpToolOnEngineState(makeSliderState(), 'create_joint', {
          joint_id: 'j_bad_unit',
          joint_type: 'prismatic',
          part_a: 'ground',
          part_b: 'slider_p5_t30',
          axis: [1, 0, 0],
          limits: [-10, 10],
          length_unit: 'inch',
        }),
      /length_unit/
    );

    // 5. Revolute limits default to 'deg' and honor limits_unit: 'rad'
    const resRevDeg = executeMcpToolOnEngineState(makeSliderState(), 'create_joint', {
      joint_id: 'j_rev_deg',
      joint_type: 'revolute',
      part_a: 'ground',
      part_b: 'slider_p5_t30',
      axis: [0, 0, 1],
      limits: [-90, 90],
    });
    assert.ok(Math.abs(resRevDeg.nextState.joints[0].limits![0] - -Math.PI / 2) < 1e-12);
    assert.ok(Math.abs(resRevDeg.nextState.joints[0].limits![1] - Math.PI / 2) < 1e-12);

    const resRevRad = executeMcpToolOnEngineState(makeSliderState(), 'create_joint', {
      joint_id: 'j_rev_rad',
      joint_type: 'revolute',
      part_a: 'ground',
      part_b: 'slider_p5_t30',
      axis: [0, 0, 1],
      limits: [-Math.PI / 2, Math.PI / 2],
      limits_unit: 'rad',
    });
    assert.ok(Math.abs(resRevRad.nextState.joints[0].limits![0] - -Math.PI / 2) < 1e-12);
    assert.ok(Math.abs(resRevRad.nextState.joints[0].limits![1] - Math.PI / 2) < 1e-12);
  });

  it('verifies P5-T31: strict failure_mode validation, Rust keys in normalizeMaterialSpec, and zero-value rejection in define_material', () => {
    // 1. normalizeMaterialSpec reads canonical Rust MCP keys (young_modulus_gpa, young_modulus_pa, poisson_ratio)
    const fromRustGpa = normalizeMaterialSpec({
      id: 'rust_inconel_718',
      name: 'Inconel 718',
      young_modulus_gpa: 200,
      poisson_ratio: 0.28,
      yield_strength_mpa: 1035,
      density_kg_m3: 8190,
      failure_mode: 'BRITTLE',
    });
    assert.equal(validateMaterialSpec(fromRustGpa).valid, true);
    assert.equal(fromRustGpa.youngsModulus, 200e9);
    assert.equal(fromRustGpa.poissonsRatio, 0.28);
    assert.equal(fromRustGpa.yieldStrength, 1035e6);
    assert.equal(fromRustGpa.density, 8190);
    assert.equal(fromRustGpa.failureMode, 'brittle');
    assert.equal(fromRustGpa.hardeningModulusPa, 0);
    assert.equal(fromRustGpa.fractureStrain, 0.002);

    const fromRustPa = normalizeMaterialSpec({
      id: 'rust_pa_alloy',
      young_modulus_pa: 72.5e9,
      poisson_ratio: 0.33,
      yield_strength_pa: 310e6,
      density_kg_m3: 2780,
      failure_mode: ' Ductile ',
    });
    assert.equal(validateMaterialSpec(fromRustPa).valid, true);
    assert.equal(fromRustPa.youngsModulus, 72.5e9);
    assert.equal(fromRustPa.poissonsRatio, 0.33);
    assert.equal(fromRustPa.failureMode, 'ductile');

    // 2. Unknown / empty / non-string failure_mode is preserved and rejected by validateMaterialSpec & assertValidMaterialSpec
    for (const badMode of ['ceramic', '', '   ', 42]) {
      const invalidSpec = normalizeMaterialSpec({
        id: 'invalid_mode_mat',
        young_modulus_gpa: 100,
        poisson_ratio: 0.3,
        yield_strength_mpa: 250,
        density_kg_m3: 4500,
        failure_mode: badMode,
      });
      const validation = validateMaterialSpec(invalidSpec);
      assert.equal(
        validation.valid,
        false,
        `Expected failure_mode=${JSON.stringify(badMode)} to fail validateMaterialSpec`
      );
      assert.ok(
        validation.errors.some((e) => e.includes('failureMode')),
        `Expected failureMode error for ${JSON.stringify(badMode)}, got: ${validation.errors.join('; ')}`
      );
      assert.throws(() => assertValidMaterialSpec(invalidSpec), /failureMode/);
    }

    const makeBaseState = (): EngineStateSnapshot => ({
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    });

    // 3. TS define_material rejects unknown / empty failure_mode
    assert.throws(
      () =>
        executeMcpToolOnEngineState(makeBaseState(), 'define_material', {
          id: 'bad_ceramic',
          young_modulus_gpa: 300,
          poisson_ratio: 0.22,
          yield_strength_mpa: 400,
          density_kg_m3: 3900,
          failure_mode: 'ceramic',
        }),
      /failureMode/
    );
    assert.throws(
      () =>
        executeMcpToolOnEngineState(makeBaseState(), 'define_material', {
          id: 'empty_mode',
          young_modulus_gpa: 300,
          poisson_ratio: 0.22,
          yield_strength_mpa: 400,
          density_kg_m3: 3900,
          failure_mode: '   ',
        }),
      /failureMode/
    );

    // 4. TS define_material rejects explicit 0 for youngs_modulus_pa, young_modulus_pa, and yield_strength_pa (no truthiness fallback)
    assert.throws(
      () =>
        executeMcpToolOnEngineState(makeBaseState(), 'define_material', {
          id: 'zero_e_pa',
          youngs_modulus_pa: 0,
          poisson_ratio: 0.3,
          yield_strength_mpa: 250,
          density_kg_m3: 7850,
        }),
      /positive density, youngs_modulus, and yield_strength/
    );
    assert.throws(
      () =>
        executeMcpToolOnEngineState(makeBaseState(), 'define_material', {
          id: 'zero_rust_e_pa',
          young_modulus_pa: 0,
          young_modulus_gpa: 205,
          poisson_ratio: 0.3,
          yield_strength_mpa: 250,
          density_kg_m3: 7850,
        }),
      /positive density, youngs_modulus, and yield_strength/
    );
    assert.throws(
      () =>
        executeMcpToolOnEngineState(makeBaseState(), 'define_material', {
          id: 'zero_yield_pa',
          young_modulus_gpa: 205,
          poisson_ratio: 0.3,
          yield_strength_pa: 0,
          yield_strength_mpa: 350,
          density_kg_m3: 7850,
        }),
      /positive density, youngs_modulus, and yield_strength/
    );
    assert.throws(
      () =>
        executeMcpToolOnEngineState(makeBaseState(), 'define_material', {
          id: 'nan_e_pa',
          youngs_modulus_pa: Number.NaN,
          poisson_ratio: 0.3,
          yield_strength_mpa: 350,
          density_kg_m3: 7850,
        }),
      // P5-T125: non-finite values are now rejected by the strict parser with an explicit field name
      /INVALID_ARGUMENT: Invalid 'youngs_modulus_pa': must be a finite number/
    );

    // 5. TS define_material succeeds with valid canonical Rust keys and brittle failure_mode
    const okRes = executeMcpToolOnEngineState(makeBaseState(), 'define_material', {
      id: 'silicon_carbide_p5_t31',
      name: 'Silicon Carbide',
      young_modulus_gpa: 410,
      poisson_ratio: 0.14,
      yield_strength_mpa: 550,
      density_kg_m3: 3100,
      failure_mode: 'brittle',
    });
    const registered = okRes.nextState.materials.find((m) => m.id === 'silicon_carbide_p5_t31');
    assert.ok(registered, 'Expected custom brittle material to be registered');
    assert.equal(registered.youngsModulus, 410e9);
    assert.equal(registered.poissonsRatio, 0.14);
    assert.equal(registered.yieldStrength, 550e6);
    assert.equal(registered.density, 3100);
    assert.equal(registered.failureMode, 'brittle');
    assert.equal(registered.hardeningModulusPa, 0);
    assert.equal(okRes.response.failure_mode, 'brittle');
    assert.equal(okRes.response.youngs_modulus_gpa, 410);
  });

  it('verifies P5-T32: docs/MCP_API_REFERENCE.md TOC contains working anchor links for all 45 documented MCP tools', () => {
    const modRs = fs.readFileSync(
      path.resolve(process.cwd(), 'crates/mcp-cad-server/src/tools/mod.rs'),
      'utf8'
    );
    const apiRef = fs.readFileSync(
      path.resolve(process.cwd(), 'docs/MCP_API_REFERENCE.md'),
      'utf8'
    );

    // 1. Extract all registered Rust MCP tool names from list_tools() in mod.rs
    const listToolsMatch = modRs.match(
      /pub fn list_tools\(\)\s*->\s*Vec<ToolDefinition>\s*\{([\s\S]*?)\n\}/
    );
    assert.ok(listToolsMatch, 'Could not locate list_tools() in crates/mcp-cad-server/src/tools/mod.rs');
    const rustToolNames = Array.from(
      listToolsMatch[1].matchAll(/ToolDefinition\s*\{\s*\n\s*name:\s*"([a-z0-9_]+)"\.to_string\(\)/g),
      (m) => m[1]
    );
    assert.equal(
      rustToolNames.length,
      45,
      `Expected 45 Rust MCP tools in list_tools(), found ${rustToolNames.length}`
    );

    // 2. Isolate the "## Оглавление" block in docs/MCP_API_REFERENCE.md
    const tocStart = apiRef.indexOf('## Оглавление');
    const tocEnd = apiRef.indexOf('## Общие положения');
    assert.ok(tocStart !== -1 && tocEnd > tocStart, 'Could not isolate ## Оглавление in docs/MCP_API_REFERENCE.md');
    const tocSection = apiRef.slice(tocStart, tocEnd);

    // Parse all numbered tool entries in the TOC: - [N. `tool_name`](#anchor)
    const tocEntries = Array.from(
      tocSection.matchAll(/^\s*-\s*\[(\d+)\.\s*`([a-z0-9_]+)`\]\(#([^)]+)\)/gm),
      (m) => ({
        index: Number(m[1]),
        name: m[2],
        anchor: m[3],
      })
    );

    assert.equal(
      tocEntries.length,
      45,
      `Expected 45 tool links in docs/MCP_API_REFERENCE.md TOC, found ${tocEntries.length}`
    );

    // Verify sequential numbering 1..45 and explicit presence of 42..45
    for (let i = 0; i < tocEntries.length; i++) {
      assert.equal(
        tocEntries[i].index,
        i + 1,
        `Expected TOC tool entry #${i + 1} to have index ${i + 1}, got ${tocEntries[i].index} (${tocEntries[i].name})`
      );
    }
    assert.deepEqual(tocEntries[41], {
      index: 42,
      name: 'bake_coupled_simulation',
      anchor: '42-bake_coupled_simulation',
    });
    assert.deepEqual(tocEntries[42], {
      index: 43,
      name: 'query_simulation_frame',
      anchor: '43-query_simulation_frame',
    });
    assert.deepEqual(tocEntries[43], {
      index: 44,
      name: 'sculpt_stroke',
      anchor: '44-sculpt_stroke',
    });
    assert.deepEqual(tocEntries[44], {
      index: 45,
      name: 'subdivide_mesh',
      anchor: '45-subdivide_mesh',
    });

    // 3. Verify 1:1 parity between TOC tool names and Rust ToolDefinition catalog
    const tocToolSet = new Set(tocEntries.map((e) => e.name));
    assert.equal(tocToolSet.size, 45, 'Duplicate tool names found in TOC');
    for (const rustName of rustToolNames) {
      assert.ok(
        tocToolSet.has(rustName),
        `Rust MCP tool '${rustName}' is missing from docs/MCP_API_REFERENCE.md TOC`
      );
    }

    // 4. Compute GitHub Flavored Markdown heading slugs for ALL headings (##..######) in the document
    //    body (skipping fenced code blocks and handling duplicate slugs per github-slugger) and verify
    //    100% of TOC links (group ## headings, ### subsections, and all 43 tools) resolve cleanly.
    const toGfmSlug = (headingText: string): string =>
      headingText
        .trim()
        .toLowerCase()
        .replace(/`/g, '')
        .replace(/[^\p{L}\p{N}_ -]/gu, '')
        .replace(/ /g, '-');

    const bodySection = apiRef.slice(tocEnd);
    const headingSlugs = new Set<string>();
    const h2HeadingSlugs = new Set<string>();
    const slugCounts = new Map<string, number>();
    const toolHeadings = new Map<number, string>();
    let inCodeFence = false;
    for (const rawLine of bodySection.split(/\r?\n/)) {
      if (rawLine.trim().startsWith('```')) {
        inCodeFence = !inCodeFence;
        continue;
      }
      if (inCodeFence) continue;
      const headingMatch = rawLine.match(/^(#{2,6})\s+(.+)$/);
      if (!headingMatch) continue;
      const level = headingMatch[1].length;
      const raw = headingMatch[2].trim();
      const baseSlug = toGfmSlug(raw);
      const seen = slugCounts.get(baseSlug) ?? 0;
      slugCounts.set(baseSlug, seen + 1);
      const slug = seen === 0 ? baseSlug : `${baseSlug}-${seen}`;
      headingSlugs.add(slug);
      if (level === 2) {
        h2HeadingSlugs.add(slug);
      }
      if (level === 3) {
        const toolMatch = raw.match(/^(\d+)\.\s*`([a-z0-9_]+)`$/);
        if (toolMatch) {
          toolHeadings.set(Number(toolMatch[1]), toolMatch[2]);
        }
      }
    }

    assert.equal(
      toolHeadings.size,
      45,
      `Expected 45 tool section headings in docs/MCP_API_REFERENCE.md, found ${toolHeadings.size}`
    );

    for (const entry of tocEntries) {
      assert.ok(
        headingSlugs.has(entry.anchor),
        `Broken TOC anchor '#${entry.anchor}' for tool ${entry.index}. ${entry.name}`
      );
      assert.equal(
        toolHeadings.get(entry.index),
        entry.name,
        `TOC entry #${entry.index} ('${entry.name}') does not match section heading ('${toolHeadings.get(entry.index)}')`
      );
    }

    // 5. P5-T40 / P5-T105: Verify EVERY markdown anchor link inside ## Оглавление (including ## groups and ### subsections)
    const mdAnchorLinkRe = /\[((?:`[^`]*`|[^[\]])+)\]\(#([^)]+)\)/g;
    const allTocLinks = Array.from(
      tocSection.matchAll(mdAnchorLinkRe),
      (m) => ({ label: m[1], anchor: m[2] })
    );
    // 1 Общие положения + 2 subsections (Контракт единиц измерения, Ошибки) + 9 groups + 45 tools = 57 links
    assert.equal(
      allTocLinks.length,
      57,
      `Expected 57 total anchor links in docs/MCP_API_REFERENCE.md TOC, found ${allTocLinks.length}`
    );
    for (const link of allTocLinks) {
      assert.ok(
        headingSlugs.has(link.anchor),
        `Broken TOC anchor '#${link.anchor}' for entry '${link.label}'`
      );
    }

    const tocAnchorSet = new Set(allTocLinks.map((l) => l.anchor));
    for (const h2Slug of h2HeadingSlugs) {
      assert.ok(
        tocAnchorSet.has(h2Slug),
        `Top-level section '## ...' (#${h2Slug}) is missing from ## Оглавление`
      );
    }
    assert.ok(
      tocAnchorSet.has('контракт-единиц-измерения-decision-units-1'),
      'Expected TOC to include subsection link to Контракт единиц измерения ([DECISION-UNITS-1])'
    );
    assert.ok(
      tocAnchorSet.has('группа-2-параметрическое-dag-моделирование'),
      'Expected TOC to link to fixed Группа 2 anchor'
    );
    assert.ok(
      tocAnchorSet.has('группа-5-визуализация-превью-экспорт-и-импорт'),
      'Expected TOC to link to fixed Группа 5 anchor'
    );
    assert.ok(
      !tocAnchorSet.has('группа-2-параметрическое-dag-моделирование-и-тесселяция'),
      'Legacy broken Группа 2 anchor must not appear in TOC'
    );
    assert.ok(
      !tocAnchorSet.has('группа-5-визуализация-экспорт-и-импорт'),
      'Legacy broken Группа 5 anchor must not appear in TOC'
    );
  });

  it('verifies P5-T40: every internal markdown anchor link in docs/MCP_API_REFERENCE.md resolves to an existing GFM heading', () => {
    const apiRef = fs.readFileSync(
      path.resolve(process.cwd(), 'docs/MCP_API_REFERENCE.md'),
      'utf8'
    );
    const toGfmSlug = (headingText: string): string =>
      headingText
        .trim()
        .toLowerCase()
        .replace(/`/g, '')
        .replace(/[^\p{L}\p{N}_ -]/gu, '')
        .replace(/ /g, '-');

    const slugs = new Set<string>();
    const counts = new Map<string, number>();
    const lines = apiRef.split(/\r?\n/);
    let inFence = false;
    for (const line of lines) {
      if (line.trim().startsWith('```')) {
        inFence = !inFence;
        continue;
      }
      if (inFence) continue;
      const m = line.match(/^#{1,6}\s+(.+)$/);
      if (!m) continue;
      const base = toGfmSlug(m[1]);
      const seen = counts.get(base) ?? 0;
      counts.set(base, seen + 1);
      slugs.add(seen === 0 ? base : `${base}-${seen}`);
    }

    const mdAnchorLinkRe = /\[((?:`[^`]*`|[^[\]])+)\]\(#([^)]+)\)/g;
    const internalLinks: Array<{ line: number; label: string; anchor: string }> = [];
    inFence = false;
    for (let i = 0; i < lines.length; i++) {
      const line = lines[i];
      if (line.trim().startsWith('```')) {
        inFence = !inFence;
        continue;
      }
      if (inFence) continue;
      for (const m of line.matchAll(mdAnchorLinkRe)) {
        internalLinks.push({ line: i + 1, label: m[1], anchor: m[2] });
      }
    }

    assert.ok(
      internalLinks.length >= 57,
      `Expected at least 57 internal anchor links in docs/MCP_API_REFERENCE.md, found ${internalLinks.length}`
    );
    for (const link of internalLinks) {
      assert.ok(
        slugs.has(link.anchor),
        `Broken internal anchor '#${link.anchor}' at docs/MCP_API_REFERENCE.md:${link.line} (${link.label})`
      );
    }
  });

  it('verifies P5-T33: handleLoadNativeStlUrl resolves material density via getMaterialById and hydrates MCP import_stl without wiping scene or part metadata', () => {
    // 1. Standalone rim STL resolves alu_6061 (2700 kg/m³) rather than hardcoded steel (7850 kg/m³)
    const rimResolved = resolveNativeStlMaterialSpec('/output/car_rim.stl', MATERIALS_LIBRARY);
    assert.equal(rimResolved.partId, 'car_rim');
    assert.equal(rimResolved.materialId, 'alu_6061');
    assert.equal(rimResolved.density, 2700);

    const sampleBox = createBoxMesh(0.1, 0.08, 0.04, 1000); // V = 0.00032 m³
    const binaryStl = exportMeshToStlBinary(sampleBox, 'sample_rim');
    const rimMesh = parseStlBuffer(binaryStl, rimResolved.density, 1.0);
    const steelMesh = parseStlBuffer(binaryStl, 7850, 1.0);

    assert.ok(
      Math.abs(rimMesh.mass - sampleBox.volume * 2700) < 1e-6,
      `Expected rim mass ~${(sampleBox.volume * 2700).toFixed(6)} kg, got ${rimMesh.mass}`
    );
    assert.ok(
      Math.abs(rimMesh.mass / steelMesh.mass - 2700 / 7850) < 1e-6,
      'Expected rim mass ratio vs steel to match 2700 / 7850'
    );
    for (let axis = 0; axis < 3; axis++) {
      assert.ok(
        Math.abs(rimMesh.inertiaTensor[axis] / steelMesh.inertiaTensor[axis] - 2700 / 7850) < 1e-6,
        `Expected rim inertia[${axis}] ratio vs steel to match 2700 / 7850`
      );
    }

    const standaloneRimPart = buildStandaloneNativeStlPart(
      '/output/car_rim.stl',
      'car_rim.stl (31 629 Δ)',
      rimMesh,
      rimResolved.materialId,
      rimResolved.partId
    );
    assert.equal(standaloneRimPart.id, 'car_rim');
    assert.equal(standaloneRimPart.materialId, 'alu_6061');
    assert.equal(standaloneRimPart.mesh.mass, rimMesh.mass);

    // 2. Explicit canonical Rust IDs, aliases, and custom materials resolve exact density
    const pyrexResolved = resolveNativeStlMaterialSpec(
      '/output/lightbulb_e27.stl',
      MATERIALS_LIBRARY,
      'pyrex'
    );
    assert.equal(pyrexResolved.density, 2500);
    assert.equal(pyrexResolved.material.id, 'borosilicate_glass');

    const rustAlResolved = resolveNativeStlMaterialSpec(
      '/output/piston.stl',
      MATERIALS_LIBRARY,
      'aluminum_6061_t6'
    );
    assert.equal(rustAlResolved.density, 2700);
    assert.equal(rustAlResolved.material.id, 'alu_6061');

    // 3. End-to-end MCP import_stl + async hydration preserves other scene parts, part_id, name, materialId, isFixed, and density
    const existingPart = {
      id: 'existing_bracket',
      name: 'Existing Bracket',
      materialId: 'steel_1045',
      isFixed: false,
      dag: [],
      mesh: createBoxMesh(0.06, 0.04, 0.02, 7850),
      visible: true,
      position: [0.15, 0, 0] as [number, number, number],
      rotation: [0, 0, 0] as [number, number, number],
      scale: [1, 1, 1] as [number, number, number],
    };

    const baseState: EngineStateSnapshot = {
      parts: [existingPart],
      selectedPartId: 'existing_bracket',
      joints: [],
      materials: [...MATERIALS_LIBRARY],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    const definedMat = executeMcpToolOnEngineState(baseState, 'define_material', {
      id: 'custom_composite',
      name: 'Carbon Composite',
      young_modulus_gpa: 70,
      poisson_ratio: 0.25,
      yield_strength_mpa: 450,
      density_kg_m3: 1600,
    });

    const impRes = executeMcpToolOnEngineState(definedMat.nextState, 'import_stl', {
      file_path: 'output/imported_housing.stl',
      part_id: 'housing_fixed_01',
      name: 'Fixed Pyrex Housing',
      material: 'pyrex',
      is_fixed: true,
    });

    assert.equal(impRes.nextState.parts.length, 2);
    const importedBeforeHydrate = impRes.nextState.parts.find((p) => p.id === 'housing_fixed_01');
    assert.ok(importedBeforeHydrate, 'import_stl must create target part with requested part_id');

    const hydrateSpec = resolveNativeStlMaterialSpec(
      impRes.response.native_stl_url,
      impRes.nextState.materials,
      importedBeforeHydrate.materialId
    );
    assert.equal(hydrateSpec.density, 2500);
    const parsedHousingMesh = parseStlBuffer(binaryStl, hydrateSpec.density, 1.0);

    const hydrated = hydrateImportedStlPartInScene(
      impRes.nextState.parts,
      String(impRes.response.part_id),
      String(impRes.response.native_stl_url),
      parsedHousingMesh,
      impRes.nextState.materials
    );

    assert.equal(hydrated.parts.length, 2, 'Hydration must preserve all existing parts in scene');
    assert.strictEqual(
      hydrated.parts[0],
      impRes.nextState.parts[0],
      'Unrelated scene parts must remain completely untouched during STL hydration'
    );
    assert.equal(hydrated.parts[0].id, 'existing_bracket');
    assert.equal(hydrated.parts[0].materialId, 'steel_1045');
    assert.equal(hydrated.parts[0].mesh.mass, existingPart.mesh.mass);
    assert.ok(hydrated.hydratedPart, 'Target imported part must be hydrated');
    assert.equal(hydrated.hydratedPart.id, 'housing_fixed_01');
    assert.equal(hydrated.hydratedPart.name, 'Fixed Pyrex Housing');
    assert.equal(hydrated.hydratedPart.materialId, 'pyrex');
    assert.equal(hydrated.hydratedPart.isFixed, true);
    assert.equal(hydrated.hydratedPart.nativeStlUrl, '/output/imported_housing.stl');
    assert.equal(hydrated.hydratedPart.mesh.triangleCount, parsedHousingMesh.triangleCount);
    assert.ok(
      Math.abs(hydrated.hydratedPart.mesh.mass - parsedHousingMesh.volume * 2500) < 1e-6,
      `Expected hydrated mass for pyrex (~${(parsedHousingMesh.volume * 2500).toFixed(6)} kg), got ${hydrated.hydratedPart.mesh.mass}`
    );
    assert.equal(
      hydrated.hydratedPart.dag[0].params.triangles,
      parsedHousingMesh.triangleCount
    );

    // 4. Race guard: if materialId was switched to custom_composite (1600 kg/m³) while STL fetch was in flight,
    //    hydration rescales mass & inertia to 1600 kg/m³ without mutating the cached mesh
    const partsWithUpdatedMat = impRes.nextState.parts.map((p) =>
      p.id === 'housing_fixed_01' ? { ...p, materialId: 'custom_composite' } : p
    );
    const parsedMassBeforeRace = parsedHousingMesh.mass;
    const rescaledHydrated = hydrateImportedStlPartInScene(
      partsWithUpdatedMat,
      'housing_fixed_01',
      String(impRes.response.native_stl_url),
      parsedHousingMesh,
      impRes.nextState.materials
    );
    assert.ok(rescaledHydrated.hydratedPart);
    assert.ok(
      Math.abs(rescaledHydrated.hydratedPart.mesh.mass - parsedHousingMesh.volume * 1600) < 1e-6,
      'Expected hydration to match updated custom material density (1600 kg/m³)'
    );
    assert.equal(
      parsedHousingMesh.mass,
      parsedMassBeforeRace,
      'Cached parsedMesh must not be mutated during density rescaling'
    );

    // 5. Deleted part guard: if the imported part was removed before hydration finishes, scene is untouched
    const missingHydrated = hydrateImportedStlPartInScene(
      [existingPart],
      'housing_fixed_01',
      '/output/imported_housing.stl',
      parsedHousingMesh,
      impRes.nextState.materials
    );
    assert.equal(missingHydrated.hydratedPart, null);
    assert.equal(missingHydrated.parts.length, 1);
    assert.strictEqual(missingHydrated.parts[0], existingPart);

    // 6. Contract check on App.tsx & extracted hooks: no hardcoded 7850 in handleLoadNativeStlUrl and hydratePartId is wired
    const appUiSources = [
      'src/App.tsx',
      'src/hooks/useScenePresets.ts',
      'src/hooks/useCadWorkspaceActions.ts',
    ].map((relPath) =>
      fs.readFileSync(path.resolve(process.cwd(), relPath), 'utf8')
    );
    const combinedUiSource = appUiSources.join('\n');
    assert.ok(
      !combinedUiSource.includes('loadCachedRustStlMesh(stlUrl, 7850)'),
      'App UI modules must not hardcode density 7850 in handleLoadNativeStlUrl'
    );
    assert.ok(
      combinedUiSource.includes('hydratePartId: String(response.part_id)'),
      'App UI modules must pass hydratePartId when hydrating MCP import_stl results'
    );
  });

  it('verifies P5-T34: docs/MCP_API_REFERENCE.md create_joint section matches Rust inputSchema, physics.rs units/ratio, and response metadata', () => {
    const modRs = fs.readFileSync(
      path.resolve(process.cwd(), 'crates/mcp-cad-server/src/tools/mod.rs'),
      'utf8'
    );
    const physicsRs = fs.readFileSync(
      path.resolve(process.cwd(), 'crates/mcp-cad-server/src/tools/physics.rs'),
      'utf8'
    );
    const stateRs = fs.readFileSync(
      path.resolve(process.cwd(), 'crates/mcp-cad-server/src/state.rs'),
      'utf8'
    );
    const apiRef = fs.readFileSync(
      path.resolve(process.cwd(), 'docs/MCP_API_REFERENCE.md'),
      'utf8'
    );

    // 1. Extract create_joint input_schema JSON from Rust mod.rs
    const schemaMatch = modRs.match(
      /name:\s*"create_joint"\.to_string\(\)[\s\S]*?input_schema:\s*json!\((\{[\s\S]*?\})\),\s*\n\s*\},/
    );
    assert.ok(schemaMatch, 'Could not locate create_joint input_schema in mod.rs');
    const rustSchema = JSON.parse(schemaMatch[1]) as {
      properties: Record<string, unknown>;
      required: string[];
    };

    const rustSchemaParams = Object.keys(rustSchema.properties);
    const rustRequiredParams = new Set(rustSchema.required);
    assert.ok(
      rustSchemaParams.length >= 14,
      `Expected >= 14 create_joint schema params in mod.rs, found ${rustSchemaParams.length}: ${rustSchemaParams.join(', ')}`
    );
    assert.deepEqual(
      Array.from(rustRequiredParams).sort(),
      ['joint_type', 'part_a', 'part_b'],
      'Expected required params of create_joint to be joint_type, part_a, part_b'
    );

    // 2. Confirm physics.rs supports limits_unit, computes ratio = ta / tb, and returns joint_id + length_unit + units
    const createJointFnMatch = physicsRs.match(
      /pub fn create_joint\([\s\S]*?\n\}/
    );
    assert.ok(createJointFnMatch, 'Could not locate pub fn create_joint in physics.rs');
    const createJointFn = createJointFnMatch[0];
    assert.ok(
      createJointFn.includes('args.get("limits_unit")'),
      'Expected physics.rs create_joint to read limits_unit'
    );
    assert.ok(
      createJointFn.includes('let r = ta / tb;'),
      'Expected physics.rs create_joint to compute ratio = ta / tb'
    );
    assert.ok(
      createJointFn.includes('"joint_id": joint_id') &&
        createJointFn.includes('"length_unit": unit.as_str()') &&
        createJointFn.includes('"units": unit.units_metadata()'),
      'Expected physics.rs create_joint response to contain joint_id, length_unit, and units'
    );

    // Extract units_metadata() keys from state.rs
    const unitsMetaMatch = stateRs.match(
      /pub fn units_metadata\(&self\)\s*->\s*Value\s*\{\s*json!\(\{([\s\S]*?)\}\)/
    );
    assert.ok(unitsMetaMatch, 'Could not locate units_metadata() in state.rs');
    const rustUnitsKeys = Array.from(
      unitsMetaMatch[1].matchAll(/^\s*"([a-z0-9_]+)":/gm),
      (m) => m[1]
    );
    assert.ok(
      rustUnitsKeys.length >= 17,
      `Expected >= 17 keys in LengthUnit::units_metadata(), found ${rustUnitsKeys.length}`
    );

    // 3. Isolate section ### 11. `create_joint` in docs/MCP_API_REFERENCE.md
    const secStart = apiRef.indexOf('### 11. `create_joint`');
    const secEnd = apiRef.indexOf('### 12. `set_joint_motor`');
    assert.ok(
      secStart !== -1 && secEnd > secStart,
      'Could not isolate section 11 (create_joint) in docs/MCP_API_REFERENCE.md'
    );
    const section = apiRef.slice(secStart, secEnd);

    // 4. Parse parameters table rows: | `param` ... | type | required | description |
    const tableRowRe = /^\|\s*`([a-z0-9_]+)`[^|]*\|\s*[^|]+\|\s*([^|]+)\|\s*([^|]+)\|/gm;
    const docTable = new Map<string, { required: string; desc: string }>();
    for (const m of section.matchAll(tableRowRe)) {
      docTable.set(m[1], { required: m[2].trim(), desc: m[3].trim() });
    }

    assert.ok(
      rustSchemaParams.includes('limits_unit'),
      `Expected create_joint input_schema in mod.rs to declare 'limits_unit', found: ${rustSchemaParams.join(', ')}`
    );
    const rustRatioDesc = String(
      (rustSchema.properties.ratio as { description?: string } | undefined)?.description ?? ''
    );
    assert.ok(
      rustRatioDesc.includes('omega_b = -ratio * omega_a') &&
        !rustRatioDesc.includes('omega_a / omega_b'),
      `Expected mod.rs ratio description to use omega_b = -ratio * omega_a, got: ${rustRatioDesc}`
    );

    const expectedParams = rustSchemaParams;
    for (const param of expectedParams) {
      assert.ok(
        docTable.has(param),
        `docs/MCP_API_REFERENCE.md create_joint table is missing parameter '${param}'`
      );
      const entry = docTable.get(param)!;
      if (rustRequiredParams.has(param)) {
        assert.ok(
          entry.required.includes('Да'),
          `Parameter '${param}' must be marked required ('Да'), got '${entry.required}'`
        );
      } else {
        assert.ok(
          entry.required.includes('Нет'),
          `Parameter '${param}' must be marked optional ('Нет'), got '${entry.required}'`
        );
      }
    }

    // 5. Verify units and gear ratio descriptions match Rust contract (no stale strings)
    const anchorADesc = docTable.get('anchor_a')!.desc;
    const anchorBDesc = docTable.get('anchor_b')!.desc;
    assert.ok(
      anchorADesc.includes('length_unit') && anchorADesc.includes('"mm"') && anchorADesc.includes('"m"'),
      `anchor_a must document active length_unit ("mm" default, "m"), got: ${anchorADesc}`
    );
    assert.ok(
      anchorBDesc.includes('length_unit') && anchorBDesc.includes('"mm"') && anchorBDesc.includes('"m"'),
      `anchor_b must document active length_unit ("mm" default, "m"), got: ${anchorBDesc}`
    );
    assert.ok(
      !anchorADesc.includes('(м)') && !anchorBDesc.includes('(м)'),
      'anchor_a/anchor_b must not claim meters-only "(м)"'
    );

    const limitsDesc = docTable.get('limits')!.desc;
    assert.ok(
      limitsDesc.includes('deg') &&
        limitsDesc.includes('limits_unit') &&
        limitsDesc.includes('rad') &&
        limitsDesc.includes('length_unit') &&
        limitsDesc.includes('"mm"'),
      `limits must document deg/rad via limits_unit for revolute and length_unit ("mm"/"m") for prismatic, got: ${limitsDesc}`
    );
    assert.ok(
      !limitsDesc.includes('в радианах или метрах'),
      'limits must not contain stale "(в радианах или метрах)" wording'
    );

    const lengthUnitDesc = docTable.get('length_unit')!.desc;
    assert.ok(
      lengthUnitDesc.includes('"mm"') && lengthUnitDesc.includes('"m"'),
      `length_unit must document "mm" and "m", got: ${lengthUnitDesc}`
    );

    const limitsUnitDesc = docTable.get('limits_unit')!.desc;
    assert.ok(
      limitsUnitDesc.includes('"deg"') && limitsUnitDesc.includes('"rad"'),
      `limits_unit must document "deg" and "rad", got: ${limitsUnitDesc}`
    );

    const teethADesc = docTable.get('teeth_a')!.desc;
    const teethBDesc = docTable.get('teeth_b')!.desc;
    const ratioDesc = docTable.get('ratio')!.desc;
    assert.ok(
      teethADesc.includes('ratio = teeth_a / teeth_b') &&
        teethBDesc.includes('ratio = teeth_a / teeth_b'),
      'teeth_a and teeth_b must document ratio = teeth_a / teeth_b'
    );
    assert.ok(
      !section.includes('i = -z_A / z_B'),
      'create_joint section must not contain stale formula i = -z_A / z_B'
    );
    assert.ok(
      ratioDesc.includes('-\\text{ratio}') && ratioDesc.includes('Положительное значение'),
      `ratio must document positive counter-rotation convention (omega_B = -ratio * omega_A), got: ${ratioDesc}`
    );

    // 6. Parse and validate all JSON example blocks in section 11
    const jsonBlocks = Array.from(section.matchAll(/```json\n([\s\S]*?)\n```/g), (m) => m[1]);
    assert.ok(
      jsonBlocks.length >= 3,
      `Expected >= 3 JSON blocks (requests + response) in create_joint section, found ${jsonBlocks.length}`
    );

    const allowedKeys = new Set([...expectedParams, 'id']);
    const requestExamples: Array<Record<string, unknown>> = [];
    let responsePayload: Record<string, unknown> | null = null;

    for (const rawBlock of jsonBlocks) {
      const parsed = JSON.parse(rawBlock) as Record<string, any>;
      assert.equal(parsed.jsonrpc, '2.0');
      if (parsed.method === 'tools/call') {
        assert.equal(parsed.params.name, 'create_joint');
        const args = parsed.params.arguments as Record<string, unknown>;
        for (const reqKey of rustRequiredParams) {
          assert.ok(
            Object.prototype.hasOwnProperty.call(args, reqKey),
            `create_joint request example is missing required parameter '${reqKey}'`
          );
        }
        for (const key of Object.keys(args)) {
          assert.ok(
            allowedKeys.has(key),
            `create_joint request example uses undocumented parameter '${key}'`
          );
        }
        requestExamples.push(args);
      } else if (parsed.result?.content?.[0]?.text) {
        responsePayload = JSON.parse(parsed.result.content[0].text) as Record<string, unknown>;
      }
    }

    assert.ok(requestExamples.length >= 2, 'Expected at least 2 create_joint request examples');
    assert.ok(responsePayload, 'Expected a JSON-RPC response example for create_joint');
    assert.equal(typeof responsePayload.joint_id, 'string');
    assert.equal(responsePayload.length_unit, 'mm');
    assert.ok(
      responsePayload.units && typeof responsePayload.units === 'object',
      'Response example must include units metadata object'
    );
    for (const unitKey of rustUnitsKeys) {
      assert.ok(
        Object.prototype.hasOwnProperty.call(responsePayload.units, unitKey),
        `create_joint response example is missing units.${unitKey}`
      );
    }

    // 7. Execute revolute & prismatic request examples against TS dispatcher to verify unit conversion
    const dummyBox = createBoxMesh(0.05, 0.05, 0.05, 7850);
    const makePart = (id: string, isFixed = false) => ({
      id,
      name: id,
      materialId: 'steel_1045',
      isFixed,
      dag: [],
      mesh: dummyBox,
      visible: true,
      position: [0, 0, 0] as [number, number, number],
      rotation: [0, 0, 0] as [number, number, number],
      scale: [1, 1, 1] as [number, number, number],
    });
    const testState: EngineStateSnapshot = {
      parts: [
        makePart('gearbox_housing', true),
        makePart('pinion_gear', false),
        makePart('driven_gear', false),
        makePart('slider_carriage', false),
      ],
      selectedPartId: 'pinion_gear',
      joints: [],
      materials: [...MATERIALS_LIBRARY],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    const revExample = requestExamples.find((r) => r.joint_type === 'revolute');
    assert.ok(revExample, 'Expected a revolute request example');
    const revRes = executeMcpToolOnEngineState(testState, 'create_joint', revExample);
    assert.equal(revRes.response.length_unit, 'mm');
    const revJoint = revRes.nextState.joints.find((j) => j.id === revExample.joint_id);
    assert.ok(revJoint && revJoint.limits, 'Revolute example should register joint with limits');
    assert.ok(
      Math.abs(revJoint.limits[0] - -Math.PI) < 1e-6 &&
        Math.abs(revJoint.limits[1] - Math.PI) < 1e-6,
      `Expected revolute limits [-180, 180] deg -> [-pi, pi] rad, got ${JSON.stringify(revJoint.limits)}`
    );

    const prismExample = requestExamples.find((r) => r.joint_type === 'prismatic');
    assert.ok(prismExample, 'Expected a prismatic request example');
    const prismRes = executeMcpToolOnEngineState(revRes.nextState, 'create_joint', prismExample);
    assert.equal(prismRes.response.length_unit, 'mm');
    const prismJoint = prismRes.nextState.joints.find((j) => j.id === prismExample.joint_id);
    assert.ok(prismJoint && prismJoint.limits, 'Prismatic example should register joint with limits');
    assert.ok(
      Math.abs(prismJoint.limits[0] - -0.25) < 1e-9 &&
        Math.abs(prismJoint.limits[1] - 0.25) < 1e-9,
      `Expected prismatic limits [-250, 250] mm -> [-0.25, 0.25] m, got ${JSON.stringify(prismJoint.limits)}`
    );
  });

  it('verifies P5-T35: prismatic joint.limits > 1.0 m are honored in SI meters without spurious 1e-3 division in stepKinematicsAssembly and press_simulation', () => {
    // 1. Long-stroke prismatic gantry via MCP create_joint (limits: [-1500, 1500] mm -> [-1.5, 1.5] m)
    let state: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 'gantry_carriage_p5_t35',
      primitive_type: 'box',
      params: { width: 0.1, height: 0.1, depth: 0.1 },
    }).nextState;

    state = executeMcpToolOnEngineState(state, 'create_joint', {
      joint_id: 'j_gantry_1500mm',
      joint_type: 'prismatic',
      part_a: 'ground',
      part_b: 'gantry_carriage_p5_t35',
      axis: [1, 0, 0],
      limits: [-1500, 1500], // default length_unit='mm' -> internal [-1.5, 1.5] m
    }).nextState;

    assert.deepEqual(state.joints[0].limits, [-1.5, 1.5]);

    // Drive at +2.0 m/s for 1.0 s -> should clamp at +1.5 m (NOT +0.0015 m!)
    state = executeMcpToolOnEngineState(state, 'set_joint_motor', {
      joint_id: 'j_gantry_1500mm',
      target_velocity: 2.0,
      max_force: 500.0,
    }).nextState;

    state = executeMcpToolOnEngineState(state, 'run_physics_simulation', {
      duration_seconds: 1.0,
      dt: 0.02,
    }).nextState;

    const carriagePos = state.parts.find((p) => p.id === 'gantry_carriage_p5_t35')!;
    assert.ok(
      Math.abs(carriagePos.position[0] - 1.5) < 1e-6,
      `Expected gantry carriage to reach +1.5 m travel limit, got ${carriagePos.position[0]}`
    );

    // Reverse at -4.0 m/s for 1.0 s -> from +1.5 m to -1.5 m clamp
    state = executeMcpToolOnEngineState(state, 'set_joint_motor', {
      joint_id: 'j_gantry_1500mm',
      target_velocity: -4.0,
      max_force: 500.0,
    }).nextState;

    const steppedReverse = stepKinematicsAssembly(state.parts, state.joints, 1.0);
    const carriageNeg = steppedReverse.updatedParts.find((p) => p.id === 'gantry_carriage_p5_t35')!;
    assert.ok(
      Math.abs(carriageNeg.position[0] - -1.5) < 1e-6,
      `Expected gantry carriage to clamp at -1.5 m on reverse stroke, got ${carriageNeg.position[0]}`
    );

    // 2. Large-stroke press assembly (> 1.0 m prismatic limits: [0, -1.25] m) in detectPressAssembly
    // Tall column has freeLengthM = 3.0 m -> solidHeightM = 1.35 m -> physical clearance = 1.65 m >= 1.25 m,
    // so the 1.25 m prismatic joint limit governs maxStrokeM without being clamped by solidHeightM.
    const steelDensity = 7850;
    const aluDensity = 2700;
    const basePart = {
      id: 'heavy_base',
      name: 'Heavy Base Plate',
      materialId: 'steel_1045',
      dag: [{ id: 'b1', name: 'Box', type: 'box' as const, params: { width: 0.5, height: 0.5, depth: 0.1 }, enabled: true }],
      mesh: createBoxMesh(0.5, 0.5, 0.1, steelDensity),
      visible: true,
      isFixed: true,
      position: [0, 0, -1.55] as [number, number, number],
      rotation: [0, 0, 0] as [number, number, number],
      scale: [1, 1, 1] as [number, number, number],
    };
    const tallColumn = {
      id: 'tall_specimen',
      name: 'Tall Column Specimen',
      materialId: 'alu_6061',
      dag: [{ id: 'c1', name: 'Box', type: 'box' as const, params: { width: 0.2, height: 0.2, depth: 3.0 }, enabled: true }],
      mesh: createBoxMesh(0.2, 0.2, 3.0, aluDensity),
      visible: true,
      isFixed: false,
      position: [0, 0, 0] as [number, number, number],
      rotation: [0, 0, 0] as [number, number, number],
      scale: [1, 1, 1] as [number, number, number],
    };
    const pressRam = {
      id: 'heavy_press_ram',
      name: 'Heavy Press Ram',
      materialId: 'steel_1045',
      dag: [{ id: 'p1', name: 'Box', type: 'box' as const, params: { width: 0.5, height: 0.5, depth: 0.1 }, enabled: true }],
      mesh: createBoxMesh(0.5, 0.5, 0.1, steelDensity),
      visible: true,
      isFixed: false,
      position: [0, 0, 1.55] as [number, number, number],
      rotation: [0, 0, 0] as [number, number, number],
      scale: [1, 1, 1] as [number, number, number],
    };
    const pressJoint = {
      id: 'ram_slider',
      name: 'Ram Slider',
      type: 'prismatic' as const,
      partA: 'heavy_base',
      partB: 'heavy_press_ram',
      anchor: [0, 0, -1.5] as [number, number, number],
      anchorB: [0, 0, 1.5] as [number, number, number],
      axis: [0, 0, 1] as [number, number, number],
      limits: [0, -1.25] as [number, number], // 1.25 m stroke (> 1.0 m!)
      motorSpeedRpm: 0,
      motorLinearSpeedMs: -0.5,
      motorTorqueNm: 50000,
      motorEnabled: true,
      currentAngleRad: 0,
    };

    const detected = detectPressAssembly(
      [basePart, tallColumn, pressRam],
      [pressJoint],
      DEFAULT_MATERIALS
    );
    assert.ok(detected, 'Expected large-stroke press assembly to be detected');
    assert.ok(
      Math.abs(detected.maxStrokeM - 1.25) < 1e-6,
      `Expected detectPressAssembly maxStrokeM to preserve 1.25 m (> 1.0 m) without dividing by 1000, got ${detected.maxStrokeM}`
    );
  });

  it('verifies bake_coupled_simulation waits for full completion by default and agent docs enforce multi-frame single-call simulations', () => {
    const coupledSimRs = fs.readFileSync(
      path.resolve(process.cwd(), 'crates/mcp-cad-server/src/tools/coupled_sim.rs'),
      'utf8'
    );
    const modRs = fs.readFileSync(
      path.resolve(process.cwd(), 'crates/mcp-cad-server/src/tools/mod.rs'),
      'utf8'
    );
    const protocolRs = fs.readFileSync(
      path.resolve(process.cwd(), 'crates/mcp-cad-server/src/protocol.rs'),
      'utf8'
    );
    const skillMd = fs.readFileSync(path.resolve(process.cwd(), 'SKILL.md'), 'utf8');
    const agentGuideMd = fs.readFileSync(
      path.resolve(process.cwd(), 'docs/AGENT_GUIDE.md'),
      'utf8'
    );
    const apiRefMd = fs.readFileSync(
      path.resolve(process.cwd(), 'docs/MCP_API_REFERENCE.md'),
      'utf8'
    );

    // 1. coupled_sim.rs: status action waits for full completion unless wait_for_new_frame is true,
    //    defaults wait_timeout_ms to 30_000 (up to 120_000), and labels Frame 0 (t=0) clearly.
    assert.ok(
      coupledSimRs.includes('wait_for_new_frame && latest.frames_cached > initial_frames'),
      'coupled_sim.rs action="status" must only break on got_new_frame when wait_for_new_frame is true'
    );
    assert.ok(
      coupledSimRs.includes('wait_timeout_ms.unwrap_or(30_000)'),
      'launch_prepared_bake should default wait_timeout_ms to 30_000 ms'
    );
    assert.ok(
      coupledSimRs.includes('Кадр 0 (t=0) записан'),
      'update_live_frame_count should clarify stage_label when Frame 0 (t=0) is cached while step 1 solves'
    );

    // 2. mod.rs: bake_coupled_simulation exposes wait_for_new_frame and instructs multi-frame single-call + standard accuracy
    assert.ok(
      modRs.includes('"wait_for_new_frame"') &&
        modRs.includes('Always simulate the full multi-frame event in a SINGLE') &&
        modRs.includes("Always use accuracy_level='standard' by default"),
      'mod.rs bake_coupled_simulation must expose wait_for_new_frame and multi-frame / standard accuracy rules'
    );
    assert.ok(
      modRs.includes('NEVER call run_physics_simulation in a loop one frame/step at a time'),
      'mod.rs run_physics_simulation must instruct agents not to loop 1 frame at a time'
    );

    // 3. protocol.rs AGENT_INSTRUCTIONS stays within 800..=1650 chars and includes all required topics
    const instrMatch = protocolRs.match(/pub const AGENT_INSTRUCTIONS: &str = "\\\n([\s\S]*?)";/);
    assert.ok(instrMatch, 'Could not parse AGENT_INSTRUCTIONS in protocol.rs');
    const instructions = instrMatch[1];
    assert.ok(
      instructions.length >= 800 && instructions.length <= 1650,
      `AGENT_INSTRUCTIONS length must be in 800..=1650 chars, got ${instructions.length}`
    );
    for (const topic of [
      'docs/AGENT_GUIDE.md',
      'get_scene_summary',
      'length_unit',
      'set_requirements',
      'auto_check',
      'batch_cad_operations',
      'validate_mesh',
      'run_fea_analysis',
      'query_part_geometry',
      'STALE',
      'isError',
      'SKILL.md',
      'crates/',
      '[-height/2, +height/2]',
      'csg_union',
      'csg_difference',
      'radius_bottom',
      'radius_top',
      'cut_helical_groove',
      'capture_viewport',
      'open_preview_window',
      'bake_coupled_simulation',
      'wait_timeout_ms:30000',
    ]) {
      assert.ok(
        instructions.includes(topic),
        `AGENT_INSTRUCTIONS missing required topic '${topic}'`
      );
    }

    // 4. docs/AGENT_GUIDE.md stays concise (<= 160 lines) and documents multi-frame simulation rules
    const guideLineCount = agentGuideMd.split('\n').length;
    // Note: split('\n').length on trailing newline is lines + 1; Rust .lines().count() excludes trailing empty
    const rustLinesCount = agentGuideMd.replace(/\n$/, '').split('\n').length;
    assert.ok(
      rustLinesCount >= 40 && rustLinesCount <= 160,
      `docs/AGENT_GUIDE.md must be 40..=160 lines (got ${rustLinesCount}, total split=${guideLineCount})`
    );
    assert.ok(
      agentGuideMd.includes('Никогда не запускайте симуляцию по 1 кадру/шагу в цикле') &&
        skillMd.includes('Simulate all frames in ONE call') &&
        apiRefMd.includes('wait_for_new_frame'),
      'SKILL.md, AGENT_GUIDE.md, and MCP_API_REFERENCE.md must include multi-frame and wait_for_new_frame docs'
    );
  });

  it('verifies P5-T36: create_joint scales anchor_a/anchor_b/anchor by length_unit (kToM) and stores separate anchorB in parity with Rust physics.rs', () => {
    const makeWorkspace = (): EngineStateSnapshot => {
      let state: EngineStateSnapshot = {
        parts: [],
        selectedPartId: '',
        joints: [],
        materials: [...DEFAULT_MATERIALS],
        feaResult: null,
        physicsFrames: [],
        quality: 'standard',
        renderMode: 'shaded',
      };
      state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
        part_id: 'base_t36',
        primitive_type: 'box',
        params: { width: 0.2, height: 0.04, depth: 0.04 },
      }).nextState;
      state.parts[0].isFixed = true;
      state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
        part_id: 'arm_t36',
        primitive_type: 'box',
        params: { width: 0.1, height: 0.02, depth: 0.02 },
      }).nextState;
      state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
        part_id: 'tip_t36',
        primitive_type: 'box',
        params: { width: 0.04, height: 0.02, depth: 0.02 },
      }).nextState;
      return state;
    };

    const assertVec3Close = (
      actual: [number, number, number] | undefined,
      expected: [number, number, number],
      label: string
    ) => {
      assert.ok(actual, `${label}: expected defined Vec3`);
      for (let i = 0; i < 3; i++) {
        assert.ok(
          Math.abs(actual[i] - expected[i]) < 1e-12,
          `${label}[${i}]: expected ${expected[i]}, got ${actual[i]}`
        );
      }
    };

    // 1. Default length_unit ('mm'): anchor_a and anchor_b scale by 1e-3 and stay separate
    let s = makeWorkspace();
    const resMm = executeMcpToolOnEngineState(s, 'create_joint', {
      joint_id: 'j_rev_mm',
      joint_type: 'revolute',
      part_a: 'base_t36',
      part_b: 'arm_t36',
      anchor_a: [120, -35, 10],
      anchor_b: [-50, 15, -5],
      axis: [0, 0, 1],
    });
    assert.equal(resMm.response.length_unit, 'mm');
    const jRevMm = resMm.nextState.joints.find((j) => j.id === 'j_rev_mm')!;
    assertVec3Close(jRevMm.anchor, [0.12, -0.035, 0.01], 'j_rev_mm.anchor');
    assertVec3Close(jRevMm.anchorB, [-0.05, 0.015, -0.005], 'j_rev_mm.anchorB');

    // 2. Explicit length_unit ('m'): anchor_a and anchor_b preserved in SI meters
    const resM = executeMcpToolOnEngineState(resMm.nextState, 'create_joint', {
      joint_id: 'j_prism_m',
      joint_type: 'prismatic',
      part_a: 'arm_t36',
      part_b: 'tip_t36',
      anchor_a: [0.05, 0, 0],
      anchor_b: [-0.02, 0.01, 0],
      axis: [1, 0, 0],
      length_unit: 'm',
    });
    assert.equal(resM.response.length_unit, 'm');
    const jPrismM = resM.nextState.joints.find((j) => j.id === 'j_prism_m')!;
    assertVec3Close(jPrismM.anchor, [0.05, 0, 0], 'j_prism_m.anchor');
    assertVec3Close(jPrismM.anchorB, [-0.02, 0.01, 0], 'j_prism_m.anchorB');

    // 3. Passing only anchor_b does NOT leak into anchor (anchor defaults to [0,0,0])
    const resOnlyB = executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
      joint_id: 'j_only_b',
      joint_type: 'spherical',
      part_a: 'base_t36',
      part_b: 'arm_t36',
      anchor_b: [40, -20, 10],
    });
    const jOnlyB = resOnlyB.nextState.joints[0];
    assertVec3Close(jOnlyB.anchor, [0, 0, 0], 'j_only_b.anchor');
    assertVec3Close(jOnlyB.anchorB, [0.04, -0.02, 0.01], 'j_only_b.anchorB');

    // 4. Legacy alias 'anchor' scales by kToM, while canonical 'anchor_a' takes precedence
    const resLegacy = executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
      joint_id: 'j_legacy_anchor',
      joint_type: 'fixed',
      part_a: 'base_t36',
      part_b: 'arm_t36',
      anchor: [80, 20, -10],
    });
    assertVec3Close(resLegacy.nextState.joints[0].anchor, [0.08, 0.02, -0.01], 'legacy.anchor');
    assertVec3Close(resLegacy.nextState.joints[0].anchorB, [0, 0, 0], 'legacy.anchorB');

    const resPrecedence = executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
      joint_id: 'j_precedence',
      joint_type: 'revolute',
      part_a: 'base_t36',
      part_b: 'arm_t36',
      anchor: [999, 999, 999],
      anchor_a: [30, 0, 0],
      anchor_b: [-10, 0, 0],
    });
    assertVec3Close(resPrecedence.nextState.joints[0].anchor, [0.03, 0, 0], 'precedence.anchor');
    assertVec3Close(resPrecedence.nextState.joints[0].anchorB, [-0.01, 0, 0], 'precedence.anchorB');

    // 5. Gear joint omits anchorB by default (matches Rust CadJointType::Gear & live_sync_adapter)
    const resGear = executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
      joint_id: 'j_gear_t36',
      joint_type: 'gear',
      part_a: 'arm_t36',
      part_b: 'tip_t36',
      ratio: 2.0,
    });
    assert.deepEqual(resGear.nextState.joints[0].anchor, [0, 0, 0]);
    assert.equal(resGear.nextState.joints[0].anchorB, undefined);

    // 6. Rust-parity validation for malformed anchor_a / anchor_b / anchor
    for (const badPayload of [
      { anchor_a: 'not_an_array' },
      { anchor_a: [1, 2] },
      { anchor_a: [1, '2', 3] },
      { anchor_a: [Number.NaN, 0, 0] },
      { anchor_b: [0, Number.POSITIVE_INFINITY, 0] },
      { anchor_b: [1, 2, 3, 4] },
      { anchor: [null, 0, 0] },
    ]) {
      assert.throws(
        () =>
          executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
            joint_type: 'revolute',
            part_a: 'base_t36',
            part_b: 'arm_t36',
            ...badPayload,
          }),
        /create_joint '(anchor_a|anchor_b|anchor)/
      );
    }

    // 7. Clone isolation: anchorB in previous state snapshot is not mutated by later tool calls
    const origAnchorB = [...jRevMm.anchorB!];
    jRevMm.anchorB![0] = 999;
    assertVec3Close(
      resM.nextState.joints.find((j) => j.id === 'j_rev_mm')!.anchorB,
      origAnchorB as [number, number, number],
      'cloned anchorB isolation'
    );

    // 8. End-to-end kinematics integration: hinged arm created with mm anchors pivots at SI meters
    let kinState = makeWorkspace();
    // Place arm_t36 centered at x = +0.15 m (length 0.1 m -> left end at x = +0.10 m)
    // and base_t36 at x = 0 (length 0.2 m -> right end at x = +0.10 m).
    // Joint connects base_t36 local +100 mm ([0.1,0,0] m) to arm_t36 local -50 mm ([-0.05,0,0] m).
    kinState.parts.find((p) => p.id === 'arm_t36')!.position = [0.15, 0, 0];
    // Put tip_t36 as a fixed obstacle at [0.1, 0.08, 0] so 90° sweep hits it only if pivot is at 0.1 m (NOT 100 m!)
    const obstacle = kinState.parts.find((p) => p.id === 'tip_t36')!;
    obstacle.isFixed = true;
    obstacle.position = [0.1, 0.08, 0];

    kinState = executeMcpToolOnEngineState(kinState, 'create_joint', {
      joint_id: 'j_hinge_mm',
      joint_type: 'revolute',
      part_a: 'base_t36',
      part_b: 'arm_t36',
      anchor_a: [100, 0, 0], // 100 mm -> 0.1 m
      anchor_b: [-50, 0, 0], // -50 mm -> -0.05 m
      axis: [0, 0, 1],
    }).nextState;

    const mechRes = executeMcpToolOnEngineState(kinState, 'analyze_mechanism', {}).response;
    assert.equal(mechRes.dof_numeric, 1);

    const sweepRes = executeMcpToolOnEngineState(kinState, 'sweep_joint', {
      joint_id: 'j_hinge_mm',
      from: 0,
      to: 90,
      steps: 18,
    }).response;
    assert.equal(
      sweepRes.status,
      'FAIL',
      `Expected hinged arm pivoting at SI anchor_a=0.1m / anchor_b=-0.05m to collide with obstacle at [0.1, 0.08, 0], got ${JSON.stringify(sweepRes)}`
    );
    assert.equal(sweepRes.first_collision_step, 16);
    assert.equal(sweepRes.first_collision_angle_deg, 80);
    assert.deepEqual(sweepRes.first_collision_pairs, [['arm_t36', 'tip_t36']]);
  });

  it('verifies P5-T37: define_material rejects explicit empty, whitespace, or non-string id/material_id in parity with Rust cad.rs', () => {
    const makeBaseState = (): EngineStateSnapshot => ({
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    });

    const validProps = {
      young_modulus_gpa: 210,
      poisson_ratio: 0.3,
      yield_strength_mpa: 355,
      density_kg_m3: 7850,
    };

    // 1. Explicit empty / whitespace / non-string `id` is rejected
    for (const badId of ['', '   ', '\t\n', null, 123, false]) {
      const state = makeBaseState();
      const beforeCount = state.materials.length;
      assert.throws(
        () =>
          executeMcpToolOnEngineState(state, 'define_material', {
            ...validProps,
            id: badId,
          }),
        /Material 'id' cannot be empty/,
        `Expected define_material to reject explicit id=${JSON.stringify(badId)}`
      );
      assert.equal(
        state.materials.length,
        beforeCount,
        'Rejected define_material call must not mutate state.materials'
      );
    }

    // 2. Explicit empty / whitespace / non-string `material_id` is rejected
    for (const badMatId of ['', '   ', '\t\n', null, 456, true]) {
      const state = makeBaseState();
      assert.throws(
        () =>
          executeMcpToolOnEngineState(state, 'define_material', {
            ...validProps,
            material_id: badMatId,
          }),
        /Material 'material_id' cannot be empty/,
        `Expected define_material to reject explicit material_id=${JSON.stringify(badMatId)}`
      );
    }

    // 3. Explicit empty alias is rejected even when the other alias is valid (no silent `||` bypass)
    assert.throws(
      () =>
        executeMcpToolOnEngineState(makeBaseState(), 'define_material', {
          ...validProps,
          material_id: '',
          id: 'valid_fallback_id',
        }),
      /Material 'material_id' cannot be empty/
    );
    assert.throws(
      () =>
        executeMcpToolOnEngineState(makeBaseState(), 'define_material', {
          ...validProps,
          material_id: 'valid_primary_id',
          id: '   ',
        }),
      /Material 'id' cannot be empty/
    );

    // 4. Omitted keys (both undefined) still auto-generate a `mat_<timestamp>` ID
    const generated = executeMcpToolOnEngineState(
      makeBaseState(),
      'define_material',
      {
        ...validProps,
        name: 'Auto-ID Alloy',
      }
    );
    assert.match(String(generated.response.material_id), /^mat_\d+$/);
    const autoReg = generated.nextState.materials.find(
      (m) => m.id === generated.response.material_id
    );
    assert.ok(autoReg, 'Expected auto-generated material to be stored');
    assert.equal(autoReg.name, 'Auto-ID Alloy');

    // 5. Valid explicit `id` and `material_id` succeed (trimmed)
    const viaId = executeMcpToolOnEngineState(
      makeBaseState(),
      'define_material',
      {
        ...validProps,
        id: '  custom_s355_p5_t37  ',
      }
    );
    assert.equal(viaId.response.material_id, 'custom_s355_p5_t37');
    assert.ok(
      viaId.nextState.materials.some((m) => m.id === 'custom_s355_p5_t37')
    );

    const viaMaterialId = executeMcpToolOnEngineState(
      makeBaseState(),
      'define_material',
      {
        ...validProps,
        material_id: 'custom_ti_p5_t37',
        name: 'Custom Ti P5-T37',
      }
    );
    assert.equal(viaMaterialId.response.material_id, 'custom_ti_p5_t37');
    assert.ok(
      viaMaterialId.nextState.materials.some((m) => m.id === 'custom_ti_p5_t37')
    );
  });

  it('verifies P5-T39: docs/MCP_API_REFERENCE.md §42 bake_coupled_simulation and §43 query_simulation_frame match all Rust mod.rs schema properties and wait_timeout_ms/async_mode contract', () => {
    const modRs = fs.readFileSync(
      path.resolve(process.cwd(), 'crates/mcp-cad-server/src/tools/mod.rs'),
      'utf8'
    );
    const apiRef = fs.readFileSync(
      path.resolve(process.cwd(), 'docs/MCP_API_REFERENCE.md'),
      'utf8'
    );

    const extractRustSchemaProperties = (toolName: string): Record<string, any> => {
      const marker = `name: "${toolName}".to_string(),`;
      const start = modRs.indexOf(marker);
      assert.ok(start !== -1, `Could not locate tool '${toolName}' in mod.rs`);
      const schemaIdx = modRs.indexOf('input_schema: json!({', start);
      assert.ok(schemaIdx !== -1, `Could not locate input_schema for '${toolName}' in mod.rs`);
      const jsonStart = modRs.indexOf('{', schemaIdx);
      let depth = 0;
      let inStr = false;
      let escaped = false;
      let jsonEnd = -1;
      for (let i = jsonStart; i < modRs.length; i++) {
        const ch = modRs[i];
        if (inStr) {
          if (escaped) {
            escaped = false;
          } else if (ch === '\\') {
            escaped = true;
          } else if (ch === '"') {
            inStr = false;
          }
          continue;
        }
        if (ch === '"') {
          inStr = true;
        } else if (ch === '{') {
          depth++;
        } else if (ch === '}') {
          depth--;
          if (depth === 0) {
            jsonEnd = i + 1;
            break;
          }
        }
      }
      assert.ok(jsonEnd > jsonStart, `Unbalanced json! block for '${toolName}' in mod.rs`);
      const parsed = JSON.parse(modRs.slice(jsonStart, jsonEnd)) as {
        properties?: Record<string, any>;
      };
      assert.ok(
        parsed.properties && typeof parsed.properties === 'object',
        `Missing properties in input_schema for '${toolName}'`
      );
      return parsed.properties;
    };

    const splitMarkdownRow = (line: string): string[] => {
      const inner = line.trim().replace(/^\|/, '').replace(/\|$/, '');
      const cells: string[] = [];
      let buf = '';
      for (let i = 0; i < inner.length; i++) {
        if (inner[i] === '\\' && inner[i + 1] === '|') {
          buf += '|';
          i++;
        } else if (inner[i] === '|') {
          cells.push(buf.trim());
          buf = '';
        } else {
          buf += inner[i];
        }
      }
      cells.push(buf.trim());
      return cells;
    };

    const parseSectionParamTable = (
      sectionHeading: string,
      nextHeading: string | null
    ): { section: string; table: Map<string, { type: string; required: string; desc: string }> } => {
      const start = apiRef.indexOf(sectionHeading);
      assert.ok(start !== -1, `Could not locate '${sectionHeading}' in docs/MCP_API_REFERENCE.md`);
      const end = nextHeading ? apiRef.indexOf(nextHeading, start) : apiRef.length;
      assert.ok(end > start, `Could not determine end of '${sectionHeading}'`);
      const section = apiRef.slice(start, end);

      const headerIdx = section.indexOf('#### Входные параметры');
      assert.ok(headerIdx !== -1, `Missing '#### Входные параметры' in '${sectionHeading}'`);
      const tableLines = section
        .slice(headerIdx)
        .split('\n')
        .filter((l) => l.trim().startsWith('|'));
      assert.ok(tableLines.length >= 3, `Expected markdown table in '${sectionHeading}'`);

      const table = new Map<string, { type: string; required: string; desc: string }>();
      for (const row of tableLines.slice(2)) {
        const cols = splitMarkdownRow(row);
        assert.equal(
          cols.length,
          4,
          `Expected 4 columns in '${sectionHeading}' parameter row (check unescaped pipes): ${row}`
        );
        const paramNames = Array.from(cols[0].matchAll(/`([a-z0-9_]+)`/g), (m) => m[1]);
        assert.equal(
          paramNames.length,
          1,
          `Expected exactly 1 dedicated parameter per table row in '${sectionHeading}', got ${JSON.stringify(paramNames)} in: ${cols[0]}`
        );
        const key = paramNames[0];
        assert.ok(!table.has(key), `Duplicate parameter row '${key}' in '${sectionHeading}'`);
        table.set(key, { type: cols[1], required: cols[2], desc: cols[3] });
      }
      return { section, table };
    };

    // 1. Verify §42 bake_coupled_simulation 1:1 parameter parity with mod.rs (all 35 properties)
    const rustBakeProps = extractRustSchemaProperties('bake_coupled_simulation');
    const rustBakeKeys = Object.keys(rustBakeProps);
    assert.equal(
      rustBakeKeys.length,
      35,
      `Expected 35 schema properties in mod.rs bake_coupled_simulation, found ${rustBakeKeys.length}`
    );

    const { section: bakeSection, table: bakeTable } = parseSectionParamTable(
      '### 42. `bake_coupled_simulation`',
      '### 43. `query_simulation_frame`'
    );
    assert.equal(
      bakeTable.size,
      rustBakeKeys.length,
      `Expected ${rustBakeKeys.length} dedicated parameter rows in §42 bake_coupled_simulation, found ${bakeTable.size}`
    );
    for (const key of rustBakeKeys) {
      assert.ok(
        bakeTable.has(key),
        `Parameter '${key}' from mod.rs bake_coupled_simulation is missing from docs/MCP_API_REFERENCE.md §42`
      );
    }

    // Verify the previously-missing parameters + P5-T58 initial_overlap_mode/initial_overlap_ramp_ms + P5-T104 FaceSplitting options + wait_for_new_frame & async_mode semantics
    for (const requiredDocKey of [
      'wait_timeout_ms',
      'wait_for_new_frame',
      'output_fps',
      'max_frames',
      'mesh_density',
      'enable_plasticity',
      'enable_fracture',
      'fracture_topology_mode',
      'face_split_normal_alignment',
      'crack_max_penetration_tol',
      'crack_self_contact_friction',
      'enable_contact',
      'corotated',
      'contact_friction',
      'initial_overlap_mode',
      'initial_overlap_ramp_ms',
      'length_unit',
      'async_mode',
    ]) {
      assert.ok(bakeTable.has(requiredDocKey), `Expected dedicated row for '${requiredDocKey}' in §42`);
    }

    const waitTimeoutDesc = bakeTable.get('wait_timeout_ms')!.desc;
    assert.ok(
      waitTimeoutDesc.includes('30000') && waitTimeoutDesc.includes('120000') && waitTimeoutDesc.includes('ms'),
      `wait_timeout_ms must document 30000 ms default and 120000 ms max, got: ${waitTimeoutDesc}`
    );

    const asyncDesc = bakeTable.get('async_mode')!.desc;
    assert.ok(
      asyncDesc.includes('true') &&
        asyncDesc.includes('false') &&
        asyncDesc.includes('wait_timeout_ms') &&
        asyncDesc.includes('30000') &&
        asyncDesc.includes('running') &&
        asyncDesc.includes('job_id') &&
        asyncDesc.includes('progress_pct') &&
        asyncDesc.includes('frames_cached') &&
        asyncDesc.includes('estimated_remaining_ms'),
      `async_mode must document true, false, and omitted bounded-wait behavior returning running + progress/ETA, got: ${asyncDesc}`
    );
    assert.ok(
      !asyncDesc.includes('false (по умолчанию)'),
      'async_mode must not claim false is the default synchronous wait'
    );

    const contactFrictionDesc = bakeTable.get('contact_friction')!.desc;
    assert.ok(
      contactFrictionDesc.includes('0.2'),
      `contact_friction must document default 0.2, got: ${contactFrictionDesc}`
    );
    const maxFramesDesc = bakeTable.get('max_frames')!.desc;
    assert.ok(
      maxFramesDesc.includes('1..5000') &&
        maxFramesDesc.includes('300') &&
        maxFramesDesc.includes('600') &&
        maxFramesDesc.includes('1200'),
      `max_frames must document range 1..5000 and accuracy_level defaults, got: ${maxFramesDesc}`
    );
    const outputFpsDesc = bakeTable.get('output_fps')!.desc;
    assert.ok(
      outputFpsDesc.includes('Hz') || outputFpsDesc.includes('1/s'),
      `output_fps must document Hz / 1/s units, got: ${outputFpsDesc}`
    );
    const lengthUnitBakeDesc = bakeTable.get('length_unit')!.desc;
    assert.ok(
      lengthUnitBakeDesc.includes('"mm"') && bakeTable.get('length_unit')!.type.includes('"m"'),
      `bake_coupled_simulation length_unit must document "mm" and "m", got: ${lengthUnitBakeDesc}`
    );

    // 2. Verify §43 query_simulation_frame 1:1 parameter parity with mod.rs (all 7 properties)
    const rustQueryProps = extractRustSchemaProperties('query_simulation_frame');
    const rustQueryKeys = Object.keys(rustQueryProps);
    assert.equal(
      rustQueryKeys.length,
      7,
      `Expected 7 schema properties in mod.rs query_simulation_frame, found ${rustQueryKeys.length}`
    );

    const { section: querySection, table: queryTable } = parseSectionParamTable(
      '### 43. `query_simulation_frame`',
      '## Группа 9: Цифровой скульптинг (Z-Sculpt)'
    );
    assert.equal(
      queryTable.size,
      rustQueryKeys.length,
      `Expected ${rustQueryKeys.length} dedicated parameter rows in §43 query_simulation_frame, found ${queryTable.size}`
    );
    for (const key of rustQueryKeys) {
      assert.ok(
        queryTable.has(key),
        `Parameter '${key}' from mod.rs query_simulation_frame is missing from docs/MCP_API_REFERENCE.md §43`
      );
    }

    // 3. Validate JSON request examples in §42 and §43 against Rust schema keys
    const verifyRequestExamples = (
      section: string,
      toolName: string,
      allowedKeys: Set<string>
    ) => {
      const jsonBlocks = Array.from(section.matchAll(/```json\n([\s\S]*?)\n```/g), (m) => m[1]);
      assert.ok(jsonBlocks.length >= 1, `Expected at least 1 JSON example block in '${toolName}'`);
      for (const rawBlock of jsonBlocks) {
        const parsed = JSON.parse(rawBlock) as Record<string, any>;
        assert.equal(parsed.jsonrpc, '2.0');
        assert.equal(parsed.method, 'tools/call');
        assert.equal(parsed.params.name, toolName);
        const args = parsed.params.arguments as Record<string, unknown>;
        for (const argKey of Object.keys(args)) {
          assert.ok(
            allowedKeys.has(argKey),
            `JSON example for '${toolName}' uses undocumented/unknown parameter '${argKey}'`
          );
        }
      }
    };

    verifyRequestExamples(bakeSection, 'bake_coupled_simulation', new Set(rustBakeKeys));
    verifyRequestExamples(querySection, 'query_simulation_frame', new Set(rustQueryKeys));
  });

  it('verifies P5-T41: evaluateFeatureTree recalculates mass/inertiaTensor by density for stl_import and runs subsequent DAG nodes', () => {
    // 1. Parse a real binary STL cube (0.10 x 0.10 x 0.10 m => volume = 0.001 m³) at steel density (7850 kg/m³)
    const rawBox = createBoxMesh(0.1, 0.1, 0.1, 7850);
    const stlBuffer = exportMeshToStlBinary(rawBox, 'p5_t41_cube');
    const stlSteel = parseStlBuffer(stlBuffer, 7850, 1.0);
    const steelMass = stlSteel.mass;
    const steelInertia = [...stlSteel.inertiaTensor] as [number, number, number];
    assert.ok(Math.abs(stlSteel.volume - 0.001) < 1e-6);
    assert.ok(Math.abs(steelMass - 7.85) < 1e-4);

    // 2. Single stl_import node WITH params.mesh: changing material density (7850 -> 2700 -> 4430)
    //    must rescale mass and inertiaTensor strictly proportionally without mutating original mesh
    const dagWithParamsMesh = [
      {
        id: 'node_stl',
        name: 'Imported Cube STL',
        type: 'stl_import' as const,
        params: { file_path: '/output/p5_t41_cube.stl', mesh: stlSteel },
        enabled: true,
      },
    ];
    const aluDensity = 2700;
    const tiDensity = 4430;
    const stlAlu = evaluateFeatureTree(dagWithParamsMesh, 'standard', aluDensity, stlSteel);
    assert.notEqual(stlAlu, stlSteel, 'Density change must not mutate/return stale existingMesh reference');
    assert.ok(Math.abs(stlSteel.mass - steelMass) < 1e-12, 'Original stlSteel mesh must remain unmutated');
    assert.ok(Math.abs(stlAlu.volume - stlSteel.volume) < 1e-12);
    assert.ok(Math.abs(stlAlu.mass - stlAlu.volume * aluDensity) < 1e-9);
    const aluRatio = aluDensity / 7850;
    for (let axis = 0; axis < 3; axis++) {
      assert.ok(
        Math.abs(stlAlu.inertiaTensor[axis] - steelInertia[axis] * aluRatio) /
          Math.max(steelInertia[axis] * aluRatio, 1e-12) <
          1e-9,
        `inertiaTensor[${axis}] must scale strictly proportionally to density`
      );
    }

    const stlTi = evaluateFeatureTree(dagWithParamsMesh, 'standard', tiDensity, stlAlu);
    assert.ok(Math.abs(stlTi.mass - stlTi.volume * tiDensity) < 1e-9);
    const tiRatio = tiDensity / 7850;
    for (let axis = 0; axis < 3; axis++) {
      assert.ok(
        Math.abs(stlTi.inertiaTensor[axis] - steelInertia[axis] * tiRatio) /
          Math.max(steelInertia[axis] * tiRatio, 1e-12) <
          1e-9
      );
    }

    // 3. Single stl_import node WITHOUT params.mesh (e.g. handleImportStlFile / live sync):
    //    falls back to existingMesh and rescales mass & inertiaTensor
    const dagWithoutParamsMesh = [
      {
        id: 'node_stl',
        name: 'Uploaded STL',
        type: 'stl_import' as const,
        params: { filename: 'p5_t41_cube.stl', triangles: stlSteel.triangleCount },
        enabled: true,
      },
    ];
    const uploadedAlu = evaluateFeatureTree(dagWithoutParamsMesh, 'standard', aluDensity, stlSteel);
    assert.equal(uploadedAlu.triangleCount, stlSteel.triangleCount);
    assert.ok(Math.abs(uploadedAlu.mass - stlSteel.volume * aluDensity) < 1e-9);
    for (let axis = 0; axis < 3; axis++) {
      assert.ok(
        Math.abs(uploadedAlu.inertiaTensor[axis] - steelInertia[axis] * aluRatio) /
          Math.max(steelInertia[axis] * aluRatio, 1e-12) <
          1e-9
      );
    }

    // 3b. Zero-mass edge case in rescaleMeshForDensity recomputes box-equivalent inertia
    const zeroMassMesh = { ...stlSteel, mass: 0, inertiaTensor: [0, 0, 0] as [number, number, number] };
    const recoveredMesh = rescaleMeshForDensity(zeroMassMesh, aluDensity);
    assert.ok(Math.abs(recoveredMesh.mass - stlSteel.volume * aluDensity) < 1e-9);
    assert.ok(recoveredMesh.inertiaTensor[0] > 0 && recoveredMesh.inertiaTensor[1] > 0 && recoveredMesh.inertiaTensor[2] > 0);

    // 4. stl_import + subsequent transform node (WITH params.mesh):
    //    must run transform instead of early-returning existingMesh, and must NOT double-transform
    //    when re-evaluated on material change with existingMesh = alreadyTransformedMesh
    const dagWithTransform = [
      ...dagWithParamsMesh,
      {
        id: 'tr_1',
        name: 'Shift +X 0.2m',
        type: 'transform' as const,
        params: { translation: [0.2, 0, 0], rotation_deg: [0, 0, 0], scale: [1, 1, 1] },
        enabled: true,
      },
    ];
    const transformedSteel = evaluateFeatureTree(dagWithTransform, 'standard', 7850, stlSteel);
    assert.ok(Math.abs(transformedSteel.boundingBox.min[0] - 0.15) < 1e-5, 'Transform must execute after stl_import');
    assert.ok(Math.abs(transformedSteel.boundingBox.max[0] - 0.25) < 1e-5);
    assert.ok(Math.abs(transformedSteel.mass - 7.85) < 1e-4);

    const transformedAlu = evaluateFeatureTree(dagWithTransform, 'standard', aluDensity, transformedSteel);
    assert.ok(
      Math.abs(transformedAlu.boundingBox.min[0] - 0.15) < 1e-5 &&
        Math.abs(transformedAlu.boundingBox.max[0] - 0.25) < 1e-5,
      'Re-evaluating stl_import + transform on material change must NOT double-transform'
    );
    assert.ok(Math.abs(transformedAlu.mass - transformedAlu.volume * aluDensity) < 1e-9);
    for (let axis = 0; axis < 3; axis++) {
      assert.ok(
        Math.abs(transformedAlu.inertiaTensor[axis] - transformedSteel.inertiaTensor[axis] * aluRatio) /
          Math.max(transformedSteel.inertiaTensor[axis] * aluRatio, 1e-12) <
          1e-9
      );
    }

    // 4b. Disabling transform node restores the untransformed root STL mesh
    const dagDisabledTransform = dagWithTransform.map((n) =>
      n.id === 'tr_1' ? { ...n, enabled: false } : n
    );
    const revertedAlu = evaluateFeatureTree(dagDisabledTransform, 'standard', aluDensity, transformedSteel);
    assert.ok(Math.abs(revertedAlu.boundingBox.min[0] - -0.05) < 1e-5);
    assert.ok(Math.abs(revertedAlu.boundingBox.max[0] - 0.05) < 1e-5);
    assert.ok(Math.abs(revertedAlu.mass - revertedAlu.volume * aluDensity) < 1e-9);

    // 4c. stl_import WITHOUT params.mesh + subsequent transform using existingMesh as base
    const dagNoMeshTransform = [
      ...dagWithoutParamsMesh,
      {
        id: 'tr_1',
        name: 'Shift +Y 0.15m',
        type: 'transform' as const,
        params: { translation: [0, 0.15, 0] },
        enabled: true,
      },
    ];
    const shiftedFromExisting = evaluateFeatureTree(dagNoMeshTransform, 'standard', aluDensity, stlSteel);
    assert.ok(Math.abs(shiftedFromExisting.boundingBox.min[1] - 0.1) < 1e-5);
    assert.ok(Math.abs(shiftedFromExisting.boundingBox.max[1] - 0.2) < 1e-5);
    assert.ok(Math.abs(shiftedFromExisting.mass - shiftedFromExisting.volume * aluDensity) < 1e-9);

    // 5. stl_import + subsequent cut_hole node:
    //    must execute cut_hole even when existingMesh is provided, and rescale on density change
    const dagWithHole = [
      ...dagWithParamsMesh,
      {
        id: 'hole_1',
        name: 'Through Bore Ø30mm',
        type: 'cut_hole' as const,
        params: { position: [0, 0, 0], normal: [0, 0, -1], radius: 0.015, depth: 0.1 },
        enabled: true,
      },
    ];
    const holedSteel = evaluateFeatureTree(dagWithHole, 'standard', 7850, stlSteel);
    assert.ok(
      holedSteel.volume < stlSteel.volume - 1e-5,
      'cut_hole after stl_import must reduce volume instead of returning untouched existingMesh'
    );
    assert.ok(holedSteel.eulerGenus >= 1, 'Through hole on stl_import must produce genus >= 1');
    assert.ok(Math.abs(holedSteel.mass - holedSteel.volume * 7850) < 1e-6);

    const holedAlu = evaluateFeatureTree(dagWithHole, 'standard', aluDensity, holedSteel);
    assert.ok(Math.abs(holedAlu.volume - holedSteel.volume) < 1e-9);
    assert.ok(Math.abs(holedAlu.mass - holedAlu.volume * aluDensity) < 1e-9);
    for (let axis = 0; axis < 3; axis++) {
      assert.ok(
        Math.abs(holedAlu.inertiaTensor[axis] - holedSteel.inertiaTensor[axis] * aluRatio) /
          Math.max(holedSteel.inertiaTensor[axis] * aluRatio, 1e-12) <
          1e-9
      );
    }

    // 6. End-to-end MCP workflow: import_stl -> transform_part -> define_material(part_id)
    //    and import_stl -> boolean_difference -> define_material(part_id)
    let state: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };
    state = executeMcpToolOnEngineState(state, 'import_stl', {
      file_path: 'output/p5_t41_part.stl',
      part_id: 'stl_p5t41',
      material: 'steel_1045',
    }).nextState;
    state = executeMcpToolOnEngineState(state, 'transform_part', {
      part_id: 'stl_p5t41',
      translation: [0.1, 0, 0],
    }).nextState;
    const beforeMatPart = state.parts.find((p) => p.id === 'stl_p5t41')!;
    const beforeMass = beforeMatPart.mesh.mass;
    const beforeInertia = [...beforeMatPart.mesh.inertiaTensor];
    const beforeMinX = beforeMatPart.mesh.boundingBox.min[0];

    state = executeMcpToolOnEngineState(state, 'define_material', {
      name: 'p5t41_alu',
      density_kg_m3: aluDensity,
      youngs_modulus_gpa: 69,
      poissons_ratio: 0.33,
      yield_strength_mpa: 276,
      part_id: 'stl_p5t41',
    }).nextState;
    const afterMatPart = state.parts.find((p) => p.id === 'stl_p5t41')!;
    assert.ok(
      Math.abs(afterMatPart.mesh.boundingBox.min[0] - beforeMinX) < 1e-6,
      'define_material on transformed STL part must preserve exact transformed position'
    );
    assert.ok(
      Math.abs(afterMatPart.mesh.mass - beforeMass * aluRatio) / Math.max(beforeMass * aluRatio, 1e-12) < 1e-9,
      'define_material on STL part must update mass proportionally to new density'
    );
    for (let axis = 0; axis < 3; axis++) {
      assert.ok(
        Math.abs(afterMatPart.mesh.inertiaTensor[axis] - beforeInertia[axis] * aluRatio) /
          Math.max(beforeInertia[axis] * aluRatio, 1e-12) <
          1e-9
      );
    }

    // 6b. STL + boolean_difference preserves CSG volume while rescaling density on material reassignment
    state = executeMcpToolOnEngineState(state, 'import_stl', {
      file_path: 'output/p5_t41_csg.stl',
      part_id: 'stl_csg_target',
      material: 'steel_1045',
    }).nextState;
    state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 'stl_csg_tool',
      primitive_type: 'box',
      params: { width: 0.02, height: 0.02, depth: 0.08 },
    }).nextState;
    state = executeMcpToolOnEngineState(state, 'boolean_difference', {
      target_part_id: 'stl_csg_target',
      tool_part_id: 'stl_csg_tool',
    }).nextState;
    const csgBefore = state.parts.find((p) => p.id === 'stl_csg_target')!;
    const csgVolBefore = csgBefore.mesh.volume;
    const csgMassBefore = csgBefore.mesh.mass;
    assert.ok(csgVolBefore < 0.05 * 0.05 * 0.05 - 1e-6);

    state = executeMcpToolOnEngineState(state, 'define_material', {
      name: 'p5t41_ti',
      density_kg_m3: tiDensity,
      youngs_modulus_gpa: 114,
      poissons_ratio: 0.34,
      yield_strength_mpa: 880,
      part_id: 'stl_csg_target',
    }).nextState;
    const csgAfter = state.parts.find((p) => p.id === 'stl_csg_target')!;
    assert.ok(Math.abs(csgAfter.mesh.volume - csgVolBefore) < 1e-9, 'CSG difference volume must be preserved');
    assert.ok(
      Math.abs(csgAfter.mesh.mass - csgMassBefore * tiRatio) / Math.max(csgMassBefore * tiRatio, 1e-12) < 1e-9
    );
  });

  it('verifies P5-T25: docs/MCP_API_REFERENCE.md §37 check_gear_strength matches all Rust mod.rs schema properties including youngs_modulus_gpa and poissons_ratio', () => {
    const modRs = fs.readFileSync(
      path.resolve(process.cwd(), 'crates/mcp-cad-server/src/tools/mod.rs'),
      'utf-8'
    );
    const apiRef = fs.readFileSync(
      path.resolve(process.cwd(), 'docs/MCP_API_REFERENCE.md'),
      'utf-8'
    );

    // 1. Extract check_gear_strength input_schema.properties from mod.rs
    const marker = 'name: "check_gear_strength".to_string()';
    const startIdx = modRs.indexOf(marker);
    assert.ok(startIdx !== -1, 'Could not find check_gear_strength definition in mod.rs');
    const propsIdx = modRs.indexOf('"properties": {', startIdx);
    assert.ok(propsIdx !== -1, 'Could not find properties block for check_gear_strength in mod.rs');
    const openBrace = modRs.indexOf('{', propsIdx);
    let depth = 0;
    let closeBrace = -1;
    for (let i = openBrace; i < modRs.length; i++) {
      if (modRs[i] === '{') depth++;
      else if (modRs[i] === '}') {
        depth--;
        if (depth === 0) {
          closeBrace = i;
          break;
        }
      }
    }
    assert.ok(closeBrace > openBrace, 'Could not match closing brace of check_gear_strength properties');
    const rustProps = JSON.parse(modRs.slice(openBrace, closeBrace + 1)) as Record<
      string,
      { type?: string; description?: string }
    >;

    assert.ok(
      rustProps.youngs_modulus_gpa && rustProps.youngs_modulus_gpa.type === 'number',
      'mod.rs check_gear_strength must define numeric youngs_modulus_gpa'
    );
    assert.ok(
      rustProps.youngs_modulus_gpa.description?.includes('GPa'),
      'mod.rs check_gear_strength.youngs_modulus_gpa must specify GPa'
    );
    assert.ok(
      rustProps.poissons_ratio && rustProps.poissons_ratio.type === 'number',
      'mod.rs check_gear_strength must define numeric poissons_ratio'
    );
    assert.ok(
      rustProps.poissons_ratio.description?.includes('dimensionless') &&
        rustProps.poissons_ratio.description?.includes('(-1.0, 0.5)'),
      'mod.rs check_gear_strength.poissons_ratio must specify dimensionless and (-1.0, 0.5)'
    );

    // 2. Isolate section ### 37. `check_gear_strength` in docs/MCP_API_REFERENCE.md
    const secHeading = '### 37. `check_gear_strength`';
    const nextHeading = '### 38. `analyze_mechanism`';
    const secStart = apiRef.indexOf(secHeading);
    const secEnd = apiRef.indexOf(nextHeading, secStart);
    assert.ok(secStart !== -1 && secEnd > secStart, 'Could not isolate section 37 in MCP_API_REFERENCE.md');
    const sec37 = apiRef.slice(secStart, secEnd);

    const tableIdx = sec37.indexOf('#### Входные параметры');
    assert.ok(tableIdx !== -1, 'Missing #### Входные параметры in section 37');
    const tableLines = sec37
      .slice(tableIdx)
      .split('\n')
      .filter((line) => line.startsWith('| `'));

    const docParams = new Map<string, { type: string; desc: string }>();
    for (const row of tableLines) {
      const cells = row
        .split('|')
        .slice(1, -1)
        .map((c) => c.trim());
      if (cells.length < 4) continue;
      const names = Array.from(cells[0].matchAll(/`([^`]+)`/g), (m) => m[1]);
      for (const name of names) {
        docParams.set(name, { type: cells[1], desc: cells[3] });
      }
    }

    for (const rustKey of Object.keys(rustProps)) {
      assert.ok(
        docParams.has(rustKey),
        `Rust check_gear_strength parameter '${rustKey}' is missing from docs/MCP_API_REFERENCE.md §37`
      );
    }

    const docE = docParams.get('youngs_modulus_gpa')!;
    assert.ok(
      docE.type.includes('number') && (docE.desc.includes('ГПа') || docE.desc.includes('GPa')),
      `MCP_API_REFERENCE.md youngs_modulus_gpa must specify number and GPa, got: ${docE.type} | ${docE.desc}`
    );
    const docNu = docParams.get('poissons_ratio')!;
    assert.ok(
      docNu.type.includes('number') && docNu.desc.includes('(-1.0, 0.5)'),
      `MCP_API_REFERENCE.md poissons_ratio must specify number and (-1.0, 0.5), got: ${docNu.type} | ${docNu.desc}`
    );
  });

  it('verifies P5-T26: docs/MCP_API_REFERENCE.md §1 create_part matches all Rust mod.rs schema properties including part_id and non-empty validation', () => {
    const modRs = fs.readFileSync(
      path.resolve(process.cwd(), 'crates/mcp-cad-server/src/tools/mod.rs'),
      'utf-8'
    );
    const apiRef = fs.readFileSync(
      path.resolve(process.cwd(), 'docs/MCP_API_REFERENCE.md'),
      'utf-8'
    );

    const marker = 'name: "create_part".to_string()';
    const startIdx = modRs.indexOf(marker);
    assert.ok(startIdx !== -1, 'Could not find create_part definition in mod.rs');
    const propsIdx = modRs.indexOf('"properties": {', startIdx);
    assert.ok(propsIdx !== -1, 'Could not find properties block for create_part in mod.rs');
    const openBrace = modRs.indexOf('{', propsIdx);
    let depth = 0;
    let closeBrace = -1;
    for (let i = openBrace; i < modRs.length; i++) {
      if (modRs[i] === '{') depth++;
      else if (modRs[i] === '}') {
        depth--;
        if (depth === 0) {
          closeBrace = i;
          break;
        }
      }
    }
    assert.ok(closeBrace > openBrace, 'Could not match closing brace of create_part properties');
    const rustProps = JSON.parse(modRs.slice(openBrace, closeBrace + 1)) as Record<
      string,
      { type?: string; description?: string }
    >;

    assert.ok(
      rustProps.part_id && rustProps.part_id.type === 'string',
      'mod.rs create_part must define string part_id'
    );
    assert.ok(
      rustProps.name && rustProps.name.type === 'string',
      'mod.rs create_part must define string name'
    );

    const secHeading = '### 1. `create_part`';
    const nextHeading = '### 2. `list_parts`';
    const secStart = apiRef.indexOf(secHeading);
    const secEnd = apiRef.indexOf(nextHeading, secStart);
    assert.ok(secStart !== -1 && secEnd > secStart, 'Could not isolate section 1 in MCP_API_REFERENCE.md');
    const sec1 = apiRef.slice(secStart, secEnd);

    const tableIdx = sec1.indexOf('#### Входные параметры');
    const exampleIdx = sec1.indexOf('#### Пример запроса', tableIdx);
    assert.ok(tableIdx !== -1 && exampleIdx > tableIdx, 'Missing parameter table in section 1');
    const tableLines = sec1
      .slice(tableIdx, exampleIdx)
      .split('\n')
      .filter((line) => line.startsWith('| `'));

    const docParams = new Map<string, { type: string; required: string; desc: string }>();
    for (const row of tableLines) {
      const cells = row
        .split('|')
        .slice(1, -1)
        .map((c) => c.trim());
      if (cells.length < 4) continue;
      const names = Array.from(cells[0].matchAll(/`([^`]+)`/g), (m) => m[1]);
      for (const name of names) {
        docParams.set(name, { type: cells[1], required: cells[2], desc: cells[3] });
      }
    }

    for (const rustKey of Object.keys(rustProps)) {
      assert.ok(
        docParams.has(rustKey),
        `Rust create_part parameter '${rustKey}' is missing from docs/MCP_API_REFERENCE.md §1`
      );
    }

    const docPartId = docParams.get('part_id')!;
    assert.ok(
      docPartId.type.includes('string') &&
        docPartId.required === 'Нет' &&
        docPartId.desc.includes('INVALID_ARGUMENT') &&
        docPartId.desc.includes('ground') &&
        docPartId.desc.includes('world'),
      `MCP_API_REFERENCE.md part_id row must document optional string, INVALID_ARGUMENT, and reserved ground/world, got: ${JSON.stringify(docPartId)}`
    );
    const docName = docParams.get('name')!;
    assert.ok(
      docName.type.includes('string') &&
        docName.required === 'Да' &&
        docName.desc.includes('INVALID_ARGUMENT'),
      `MCP_API_REFERENCE.md name row must document required non-empty string with INVALID_ARGUMENT, got: ${JSON.stringify(docName)}`
    );
  });

  it('verifies P5-T42: DAG inspector summarizes internal binary params.mesh instead of JSON.stringify and CadRightSidebar uses RUST_MCP_TOOLS_COUNT (43)', () => {
    const cubeMesh = createBoxMesh(0.1, 0.1, 0.1, 7850);
    const stlPart = buildStandaloneNativeStlPart(
      '/output/p5_t42_cube.stl',
      'P5-T42 Cube',
      cubeMesh,
      'steel_1045',
      'p5_t42_cube'
    );
    const entries = buildDagInspectorEntries(stlPart.dag[0].params);
    const meshEntry = entries.find((e) => e.key === 'mesh');
    assert.ok(meshEntry && meshEntry.kind === 'mesh_summary', 'params.mesh must map to compact mesh_summary');
    if (meshEntry && meshEntry.kind === 'mesh_summary') {
      assert.equal(meshEntry.summary, `${cubeMesh.triangleCount}Δ · ${cubeMesh.vertexCount}V`);
      assert.ok(!meshEntry.summary.includes('"vertices"'));
    }

    const leftSrc = fs.readFileSync(
      path.resolve(process.cwd(), 'src/components/CadLeftSidebar.tsx'),
      'utf8'
    );
    const rightSrc = fs.readFileSync(
      path.resolve(process.cwd(), 'src/components/CadRightSidebar.tsx'),
      'utf8'
    );
    assert.ok(leftSrc.includes('buildDagInspectorEntries(node.params)'));
    assert.ok(!leftSrc.includes('{JSON.stringify(val)}'));
    assert.ok(rightSrc.includes('({RUST_MCP_TOOLS_COUNT} Rust)'));
    assert.ok(!rightSrc.includes('(41 Rust)'));
  });

  it('verifies P5-T44: create_joint strictly validates limits_unit, computes gearRatio = teeth_a / teeth_b, and supports axis_a / axis_b in parity with Rust physics.rs', () => {
    const makeGearWorkspace = (): EngineStateSnapshot => {
      const baseMesh = createBoxMesh(0.2, 0.2, 0.04, 7850);
      const gearMeshA = createCylinderMesh(0.03, 0.02, 'draft', 7850);
      const gearMeshB = createCylinderMesh(0.06, 0.02, 'draft', 7850);
      return {
        parts: [
          {
            id: 'housing_t44',
            name: 'Housing',
            materialId: 'steel_1045',
            dag: [],
            mesh: baseMesh,
            visible: true,
            isFixed: true,
            position: [0, 0, 0],
            rotation: [0, 0, 0],
            scale: [1, 1, 1],
          },
          {
            id: 'pinion_t44',
            name: 'Pinion',
            materialId: 'steel_1045',
            dag: [],
            mesh: gearMeshA,
            visible: true,
            isFixed: false,
            position: [0, 0, 0.05],
            rotation: [0, 0, 0],
            scale: [1, 1, 1],
          },
          {
            id: 'wheel_t44',
            name: 'Wheel',
            materialId: 'steel_1045',
            dag: [],
            mesh: gearMeshB,
            visible: true,
            isFixed: false,
            position: [0.1, 0, 0.05],
            rotation: [0, 0, 0],
            scale: [1, 1, 1],
          },
        ],
        selectedPartId: 'pinion_t44',
        joints: [],
        materials: [...DEFAULT_MATERIALS],
        feaResult: null,
        physicsFrames: [],
        quality: 'standard',
        renderMode: 'shaded',
      };
    };

    // 1. Valid limits_unit ('deg', 'DEG', 'rad', 'RAD', omitted/null)
    const revDegUpper = executeMcpToolOnEngineState(makeGearWorkspace(), 'create_joint', {
      joint_id: 'j_rev_deg_upper',
      joint_type: 'revolute',
      part_a: 'housing_t44',
      part_b: 'pinion_t44',
      limits: [-90, 90],
      limits_unit: 'DEG',
    }).nextState.joints[0];
    assert.ok(revDegUpper.limits);
    assert.ok(Math.abs(revDegUpper.limits[0] - -Math.PI / 2) < 1e-9);
    assert.ok(Math.abs(revDegUpper.limits[1] - Math.PI / 2) < 1e-9);

    const revRadUpper = executeMcpToolOnEngineState(makeGearWorkspace(), 'create_joint', {
      joint_id: 'j_rev_rad_upper',
      joint_type: 'revolute',
      part_a: 'housing_t44',
      part_b: 'pinion_t44',
      limits: [-1.2, 1.2],
      limits_unit: 'RAD',
    }).nextState.joints[0];
    assert.deepEqual(revRadUpper.limits, [-1.2, 1.2]);

    const revNullUnit = executeMcpToolOnEngineState(makeGearWorkspace(), 'create_joint', {
      joint_id: 'j_rev_null_unit',
      joint_type: 'revolute',
      part_a: 'housing_t44',
      part_b: 'pinion_t44',
      limits: [-45, 45],
      limits_unit: null,
    }).nextState.joints[0];
    assert.ok(revNullUnit.limits);
    assert.ok(Math.abs(revNullUnit.limits[0] - -Math.PI / 4) < 1e-9);

    // 2. Reject invalid limits_unit values (both with and without limits)
    for (const badLimitsUnit of ['degrees', 'radians', 'foo', '', ' deg ', 123, true, {}]) {
      assert.throws(
        () =>
          executeMcpToolOnEngineState(makeGearWorkspace(), 'create_joint', {
            joint_type: 'revolute',
            part_a: 'housing_t44',
            part_b: 'pinion_t44',
            limits: [-30, 30],
            limits_unit: badLimitsUnit,
          }),
        /limits_unit/,
        `Expected invalid limits_unit=${JSON.stringify(badLimitsUnit)} with limits to throw`
      );
      assert.throws(
        () =>
          executeMcpToolOnEngineState(makeGearWorkspace(), 'create_joint', {
            joint_type: 'revolute',
            part_a: 'housing_t44',
            part_b: 'pinion_t44',
            limits_unit: badLimitsUnit,
          }),
        /limits_unit/,
        `Expected invalid limits_unit=${JSON.stringify(badLimitsUnit)} without limits to throw`
      );
    }

    // 3. Gear joint computes gearRatio = teeth_a / teeth_b, supports explicit ratio/gear_ratio & default 1.0
    const gearTeethRes = executeMcpToolOnEngineState(makeGearWorkspace(), 'create_joint', {
      joint_id: 'j_gear_teeth',
      joint_type: 'gear',
      part_a: 'pinion_t44',
      part_b: 'wheel_t44',
      teeth_a: 20,
      teeth_b: 40,
    }).nextState.joints[0];
    assert.equal(gearTeethRes.gearRatio, 0.5);
    assert.deepEqual(gearTeethRes.axis, [0, 0, 1]);
    assert.deepEqual(gearTeethRes.axisB, [0, 0, 1]);

    const gearRatioOverridesTeeth = executeMcpToolOnEngineState(makeGearWorkspace(), 'create_joint', {
      joint_id: 'j_gear_override',
      joint_type: 'gear',
      part_a: 'pinion_t44',
      part_b: 'wheel_t44',
      ratio: -0.75,
      teeth_a: 20,
      teeth_b: 40,
    }).nextState.joints[0];
    assert.equal(gearRatioOverridesTeeth.gearRatio, -0.75);

    const gearLegacyRatio = executeMcpToolOnEngineState(makeGearWorkspace(), 'create_joint', {
      joint_id: 'j_gear_legacy',
      joint_type: 'gear',
      part_a: 'pinion_t44',
      part_b: 'wheel_t44',
      gear_ratio: 1.5,
    }).nextState.joints[0];
    assert.equal(gearLegacyRatio.gearRatio, 1.5);

    const gearDefaultRatio = executeMcpToolOnEngineState(makeGearWorkspace(), 'create_joint', {
      joint_id: 'j_gear_default',
      joint_type: 'gear',
      part_a: 'pinion_t44',
      part_b: 'wheel_t44',
    }).nextState.joints[0];
    assert.equal(gearDefaultRatio.gearRatio, 1.0);

    // 4. Reject invalid gear ratio / teeth_a / teeth_b in parity with Rust physics.rs
    for (const badGearParams of [
      { ratio: 0 },
      { ratio: 1e-12 },
      { ratio: Number.NaN },
      { ratio: Number.POSITIVE_INFINITY },
      { ratio: '0.5' },
      { gear_ratio: 0 },
      { teeth_a: 20 },
      { teeth_b: 40 },
      { teeth_a: 20, teeth_b: null },
      { teeth_a: 0, teeth_b: 40 },
      { teeth_a: -10, teeth_b: 40 },
      { teeth_a: 20, teeth_b: 0 },
      { teeth_a: 20, teeth_b: -5 },
      { teeth_a: '20', teeth_b: 40 },
      { teeth_a: Number.NaN, teeth_b: 40 },
      { teeth_a: 1e-10, teeth_b: 1e3 },
    ]) {
      assert.throws(
        () =>
          executeMcpToolOnEngineState(makeGearWorkspace(), 'create_joint', {
            joint_type: 'gear',
            part_a: 'pinion_t44',
            part_b: 'wheel_t44',
            ...badGearParams,
          }),
        /create_joint/,
        `Expected invalid gear payload ${JSON.stringify(badGearParams)} to throw`
      );
    }

    // 5. Support axis_a / axis_b with fallback to axis, zero-vector rejection, and clone isolation
    const gearFallbackAxis = executeMcpToolOnEngineState(makeGearWorkspace(), 'create_joint', {
      joint_id: 'j_gear_axis_fallback',
      joint_type: 'gear',
      part_a: 'pinion_t44',
      part_b: 'wheel_t44',
      axis: [0, 1, 0],
      axis_b: [1, 0, 0],
      teeth_a: 18,
      teeth_b: 36,
    }).nextState;
    assert.deepEqual(gearFallbackAxis.joints[0].axis, [0, 1, 0]);
    assert.deepEqual(gearFallbackAxis.joints[0].axisB, [1, 0, 0]);
    assert.equal(gearFallbackAxis.joints[0].gearRatio, 0.5);

    // Clone isolation for axisB across subsequent tool execution
    const snapBefore = gearFallbackAxis.joints[0];
    const nextAfterClone = executeMcpToolOnEngineState(gearFallbackAxis, 'list_parts', {}).nextState;
    snapBefore.axisB![0] = 99;
    assert.deepEqual(nextAfterClone.joints[0].axisB, [1, 0, 0]);

    for (const badAxes of [
      { axis_a: [0, 0, 0], axis_b: [0, 0, 1] },
      { axis_a: [0, 0, 1], axis_b: [0, 0, 0] },
      { axis: [0, 0, 0] },
      { axis_a: [1, 2] },
      { axis_b: 'z' },
    ]) {
      assert.throws(
        () =>
          executeMcpToolOnEngineState(makeGearWorkspace(), 'create_joint', {
            joint_type: 'gear',
            part_a: 'pinion_t44',
            part_b: 'wheel_t44',
            teeth_a: 20,
            teeth_b: 40,
            ...badAxes,
          }),
        /create_joint/,
        `Expected invalid gear axes ${JSON.stringify(badAxes)} to throw`
      );
    }

    // 6. End-to-end bevel gear assembly (orthogonal Z and X axes) in analyze_mechanism:
    // 2 moving gears (12 DOF) - 5 (rev Z) - 5 (rev X) - 1 (bevel gear Z->X) = 1 DOF
    let bevelState = makeGearWorkspace();
    bevelState = executeMcpToolOnEngineState(bevelState, 'create_joint', {
      joint_id: 'j_rev_pinion',
      joint_type: 'revolute',
      part_a: 'housing_t44',
      part_b: 'pinion_t44',
      axis: [0, 0, 1],
    }).nextState;
    bevelState = executeMcpToolOnEngineState(bevelState, 'create_joint', {
      joint_id: 'j_rev_wheel',
      joint_type: 'revolute',
      part_a: 'housing_t44',
      part_b: 'wheel_t44',
      axis: [1, 0, 0],
    }).nextState;
    bevelState = executeMcpToolOnEngineState(bevelState, 'create_joint', {
      joint_id: 'j_bevel_gear',
      joint_type: 'gear',
      part_a: 'pinion_t44',
      part_b: 'wheel_t44',
      teeth_a: 15,
      teeth_b: 30,
      axis_a: [0, 0, 1],
      axis_b: [1, 0, 0],
    }).nextState;

    const bevelAnalysis = executeMcpToolOnEngineState(bevelState, 'analyze_mechanism', {}).response;
    assert.equal(bevelAnalysis.dof_numeric, 1);
    assert.equal(bevelAnalysis.redundant_constraints, 0);
  });

  it('verifies P5-T46: revolute joint.limits clamp angle and zero angular velocity at stops in stepKinematicsAssembly and run_physics_simulation', () => {
    let state: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 'hinge_arm_p5_t46',
      primitive_type: 'box',
      params: { width: 0.2, height: 0.04, depth: 0.04 },
    }).nextState;

    // 1. MCP create_joint (limits: [-45, 90] deg -> [-pi/4, pi/2] rad) + run_physics_simulation
    state = executeMcpToolOnEngineState(state, 'create_joint', {
      joint_id: 'j_hinge_p5_t46',
      joint_type: 'revolute',
      part_a: 'ground',
      part_b: 'hinge_arm_p5_t46',
      axis: [0, 0, 1],
      limits: [-45, 90],
    }).nextState;

    const minRad = (-45 * Math.PI) / 180;
    const maxRad = (90 * Math.PI) / 180;

    state = executeMcpToolOnEngineState(state, 'set_joint_motor', {
      joint_id: 'j_hinge_p5_t46',
      target_velocity: 4.0, // rad/s -> 4.0 rad > pi/2 over 1.0 s
      max_torque: 50.0,
    }).nextState;

    const simRes = executeMcpToolOnEngineState(state, 'run_physics_simulation', {
      duration_seconds: 1.0,
      dt: 0.02,
    });
    state = simRes.nextState;

    const armAfterPos = state.parts.find((p) => p.id === 'hinge_arm_p5_t46')!;
    assert.ok(
      Math.abs(state.joints[0].currentAngleRad - maxRad) < 1e-9,
      `Expected revolute joint angle to clamp at +pi/2 (${maxRad}), got ${state.joints[0].currentAngleRad}`
    );
    assert.ok(
      Math.abs(armAfterPos.rotation[2] - maxRad) < 1e-9,
      `Expected part rotation[2] to clamp at +pi/2 (${maxRad}), got ${armAfterPos.rotation[2]}`
    );
    const lastFrame = state.physicsFrames[state.physicsFrames.length - 1];
    assert.deepEqual(lastFrame.partTransforms['hinge_arm_p5_t46'].angularVelocity, [0, 0, 0]);

    // analyze_mechanism should report the joint at its upper stop with motor blocked
    const mechReport = executeMcpToolOnEngineState(state, 'analyze_mechanism', {}).response;
    assert.equal(mechReport.joints_at_limits.length, 1);
    assert.equal(mechReport.joints_at_limits[0].boundary, 'max');
    assert.equal(mechReport.joints_at_limits[0].motor_blocked, true);

    // 2. Reversing motor away from upper stop moves freely with non-zero velocity, then clamps at lower stop (-45 deg)
    state = executeMcpToolOnEngineState(state, 'set_joint_motor', {
      joint_id: 'j_hinge_p5_t46',
      target_velocity: -4.0,
      max_torque: 50.0,
    }).nextState;

    // At dt = 0 (frame 0), driving away from maxL must keep negative velocity
    const stepAwayDt0 = stepKinematicsAssembly(state.parts, state.joints, 0);
    assert.deepEqual(stepAwayDt0.angularVelocities['hinge_arm_p5_t46'], [0, 0, -4.0]);

    const stepMid = stepKinematicsAssembly(state.parts, state.joints, 0.1);
    assert.ok(
      Math.abs(stepMid.updatedJoints[0].currentAngleRad - (maxRad - 0.4)) < 1e-9,
      `Expected intermediate reverse angle ${maxRad - 0.4}, got ${stepMid.updatedJoints[0].currentAngleRad}`
    );
    assert.deepEqual(stepMid.angularVelocities['hinge_arm_p5_t46'], [0, 0, -4.0]);

    const stepMinClamp = stepKinematicsAssembly(stepMid.updatedParts, stepMid.updatedJoints, 1.0);
    const armAfterNeg = stepMinClamp.updatedParts.find((p) => p.id === 'hinge_arm_p5_t46')!;
    assert.ok(
      Math.abs(stepMinClamp.updatedJoints[0].currentAngleRad - minRad) < 1e-9,
      `Expected revolute joint angle to clamp at -pi/4 (${minRad}), got ${stepMinClamp.updatedJoints[0].currentAngleRad}`
    );
    assert.ok(
      Math.abs(armAfterNeg.rotation[2] - minRad) < 1e-9,
      `Expected part rotation[2] to clamp at -pi/4 (${minRad}), got ${armAfterNeg.rotation[2]}`
    );
    assert.deepEqual(stepMinClamp.angularVelocities['hinge_arm_p5_t46'], [0, 0, 0]);

    // 3. Reversed tuple limits [max, min] + negative Y axis [0, -1, 0] (verifies no -0 in angularVelocities)
    const yPart = {
      ...armAfterPos,
      id: 'hinge_y_neg',
      rotation: [0, 0, 0] as [number, number, number],
    };
    const yJoint = {
      id: 'j_hinge_y_neg',
      name: 'Y Hinge',
      type: 'revolute' as const,
      partA: 'ground',
      partB: 'hinge_y_neg',
      anchor: [0, 0, 0] as [number, number, number],
      axis: [0, -1, 0] as [number, number, number],
      limits: [Math.PI / 3, -Math.PI / 6] as [number, number], // intentionally reversed [max, min]
      motorSpeedRpm: 5.0,
      motorTorqueNm: 25,
      motorEnabled: true,
      currentAngleRad: 0,
    };
    const stepY = stepKinematicsAssembly([yPart], [yJoint], 1.0);
    assert.ok(Math.abs(stepY.updatedJoints[0].currentAngleRad - Math.PI / 3) < 1e-9);
    assert.ok(Math.abs(stepY.updatedParts[0].rotation[1] - -Math.PI / 3) < 1e-9);
    assert.deepEqual(stepY.angularVelocities['hinge_y_neg'], [0, 0, 0]);

    // 4. Locked zero-range revolute joint [0, 0] stays locked at dt = 0 and dt > 0 in both directions
    const lockedJoint = {
      ...yJoint,
      id: 'j_locked_rev',
      axis: [1, 0, 0] as [number, number, number],
      limits: [0, 0] as [number, number],
      motorSpeedRpm: 10.0,
      currentAngleRad: 0,
    };
    const stepLockedDt0 = stepKinematicsAssembly([yPart], [lockedJoint], 0);
    assert.equal(stepLockedDt0.updatedJoints[0].currentAngleRad, 0);
    assert.deepEqual(stepLockedDt0.angularVelocities['hinge_y_neg'], [0, 0, 0]);

    const stepLockedPos = stepKinematicsAssembly([yPart], [lockedJoint], 0.5);
    assert.equal(stepLockedPos.updatedJoints[0].currentAngleRad, 0);
    assert.deepEqual(stepLockedPos.updatedParts[0].rotation, [0, 0, 0]);
    assert.deepEqual(stepLockedPos.angularVelocities['hinge_y_neg'], [0, 0, 0]);

    const stepLockedNeg = stepKinematicsAssembly(
      [yPart],
      [{ ...lockedJoint, motorSpeedRpm: -10.0 }],
      0.5
    );
    assert.equal(stepLockedNeg.updatedJoints[0].currentAngleRad, 0);
    assert.deepEqual(stepLockedNeg.angularVelocities['hinge_y_neg'], [0, 0, 0]);

    // 5. Unlimited revolute joint and non-finite limits rotate freely without NaN
    const freeJoint = {
      ...yJoint,
      id: 'j_free_rev',
      axis: [0, 0, 1] as [number, number, number],
      limits: undefined,
      motorSpeedRpm: 10.0,
      currentAngleRad: 0,
    };
    const stepFree = stepKinematicsAssembly([yPart], [freeJoint], 1.0);
    assert.ok(Math.abs(stepFree.updatedJoints[0].currentAngleRad - 10.0) < 1e-9);
    assert.deepEqual(stepFree.angularVelocities['hinge_y_neg'], [0, 0, 10.0]);

    const nanLimitJoint = {
      ...freeJoint,
      id: 'j_nan_rev',
      limits: [Number.NaN, Math.PI] as [number, number],
    };
    const stepNan = stepKinematicsAssembly([yPart], [nanLimitJoint], 0.5);
    assert.ok(Number.isFinite(stepNan.updatedJoints[0].currentAngleRad));
    assert.ok(Math.abs(stepNan.updatedJoints[0].currentAngleRad - 5.0) < 1e-9);
  });

  it('verifies P5-T47: detectPressAssembly clamps maxStrokeM to physical solidHeightM clearance and accounts for initialGapM without double-counting', () => {
    const steelDensity = 7850;
    const aluDensity = 2700;

    const makePressScene = (specimenHeightM: number, initialGapM: number, limits: [number, number]) => {
      const halfH = specimenHeightM * 0.5;
      const basePart = {
        id: 'p47_base',
        name: 'Press Base',
        materialId: 'steel_1045',
        dag: [{ id: 'b1', name: 'Box', type: 'box' as const, params: { width: 0.5, height: 0.5, depth: 0.1 }, enabled: true }],
        mesh: createBoxMesh(0.5, 0.5, 0.1, steelDensity),
        visible: true,
        isFixed: true,
        position: [0, 0, -(halfH + 0.05)] as [number, number, number],
        rotation: [0, 0, 0] as [number, number, number],
        scale: [1, 1, 1] as [number, number, number],
      };
      const specimen = {
        id: 'p47_specimen',
        name: 'Column Specimen',
        materialId: 'alu_6061',
        dag: [{ id: 'c1', name: 'Box', type: 'box' as const, params: { width: 0.2, height: 0.2, depth: specimenHeightM }, enabled: true }],
        mesh: createBoxMesh(0.2, 0.2, specimenHeightM, aluDensity),
        visible: true,
        isFixed: false,
        position: [0, 0, 0] as [number, number, number],
        rotation: [0, 0, 0] as [number, number, number],
        scale: [1, 1, 1] as [number, number, number],
      };
      const ram = {
        id: 'p47_ram',
        name: 'Press Ram',
        materialId: 'steel_1045',
        dag: [{ id: 'p1', name: 'Box', type: 'box' as const, params: { width: 0.5, height: 0.5, depth: 0.1 }, enabled: true }],
        mesh: createBoxMesh(0.5, 0.5, 0.1, steelDensity),
        visible: true,
        isFixed: false,
        position: [0, 0, halfH + initialGapM + 0.05] as [number, number, number],
        rotation: [0, 0, 0] as [number, number, number],
        scale: [1, 1, 1] as [number, number, number],
      };
      const joint = {
        id: 'p47_slider',
        name: 'Press Slider',
        type: 'prismatic' as const,
        partA: 'p47_base',
        partB: 'p47_ram',
        anchor: [0, 0, -halfH] as [number, number, number],
        anchorB: [0, 0, halfH + initialGapM] as [number, number, number],
        axis: [0, 0, 1] as [number, number, number],
        limits,
        motorSpeedRpm: 0,
        motorLinearSpeedMs: -0.5,
        motorTorqueNm: 50000,
        motorEnabled: true,
        currentAngleRad: 0,
      };
      return detectPressAssembly([basePart, specimen, ram], [joint], DEFAULT_MATERIALS);
    };

    // 1. Specimen height 2.0 m (solidHeightM = 0.90 m, physical clearance = 1.10 m) with 1.25 m joint travel
    //    must clamp maxStrokeM to 1.10 m so press ram never penetrates solidHeightM.
    const clampedBySolid = makePressScene(2.0, 0.0, [0, -1.25]);
    assert.ok(clampedBySolid, 'Expected press assembly to be detected');
    assert.ok(Math.abs(clampedBySolid.solidHeightM - 0.9) < 1e-6);
    assert.ok(
      Math.abs(clampedBySolid.maxStrokeM - 1.1) < 1e-5,
      `Expected maxStrokeM to clamp at 1.10 m (baseFaceS - pressFaceS - solidHeightM), got ${clampedBySolid.maxStrokeM}`
    );

    // 2. Non-zero air gap (initialGapM = 0.50 m) with generous joint limit (2.0 m):
    //    total travel (initialGapM + maxStrokeM) must stop at baseFaceS - solidHeightM (no gap double-counting).
    const withGapBaseLimited = makePressScene(2.0, 0.5, [0, -2.0]);
    assert.ok(withGapBaseLimited, 'Expected press assembly with air gap to be detected');
    assert.ok(Math.abs(withGapBaseLimited.initialGapM - 0.5) < 1e-5);
    assert.ok(
      Math.abs(withGapBaseLimited.maxStrokeM - 1.1) < 1e-5,
      `Expected pure compression maxStrokeM = 1.10 m (not 1.60 m), got ${withGapBaseLimited.maxStrokeM}`
    );
    const finalPressFaceS =
      withGapBaseLimited.pressFaceS + withGapBaseLimited.initialGapM + withGapBaseLimited.maxStrokeM;
    assert.ok(
      finalPressFaceS <= withGapBaseLimited.baseFaceS - withGapBaseLimited.solidHeightM + 1e-5,
      `Press face must not penetrate past solidHeightM: finalPressFaceS=${finalPressFaceS}, limit=${withGapBaseLimited.baseFaceS - withGapBaseLimited.solidHeightM}`
    );

    // 3. Non-zero air gap (initialGapM = 0.50 m) with tighter joint limit (1.20 m):
    //    joint travel minus air gap limits pure compression to 0.70 m (total travel = 1.20 m).
    const withGapJointLimited = makePressScene(2.0, 0.5, [0, -1.2]);
    assert.ok(withGapJointLimited);
    assert.ok(
      Math.abs(withGapJointLimited.maxStrokeM - 0.7) < 1e-5,
      `Expected joint-limited compression maxStrokeM = 0.70 m (1.20 - 0.50), got ${withGapJointLimited.maxStrokeM}`
    );

    // 4. Non-finite prismatic limits fall back safely to freeLengthM - solidHeightM without NaN.
    const withNanLimit = makePressScene(2.0, 0.0, [0, Number.NaN]);
    assert.ok(withNanLimit);
    assert.ok(Number.isFinite(withNanLimit.maxStrokeM));
    assert.ok(Math.abs(withNanLimit.maxStrokeM - 1.1) < 1e-5);
  });

  it('verifies P5-T48: create_joint normalizes/validates joint_type, handles case-insensitive ground/world on part_a and part_b, rejects self-joints and duplicate joint_id (JOINT_ALREADY_EXISTS)', () => {
    const makeWorkspace = (): EngineStateSnapshot => {
      let state: EngineStateSnapshot = {
        parts: [],
        selectedPartId: '',
        joints: [],
        materials: [...DEFAULT_MATERIALS],
        feaResult: null,
        physicsFrames: [],
        quality: 'standard',
        renderMode: 'shaded',
      };
      state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
        part_id: 'arm_t48',
        primitive_type: 'box',
        params: { width: 0.1, height: 0.04, depth: 0.04 },
      }).nextState;
      state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
        part_id: 'link_t48',
        primitive_type: 'box',
        params: { width: 0.1, height: 0.04, depth: 0.04 },
      }).nextState;
      return state;
    };

    // 1. Case-insensitive joint_type normalization for all 5 supported types
    const supportedVariants: Array<[string, string]> = [
      ['REVOLUTE', 'revolute'],
      ['Prismatic', 'prismatic'],
      ['SPHERICAL', 'spherical'],
      ['Fixed', 'fixed'],
      ['GeAr', 'gear'],
    ];
    for (const [rawType, expectedType] of supportedVariants) {
      const res = executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
        joint_id: `j_type_${expectedType}`,
        joint_type: rawType,
        part_a: 'arm_t48',
        part_b: 'link_t48',
      });
      assert.equal(res.response.joint_type, expectedType);
      assert.equal(res.nextState.joints[0].type, expectedType);
    }

    // 2. Reject missing, null, non-string, empty, whitespace-padded, and unknown joint_type
    for (const badType of [
      undefined,
      null,
      123,
      true,
      ['revolute'],
      '',
      '   ',
      ' revolute ',
      'hinge',
      'ball',
      'slider',
      'universal',
    ]) {
      assert.throws(
        () =>
          executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
            joint_type: badType,
            part_a: 'arm_t48',
            part_b: 'link_t48',
          }),
        /joint_type/,
        `Expected create_joint to reject joint_type=${JSON.stringify(badType)}`
      );
    }

    // 3. Case-insensitive ground / world accepted on BOTH part_a and part_b
    for (const groundToken of ['ground', 'GROUND', 'Ground', 'world', 'WORLD', 'World']) {
      const resA = executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
        joint_id: `j_a_${groundToken}`,
        joint_type: 'revolute',
        part_a: groundToken,
        part_b: 'arm_t48',
      });
      assert.equal(resA.response.part_a, 'world');
      assert.equal(resA.response.part_b, 'arm_t48');
      assert.equal(resA.nextState.joints[0].partA, 'world');
      assert.equal(resA.nextState.joints[0].partB, 'arm_t48');

      const resB = executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
        joint_id: `j_b_${groundToken}`,
        joint_type: 'revolute',
        part_a: 'arm_t48',
        part_b: groundToken,
      });
      assert.equal(resB.response.part_a, 'arm_t48');
      assert.equal(resB.response.part_b, 'world');
      assert.equal(resB.nextState.joints[0].partA, 'arm_t48');
      assert.equal(resB.nextState.joints[0].partB, 'world');
      assert.equal(resB.nextState.joints[0].name, 'REVOLUTE (arm_t48)');
    }

    // End-to-end check: joint with part_b = 'GROUND' works in analyze_mechanism and physics
    let reversedGroundState = executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
      joint_id: 'j_rev_ground_b',
      joint_type: 'REVOLUTE',
      part_a: 'arm_t48',
      part_b: 'GROUND',
      axis: [0, 0, 1],
    }).nextState;
    reversedGroundState = executeMcpToolOnEngineState(reversedGroundState, 'create_joint', {
      joint_id: 'j_fix_link',
      joint_type: 'FIXED',
      part_a: 'link_t48',
      part_b: 'World',
    }).nextState;
    const mech = executeMcpToolOnEngineState(reversedGroundState, 'analyze_mechanism', {}).response;
    assert.equal(mech.dof_numeric, 1);

    // 4. Reject self-connections (part_a == part_b, case-insensitive, and ground/world pairs)
    const selfPairs: Array<[string, string]> = [
      ['arm_t48', 'arm_t48'],
      ['arm_t48', 'ARM_T48'],
      ['ground', 'ground'],
      ['world', 'world'],
      ['ground', 'world'],
      ['world', 'ground'],
      ['GROUND', 'World'],
      ['WORLD', 'Ground'],
    ];
    for (const [pA, pB] of selfPairs) {
      assert.throws(
        () =>
          executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
            joint_type: 'revolute',
            part_a: pA,
            part_b: pB,
          }),
        /connecting a part or ground to itself/,
        `Expected self-joint rejection for (${pA}, ${pB})`
      );
    }

    // Also reject missing / empty / non-string part_a or part_b, and unknown part_a / part_b
    for (const badParts of [
      { part_a: undefined, part_b: 'arm_t48' },
      { part_a: '', part_b: 'arm_t48' },
      { part_a: '   ', part_b: 'arm_t48' },
      { part_a: 42, part_b: 'arm_t48' },
      { part_a: 'ground', part_b: undefined },
      { part_a: 'ground', part_b: '' },
      { part_a: 'ground', part_b: '   ' },
      { part_a: 'ground', part_b: 99 },
      { part_a: 'ghost_a', part_b: 'arm_t48' },
      { part_a: 'arm_t48', part_b: 'ghost_b' },
    ]) {
      assert.throws(
        () =>
          executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
            joint_type: 'revolute',
            ...badParts,
          }),
        /part_a|part_b/
      );
    }

    // 5. Duplicate joint_id (including via id alias and surrounding whitespace) rejected with JOINT_ALREADY_EXISTS
    const firstRes = executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
      joint_id: 'j_unique_t48',
      joint_type: 'revolute',
      part_a: 'ground',
      part_b: 'arm_t48',
      axis: [0, 0, 1],
    });
    const stateWithFirst = firstRes.nextState;
    assert.equal(stateWithFirst.joints.length, 1);

    for (const dupPayload of [
      { joint_id: 'j_unique_t48' },
      { joint_id: '  j_unique_t48  ' },
      { id: 'j_unique_t48' },
    ]) {
      assert.throws(
        () =>
          executeMcpToolOnEngineState(stateWithFirst, 'create_joint', {
            ...dupPayload,
            joint_type: 'fixed',
            part_a: 'arm_t48',
            part_b: 'link_t48',
          }),
        /JOINT_ALREADY_EXISTS/,
        `Expected JOINT_ALREADY_EXISTS for ${JSON.stringify(dupPayload)}`
      );
    }
    // Original joint must remain untouched (no silent overwrite)
    assert.equal(stateWithFirst.joints.length, 1);
    assert.equal(stateWithFirst.joints[0].type, 'revolute');
    assert.equal(stateWithFirst.joints[0].partB, 'arm_t48');

    // 6. Auto-generated joint_id avoids colliding with an existing custom 'joint_2'
    const customCollisionState = executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
      joint_id: 'joint_2',
      joint_type: 'fixed',
      part_a: 'ground',
      part_b: 'arm_t48',
    }).nextState;
    const autoRes = executeMcpToolOnEngineState(customCollisionState, 'create_joint', {
      joint_type: 'revolute',
      part_a: 'arm_t48',
      part_b: 'link_t48',
    });
    assert.equal(autoRes.response.joint_id, 'joint_3');
    assert.equal(autoRes.nextState.joints.length, 2);
  });

  it('verifies P5-T50: create_part and import_stl reject explicit empty/whitespace/non-string part_id, id, name and reserved ground/world IDs in parity with Rust cad.rs', () => {
    const makeBaseState = (): EngineStateSnapshot => ({
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    });

    const emptyStrings = ['', '   ', '\t\n'];
    const nonStrings: unknown[] = [null, 123, false, true, {}, []];
    const reservedVariants = [
      'ground',
      'GROUND',
      'Ground',
      '  ground  ',
      '\tGROUND\n',
      'world',
      'WORLD',
      'World',
      '  world  ',
      '\tWorld\n',
    ];

    // 1. create_part: explicit empty/whitespace/non-string part_id and id alias
    for (const bad of emptyStrings) {
      const state = makeBaseState();
      assert.throws(
        () => executeMcpToolOnEngineState(state, 'create_part', { part_id: bad }),
        /INVALID_ARGUMENT: Argument 'part_id' cannot be empty/,
        `create_part must reject empty/whitespace part_id=${JSON.stringify(bad)}`
      );
      assert.equal(state.parts.length, 0);

      assert.throws(
        () => executeMcpToolOnEngineState(state, 'create_part', { id: bad }),
        /INVALID_ARGUMENT: Argument 'id' cannot be empty/,
        `create_part must reject empty/whitespace id=${JSON.stringify(bad)}`
      );
      assert.equal(state.parts.length, 0);
    }

    for (const bad of nonStrings) {
      const state = makeBaseState();
      assert.throws(
        () => executeMcpToolOnEngineState(state, 'create_part', { part_id: bad }),
        /INVALID_ARGUMENT: Argument 'part_id' must be a non-empty string/,
        `create_part must reject non-string part_id=${JSON.stringify(bad)}`
      );
      assert.throws(
        () => executeMcpToolOnEngineState(state, 'create_part', { id: bad }),
        /INVALID_ARGUMENT: Argument 'id' must be a non-empty string/,
        `create_part must reject non-string id=${JSON.stringify(bad)}`
      );
      assert.equal(state.parts.length, 0);
    }

    // No silent || bypass when one alias is invalid and the other is valid
    assert.throws(
      () =>
        executeMcpToolOnEngineState(makeBaseState(), 'create_part', {
          part_id: '',
          id: 'valid_fallback_part',
        }),
      /INVALID_ARGUMENT: Argument 'part_id' cannot be empty/
    );
    assert.throws(
      () =>
        executeMcpToolOnEngineState(makeBaseState(), 'create_part', {
          part_id: 'valid_primary_part',
          id: '   ',
        }),
      /INVALID_ARGUMENT: Argument 'id' cannot be empty/
    );
    assert.throws(
      () =>
        executeMcpToolOnEngineState(makeBaseState(), 'create_part', {
          part_id: 'valid_primary_part',
          id: 'WORLD',
        }),
      /INVALID_ARGUMENT: Part id 'WORLD' is reserved/
    );

    // 2. create_part: explicit empty/whitespace/non-string name
    for (const badName of emptyStrings) {
      const state = makeBaseState();
      assert.throws(
        () =>
          executeMcpToolOnEngineState(state, 'create_part', {
            part_id: 'valid_part_p5t50',
            name: badName,
          }),
        /INVALID_ARGUMENT: Argument 'name' cannot be empty/,
        `create_part must reject empty/whitespace name=${JSON.stringify(badName)}`
      );
      assert.equal(state.parts.length, 0);
    }
    for (const badName of nonStrings) {
      assert.throws(
        () =>
          executeMcpToolOnEngineState(makeBaseState(), 'create_part', {
            part_id: 'valid_part_p5t50',
            name: badName,
          }),
        /INVALID_ARGUMENT: Argument 'name' must be a non-empty string/,
        `create_part must reject non-string name=${JSON.stringify(badName)}`
      );
    }

    // 3. create_part: reserved 'ground' / 'world' IDs (case-insensitive, padded)
    for (const reserved of reservedVariants) {
      assert.throws(
        () => executeMcpToolOnEngineState(makeBaseState(), 'create_part', { part_id: reserved }),
        /INVALID_ARGUMENT: Part id '[^']+' is reserved \('ground' and 'world' are reserved static physics anchors\)/,
        `create_part must reject reserved part_id=${JSON.stringify(reserved)}`
      );
      assert.throws(
        () => executeMcpToolOnEngineState(makeBaseState(), 'create_part', { id: reserved }),
        /INVALID_ARGUMENT: Part id '[^']+' is reserved \('ground' and 'world' are reserved static physics anchors\)/,
        `create_part must reject reserved id=${JSON.stringify(reserved)}`
      );
    }

    // 4. create_part: valid omitted defaults & trimmed explicit values
    const autoCreated = executeMcpToolOnEngineState(makeBaseState(), 'create_part', {});
    assert.match(String(autoCreated.response.part_id), /^part_\d+$/);
    assert.equal(autoCreated.nextState.parts.length, 1);
    assert.equal(autoCreated.nextState.parts[0].name, autoCreated.response.part_id);

    const trimmedCreated = executeMcpToolOnEngineState(makeBaseState(), 'create_part', {
      part_id: '  bracket_p5t50  ',
      name: '  Main Bracket  ',
    });
    assert.equal(trimmedCreated.response.part_id, 'bracket_p5t50');
    assert.equal(trimmedCreated.nextState.parts[0].id, 'bracket_p5t50');
    assert.equal(trimmedCreated.nextState.parts[0].name, 'Main Bracket');

    const viaIdAlias = executeMcpToolOnEngineState(makeBaseState(), 'create_part', {
      id: '  shaft_alias_p5t50  ',
    });
    assert.equal(viaIdAlias.response.part_id, 'shaft_alias_p5t50');
    assert.equal(viaIdAlias.nextState.parts[0].name, 'shaft_alias_p5t50');

    // 5. import_stl: explicit empty/whitespace/non-string part_id, id, and name
    const validStl = { file_path: 'output/p5_t50_test.stl' };
    for (const bad of emptyStrings) {
      const state = makeBaseState();
      assert.throws(
        () => executeMcpToolOnEngineState(state, 'import_stl', { ...validStl, part_id: bad }),
        /INVALID_ARGUMENT: Argument 'part_id' cannot be empty/
      );
      assert.throws(
        () => executeMcpToolOnEngineState(state, 'import_stl', { ...validStl, id: bad }),
        /INVALID_ARGUMENT: Argument 'id' cannot be empty/
      );
      assert.throws(
        () =>
          executeMcpToolOnEngineState(state, 'import_stl', {
            ...validStl,
            part_id: 'stl_ok_p5t50',
            name: bad,
          }),
        /INVALID_ARGUMENT: Argument 'name' cannot be empty/
      );
      assert.equal(state.parts.length, 0);
    }

    for (const bad of nonStrings) {
      assert.throws(
        () => executeMcpToolOnEngineState(makeBaseState(), 'import_stl', { ...validStl, part_id: bad }),
        /INVALID_ARGUMENT: Argument 'part_id' must be a non-empty string/
      );
      assert.throws(
        () => executeMcpToolOnEngineState(makeBaseState(), 'import_stl', { ...validStl, id: bad }),
        /INVALID_ARGUMENT: Argument 'id' must be a non-empty string/
      );
      assert.throws(
        () =>
          executeMcpToolOnEngineState(makeBaseState(), 'import_stl', {
            ...validStl,
            part_id: 'stl_ok_p5t50',
            name: bad,
          }),
        /INVALID_ARGUMENT: Argument 'name' must be a non-empty string/
      );
    }

    assert.throws(
      () =>
        executeMcpToolOnEngineState(makeBaseState(), 'import_stl', {
          ...validStl,
          part_id: '',
          id: 'valid_stl_alias',
        }),
      /INVALID_ARGUMENT: Argument 'part_id' cannot be empty/
    );

    // 6. import_stl: reserved 'ground' / 'world' IDs (case-insensitive, padded)
    for (const reserved of reservedVariants) {
      assert.throws(
        () => executeMcpToolOnEngineState(makeBaseState(), 'import_stl', { ...validStl, part_id: reserved }),
        /INVALID_ARGUMENT: Part id '[^']+' is reserved \('ground' and 'world' are reserved static physics anchors\)/
      );
      assert.throws(
        () => executeMcpToolOnEngineState(makeBaseState(), 'import_stl', { ...validStl, id: reserved }),
        /INVALID_ARGUMENT: Part id '[^']+' is reserved \('ground' and 'world' are reserved static physics anchors\)/
      );
    }

    // 7. import_stl: valid omitted defaults & trimmed explicit values
    const defaultImported = executeMcpToolOnEngineState(makeBaseState(), 'import_stl', validStl);
    assert.equal(defaultImported.response.part_id, 'imported_stl_part');
    assert.equal(defaultImported.nextState.parts[0].name, 'imported_stl_part');

    const trimmedImported = executeMcpToolOnEngineState(makeBaseState(), 'import_stl', {
      ...validStl,
      part_id: '  stl_gear_p5t50  ',
      name: '  Imported Gear  ',
    });
    assert.equal(trimmedImported.response.part_id, 'stl_gear_p5t50');
    assert.equal(trimmedImported.nextState.parts[0].id, 'stl_gear_p5t50');
    assert.equal(trimmedImported.nextState.parts[0].name, 'Imported Gear');

    const viaStlIdAlias = executeMcpToolOnEngineState(makeBaseState(), 'import_stl', {
      ...validStl,
      id: '  stl_alias_p5t50  ',
    });
    assert.equal(viaStlIdAlias.response.part_id, 'stl_alias_p5t50');
    assert.equal(viaStlIdAlias.nextState.parts[0].name, 'stl_alias_p5t50');
  });

  const collectRepoMarkdownFiles = (repoRoot: string, relDir: string): string[] =>
    fs
      .readdirSync(path.resolve(repoRoot, relDir), { withFileTypes: true })
      .filter((entry) => entry.isFile() && entry.name.endsWith('.md'))
      .map((entry) => `${relDir}/${entry.name}`)
      .sort();

  const assertMarkdownDocsLinksResolve = (
    repoRoot: string,
    relDocPaths: string[]
  ): { totalInternalAnchorsChecked: number; totalLocalLinksChecked: number } => {
    const toGfmSlug = (headingText: string): string =>
      headingText
        .trim()
        .toLowerCase()
        .replace(/`/g, '')
        .replace(/\[([^\]]+)\]\([^)]+\)/g, '$1')
        .replace(/[^\p{L}\p{N}_ -]/gu, '')
        .replace(/ /g, '-');

    const collectGfmHeadingSlugs = (markdown: string): Set<string> => {
      const slugs = new Set<string>();
      const counts = new Map<string, number>();
      let inFence = false;
      for (const rawLine of markdown.split(/\r?\n/)) {
        if (rawLine.trim().startsWith('```')) {
          inFence = !inFence;
          continue;
        }
        if (inFence) continue;
        const m = rawLine.match(/^#{1,6}\s+(.+)$/);
        if (!m) continue;
        const base = toGfmSlug(m[1]);
        const seen = counts.get(base) ?? 0;
        counts.set(base, seen + 1);
        slugs.add(seen === 0 ? base : `${base}-${seen}`);
      }
      return slugs;
    };

    const slugCache = new Map<string, Set<string>>();
    const getSlugsForFile = (absFilePath: string): Set<string> => {
      let cached = slugCache.get(absFilePath);
      if (!cached) {
        cached = collectGfmHeadingSlugs(fs.readFileSync(absFilePath, 'utf8'));
        slugCache.set(absFilePath, cached);
      }
      return cached;
    };

    const mdLinkRe = /(?<!!)\[((?:`[^`]*`|[^[\]])+)\]\(([^)\s]+)(?:\s+"[^"]*")?\)/g;
    let totalInternalAnchorsChecked = 0;
    let totalLocalLinksChecked = 0;

    for (const relDocPath of relDocPaths) {
      const absDocPath = path.resolve(repoRoot, relDocPath);
      assert.ok(fs.existsSync(absDocPath), `Expected Markdown doc to exist: ${relDocPath}`);
      const content = fs.readFileSync(absDocPath, 'utf8');
      const ownSlugs = getSlugsForFile(absDocPath);
      const lines = content.split(/\r?\n/);
      let inFence = false;

      for (let i = 0; i < lines.length; i++) {
        const line = lines[i];
        if (line.trim().startsWith('```')) {
          inFence = !inFence;
          continue;
        }
        if (inFence) continue;

        for (const match of line.matchAll(mdLinkRe)) {
          const label = match[1];
          const rawTarget = match[2];
          if (/^(https?:|mailto:|data:)/i.test(rawTarget)) continue;

          if (rawTarget.startsWith('#')) {
            const anchor = decodeURIComponent(rawTarget.slice(1));
            totalInternalAnchorsChecked += 1;
            assert.ok(
              ownSlugs.has(anchor),
              `Broken internal anchor '#${anchor}' at ${relDocPath}:${i + 1} (${label})`
            );
          } else {
            const hashIdx = rawTarget.indexOf('#');
            const filePart = hashIdx >= 0 ? rawTarget.slice(0, hashIdx) : rawTarget;
            const hashPart = hashIdx >= 0 ? rawTarget.slice(hashIdx + 1) : '';
            const resolvedTarget = path.resolve(path.dirname(absDocPath), decodeURIComponent(filePart));
            totalLocalLinksChecked += 1;
            assert.ok(
              fs.existsSync(resolvedTarget),
              `Broken relative link '${rawTarget}' at ${relDocPath}:${i + 1} (${label})`
            );
            if (hashPart && fs.statSync(resolvedTarget).isFile() && resolvedTarget.endsWith('.md')) {
              const targetSlugs = getSlugsForFile(resolvedTarget);
              const decodedAnchor = decodeURIComponent(hashPart);
              assert.ok(
                targetSlugs.has(decodedAnchor),
                `Broken cross-file anchor '${rawTarget}' at ${relDocPath}:${i + 1} (${label})`
              );
            }
          }
        }
      }
    }

    return { totalInternalAnchorsChecked, totalLocalLinksChecked };
  };

  it('verifies P5-T52: README.md navigation anchors, test badge, and internal anchors / local links across key Markdown docs resolve cleanly', () => {
    const repoRoot = process.cwd();

    const keyMarkdownDocs = [
      'README.md',
      'PROJECT_CONTEXT.md',
      'TASKS.md',
      'SKILL.md',
      'CHANGELOG.md',
      'PRD.md',
      'docs/PROGRESS.md',
      'docs/MCP_API_REFERENCE.md',
      'docs/AGENT_GUIDE.md',
      'docs/ARCHITECTURE.md',
      'docs/DECISIONS.md',
      'docs/UNITS.md',
      'docs/FEA_ACCURACY.md',
      'docs/PHYSICS_FEA_ACCURACY.md',
      'docs/BENCH_BASELINE_RUST.md',
      'docs/CLAUDE_DESKTOP_SETUP.md',
      'docs/ANTIGRAVITY_SETUP.md',
    ];

    const allDocsToCheck = Array.from(
      new Set([
        ...keyMarkdownDocs,
        'docs/FACE_NAMING_DESIGN.md',
        'docs/MIGRATION_TS_TO_RUST.md',
        ...collectRepoMarkdownFiles(repoRoot, 'docs'),
        ...collectRepoMarkdownFiles(repoRoot, 'docs/adr'),
      ])
    );

    const { totalInternalAnchorsChecked, totalLocalLinksChecked } =
      assertMarkdownDocsLinksResolve(repoRoot, allDocsToCheck);

    assert.ok(
      totalInternalAnchorsChecked >= 60,
      `Expected at least 60 internal anchors across key docs, checked ${totalInternalAnchorsChecked}`
    );
    assert.ok(
      totalLocalLinksChecked >= 100,
      `Expected at least 100 local relative links across key docs, checked ${totalLocalLinksChecked}`
    );

    // Specific regression assertions for P5-T52:
    const readme = fs.readFileSync(path.resolve(repoRoot, 'README.md'), 'utf8');
    assert.ok(
      readme.includes('[Инструменты MCP](#-сводная-таблица-инструментов-mcp-45-tools)'),
      'README.md must link to the 45-tools MCP table anchor'
    );
    assert.ok(
      readme.includes(
        '[AI-Native Возможности](#-ai-native-cad-experience-новые-горизонты-для-ии-агентов)'
      ),
      'README.md must link to the full AI-Native CAD Experience heading anchor'
    );
    assert.ok(
      !readme.includes('#-сводная-таблица-инструментов-mcp-41-tools') &&
        !readme.includes('#-сводная-таблица-инструментов-mcp-43-tools'),
      'README.md must not retain legacy 41-tools or 43-tools anchors'
    );
    assert.ok(
      !readme.includes('(#-ai-native-cad-experience)'),
      'README.md must not retain legacy broken AI-Native anchor'
    );

    const badgeMatch = readme.match(
      /\[!\[Tests\]\(https:\/\/img\.shields\.io\/badge\/tests-Rust%20(\d+)%2F(\d+)%20%7C%20TS%20(\d+)%2F(\d+)-brightgreen\.svg\)\]\(TASKS\.md\)/
    );
    assert.ok(badgeMatch, 'README.md must contain a properly formatted Rust | TS Tests badge');
    const rustPassed = Number(badgeMatch[1]);
    const rustTotal = Number(badgeMatch[2]);
    const tsPassed = Number(badgeMatch[3]);
    const tsTotal = Number(badgeMatch[4]);
    assert.equal(rustPassed, rustTotal, 'README.md Rust test badge must show 100% passing count');
    assert.equal(tsPassed, tsTotal, 'README.md TS test badge must show 100% passing count');
    assert.ok(rustTotal >= 441, `README.md Rust test badge count must be updated (>= 441), got ${rustTotal}`);
    assert.ok(tsTotal >= 141, `README.md TS test badge count must be updated (>= 141), got ${tsTotal}`);
    assert.ok(
      !readme.includes('Rust%20348%2F348') && !readme.includes('TS%2053%2F53'),
      'README.md must not contain stale 348/348 or 53/53 test badge counters'
    );

    const projectContext = fs.readFileSync(path.resolve(repoRoot, 'PROJECT_CONTEXT.md'), 'utf8');
    assert.ok(
      !projectContext.includes('](agent_prompts/P1_kernel_migration.md)'),
      'PROJECT_CONTEXT.md must not contain broken link to missing agent_prompts/P1_kernel_migration.md'
    );
    assert.ok(
      projectContext.includes('[`docs/agent_tasks/P1-T4-report.md`](docs/agent_tasks/P1-T4-report.md)'),
      'PROJECT_CONTEXT.md section 5.7 must reference existing docs/agent_tasks/P1-T4-report.md'
    );
  });

  it('verifies P5-T53: handleImportStlFile preserves params.mesh and mcp_dispatcher forwards/backfills part.mesh for stl_import DAG operations', () => {
    // Non-cube STL block (0.12 x 0.08 x 0.06 m => volume = 5.76e-4 m³, clearly distinct from 0.05³ = 1.25e-4 m³ fallback cube)
    const rawBlock = createBoxMesh(0.12, 0.08, 0.06, 7850);
    const stlBuffer = exportMeshToStlBinary(rawBlock, 'p5_t53_block');
    const parsedBlock = parseStlBuffer(stlBuffer, 7850, 1.0);
    const baseVolume = parsedBlock.volume;
    const aluDensity = 2700;
    const aluRatio = aluDensity / 7850;
    assert.ok(Math.abs(baseVolume - 0.12 * 0.08 * 0.06) < 1e-6);

    // 1. buildUploadedStlPart (used by handleImportStlFile in src/App.tsx) saves parsedMesh in node_stl.params.mesh
    const uploadedPart = buildUploadedStlPart('custom_bracket.stl', parsedBlock);
    assert.equal(uploadedPart.id, 'custom_bracket');
    assert.equal(uploadedPart.dag.length, 1);
    assert.equal(uploadedPart.dag[0].type, 'stl_import');
    assert.equal(uploadedPart.dag[0].params.filename, 'custom_bracket.stl');
    assert.equal(uploadedPart.dag[0].params.triangles, parsedBlock.triangleCount);
    assert.equal(
      uploadedPart.dag[0].params.mesh,
      parsedBlock,
      'buildUploadedStlPart must persist parsedMesh inside node_stl.params.mesh'
    );

    // DAG inspector still formats params.mesh as compact summary without raw TypedArray dump
    const inspectorEntries = buildDagInspectorEntries(uploadedPart.dag[0].params);
    const meshEntry = inspectorEntries.find((e) => e.key === 'mesh');
    assert.ok(meshEntry && meshEntry.kind === 'mesh_summary');

    // Regression guard: handleImportStlFile (in useScenePresets hook) uses buildUploadedStlPart
    const scenePresetsHookSource = fs.readFileSync(
      path.resolve(process.cwd(), 'src/hooks/useScenePresets.ts'),
      'utf8'
    );
    assert.ok(
      /buildUploadedStlPart\(\s*file\.name,\s*parsedMesh/.test(
        scenePresetsHookSource
      ),
      'handleImportStlFile in src/hooks/useScenePresets.ts must construct uploaded STL parts via buildUploadedStlPart'
    );

    const makeState = (part: typeof uploadedPart): EngineStateSnapshot => ({
      parts: [part],
      selectedPartId: part.id,
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    });

    // 2. Uploaded STL: transform_part -> material change (onAssignMaterial & define_material) must NOT double-transform
    let stUploaded = executeMcpToolOnEngineState(
      makeState(uploadedPart),
      'transform_part',
      { part_id: uploadedPart.id, translation: [0.2, 0, 0] }
    ).nextState;
    const afterTransform = stUploaded.parts[0];
    assert.ok(Math.abs(afterTransform.mesh.boundingBox.min[0] - 0.14) < 1e-5);
    assert.ok(Math.abs(afterTransform.mesh.boundingBox.max[0] - 0.26) < 1e-5);

    // Simulate UI onAssignMaterial(partId, 'alu_6061')
    const afterAssignAlu = evaluateFeatureTree(
      afterTransform.dag,
      'standard',
      aluDensity,
      afterTransform.mesh
    );
    assert.ok(
      Math.abs(afterAssignAlu.boundingBox.min[0] - 0.14) < 1e-5 &&
        Math.abs(afterAssignAlu.boundingBox.max[0] - 0.26) < 1e-5,
      'onAssignMaterial on transformed uploaded STL must NOT double-transform'
    );
    assert.ok(
      Math.abs(afterAssignAlu.mass - afterTransform.mesh.mass * aluRatio) /
        Math.max(afterTransform.mesh.mass * aluRatio, 1e-12) <
        1e-9
    );

    // Also verify via MCP define_material(part_id)
    stUploaded = executeMcpToolOnEngineState(stUploaded, 'define_material', {
      name: 'p5t53_alu',
      density_kg_m3: aluDensity,
      youngs_modulus_gpa: 69,
      poissons_ratio: 0.33,
      yield_strength_mpa: 276,
      part_id: uploadedPart.id,
    }).nextState;
    assert.ok(Math.abs(stUploaded.parts[0].mesh.boundingBox.min[0] - 0.14) < 1e-5);
    assert.ok(Math.abs(stUploaded.parts[0].mesh.boundingBox.max[0] - 0.26) < 1e-5);

    // 3. Legacy / Live-Sync STL WITHOUT params.mesh: transform_part backfills node_stl.params.mesh before transforming
    const makeLegacyStlPart = (id: string) => ({
      id,
      name: `${id}.stl`,
      materialId: 'steel_1045',
      dag: [
        {
          id: 'node_stl',
          name: `Live Sync STL (${id}.stl)`,
          type: 'stl_import' as const,
          params: { filename: `${id}.stl`, triangles: parsedBlock.triangleCount },
          enabled: true,
        },
      ],
      mesh: parsedBlock,
      visible: true,
      position: [0, 0, 0] as [number, number, number],
      rotation: [0, 0, 0] as [number, number, number],
      scale: [1, 1, 1] as [number, number, number],
    });

    let stLegacyTransform = executeMcpToolOnEngineState(
      makeState(makeLegacyStlPart('legacy_tr')),
      'transform_part',
      { part_id: 'legacy_tr', translation: [0.15, 0, 0] }
    ).nextState;
    const legacyTrPart = stLegacyTransform.parts[0];
    assert.ok(
      legacyTrPart.dag[0].params.mesh &&
        legacyTrPart.dag[0].params.mesh.vertices.length === parsedBlock.vertices.length,
      'transform_part must backfill original pre-transform mesh into stl_import.params.mesh'
    );
    assert.ok(
      Math.abs(legacyTrPart.dag[0].params.mesh.boundingBox.min[0] - -0.06) < 1e-5,
      'Backfilled stl_import.params.mesh must hold untransformed original bounding box'
    );
    assert.ok(Math.abs(legacyTrPart.mesh.boundingBox.min[0] - 0.09) < 1e-5);

    // Subsequent material reassignment must NOT double-transform
    const legacyTrAlu = evaluateFeatureTree(
      legacyTrPart.dag,
      'standard',
      aluDensity,
      legacyTrPart.mesh
    );
    assert.ok(
      Math.abs(legacyTrAlu.boundingBox.min[0] - 0.09) < 1e-5 &&
        Math.abs(legacyTrAlu.boundingBox.max[0] - 0.21) < 1e-5,
      'Material reassignment after transform_part on legacy STL must NOT double-transform'
    );
    // Disabling transform restores original untransformed STL geometry
    const legacyTrReverted = evaluateFeatureTree(
      legacyTrPart.dag.map((n) => (n.type === 'transform' ? { ...n, enabled: false } : n)),
      'standard',
      aluDensity,
      legacyTrPart.mesh
    );
    assert.ok(Math.abs(legacyTrReverted.boundingBox.min[0] - -0.06) < 1e-5);
    assert.ok(Math.abs(legacyTrReverted.boundingBox.max[0] - 0.06) < 1e-5);

    // 4. Legacy / Live-Sync STL WITHOUT params.mesh: cut_hole -> modify_feature must preserve STL geometry (not reset to 50mm cube)
    const cutHoleRes = executeMcpToolOnEngineState(
      makeState(makeLegacyStlPart('legacy_hole')),
      'cut_hole',
      {
        part_id: 'legacy_hole',
        position: [0, 0, 0],
        normal: [0, 0, -1],
        radius: 0.015,
        through: true,
      }
    );
    const holeFeatureId = String(cutHoleRes.response.feature_id);
    const holedPart = cutHoleRes.nextState.parts[0];
    assert.ok(
      Math.abs(holedPart.mesh.boundingBox.max[0] - holedPart.mesh.boundingBox.min[0] - 0.12) < 1e-4,
      'cut_hole on STL without params.mesh must preserve 120mm X span instead of resetting to 50mm cube'
    );
    assert.ok(
      holedPart.mesh.volume > 4.0e-4 && holedPart.mesh.volume < baseVolume - 2e-5,
      `cut_hole volume (${holedPart.mesh.volume}) must reflect 120x80x60mm STL minus Ø30mm bore`
    );
    assert.ok(holedPart.mesh.eulerGenus >= 1, 'Through hole on STL must produce genus >= 1');
    assert.ok(
      holedPart.dag[0].params.mesh,
      'cut_hole must backfill base STL mesh into node_stl.params.mesh'
    );

    // modify_feature shrinks hole radius from 15mm -> 8mm: volume must increase and stay on the 120x80x60mm STL
    const modHoleRes = executeMcpToolOnEngineState(
      cutHoleRes.nextState,
      'modify_feature',
      {
        part_id: 'legacy_hole',
        feature_id: holeFeatureId,
        params: { radius: 0.008 },
      }
    );
    const modHoledPart = modHoleRes.nextState.parts[0];
    assert.ok(
      Math.abs(modHoledPart.mesh.boundingBox.max[0] - modHoledPart.mesh.boundingBox.min[0] - 0.12) < 1e-4,
      'modify_feature on STL hole must preserve 120mm X span'
    );
    assert.ok(
      modHoledPart.mesh.volume > holedPart.mesh.volume + 1e-5 &&
        modHoledPart.mesh.volume < baseVolume,
      'Shrinking hole radius via modify_feature must increase volume relative to original STL'
    );

    // 5. Legacy STL WITHOUT params.mesh: cut_helical_groove (metric_60) preserves STL geometry instead of 50mm fallback cube
    const grooveRes = executeMcpToolOnEngineState(
      makeState(makeLegacyStlPart('legacy_helix')),
      'cut_helical_groove',
      {
        part_id: 'legacy_helix',
        helix_radius: 0.01,
        groove_radius: 0.001,
        pitch: 0.002,
        height: 0.02,
        profile_type: 'metric_60',
      }
    );
    const groovedPart = grooveRes.nextState.parts[0];
    assert.ok(
      Math.abs(groovedPart.mesh.boundingBox.max[0] - groovedPart.mesh.boundingBox.min[0] - 0.12) < 1e-4 &&
        Math.abs(groovedPart.mesh.volume - baseVolume) < 1e-5,
      'cut_helical_groove on STL without params.mesh must forward part.mesh instead of resetting to 50mm cube'
    );

    // 6. Direct modify_feature on a multi-node STL DAG whose node_stl still lacks params.mesh
    const multiNodeNoMeshPart = {
      ...makeLegacyStlPart('legacy_direct_mod'),
      dag: [
        {
          id: 'node_stl',
          name: 'Legacy STL',
          type: 'stl_import' as const,
          params: { filename: 'legacy_direct_mod.stl', triangles: parsedBlock.triangleCount },
          enabled: true,
        },
        {
          id: 'hole_existing',
          name: 'Existing Hole',
          type: 'cut_hole' as const,
          params: {
            position: [0, 0, 0],
            normal: [0, 0, -1],
            radius: 0.012,
            depth: 0.12,
          },
          enabled: true,
        },
      ],
    };
    const directModRes = executeMcpToolOnEngineState(
      makeState(multiNodeNoMeshPart),
      'modify_feature',
      {
        part_id: 'legacy_direct_mod',
        feature_id: 'hole_existing',
        params: { radius: 0.01 },
      }
    );
    const directModPart = directModRes.nextState.parts[0];
    assert.ok(
      Math.abs(directModPart.mesh.boundingBox.max[0] - directModPart.mesh.boundingBox.min[0] - 0.12) < 1e-4 &&
        directModPart.mesh.volume > 4.5e-4,
      'modify_feature must forward part.mesh to evaluateFeatureTree so stl_import without params.mesh never resets to 50mm cube'
    );
  });

  it('verifies P5-T54: evaluateFeatureTree re-executes boolean_union, boolean_difference, and boolean_intersection via params.tool_mesh on material, quality, and modify_feature updates', () => {
    const steelDensity = 7850;
    const aluDensity = 2700;
    const tiDensity = 4430;
    const aluRatio = aluDensity / steelDensity;
    const tiRatio = tiDensity / steelDensity;

    // 0. Static acyclic dependency check: csg_bsp.ts must not import ./primitives
    const csgBspSrc = fs.readFileSync(
      path.resolve(process.cwd(), 'src/cad/csg_bsp.ts'),
      'utf-8'
    );
    assert.ok(
      !csgBspSrc.includes("from './primitives'") &&
        !csgBspSrc.includes('from "./primitives"'),
      'csg_bsp.ts must not circularly import ./primitives'
    );

    const makeEmptyState = (): EngineStateSnapshot => ({
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    });

    // 1. boolean_difference on parametric box: onAssignMaterial, define_material, tessellate_part, modify_feature
    let state = makeEmptyState();
    state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 'diff_base',
      primitive_type: 'box',
      params: { width: 0.1, height: 0.06, depth: 0.04 },
      material: 'steel_1045',
    }).nextState;
    state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 'diff_tool',
      primitive_type: 'box',
      params: { width: 0.03, height: 0.03, depth: 0.08 },
      material: 'steel_1045',
    }).nextState;
    state = executeMcpToolOnEngineState(state, 'boolean_difference', {
      target_part_id: 'diff_base',
      tool_part_id: 'diff_tool',
    }).nextState;

    const diffSteel = state.parts.find((p) => p.id === 'diff_base')!;
    const expectedDiffVol = 0.1 * 0.06 * 0.04 - 0.03 * 0.03 * 0.04; // 0.000204 m^3
    assert.ok(
      Math.abs(diffSteel.mesh.volume - expectedDiffVol) < 1e-6,
      `Initial boolean_difference volume mismatch: got ${diffSteel.mesh.volume}, expected ${expectedDiffVol}`
    );

    // 1a. Simulate UI onAssignMaterial (steel -> alu -> ti)
    const diffAluMesh = evaluateFeatureTree(
      diffSteel.dag,
      'standard',
      aluDensity,
      diffSteel.mesh
    );
    assert.ok(
      Math.abs(diffAluMesh.volume - expectedDiffVol) < 1e-6,
      'onAssignMaterial on boolean_difference part must preserve CSG volume instead of reverting to base box'
    );
    assert.ok(
      Math.abs(diffAluMesh.mass - expectedDiffVol * aluDensity) /
        (expectedDiffVol * aluDensity) <
        1e-5,
      'onAssignMaterial must recompute mass for new density'
    );
    for (let axis = 0; axis < 3; axis++) {
      assert.ok(
        Math.abs(diffAluMesh.inertiaTensor[axis] - diffSteel.mesh.inertiaTensor[axis] * aluRatio) /
          Math.max(diffSteel.mesh.inertiaTensor[axis] * aluRatio, 1e-12) <
          1e-5,
        `boolean_difference inertiaTensor[${axis}] must scale proportionally to density`
      );
    }

    // 1b. MCP define_material(part_id) -> tiDensity
    state = executeMcpToolOnEngineState(state, 'define_material', {
      name: 'p5t54_ti',
      density_kg_m3: tiDensity,
      youngs_modulus_gpa: 114,
      poissons_ratio: 0.34,
      yield_strength_mpa: 880,
      part_id: 'diff_base',
    }).nextState;
    const diffTi = state.parts.find((p) => p.id === 'diff_base')!;
    assert.ok(
      Math.abs(diffTi.mesh.volume - expectedDiffVol) < 1e-6,
      'define_material(part_id) must preserve boolean_difference volume'
    );
    assert.ok(
      Math.abs(diffTi.mesh.mass - diffSteel.mesh.mass * tiRatio) /
        Math.max(diffSteel.mesh.mass * tiRatio, 1e-12) <
        1e-5
    );

    // 1c. MCP modify_feature on base box (width: 0.10 -> 0.12) must re-apply boolean_difference
    state = executeMcpToolOnEngineState(state, 'modify_feature', {
      part_id: 'diff_base',
      feature_id: diffTi.dag[0].id,
      params: { width: 0.12 },
    }).nextState;
    const diffModified = state.parts.find((p) => p.id === 'diff_base')!;
    const expectedModifiedDiffVol = 0.12 * 0.06 * 0.04 - 0.03 * 0.03 * 0.04; // 0.000252 m^3
    assert.ok(
      Math.abs(diffModified.mesh.volume - expectedModifiedDiffVol) < 1e-6,
      `modify_feature must re-apply boolean_difference: got ${diffModified.mesh.volume}, expected ${expectedModifiedDiffVol}`
    );
    assert.ok(
      Math.abs(diffModified.mesh.mass - expectedModifiedDiffVol * tiDensity) /
        (expectedModifiedDiffVol * tiDensity) <
        1e-5
    );

    // 1d. Disabling boolean_difference restores unmodified base box
    const diffDisabledMesh = evaluateFeatureTree(
      diffModified.dag.map((n) =>
        n.type === 'boolean_difference' ? { ...n, enabled: false } : n
      ),
      'standard',
      tiDensity,
      diffModified.mesh
    );
    assert.ok(
      Math.abs(diffDisabledMesh.volume - 0.12 * 0.06 * 0.04) < 1e-6,
      'Disabling boolean_difference node must restore full base box volume'
    );

    // 2. tessellate_part (draft -> high) on cylinder + boolean_difference
    let cylState = makeEmptyState();
    cylState.quality = 'draft';
    cylState = executeMcpToolOnEngineState(cylState, 'add_feature_primitive', {
      part_id: 'cyl_base',
      primitive_type: 'cylinder',
      params: { radius: 0.03, height: 0.04 },
      material: 'steel_1045',
    }).nextState;
    cylState = executeMcpToolOnEngineState(cylState, 'add_feature_primitive', {
      part_id: 'cyl_cutter',
      primitive_type: 'box',
      params: { width: 0.02, height: 0.08, depth: 0.02 },
      material: 'steel_1045',
    }).nextState;
    cylState = executeMcpToolOnEngineState(cylState, 'boolean_difference', {
      target_part_id: 'cyl_base',
      tool_part_id: 'cyl_cutter',
    }).nextState;

    const cylDraft = cylState.parts.find((p) => p.id === 'cyl_base')!;
    const solidCylVol = Math.PI * 0.03 * 0.03 * 0.04;
    const expectedCylCutVol = solidCylVol - 0.02 * 0.02 * 0.04;
    assert.ok(Math.abs(cylDraft.mesh.volume - expectedCylCutVol) < 3e-6);

    cylState = executeMcpToolOnEngineState(cylState, 'tessellate_part', {
      part_id: 'cyl_base',
      quality: 'high',
    }).nextState;
    const cylHigh = cylState.parts.find((p) => p.id === 'cyl_base')!;
    assert.ok(
      cylHigh.mesh.triangleCount > cylDraft.mesh.triangleCount,
      'tessellate_part draft -> high must refine base cylinder mesh'
    );
    assert.ok(
      Math.abs(cylHigh.mesh.volume - expectedCylCutVol) < 2e-6 &&
        cylHigh.mesh.volume < solidCylVol - 1e-5,
      'tessellate_part must preserve boolean_difference cutout instead of reverting to solid cylinder'
    );
    assert.ok(
      Math.abs(cylHigh.mesh.mass - cylHigh.mesh.volume * steelDensity) < 1e-6
    );

    // 3. boolean_union and boolean_intersection across material reassignment & modify_feature
    const boxA = createBoxMesh(0.06, 0.04, 0.04, steelDensity);
    const shiftedTool = applyTransformToMesh(
      createBoxMesh(0.06, 0.04, 0.04, steelDensity),
      [0.03, 0, 0],
      [0, 0, 0],
      [1, 1, 1],
      steelDensity
    );
    const unionDag = [
      {
        id: 'u_base',
        name: 'Base Box',
        type: 'box' as const,
        params: { width: 0.06, height: 0.04, depth: 0.04 },
        enabled: true,
      },
      {
        id: 'u_csg',
        name: 'CSG UNION',
        type: 'boolean_union' as const,
        params: { tool_part_id: 'tool_shift', tool_mesh: shiftedTool },
        enabled: true,
      },
    ];
    const unionSteel = evaluateFeatureTree(unionDag, 'standard', steelDensity);
    const expectedUnionVol = 0.09 * 0.04 * 0.04; // 0.000144 m^3
    assert.ok(
      Math.abs(unionSteel.volume - expectedUnionVol) < 1e-6 &&
        unionSteel.volume > boxA.volume + 3e-5,
      `evaluateFeatureTree boolean_union volume mismatch: got ${unionSteel.volume}, expected ${expectedUnionVol}`
    );
    const unionAlu = evaluateFeatureTree(unionDag, 'standard', aluDensity, unionSteel);
    assert.ok(Math.abs(unionAlu.volume - expectedUnionVol) < 1e-6);
    assert.ok(
      Math.abs(unionAlu.mass - expectedUnionVol * aluDensity) /
        (expectedUnionVol * aluDensity) <
        1e-5
    );
    for (let axis = 0; axis < 3; axis++) {
      assert.ok(
        Math.abs(unionAlu.inertiaTensor[axis] - unionSteel.inertiaTensor[axis] * aluRatio) /
          Math.max(unionSteel.inertiaTensor[axis] * aluRatio, 1e-12) <
          1e-5
      );
    }

    const interDag = [
      {
        id: 'i_base',
        name: 'Base Box',
        type: 'box' as const,
        params: { width: 0.06, height: 0.04, depth: 0.04 },
        enabled: true,
      },
      {
        id: 'i_csg',
        name: 'CSG INTERSECTION',
        type: 'boolean_intersection' as const,
        params: { tool_part_id: 'tool_shift', tool_mesh: shiftedTool },
        enabled: true,
      },
    ];
    const interSteel = evaluateFeatureTree(interDag, 'standard', steelDensity);
    const expectedInterVol = 0.03 * 0.04 * 0.04; // 0.000048 m^3
    assert.ok(
      Math.abs(interSteel.volume - expectedInterVol) < 1e-6 &&
        interSteel.volume < boxA.volume - 3e-5,
      `evaluateFeatureTree boolean_intersection volume mismatch: got ${interSteel.volume}, expected ${expectedInterVol}`
    );
    const interAlu = evaluateFeatureTree(interDag, 'standard', aluDensity, interSteel);
    assert.ok(Math.abs(interAlu.volume - expectedInterVol) < 1e-6);
    assert.ok(
      Math.abs(interAlu.mass - expectedInterVol * aluDensity) /
        (expectedInterVol * aluDensity) <
        1e-5
    );
    for (let axis = 0; axis < 3; axis++) {
      assert.ok(
        Math.abs(interAlu.inertiaTensor[axis] - interSteel.inertiaTensor[axis] * aluRatio) /
          Math.max(interSteel.inertiaTensor[axis] * aluRatio, 1e-12) <
          1e-5
      );
    }

    // 4. stl_import + transform + boolean_difference (and stl_import + boolean_difference + transform)
    const stlBaseBox = createBoxMesh(0.08, 0.08, 0.04, steelDensity);
    const stlParsed = parseStlBuffer(
      exportMeshToStlBinary(stlBaseBox, 'p5_t54_stl'),
      steelDensity,
      1.0
    );
    const stlPart = buildUploadedStlPart('p5_t54_stl.stl', stlParsed, 'stl_combo');
    const shiftedCutTool = applyTransformToMesh(
      createBoxMesh(0.02, 0.02, 0.08, steelDensity),
      [0.05, 0, 0],
      [0, 0, 0],
      [1, 1, 1],
      steelDensity
    );
    const stlTrBoolDag = [
      ...stlPart.dag,
      {
        id: 'tr_shift',
        name: 'Shift +X 50mm',
        type: 'transform' as const,
        params: { translation: [0.05, 0, 0] },
        enabled: true,
      },
      {
        id: 'csg_cut',
        name: 'CSG DIFFERENCE',
        type: 'boolean_difference' as const,
        params: { tool_part_id: 'cut_tool', tool_mesh: shiftedCutTool },
        enabled: true,
      },
    ];
    const expectedStlCutVol = 0.08 * 0.08 * 0.04 - 0.02 * 0.02 * 0.04; // 0.00024 m^3
    const stlTrBoolSteel = evaluateFeatureTree(
      stlTrBoolDag,
      'standard',
      steelDensity,
      stlParsed
    );
    assert.ok(Math.abs(stlTrBoolSteel.boundingBox.min[0] - 0.01) < 1e-4);
    assert.ok(Math.abs(stlTrBoolSteel.boundingBox.max[0] - 0.09) < 1e-4);
    assert.ok(Math.abs(stlTrBoolSteel.volume - expectedStlCutVol) < 1e-6);

    // Re-evaluating with existingMesh = stlTrBoolSteel must NOT double-transform and must keep cutout
    const stlTrBoolAlu = evaluateFeatureTree(
      stlTrBoolDag,
      'standard',
      aluDensity,
      stlTrBoolSteel
    );
    assert.ok(Math.abs(stlTrBoolAlu.boundingBox.min[0] - 0.01) < 1e-4);
    assert.ok(Math.abs(stlTrBoolAlu.boundingBox.max[0] - 0.09) < 1e-4);
    assert.ok(Math.abs(stlTrBoolAlu.volume - expectedStlCutVol) < 1e-6);
    assert.ok(
      Math.abs(stlTrBoolAlu.mass - expectedStlCutVol * aluDensity) /
        (expectedStlCutVol * aluDensity) <
        1e-5
    );

    // 4b. Legacy stl_import WITHOUT params.mesh passed to MCP boolean_difference backfills params.mesh
    const legacyStlNoMesh = {
      id: 'legacy_stl_csg',
      name: 'Legacy STL',
      materialId: 'steel_1045',
      dag: [
        {
          id: 'node_stl',
          name: 'Legacy STL',
          type: 'stl_import' as const,
          params: { filename: 'legacy.stl', triangles: stlParsed.triangleCount },
          enabled: true,
        },
      ],
      mesh: stlParsed,
      visible: true,
      position: [0, 0, 0] as [number, number, number],
      rotation: [0, 0, 0] as [number, number, number],
      scale: [1, 1, 1] as [number, number, number],
    };
    const centeredCutTool = createBoxMesh(0.02, 0.02, 0.08, steelDensity);
    let legacyState: EngineStateSnapshot = {
      ...makeEmptyState(),
      parts: [
        legacyStlNoMesh,
        {
          id: 'legacy_cutter',
          name: 'Cutter',
          materialId: 'steel_1045',
          dag: [
            {
              id: 'cut_box',
              name: 'Cutter Box',
              type: 'box' as const,
              params: { width: 0.02, height: 0.02, depth: 0.08 },
              enabled: true,
            },
          ],
          mesh: centeredCutTool,
          visible: true,
          position: [0, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        },
      ],
      selectedPartId: 'legacy_stl_csg',
    };
    legacyState = executeMcpToolOnEngineState(legacyState, 'boolean_difference', {
      target_part_id: 'legacy_stl_csg',
      tool_part_id: 'legacy_cutter',
    }).nextState;
    const backfilledStlPart = legacyState.parts.find((p) => p.id === 'legacy_stl_csg')!;
    assert.ok(
      backfilledStlPart.dag[0].params.mesh &&
        backfilledStlPart.dag[0].params.mesh.vertices.length > 0,
      'boolean_difference on legacy stl_import without params.mesh must backfill base STL mesh'
    );
    const legacyDisabledBool = evaluateFeatureTree(
      backfilledStlPart.dag.map((n) =>
        n.type === 'boolean_difference' ? { ...n, enabled: false } : n
      ),
      'standard',
      steelDensity,
      backfilledStlPart.mesh
    );
    assert.ok(
      Math.abs(legacyDisabledBool.volume - stlParsed.volume) < 1e-6,
      'Disabling boolean_difference after backfill must recover full original STL volume'
    );

    // 4c. Live-Sync stl_import + boolean_difference WITHOUT binary buffers preserves existingMesh rescaled
    const liveSyncNoBuffersDag = [
      {
        id: 'live_stl',
        name: 'Live STL',
        type: 'stl_import' as const,
        params: { source: 'mcp_live_sync' },
        enabled: true,
      },
      {
        id: 'live_bool',
        name: 'Live CSG',
        type: 'boolean_difference' as const,
        params: { tool_part_id: 'remote_tool' },
        enabled: true,
      },
    ];
    const liveSyncAlu = evaluateFeatureTree(
      liveSyncNoBuffersDag,
      'standard',
      aluDensity,
      backfilledStlPart.mesh
    );
    assert.ok(Math.abs(liveSyncAlu.volume - backfilledStlPart.mesh.volume) < 1e-9);
    assert.ok(
      Math.abs(liveSyncAlu.mass - backfilledStlPart.mesh.volume * aluDensity) < 1e-9
    );

    // 5. Plain-array serialized tool_mesh (without normals) and missing tool_mesh safety
    const plainArrayToolMesh = {
      vertices: Array.from(centeredCutTool.vertices),
      indices: Array.from(centeredCutTool.indices),
    };
    const plainToolMeshResult = evaluateFeatureTree(
      [
        {
          id: 'b_plain',
          name: 'Base',
          type: 'box' as const,
          params: { width: 0.08, height: 0.08, depth: 0.04 },
          enabled: true,
        },
        {
          id: 'csg_plain',
          name: 'CSG Plain',
          type: 'boolean_difference' as const,
          params: { tool_mesh: plainArrayToolMesh },
          enabled: true,
        },
      ],
      'standard',
      aluDensity
    );
    assert.ok(
      Math.abs(plainToolMeshResult.volume - expectedStlCutVol) < 1e-6,
      'Plain-array serialized tool_mesh without normals must still execute CSG cleanly'
    );

    const missingToolResult = evaluateFeatureTree(
      [
        {
          id: 'b_miss',
          name: 'Base',
          type: 'box' as const,
          params: { width: 0.08, height: 0.08, depth: 0.04 },
          enabled: true,
        },
        {
          id: 'csg_miss',
          name: 'CSG Missing',
          type: 'boolean_difference' as const,
          params: { tool_part_id: 'deleted_tool' },
          enabled: true,
        },
      ],
      'standard',
      steelDensity
    );
    assert.ok(Math.abs(missingToolResult.volume - 0.08 * 0.08 * 0.04) < 1e-6);

    // 6. cut_hole before boolean_union flushes pendingHoles prior to CSG
    const holeThenUnion = evaluateFeatureTree(
      [
        {
          id: 'b_hu',
          name: 'Base Plate',
          type: 'box' as const,
          params: { width: 0.08, height: 0.04, depth: 0.04 },
          enabled: true,
        },
        {
          id: 'h_hu',
          name: 'Center Bore',
          type: 'cut_hole' as const,
          params: {
            position: [0, 0, 0],
            normal: [0, 0, -1],
            radius: 0.008,
            depth: 0.06,
          },
          enabled: true,
        },
        {
          id: 'u_hu',
          name: 'Side Boss',
          type: 'boolean_union' as const,
          params: {
            tool_mesh: applyTransformToMesh(
              createBoxMesh(0.04, 0.04, 0.04, steelDensity),
              [0.05, 0, 0],
              [0, 0, 0],
              [1, 1, 1],
              steelDensity
            ),
          },
          enabled: true,
        },
      ],
      'standard',
      steelDensity
    );
    assert.ok(
      holeThenUnion.boundingBox.max[0] > 0.065 &&
        holeThenUnion.volume > 0.08 * 0.04 * 0.04,
      'cut_hole followed by boolean_union must preserve both the flushed hole and unioned boss'
    );
  });

  it('verifies P5-T59: normalizeMaterialSpec supports hardening_modulus_gpa alias and define_material returns hardening_modulus_gpa and ultimate_strength_mpa in parity with Rust', () => {
    // 1. normalizeMaterialSpec parses hardening_modulus_gpa (GPa -> Pa)
    const fromGpa = normalizeMaterialSpec({
      id: 'p5_t59_norm_gpa',
      young_modulus_gpa: 210,
      poisson_ratio: 0.3,
      yield_strength_mpa: 450,
      density_kg_m3: 7850,
      ultimate_strength_mpa: 720,
      hardening_modulus_gpa: 3.25,
    });
    assert.equal(validateMaterialSpec(fromGpa).valid, true);
    assert.ok(Math.abs(fromGpa.hardeningModulusPa - 3.25e9) < 1e-3);
    assert.ok(Math.abs(fromGpa.ultimateStrengthPa - 720e6) < 1e-3);

    // 2. Explicit hardening_modulus_gpa = 0 overrides ductile default (0.01 * E)
    const zeroGpa = normalizeMaterialSpec({
      id: 'p5_t59_zero_gpa',
      young_modulus_gpa: 200,
      poisson_ratio: 0.3,
      yield_strength_mpa: 300,
      density_kg_m3: 7850,
      hardening_modulus_gpa: 0,
    });
    assert.equal(validateMaterialSpec(zeroGpa).valid, true);
    assert.equal(zeroGpa.hardeningModulusPa, 0);

    // 3. Precedence: hardeningModulusPa > hardening_modulus_pa > hardening_modulus_gpa
    const precPa = normalizeMaterialSpec({
      id: 'p5_t59_prec_pa',
      young_modulus_gpa: 200,
      poisson_ratio: 0.3,
      yield_strength_mpa: 300,
      density_kg_m3: 7850,
      hardening_modulus_pa: 1.5e9,
      hardening_modulus_gpa: 9.0,
    });
    assert.equal(precPa.hardeningModulusPa, 1.5e9);

    const precCamel = normalizeMaterialSpec({
      id: 'p5_t59_prec_camel',
      young_modulus_gpa: 200,
      poisson_ratio: 0.3,
      yield_strength_mpa: 300,
      density_kg_m3: 7850,
      hardeningModulusPa: 2.2e9,
      hardening_modulus_pa: 1.5e9,
      hardening_modulus_gpa: 9.0,
    });
    assert.equal(precCamel.hardeningModulusPa, 2.2e9);

    const nullPaFallback = normalizeMaterialSpec({
      id: 'p5_t59_null_pa_fallback',
      young_modulus_gpa: 200,
      poisson_ratio: 0.3,
      yield_strength_mpa: 300,
      density_kg_m3: 7850,
      hardening_modulus_pa: null,
      hardening_modulus_gpa: 2.5,
    });
    assert.ok(Math.abs(nullPaFallback.hardeningModulusPa - 2.5e9) < 1e-3);

    // 4. Negative or invalid non-numeric hardening_modulus_gpa is rejected
    for (const badGpa of [-0.25, Number.NaN, Number.POSITIVE_INFINITY, 'abc', '', '   ', true, false]) {
      const badSpec = normalizeMaterialSpec({
        id: 'p5_t59_bad_gpa',
        young_modulus_gpa: 200,
        poisson_ratio: 0.3,
        yield_strength_mpa: 300,
        density_kg_m3: 7850,
        hardening_modulus_gpa: badGpa,
      });
      const valRes = validateMaterialSpec(badSpec);
      assert.equal(valRes.valid, false, `Expected hardening_modulus_gpa=${JSON.stringify(badGpa)} to fail`);
      assert.throws(() => assertValidMaterialSpec(badSpec), /hardeningModulusPa/);
    }

    const makeBaseState = (): EngineStateSnapshot => ({
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    });

    // 5. TS define_material accepts hardening_modulus_gpa & ultimate_strength_mpa and returns both in response
    const resGpa = executeMcpToolOnEngineState(makeBaseState(), 'define_material', {
      id: 'p5_t59_custom_steel',
      name: 'P5-T59 Custom Steel',
      young_modulus_gpa: 210,
      poisson_ratio: 0.3,
      yield_strength_mpa: 650,
      density_kg_m3: 7850,
      ultimate_strength_mpa: 1020,
      hardening_modulus_gpa: 3.25,
    });
    assert.equal(resGpa.response.status, 'defined');
    assert.equal(resGpa.response.material_id, 'p5_t59_custom_steel');
    assert.ok(Math.abs(Number(resGpa.response.ultimate_strength_pa) - 1020e6) < 1e-3);
    assert.ok(Math.abs(Number(resGpa.response.ultimate_strength_mpa) - 1020) < 1e-9);
    assert.ok(Math.abs(Number(resGpa.response.hardening_modulus_pa) - 3.25e9) < 1e-3);
    assert.ok(Math.abs(Number(resGpa.response.hardening_modulus_gpa) - 3.25) < 1e-12);

    const stored = resGpa.nextState.materials.find((m) => m.id === 'p5_t59_custom_steel');
    assert.ok(stored, 'Expected custom material to be stored in state.materials');
    assert.ok(Math.abs(stored.hardeningModulusPa - 3.25e9) < 1e-3);
    assert.ok(Math.abs(stored.ultimateStrengthPa - 1020e6) < 1e-3);

    // 6. TS define_material with hardening_modulus_gpa = 0 overrides ductile default
    const resZero = executeMcpToolOnEngineState(makeBaseState(), 'define_material', {
      id: 'p5_t59_elastic_perfectly_plastic',
      young_modulus_gpa: 200,
      poisson_ratio: 0.3,
      yield_strength_mpa: 350,
      density_kg_m3: 7850,
      hardening_modulus_gpa: 0,
    });
    assert.equal(resZero.response.hardening_modulus_pa, 0);
    assert.equal(resZero.response.hardening_modulus_gpa, 0);
    const storedZero = resZero.nextState.materials.find((m) => m.id === 'p5_t59_elastic_perfectly_plastic');
    assert.equal(storedZero?.hardeningModulusPa, 0);

    // 7. Precedence in TS define_material: hardening_modulus_pa beats hardening_modulus_gpa
    const resPrec = executeMcpToolOnEngineState(makeBaseState(), 'define_material', {
      id: 'p5_t59_prec',
      young_modulus_gpa: 200,
      poisson_ratio: 0.3,
      yield_strength_mpa: 350,
      density_kg_m3: 7850,
      hardening_modulus_pa: 1.5e9,
      hardening_modulus_gpa: 9.0,
    });
    assert.ok(Math.abs(Number(resPrec.response.hardening_modulus_pa) - 1.5e9) < 1e-3);
    assert.ok(Math.abs(Number(resPrec.response.hardening_modulus_gpa) - 1.5) < 1e-12);

    // 8. TS define_material rejects negative or invalid hardening_modulus_gpa without mutating state
    for (const badVal of [-0.25, '', true, 'invalid']) {
      const state = makeBaseState();
      const beforeCount = state.materials.length;
      assert.throws(
        () =>
          executeMcpToolOnEngineState(state, 'define_material', {
            id: 'p5_t59_rejected',
            young_modulus_gpa: 200,
            poisson_ratio: 0.3,
            yield_strength_mpa: 350,
            density_kg_m3: 7850,
            hardening_modulus_gpa: badVal,
          }),
        /hardeningModulusPa/
      );
      assert.equal(state.materials.length, beforeCount);
    }
  });

  it('verifies P5-T66: ENGINEERING_WORKBENCHES[optimizer].subtitle interpolates RUST_MCP_TOOLS_COUNT and TS_MCP_TOOLS_COUNT without hardcoded counts', () => {
    const optimizerBench = ENGINEERING_WORKBENCHES.find((w) => w.id === 'optimizer');
    assert.ok(optimizerBench, 'Optimizer workbench metadata must exist');
    assert.ok(
      optimizerBench.subtitle.includes(`${RUST_MCP_TOOLS_COUNT} Rust / ${TS_MCP_TOOLS_COUNT} TS`),
      `Optimizer subtitle must include "${RUST_MCP_TOOLS_COUNT} Rust / ${TS_MCP_TOOLS_COUNT} TS", got "${optimizerBench.subtitle}"`
    );
    assert.ok(!optimizerBench.subtitle.includes('28'), 'Must not contain stale 28 count');
    assert.ok(!optimizerBench.subtitle.includes('41 Rust'), 'Must not contain stale 41 Rust count');
    assert.ok(!optimizerBench.subtitle.includes('31 TS'), 'Must not contain stale 31 TS count');

    const workbenchesSrc = fs.readFileSync(
      path.resolve(process.cwd(), 'src/cad/workbenches.ts'),
      'utf8'
    );
    assert.ok(
      workbenchesSrc.includes('RUST_MCP_TOOLS_COUNT') && workbenchesSrc.includes('TS_MCP_TOOLS_COUNT'),
      'src/cad/workbenches.ts must import and interpolate RUST_MCP_TOOLS_COUNT and TS_MCP_TOOLS_COUNT'
    );
    assert.ok(
      workbenchesSrc.includes('${RUST_MCP_TOOLS_COUNT} Rust / ${TS_MCP_TOOLS_COUNT} TS'),
      'src/cad/workbenches.ts must use dynamic template interpolation for MCP tool counts'
    );
  });

  it('verifies P5-T67: optimizeCadFeatureTree and optimize_feature_tree preserve Float32Array/Uint32Array buffers in params.mesh and params.tool_mesh', () => {
    // 1. stl_import with binary params.mesh + inverse transforms (R1_TRANSFORM_FUSION)
    const rawStlBox = createBoxMesh(0.12, 0.08, 0.04, 7850);
    const stlBuffer = exportMeshToStlBinary(rawStlBox, 'p5_t67_stl');
    const stlMesh = parseStlBuffer(stlBuffer, 7850, 1.0);
    assert.ok(stlMesh.vertices instanceof Float32Array);
    assert.ok(stlMesh.normals instanceof Float32Array);
    assert.ok(stlMesh.indices instanceof Uint32Array);

    const stlDag = [
      {
        id: 'stl_root',
        name: 'Imported Bracket STL',
        type: 'stl_import' as const,
        params: { file_path: '/output/p5_t67_stl.stl', mesh: stlMesh },
        enabled: true,
      },
      {
        id: 'tr_pos',
        name: 'Shift +20mm X',
        type: 'transform' as const,
        params: { translation: [0.02, 0, 0], rotation_deg: [0, 0, 0], scale: [1, 1, 1] },
        enabled: true,
      },
      {
        id: 'tr_neg',
        name: 'Shift -20mm X',
        type: 'transform' as const,
        params: { translation: [-0.02, 0, 0], rotation_deg: [0, 0, 0], scale: [1, 1, 1] },
        enabled: true,
      },
    ];

    const stlReport = optimizeCadFeatureTree(
      'p5_t67_stl_part',
      'STL Opt Part',
      stlDag,
      'standard',
      7850
    );
    assert.ok(
      stlReport.bestPlan.appliedRules.some((r) => r.ruleId === 'R1_TRANSFORM_FUSION'),
      'R1 must fuse inverse transforms on stl_import DAG'
    );
    assert.equal(stlReport.bestPlan.dag.length, 1);
    assert.equal(stlReport.invariantCheck.equivalenceVerified, true);
    assert.equal(stlReport.invariantCheck.watertightAfter, true);
    assert.ok(stlReport.invariantCheck.volumeDeltaPct < 0.01);

    for (const plan of stlReport.candidatePlans) {
      const stlNode = plan.dag.find((n) => n.type === 'stl_import');
      assert.ok(stlNode, `Plan ${plan.planId} must retain stl_import node`);
      assert.ok(
        stlNode.params.mesh.vertices instanceof Float32Array,
        `Plan ${plan.planId} params.mesh.vertices must remain Float32Array`
      );
      assert.ok(
        stlNode.params.mesh.normals instanceof Float32Array,
        `Plan ${plan.planId} params.mesh.normals must remain Float32Array`
      );
      assert.ok(
        stlNode.params.mesh.indices instanceof Uint32Array,
        `Plan ${plan.planId} params.mesh.indices must remain Uint32Array`
      );
      assert.equal(stlNode.params.mesh.vertices, stlMesh.vertices);
    }

    const reEvaluatedStl = evaluateFeatureTree(stlReport.bestPlan.dag, 'standard', 7850);
    assert.ok(
      Math.abs(reEvaluatedStl.volume - stlMesh.volume) < 1e-7,
      `Expected preserved STL volume ${stlMesh.volume}, got ${reEvaluatedStl.volume}`
    );
    assert.equal(reEvaluatedStl.triangleCount, stlMesh.triangleCount);

    // 2. boolean_difference and boolean_union with binary params.tool_mesh + transforms
    const cutterMesh = createBoxMesh(0.03, 0.03, 0.08, 7850);
    assert.ok(cutterMesh.vertices instanceof Float32Array);
    assert.ok(cutterMesh.indices instanceof Uint32Array);

    const expectedDiffVol = 0.1 * 0.06 * 0.04 - 0.03 * 0.03 * 0.04; // 0.000204 m^3
    const boolDiffDag = [
      {
        id: 'base_box',
        name: 'Base Box',
        type: 'box' as const,
        params: { width: 0.1, height: 0.06, depth: 0.04 },
        enabled: true,
      },
      {
        id: 'csg_diff',
        name: 'Cut Slot',
        type: 'boolean_difference' as const,
        params: { tool_part_id: 'cutter', tool_mesh: cutterMesh },
        enabled: true,
      },
      {
        id: 'tr_a',
        name: 'Shift +15mm Y',
        type: 'transform' as const,
        params: { translation: [0, 0.015, 0], rotation_deg: [0, 0, 0], scale: [1, 1, 1] },
        enabled: true,
      },
      {
        id: 'tr_b',
        name: 'Shift +5mm Y',
        type: 'transform' as const,
        params: { translation: [0, 0.005, 0], rotation_deg: [0, 0, 0], scale: [1, 1, 1] },
        enabled: true,
      },
    ];

    const boolReport = optimizeCadFeatureTree(
      'p5_t67_bool_part',
      'Bool Opt Part',
      boolDiffDag,
      'standard',
      7850
    );
    assert.ok(
      boolReport.bestPlan.appliedRules.some((r) => r.ruleId === 'R1_TRANSFORM_FUSION'),
      'R1 must fuse transforms in boolean_difference DAG'
    );
    assert.equal(boolReport.invariantCheck.volumeDeltaPct, 0);
    assert.equal(
      boolReport.invariantCheck.genusAfter,
      boolReport.invariantCheck.genusBefore
    );
    assert.equal(
      boolReport.invariantCheck.watertightAfter,
      boolReport.invariantCheck.watertightBefore
    );
    assert.equal(boolReport.invariantCheck.equivalenceVerified, true);
    assert.ok(
      Math.abs(boolReport.invariantCheck.volumeBeforeM3 - expectedDiffVol) < 1e-6
    );
    assert.ok(
      Math.abs(boolReport.invariantCheck.volumeAfterM3 - expectedDiffVol) < 1e-6
    );

    for (const plan of boolReport.candidatePlans) {
      const boolNode = plan.dag.find((n) => n.type === 'boolean_difference');
      assert.ok(boolNode, `Plan ${plan.planId} must retain boolean_difference node`);
      assert.ok(
        boolNode.params.tool_mesh.vertices instanceof Float32Array,
        `Plan ${plan.planId} params.tool_mesh.vertices must remain Float32Array`
      );
      assert.ok(
        boolNode.params.tool_mesh.normals instanceof Float32Array,
        `Plan ${plan.planId} params.tool_mesh.normals must remain Float32Array`
      );
      assert.ok(
        boolNode.params.tool_mesh.indices instanceof Uint32Array,
        `Plan ${plan.planId} params.tool_mesh.indices must remain Uint32Array`
      );
      assert.equal(boolNode.params.tool_mesh.vertices, cutterMesh.vertices);
    }

    // Mutating plain transform array in optimized plan must not mutate originalDag
    const fusedTr = boolReport.bestPlan.dag.find((n) => n.type === 'transform');
    if (!fusedTr) {
      throw new Error('Expected fused transform node in bestPlan.dag');
    }
    fusedTr.params.translation[1] = 123.456;
    assert.equal(boolDiffDag[2].params.translation?.[1], 0.015);
    assert.equal(boolDiffDag[3].params.translation?.[1], 0.005);

    // 3. End-to-end MCP optimize_feature_tree (apply: true) preserves TypedArrays in part.dag
    let mcpState: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };
    mcpState = executeMcpToolOnEngineState(mcpState, 'add_feature_primitive', {
      part_id: 'opt_bool_part',
      primitive_type: 'box',
      params: { width: 0.1, height: 0.06, depth: 0.04 },
      material: 'steel_1045',
    }).nextState;
    mcpState = executeMcpToolOnEngineState(mcpState, 'add_feature_primitive', {
      part_id: 'opt_bool_tool',
      primitive_type: 'box',
      params: { width: 0.03, height: 0.03, depth: 0.08 },
      material: 'steel_1045',
    }).nextState;
    mcpState = executeMcpToolOnEngineState(mcpState, 'boolean_difference', {
      target_part_id: 'opt_bool_part',
      tool_part_id: 'opt_bool_tool',
    }).nextState;
    mcpState = executeMcpToolOnEngineState(mcpState, 'transform_part', {
      part_id: 'opt_bool_part',
      translation: [10, 0, 0],
    }).nextState;
    mcpState = executeMcpToolOnEngineState(mcpState, 'transform_part', {
      part_id: 'opt_bool_part',
      translation: [-10, 0, 0],
    }).nextState;

    const optMcpRes = executeMcpToolOnEngineState(mcpState, 'optimize_feature_tree', {
      part_id: 'opt_bool_part',
      apply: true,
    });
    assert.equal(optMcpRes.response.status, 'optimized_and_applied');
    assert.equal(optMcpRes.response.invariants.volumeDeltaPct, 0);
    const optimizedPart = optMcpRes.nextState.parts.find(
      (p) => p.id === 'opt_bool_part'
    )!;
    assert.ok(Math.abs(optimizedPart.mesh.volume - expectedDiffVol) < 1e-6);
    const optBoolNode = optimizedPart.dag.find((n) => n.type === 'boolean_difference')!;
    assert.ok(optBoolNode.params.tool_mesh.vertices instanceof Float32Array);
    assert.ok(optBoolNode.params.tool_mesh.normals instanceof Float32Array);
    assert.ok(optBoolNode.params.tool_mesh.indices instanceof Uint32Array);
  });

  it('verifies P5-T70: stepKinematicsAssembly respects joint.axis and joint.axisB for gear joints across X/Y/Z and orthogonal bevel pairs', () => {
    const steelDensity = 7850;
    const approx = (actual: number, expected: number, msg: string) => {
      assert.ok(
        Math.abs(actual - expected) < 1e-9,
        `${msg}: expected ${expected}, got ${actual}`
      );
    };
    const approxVec3 = (
      actual: [number, number, number],
      expected: [number, number, number],
      msg: string
    ) => {
      approx(actual[0], expected[0], `${msg}[0]`);
      approx(actual[1], expected[1], `${msg}[1]`);
      approx(actual[2], expected[2], `${msg}[2]`);
      for (let i = 0; i < 3; i++) {
        assert.ok(!Object.is(actual[i], -0), `${msg}[${i}] must not be -0`);
      }
    };

    // 1. Standard Z-axis cylindrical spur gears preserve phase offset pi / z2 and -ratio
    const zSpurA = {
      id: 'p70_z_a',
      name: 'Z Pinion',
      materialId: 'steel_1045',
      dag: [
        {
          id: 'g_a',
          name: 'Spur A',
          type: 'spur_gear' as const,
          params: { teeth: 20 },
          enabled: true,
        },
      ],
      mesh: createSpurGearMesh(20, 2.0),
      visible: true,
      position: [0, 0, 0] as [number, number, number],
      rotation: [0, 0, 0] as [number, number, number],
      scale: [1, 1, 1] as [number, number, number],
    };
    const zSpurB = {
      ...zSpurA,
      id: 'p70_z_b',
      name: 'Z Wheel',
      dag: [
        {
          id: 'g_b',
          name: 'Spur B',
          type: 'spur_gear' as const,
          params: { teeth: 40 },
          enabled: true,
        },
      ],
      mesh: createSpurGearMesh(40, 2.0),
      position: [0.06, 0, 0] as [number, number, number],
    };
    const zDriveJoint = {
      id: 'j_p70_z_drive',
      name: 'Z Drive',
      type: 'revolute' as const,
      partA: 'ground',
      partB: 'p70_z_a',
      anchor: [0, 0, 0] as [number, number, number],
      axis: [0, 0, 1] as [number, number, number],
      motorSpeedRpm: 4.0, // rad/s
      motorTorqueNm: 20,
      motorEnabled: true,
      currentAngleRad: 0,
    };
    const zGearJoint = {
      id: 'j_p70_z_gear',
      name: 'Z Spur Mesh',
      type: 'gear' as const,
      partA: 'p70_z_a',
      partB: 'p70_z_b',
      anchor: [0.02, 0, 0] as [number, number, number],
      axis: [0, 0, 1] as [number, number, number],
      motorSpeedRpm: 0,
      motorTorqueNm: 0,
      motorEnabled: false,
      currentAngleRad: 0,
      gearRatio: 0.5,
    };
    const stepZ = stepKinematicsAssembly([zSpurA, zSpurB], [zDriveJoint, zGearJoint], 0.5);
    const zBOut = stepZ.updatedParts.find((p) => p.id === 'p70_z_b')!;
    approxVec3(zBOut.rotation, [0, 0, -2.0 * 0.5 + Math.PI / 40], 'Z cylindrical spur rotation');
    approxVec3(stepZ.angularVelocities['p70_z_b'], [0, 0, -2.0], 'Z cylindrical spur omega');

    // 2. Parallel Y-axis cylindrical spur gears use Y component and preserve phase offset pi / z2
    const ySpurA = {
      ...zSpurA,
      id: 'p70_y_a',
      dag: [
        {
          id: 'g_ya',
          name: 'Spur YA',
          type: 'spur_gear' as const,
          params: { teeth: 16 },
          enabled: true,
        },
      ],
    };
    const ySpurB = {
      ...zSpurB,
      id: 'p70_y_b',
      dag: [
        {
          id: 'g_yb',
          name: 'Spur YB',
          type: 'spur_gear' as const,
          params: { teeth: 32 },
          enabled: true,
        },
      ],
    };
    const yDriveJoint = {
      ...zDriveJoint,
      id: 'j_p70_y_drive',
      partB: 'p70_y_a',
      axis: [0, 1, 0] as [number, number, number],
      motorSpeedRpm: 6.0,
    };
    const yGearJoint = {
      ...zGearJoint,
      id: 'j_p70_y_gear',
      partA: 'p70_y_a',
      partB: 'p70_y_b',
      axis: [0, 1, 0] as [number, number, number],
      axisB: [0, 1, 0] as [number, number, number],
      gearRatio: undefined, // derive 16 / 32 = 0.5
    };
    const stepY = stepKinematicsAssembly([ySpurA, ySpurB], [yDriveJoint, yGearJoint], 0.25);
    const yBOut = stepY.updatedParts.find((p) => p.id === 'p70_y_b')!;
    approxVec3(yBOut.rotation, [0, -1.5 * 0.5 + Math.PI / 32, 0], 'Y cylindrical spur rotation');
    approxVec3(stepY.angularVelocities['p70_y_b'], [0, -3.0, 0], 'Y cylindrical spur omega');

    // 3. Orthogonal bevel gear pair (axis = [0, 0, 1], axisB = [1, 0, 0]) rotates around X without spur phase offset
    const bevelA = {
      id: 'p70_bevel_a',
      name: 'Bevel Pinion',
      materialId: 'steel_1045',
      dag: [
        {
          id: 'c_a',
          name: 'Cyl A',
          type: 'cylinder' as const,
          params: { radius: 0.02, height: 0.02 },
          enabled: true,
        },
      ],
      mesh: createCylinderMesh(0.02, 0.02, 'standard', steelDensity),
      visible: true,
      position: [0, 0, 0] as [number, number, number],
      rotation: [0, 0, 0] as [number, number, number],
      scale: [1, 1, 1] as [number, number, number],
    };
    const bevelB = {
      ...bevelA,
      id: 'p70_bevel_b',
      name: 'Bevel Crown',
      position: [0.04, 0, 0] as [number, number, number],
      rotation: [0, Math.PI / 6, 0] as [number, number, number], // static alignment on orthogonal axis must be preserved
    };
    const bevelDrive = {
      ...zDriveJoint,
      id: 'j_p70_bevel_drive',
      partB: 'p70_bevel_a',
      axis: [0, 0, 1] as [number, number, number],
      motorSpeedRpm: 10.0,
    };
    const bevelGear = {
      ...zGearJoint,
      id: 'j_p70_bevel_gear',
      partA: 'p70_bevel_a',
      partB: 'p70_bevel_b',
      axis: [0, 0, 1] as [number, number, number],
      axisB: [1, 0, 0] as [number, number, number],
      gearRatio: 0.5,
    };
    const stepBevel = stepKinematicsAssembly([bevelA, bevelB], [bevelDrive, bevelGear], 0.2);
    const bevelBOut = stepBevel.updatedParts.find((p) => p.id === 'p70_bevel_b')!;
    approxVec3(bevelBOut.rotation, [-1.0, Math.PI / 6, 0], 'Orthogonal bevel rotation');
    approxVec3(stepBevel.angularVelocities['p70_bevel_b'], [-5.0, 0, 0], 'Orthogonal bevel omega');

    // 4. Negative axis signs: axis = [0, -1, 0] driving axisB = [0, -1, 0] vs [0, 1, 0]
    const negDrive = {
      ...zDriveJoint,
      id: 'j_p70_neg_drive',
      partB: 'p70_bevel_a',
      axis: [0, -1, 0] as [number, number, number],
      motorSpeedRpm: 6.0,
    };
    const negGearSame = {
      ...zGearJoint,
      id: 'j_p70_neg_same',
      partA: 'p70_bevel_a',
      partB: 'p70_bevel_b',
      axis: [0, -1, 0] as [number, number, number],
      axisB: [0, -1, 0] as [number, number, number],
      gearRatio: 0.5,
    };
    const bevelBReset = { ...bevelB, rotation: [0, 0, 0] as [number, number, number] };
    const stepNegSame = stepKinematicsAssembly([bevelA, bevelBReset], [negDrive, negGearSame], 0.1);
    const negSameOut = stepNegSame.updatedParts.find((p) => p.id === 'p70_bevel_b')!;
    approxVec3(negSameOut.rotation, [0, 0.3, 0], 'Anti-parallel/neg-Y same-axis rotation');
    approxVec3(stepNegSame.angularVelocities['p70_bevel_b'], [0, 3.0, 0], 'Neg-Y same-axis omega');

    const negGearOpp = {
      ...negGearSame,
      id: 'j_p70_neg_opp',
      axisB: [0, 1, 0] as [number, number, number],
    };
    const stepNegOpp = stepKinematicsAssembly([bevelA, bevelBReset], [negDrive, negGearOpp], 0.1);
    const negOppOut = stepNegOpp.updatedParts.find((p) => p.id === 'p70_bevel_b')!;
    approxVec3(negOppOut.rotation, [0, -0.3, 0], 'Neg-Y vs Pos-Y rotation');
    approxVec3(stepNegOpp.angularVelocities['p70_bevel_b'], [0, -3.0, 0], 'Neg-Y vs Pos-Y omega');

    // 5. Arbitrary non-principal axisB = [0.6, 0.8, 0] & zero-velocity dt=0 has no -0
    const arbGear = {
      ...bevelGear,
      id: 'j_p70_arb',
      axis: [0, 0, 1] as [number, number, number],
      axisB: [0.6, 0.8, 0] as [number, number, number],
      gearRatio: 0.5,
    };
    const stepArb = stepKinematicsAssembly([bevelA, bevelBReset], [bevelDrive, arbGear], 0.1);
    approxVec3(stepArb.angularVelocities['p70_bevel_b'], [-3.0, -4.0, 0], 'Non-principal axisB omega');

    const stoppedDrive = { ...bevelDrive, motorEnabled: false };
    const stepStopped = stepKinematicsAssembly([bevelA, bevelBReset], [stoppedDrive, bevelGear], 0);
    approxVec3(stepStopped.angularVelocities['p70_bevel_b'], [0, 0, 0], 'Stopped gear omega (no -0)');

    // 6. End-to-end MCP create_joint (axis_a=[0,0,1], axis_b=[1,0,0]) + run_physics_simulation
    let mcpState: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };
    mcpState = executeMcpToolOnEngineState(mcpState, 'add_feature_primitive', {
      part_id: 'bevel_driver_p70',
      primitive_type: 'cylinder',
      params: { radius: 0.02, height: 0.02 },
    }).nextState;
    mcpState = executeMcpToolOnEngineState(mcpState, 'add_feature_primitive', {
      part_id: 'bevel_driven_p70',
      primitive_type: 'cylinder',
      params: { radius: 0.04, height: 0.02 },
    }).nextState;
    mcpState = executeMcpToolOnEngineState(mcpState, 'create_joint', {
      joint_id: 'j_bevel_drv_p70',
      joint_type: 'revolute',
      part_a: 'ground',
      part_b: 'bevel_driver_p70',
      axis: [0, 0, 1],
    }).nextState;
    mcpState = executeMcpToolOnEngineState(mcpState, 'set_joint_motor', {
      joint_id: 'j_bevel_drv_p70',
      target_velocity: 4.0,
      max_torque: 50,
    }).nextState;
    mcpState = executeMcpToolOnEngineState(mcpState, 'create_joint', {
      joint_id: 'j_bevel_mesh_p70',
      joint_type: 'gear',
      part_a: 'bevel_driver_p70',
      part_b: 'bevel_driven_p70',
      axis_a: [0, 0, 1],
      axis_b: [1, 0, 0],
      teeth_a: 20,
      teeth_b: 40,
    }).nextState;
    const simRes = executeMcpToolOnEngineState(mcpState, 'run_physics_simulation', {
      duration_seconds: 0.5,
      dt: 0.05,
    });
    const lastFrame = simRes.nextState.physicsFrames[simRes.nextState.physicsFrames.length - 1];
    approxVec3(
      lastFrame.partTransforms['bevel_driver_p70'].rotation,
      [0, 0, 2.0],
      'MCP bevel driver rotation'
    );
    approxVec3(
      lastFrame.partTransforms['bevel_driven_p70'].rotation,
      [-1.0, 0, 0],
      'MCP bevel driven rotation'
    );
    approxVec3(
      lastFrame.partTransforms['bevel_driven_p70'].angularVelocity,
      [-2.0, 0, 0],
      'MCP bevel driven angularVelocity'
    );
  });

  it('verifies P5-T73: prismatic joint.limits clamp displacement, zero linearVelocities at stops and [c, c], preserve reverse velocity, and handle non-finite limits', () => {
    let state: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 'slider_p5_t73',
      primitive_type: 'box',
      params: { width: 0.08, height: 0.04, depth: 0.04 },
    }).nextState;

    // 1. MCP create_joint (limits: [-100, 200] mm -> [-0.1, 0.2] m) + run_physics_simulation
    state = executeMcpToolOnEngineState(state, 'create_joint', {
      joint_id: 'j_slider_p5_t73',
      joint_type: 'prismatic',
      part_a: 'ground',
      part_b: 'slider_p5_t73',
      axis: [1, 0, 0],
      limits: [-100, 200],
    }).nextState;

    state = executeMcpToolOnEngineState(state, 'set_joint_motor', {
      joint_id: 'j_slider_p5_t73',
      target_velocity: 1.0, // 1.0 m/s -> hits +0.2 m well before 1.0 s
      max_force: 100.0,
    }).nextState;

    state = executeMcpToolOnEngineState(state, 'run_physics_simulation', {
      duration_seconds: 1.0,
      dt: 0.02,
    }).nextState;

    const sliderAfterPos = state.parts.find((p) => p.id === 'slider_p5_t73')!;
    assert.ok(
      Math.abs(state.joints[0].currentAngleRad - 0.2) < 1e-9,
      `Expected prismatic joint displacement to clamp at +0.2 m, got ${state.joints[0].currentAngleRad}`
    );
    assert.ok(
      Math.abs(sliderAfterPos.position[0] - 0.2) < 1e-9,
      `Expected part position[0] to clamp at +0.2 m, got ${sliderAfterPos.position[0]}`
    );
    const lastFrame = state.physicsFrames[state.physicsFrames.length - 1];
    assert.deepEqual(lastFrame.partTransforms['slider_p5_t73'].linearVelocity, [0, 0, 0]);
    for (const c of lastFrame.partTransforms['slider_p5_t73'].linearVelocity!) {
      assert.ok(!Object.is(c, -0), 'Expected no -0 in zeroed linearVelocity at maxL');
    }

    const mechReport = executeMcpToolOnEngineState(state, 'analyze_mechanism', {}).response;
    assert.equal(mechReport.joints_at_limits.length, 1);
    assert.equal(mechReport.joints_at_limits[0].boundary, 'max');
    assert.equal(mechReport.joints_at_limits[0].motor_blocked, true);

    // 2. Reversing away from maxL keeps non-zero velocity at dt=0 and mid-stroke, then zeroes at minL (-0.1 m)
    state = executeMcpToolOnEngineState(state, 'set_joint_motor', {
      joint_id: 'j_slider_p5_t73',
      target_velocity: -1.0,
      max_force: 100.0,
    }).nextState;

    const stepAwayDt0 = stepKinematicsAssembly(state.parts, state.joints, 0);
    assert.deepEqual(stepAwayDt0.linearVelocities['slider_p5_t73'], [-1.0, 0, 0]);
    for (const c of stepAwayDt0.linearVelocities['slider_p5_t73']) {
      assert.ok(!Object.is(c, -0), 'Expected no -0 in reverse linearVelocity at dt=0');
    }

    const stepMid = stepKinematicsAssembly(state.parts, state.joints, 0.1);
    assert.ok(
      Math.abs(stepMid.updatedJoints[0].currentAngleRad - 0.1) < 1e-9,
      `Expected intermediate reverse displacement 0.1 m, got ${stepMid.updatedJoints[0].currentAngleRad}`
    );
    assert.deepEqual(stepMid.linearVelocities['slider_p5_t73'], [-1.0, 0, 0]);

    const stepMinClamp = stepKinematicsAssembly(stepMid.updatedParts, stepMid.updatedJoints, 1.0);
    const sliderAfterNeg = stepMinClamp.updatedParts.find((p) => p.id === 'slider_p5_t73')!;
    assert.ok(
      Math.abs(stepMinClamp.updatedJoints[0].currentAngleRad - -0.1) < 1e-9,
      `Expected prismatic joint displacement to clamp at -0.1 m, got ${stepMinClamp.updatedJoints[0].currentAngleRad}`
    );
    assert.ok(
      Math.abs(sliderAfterNeg.position[0] - -0.1) < 1e-9,
      `Expected part position[0] to clamp at -0.1 m, got ${sliderAfterNeg.position[0]}`
    );
    assert.deepEqual(stepMinClamp.linearVelocities['slider_p5_t73'], [0, 0, 0]);
    for (const c of stepMinClamp.linearVelocities['slider_p5_t73']) {
      assert.ok(!Object.is(c, -0), 'Expected no -0 in zeroed linearVelocity at minL');
    }

    // 3. Reversed tuple limits [max, min] + negative Y axis [0, -2, 0] (verifies no -0 in linearVelocities)
    const ySliderPart = {
      ...sliderAfterPos,
      id: 'slider_y_neg_p5_t73',
      position: [0, 0, 0] as [number, number, number],
    };
    const ySliderJoint = {
      id: 'j_slider_y_neg_p5_t73',
      name: 'Y Slider',
      type: 'prismatic' as const,
      partA: 'ground',
      partB: 'slider_y_neg_p5_t73',
      anchor: [0, 0, 0] as [number, number, number],
      axis: [0, -2, 0] as [number, number, number],
      limits: [0.3, -0.15] as [number, number],
      motorSpeedRpm: 0,
      motorLinearSpeedMs: 1.5,
      motorTorqueNm: 50,
      motorEnabled: true,
      currentAngleRad: 0,
    };
    const stepY = stepKinematicsAssembly([ySliderPart], [ySliderJoint], 1.0);
    assert.ok(Math.abs(stepY.updatedJoints[0].currentAngleRad - 0.3) < 1e-9);
    assert.ok(Math.abs(stepY.updatedParts[0].position[1] - -0.3) < 1e-9);
    assert.deepEqual(stepY.linearVelocities['slider_y_neg_p5_t73'], [0, 0, 0]);
    for (const c of stepY.linearVelocities['slider_y_neg_p5_t73']) {
      assert.ok(!Object.is(c, -0), 'Expected no -0 on negative Y prismatic stop');
    }

    // 4. Zero-range prismatic limits [0, 0] and [c, c] stay locked with zero linearVelocities at dt=0 and dt>0
    const lockedZeroJoint = {
      ...ySliderJoint,
      id: 'j_locked_prism_0',
      axis: [-1, 0, 0] as [number, number, number],
      limits: [0, 0] as [number, number],
      motorLinearSpeedMs: 0.8,
      currentAngleRad: 0,
    };
    const stepLockedDt0 = stepKinematicsAssembly([ySliderPart], [lockedZeroJoint], 0);
    assert.equal(stepLockedDt0.updatedJoints[0].currentAngleRad, 0);
    assert.deepEqual(stepLockedDt0.linearVelocities['slider_y_neg_p5_t73'], [0, 0, 0]);

    const stepLockedPos = stepKinematicsAssembly([ySliderPart], [lockedZeroJoint], 0.5);
    assert.equal(stepLockedPos.updatedJoints[0].currentAngleRad, 0);
    assert.deepEqual(stepLockedPos.updatedParts[0].position, [0, 0, 0]);
    assert.deepEqual(stepLockedPos.linearVelocities['slider_y_neg_p5_t73'], [0, 0, 0]);

    const lockedNonZeroJoint = {
      ...lockedZeroJoint,
      id: 'j_locked_prism_c',
      limits: [0.25, 0.25] as [number, number],
      motorLinearSpeedMs: -0.8,
      currentAngleRad: 0.25,
    };
    const stepLockedC = stepKinematicsAssembly([ySliderPart], [lockedNonZeroJoint], 0.5);
    assert.equal(stepLockedC.updatedJoints[0].currentAngleRad, 0.25);
    assert.deepEqual(stepLockedC.updatedParts[0].position, [0, 0, 0]);
    assert.deepEqual(stepLockedC.linearVelocities['slider_y_neg_p5_t73'], [0, 0, 0]);

    // 5. Non-finite or malformed prismatic limits fall back to free motion without NaN
    const nanLimitJoint = {
      ...ySliderJoint,
      id: 'j_nan_prism',
      axis: [1, 0, 0] as [number, number, number],
      limits: [Number.NaN, 0.5] as [number, number],
      motorLinearSpeedMs: 0.4,
      currentAngleRad: 0,
    };
    const stepNan = stepKinematicsAssembly([ySliderPart], [nanLimitJoint], 0.5);
    assert.ok(Number.isFinite(stepNan.updatedJoints[0].currentAngleRad));
    assert.ok(Math.abs(stepNan.updatedJoints[0].currentAngleRad - 0.2) < 1e-9);
    assert.deepEqual(stepNan.linearVelocities['slider_y_neg_p5_t73'], [0.4, 0, 0]);

    const malformedLimitJoint = {
      ...nanLimitJoint,
      id: 'j_malformed_prism',
      limits: [0.5] as unknown as [number, number],
    };
    const stepMalformed = stepKinematicsAssembly([ySliderPart], [malformedLimitJoint], 0.5);
    assert.ok(Number.isFinite(stepMalformed.updatedJoints[0].currentAngleRad));
    assert.ok(Math.abs(stepMalformed.updatedJoints[0].currentAngleRad - 0.2) < 1e-9);
    assert.deepEqual(stepMalformed.linearVelocities['slider_y_neg_p5_t73'], [0.4, 0, 0]);
  });

  it('verifies P5-T76: create_joint strictly validates limits element types, string length_unit, and non-zero axis for revolute/prismatic in parity with Rust physics.rs', () => {
    const makeWorkspace = (): EngineStateSnapshot => {
      let state: EngineStateSnapshot = {
        parts: [],
        selectedPartId: '',
        joints: [],
        materials: [...DEFAULT_MATERIALS],
        feaResult: null,
        physicsFrames: [],
        quality: 'standard',
        renderMode: 'shaded',
      };
      state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
        part_id: 'arm_t76',
        primitive_type: 'box',
        params: { width: 0.1, height: 0.04, depth: 0.04 },
      }).nextState;
      state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
        part_id: 'link_t76',
        primitive_type: 'box',
        params: { width: 0.1, height: 0.04, depth: 0.04 },
      }).nextState;
      return state;
    };

    // 1. Strict typeof === 'number' && Number.isFinite validation on limits elements
    const badLimitsList: unknown[] = [
      [null, 90],
      [0, null],
      ['0', 90],
      [0, '90'],
      ['', 10],
      [false, true],
      [true, 10],
      [[0], 10],
      [{}, 10],
      [Number.NaN, 10],
      [0, Number.POSITIVE_INFINITY],
      [Number.NEGATIVE_INFINITY, 0],
      [90, -90],
      [0],
      [0, 1, 2],
      '[-45, 45]',
    ];
    for (const jointType of ['revolute', 'prismatic'] as const) {
      for (const badLimits of badLimitsList) {
        assert.throws(
          () =>
            executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
              joint_type: jointType,
              part_a: 'ground',
              part_b: 'arm_t76',
              limits: badLimits,
            }),
          /limits/,
          `Expected ${jointType} create_joint to reject limits=${JSON.stringify(badLimits)}`
        );
      }
    }

    // Valid limits (including null/omitted and zero-span [c, c])
    const revZeroSpan = executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
      joint_id: 'j_rev_zero_span',
      joint_type: 'revolute',
      part_a: 'ground',
      part_b: 'arm_t76',
      limits: [45, 45],
      limits_unit: 'deg',
    }).nextState.joints[0];
    assert.ok(revZeroSpan.limits);
    assert.ok(Math.abs(revZeroSpan.limits[0] - Math.PI / 4) < 1e-12);
    assert.ok(Math.abs(revZeroSpan.limits[1] - Math.PI / 4) < 1e-12);

    const revNullLimits = executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
      joint_id: 'j_rev_null_limits',
      joint_type: 'revolute',
      part_a: 'ground',
      part_b: 'arm_t76',
      limits: null,
    }).nextState.joints[0];
    assert.equal(revNullLimits.limits, undefined);

    // 2. Strict string validation on non-null length_unit
    for (const badLengthUnit of [['mm'], ['m'], 123, true, false, {}, '', '   ', ' mm ', 'inch']) {
      assert.throws(
        () =>
          executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
            joint_type: 'prismatic',
            part_a: 'ground',
            part_b: 'arm_t76',
            length_unit: badLengthUnit,
          }),
        /length_unit/,
        `Expected create_joint to reject length_unit=${JSON.stringify(badLengthUnit)}`
      );
    }

    // Valid length_unit values (omitted, null, case-insensitive 'mm'/'m')
    assert.equal(
      executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
        joint_type: 'prismatic',
        part_a: 'ground',
        part_b: 'arm_t76',
        length_unit: null,
      }).response.length_unit,
      'mm'
    );
    assert.equal(
      executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
        joint_type: 'prismatic',
        part_a: 'ground',
        part_b: 'arm_t76',
        length_unit: 'M',
      }).response.length_unit,
      'm'
    );

    // 3. Non-zero axis validation (||axis|| >= 1e-7) for revolute and prismatic
    for (const jointType of ['revolute', 'prismatic'] as const) {
      for (const zeroAxis of [
        [0, 0, 0],
        [-0, 0, 0],
        [1e-8, 0, 0],
        [1e-8, -1e-8, 1e-8],
      ]) {
        assert.throws(
          () =>
            executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
              joint_type: jointType,
              part_a: 'ground',
              part_b: 'arm_t76',
              axis: zeroAxis,
            }),
          /zero vector/,
          `Expected ${jointType} create_joint to reject zero-norm axis=${JSON.stringify(zeroAxis)}`
        );
      }
    }

    // Non-zero axis (including small valid vector >= 1e-7 and null default) succeeds
    const validSmallAxis = executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
      joint_id: 'j_rev_small_axis',
      joint_type: 'revolute',
      part_a: 'ground',
      part_b: 'arm_t76',
      axis: [1e-6, 0, 0],
    }).nextState.joints[0];
    assert.deepEqual(validSmallAxis.axis, [1e-6, 0, 0]);

    // Gear with zero fallback axis but valid explicit axis_a/axis_b remains supported (parity with physics.rs)
    const validGearExplicitAxes = executeMcpToolOnEngineState(makeWorkspace(), 'create_joint', {
      joint_id: 'j_gear_explicit_axes',
      joint_type: 'gear',
      part_a: 'arm_t76',
      part_b: 'link_t76',
      axis: [0, 0, 0],
      axis_a: [0, 0, 1],
      axis_b: [0, 1, 0],
    }).nextState.joints[0];
    assert.deepEqual(validGearExplicitAxes.axis, [0, 0, 1]);
    assert.deepEqual(validGearExplicitAxes.axisB, [0, 1, 0]);
  });

  it('verifies P5-T80: create_part persists/validates is_fixed, rejects duplicate part_id with collision-free auto-ID, and import_stl rejects empty/non-string file_path/filepath', () => {
    const makeEmptyState = (): EngineStateSnapshot => ({
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    });

    // 1. create_part is_fixed persistence & response (omitted, null, false, true, invalid types)
    const omittedFixed = executeMcpToolOnEngineState(makeEmptyState(), 'create_part', {
      part_id: 'part_omitted_fixed',
    });
    assert.equal(omittedFixed.response.is_fixed, false);
    assert.equal(omittedFixed.nextState.parts[0].isFixed, false);

    const nullFixed = executeMcpToolOnEngineState(makeEmptyState(), 'create_part', {
      part_id: 'part_null_fixed',
      is_fixed: null,
    });
    assert.equal(nullFixed.response.is_fixed, false);
    assert.equal(nullFixed.nextState.parts[0].isFixed, false);

    const trueFixed = executeMcpToolOnEngineState(makeEmptyState(), 'create_part', {
      part_id: 'part_true_fixed',
      is_fixed: true,
    });
    assert.equal(trueFixed.response.is_fixed, true);
    assert.equal(trueFixed.nextState.parts[0].isFixed, true);

    const falseFixed = executeMcpToolOnEngineState(makeEmptyState(), 'create_part', {
      part_id: 'part_false_fixed',
      is_fixed: false,
    });
    assert.equal(falseFixed.response.is_fixed, false);
    assert.equal(falseFixed.nextState.parts[0].isFixed, false);

    for (const badBool of ['true', 'false', '', 1, 0, {}, []]) {
      assert.throws(
        () =>
          executeMcpToolOnEngineState(makeEmptyState(), 'create_part', {
            part_id: 'part_bad_fixed',
            is_fixed: badBool,
          }),
        /INVALID_ARGUMENT: Invalid 'is_fixed': must be a boolean/,
        `create_part must reject non-boolean is_fixed=${JSON.stringify(badBool)}`
      );
      assert.throws(
        () =>
          executeMcpToolOnEngineState(makeEmptyState(), 'import_stl', {
            file_path: 'output/test.stl',
            part_id: 'stl_bad_fixed',
            is_fixed: badBool,
          }),
        /INVALID_ARGUMENT: Invalid 'is_fixed': must be a boolean/,
        `import_stl must reject non-boolean is_fixed=${JSON.stringify(badBool)}`
      );
    }

    // 2. Duplicate part_id / id rejection in create_part and import_stl (no silent overwrite)
    const orig = executeMcpToolOnEngineState(makeEmptyState(), 'create_part', {
      part_id: 'dup_part_id',
      name: 'Original Part',
      material: 'aluminum_6061_t6',
      is_fixed: true,
    }).nextState;

    assert.throws(
      () =>
        executeMcpToolOnEngineState(orig, 'create_part', {
          part_id: 'dup_part_id',
          name: 'Overwritten',
        }),
      /PART_ALREADY_EXISTS: Part with id 'dup_part_id' already exists/
    );
    assert.throws(
      () =>
        executeMcpToolOnEngineState(orig, 'create_part', {
          id: '  dup_part_id  ',
          name: 'Overwritten via alias',
        }),
      /PART_ALREADY_EXISTS: Part with id 'dup_part_id' already exists/
    );
    assert.throws(
      () =>
        executeMcpToolOnEngineState(orig, 'import_stl', {
          file_path: 'output/overwrite.stl',
          part_id: 'dup_part_id',
        }),
      /PART_ALREADY_EXISTS: Part with id 'dup_part_id' already exists/
    );
    assert.throws(
      () =>
        executeMcpToolOnEngineState(orig, 'import_stl', {
          file_path: 'output/overwrite.stl',
          id: 'dup_part_id',
        }),
      /PART_ALREADY_EXISTS: Part with id 'dup_part_id' already exists/
    );
    assert.equal(orig.parts.length, 1);
    assert.equal(orig.parts[0].name, 'Original Part');
    assert.equal(orig.parts[0].isFixed, true);

    const stlOrig = executeMcpToolOnEngineState(makeEmptyState(), 'import_stl', {
      file_path: 'output/first.stl',
      part_id: 'stl_unique_id',
    }).nextState;
    assert.throws(
      () =>
        executeMcpToolOnEngineState(stlOrig, 'import_stl', {
          file_path: 'output/second.stl',
          part_id: 'stl_unique_id',
        }),
      /PART_ALREADY_EXISTS: Part with id 'stl_unique_id' already exists/
    );

    // 3. Collision-free auto-ID generation in create_part and import_stl within the same millisecond
    let burstState = makeEmptyState();
    const seenAutoIds = new Set<string>();
    for (let i = 0; i < 12; i += 1) {
      const res = executeMcpToolOnEngineState(burstState, 'create_part', {});
      const generatedId = String(res.response.part_id);
      assert.match(generatedId, /^part_\d+$/);
      assert.equal(seenAutoIds.has(generatedId), false, `Duplicate auto part_id ${generatedId}`);
      seenAutoIds.add(generatedId);
      burstState = res.nextState;
    }
    assert.equal(burstState.parts.length, 12);

    let stlBurstState = makeEmptyState();
    const stl1 = executeMcpToolOnEngineState(stlBurstState, 'import_stl', {
      file_path: 'output/a.stl',
    });
    assert.equal(stl1.response.part_id, 'imported_stl_part');
    stlBurstState = stl1.nextState;

    const stl2 = executeMcpToolOnEngineState(stlBurstState, 'import_stl', {
      file_path: 'output/b.stl',
    });
    assert.equal(stl2.response.part_id, 'imported_stl_part_2');
    stlBurstState = stl2.nextState;

    const stl3 = executeMcpToolOnEngineState(stlBurstState, 'import_stl', {
      file_path: 'output/c.stl',
    });
    assert.equal(stl3.response.part_id, 'imported_stl_part_3');
    assert.equal(stl3.nextState.parts.length, 3);

    // 4. import_stl file_path / filepath: omitted fallback vs explicit empty/whitespace/non-string rejection
    const omittedPathRes = executeMcpToolOnEngineState(makeEmptyState(), 'import_stl', {
      part_id: 'stl_omitted_path',
    });
    assert.equal(omittedPathRes.response.file_path, 'output/spur_gear.stl');

    const trimmedPathRes = executeMcpToolOnEngineState(makeEmptyState(), 'import_stl', {
      part_id: 'stl_trimmed_path',
      filepath: '  output/custom_part.stl  ',
    });
    assert.equal(trimmedPathRes.response.file_path, 'output/custom_part.stl');

    for (const emptyPath of ['', '   ', '\t\n']) {
      assert.throws(
        () =>
          executeMcpToolOnEngineState(makeEmptyState(), 'import_stl', {
            file_path: emptyPath,
          }),
        /INVALID_ARGUMENT: Argument 'file_path' cannot be empty/
      );
      assert.throws(
        () =>
          executeMcpToolOnEngineState(makeEmptyState(), 'import_stl', {
            filepath: emptyPath,
          }),
        /INVALID_ARGUMENT: Argument 'filepath' cannot be empty/
      );
    }

    for (const badPath of [null, 123, false, true, {}, []]) {
      assert.throws(
        () =>
          executeMcpToolOnEngineState(makeEmptyState(), 'import_stl', {
            file_path: badPath,
          }),
        /INVALID_ARGUMENT: Argument 'file_path' must be a non-empty string/
      );
      assert.throws(
        () =>
          executeMcpToolOnEngineState(makeEmptyState(), 'import_stl', {
            filepath: badPath,
          }),
        /INVALID_ARGUMENT: Argument 'filepath' must be a non-empty string/
      );
    }

    // Shadowed invalid alias must not silently fall back to the other valid alias
    assert.throws(
      () =>
        executeMcpToolOnEngineState(makeEmptyState(), 'import_stl', {
          file_path: '',
          filepath: 'output/valid.stl',
        }),
      /INVALID_ARGUMENT: Argument 'file_path' cannot be empty/
    );
    assert.throws(
      () =>
        executeMcpToolOnEngineState(makeEmptyState(), 'import_stl', {
          file_path: 'output/valid.stl',
          filepath: 123,
        }),
      /INVALID_ARGUMENT: Argument 'filepath' must be a non-empty string/
    );
    assert.throws(
      () =>
        executeMcpToolOnEngineState(makeEmptyState(), 'import_stl', {
          file_path: 'output/not_an_stl.obj',
        }),
      /INVALID_ARGUMENT: import_stl requires a valid \.stl file_path/
    );
  });

  it('verifies P5-T81: boolean_* reject empty/whitespace/non-string/reserved new_part_id/result_id and delete_part clears selectedPartId on last part', () => {
    const makePairState = (): EngineStateSnapshot => {
      let s: EngineStateSnapshot = {
        parts: [],
        selectedPartId: '',
        joints: [],
        materials: [...DEFAULT_MATERIALS],
        feaResult: null,
        physicsFrames: [],
        quality: 'standard',
        renderMode: 'shaded',
      };
      s = executeMcpToolOnEngineState(s, 'create_part', { part_id: 'base_part' }).nextState;
      s = executeMcpToolOnEngineState(s, 'create_part', { part_id: 'tool_part' }).nextState;
      s = executeMcpToolOnEngineState(s, 'transform_part', {
        part_id: 'tool_part',
        translation: [15, 0, 0],
        length_unit: 'mm',
      }).nextState;
      s.selectedPartId = 'base_part';
      return s;
    };

    const emptyStrings = ['', '   ', '\t\n'];
    const nonStrings: unknown[] = [null, 123, false, true, {}, []];
    const reservedVariants = ['ground', 'GROUND', '  ground  ', 'world', 'WORLD', '\tWorld\n'];
    const boolTools = ['boolean_difference', 'boolean_union', 'boolean_intersection'] as const;

    for (const tool of boolTools) {
      const baseState = makePairState();
      for (const bad of emptyStrings) {
        assert.throws(
          () =>
            executeMcpToolOnEngineState(baseState, tool, {
              target_part_id: 'base_part',
              tool_part_id: 'tool_part',
              new_part_id: bad,
            }),
          /INVALID_ARGUMENT: Argument 'new_part_id' cannot be empty/,
          `${tool} must reject empty/whitespace new_part_id=${JSON.stringify(bad)}`
        );
        assert.throws(
          () =>
            executeMcpToolOnEngineState(baseState, tool, {
              target_part_id: 'base_part',
              tool_part_id: 'tool_part',
              result_id: bad,
            }),
          /INVALID_ARGUMENT: Argument 'result_id' cannot be empty/,
          `${tool} must reject empty/whitespace result_id=${JSON.stringify(bad)}`
        );
      }

      for (const bad of nonStrings) {
        assert.throws(
          () =>
            executeMcpToolOnEngineState(baseState, tool, {
              target_part_id: 'base_part',
              tool_part_id: 'tool_part',
              new_part_id: bad,
            }),
          /INVALID_ARGUMENT: Argument 'new_part_id' must be a non-empty string/,
          `${tool} must reject non-string new_part_id=${JSON.stringify(bad)}`
        );
        assert.throws(
          () =>
            executeMcpToolOnEngineState(baseState, tool, {
              target_part_id: 'base_part',
              tool_part_id: 'tool_part',
              result_id: bad,
            }),
          /INVALID_ARGUMENT: Argument 'result_id' must be a non-empty string/,
          `${tool} must reject non-string result_id=${JSON.stringify(bad)}`
        );
      }

      for (const reserved of reservedVariants) {
        assert.throws(
          () =>
            executeMcpToolOnEngineState(baseState, tool, {
              target_part_id: 'base_part',
              tool_part_id: 'tool_part',
              new_part_id: reserved,
            }),
          /INVALID_ARGUMENT: Part id '.*' is reserved/,
          `${tool} must reject reserved new_part_id=${JSON.stringify(reserved)}`
        );
        assert.throws(
          () =>
            executeMcpToolOnEngineState(baseState, tool, {
              target_part_id: 'base_part',
              tool_part_id: 'tool_part',
              result_id: reserved,
            }),
          /INVALID_ARGUMENT: Part id '.*' is reserved/,
          `${tool} must reject reserved result_id=${JSON.stringify(reserved)}`
        );
      }

      // Shadowed invalid alias must not be bypassed by valid primary or fallback
      assert.throws(
        () =>
          executeMcpToolOnEngineState(baseState, tool, {
            target_part_id: 'base_part',
            tool_part_id: 'tool_part',
            new_part_id: 'valid_result',
            result_id: '',
          }),
        /INVALID_ARGUMENT: Argument 'result_id' cannot be empty/
      );
      assert.throws(
        () =>
          executeMcpToolOnEngineState(baseState, tool, {
            target_part_id: 'base_part',
            tool_part_id: 'tool_part',
            new_part_id: 123,
            result_id: 'valid_result',
          }),
        /INVALID_ARGUMENT: Argument 'new_part_id' must be a non-empty string/
      );
      assert.throws(
        () =>
          executeMcpToolOnEngineState(baseState, tool, {
            target_part_id: 'base_part',
            tool_part_id: 'tool_part',
            new_part_id: 'valid_result',
            result_id: 'GROUND',
          }),
        /INVALID_ARGUMENT: Part id 'GROUND' is reserved/
      );
      assert.equal(baseState.parts.length, 2);
    }

    // Valid trimmed new_part_id / result_id and omitted target_part_id fallback
    const trimmedNewRes = executeMcpToolOnEngineState(makePairState(), 'boolean_difference', {
      target_part_id: 'base_part',
      tool_part_id: 'tool_part',
      new_part_id: '  trimmed_diff_res  ',
    });
    assert.equal(trimmedNewRes.response.result_id, 'trimmed_diff_res');
    assert.equal(trimmedNewRes.response.part_id, 'trimmed_diff_res');
    assert.equal(trimmedNewRes.nextState.selectedPartId, 'trimmed_diff_res');
    assert.ok(trimmedNewRes.nextState.parts.some((p) => p.id === 'trimmed_diff_res'));

    const trimmedAliasRes = executeMcpToolOnEngineState(makePairState(), 'boolean_union', {
      target_part_id: 'base_part',
      tool_part_id: 'tool_part',
      result_id: '  trimmed_union_res  ',
    });
    assert.equal(trimmedAliasRes.response.result_id, 'trimmed_union_res');
    assert.ok(trimmedAliasRes.nextState.parts.some((p) => p.id === 'trimmed_union_res'));

    const omittedResultRes = executeMcpToolOnEngineState(makePairState(), 'boolean_intersection', {
      tool_part_id: 'tool_part',
    });
    assert.equal(omittedResultRes.response.result_id, 'base_part');
    assert.equal(omittedResultRes.response.part_id, 'base_part');
    assert.ok(omittedResultRes.nextState.parts.some((p) => p.id === 'base_part'));

    // delete_part clears selectedPartId when the last remaining part is deleted
    const twoPartState = makePairState();
    const afterDeleteNonSelected = executeMcpToolOnEngineState(twoPartState, 'delete_part', {
      part_id: 'tool_part',
    }).nextState;
    assert.equal(afterDeleteNonSelected.parts.length, 1);
    assert.equal(afterDeleteNonSelected.selectedPartId, 'base_part');

    const afterDeleteLastExplicit = executeMcpToolOnEngineState(
      afterDeleteNonSelected,
      'delete_part',
      { part_id: 'base_part' }
    );
    assert.equal(afterDeleteLastExplicit.response.deleted_part_id, 'base_part');
    assert.equal(afterDeleteLastExplicit.nextState.parts.length, 0);
    assert.equal(afterDeleteLastExplicit.nextState.selectedPartId, '');

    const afterDeleteSelectedSwitch = executeMcpToolOnEngineState(twoPartState, 'delete_part', {
      part_id: 'base_part',
    }).nextState;
    assert.equal(afterDeleteSelectedSwitch.parts.length, 1);
    assert.equal(afterDeleteSelectedSwitch.selectedPartId, 'tool_part');

    const afterDeleteLastActive = executeMcpToolOnEngineState(
      afterDeleteSelectedSwitch,
      'delete_part',
      {}
    );
    assert.equal(afterDeleteLastActive.response.deleted_part_id, 'tool_part');
    assert.equal(afterDeleteLastActive.nextState.parts.length, 0);
    assert.equal(afterDeleteLastActive.nextState.selectedPartId, '');
  });

  it('verifies P5-T82: all docs/*.md and docs/adr/*.md links/anchors resolve without broken P1_kernel_migration or P1_architecture paths', () => {
    const repoRoot = process.cwd();
    const docsFiles = collectRepoMarkdownFiles(repoRoot, 'docs');
    const adrFiles = collectRepoMarkdownFiles(repoRoot, 'docs/adr');

    assert.ok(docsFiles.includes('docs/FACE_NAMING_DESIGN.md'));
    assert.ok(docsFiles.includes('docs/MIGRATION_TS_TO_RUST.md'));
    assert.ok(adrFiles.includes('docs/adr/0001-geometry-kernel.md'));
    assert.ok(adrFiles.includes('docs/adr/0002-fe-mesher.md'));

    assertMarkdownDocsLinksResolve(repoRoot, [...docsFiles, ...adrFiles]);

    const faceNamingDoc = fs.readFileSync(
      path.resolve(repoRoot, 'docs/FACE_NAMING_DESIGN.md'),
      'utf8'
    );
    assert.ok(
      !faceNamingDoc.includes('](../agent_prompts/P1_kernel_migration.md)'),
      'docs/FACE_NAMING_DESIGN.md must not contain broken ../agent_prompts/P1_kernel_migration.md link'
    );
    assert.ok(
      faceNamingDoc.includes('[`docs/agent_tasks/P1-T4-report.md`](agent_tasks/P1-T4-report.md)'),
      'docs/FACE_NAMING_DESIGN.md must link to existing docs/agent_tasks/P1-T4-report.md'
    );

    const migrationDoc = fs.readFileSync(
      path.resolve(repoRoot, 'docs/MIGRATION_TS_TO_RUST.md'),
      'utf8'
    );
    assert.ok(
      !migrationDoc.includes('](../fix/P1_architecture.md)'),
      'docs/MIGRATION_TS_TO_RUST.md must not contain broken ../fix/P1_architecture.md link'
    );
    assert.ok(
      migrationDoc.includes('[`docs/agent_tasks/P1-T1-report.md`](agent_tasks/P1-T1-report.md)'),
      'docs/MIGRATION_TS_TO_RUST.md must link to existing docs/agent_tasks/P1-T1-report.md'
    );
  });

  it('verifies P5-T83: README.md reflects Phase 5 FEA capabilities, accurate clippy/test status, and all package.json TS suites', () => {
    const repoRoot = process.cwd();
    const readme = fs.readFileSync(path.resolve(repoRoot, 'README.md'), 'utf8');
    const pkg = JSON.parse(fs.readFileSync(path.resolve(repoRoot, 'package.json'), 'utf8')) as {
      scripts?: { test?: string };
    };

    // 1. Phase 5 nonlinear FEA coverage in features, architecture diagram, and repo tree
    assert.ok(
      !readme.includes('4. **Линейный МКЭ-анализ прочности (Pure-Rust FEA)**'),
      'README.md must not describe FEA solely as linear TET4'
    );
    assert.ok(
      !readme.includes('# 3D тетраэдризация и линейный МКЭ-солвер'),
      'README.md repo tree must not describe mcp-cad-fea solely as linear FEA'
    );
    for (const token of [
      'TET10',
      'fe_snap',
      'Co-Rotated',
      'Augmented Lagrangian',
      'Mortar',
      'HHT-α',
      'docs/PHYSICS_FEA_ACCURACY.md',
    ]) {
      assert.ok(readme.includes(token), `README.md must document Phase 5 FEA capability '${token}'`);
    }

    // 2. Honest clippy status while P5-T107 / P5-T109 remain open
    assert.ok(
      !readme.includes('**0 ошибок, 0 предупреждений** во всех 5 крейтах workspace'),
      'README.md must not claim 0 clippy warnings across all 5 crates while P5-T107/P5-T109 exist'
    );
    assert.ok(readme.includes('P5-T107') && readme.includes('P5-T109'));

    // 3. Direct tsx command in README.md matches all suites in package.json "test"
    const pkgTestSuites = (pkg.scripts?.test ?? '')
      .split(/\s+/)
      .filter((token) => token.endsWith('.test.ts'));
    assert.ok(pkgTestSuites.length >= 15, 'package.json "test" must list all 15+ TS suites');

    const tsxLineMatch = readme.match(/^npx tsx --test (.+)$/m);
    assert.ok(tsxLineMatch, 'README.md must provide a direct npx tsx --test command');
    const readmeSuites = tsxLineMatch[1].trim().split(/\s+/);
    assert.deepEqual(
      readmeSuites,
      pkgTestSuites,
      'README.md npx tsx --test command must match package.json "test" suites exactly'
    );
  });

  it('verifies P5-T98: buildUploadedStlPart and handleImportStlFile generate collision-free part IDs on repeated STL uploads', () => {
    const rawBlock = createBoxMesh(0.08, 0.05, 0.04, 7850);
    const stlBuffer = exportMeshToStlBinary(rawBlock, 'p5_t98_block');
    const parsedMesh = parseStlBuffer(stlBuffer, 7850, 1.0);

    // 1. resolveUniquePartId suffix behavior
    assert.equal(resolveUniquePartId('custom_bracket', []), 'custom_bracket');
    assert.equal(
      resolveUniquePartId('custom_bracket', ['custom_bracket']),
      'custom_bracket_2'
    );
    assert.equal(
      resolveUniquePartId('custom_bracket', ['custom_bracket', 'custom_bracket_2']),
      'custom_bracket_3'
    );
    assert.equal(
      resolveUniquePartId('custom_bracket', ['custom_bracket', 'custom_bracket_3']),
      'custom_bracket_2'
    );

    // 2. Repeated buildUploadedStlPart calls with the same file name produce distinct IDs while keeping display name & params.mesh
    const part1 = buildUploadedStlPart('custom_bracket.stl', parsedMesh, undefined, []);
    const part2 = buildUploadedStlPart('custom_bracket.stl', parsedMesh, undefined, [
      part1.id,
    ]);
    const part3 = buildUploadedStlPart('custom_bracket.stl', parsedMesh, undefined, [
      part1.id,
      part2.id,
    ]);
    assert.deepEqual(
      [part1.id, part2.id, part3.id],
      ['custom_bracket', 'custom_bracket_2', 'custom_bracket_3']
    );
    assert.equal(part2.name, 'custom_bracket.stl');
    assert.equal(part2.dag[0].params.filename, 'custom_bracket.stl');
    assert.equal(part2.dag[0].params.mesh, parsedMesh);

    // Fallback ID also respects existingIds when filename stem is empty
    const fallbackDup = buildUploadedStlPart(
      '.stl',
      parsedMesh,
      'fallback_stl',
      ['fallback_stl']
    );
    assert.equal(fallbackDup.id, 'fallback_stl_2');

    // 3. appendUploadedStlPart guards against concurrent stale-ID collisions without overwriting existing parts
    const first = buildUploadedStlPart('bracket.stl', parsedMesh);
    const secondDuplicateCandidate = buildUploadedStlPart('bracket.stl', parsedMesh);
    assert.equal(first.id, 'bracket');
    assert.equal(secondDuplicateCandidate.id, 'bracket');

    let scene = appendUploadedStlPart([], first);
    scene = appendUploadedStlPart(scene, secondDuplicateCandidate);
    scene = appendUploadedStlPart(
      scene,
      buildUploadedStlPart('bracket.stl', parsedMesh)
    );
    assert.deepEqual(
      scene.map((p) => p.id),
      ['bracket', 'bracket_2', 'bracket_3']
    );
    assert.strictEqual(scene[0], first);

    // 4. Static regression guard on useScenePresets.ts & App.tsx wiring
    const scenePresetsSrc = fs.readFileSync(
      path.resolve(process.cwd(), 'src/hooks/useScenePresets.ts'),
      'utf8'
    );
    assert.ok(
      scenePresetsSrc.includes('appendUploadedStlPart(prev, newPart)'),
      'handleImportStlFile must append uploaded STL parts via appendUploadedStlPart'
    );
    assert.ok(
      scenePresetsSrc.includes('knownIds'),
      'handleImportStlFile must pass existing part IDs into buildUploadedStlPart'
    );
    const appSrc = fs.readFileSync(
      path.resolve(process.cwd(), 'src/App.tsx'),
      'utf8'
    );
    assert.ok(
      appSrc.includes('partsRef,'),
      'src/App.tsx must pass partsRef to useScenePresets'
    );
  });

  it('verifies P5-T99: Live-Sync stl_import + transform/cut_hole without params.mesh rescales density without double transformation', () => {
    // 1. Simulate a Rust Live-Sync STL already transformed by [0.2, 0.05, 0] and rotated 45 deg around Z
    const rawCube = createBoxMesh(0.1, 0.1, 0.1, 7850);
    const rustBakedSource = applyTransformToMesh(
      rawCube,
      [0.2, 0.05, 0],
      [0, 0, 45],
      [1, 1, 1],
      7850
    );
    const stlBuffer = exportMeshToStlBinary(rustBakedSource, 'p5_t99_live');
    const bakedLiveMesh = markBakedLiveSyncMesh(
      parseStlBuffer(stlBuffer, 7850, 1.0)
    );
    const initialMin = [...bakedLiveMesh.boundingBox.min];
    const initialMax = [...bakedLiveMesh.boundingBox.max];
    const initialCom = [...bakedLiveMesh.centerOfMass];
    const initialMass = bakedLiveMesh.mass;
    const initialInertia = [...bakedLiveMesh.inertiaTensor];

    // 2. mapRustDagNodesToWebStudio produces [stl_import (no params.mesh), transform]
    const mappedDag = mapRustDagNodesToWebStudio([
      {
        id: 'n_stl',
        name: 'Imported STL',
        op_type: 'stl_import',
        enabled: true,
        params: { triangles: bakedLiveMesh.triangleCount },
      },
      {
        id: 'n_tr',
        name: 'Transform 3D',
        op_type: 'transform',
        enabled: true,
        params: {
          translation: [0.2, 0.05, 0],
          rotation_deg: [0, 0, 45],
          scale: [1, 1, 1],
        },
      },
    ]);
    assert.equal(mappedDag[0].type, 'stl_import');
    assert.equal(mappedDag[0].params.mesh, undefined);

    // 3. Assigning material (steel -> alu -> ti) rescales mass & inertiaTensor without re-applying transform
    const aluDensity = 2700;
    const tiDensity = 4430;
    const afterAlu = evaluateFeatureTree(
      mappedDag,
      'standard',
      aluDensity,
      bakedLiveMesh
    );
    assert.equal(afterAlu.isBakedLiveSyncMesh, true);
    for (let axis = 0; axis < 3; axis++) {
      assert.ok(
        Math.abs(afterAlu.boundingBox.min[axis] - initialMin[axis]) < 1e-6,
        `boundingBox.min[${axis}] must not double-transform on material change`
      );
      assert.ok(
        Math.abs(afterAlu.boundingBox.max[axis] - initialMax[axis]) < 1e-6,
        `boundingBox.max[${axis}] must not double-transform on material change`
      );
      assert.ok(
        Math.abs(afterAlu.centerOfMass[axis] - initialCom[axis]) < 1e-6,
        `centerOfMass[${axis}] must not shift on material change`
      );
      const expectedInertia = initialInertia[axis] * (aluDensity / 7850);
      assert.ok(
        Math.abs(afterAlu.inertiaTensor[axis] - expectedInertia) /
          Math.max(expectedInertia, 1e-12) <
          1e-9
      );
    }
    assert.ok(
      Math.abs(afterAlu.mass - initialMass * (aluDensity / 7850)) < 1e-9
    );

    const afterTi = evaluateFeatureTree(mappedDag, 'standard', tiDensity, afterAlu);
    assert.equal(afterTi.isBakedLiveSyncMesh, true);
    assert.ok(Math.abs(afterTi.boundingBox.min[0] - initialMin[0]) < 1e-6);
    assert.ok(
      Math.abs(afterTi.mass - initialMass * (tiDensity / 7850)) < 1e-9
    );

    // 4. Changing quality preset preserves exact geometry & mass without double transformation
    const afterFine = evaluateFeatureTree(mappedDag, 'fine', tiDensity, afterTi);
    const afterDraft = evaluateFeatureTree(mappedDag, 'draft', tiDensity, afterFine);
    assert.equal(afterDraft.triangleCount, bakedLiveMesh.triangleCount);
    assert.ok(Math.abs(afterDraft.boundingBox.min[0] - initialMin[0]) < 1e-6);
    assert.ok(Math.abs(afterDraft.boundingBox.max[0] - initialMax[0]) < 1e-6);
    assert.ok(Math.abs(afterDraft.mass - afterTi.mass) < 1e-9);

    // 5. Live-Sync [stl_import (no params.mesh), transform, cut_hole] also preserves baked mesh
    const mappedDagWithHole = [
      ...mappedDag,
      {
        id: 'n_hole',
        name: 'Through Bore',
        type: 'cut_hole' as const,
        params: { position: [0.2, 0.05, 0], normal: [0, 0, -1], radius: 0.015, depth: 0.1 },
        enabled: true,
      },
    ];
    const holedAlu = evaluateFeatureTree(
      mappedDagWithHole,
      'fine',
      aluDensity,
      bakedLiveMesh
    );
    assert.ok(Math.abs(holedAlu.volume - bakedLiveMesh.volume) < 1e-9);
    assert.ok(Math.abs(holedAlu.boundingBox.min[0] - initialMin[0]) < 1e-6);
    assert.ok(Math.abs(holedAlu.mass - initialMass * (aluDensity / 7850)) < 1e-9);

    // 6. Non-baked stl_import without params.mesh + transform (P5-T41 4c) still applies transform once
    const unbakedMesh = parseStlBuffer(
      exportMeshToStlBinary(rawCube, 'p5_t99_unbaked'),
      7850,
      1.0
    );
    assert.equal(unbakedMesh.isBakedLiveSyncMesh, undefined);
    const shiftedUnbaked = evaluateFeatureTree(
      mappedDag,
      'standard',
      aluDensity,
      unbakedMesh
    );
    assert.ok(
      Math.abs(shiftedUnbaked.centerOfMass[0] - 0.2) < 1e-4,
      'Unbaked stl_import without params.mesh must still execute subsequent transform once'
    );

    // 7. Static source guards across extracted hooks (P5-T97)
    const liveSyncSrc = fs.readFileSync(
      path.resolve(process.cwd(), 'src/hooks/useLiveSync.ts'),
      'utf8'
    );
    assert.ok(
      liveSyncSrc.includes('markBakedLiveSyncMesh('),
      'useLiveSync.ts must mark Live-Sync STL meshes via markBakedLiveSyncMesh'
    );
    const workspaceActionsSrc = fs.readFileSync(
      path.resolve(process.cwd(), 'src/hooks/useCadWorkspaceActions.ts'),
      'utf8'
    );
    assert.ok(
      workspaceActionsSrc.includes(
        'evaluateFeatureTree(p.dag, quality, mat.density, p.mesh)'
      ),
      'useCadWorkspaceActions.ts handleAssignMaterial must pass p.mesh to evaluateFeatureTree'
    );
    const scenePresetsSrc = fs.readFileSync(
      path.resolve(process.cwd(), 'src/hooks/useScenePresets.ts'),
      'utf8'
    );
    assert.ok(
      scenePresetsSrc.includes(
        'evaluateFeatureTree(p.dag, q, mat.density, p.mesh)'
      ) &&
        scenePresetsSrc.includes(
          'evaluateFeatureTree(p.dag, next, mat.density, p.mesh)'
        ),
      'useScenePresets.ts quality handlers must pass p.mesh to evaluateFeatureTree'
    );
  });

  it('verifies P5-T100: evaluateFeatureTree and sequential add_feature_primitive calls automatically union additive primitives via csgUnionMesh', () => {
    const steelDensity = 7850;
    const initialState: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };

    // 1. Sequential add_feature_primitive calls on the same part_id (box + cylinder)
    const boxW = 0.06;
    const boxH = 0.02;
    const boxD = 0.06;
    const cylR = 0.015;
    const cylH = 0.04;
    const cylY = 0.02; // spans y in [0, 0.04], overlapping box y in [-0.01, 0.01] on [0, 0.01]

    const s1 = executeMcpToolOnEngineState(initialState, 'add_feature_primitive', {
      part_id: 'multi_prim_p5_t100',
      primitive_type: 'box',
      params: { width: boxW, height: boxH, depth: boxD },
    });
    const boxOnlyVol = s1.response.volume_m3 as number;
    const expectedBoxVol = boxW * boxH * boxD;
    assert.ok(Math.abs(boxOnlyVol - expectedBoxVol) < 1e-7);

    const s2 = executeMcpToolOnEngineState(s1.nextState, 'add_feature_primitive', {
      part_id: 'multi_prim_p5_t100',
      primitive_type: 'cylinder',
      params: { radius: cylR, height: cylH, position: [0, cylY, 0] },
    });
    const combinedPart = s2.nextState.parts.find(
      (p) => p.id === 'multi_prim_p5_t100'
    );
    assert.ok(combinedPart, 'multi-primitive part must exist');
    assert.equal(combinedPart.dag.length, 2);

    const singleCyl = createCylinderMesh(cylR, cylH, 'standard', steelDensity);
    const singleOverlap = createCylinderMesh(cylR, 0.01, 'standard', steelDensity);
    const expectedUnionVol = expectedBoxVol + singleCyl.volume - singleOverlap.volume;

    assert.ok(
      combinedPart.mesh.volume > expectedBoxVol &&
        combinedPart.mesh.volume > singleCyl.volume,
      `Union volume (${combinedPart.mesh.volume}) must exceed both box (${expectedBoxVol}) and cylinder (${singleCyl.volume})`
    );
    assert.ok(
      Math.abs(combinedPart.mesh.volume - expectedUnionVol) < expectedUnionVol * 0.03,
      `Union volume (${combinedPart.mesh.volume}) must match analytical union (${expectedUnionVol})`
    );
    // Bounding box must preserve both box X/Z extents and cylinder +Y protrusion
    assert.ok(Math.abs(combinedPart.mesh.boundingBox.min[0] - -0.03) < 1e-4);
    assert.ok(Math.abs(combinedPart.mesh.boundingBox.max[0] - 0.03) < 1e-4);
    assert.ok(Math.abs(combinedPart.mesh.boundingBox.min[1] - -0.01) < 1e-4);
    assert.ok(Math.abs(combinedPart.mesh.boundingBox.max[1] - 0.04) < 1e-4);
    assert.ok(Math.abs(combinedPart.mesh.boundingBox.min[2] - -0.03) < 1e-4);
    assert.ok(Math.abs(combinedPart.mesh.boundingBox.max[2] - 0.03) < 1e-4);

    // 2. Local position/rotation_deg on node_idx >= 1 transforms only the new primitive, not prior geometry
    const shiftedThree = evaluateFeatureTree(
      [
        {
          id: 'p_box',
          name: 'Base Box',
          type: 'box',
          params: { width: 0.04, height: 0.04, depth: 0.04 },
          enabled: true,
        },
        {
          id: 'p_sphere',
          name: 'Side Sphere',
          type: 'sphere',
          params: { radius: 0.015, position: [0.05, 0, 0] },
          enabled: true,
        },
        {
          id: 'p_cone',
          name: 'Rotated Cone',
          type: 'cone',
          params: {
            radius_bottom: 0.012,
            radius_top: 0,
            height: 0.03,
            position: [-0.04, 0, 0],
            rotation_deg: [0, 0, 90],
          },
          enabled: true,
        },
      ],
      'standard',
      steelDensity
    );
    const singleSphere = createSphereMesh(0.015, 'standard', steelDensity);
    const singleCone = createConeMesh(0.012, 0, 0.03, 'standard', steelDensity);
    const expectedThreeVol = 0.04 ** 3 + singleSphere.volume + singleCone.volume;
    assert.ok(
      shiftedThree.boundingBox.max[0] > 0.064 &&
        shiftedThree.boundingBox.min[0] < -0.05,
      'Local position/rotation_deg on later primitives must extend union bounds symmetrically'
    );
    assert.ok(
      Math.abs(shiftedThree.volume - expectedThreeVol) < expectedThreeVol * 0.03,
      `Disjoint box+sphere+cone union volume (${shiftedThree.volume}) must match sum (${expectedThreeVol})`
    );

    // 3. Pending cut_hole before a second additive primitive is flushed prior to csgUnionMesh
    const holeThenSecondPrim = evaluateFeatureTree(
      [
        {
          id: 'n1',
          name: 'Plate',
          type: 'box',
          params: { width: 0.08, height: 0.04, depth: 0.04 },
          enabled: true,
        },
        {
          id: 'n2',
          name: 'Off-Center Bore',
          type: 'cut_hole',
          params: {
            position: [-0.02, 0, 0],
            normal: [0, 0, -1],
            radius: 0.008,
            depth: 0.06,
          },
          enabled: true,
        },
        {
          id: 'n3',
          name: 'End Boss',
          type: 'box',
          params: { width: 0.02, height: 0.04, depth: 0.04, position: [0.05, 0, 0] },
          enabled: true,
        },
      ],
      'standard',
      steelDensity
    );
    const holedPlateOnly = evaluateFeatureTree(
      [
        {
          id: 'n1',
          name: 'Plate',
          type: 'box',
          params: { width: 0.08, height: 0.04, depth: 0.04 },
          enabled: true,
        },
        {
          id: 'n2',
          name: 'Off-Center Bore',
          type: 'cut_hole',
          params: {
            position: [-0.02, 0, 0],
            normal: [0, 0, -1],
            radius: 0.008,
            depth: 0.06,
          },
          enabled: true,
        },
      ],
      'standard',
      steelDensity
    );
    const expectedHoledUnionVol = holedPlateOnly.volume + 0.02 * 0.04 * 0.04;
    assert.ok(
      holeThenSecondPrim.boundingBox.max[0] > 0.059 &&
        Math.abs(holeThenSecondPrim.volume - expectedHoledUnionVol) <
          expectedHoledUnionVol * 0.03,
      `Pending hole before second primitive must be preserved: got ${holeThenSecondPrim.volume}, expected ${expectedHoledUnionVol}`
    );

    // 4. Centered cut_hole after [box, cylinder] must NOT reset the mesh via cylinder's single-primitive annular shortcut
    const boxCylThenCenteredHole = evaluateFeatureTree(
      [
        {
          id: 'bc1',
          name: 'Wide Plate',
          type: 'box',
          params: { width: 0.1, height: 0.02, depth: 0.04 },
          enabled: true,
        },
        {
          id: 'bc2',
          name: 'Center Boss',
          type: 'cylinder',
          params: { radius: 0.015, height: 0.04, position: [0, 0.01, 0] },
          enabled: true,
        },
        {
          id: 'bc3',
          name: 'Center Through Hole',
          type: 'cut_hole',
          params: {
            position: [0, 0, 0],
            normal: [0, -1, 0],
            radius: 0.006,
            depth: 0.08,
          },
          enabled: true,
        },
      ],
      'standard',
      steelDensity
    );
    assert.ok(
      boxCylThenCenteredHole.boundingBox.max[0] > 0.049 &&
        boxCylThenCenteredHole.boundingBox.min[0] < -0.049,
      'Centered cut_hole after box + cylinder must preserve the box wings instead of replacing with annular revolve'
    );
    assert.ok(
      boxCylThenCenteredHole.boundingBox.max[1] > 0.029,
      'Centered cut_hole after box + cylinder must preserve the cylinder boss height'
    );

    // 5. Disabled additive primitive is ignored
    const disabledSecond = evaluateFeatureTree(
      [
        {
          id: 'd1',
          name: 'Base',
          type: 'box',
          params: { width: 0.04, height: 0.04, depth: 0.04 },
          enabled: true,
        },
        {
          id: 'd2',
          name: 'Disabled Boss',
          type: 'cylinder',
          params: { radius: 0.02, height: 0.08, position: [0.05, 0, 0] },
          enabled: false,
        },
      ],
      'standard',
      steelDensity
    );
    assert.ok(Math.abs(disabledSecond.volume - 0.04 ** 3) < 1e-9);
    assert.ok(Math.abs(disabledSecond.boundingBox.max[0] - 0.02) < 1e-6);
  });

  it('verifies P5-T101: resetting basePrimitiveNode after transform preserves translated/rotated/scaled geometry for subsequent cut_hole and cut_helical_groove', () => {
    const steelDensity = 7850;

    // 1. [cylinder, transform(translation), cut_hole(position=[0,0,0])] must NOT revert cylinder to origin
    const cylTranslatedHole = evaluateFeatureTree(
      [
        {
          id: 'c1',
          name: 'Base Cylinder',
          type: 'cylinder',
          params: { radius: 0.025, height: 0.08 },
          enabled: true,
        },
        {
          id: 't1',
          name: 'Translate +X 100mm',
          type: 'transform',
          params: { translation: [0.1, 0, 0] },
          enabled: true,
        },
        {
          id: 'h1',
          name: 'Origin Hole',
          type: 'cut_hole',
          params: {
            position: [0, 0, 0],
            normal: [0, -1, 0],
            radius: 0.005,
            depth: 0.08,
          },
          enabled: true,
        },
      ],
      'standard',
      steelDensity
    );
    assert.ok(
      cylTranslatedHole.boundingBox.min[0] > 0.074 &&
        cylTranslatedHole.boundingBox.max[0] < 0.126 &&
        Math.abs(cylTranslatedHole.centerOfMass[0] - 0.1) < 1e-4,
      `Translated cylinder after cut_hole must stay near X=0.1m, got bbox=[${cylTranslatedHole.boundingBox.min[0]}, ${cylTranslatedHole.boundingBox.max[0]}]`
    );

    // 2. [cylinder, transform(rotation + scale), cut_hole(position=[0,0,0])] preserves rotation & scale while cutting hole
    const cylRotScaleNoHole = evaluateFeatureTree(
      [
        {
          id: 'c2',
          name: 'Base Cylinder',
          type: 'cylinder',
          params: { radius: 0.02, height: 0.08 },
          enabled: true,
        },
        {
          id: 't2',
          name: 'Rotate 90deg Z and Scale',
          type: 'transform',
          params: { rotation_deg: [0, 0, 90], scale: [1, 1.5, 1] },
          enabled: true,
        },
      ],
      'standard',
      steelDensity
    );
    const cylRotScaleWithHole = evaluateFeatureTree(
      [
        {
          id: 'c2',
          name: 'Base Cylinder',
          type: 'cylinder',
          params: { radius: 0.02, height: 0.08 },
          enabled: true,
        },
        {
          id: 't2',
          name: 'Rotate 90deg Z and Scale',
          type: 'transform',
          params: { rotation_deg: [0, 0, 90], scale: [1, 1.5, 1] },
          enabled: true,
        },
        {
          id: 'h2',
          name: 'Centered Bore',
          type: 'cut_hole',
          params: {
            position: [0, 0, 0],
            normal: [0, -1, 0],
            radius: 0.005,
            depth: 0.08,
          },
          enabled: true,
        },
      ],
      'standard',
      steelDensity
    );
    assert.ok(
      cylRotScaleWithHole.boundingBox.max[0] > 0.059 &&
        cylRotScaleWithHole.boundingBox.max[0] < 0.061 &&
        cylRotScaleWithHole.boundingBox.max[1] > 0.019 &&
        cylRotScaleWithHole.boundingBox.max[1] < 0.021,
      `Rotated+scaled cylinder after cut_hole must preserve swapped/scaled extents, got max=${JSON.stringify(cylRotScaleWithHole.boundingBox.max)}`
    );
    const rotScaleAabbVol =
      (cylRotScaleWithHole.boundingBox.max[0] - cylRotScaleWithHole.boundingBox.min[0]) *
      (cylRotScaleWithHole.boundingBox.max[1] - cylRotScaleWithHole.boundingBox.min[1]) *
      (cylRotScaleWithHole.boundingBox.max[2] - cylRotScaleWithHole.boundingBox.min[2]);
    // P5-T129: the cross-hole is now cut via CSG from the real (rotated, scaled) cylinder instead of
    // re-building an AABB brick, so the volume must drop below the undrilled cylinder, not just the AABB.
    assert.ok(
      cylRotScaleWithHole.volume < rotScaleAabbVol - 1e-6 &&
        cylRotScaleWithHole.volume < cylRotScaleNoHole.volume - 1e-6,
      'Centered cut_hole after transformed cylinder must drill the through-hole inside preserved AABB'
    );
    for (let axis = 0; axis < 3; axis++) {
      assert.ok(
        Math.abs(cylRotScaleWithHole.boundingBox.min[axis] - cylRotScaleNoHole.boundingBox.min[axis]) < 1e-5 &&
          Math.abs(cylRotScaleWithHole.boundingBox.max[axis] - cylRotScaleNoHole.boundingBox.max[axis]) < 1e-5,
        'Centered cut_hole must preserve exact transformed bounding box extents'
      );
    }

    // 3. [polygon_prism, transform(translation), cut_hole] preserves translated bounds & cuts hole when aligned
    const hexTranslatedNoHole = evaluateFeatureTree(
      [
        {
          id: 'p1',
          name: 'Hex Prism',
          type: 'polygon_prism',
          params: { sides: 6, outer_radius: 0.01, height: 0.008, chamfer_radius: 0.0008 },
          enabled: true,
        },
        {
          id: 't3',
          name: 'Translate +X 50mm',
          type: 'transform',
          params: { translation: [0.05, 0, 0] },
          enabled: true,
        },
      ],
      'standard',
      steelDensity
    );
    const hexTranslatedOriginHole = evaluateFeatureTree(
      [
        {
          id: 'p1',
          name: 'Hex Prism',
          type: 'polygon_prism',
          params: { sides: 6, outer_radius: 0.01, height: 0.008, chamfer_radius: 0.0008 },
          enabled: true,
        },
        {
          id: 't3',
          name: 'Translate +X 50mm',
          type: 'transform',
          params: { translation: [0.05, 0, 0] },
          enabled: true,
        },
        {
          id: 'h3',
          name: 'Origin Hole',
          type: 'cut_hole',
          params: { position: [0, 0, 0], normal: [0, -1, 0], radius: 0.003, depth: 0.02 },
          enabled: true,
        },
      ],
      'standard',
      steelDensity
    );
    assert.ok(
      hexTranslatedOriginHole.boundingBox.min[0] > 0.039 &&
        hexTranslatedOriginHole.boundingBox.max[0] < 0.061 &&
        Math.abs(hexTranslatedOriginHole.centerOfMass[0] - 0.05) < 1e-4,
      `Translated polygon_prism after origin cut_hole must stay near X=0.05m`
    );

    const hexTranslatedAlignedHole = evaluateFeatureTree(
      [
        {
          id: 'p1',
          name: 'Hex Prism',
          type: 'polygon_prism',
          params: { sides: 6, outer_radius: 0.01, height: 0.008, chamfer_radius: 0.0008 },
          enabled: true,
        },
        {
          id: 't3',
          name: 'Translate +X 50mm',
          type: 'transform',
          params: { translation: [0.05, 0, 0] },
          enabled: true,
        },
        {
          id: 'h3b',
          name: 'Aligned Bore',
          type: 'cut_hole',
          // P5-T129: bore along the prism axis (local Z), as in the scene presets; a Y-normal hole is
          // now a real cross-hole cut via CSG instead of drilling an AABB brick.
          params: { position: [0.05, 0, 0], normal: [0, 0, -1], radius: 0.003, depth: 0.02 },
          enabled: true,
        },
      ],
      'standard',
      steelDensity
    );
    const hexAabbVol =
      (hexTranslatedAlignedHole.boundingBox.max[0] - hexTranslatedAlignedHole.boundingBox.min[0]) *
      (hexTranslatedAlignedHole.boundingBox.max[1] - hexTranslatedAlignedHole.boundingBox.min[1]) *
      (hexTranslatedAlignedHole.boundingBox.max[2] - hexTranslatedAlignedHole.boundingBox.min[2]);
    assert.ok(
      hexTranslatedAlignedHole.boundingBox.min[0] > 0.039 &&
        hexTranslatedAlignedHole.boundingBox.max[0] < 0.061 &&
        hexTranslatedAlignedHole.volume < hexAabbVol - 1e-8 &&
        hexTranslatedAlignedHole.eulerGenus >= 1,
      'Aligned cut_hole on translated polygon_prism must drill hole while preserving translated bbox'
    );

    for (let axis = 0; axis < 3; axis++) {
      assert.ok(
        Math.abs(hexTranslatedAlignedHole.boundingBox.min[axis] - hexTranslatedNoHole.boundingBox.min[axis]) < 1e-5 &&
          Math.abs(hexTranslatedAlignedHole.boundingBox.max[axis] - hexTranslatedNoHole.boundingBox.max[axis]) < 1e-5,
        'Aligned cut_hole must preserve exact translated polygon_prism bounding box extents'
      );
    }

    // 4. [polygon_prism, transform, cut_helical_groove(profile_type: 'v_thread')] must NOT revert to untransformed nut
    const hexTranslatedNonCircularGroove = evaluateFeatureTree(
      [
        {
          id: 'p2',
          name: 'Hex Prism',
          type: 'polygon_prism',
          params: { sides: 6, outer_radius: 0.01, height: 0.008, chamfer_radius: 0.0008 },
          enabled: true,
        },
        {
          id: 't4',
          name: 'Translate +X 50mm',
          type: 'transform',
          params: { translation: [0.05, 0, 0] },
          enabled: true,
        },
        {
          id: 'g1',
          name: 'Internal Thread',
          type: 'cut_helical_groove',
          params: {
            helix_radius: 0.005,
            groove_radius: 0.0008,
            pitch: 0.0015,
            profile_type: 'v_thread',
          },
          enabled: true,
        },
      ],
      'standard',
      steelDensity
    );
    assert.ok(
      hexTranslatedNonCircularGroove.boundingBox.min[0] > 0.039 &&
        hexTranslatedNonCircularGroove.boundingBox.max[0] < 0.061,
      'Non-circular cut_helical_groove after transformed polygon_prism must not revert to untransformed prism'
    );

    // 5. End-to-end MCP workflow: add_feature_primitive -> transform_part -> cut_hole
    let state: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };
    state = executeMcpToolOnEngineState(state, 'add_feature_primitive', {
      part_id: 'cyl_p5_t101',
      primitive_type: 'cylinder',
      params: { radius: 0.02, height: 0.06 },
      length_unit: 'm',
    }).nextState;
    state = executeMcpToolOnEngineState(state, 'transform_part', {
      part_id: 'cyl_p5_t101',
      translation: [0.1, 0, 0],
      scale: [1, 1.5, 1],
      length_unit: 'm',
    }).nextState;
    state = executeMcpToolOnEngineState(state, 'cut_hole', {
      part_id: 'cyl_p5_t101',
      position: [0.1, 0, 0],
      normal: [0, -1, 0],
      radius: 0.005,
      depth: 0.1,
      length_unit: 'm',
    }).nextState;
    const mcpPart = state.parts.find((p) => p.id === 'cyl_p5_t101')!;
    assert.ok(
      mcpPart.mesh.boundingBox.min[0] > 0.079 &&
        mcpPart.mesh.boundingBox.max[0] < 0.121 &&
        mcpPart.mesh.boundingBox.max[1] > 0.044 &&
        mcpPart.mesh.eulerGenus >= 1,
      `MCP transform_part -> cut_hole must preserve translation/scale and drill hole, got bbox=${JSON.stringify(mcpPart.mesh.boundingBox)}`
    );
  });

  it('verifies P5-T105: docs/MCP_API_REFERENCE.md §44 sculpt_stroke and §45 subdivide_mesh match Rust mod.rs schemas 1:1', () => {
    const modRs = fs.readFileSync(
      path.resolve(process.cwd(), 'crates/mcp-cad-server/src/tools/mod.rs'),
      'utf8'
    );
    const apiRef = fs.readFileSync(
      path.resolve(process.cwd(), 'docs/MCP_API_REFERENCE.md'),
      'utf8'
    );

    const extractRustToolSchema = (
      toolName: string
    ): { properties: Record<string, any>; required: string[] } => {
      const marker = `name: "${toolName}".to_string(),`;
      const start = modRs.indexOf(marker);
      assert.ok(start !== -1, `Could not locate '${toolName}' in mod.rs`);
      const schemaIdx = modRs.indexOf('input_schema: json!({', start);
      assert.ok(schemaIdx !== -1, `Could not locate input_schema for '${toolName}'`);
      const jsonStart = modRs.indexOf('{', schemaIdx);
      let depth = 0;
      let inStr = false;
      let escaped = false;
      let jsonEnd = -1;
      for (let i = jsonStart; i < modRs.length; i++) {
        const ch = modRs[i];
        if (inStr) {
          if (escaped) {
            escaped = false;
          } else if (ch === '\\') {
            escaped = true;
          } else if (ch === '"') {
            inStr = false;
          }
          continue;
        }
        if (ch === '"') {
          inStr = true;
        } else if (ch === '{') {
          depth++;
        } else if (ch === '}') {
          depth--;
          if (depth === 0) {
            jsonEnd = i + 1;
            break;
          }
        }
      }
      assert.ok(jsonEnd > jsonStart, `Unbalanced json! block for '${toolName}'`);
      const parsed = JSON.parse(modRs.slice(jsonStart, jsonEnd)) as {
        properties?: Record<string, any>;
        required?: string[];
      };
      return {
        properties: parsed.properties ?? {},
        required: parsed.required ?? [],
      };
    };

    const splitRow = (line: string): string[] => {
      const inner = line.trim().replace(/^\|/, '').replace(/\|$/, '');
      const cells: string[] = [];
      let buf = '';
      for (let i = 0; i < inner.length; i++) {
        if (inner[i] === '\\' && inner[i + 1] === '|') {
          buf += '|';
          i++;
        } else if (inner[i] === '|') {
          cells.push(buf.trim());
          buf = '';
        } else {
          buf += inner[i];
        }
      }
      cells.push(buf.trim());
      return cells;
    };

    const verifyDocSection = (
      toolName: string,
      heading: string,
      nextHeading: string | null,
      expectedCount: number
    ) => {
      const schema = extractRustToolSchema(toolName);
      const propKeys = Object.keys(schema.properties);
      assert.equal(
        propKeys.length,
        expectedCount,
        `Expected ${expectedCount} schema properties in mod.rs '${toolName}', got ${propKeys.length}`
      );

      const start = apiRef.indexOf(heading);
      assert.ok(start !== -1, `Missing '${heading}' in docs/MCP_API_REFERENCE.md`);
      const end = nextHeading ? apiRef.indexOf(nextHeading, start) : apiRef.length;
      assert.ok(end > start, `Could not isolate '${heading}'`);
      const section = apiRef.slice(start, end);

      const headerIdx = section.indexOf('#### Входные параметры');
      assert.ok(headerIdx !== -1, `Missing '#### Входные параметры' in '${heading}'`);
      const tableLines = section
        .slice(headerIdx)
        .split('\n')
        .filter((l) => l.trim().startsWith('|'));
      const rows = new Map<string, { type: string; required: string; desc: string }>();
      for (const line of tableLines.slice(2)) {
        const cols = splitRow(line);
        assert.equal(cols.length, 4, `Expected 4 columns in '${heading}' row: ${line}`);
        const names = Array.from(cols[0].matchAll(/`([a-z0-9_]+)`/g), (m) => m[1]);
        assert.equal(names.length, 1, `Expected 1 param in row: ${cols[0]}`);
        rows.set(names[0], { type: cols[1], required: cols[2], desc: cols[3] });
      }

      assert.equal(rows.size, propKeys.length, `Row count mismatch in '${heading}'`);
      for (const key of propKeys) {
        assert.ok(rows.has(key), `Missing parameter '${key}' in '${heading}'`);
        const isReq = schema.required.includes(key);
        const reqCell = rows.get(key)!.required;
        if (isReq) {
          assert.ok(reqCell.includes('Да'), `Expected '${key}' required in '${heading}'`);
        } else {
          assert.equal(reqCell, 'Нет', `Expected '${key}' optional in '${heading}'`);
        }
      }

      const jsonMatch = section.match(/```json\n([\s\S]*?)\n```/);
      assert.ok(jsonMatch, `Missing JSON request example in '${heading}'`);
      const parsed = JSON.parse(jsonMatch[1]) as {
        jsonrpc: string;
        method: string;
        params: { name: string; arguments: Record<string, unknown> };
      };
      assert.equal(parsed.jsonrpc, '2.0');
      assert.equal(parsed.method, 'tools/call');
      assert.equal(parsed.params.name, toolName);
      for (const argKey of Object.keys(parsed.params.arguments)) {
        assert.ok(
          Object.prototype.hasOwnProperty.call(schema.properties, argKey),
          `Example for '${toolName}' uses unknown parameter '${argKey}'`
        );
      }
    };

    verifyDocSection('sculpt_stroke', '### 44. `sculpt_stroke`', '### 45. `subdivide_mesh`', 21);
    verifyDocSection('subdivide_mesh', '### 45. `subdivide_mesh`', null, 4);
  });

  it('verifies P5-T108: normalizeMaterialSpec and define_material strictly validate name and all Phase 5 optional parameters (including shadowed aliases) in parity with Rust P5-T60', () => {
    const baseRaw = {
      id: 'p5_t108_mat',
      young_modulus_gpa: 210,
      poisson_ratio: 0.3,
      yield_strength_mpa: 350,
      density_kg_m3: 7850,
    };

    // 1. normalizeMaterialSpec rejects non-string, empty, or whitespace `name`
    for (const badName of ['', '   ', '\t\n', 123, true, false, {}, []] as unknown[]) {
      const badNameSpec = normalizeMaterialSpec({
        ...baseRaw,
        name: badName,
      } as Record<string, unknown>);
      const val = validateMaterialSpec(badNameSpec);
      assert.equal(
        val.valid,
        false,
        `Expected normalizeMaterialSpec to reject name=${JSON.stringify(badName)}`
      );
      assert.ok(
        val.errors.some((e) => e.includes('name')),
        `Expected name error for ${JSON.stringify(badName)}, got: ${val.errors.join('; ')}`
      );
      assert.throws(() => assertValidMaterialSpec(badNameSpec), /name/);
    }

    // 2. normalizeMaterialSpec falls back to id when name is null/undefined and trims valid name
    const nullNameSpec = normalizeMaterialSpec({ ...baseRaw, name: null } as Record<string, unknown>);
    assert.equal(validateMaterialSpec(nullNameSpec).valid, true);
    assert.equal(nullNameSpec.name, 'p5_t108_mat');

    const trimmedNameSpec = normalizeMaterialSpec({ ...baseRaw, name: '  Alloy P5-T108  ' });
    assert.equal(validateMaterialSpec(trimmedNameSpec).valid, true);
    assert.equal(trimmedNameSpec.name, 'Alloy P5-T108');

    // 3. normalizeMaterialSpec rejects invalid non-null values across ALL Phase 5 optional numeric fields
    const phase5FieldExpectations: Array<[string, RegExp]> = [
      ['ultimateStrengthPa', /ultimateStrengthPa/],
      ['ultimate_strength_pa', /ultimateStrengthPa/],
      ['ultimate_strength_mpa', /ultimateStrengthPa/],
      ['hardeningModulusPa', /hardeningModulusPa/],
      ['hardening_modulus_pa', /hardeningModulusPa/],
      ['hardening_modulus_gpa', /hardeningModulusPa/],
      ['fractureStrain', /fractureStrain/],
      ['fracture_strain', /fractureStrain/],
      ['fractureEnergyJM2', /fractureEnergyJM2/],
      ['fracture_energy_j_m2', /fractureEnergyJM2/],
      ['frictionCoeff', /frictionCoeff/],
      ['friction_coeff', /frictionCoeff/],
    ];
    const invalidTokens: unknown[] = ['', '   ', 'abc', true, false, {}, [], Number.NaN, Number.POSITIVE_INFINITY];

    for (const [field, errorPattern] of phase5FieldExpectations) {
      for (const badVal of invalidTokens) {
        const spec = normalizeMaterialSpec({
          ...baseRaw,
          [field]: badVal,
        });
        const res = validateMaterialSpec(spec);
        assert.equal(
          res.valid,
          false,
          `Expected normalizeMaterialSpec to reject ${field}=${JSON.stringify(badVal)}`
        );
        assert.throws(() => assertValidMaterialSpec(spec), errorPattern);
      }
    }

    // 4. normalizeMaterialSpec rejects shadowed aliases with invalid non-null types
    const shadowedCases: Array<[Record<string, unknown>, RegExp]> = [
      [{ ultimateStrengthPa: 650e6, ultimate_strength_pa: '' }, /ultimateStrengthPa/],
      [{ ultimate_strength_pa: 650e6, ultimate_strength_mpa: true }, /ultimateStrengthPa/],
      [{ hardeningModulusPa: 2.0e9, hardening_modulus_pa: {} }, /hardeningModulusPa/],
      [{ hardening_modulus_pa: 1.5e9, hardening_modulus_gpa: 'bad' }, /hardeningModulusPa/],
      [{ fractureStrain: 0.18, fracture_strain: false }, /fractureStrain/],
      [{ fractureEnergyJM2: 45_000, fracture_energy_j_m2: '   ' }, /fractureEnergyJM2/],
      [{ frictionCoeff: 0.25, friction_coeff: [] }, /frictionCoeff/],
      [{ failureMode: 'ductile', failure_mode: 123 }, /failureMode/],
    ];
    for (const [overrideFields, errorPattern] of shadowedCases) {
      const spec = normalizeMaterialSpec({
        ...baseRaw,
        ...overrideFields,
      });
      assert.equal(
        validateMaterialSpec(spec).valid,
        false,
        `Expected shadowed invalid alias ${JSON.stringify(overrideFields)} to fail`
      );
      assert.throws(() => assertValidMaterialSpec(spec), errorPattern);
    }

    const makeBaseState = (): EngineStateSnapshot => ({
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    });

    // 5. TS define_material rejects non-string and empty/whitespace `name` without mutating state
    for (const badName of [123, true, false, {}, []]) {
      const state = makeBaseState();
      const beforeCount = state.materials.length;
      assert.throws(
        () =>
          executeMcpToolOnEngineState(state, 'define_material', {
            ...baseRaw,
            name: badName,
          }),
        /Invalid 'name': must be a string/
      );
      assert.equal(state.materials.length, beforeCount);
    }
    for (const emptyName of ['', '   ', '\t\n']) {
      const state = makeBaseState();
      const beforeCount = state.materials.length;
      assert.throws(
        () =>
          executeMcpToolOnEngineState(state, 'define_material', {
            ...baseRaw,
            name: emptyName,
          }),
        /Invalid 'name': cannot be empty/
      );
      assert.equal(state.materials.length, beforeCount);
    }

    // 6. TS define_material accepts null/undefined name (falls back to id) and trims valid string name
    const nullNameRes = executeMcpToolOnEngineState(makeBaseState(), 'define_material', {
      ...baseRaw,
      id: 'p5_t108_null_name',
      name: null,
      ultimate_strength_pa: null,
      ultimate_strength_mpa: null,
      hardening_modulus_pa: null,
      hardening_modulus_gpa: null,
      fracture_strain: null,
      fracture_energy_j_m2: null,
      friction_coeff: null,
      failure_mode: null,
    });
    assert.equal(nullNameRes.response.status, 'defined');
    const storedNull = nullNameRes.nextState.materials.find((m) => m.id === 'p5_t108_null_name');
    assert.equal(storedNull?.name, 'p5_t108_null_name');

    const trimmedNameRes = executeMcpToolOnEngineState(makeBaseState(), 'define_material', {
      ...baseRaw,
      id: 'p5_t108_trimmed_name',
      name: '  Custom Alloy P5-T108  ',
    });
    const storedTrimmed = trimmedNameRes.nextState.materials.find((m) => m.id === 'p5_t108_trimmed_name');
    assert.equal(storedTrimmed?.name, 'Custom Alloy P5-T108');

    // 7. TS define_material rejects invalid non-null Phase 5 parameters and shadowed aliases without mutating state
    const badDispatcherPayloads: Array<[Record<string, unknown>, RegExp]> = [
      [{ ultimate_strength_pa: '' }, /ultimateStrengthPa/],
      [{ ultimate_strength_mpa: true }, /ultimateStrengthPa/],
      [{ ultimate_strength_pa: 650e6, ultimate_strength_mpa: 'bad' }, /ultimateStrengthPa/],
      [{ hardening_modulus_pa: '' }, /hardeningModulusPa/],
      [{ hardening_modulus_pa: {} }, /hardeningModulusPa/],
      [{ hardening_modulus_pa: 1.5e9, hardening_modulus_gpa: true }, /hardeningModulusPa/],
      [{ fracture_strain: '' }, /fractureStrain/],
      [{ fracture_strain: false }, /fractureStrain/],
      [{ fracture_energy_j_m2: '' }, /fractureEnergyJM2/],
      [{ fracture_energy_j_m2: {} }, /fractureEnergyJM2/],
      [{ friction_coeff: '' }, /frictionCoeff/],
      [{ friction_coeff: true }, /frictionCoeff/],
      [{ friction_coeff: {} }, /frictionCoeff/],
      [{ failure_mode: 123 }, /failureMode/],
    ];
    for (const [overrideFields, errorPattern] of badDispatcherPayloads) {
      const state = makeBaseState();
      const beforeCount = state.materials.length;
      assert.throws(
        () =>
          executeMcpToolOnEngineState(state, 'define_material', {
            ...baseRaw,
            ...overrideFields,
          }),
        errorPattern,
        `Expected define_material to reject ${JSON.stringify(overrideFields)}`
      );
      assert.equal(state.materials.length, beforeCount);
    }
  });

  it('verifies P5-T112: R3 preserves boolean_difference with params.tool_mesh when cut_hole is present and getBaseBoundingHalfExtents computes real AABBs', () => {
    // 1. R3 must preserve boolean_difference that carries a real params.tool_mesh even when cut_hole is present
    const cutterMesh = createBoxMesh(0.03, 0.06, 0.02, 7850);
    const dagWithRealToolAndHole = [
      {
        id: 'base_box',
        name: 'Base Block',
        type: 'box' as const,
        params: { width: 0.12, height: 0.06, depth: 0.08 },
        enabled: true,
      },
      {
        id: 'real_csg_diff',
        name: 'Real CSG Slot Cut',
        type: 'boolean_difference' as const,
        params: { tool_part_id: 'slot_cutter', tool_mesh: cutterMesh },
        enabled: true,
      },
      {
        id: 'side_hole',
        name: 'Side Bore',
        type: 'cut_hole' as const,
        params: { position: [0.035, 0, 0], normal: [0, -1, 0], radius: 0.006, depth: 0.06 },
        enabled: true,
      },
    ];

    const reportRealOnly = optimizeCadFeatureTree(
      'p5_t112_real_csg',
      'Real CSG + Hole',
      dagWithRealToolAndHole,
      'standard',
      7850
    );
    const preservedDiff = reportRealOnly.bestPlan.dag.find((n) => n.id === 'real_csg_diff');
    assert.ok(preservedDiff, 'R3 must keep boolean_difference with real params.tool_mesh');
    assert.ok(preservedDiff.params.tool_mesh.vertices instanceof Float32Array);
    assert.ok(preservedDiff.params.tool_mesh.indices instanceof Uint32Array);
    assert.equal(reportRealOnly.bestPlan.dag.length, 3);
    assert.equal(reportRealOnly.invariantCheck.volumeDeltaPct, 0);
    assert.equal(reportRealOnly.invariantCheck.genusAfter, reportRealOnly.invariantCheck.genusBefore);
    assert.equal(
      reportRealOnly.invariantCheck.watertightAfter,
      reportRealOnly.invariantCheck.watertightBefore
    );

    // 2. When both a marker boolean_difference (no tool_mesh) and a real one exist with cut_holes,
    // R3 drops ONLY the marker and keeps the real boolean_difference
    const dagMixed = [
      {
        id: 'base_box',
        name: 'Base Block',
        type: 'box' as const,
        params: { width: 0.14, height: 0.06, depth: 0.08 },
        enabled: true,
      },
      {
        id: 'marker_csg_diff',
        name: 'Marker CSG (no tool_mesh)',
        type: 'boolean_difference' as const,
        params: { tool_part_id: 'legacy_marker' },
        enabled: true,
      },
      {
        id: 'real_csg_diff',
        name: 'Real CSG Slot Cut',
        type: 'boolean_difference' as const,
        params: { tool_part_id: 'slot_cutter', tool_mesh: cutterMesh },
        enabled: true,
      },
      {
        id: 'hole_left',
        name: 'Left Bore',
        type: 'cut_hole' as const,
        params: { position: [-0.04, 0, 0], normal: [0, -1, 0], radius: 0.006, depth: 0.06 },
        enabled: true,
      },
      {
        id: 'hole_right',
        name: 'Right Bore',
        type: 'cut_hole' as const,
        params: { position: [0.04, 0, 0], normal: [0, -1, 0], radius: 0.006, depth: 0.06 },
        enabled: true,
      },
    ];
    const reportMixed = optimizeCadFeatureTree(
      'p5_t112_mixed_csg',
      'Mixed CSG + Holes',
      dagMixed,
      'standard',
      7850
    );
    assert.equal(
      reportMixed.bestPlan.dag.some((n) => n.id === 'marker_csg_diff'),
      false,
      'Marker boolean_difference without tool_mesh should still be eliminated by R3'
    );
    assert.equal(
      reportMixed.bestPlan.dag.some((n) => n.id === 'real_csg_diff'),
      true,
      'Real boolean_difference with tool_mesh must be preserved in mixed DAG'
    );
    const r3Rule = reportMixed.bestPlan.appliedRules.find(
      (r) => r.ruleId === 'R3_DEMORGAN_CSG_BATCH'
    );
    assert.ok(r3Rule);
    assert.equal(r3Rule.nodesRemoved, 1);
    assert.equal(reportMixed.invariantCheck.volumeDeltaPct, 0);

    // 3. Direct unit checks for getBaseBoundingHalfExtents on stl_import and all parametric types
    const largeStlRaw = createBoxMesh(0.84, 0.2, 0.7, 7850);
    const largeStlMesh = parseStlBuffer(exportMeshToStlBinary(largeStlRaw, 'p5_t112_large_stl'), 7850, 1.0);
    const stlExtents = getBaseBoundingHalfExtents({
      id: 'stl_1',
      name: 'Large STL',
      type: 'stl_import',
      params: { mesh: largeStlMesh },
      enabled: true,
    });
    assert.ok(Math.abs(stlExtents[0] - 0.42) < 1e-5);
    assert.ok(Math.abs(stlExtents[1] - 0.1) < 1e-5);
    assert.ok(Math.abs(stlExtents[2] - 0.35) < 1e-5);

    const shiftedStlExtents = getBaseBoundingHalfExtents({
      id: 'stl_shifted',
      name: 'Shifted STL',
      type: 'stl_import',
      params: { mesh: { boundingBox: { min: [0.1, -0.1, 0.1], max: [0.9, 0.1, 0.8] } } },
      enabled: true,
    });
    assert.deepEqual(shiftedStlExtents, [0.9, 0.1, 0.8]);

    const vertsOnlyStlExtents = getBaseBoundingHalfExtents({
      id: 'stl_verts',
      name: 'Verts-only STL',
      type: 'stl_import',
      params: { mesh: { vertices: new Float32Array([-0.6, -0.2, -0.4, 0.5, 0.3, 0.55]) } },
      enabled: true,
    });
    assert.ok(Math.abs(vertsOnlyStlExtents[0] - 0.6) < 1e-5);
    assert.ok(Math.abs(vertsOnlyStlExtents[1] - 0.3) < 1e-5);
    assert.ok(Math.abs(vertsOnlyStlExtents[2] - 0.55) < 1e-5);

    assert.deepEqual(
      getBaseBoundingHalfExtents({
        id: 'stl_empty',
        name: 'Empty STL',
        type: 'stl_import',
        params: {},
        enabled: true,
      }),
      [0.25, 0.25, 0.25]
    );

    assert.deepEqual(
      getBaseBoundingHalfExtents({
        id: 'cone_1',
        name: 'Large Cone',
        type: 'cone',
        params: { radius_bottom: 0.42, radius_top: 0.15, height: 0.8 },
        enabled: true,
      }),
      [0.42, 0.4, 0.42]
    );

    assert.deepEqual(
      getBaseBoundingHalfExtents({
        id: 'revolve_1',
        name: 'Large Revolve',
        type: 'revolve',
        params: {
          profile: [
            [0.45, -0.35],
            [0.45, 0.35],
          ],
          angle_deg: 360,
        },
        enabled: true,
      }),
      [0.45, 0.45, 0.35]
    );

    assert.deepEqual(
      getBaseBoundingHalfExtents({
        id: 'revolve_bulb',
        name: 'Large Bulb Revolve',
        type: 'revolve',
        params: { bulb_diameter: 0.8, total_height: 0.7 },
        enabled: true,
      }),
      [0.4, 0.4, 0.35]
    );

    const gearExtents = getBaseBoundingHalfExtents({
      id: 'gear_1',
      name: 'Large Gear',
      type: 'spur_gear',
      params: {
        teeth: 40,
        module: 20,
        face_width: 0.6,
        bore_diameter: 0.05,
        hub_diameter: 0.2,
        hub_length: 0.1,
      },
      enabled: true,
    });
    assert.ok(Math.abs(gearExtents[0] - 0.42) < 1e-9);
    assert.ok(Math.abs(gearExtents[1] - 0.42) < 1e-9);
    assert.ok(Math.abs(gearExtents[2] - 0.4) < 1e-9);

    const rimExtents = getBaseBoundingHalfExtents({
      id: 'rim_1',
      name: 'Large Rim',
      type: 'wheel_rim',
      params: { rim_diameter: 0.7, rim_width: 0.65 },
      enabled: true,
    });
    assert.ok(Math.abs(rimExtents[0] - 0.378) < 1e-9);
    assert.ok(Math.abs(rimExtents[1] - 0.378) < 1e-9);
    assert.ok(Math.abs(rimExtents[2] - 0.325) < 1e-9);

    const helixExtents = getBaseBoundingHalfExtents({
      id: 'helix_1',
      name: 'Large Helix',
      type: 'helix',
      params: { helix_radius: 0.36, wire_radius: 0.02, pitch: 0.2, height: 0.8 },
      enabled: true,
    });
    assert.ok(Math.abs(helixExtents[0] - 0.38) < 1e-9);
    assert.ok(Math.abs(helixExtents[1] - 0.42) < 1e-9);
    assert.ok(Math.abs(helixExtents[2] - 0.38) < 1e-9);

    // 4. End-to-end optimizeCadFeatureTree must NOT cull valid cut_holes (> 0.27m from origin)
    // on large (> 0.5m) stl_import / cone / revolve / spur_gear / wheel_rim / helix parts,
    // while still culling genuinely out-of-bounds holes.
    const stlLargeHoleReport = optimizeCadFeatureTree(
      'p5_t112_stl_large',
      'Large STL + Valid & OOB Holes',
      [
        {
          id: 'stl_root',
          name: 'Large STL',
          type: 'stl_import',
          params: { mesh: largeStlMesh },
          enabled: true,
        },
        {
          id: 'valid_hole',
          name: 'Valid Bore (>0.25m)',
          type: 'cut_hole',
          params: { position: [0.34, 0, 0.29], normal: [0, -1, 0], radius: 0.015, depth: 0.2 },
          enabled: true,
        },
        {
          id: 'oob_hole',
          name: 'Out-of-Bounds Bore',
          type: 'cut_hole',
          params: { position: [0.85, 0, 0], normal: [0, -1, 0], radius: 0.01, depth: 0.2 },
          enabled: true,
        },
      ],
      'standard',
      7850
    );
    assert.equal(
      stlLargeHoleReport.bestPlan.dag.some((n) => n.id === 'valid_hole'),
      true,
      'Valid hole at [0.34, 0, 0.29] on 0.84x0.7m STL must NOT be culled by R2'
    );
    assert.equal(
      stlLargeHoleReport.bestPlan.dag.some((n) => n.id === 'oob_hole'),
      false,
      'Genuinely out-of-bounds hole at [0.85, 0, 0] must still be culled by R2'
    );
    assert.equal(stlLargeHoleReport.invariantCheck.volumeDeltaPct, 0);

    const largeParametricCases: Array<{
      id: string;
      root: {
        id: string;
        name: string;
        type: 'cone' | 'revolve' | 'spur_gear' | 'wheel_rim' | 'helix';
        params: Record<string, unknown>;
        enabled: true;
      };
      holePos: [number, number, number];
    }> = [
      {
        id: 'cone',
        root: {
          id: 'large_cone',
          name: 'Large Cone',
          type: 'cone',
          params: { radius_bottom: 0.42, radius_top: 0.15, height: 0.8 },
          enabled: true,
        },
        holePos: [0.34, 0, 0.32],
      },
      {
        id: 'revolve',
        root: {
          id: 'large_revolve',
          name: 'Large Revolve',
          type: 'revolve',
          params: {
            profile: [
              [0.45, -0.35],
              [0.45, 0.35],
            ],
            angle_deg: 360,
          },
          enabled: true,
        },
        holePos: [0.35, 0, 0.3],
      },
      {
        id: 'spur_gear',
        root: {
          id: 'large_gear',
          name: 'Large Spur Gear',
          type: 'spur_gear',
          params: {
            teeth: 40,
            module: 20,
            face_width: 0.7,
            bore_diameter: 0.05,
            hub_diameter: 0.2,
            hub_length: 0,
          },
          enabled: true,
        },
        holePos: [0.34, 0, 0.3],
      },
      {
        id: 'wheel_rim',
        root: {
          id: 'large_rim',
          name: 'Large Wheel Rim',
          type: 'wheel_rim',
          params: { rim_diameter: 0.7, rim_width: 0.65 },
          enabled: true,
        },
        holePos: [0.32, 0, 0.29],
      },
      {
        id: 'helix',
        root: {
          id: 'large_helix',
          name: 'Large Helix',
          type: 'helix',
          params: { helix_radius: 0.36, wire_radius: 0.02, pitch: 0.2, height: 0.8 },
          enabled: true,
        },
        holePos: [0.32, 0, 0.3],
      },
    ];

    for (const testCase of largeParametricCases) {
      const rep = optimizeCadFeatureTree(
        `p5_t112_${testCase.id}`,
        `Large ${testCase.id}`,
        [
          testCase.root,
          {
            id: 'valid_hole',
            name: 'Valid Hole (>0.25m)',
            type: 'cut_hole',
            params: {
              position: testCase.holePos,
              normal: [0, -1, 0],
              radius: 0.015,
              depth: 0.8,
            },
            enabled: true,
          },
        ],
        'standard',
        7850
      );
      assert.equal(
        rep.bestPlan.dag.some((n) => n.id === 'valid_hole'),
        true,
        `Valid hole on large ${testCase.id} must NOT be culled by R2`
      );
      assert.equal(
        rep.bestPlan.appliedRules.some((r) => r.ruleId === 'R2_AABB_DEAD_OP_CULLING'),
        false,
        `R2_AABB_DEAD_OP_CULLING must not fire on valid hole for large ${testCase.id}`
      );
      assert.equal(rep.invariantCheck.volumeDeltaPct, 0);
    }
  });

  it('verifies P5-T113: optimizeCadFeatureTree evaluates equivalenceVerified by preserving watertightness relative to meshBefore', () => {
    // 1. Direct contract of isEquivalenceVerified across all watertightness transitions
    assert.equal(
      isEquivalenceVerified(
        { isWatertight: true, eulerGenus: 0 },
        { isWatertight: true, eulerGenus: 0 },
        0.0
      ),
      true
    );
    assert.equal(
      isEquivalenceVerified(
        { isWatertight: true, eulerGenus: 0 },
        { isWatertight: false, eulerGenus: 0 },
        0.0
      ),
      false,
      'Regression from watertight=true to watertight=false must fail equivalenceVerified'
    );
    assert.equal(
      isEquivalenceVerified(
        { isWatertight: false, eulerGenus: 1 },
        { isWatertight: false, eulerGenus: 1 },
        0.0
      ),
      true,
      'Non-watertight BSP input preserved as non-watertight with matching genus/volume must pass'
    );
    assert.equal(
      isEquivalenceVerified(
        { isWatertight: false, eulerGenus: 1 },
        { isWatertight: true, eulerGenus: 1 },
        0.0
      ),
      true,
      'Improvement from watertight=false to watertight=true must pass'
    );
    assert.equal(
      isEquivalenceVerified(
        { isWatertight: false, eulerGenus: 0 },
        { isWatertight: false, eulerGenus: 1 },
        0.0
      ),
      false
    );
    assert.equal(
      isEquivalenceVerified(
        { isWatertight: false, eulerGenus: 0 },
        { isWatertight: false, eulerGenus: 0 },
        2.0
      ),
      false
    );

    // 2. End-to-end optimizeCadFeatureTree on boolean_difference + transforms (BSP CSG input)
    const cutter = createBoxMesh(0.03, 0.03, 0.08, 7850);
    const csgDag = [
      {
        id: 'base_box',
        name: 'Base Box',
        type: 'box' as const,
        params: { width: 0.1, height: 0.06, depth: 0.04 },
        enabled: true,
      },
      {
        id: 'csg_diff',
        name: 'Cut Slot',
        type: 'boolean_difference' as const,
        params: { tool_part_id: 'slot_cutter', tool_mesh: cutter },
        enabled: true,
      },
      {
        id: 'tr_1',
        name: 'Shift +12mm X',
        type: 'transform' as const,
        params: { translation: [0.012, 0, 0], rotation_deg: [0, 0, 0], scale: [1, 1, 1] },
        enabled: true,
      },
      {
        id: 'tr_2',
        name: 'Shift -12mm X',
        type: 'transform' as const,
        params: { translation: [-0.012, 0, 0], rotation_deg: [0, 0, 0], scale: [1, 1, 1] },
        enabled: true,
      },
    ];
    const csgReport = optimizeCadFeatureTree(
      'p5_t113_csg_part',
      'P5-T113 CSG + Transform',
      csgDag,
      'standard',
      7850
    );
    assert.ok(
      csgReport.bestPlan.appliedRules.some((r) => r.ruleId === 'R1_TRANSFORM_FUSION'),
      'R1 must fuse inverse transforms after boolean_difference'
    );
    assert.equal(csgReport.invariantCheck.volumeDeltaPct, 0);
    assert.equal(
      csgReport.invariantCheck.genusAfter,
      csgReport.invariantCheck.genusBefore
    );
    assert.equal(csgReport.invariantCheck.watertightBefore, false);
    assert.equal(csgReport.invariantCheck.watertightAfter, false);
    assert.equal(
      csgReport.invariantCheck.equivalenceVerified,
      true,
      'equivalenceVerified must be true when BSP CSG watertightness is preserved relative to meshBefore'
    );
  });

  it('verifies P5-T114: evaluateJointLimitStatusTS / analyzeMechanism handles prismatic motorLinearSpeedMs, reversed [max, min] limits, and non-finite/malformed limits', () => {
    const baseBox = createBoxMesh(0.05, 0.05, 0.05, 7850);
    const makePart = (id: string, position: [number, number, number] = [0, 0, 0], rotation: [number, number, number] = [0, 0, 0]) => ({
      id,
      name: id,
      materialId: 'steel_1045',
      dag: [],
      mesh: baseBox,
      visible: true,
      isFixed: false,
      position,
      rotation,
      scale: [1, 1, 1] as [number, number, number],
    });

    // 1. Live-Sync mapped prismatic joint (motorSpeedRpm === 0, motorLinearSpeedMs === 0.5) at max stop
    const [liveSliderJoint] = mapRustJointsToWebStudio([
      {
        id: 'j_live_prism',
        joint_type: 'Prismatic',
        part_a: 'ground',
        part_b: 'slider_live',
        anchor_a_m: [0, 0, 0],
        anchor_b_m: [0, 0, 0],
        axis: [1, 0, 0],
        limits: [-0.1, 0.2],
        motor_target_velocity: 0.5,
        motor_max_force: 100,
      },
    ]);
    assert.equal(liveSliderJoint.motorSpeedRpm, 0);
    assert.equal(liveSliderJoint.motorLinearSpeedMs, 0.5);
    assert.equal(liveSliderJoint.motorEnabled, true);

    const repLiveAtMax = analyzeMechanism([makePart('slider_live', [0.2, 0, 0])], [liveSliderJoint]);
    assert.equal(repLiveAtMax.joints_at_limits.length, 1);
    assert.equal(repLiveAtMax.joints_at_limits[0].boundary, 'max');
    assert.equal(repLiveAtMax.joints_at_limits[0].motor_blocked, true);

    // Reversing motorLinearSpeedMs away from max stop clears motor_blocked; at min stop blocks again
    const repLiveMaxReverse = analyzeMechanism(
      [makePart('slider_live', [0.2, 0, 0])],
      [{ ...liveSliderJoint, motorLinearSpeedMs: -0.5 }]
    );
    assert.equal(repLiveMaxReverse.joints_at_limits[0].boundary, 'max');
    assert.equal(repLiveMaxReverse.joints_at_limits[0].motor_blocked, false);

    const repLiveAtMin = analyzeMechanism(
      [makePart('slider_live', [-0.1, 0, 0])],
      [{ ...liveSliderJoint, motorLinearSpeedMs: -0.5 }]
    );
    assert.equal(repLiveAtMin.joints_at_limits[0].boundary, 'min');
    assert.equal(repLiveAtMin.joints_at_limits[0].motor_blocked, true);

    // 2. Priority of motorLinearSpeedMs over stale motorSpeedRpm and fallback to motorSpeedRpm when linear speed is 0/unset
    const repLinearOverridesRpm = analyzeMechanism(
      [makePart('slider_live', [0.2, 0, 0])],
      [{ ...liveSliderJoint, motorLinearSpeedMs: 0.5, motorSpeedRpm: -10 }]
    );
    assert.equal(repLinearOverridesRpm.joints_at_limits[0].motor_blocked, true);

    const repRpmFallback = analyzeMechanism(
      [makePart('slider_live', [0.2, 0, 0])],
      [{ ...liveSliderJoint, motorLinearSpeedMs: 0, motorSpeedRpm: 10 }]
    );
    assert.equal(repRpmFallback.joints_at_limits[0].motor_blocked, true);

    const repHoldingZero = analyzeMechanism(
      [makePart('slider_live', [0.2, 0, 0])],
      [{ ...liveSliderJoint, motorLinearSpeedMs: 0, motorSpeedRpm: 0, motorEnabled: true }]
    );
    assert.equal(repHoldingZero.joints_at_limits[0].motor_blocked, false);

    // 3. Reversed tuple limits [max, min] for prismatic and revolute normalize to [min, max]
    const reversedPrismJoint = {
      ...liveSliderJoint,
      id: 'j_rev_order_prism',
      limits: [0.3, -0.15] as [number, number],
    };
    const repRevOrderInside = analyzeMechanism(
      [makePart('slider_live', [0.05, 0, 0])],
      [reversedPrismJoint]
    );
    assert.deepEqual(repRevOrderInside.joints_at_limits, []);

    const repRevOrderMax = analyzeMechanism(
      [makePart('slider_live', [0.3, 0, 0])],
      [reversedPrismJoint]
    );
    assert.equal(repRevOrderMax.joints_at_limits.length, 1);
    assert.equal(repRevOrderMax.joints_at_limits[0].boundary, 'max');
    assert.deepEqual(repRevOrderMax.joints_at_limits[0].limits, [-0.15, 0.3]);
    assert.equal(repRevOrderMax.joints_at_limits[0].motor_blocked, true);

    const repRevOrderMin = analyzeMechanism(
      [makePart('slider_live', [-0.15, 0, 0])],
      [{ ...reversedPrismJoint, motorLinearSpeedMs: -0.5 }]
    );
    assert.equal(repRevOrderMin.joints_at_limits.length, 1);
    assert.equal(repRevOrderMin.joints_at_limits[0].boundary, 'min');
    assert.deepEqual(repRevOrderMin.joints_at_limits[0].limits, [-0.15, 0.3]);
    assert.equal(repRevOrderMin.joints_at_limits[0].motor_blocked, true);

    const reversedRevoluteJoint = {
      id: 'j_rev_order_rot',
      name: 'j_rev_order_rot',
      type: 'revolute' as const,
      partA: 'ground',
      partB: 'rotor_p5_t114',
      anchor: [0, 0, 0] as [number, number, number],
      axis: [0, 0, 1] as [number, number, number],
      limits: [Math.PI / 3, -Math.PI / 6] as [number, number],
      motorSpeedRpm: 10,
      motorTorqueNm: 10,
      motorEnabled: true,
      currentAngleRad: 0,
    };
    assert.deepEqual(
      analyzeMechanism([makePart('rotor_p5_t114', [0, 0, 0], [0, 0, 0])], [reversedRevoluteJoint]).joints_at_limits,
      []
    );
    const repRevRotAtMax = analyzeMechanism(
      [makePart('rotor_p5_t114', [0, 0, 0], [0, 0, Math.PI / 3])],
      [reversedRevoluteJoint]
    );
    assert.equal(repRevRotAtMax.joints_at_limits.length, 1);
    assert.equal(repRevRotAtMax.joints_at_limits[0].boundary, 'max');
    assert.deepEqual(repRevRotAtMax.joints_at_limits[0].limits, [-Math.PI / 6, Math.PI / 3]);
    assert.equal(repRevRotAtMax.joints_at_limits[0].motor_blocked, true);

    // 4. Non-finite or malformed limits do not throw, do not report limits, and do not falsely lock DOF
    const badLimitsCases: unknown[] = [
      [Number.NaN, 0.2],
      [0.2, Number.POSITIVE_INFINITY],
      [0.5],
      [null, null],
    ];
    for (const badLimits of badLimitsCases) {
      const repBad = analyzeMechanism(
        [makePart('slider_live', [0, 0, 0])],
        [{ ...liveSliderJoint, limits: badLimits as [number, number] }]
      );
      assert.deepEqual(repBad.joints_at_limits, []);
      assert.equal(repBad.dof_numeric, 1);
    }
  });

  it('verifies P5-T115: TS mcp_dispatcher strictly validates string length_unit across all length_unit-aware handlers', () => {
    const makeWorkspace = (): EngineStateSnapshot => {
      let ws: EngineStateSnapshot = {
        parts: [],
        selectedPartId: '',
        joints: [],
        materials: [...DEFAULT_MATERIALS],
        feaResult: null,
        physicsFrames: [],
        quality: 'standard',
        renderMode: 'shaded',
      };
      ws = executeMcpToolOnEngineState(ws, 'create_part', {
        part_id: 'part_a_t115',
        name: 'Part A T115',
        material: 'steel_1045',
      }).nextState;
      ws = executeMcpToolOnEngineState(ws, 'add_feature_primitive', {
        part_id: 'part_a_t115',
        primitive_type: 'box',
        params: { width: 0.02, height: 0.02, depth: 0.02, position: [0, 0, 0] },
      }).nextState;
      ws = executeMcpToolOnEngineState(ws, 'create_part', {
        part_id: 'part_b_t115',
        name: 'Part B T115',
        material: 'steel_1045',
      }).nextState;
      ws = executeMcpToolOnEngineState(ws, 'add_feature_primitive', {
        part_id: 'part_b_t115',
        primitive_type: 'box',
        params: { width: 0.01, height: 0.01, depth: 0.01, position: [0.03, 0, 0] },
      }).nextState;
      ws = executeMcpToolOnEngineState(ws, 'create_joint', {
        joint_id: 'j_t115',
        joint_type: 'revolute',
        part_a: 'ground',
        part_b: 'part_a_t115',
        axis: [0, 0, 1],
      }).nextState;
      return ws;
    };

    const handlers: Array<{ tool: string; args: Record<string, unknown> }> = [
      { tool: 'list_parts', args: {} },
      { tool: 'get_feature_tree', args: { part_id: 'part_a_t115' } },
      {
        tool: 'boolean_difference',
        args: { target_part_id: 'part_a_t115', tool_part_id: 'part_b_t115' },
      },
      {
        tool: 'boolean_union',
        args: { target_part_id: 'part_a_t115', tool_part_id: 'part_b_t115' },
      },
      {
        tool: 'boolean_intersection',
        args: { target_part_id: 'part_a_t115', tool_part_id: 'part_b_t115' },
      },
      { tool: 'validate_mesh', args: { part_id: 'part_a_t115' } },
      {
        tool: 'create_joint',
        args: {
          joint_id: 'j_t115_prism',
          joint_type: 'prismatic',
          part_a: 'ground',
          part_b: 'part_b_t115',
          axis: [1, 0, 0],
        },
      },
      { tool: 'analyze_mechanism', args: {} },
      { tool: 'check_interference', args: {} },
      {
        tool: 'sweep_joint',
        args: { joint_id: 'j_t115', from: 0, to: 30, steps: 3 },
      },
      {
        tool: 'optimize_feature_tree',
        args: { part_id: 'part_a_t115', apply: false },
      },
      { tool: 'get_simulation_metrics_json', args: {} },
    ];

    const invalidUnits: unknown[] = [
      ['mm'],
      ['m'],
      123,
      true,
      false,
      {},
      '',
      '   ',
      ' mm ',
      'inch',
    ];

    const baseWs = makeWorkspace();
    for (const { tool, args } of handlers) {
      for (const badUnit of invalidUnits) {
        assert.throws(
          () =>
            executeMcpToolOnEngineState(baseWs, tool, {
              ...args,
              length_unit: badUnit,
            }),
          /length_unit/,
          `Expected ${tool} to reject length_unit=${JSON.stringify(badUnit)}`
        );
      }

      // null and undefined fall back to default 'mm'; 'M' normalizes to 'm'
      const resNull = executeMcpToolOnEngineState(baseWs, tool, {
        ...args,
        length_unit: null,
      });
      assert.equal(
        resNull.response.length_unit,
        'mm',
        `${tool} with length_unit=null must default to 'mm'`
      );

      const resM = executeMcpToolOnEngineState(baseWs, tool, {
        ...args,
        length_unit: 'M',
      });
      assert.equal(
        resM.response.length_unit,
        'm',
        `${tool} with length_unit='M' must normalize to 'm'`
      );
    }
  });

  it('verifies P5-T128: TS sweep_joint strictly validates string angle_unit in parity with Rust physics.rs', () => {
    let ws: EngineStateSnapshot = {
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    };
    ws = executeMcpToolOnEngineState(ws, 'create_part', {
      part_id: 'part_a_t128',
      name: 'Part A T128',
      material: 'steel_1045',
    }).nextState;
    ws = executeMcpToolOnEngineState(ws, 'add_feature_primitive', {
      part_id: 'part_a_t128',
      primitive_type: 'box',
      params: { width: 0.02, height: 0.02, depth: 0.02, position: [0, 0, 0] },
    }).nextState;
    ws = executeMcpToolOnEngineState(ws, 'create_joint', {
      joint_id: 'j_t128',
      joint_type: 'revolute',
      part_a: 'ground',
      part_b: 'part_a_t128',
      axis: [0, 0, 1],
    }).nextState;

    const baseArgs = { joint_id: 'j_t128', from: 0, to: 30, steps: 3 };
    const invalidUnits: unknown[] = [
      ['deg'],
      ['rad'],
      123,
      0,
      true,
      false,
      {},
      { unit: 'deg' },
      '',
      '   ',
      'grad',
      'turns',
    ];
    for (const badUnit of invalidUnits) {
      assert.throws(
        () => executeMcpToolOnEngineState(ws, 'sweep_joint', { ...baseArgs, angle_unit: badUnit }),
        /INVALID_ARGUMENT: .*angle_unit/,
        `Expected sweep_joint to reject angle_unit=${JSON.stringify(badUnit)}`
      );
    }

    // null / undefined → 'deg'
    for (const unit of [null, undefined]) {
      const res = executeMcpToolOnEngineState(ws, 'sweep_joint', { ...baseArgs, angle_unit: unit });
      assert.equal(res.response.angle_unit, 'deg');
      assert.equal(res.response.joint_coordinate_unit, 'deg');
    }

    // Case-insensitive, trimmed, Rust-compatible aliases
    const accepted: Array<[string, 'deg' | 'rad']> = [
      ['DEG', 'deg'],
      [' degrees ', 'deg'],
      ['Degree', 'deg'],
      ['rad', 'rad'],
      [' RAD ', 'rad'],
      ['radians', 'rad'],
      ['radian', 'rad'],
    ];
    for (const [unit, expected] of accepted) {
      const res = executeMcpToolOnEngineState(ws, 'sweep_joint', { ...baseArgs, angle_unit: unit });
      assert.equal(res.response.angle_unit, expected, `angle_unit='${unit}' must map to '${expected}'`);
      assert.equal(res.response.joint_coordinate_unit, expected);
    }

    // Degrees and radians must describe the same physical sweep
    const resDeg = executeMcpToolOnEngineState(ws, 'sweep_joint', {
      ...baseArgs,
      angle_unit: 'deg',
    });
    const resRad = executeMcpToolOnEngineState(ws, 'sweep_joint', {
      ...baseArgs,
      to: Math.PI / 6,
      angle_unit: 'rad',
    });
    const lastDeg = resDeg.response.samples[resDeg.response.samples.length - 1];
    const lastRad = resRad.response.samples[resRad.response.samples.length - 1];
    assert.ok(Math.abs(lastDeg.value - 30) < 1e-9);
    assert.ok(Math.abs(lastRad.value - Math.PI / 6) < 1e-9);
  });

  it('verifies P5-T117: package.json "test" runs all 17 *.test.ts suites under src/ and README.md matches', () => {
    const repoRoot = process.cwd();
    const pkg = JSON.parse(fs.readFileSync(path.resolve(repoRoot, 'package.json'), 'utf8')) as {
      scripts?: { test?: string };
    };
    const readme = fs.readFileSync(path.resolve(repoRoot, 'README.md'), 'utf8');

    const collectTestFiles = (dirAbs: string): string[] => {
      const results: string[] = [];
      for (const entry of fs.readdirSync(dirAbs, { withFileTypes: true })) {
        const fullPath = path.join(dirAbs, entry.name);
        if (entry.isDirectory()) {
          results.push(...collectTestFiles(fullPath));
        } else if (entry.isFile() && entry.name.endsWith('.test.ts')) {
          results.push(path.relative(repoRoot, fullPath).replace(/\\/g, '/'));
        }
      }
      return results;
    };

    const allSrcTestSuites = collectTestFiles(path.resolve(repoRoot, 'src')).sort();
    const pkgTestSuites = (pkg.scripts?.test ?? '')
      .split(/\s+/)
      .filter((token) => token.endsWith('.test.ts'));

    assert.equal(
      allSrcTestSuites.length,
      17,
      `Expected 17 *.test.ts suites under src/, found ${allSrcTestSuites.length}`
    );
    assert.ok(
      pkgTestSuites.includes('src/cad/reference_views.test.ts'),
      'package.json "test" must include src/cad/reference_views.test.ts'
    );
    assert.ok(
      pkgTestSuites.includes('src/cad/__tests__/sculpt_engine.test.ts'),
      'package.json "test" must include src/cad/__tests__/sculpt_engine.test.ts'
    );
    assert.equal(
      new Set(pkgTestSuites).size,
      pkgTestSuites.length,
      'package.json "test" must not list duplicate test suites'
    );
    assert.deepEqual(
      [...pkgTestSuites].sort(),
      allSrcTestSuites,
      'package.json "test" must cover every *.test.ts suite under src/ without omissions'
    );

    assert.ok(
      readme.includes('17 TS-сьютов') && readme.includes('все 17 сьютов'),
      'README.md must report 17 TS suites'
    );
    assert.ok(
      !readme.includes('15 TS-сьютов') &&
        !readme.includes('все 15 сьютов') &&
        !readme.includes('пока не включены в `package.json` `"test"`'),
      'README.md must not retain stale 15-suite count or unwired-suite note'
    );

    const tsxLineMatch = readme.match(/^npx tsx --test (.+)$/m);
    assert.ok(tsxLineMatch, 'README.md must provide a direct npx tsx --test command');
    assert.deepEqual(
      tsxLineMatch[1].trim().split(/\s+/),
      pkgTestSuites,
      'README.md npx tsx --test command must match all 17 suites in package.json "test"'
    );
  });

  it('verifies P5-T119: handleAddPrimitive and buildPrimitivePart generate collision-free part IDs after arbitrary deletions', () => {
    // 1. resolveIndexedPartId skips existing IDs when startIndex collides (e.g., after deleting box_1)
    assert.equal(resolveIndexedPartId('box', []), 'box_1');
    assert.equal(resolveIndexedPartId('box', ['box_2'], 2), 'box_3');
    assert.equal(resolveIndexedPartId('box', ['box_2', 'box_3'], 2), 'box_4');
    assert.equal(resolveIndexedPartId('cylinder', ['box_2'], 2), 'cylinder_2');

    // 2. Reproduce P5-T119 scenario: add box_1 & box_2, delete box_1, then add another box
    const firstBox = buildPrimitivePart('box', 'standard', []);
    assert.equal(firstBox.id, 'box_1');
    assert.equal(firstBox.name, 'BOX #1');

    const secondBox = buildPrimitivePart('box', 'standard', [firstBox]);
    assert.equal(secondBox.id, 'box_2');
    assert.equal(secondBox.name, 'BOX #2');

    const afterDeleteBox1 = [secondBox];
    const thirdBox = buildPrimitivePart('box', 'standard', afterDeleteBox1);
    assert.equal(thirdBox.id, 'box_3');
    assert.equal(thirdBox.name, 'BOX #3');
    assert.equal(thirdBox.dag[0].type, 'box');
    assert.ok(thirdBox.mesh.triangleCount > 0);

    // 3. Rapid consecutive additions in the same render tick via extraExistingIds avoid collisions
    const rapidBoxA = buildPrimitivePart('box', 'standard', afterDeleteBox1);
    const rapidBoxB = buildPrimitivePart('box', 'standard', afterDeleteBox1, [
      rapidBoxA.id,
    ]);
    assert.deepEqual([rapidBoxA.id, rapidBoxB.id], ['box_3', 'box_4']);

    // 4. appendPartWithUniqueId guards against stale duplicate IDs inside React state updaters
    const staleDuplicateBox = { ...secondBox, name: 'Stale Duplicate' };
    const appendedScene = appendPartWithUniqueId(afterDeleteBox1, staleDuplicateBox);
    assert.deepEqual(
      appendedScene.map((p) => p.id),
      ['box_2', 'box_2_2']
    );
    assert.strictEqual(appendedScene[0], secondBox);

    // 5. Static regression guard on useScenePresets.ts handleAddPrimitive wiring
    const scenePresetsSrc = fs.readFileSync(
      path.resolve(process.cwd(), 'src/hooks/useScenePresets.ts'),
      'utf8'
    );
    assert.ok(
      scenePresetsSrc.includes('buildPrimitivePart('),
      'handleAddPrimitive must build primitive parts via buildPrimitivePart'
    );
    assert.ok(
      scenePresetsSrc.includes('appendPartWithUniqueId(prev, newPart)'),
      'handleAddPrimitive must append primitive parts via appendPartWithUniqueId'
    );
    assert.ok(
      !scenePresetsSrc.includes('`${type}_${parts.length + 1}`'),
      'handleAddPrimitive must not generate unguarded `${type}_${parts.length + 1}` IDs'
    );
  });

  it('verifies P5-T120: evaluateFeatureTree preserves baked Live-Sync geometry for parametric roots with boolean_* (no tool_mesh) or sculpt_stroke (no points)', () => {
    const steelDensity = 7850;
    const aluDensity = 2700;
    const tiDensity = 4430;

    // 1. Parametric root (`box`) + `boolean_difference` whose `tool_mesh` was stripped by Rust live_sync.rs
    const fullBoolMesh = evaluateFeatureTree(
      [
        {
          id: 'n_box',
          name: 'Base Box',
          type: 'box',
          params: { width: 0.08, height: 0.08, depth: 0.08 },
          enabled: true,
        },
        {
          id: 'n_diff',
          name: 'Boolean Cut',
          type: 'boolean_difference',
          params: { tool_mesh: createBoxMesh(0.04, 0.04, 0.12, steelDensity) },
          enabled: true,
        },
      ],
      'standard',
      steelDensity
    );
    const bakedBoolMesh = markBakedLiveSyncMesh(
      parseStlBuffer(
        exportMeshToStlBinary(fullBoolMesh, 'p5_t120_bool'),
        steelDensity,
        1.0
      )
    );
    const compactBoolDag = mapRustDagNodesToWebStudio([
      {
        id: 'n_box',
        name: 'Base Box',
        op_type: 'box',
        enabled: true,
        params: { width: 0.08, height: 0.08, depth: 0.08 },
      },
      {
        id: 'n_diff',
        name: 'Boolean Difference Mesh',
        op_type: 'boolean_difference',
        enabled: true,
        params: { tool_triangles: 12 },
      },
    ]);
    assert.equal(compactBoolDag[0].type, 'box');
    assert.equal(compactBoolDag[1].type, 'boolean_difference');
    assert.equal(compactBoolDag[1].params.tool_mesh, undefined);

    const boolAlu = evaluateFeatureTree(
      compactBoolDag,
      'standard',
      aluDensity,
      bakedBoolMesh
    );
    assert.equal(boolAlu.isBakedLiveSyncMesh, true);
    assert.equal(boolAlu.triangleCount, bakedBoolMesh.triangleCount);
    assert.ok(Math.abs(boolAlu.volume - bakedBoolMesh.volume) < 1e-9);
    assert.ok(
      Math.abs(boolAlu.mass - bakedBoolMesh.mass * (aluDensity / steelDensity)) <
        1e-9
    );
    for (let axis = 0; axis < 3; axis++) {
      const expectedI =
        bakedBoolMesh.inertiaTensor[axis] * (aluDensity / steelDensity);
      assert.ok(
        Math.abs(boolAlu.inertiaTensor[axis] - expectedI) /
          Math.max(expectedI, 1e-12) <
          1e-9
      );
    }

    const boolQualityTi = evaluateFeatureTree(
      compactBoolDag,
      'fine',
      tiDensity,
      boolAlu
    );
    assert.equal(boolQualityTi.triangleCount, bakedBoolMesh.triangleCount);
    assert.ok(Math.abs(boolQualityTi.volume - bakedBoolMesh.volume) < 1e-9);
    assert.ok(
      Math.abs(
        boolQualityTi.mass - bakedBoolMesh.mass * (tiDensity / steelDensity)
      ) < 1e-9
    );

    // Also verify boolean_union and boolean_intersection without tool_mesh
    for (const opType of ['boolean_union', 'boolean_intersection'] as const) {
      const compactOpDag = mapRustDagNodesToWebStudio([
        {
          id: 'n_cyl',
          name: 'Base Cylinder',
          op_type: 'cylinder',
          enabled: true,
          params: { radius: 0.025, height: 0.08 },
        },
        {
          id: `n_${opType}`,
          name: opType,
          op_type: opType,
          enabled: true,
          params: { tool_triangles: 24 },
        },
      ]);
      const rescaled = evaluateFeatureTree(
        compactOpDag,
        'draft',
        aluDensity,
        bakedBoolMesh
      );
      assert.equal(rescaled.triangleCount, bakedBoolMesh.triangleCount);
      assert.ok(
        Math.abs(
          rescaled.mass - bakedBoolMesh.mass * (aluDensity / steelDensity)
        ) < 1e-9
      );
    }

    // 2. Parametric sculpt root (`sculpt_clay_sphere`) + `sculpt_stroke` whose `points` were stripped by live_sync.rs
    const fullSculptMesh = evaluateFeatureTree(
      [
        {
          id: 'n_clay',
          name: 'Clay Sphere',
          type: 'sculpt_clay_sphere',
          params: { radius: 0.036, subdivisions: 2 },
          enabled: true,
        },
        {
          id: 'n_stroke',
          name: 'Sculpt Stroke',
          type: 'sculpt_stroke',
          params: {
            brush: 'clay_buildup',
            radius_mm: 14,
            strength: 0.8,
            dyntopo_enabled: false,
            points: [
              {
                position: [0.0, 0.036, 0.0],
                normal: [0.0, 1.0, 0.0],
                delta: [0.0, 0.004, 0.0],
              },
            ],
          },
          enabled: true,
        },
      ],
      'standard',
      steelDensity
    );
    const bakedSculptMesh = markBakedLiveSyncMesh(
      parseStlBuffer(
        exportMeshToStlBinary(fullSculptMesh, 'p5_t120_sculpt'),
        steelDensity,
        1.0
      )
    );
    const compactSculptDag = mapRustDagNodesToWebStudio([
      {
        id: 'n_clay',
        name: 'Sculpt Clay Sphere',
        op_type: 'sculpt_clay_sphere',
        enabled: true,
        params: { radius: 0.036, subdivisions: 2 },
      },
      {
        id: 'n_stroke',
        name: 'Sculpt Stroke',
        op_type: 'sculpt_stroke',
        enabled: true,
        params: {
          brush: 'clay_buildup',
          radius_mm: 14,
          strength: 0.8,
          points_count: 1,
        },
      },
    ]);
    assert.equal(compactSculptDag[0].type, 'sculpt_clay_sphere');
    assert.equal(compactSculptDag[1].type, 'sculpt_stroke');
    assert.equal(compactSculptDag[1].params.points, undefined);

    const sculptAlu = evaluateFeatureTree(
      compactSculptDag,
      'standard',
      aluDensity,
      bakedSculptMesh
    );
    assert.equal(sculptAlu.isBakedLiveSyncMesh, true);
    assert.equal(sculptAlu.triangleCount, bakedSculptMesh.triangleCount);
    assert.ok(Math.abs(sculptAlu.volume - bakedSculptMesh.volume) < 1e-9);
    assert.ok(
      Math.abs(
        sculptAlu.mass - bakedSculptMesh.mass * (aluDensity / steelDensity)
      ) < 1e-9
    );

    const sculptFineTi = evaluateFeatureTree(
      compactSculptDag,
      'fine',
      tiDensity,
      sculptAlu
    );
    assert.equal(sculptFineTi.triangleCount, bakedSculptMesh.triangleCount);
    assert.ok(
      Math.abs(
        sculptFineTi.mass - bakedSculptMesh.mass * (tiDensity / steelDensity)
      ) < 1e-9
    );

    // Empty `points: []` on `sculpt_bust_blank` root also preserves baked geometry
    const bustCompactDag = mapRustDagNodesToWebStudio([
      {
        id: 'n_bust',
        name: 'Sculpt Bust Blank',
        op_type: 'sculpt_bust_blank',
        enabled: true,
        params: { scale: 0.036, subdivisions: 2 },
      },
      {
        id: 'n_stroke_empty',
        name: 'Sculpt Stroke',
        op_type: 'sculpt_stroke',
        enabled: true,
        params: { brush: 'draw', points: [], points_count: 3 },
      },
    ]);
    const bustAlu = evaluateFeatureTree(
      bustCompactDag,
      'draft',
      aluDensity,
      bakedSculptMesh
    );
    assert.equal(bustAlu.triangleCount, bakedSculptMesh.triangleCount);
    assert.ok(
      Math.abs(
        bustAlu.mass - bakedSculptMesh.mass * (aluDensity / steelDensity)
      ) < 1e-9
    );

    // 3. Disabling the unbaked node allows rebuilding the parametric root cleanly,
    // and unbaked (non-Live-Sync) meshes are not prematurely short-circuited
    const disabledBoolDag = compactBoolDag.map((n, idx) =>
      idx === 1 ? { ...n, enabled: false } : n
    );
    const rebuiltRawBox = evaluateFeatureTree(
      disabledBoolDag,
      'standard',
      aluDensity,
      bakedBoolMesh
    );
    assert.ok(
      Math.abs(rebuiltRawBox.volume - 0.08 * 0.08 * 0.08) < 1e-6,
      'Disabling unbaked boolean node must rebuild the parametric box root'
    );

    const unbakedMesh = parseStlBuffer(
      exportMeshToStlBinary(fullBoolMesh, 'p5_t120_unbaked'),
      steelDensity,
      1.0
    );
    assert.equal(unbakedMesh.isBakedLiveSyncMesh, undefined);
    const rebuiltWithoutFlag = evaluateFeatureTree(
      compactBoolDag,
      'standard',
      aluDensity,
      unbakedMesh
    );
    assert.ok(
      Math.abs(rebuiltWithoutFlag.volume - 0.08 * 0.08 * 0.08) < 1e-6,
      'Non-baked mesh without isBakedLiveSyncMesh must evaluate DAG normally'
    );
  });
  it('verifies P5-T121: root primitive with non-zero position/rotation_deg keeps its placement after a subsequent cut_hole', () => {
    const steelDensity = 7850;
    const hole = (id: string, position: [number, number, number], radius: number, depth: number) => ({
      id,
      name: 'Hole',
      type: 'cut_hole' as const,
      params: { position, normal: [0, -1, 0], radius, depth },
      enabled: true,
    });

    // 1. [cylinder(position=[0.1,0,0]), cut_hole(origin)] must NOT be re-created at the origin
    const cylRoot = {
      id: 'c1',
      name: 'Offset Cylinder',
      type: 'cylinder' as const,
      params: { radius: 0.025, height: 0.08, position: [0.1, 0, 0] },
      enabled: true,
    };
    const cylOriginHole = evaluateFeatureTree(
      [cylRoot, hole('h1', [0, 0, 0], 0.005, 0.08)],
      'standard',
      steelDensity
    );
    assert.ok(
      cylOriginHole.boundingBox.min[0] > 0.074 &&
        cylOriginHole.boundingBox.max[0] < 0.126 &&
        Math.abs(cylOriginHole.centerOfMass[0] - 0.1) < 1e-4,
      `Offset cylinder after origin cut_hole must stay near X=0.1m, got bbox=[${cylOriginHole.boundingBox.min[0]}, ${cylOriginHole.boundingBox.max[0]}]`
    );

    // 1b. Aligned cut_hole at the cylinder's own position drills a real through-hole in place
    const cylNoHole = evaluateFeatureTree([cylRoot], 'standard', steelDensity);
    const cylAlignedHole = evaluateFeatureTree(
      [cylRoot, hole('h1b', [0.1, 0, 0], 0.005, 0.08)],
      'standard',
      steelDensity
    );
    assert.ok(
      Math.abs(cylAlignedHole.centerOfMass[0] - 0.1) < 1e-4 &&
        cylNoHole.eulerGenus === 0 &&
        cylAlignedHole.eulerGenus >= 1,
      'Aligned cut_hole on offset cylinder root must drill the bore while preserving placement'
    );
    for (let axis = 0; axis < 3; axis++) {
      assert.ok(
        Math.abs(cylAlignedHole.boundingBox.min[axis] - cylNoHole.boundingBox.min[axis]) < 1e-5 &&
          Math.abs(cylAlignedHole.boundingBox.max[axis] - cylNoHole.boundingBox.max[axis]) < 1e-5,
        `Aligned cut_hole must keep the offset cylinder extents (axis ${axis})`
      );
    }

    // 2. [polygon_prism(rotation_deg=[90,0,0]), centered cut_hole] keeps the rotated extents
    const hexRoot = {
      id: 'p1',
      name: 'Rotated Hex Prism',
      type: 'polygon_prism' as const,
      params: {
        sides: 6,
        outer_radius: 0.01,
        height: 0.008,
        chamfer_radius: 0.0008,
        rotation_deg: [90, 0, 0],
      },
      enabled: true,
    };
    const hexNoHole = evaluateFeatureTree([hexRoot], 'standard', steelDensity);
    const hexWithHole = evaluateFeatureTree(
      [hexRoot, hole('h2', [0, 0, 0], 0.003, 0.02)],
      'standard',
      steelDensity
    );
    for (let axis = 0; axis < 3; axis++) {
      assert.ok(
        Math.abs(hexWithHole.boundingBox.min[axis] - hexNoHole.boundingBox.min[axis]) < 1e-5 &&
          Math.abs(hexWithHole.boundingBox.max[axis] - hexNoHole.boundingBox.max[axis]) < 1e-5,
        `Rotated polygon_prism root must keep rotated extents after centered cut_hole (axis ${axis}): ` +
          `${JSON.stringify(hexWithHole.boundingBox)} vs ${JSON.stringify(hexNoHole.boundingBox)}`
      );
    }

    // 3. Untransformed root still uses the exact parametric fast path (bored hex prism at origin)
    const hexPlain = evaluateFeatureTree(
      [
        { ...hexRoot, params: { sides: 6, outer_radius: 0.01, height: 0.008, chamfer_radius: 0.0008 } },
        hole('h3', [0, 0, 0], 0.003, 0.02),
      ],
      'standard',
      steelDensity
    );
    assert.ok(
      hexPlain.eulerGenus >= 1 && Math.abs(hexPlain.centerOfMass[0]) < 1e-4,
      'Untransformed polygon_prism root must still be bored in place via the fast path'
    );
  });

  it('verifies P5-T122: circular cut_helical_groove does not overwrite transformed, CSG or non-cylinder geometry with a drill at the origin', () => {
    const steelDensity = 7850;
    const groove = (id: string) => ({
      id,
      name: 'Circular Helical Groove',
      type: 'cut_helical_groove' as const,
      params: { helix_radius: 0.005, groove_radius: 0.0022, pitch: 0.032, height: 0.09, starts: 2 },
      enabled: true,
    });
    const sameBox = (
      a: { min: number[]; max: number[] },
      b: { min: number[]; max: number[] },
      label: string
    ) => {
      for (let axis = 0; axis < 3; axis++) {
        assert.ok(
          Math.abs(a.min[axis] - b.min[axis]) < 1e-6 && Math.abs(a.max[axis] - b.max[axis]) < 1e-6,
          `${label} (axis ${axis}): ${JSON.stringify(a)} vs ${JSON.stringify(b)}`
        );
      }
    };

    // 1. [cylinder, transform(+X 100mm), cut_helical_groove(circular default)] keeps the translated part
    const cylRoot = {
      id: 'c1',
      name: 'Shank',
      type: 'cylinder' as const,
      params: { radius: 0.005, height: 0.09 },
      enabled: true,
    };
    const shift = {
      id: 't1',
      name: 'Translate +X 100mm',
      type: 'transform' as const,
      params: { translation: [0.1, 0, 0] },
      enabled: true,
    };
    const translatedNoGroove = evaluateFeatureTree([cylRoot, shift], 'standard', steelDensity);
    const translatedGroove = evaluateFeatureTree(
      [cylRoot, shift, groove('g1')],
      'standard',
      steelDensity
    );
    assert.ok(
      Math.abs(translatedGroove.centerOfMass[0] - 0.1) < 1e-4,
      `Translated cylinder must stay near X=0.1m after circular groove, got CoM X=${translatedGroove.centerOfMass[0]}`
    );
    sameBox(
      translatedGroove.boundingBox,
      translatedNoGroove.boundingBox,
      'Transformed cylinder must keep its extents'
    );

    // 2. Composite CSG union [box, offset cylinder] keeps its union geometry
    const boxRoot = {
      id: 'b1',
      name: 'Block',
      type: 'box' as const,
      params: { width: 0.08, height: 0.04, depth: 0.05 },
      enabled: true,
    };
    const sideCyl = {
      id: 'c2',
      name: 'Boss',
      type: 'cylinder' as const,
      params: { radius: 0.01, height: 0.03, position: [0.05, 0, 0] },
      enabled: true,
    };
    const unionNoGroove = evaluateFeatureTree([boxRoot, sideCyl], 'standard', steelDensity);
    const unionGroove = evaluateFeatureTree(
      [boxRoot, sideCyl, groove('g2')],
      'standard',
      steelDensity
    );
    sameBox(unionGroove.boundingBox, unionNoGroove.boundingBox, 'CSG union must keep its extents');
    assert.ok(
      Math.abs(unionGroove.volume - unionNoGroove.volume) < 1e-9,
      'CSG union must not be replaced by a helical drill mesh'
    );

    // 3. Untransformed non-cylinder root (box) is not replaced by a drill either
    const boxNoGroove = evaluateFeatureTree([boxRoot], 'standard', steelDensity);
    const boxGroove = evaluateFeatureTree([boxRoot, groove('g3')], 'standard', steelDensity);
    sameBox(boxGroove.boundingBox, boxNoGroove.boundingBox, 'Box root must keep its extents');
    assert.ok(
      Math.abs(boxGroove.volume - boxNoGroove.volume) < 1e-9,
      'Box root volume must be preserved'
    );

    // 4. Fast path stays intact for an untransformed cylinder root (twist_drill preset) and an empty part
    const plainCyl = evaluateFeatureTree([cylRoot], 'standard', steelDensity);
    const drill = evaluateFeatureTree([cylRoot, groove('g4')], 'standard', steelDensity);
    assert.ok(
      drill.volume < plainCyl.volume - 1e-9 && Math.abs(drill.centerOfMass[0]) < 1e-4,
      `Untransformed cylinder root must still become a fluted drill at the origin (vol ${drill.volume} vs ${plainCyl.volume})`
    );
    const standaloneDrill = evaluateFeatureTree([groove('g5')], 'standard', steelDensity);
    assert.ok(
      Math.abs(standaloneDrill.volume - drill.volume) < 1e-9,
      'Standalone circular groove on an empty part must still create the drill mesh'
    );
  });

  it('verifies P5-T129: applyHolesToMesh preserves non-box bases (CSG hole) and uses an extent-relative X-bounds filter', () => {
    const steelDensity = 7850;
    const R = 0.025;
    const H = 0.08;
    const r = 0.005;
    const hole = (
      id: string,
      position: [number, number, number],
      radius: number,
      depth: number,
      normal: [number, number, number] = [0, -1, 0]
    ) => ({
      id,
      name: 'Hole',
      type: 'cut_hole' as const,
      params: { position, normal, radius, depth },
      enabled: true,
    });
    const sameExtents = (
      a: { min: number[]; max: number[] },
      b: { min: number[]; max: number[] },
      tol: number,
      label: string
    ) => {
      for (let axis = 0; axis < 3; axis++) {
        assert.ok(
          Math.abs(a.min[axis] - b.min[axis]) < tol && Math.abs(a.max[axis] - b.max[axis]) < tol,
          `${label} (axis ${axis}): ${JSON.stringify(a)} vs ${JSON.stringify(b)}`
        );
      }
    };

    // 1. Offset cylinder root + aligned through cut_hole: volume drops by the hole volume (pi*r^2*h),
    //    extents stay those of the cylinder (no AABB brick of volume ~1.94e-4 m^3).
    const cylRoot = {
      id: 'c1',
      name: 'Offset Cylinder',
      type: 'cylinder' as const,
      params: { radius: R, height: H, position: [0.1, 0, 0] },
      enabled: true,
    };
    const plain = evaluateFeatureTree([cylRoot], 'standard', steelDensity);
    const drilled = evaluateFeatureTree(
      [cylRoot, hole('h1', [0.1, 0, 0], r, H)],
      'standard',
      steelDensity
    );
    const holeVolume = Math.PI * r * r * H;
    assert.ok(
      drilled.volume < plain.volume,
      `cut_hole must not enlarge the cylinder: ${drilled.volume} vs ${plain.volume}`
    );
    assert.ok(
      Math.abs(plain.volume - drilled.volume - holeVolume) / holeVolume < 0.05,
      `Volume removed must match the hole volume ${holeVolume}, got ${plain.volume - drilled.volume}`
    );
    assert.ok(
      Math.abs(drilled.volume - Math.PI * (R * R - r * r) * H) / (Math.PI * (R * R - r * r) * H) < 0.02,
      `Drilled cylinder volume must be ~pi(R^2 - r^2)h, got ${drilled.volume}`
    );
    sameExtents(drilled.boundingBox, plain.boundingBox, 1e-5, 'Drilled offset cylinder keeps its extents');
    assert.ok(Math.abs(drilled.centerOfMass[0] - 0.1) < 1e-4, 'Center of mass stays on the cylinder axis');
    assert.ok(drilled.eulerGenus >= 1, `Through-hole must add a handle, genus=${drilled.eulerGenus}`);
    assert.ok(drilled.isWatertight, 'Coaxial hole in a placed cylinder is re-created watertight in its local frame');

    // 1b. Eccentric (non-coaxial) hole in a cylinder: generic CSG path keeps the round shape
    //     (old behavior: AABB brick 0.05 x 0.08 x 0.05 = 2e-4 m^3 minus the hole).
    const plainOrigin = evaluateFeatureTree([{ ...cylRoot, params: { radius: R, height: H } }], 'standard', steelDensity);
    const eccentric = evaluateFeatureTree(
      [{ ...cylRoot, params: { radius: R, height: H } }, hole('h1b', [0.012, 0, 0], r, H)],
      'standard',
      steelDensity
    );
    assert.ok(
      Math.abs(plainOrigin.volume - eccentric.volume - holeVolume) / holeVolume < 0.05,
      `Eccentric hole must remove only the hole volume ${holeVolume}, got ${plainOrigin.volume - eccentric.volume} (vol ${eccentric.volume})`
    );
    sameExtents(eccentric.boundingBox, plainOrigin.boundingBox, 1e-5, 'Eccentric hole keeps the cylinder extents');
    assert.ok(eccentric.centerOfMass[0] < -1e-5, 'Material removed at +X shifts the center of mass to -X');

    // 1c. Blind hole (depth < height) in a placed cylinder: CSG path, Rust semantics (entry face
    //     opposite to the drill direction -normal), removes pi*r^2*depth.
    const blindDepth = 0.03;
    const blind = evaluateFeatureTree(
      [cylRoot, hole('h1c', [0.1, 0, 0], r, blindDepth)],
      'standard',
      steelDensity
    );
    const blindVolume = Math.PI * r * r * blindDepth;
    assert.ok(
      Math.abs(plain.volume - blind.volume - blindVolume) / blindVolume < 0.08,
      `Blind hole must remove ~${blindVolume}, got ${plain.volume - blind.volume}`
    );
    sameExtents(blind.boundingBox, plain.boundingBox, 1e-5, 'Blind hole keeps the cylinder extents');

    // 2. Shape preserved after `transform` (cylinder moved into the negative X half-axis, hole after it):
    //    the hole is not dropped by the old sign-incorrect `minX * 1.02` filter and the part is not boxed.
    const transformNode = {
      id: 't1',
      name: 'Move',
      type: 'transform' as const,
      params: { translation: [-0.2, 0, 0] },
      enabled: true,
    };
    const movedPlain = evaluateFeatureTree(
      [{ ...cylRoot, params: { radius: R, height: H } }, transformNode],
      'standard',
      steelDensity
    );
    const movedDrilled = evaluateFeatureTree(
      [{ ...cylRoot, params: { radius: R, height: H } }, transformNode, hole('h2', [-0.2, 0, 0], r, H)],
      'standard',
      steelDensity
    );
    sameExtents(movedDrilled.boundingBox, movedPlain.boundingBox, 1e-5, 'Transformed cylinder keeps its extents');
    assert.ok(
      Math.abs(movedPlain.volume - movedDrilled.volume - holeVolume) / holeVolume < 0.05,
      `Transformed cylinder must lose exactly the hole volume, got ${movedPlain.volume - movedDrilled.volume}`
    );

    // 3. Offset polygon_prism (non-box base): hole reduces volume, extents preserved.
    const hexRoot = {
      id: 'p1',
      name: 'Rotated Hex Prism',
      type: 'polygon_prism' as const,
      params: { sides: 6, outer_radius: 0.02, height: 0.01, chamfer_radius: 0.0005, position: [0.05, 0, 0] },
      enabled: true,
    };
    const hexPlain = evaluateFeatureTree([hexRoot], 'standard', steelDensity);
    const hexDrilled = evaluateFeatureTree(
      [hexRoot, hole('h3', [0.05, 0, 0], 0.004, 0.02, [0, 0, 1])],
      'standard',
      steelDensity
    );
    sameExtents(hexDrilled.boundingBox, hexPlain.boundingBox, 1e-5, 'Offset polygon_prism keeps its extents');
    const hexHoleVol = Math.PI * 0.004 * 0.004 * 0.01;
    assert.ok(
      Math.abs(hexPlain.volume - hexDrilled.volume - hexHoleVol) / hexHoleVol < 0.08,
      `Offset polygon_prism must lose the hole volume ${hexHoleVol}, got ${hexPlain.volume - hexDrilled.volume}`
    );

    // 4. Box bases keep the structured plate fast path (exact through-hole volume)
    //    Old filter `x - r > maxX * 1.02` dropped a valid hole near maxX of a box in the negative
    //    half-axis (box X in [-1.05, -0.95]: -0.964 > -0.969), and `x + r < minX * 1.02` dropped a
    //    valid hole near minX of a box in the positive half-axis (X in [0.95, 1.05]: 0.964 < 0.969).
    assert.ok(!isAxisAlignedBoxMesh(createCylinderMesh(R, H, 'standard', steelDensity)), 'Cylinder is not a box');
    const plateHoleVol = Math.PI * 0.004 * 0.004 * 0.02;
    for (const [offset, holeX] of [
      [-1.0, -0.96],
      [1.0, 0.96],
    ] as const) {
      const boxBase = applyTransformToMesh(createBoxMesh(0.1, 0.02, 0.05, steelDensity), [offset, 0, 0]);
      assert.ok(isAxisAlignedBoxMesh(boxBase), 'Translated box must be detected as an axis-aligned box');
      const perforated = applyHolesToMesh(
        boxBase,
        [{ position: [holeX, 0, 0], normal: [0, -1, 0], radius: 0.004, depth: 0.02 }],
        steelDensity
      );
      assert.ok(
        Math.abs(boxBase.volume - perforated.volume - plateHoleVol) / plateHoleVol < 0.05,
        `Hole at X=${holeX} on a box centered at X=${offset} must not be discarded (removed ${boxBase.volume - perforated.volume})`
      );
      assert.ok(perforated.eulerGenus >= 1, 'Perforated box must have a through-hole');
      sameExtents(perforated.boundingBox, boxBase.boundingBox, 1e-6, 'Perforated box keeps its extents');
      // A hole clearly outside the extent is still filtered out
      const outside = applyHolesToMesh(
        boxBase,
        [{ position: [offset + 0.5, 0, 0], normal: [0, -1, 0], radius: 0.004, depth: 0.02 }],
        steelDensity
      );
      assert.equal(outside, boxBase, 'Out-of-bounds hole must be filtered out');
    }
  });

  it('verifies P5-T125: normalizeMaterialSpec and define_material strictly parse base physical parameters (density, youngs_modulus_*, poissons_ratio, yield_strength_*) including shadowed aliases', () => {
    const baseRaw = {
      id: 'p5_t125_mat',
      name: 'Alloy P5-T125',
      youngs_modulus_gpa: 210,
      poissons_ratio: 0.3,
      yield_strength_mpa: 350,
      density_kg_m3: 7850,
    };
    const invalidTokens: unknown[] = ['', '   ', 'abc', true, false, {}, [], Number.NaN, Number.POSITIVE_INFINITY];

    // 1. normalizeMaterialSpec: every base alias rejects booleans / empty / non-numeric values
    const baseFieldExpectations: Array<[string, RegExp]> = [
      ['density', /density/],
      ['density_kg_m3', /density/],
      ['youngsModulus', /youngsModulus/],
      ['youngs_modulus_pa', /youngsModulus/],
      ['young_modulus_pa', /youngsModulus/],
      ['youngs_modulus_gpa', /youngsModulus/],
      ['young_modulus_gpa', /youngsModulus/],
      ['poissonsRatio', /poissonsRatio/],
      ['poissons_ratio', /poissonsRatio/],
      ['poisson_ratio', /poissonsRatio/],
      ['yieldStrength', /yieldStrength/],
      ['yield_strength_pa', /yieldStrength/],
      ['yield_strength_mpa', /yieldStrength/],
    ];
    for (const [field, errorPattern] of baseFieldExpectations) {
      for (const badVal of invalidTokens) {
        const spec = normalizeMaterialSpec({ ...baseRaw, [field]: badVal });
        assert.equal(
          validateMaterialSpec(spec).valid,
          false,
          `Expected normalizeMaterialSpec to reject ${field}=${JSON.stringify(badVal)}`
        );
        assert.throws(() => assertValidMaterialSpec(spec), errorPattern);
      }
    }

    // 2. Shadowed invalid aliases are no longer silently ignored
    const shadowedCases: Array<[Record<string, unknown>, RegExp]> = [
      [{ density: 7850, density_kg_m3: 'bad' }, /density/],
      [{ youngs_modulus_pa: 200e9, youngs_modulus_gpa: 'bad' }, /youngsModulus/],
      [{ youngsModulus: 200e9, young_modulus_pa: true }, /youngsModulus/],
      [{ poissonsRatio: 0.3, poisson_ratio: '' }, /poissonsRatio/],
      [{ yield_strength_pa: 350e6, yield_strength_mpa: {} }, /yieldStrength/],
    ];
    for (const [overrideFields, errorPattern] of shadowedCases) {
      const spec = normalizeMaterialSpec({ ...baseRaw, ...overrideFields });
      assert.throws(() => assertValidMaterialSpec(spec), errorPattern);
    }

    // 3. Valid numbers, numeric strings, null fallbacks and alias precedence are preserved
    const numericStrings = normalizeMaterialSpec({
      ...baseRaw,
      density_kg_m3: ' 2700 ',
      youngs_modulus_gpa: '70',
      poissons_ratio: '0.33',
      yield_strength_mpa: '275',
    });
    assert.equal(validateMaterialSpec(numericStrings).valid, true);
    assert.equal(numericStrings.density, 2700);
    assert.equal(numericStrings.youngsModulus, 70e9);
    assert.equal(numericStrings.poissonsRatio, 0.33);
    assert.equal(numericStrings.yieldStrength, 275e6);

    const precedence = normalizeMaterialSpec({
      ...baseRaw,
      density: 7800,
      youngs_modulus_pa: 190e9,
      yield_strength_pa: 300e6,
    });
    assert.equal(precedence.density, 7800);
    assert.equal(precedence.youngsModulus, 190e9);
    assert.equal(precedence.yieldStrength, 300e6);

    const nullFallbacks = normalizeMaterialSpec({
      id: 'p5_t125_null',
      density: null,
      youngs_modulus_pa: null,
      poissons_ratio: null,
      yield_strength_pa: null,
    } as Record<string, unknown>);
    assert.equal(validateMaterialSpec(nullFallbacks).valid, true);
    assert.equal(nullFallbacks.density, 7850);
    assert.equal(nullFallbacks.youngsModulus, 205e9);
    assert.equal(nullFallbacks.poissonsRatio, 0.29);
    assert.equal(nullFallbacks.yieldStrength, 250e6);

    const makeBaseState = (): EngineStateSnapshot => ({
      parts: [],
      selectedPartId: '',
      joints: [],
      materials: [...DEFAULT_MATERIALS],
      feaResult: null,
      physicsFrames: [],
      quality: 'standard',
      renderMode: 'shaded',
    });

    // 4. TS define_material rejects invalid base parameters (incl. shadowed aliases) with INVALID_ARGUMENT
    const dispatcherKeys = [
      'density_kg_m3',
      'density',
      'youngs_modulus_pa',
      'young_modulus_pa',
      'youngs_modulus_gpa',
      'young_modulus_gpa',
      'poissons_ratio',
      'poisson_ratio',
      'yield_strength_pa',
      'yield_strength_mpa',
    ];
    for (const key of dispatcherKeys) {
      for (const badVal of [true, false, '', '   ', 'abc', {}, [], Number.NaN]) {
        const state = makeBaseState();
        const beforeCount = state.materials.length;
        assert.throws(
          () =>
            executeMcpToolOnEngineState(state, 'define_material', {
              ...baseRaw,
              [key]: badVal,
            }),
          new RegExp(`INVALID_ARGUMENT: Invalid '${key}': must be a finite number`),
          `Expected define_material to reject ${key}=${JSON.stringify(badVal)}`
        );
        assert.equal(state.materials.length, beforeCount);
      }
    }

    // 5. Valid define_material keeps precedence (pa over gpa, density_kg_m3 over density) and numeric strings
    const { nextState, response } = executeMcpToolOnEngineState(makeBaseState(), 'define_material', {
      ...baseRaw,
      density: 1000,
      youngs_modulus_pa: 190e9,
      yield_strength_mpa: '400',
    });
    assert.equal(response.density_kg_m3, 7850);
    assert.equal(response.youngs_modulus_gpa, 190);
    assert.equal(response.yield_strength_mpa, 400);
    const stored = nextState.materials.find((m) => m.id === 'p5_t125_mat');
    assert.ok(stored);
    assert.equal(stored?.density, 7850);
    assert.equal(stored?.youngsModulus, 190e9);
    assert.equal(stored?.poissonsRatio, 0.3);
    assert.equal(stored?.yieldStrength, 400e6);
  });
});

