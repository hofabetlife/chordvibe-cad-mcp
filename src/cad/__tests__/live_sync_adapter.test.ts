import test from 'node:test';
import assert from 'node:assert/strict';
import {
  buildLivePartGeometrySignature,
  buildLivePartStlCacheKey,
  mapLiveToolsToMcpHistory,
  mapRustDagNodesToWebStudio,
  mapRustFeaSummaryToWebStudio,
  mapRustJointsToWebStudio,
  mapRustMaterialToWebStudio,
  markBakedLiveSyncMesh,
  sanitizeLivePartId,
  shouldAutoFitCamera,
  upsertMaterialsList,
} from '../live_sync_adapter';
import {
  DEFAULT_MATERIALS,
  getMaterialById,
} from '../materials';
import type { MeshGeometryData } from '../../types/cad';

test('mapRustMaterialToWebStudio resolves canonical Rust aliases to built-in Web Studio materials', () => {
  const steel = mapRustMaterialToWebStudio(
    {
      name: 'steel_carbon_aisi1045',
      youngs_modulus_gpa: 205,
      poissons_ratio: 0.29,
      yield_strength_mpa: 350,
      density_kg_m3: 7850,
      failure_mode: 'ductile',
    },
    DEFAULT_MATERIALS
  );
  assert.equal(steel.materialId, 'steel_1045');
  assert.equal(steel.customMaterial, undefined);

  const alu = mapRustMaterialToWebStudio(
    {
      name: 'aluminum_6061_t6',
      youngs_modulus_gpa: 68.9,
      poissons_ratio: 0.33,
      yield_strength_mpa: 276,
      density_kg_m3: 2700,
      failure_mode: 'ductile',
    },
    DEFAULT_MATERIALS
  );
  assert.equal(alu.materialId, 'alu_6061');
  assert.equal(alu.customMaterial, undefined);

  const ti = mapRustMaterialToWebStudio(
    {
      name: 'titanium_grade5_ti6al4v',
      youngs_modulus_gpa: 114,
      poissons_ratio: 0.34,
      yield_strength_mpa: 880,
      density_kg_m3: 4430,
      failure_mode: 'ductile',
    },
    DEFAULT_MATERIALS
  );
  assert.equal(ti.materialId, 'ti_6al_4v');
});

test('mapRustMaterialToWebStudio builds a valid custom MaterialSpec for unknown alloys', () => {
  const custom = mapRustMaterialToWebStudio(
    {
      name: 'Inconel 718',
      youngs_modulus_gpa: 200,
      poissons_ratio: 0.29,
      yield_strength_mpa: 1035,
      density_kg_m3: 8190,
      failure_mode: 'ductile',
    },
    DEFAULT_MATERIALS
  );
  assert.equal(custom.materialId, 'inconel_718');
  assert.ok(custom.customMaterial);
  assert.equal(custom.customMaterial.density, 8190);
  assert.equal(custom.customMaterial.youngsModulus, 200e9);
  assert.equal(custom.customMaterial.yieldStrength, 1035e6);
  assert.equal(custom.customMaterial.failureMode, 'ductile');
});

test('verifies P5-T38: mapRustMaterialToWebStudio preserves Phase 5 nonlinear material fields and keeps legacy fallback', () => {
  // 1. Custom ductile alloy with explicit non-default Phase 5 constitutive parameters
  const inconel = mapRustMaterialToWebStudio(
    {
      name: 'Inconel 718 Custom',
      youngs_modulus_gpa: 200,
      poissons_ratio: 0.29,
      yield_strength_mpa: 1035,
      density_kg_m3: 8190,
      failure_mode: 'ductile',
      ultimate_strength_pa: 1375e6,
      hardening_modulus_pa: 3.45e9,
      fracture_strain: 0.19,
      fracture_energy_j_m2: 52_000,
      friction_coeff: 0.17,
    },
    DEFAULT_MATERIALS
  );
  assert.equal(inconel.materialId, 'inconel_718_custom');
  assert.ok(inconel.customMaterial);
  assert.equal(inconel.customMaterial.ultimateStrengthPa, 1375e6);
  assert.equal(inconel.customMaterial.hardeningModulusPa, 3.45e9);
  assert.equal(inconel.customMaterial.fractureStrain, 0.19);
  assert.equal(inconel.customMaterial.fractureEnergyJM2, 52_000);
  assert.equal(inconel.customMaterial.frictionCoeff, 0.17);
  assert.equal(inconel.customMaterial.failureMode, 'ductile');
  assert.ok(inconel.customMaterial.ultimateStrengthPa >= inconel.customMaterial.yieldStrength);

  // 2. Custom brittle ceramic with explicit 0 hardening_modulus_pa and 0 friction_coeff
  const ceramic = mapRustMaterialToWebStudio(
    {
      name: 'SiC Ceramic Custom',
      youngs_modulus_gpa: 410,
      poissons_ratio: 0.14,
      yield_strength_mpa: 350,
      density_kg_m3: 3100,
      failure_mode: 'brittle',
      ultimate_strength_pa: 380e6,
      hardening_modulus_pa: 0,
      fracture_strain: 0.0012,
      fracture_energy_j_m2: 42.5,
      friction_coeff: 0,
    },
    DEFAULT_MATERIALS
  );
  assert.equal(ceramic.materialId, 'sic_ceramic_custom');
  assert.ok(ceramic.customMaterial);
  assert.equal(ceramic.customMaterial.ultimateStrengthPa, 380e6);
  assert.equal(ceramic.customMaterial.hardeningModulusPa, 0);
  assert.equal(ceramic.customMaterial.fractureStrain, 0.0012);
  assert.equal(ceramic.customMaterial.fractureEnergyJM2, 42.5);
  assert.equal(ceramic.customMaterial.frictionCoeff, 0);
  assert.equal(ceramic.customMaterial.failureMode, 'brittle');
  assert.ok(ceramic.customMaterial.ultimateStrengthPa >= ceramic.customMaterial.yieldStrength);

  // 3. Backward compatibility: legacy 6-field / nullable payload derives valid defaults
  const legacy = mapRustMaterialToWebStudio(
    {
      name: 'Legacy Alloy',
      youngs_modulus_gpa: 190,
      poissons_ratio: 0.3,
      yield_strength_mpa: 400,
      density_kg_m3: 7900,
      failure_mode: 'ductile',
      ultimate_strength_pa: null,
      hardening_modulus_pa: undefined,
      fracture_strain: null,
      fracture_energy_j_m2: undefined,
      friction_coeff: null,
    },
    DEFAULT_MATERIALS
  );
  assert.ok(legacy.customMaterial);
  assert.ok(legacy.customMaterial.ultimateStrengthPa >= legacy.customMaterial.yieldStrength);
  assert.ok(legacy.customMaterial.hardeningModulusPa >= 0);
  assert.ok(legacy.customMaterial.fractureStrain > 0);
  assert.ok(legacy.customMaterial.fractureEnergyJM2 > 0);
  assert.ok(legacy.customMaterial.frictionCoeff >= 0);
});

test('mapRustDagNodesToWebStudio preserves parametric op types and safely falls back for empty or unknown ops', () => {
  const mapped = mapRustDagNodesToWebStudio([
    {
      id: 'f1',
      name: 'Helical Coil Spring',
      op_type: 'helix',
      enabled: true,
      params: { helix_radius: 0.0175, wire_radius: 0.0025, pitch: 0.012 },
    },
    {
      id: 'f2',
      name: 'Unknown Experimental Op',
      op_type: 'sweep_spline_v9',
      enabled: false,
      params: { steps: 12 },
    },
  ]);

  assert.equal(mapped.length, 2);
  assert.equal(mapped[0].type, 'helix');
  assert.equal(mapped[0].enabled, true);
  assert.equal(mapped[0].params.helix_radius, 0.0175);
  assert.equal(mapped[1].type, 'stl_import');
  assert.equal(mapped[1].enabled, false);

  const fallback = mapRustDagNodesToWebStudio([], 'Spring STL');
  assert.equal(fallback.length, 1);
  assert.equal(fallback[0].type, 'stl_import');
  assert.equal(fallback[0].name, 'Spring STL');
});

test('mapRustJointsToWebStudio converts rad/s motor velocity to RPM and preserves gear ratio', () => {
  const joints = mapRustJointsToWebStudio([
    {
      id: 'j_drive',
      part_a: 'world',
      part_b: 'gear_1',
      joint_type: 'revolute',
      anchor_a_m: [0, 0, 0],
      axis: [0, 0, 1],
      motor_target_velocity: Math.PI * 2, // 1 rev/sec = 60 RPM
      motor_max_force: 42,
    },
    {
      id: 'j_mesh',
      part_a: 'gear_1',
      part_b: 'gear_2',
      joint_type: 'gear',
      ratio: 0.5,
    },
  ]);

  assert.equal(joints.length, 2);
  assert.equal(joints[0].type, 'revolute');
  assert.equal(joints[0].motorSpeedRpm, 60);
  assert.equal(joints[0].motorTorqueNm, 42);
  assert.equal(joints[0].motorEnabled, true);
  assert.equal(joints[1].type, 'gear');
  assert.equal(joints[1].gearRatio, 0.5);
  assert.equal(joints[1].motorEnabled, false);
});

test('mapRustFeaSummaryToWebStudio maps verdict, element order, and staleness warning', () => {
  const safeRes = mapRustFeaSummaryToWebStudio('spring_1', {
    max_von_mises_mpa: 120,
    yield_strength_mpa: 350,
    safety_factor: 2.91,
    max_displacement_mm: 0.45,
    verdict: 'SAFE',
    node_count: 1450,
    element_count: 820,
    element_order: 2,
    is_stale: true,
  });

  assert.ok(safeRes);
  assert.equal(safeRes.status, 'SAFE');
  assert.equal(safeRes.elementOrder, 'TET10');
  assert.equal(safeRes.warnings?.length, 1);

  const failRes = mapRustFeaSummaryToWebStudio('bracket', {
    max_von_mises_mpa: 410,
    yield_strength_mpa: 350,
    safety_factor: 0.85,
    max_displacement_mm: 2.1,
    verdict: 'FAIL_YIELD',
    node_count: 900,
    element_count: 500,
    element_order: 1,
    is_stale: false,
  });
  assert.ok(failRes);
  assert.equal(failRes.status, 'FAILURE_YIELD_EXCEEDED');
  assert.equal(failRes.elementOrder, 'TET4');
});

test('mapLiveToolsToMcpHistory and shouldAutoFitCamera behave deterministically', () => {
  const history = mapLiveToolsToMcpHistory([
    {
      tool_name: 'add_feature_primitive',
      status: 'success',
      summary: 'Added helix to spring_1',
      timestamp_ms: 1700000000000,
      duration_ms: 14.37,
      params_preview: { part_id: 'spring_1', primitive_type: 'helix' },
    },
  ]);

  assert.equal(history.length, 1);
  assert.equal(history[0].toolName, 'add_feature_primitive');
  assert.equal(history[0].durationMs, 14.4);
  assert.equal(history[0].status, 'success');

  assert.equal(shouldAutoFitCamera(['piston_01'], ['spring_1'], false), true);
  assert.equal(shouldAutoFitCamera(['spring_1'], ['spring_1'], true), false);
  assert.equal(
    shouldAutoFitCamera(['spring_1', 'cap_1'], ['cap_1', 'spring_1'], true),
    false
  );
  assert.equal(
    shouldAutoFitCamera(['spring_1'], ['spring_1', 'cap_1'], true),
    true
  );
  assert.equal(sanitizeLivePartId('spring/1:test'), 'spring_1_test');
});

test('verifies P5-T65: mapRustMaterialToWebStudio and upsertMaterialsList update existing custom and overridden preset materials on divergence', () => {
  // 1. Initial registration of a custom material
  const v1 = mapRustMaterialToWebStudio(
    {
      name: 'Inconel 718 Live',
      youngs_modulus_gpa: 200,
      poissons_ratio: 0.29,
      yield_strength_mpa: 1035,
      density_kg_m3: 8190,
      failure_mode: 'ductile',
      ultimate_strength_pa: 1375e6,
      hardening_modulus_pa: 3.45e9,
      fracture_strain: 0.19,
      fracture_energy_j_m2: 52_000,
      friction_coeff: 0.17,
    },
    DEFAULT_MATERIALS
  );
  assert.equal(v1.materialId, 'inconel_718_live');
  assert.ok(v1.customMaterial);

  let studioMaterials = upsertMaterialsList(DEFAULT_MATERIALS, [
    v1.customMaterial,
  ]);
  assert.equal(studioMaterials.length, DEFAULT_MATERIALS.length + 1);

  // 2. Unchanged snapshot returns no customMaterial (idempotent)
  const unchanged = mapRustMaterialToWebStudio(
    {
      name: 'Inconel 718 Live',
      youngs_modulus_gpa: 200,
      poissons_ratio: 0.29,
      yield_strength_mpa: 1035,
      density_kg_m3: 8190,
      failure_mode: 'ductile',
      ultimate_strength_pa: 1375e6,
      hardening_modulus_pa: 3.45e9,
      fracture_strain: 0.19,
      fracture_energy_j_m2: 52_000,
      friction_coeff: 0.17,
    },
    studioMaterials
  );
  assert.equal(unchanged.materialId, 'inconel_718_live');
  assert.equal(unchanged.customMaterial, undefined);

  // 3. Re-defining the custom material with changed linear and Phase 5 nonlinear fields
  const v2 = mapRustMaterialToWebStudio(
    {
      name: 'Inconel 718 Live',
      youngs_modulus_gpa: 215,
      poissons_ratio: 0.31,
      yield_strength_mpa: 1120,
      density_kg_m3: 8250,
      failure_mode: 'brittle',
      ultimate_strength_pa: 1200e6,
      hardening_modulus_pa: 0,
      fracture_strain: 0.015,
      fracture_energy_j_m2: 1800,
      friction_coeff: 0.12,
    },
    studioMaterials
  );
  assert.equal(v2.materialId, 'inconel_718_live');
  assert.ok(v2.customMaterial);
  assert.equal(v2.customMaterial.id, 'inconel_718_live');
  assert.equal(v2.customMaterial.density, 8250);
  assert.equal(v2.customMaterial.youngsModulus, 215e9);
  assert.equal(v2.customMaterial.poissonsRatio, 0.31);
  assert.equal(v2.customMaterial.yieldStrength, 1120e6);
  assert.equal(v2.customMaterial.failureMode, 'brittle');
  assert.equal(v2.customMaterial.ultimateStrengthPa, 1200e6);
  assert.equal(v2.customMaterial.hardeningModulusPa, 0);
  assert.equal(v2.customMaterial.fractureStrain, 0.015);
  assert.equal(v2.customMaterial.fractureEnergyJM2, 1800);
  assert.equal(v2.customMaterial.frictionCoeff, 0.12);
  assert.ok(v2.customMaterial.ultimateStrengthPa >= v2.customMaterial.yieldStrength);

  studioMaterials = upsertMaterialsList(studioMaterials, [v2.customMaterial]);
  assert.equal(
    studioMaterials.length,
    DEFAULT_MATERIALS.length + 1,
    'upsert must update existing material in-place without duplicating entries'
  );
  const resolvedCustom = getMaterialById('inconel_718_live', studioMaterials);
  assert.equal(resolvedCustom.density, 8250);
  assert.equal(resolvedCustom.hardeningModulusPa, 0);
  assert.equal(resolvedCustom.fractureStrain, 0.015);

  // 4. Built-in preset matching all 11 fields does NOT emit a customMaterial override
  const matchingPreset = mapRustMaterialToWebStudio(
    {
      name: 'steel_carbon_aisi1045',
      youngs_modulus_gpa: 205,
      poissons_ratio: 0.29,
      yield_strength_mpa: 350,
      density_kg_m3: 7850,
      failure_mode: 'ductile',
      ultimate_strength_pa: 585e6,
      hardening_modulus_pa: 1.8e9,
      fracture_strain: 0.16,
      fracture_energy_j_m2: 28_000,
      friction_coeff: 0.25,
    },
    studioMaterials
  );
  assert.equal(matchingPreset.materialId, 'steel_1045');
  assert.equal(matchingPreset.customMaterial, undefined);

  // 5. Overriding a built-in preset in Rust updates physical fields while preserving preset metadata/PBR
  const overriddenPreset = mapRustMaterialToWebStudio(
    {
      name: 'steel_carbon_aisi1045',
      youngs_modulus_gpa: 205,
      poissons_ratio: 0.29,
      yield_strength_mpa: 480,
      density_kg_m3: 7850,
      failure_mode: 'ductile',
      ultimate_strength_pa: 640e6,
      hardening_modulus_pa: 2.1e9,
      fracture_strain: 0.11,
      fracture_energy_j_m2: 22_000,
      friction_coeff: 0.28,
    },
    studioMaterials
  );
  assert.equal(overriddenPreset.materialId, 'steel_1045');
  assert.ok(overriddenPreset.customMaterial);
  assert.equal(overriddenPreset.customMaterial.id, 'steel_1045');
  assert.equal(overriddenPreset.customMaterial.name, 'AISI 1045 Carbon Steel');
  assert.equal(overriddenPreset.customMaterial.category, 'Metal');
  assert.equal(overriddenPreset.customMaterial.colorHex, '#8b9bb4');
  assert.equal(overriddenPreset.customMaterial.yieldStrength, 480e6);
  assert.equal(overriddenPreset.customMaterial.fractureStrain, 0.11);
  assert.ok(overriddenPreset.customMaterial.ultimateStrengthPa >= overriddenPreset.customMaterial.yieldStrength);

  studioMaterials = upsertMaterialsList(studioMaterials, [
    overriddenPreset.customMaterial,
  ]);
  assert.equal(studioMaterials.length, DEFAULT_MATERIALS.length + 1);
  const resolvedSteel = getMaterialById('steel_1045', studioMaterials);
  assert.equal(resolvedSteel.yieldStrength, 480e6);
  assert.equal(resolvedSteel.fractureStrain, 0.11);

  // 6. Legacy 6-field update changing yield strength derives valid Phase 5 defaults (sigma_u >= sigma_y)
  const legacyUpdated = mapRustMaterialToWebStudio(
    {
      name: 'Inconel 718 Live',
      youngs_modulus_gpa: 215,
      poissons_ratio: 0.31,
      yield_strength_mpa: 1500,
      density_kg_m3: 8250,
      failure_mode: 'ductile',
    },
    studioMaterials
  );
  assert.ok(legacyUpdated.customMaterial);
  assert.equal(legacyUpdated.customMaterial.yieldStrength, 1500e6);
  assert.ok(
    legacyUpdated.customMaterial.ultimateStrengthPa >=
      legacyUpdated.customMaterial.yieldStrength
  );

  // 7. Empty updates array preserves exact reference
  assert.equal(upsertMaterialsList(studioMaterials, []), studioMaterials);
});

test('verifies P5-T69: mapRustJointsToWebStudio forwards gear axis_b to axisB and preserves legacy backward compatibility', () => {
  const sourceAxisA: [number, number, number] = [0, 0, 1];
  const sourceAxisB: [number, number, number] = [1, 0, 0];

  const joints = mapRustJointsToWebStudio([
    {
      id: 'j_bevel',
      part_a: 'pinion',
      part_b: 'crown_gear',
      joint_type: 'gear',
      axis: sourceAxisA,
      axis_b: sourceAxisB,
      ratio: 0.5,
    },
    {
      id: 'j_legacy_gear',
      part_a: 'spur_a',
      part_b: 'spur_b',
      joint_type: 'gear',
      axis: [0, 1, 0],
      ratio: 2.0,
    },
    {
      id: 'j_null_axis_b',
      part_a: 'world',
      part_b: 'shaft',
      joint_type: 'revolute',
      axis: [1, 0, 0],
      axis_b: null,
    },
  ]);

  assert.equal(joints.length, 3);

  // Bevel gear preserves both axis and axisB with defensive array copies
  assert.equal(joints[0].type, 'gear');
  assert.deepEqual(joints[0].axis, [0, 0, 1]);
  assert.deepEqual(joints[0].axisB, [1, 0, 0]);
  assert.equal(joints[0].gearRatio, 0.5);
  sourceAxisA[0] = 99;
  sourceAxisB[2] = 99;
  assert.deepEqual(joints[0].axis, [0, 0, 1]);
  assert.deepEqual(joints[0].axisB, [1, 0, 0]);

  // Legacy gear snapshot without axis_b remains backward compatible
  assert.equal(joints[1].type, 'gear');
  assert.deepEqual(joints[1].axis, [0, 1, 0]);
  assert.equal(joints[1].axisB, undefined);
  assert.equal(joints[1].gearRatio, 2.0);

  // Explicit null axis_b maps cleanly to undefined
  assert.equal(joints[2].type, 'revolute');
  assert.deepEqual(joints[2].axis, [1, 0, 0]);
  assert.equal(joints[2].axisB, undefined);
});

test('verifies P5-T99: markBakedLiveSyncMesh marks mesh non-mutatingly and is idempotent', () => {
  const baseMesh: MeshGeometryData = {
    vertices: new Float32Array([0, 0, 0, 1, 0, 0, 0, 1, 0]),
    normals: new Float32Array([0, 0, 1, 0, 0, 1, 0, 0, 1]),
    indices: new Uint32Array([0, 1, 2]),
    triangleCount: 1,
    vertexCount: 3,
    weldedVertexCount: 3,
    uniqueEdgeCount: 3,
    volume: 0.001,
    surfaceArea: 0.06,
    mass: 7.85,
    boundingBox: { min: [0, 0, 0] as [number, number, number], max: [0.1, 0.1, 0.1] as [number, number, number] },
    centerOfMass: [0, 0, 0] as [number, number, number],
    inertiaTensor: [0.01, 0.01, 0.01] as [number, number, number],
    isWatertight: true,
    isManifold: true,
    isOutwardOriented: true,
    eulerCharacteristic: 2,
    eulerGenus: 0,
    boundaryEdgesCount: 0,
    nonManifoldEdgesCount: 0,
    inconsistentEdgesCount: 0,
    degenerateTrianglesCount: 0,
    zeroNormalsCount: 0,
    detectedPlanarFaces: [],
  };
  const marked = markBakedLiveSyncMesh(baseMesh);
  assert.notEqual(marked, baseMesh);
  assert.equal(baseMesh.isBakedLiveSyncMesh, undefined);
  assert.equal(marked.isBakedLiveSyncMesh, true);
  assert.strictEqual(markBakedLiveSyncMesh(marked), marked);
});

test('verifies P5-T120: mapRustDagNodesToWebStudio preserves sculpt_clay_sphere, sculpt_bust_blank, subdivide_mesh, and sculpt_stroke', () => {
  const mapped = mapRustDagNodesToWebStudio([
    {
      id: 'n_sphere',
      name: 'Clay Sphere',
      op_type: 'sculpt_clay_sphere',
      enabled: true,
      params: { radius: 0.036, subdivisions: 3 },
    },
    {
      id: 'n_bust',
      name: 'Bust Blank',
      op_type: 'sculpt_bust_blank',
      enabled: true,
      params: { scale: 0.036, subdivisions: 3 },
    },
    {
      id: 'n_subdiv',
      name: 'Subdivide',
      op_type: 'subdivide_mesh',
      enabled: true,
      params: { iterations: 1, smooth_factor: 0.1 },
    },
    {
      id: 'n_stroke',
      name: 'Clay Buildup',
      op_type: 'sculpt_stroke',
      enabled: true,
      params: { brush: 'clay_buildup', radius_mm: 12, points_count: 8 },
    },
  ]);

  assert.deepEqual(
    mapped.map((n) => n.type),
    ['sculpt_clay_sphere', 'sculpt_bust_blank', 'subdivide_mesh', 'sculpt_stroke']
  );
  assert.equal(mapped[3].params.points_count, 8);
  assert.equal(mapped[3].params.points, undefined);
});

test('buildLivePartStlCacheKey invalidates cache when recreated part keeps same id, revision, and triangle_count', () => {
  const basePart = {
    id: 'hw_servo_wrist_ds3218',
    safe_id: 'hw_servo_wrist_ds3218',
    name: 'DS3218 Wrist Servo',
    revision: 1,
    is_fixed: false,
    material: {
      name: 'aluminum_6061_t6',
      youngs_modulus_gpa: 68.9,
      poissons_ratio: 0.33,
      yield_strength_mpa: 276,
      density_kg_m3: 2700,
      failure_mode: 'ductile',
    },
    triangle_count: 12,
    vertex_count: 24,
    volume_m3: 0.00001482,
    mass_kg: 0.04,
    bounding_box_m: [
      [0.0705, -0.0015, 0.25],
      [0.1095, 0.0175, 0.27],
    ] as [[number, number, number], [number, number, number]],
    stl_file: 'parts/hw_servo_wrist_ds3218.stl',
    dag: [],
  };

  // Legacy manifest without mesh_hash falls back to bounding_box_m + volume_m3 + vertex_count
  const movedLegacy = {
    ...basePart,
    bounding_box_m: [
      [0.0595, -0.001, 0.25],
      [0.0985, 0.018, 0.27],
    ] as [[number, number, number], [number, number, number]],
  };
  assert.notEqual(
    buildLivePartGeometrySignature(basePart),
    buildLivePartGeometrySignature(movedLegacy)
  );
  assert.notEqual(
    buildLivePartStlCacheKey(basePart, 'stdio', 1000),
    buildLivePartStlCacheKey(movedLegacy, 'stdio', 1000)
  );

  // Manifest with mesh_hash differentiates even identical bbox/volume/revision/triangles
  const withHashA = { ...basePart, mesh_hash: '0123456789abcdef' };
  const withHashB = { ...basePart, mesh_hash: 'fedcba9876543210' };
  assert.notEqual(
    buildLivePartStlCacheKey(withHashA, 'stdio', 1000),
    buildLivePartStlCacheKey(withHashB, 'stdio', 1000)
  );
  assert.equal(
    buildLivePartStlCacheKey(withHashA, 'stdio', 1000),
    buildLivePartStlCacheKey(withHashA, 'stdio', 2000)
  );
});


