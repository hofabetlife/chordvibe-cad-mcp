import test from 'node:test';
import assert from 'node:assert/strict';
import {
  buildDestructionForceVisuals,
  buildFeaForceAndSupportVisuals,
  buildKinematicsForceVisuals,
  computeForceArrowLengths,
  computePartWorldAabb,
  formatForceMagnitudeRu,
  formatTorqueMagnitudeRu,
} from '../force_vectors';
import { extractFrameForceTelemetry } from '../field_colormaps';
import { mapRustFeaAnnotationsToConditions } from '../live_sync_adapter';
import { DEFAULT_DESTRUCTION_CONFIG } from '../destruction_ui_config';
import { computeMeshMetrics } from '../mesh_metrics';
import type {
  CadPart,
  DestructionCache,
  DestructionCacheFrame,
  FeaSimulationResult,
  KinematicJoint,
  MeshGeometryData,
} from '../../types/cad';

function makeBoxPart(
  id: string,
  dims: [number, number, number] = [0.2, 0.04, 0.04],
  position: [number, number, number] = [0, 0, 0]
): CadPart {
  const [w, h, d] = dims;
  const hw = w / 2,
    hh = h / 2,
    hd = d / 2;
  const verts = new Float32Array([
    -hw, -hh, -hd,
    hw, hh, hd,
  ]);
  const normals = new Float32Array([0, 1, 0, 0, 1, 0]);
  const indices = new Uint32Array([0, 1, 0]);
  const mesh: MeshGeometryData = {
    ...computeMeshMetrics(verts, normals, indices, 7850),
    boundingBox: { min: [-hw, -hh, -hd], max: [hw, hh, hd] },
  };
  return {
    id,
    name: id,
    materialId: 'steel_1045',
    dag: [],
    mesh,
    visible: true,
    position,
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
  };
}

test('formatForceMagnitudeRu and formatTorqueMagnitudeRu format SI values cleanly', () => {
  assert.equal(formatForceMagnitudeRu(450), '450 Н');
  assert.equal(formatForceMagnitudeRu(-1200), '1.2 кН');
  assert.equal(formatForceMagnitudeRu(100000), '100 кН');
  assert.equal(formatForceMagnitudeRu(2_500_000), '2.5 МН');
  assert.equal(formatTorqueMagnitudeRu(185), '185 Н·м');
  assert.equal(formatTorqueMagnitudeRu(4.5), '4.5 Н·м');
});

test('buildFeaForceAndSupportVisuals places inward face compression tip-at-origin and outward tension tail-at-origin', () => {
  const beam = makeBoxPart('beam_1', [0.2, 0.04, 0.04], [0.1, 0, 0]);
  const worldAabb = computePartWorldAabb(beam);
  assert.ok(Math.abs(worldAabb.min[0] - 0) < 1e-6);
  assert.ok(Math.abs(worldAabb.max[0] - 0.2) < 1e-6);

  // Compressive force pressing down (-Y) on max_y top face -> tipAtOrigin = true
  const compress = buildFeaForceAndSupportVisuals({
    parts: [beam],
    selectedPartId: 'beam_1',
    feaResult: null,
    draftConditions: [
      { region: 'min_x', type: 'fixed' },
      { region: 'max_y', type: 'force', forceVector: [0, -4500, 0] },
    ],
    activeWorkbench: 'fea',
  });
  assert.ok(compress.supports.length >= 1);
  assert.ok(compress.forces.length >= 1);
  assert.equal(compress.forces[0].tipAtOrigin, true);
  assert.equal(compress.forces[0].label, 'F = 4.5 кН');
  assert.ok(Math.abs(compress.forces[0].origin[1] - 0.02) < 1e-6);

  // Tensile force pulling (+X) on max_x right face -> tipAtOrigin = false
  const feaRes: FeaSimulationResult = {
    partId: 'beam_1',
    nodeCount: 100,
    tetrahedraCount: 300,
    maxDisplacementMm: 0.1,
    maxVonMisesMPa: 50,
    minVonMisesMPa: 0,
    yieldStrengthMPa: 350,
    safetyFactor: 7,
    status: 'SAFE',
    solveTimeMs: 12,
    conditions: [
      { region: 'min_x', type: 'fixed' },
      { region: 'max_x', type: 'force', forceVector: [100000, 0, 0] },
    ],
  };
  const tension = buildFeaForceAndSupportVisuals({
    parts: [beam],
    selectedPartId: 'beam_1',
    feaResult: feaRes,
    activeWorkbench: 'modeling',
  });
  assert.equal(tension.forces[0].tipAtOrigin, false);
  assert.equal(tension.forces[0].label, 'F = 100 кН');
  assert.ok(Math.abs(tension.forces[0].origin[0] - 0.2) < 1e-6);
});

test('extractFrameForceTelemetry and buildDestructionForceVisuals preserve contact, hub reaction, and ramp loads', () => {
  const telemetry = extractFrameForceTelemetry({
    simulation_id: 'sim_1',
    frame_index: 5,
    total_frames: 10,
    time_s: 0.01,
    parts: [],
    contact_forces: [
      {
        pair_id: 'g1_g2',
        body_a: 'gear_1',
        body_b: 'gear_2',
        point_m: [0.05, 0.01, 0],
        normal: [1, 0, 0],
        normal_force_n: 3000,
        tangential_force_n: [0, 4000, 0],
      },
    ],
    hub_reactions: [
      {
        part_id: 'gear_1',
        hub_name: 'rev_1',
        kind: 'revolute',
        reaction_effort: 185,
        reaction_force_n: [-3000, -4000, 0],
        reaction_torque_nm: [0, 0, 185],
      },
    ],
  });

  assert.equal(telemetry.contactForceN, 3000);
  assert.equal(telemetry.contactForces.length, 1);
  assert.deepEqual(telemetry.contactForces[0].resultantForceN, [3000, 4000, 0]);
  assert.equal(telemetry.hubReactions.length, 1);
  assert.deepEqual(telemetry.hubReactions[0].reactionForceN, [-3000, -4000, 0]);

  const part = makeBoxPart('gear_1', [0.08, 0.08, 0.02]);
  const joint: KinematicJoint = {
    id: 'rev_1',
    name: 'rev_1',
    type: 'revolute',
    partA: 'ground',
    partB: 'gear_1',
    anchor: [0, 0, 0],
    axis: [0, 0, 1],
    motorSpeedRpm: 120,
    motorTorqueNm: 185,
    motorEnabled: true,
    currentAngleRad: 0,
  };
  const frame: DestructionCacheFrame = {
    frameIndex: 5,
    timeSec: 0.01,
    partStates: {
      gear_1: {
        position: [0, 0, 0],
        rotation: [0, 0, 0],
        stressRatio: 0.8,
        intact: true,
        partiallyFractured: false,
      },
    },
    shardPos: new Float32Array(0),
    shardQuat: new Float32Array(0),
    shardActive: new Uint8Array(0),
    shardStress: new Float32Array(0),
    sparks: new Float32Array(0),
    contactForces: telemetry.contactForces,
    hubReactions: telemetry.hubReactions,
    metrics: {
      peakStressMPa: 250,
      yieldLimitMPa: 350,
      contactForceN: 3000,
      kineticEnergyJ: 1,
      elasticEnergyJ: 1,
      plasticEnergyJ: 0,
      fractureEnergyJ: 0,
      maxPlasticStrainPct: 0,
      maxDamage: 0,
      maxDisplacementMm: 0.1,
      activeShardsCount: 0,
      totalShardsCount: 0,
      fracturedPartsCount: 0,
      intactPartsCount: 1,
      statusLabel: 'Контакт',
    },
  };
  const cache: DestructionCache = {
    id: 'rust_sim_1',
    createdAt: '',
    solverBackend: 'rust_fem_f64',
    solverLabel: 'Rust FEM f64',
    config: { ...DEFAULT_DESTRUCTION_CONFIG, scenarioMode: 'impact_crush' },
    fps: 60,
    totalFrames: 10,
    durationSec: 0.02,
    floorY: -0.04,
    contactPoint: [0.05, 0.01, 0],
    bakeTimeMs: 10,
    cacheBytes: 1024,
    shards: [],
    frames: [frame],
    events: [],
    appliedLoads: [{ partId: 'gear_1', face: 'max_y', force: [0, -2000, 0] }],
    forceCurve: { type: 'ramp', amplitude: 1, durationS: 0.02 },
    maxStressOverallMPa: 250,
    yieldStrengthRefMPa: 350,
    maxPlasticStrainOverallPct: 0.1,
    maxDamageOverall: 0.01,
    maxEnergyOverallJ: 2,
  };

  const visuals = buildDestructionForceVisuals({
    cache,
    frame,
    parts: [part],
    joints: [joint],
  });
  const categories = new Set(visuals.map((v) => v.category));
  assert.ok(categories.has('contact'));
  assert.ok(categories.has('reaction'));
  assert.ok(categories.has('applied_fea'));

  const rampLoad = visuals.find((v) => v.category === 'applied_fea')!;
  // At t=0.01 out of durationS=0.02, ramp force is 0.5 * 2000 = 1000 N
  assert.ok(Math.abs(rampLoad.magnitudeN - 1000) < 1e-6);
  assert.equal(rampLoad.tipAtOrigin, true);

  const lengths = computeForceArrowLengths(visuals, 0.15);
  assert.equal(lengths.length, visuals.length);
  assert.ok(lengths.every((l) => Number.isFinite(l) && l > 0));
});

test('buildKinematicsForceVisuals and mapRustFeaAnnotationsToConditions produce valid force visuals', () => {
  const part = makeBoxPart('slider', [0.06, 0.04, 0.04]);
  const joint: KinematicJoint = {
    id: 'j_prism',
    name: 'j_prism',
    type: 'prismatic',
    partA: 'ground',
    partB: 'slider',
    anchor: [0, 0, 0],
    axis: [1, 0, 0],
    motorSpeedRpm: 0,
    motorLinearSpeedMs: 0.5,
    motorTorqueNm: 120,
    motorEnabled: true,
    currentAngleRad: 0,
  };
  const kinVisuals = buildKinematicsForceVisuals({
    parts: [part],
    joints: [joint],
    activeWorkbench: 'simulation',
    isSimulatingPhysics: true,
  });
  assert.equal(kinVisuals.length, 1);
  assert.equal(kinVisuals[0].category, 'motor_drive');
  assert.equal(kinVisuals[0].label, 'F = 120 Н');

  const mapped = mapRustFeaAnnotationsToConditions([
    { kind: 'fixed_constraint', position: [-0.1, 0, 0], normal: [0, 1, 0] },
    { kind: 'force_vector', origin: [0.1, 0, 0], direction: [0, -500, 0], label: '500N' },
  ]);
  assert.equal(mapped.length, 2);
  assert.equal(mapped[0].type, 'fixed');
  assert.equal(mapped[1].type, 'force');
  assert.deepEqual(mapped[1].forceVector, [0, -500, 0]);
});
