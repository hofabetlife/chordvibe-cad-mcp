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
import {
  DEFAULT_FORCE_CATEGORY_FILTER,
  hitTestForceCallouts,
  layoutScreenCallouts,
  parseCalloutTextRuns,
  selectForceCalloutCandidates,
  type ForceCalloutAnchor,
  type ScreenCalloutCandidate,
} from '../force_label_layout';
import { extractFrameForceTelemetry } from '../field_colormaps';
import {
  mapRustFeaAnnotationsToConditions,
  type LivePhysicsSimulation,
} from '../live_sync_adapter';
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

test('buildKinematicsForceVisuals renders curved right-hand-rule torque arcs on 3-gear train and true 3D reactions', () => {
  const base: CadPart = { ...makeBoxPart('base_frame', [0.18, 0.09, 0.008], [0, 0, 0]), isFixed: true };
  const g1 = makeBoxPart('gear_1', [0.036, 0.036, 0.012], [0, 0, 0.015]);
  const g2 = makeBoxPart('gear_2', [0.052, 0.052, 0.012], [0.0402, 0, 0.015]);
  const g3 = makeBoxPart('gear_3', [0.068, 0.068, 0.012], [0.0964, 0, 0.015]);

  const joints: KinematicJoint[] = [
    {
      id: 'rev_gear_1',
      name: 'rev_gear_1',
      type: 'revolute',
      partA: 'base_frame',
      partB: 'gear_1',
      anchor: [0, 0, 0.015],
      axis: [0, 0, 1],
      motorSpeedRpm: 60,
      motorTorqueNm: 50,
      motorEnabled: true,
      currentAngleRad: 0,
    },
    {
      id: 'rev_gear_2',
      name: 'rev_gear_2',
      type: 'revolute',
      partA: 'base_frame',
      partB: 'gear_2',
      anchor: [0.0402, 0, 0.015],
      axis: [0, 0, 1],
      motorSpeedRpm: 0,
      motorTorqueNm: 0,
      motorEnabled: false,
      currentAngleRad: 0,
    },
    {
      id: 'rev_gear_3',
      name: 'rev_gear_3',
      type: 'revolute',
      partA: 'base_frame',
      partB: 'gear_3',
      anchor: [0.0964, 0, 0.015],
      axis: [0, 0, 1],
      motorSpeedRpm: 0,
      motorTorqueNm: 0,
      motorEnabled: false,
      currentAngleRad: 0,
    },
    {
      id: 'gear_mesh_1_2',
      name: 'gear_mesh_1_2',
      type: 'gear',
      partA: 'gear_1',
      partB: 'gear_2',
      anchor: [0, 0, 0],
      axis: [0, 0, 1],
      axisB: [0, 0, 1],
      gearRatio: 16 / 24,
      motorSpeedRpm: 0,
      motorTorqueNm: 0,
      motorEnabled: false,
      currentAngleRad: 0,
    },
    {
      id: 'gear_mesh_2_3',
      name: 'gear_mesh_2_3',
      type: 'gear',
      partA: 'gear_2',
      partB: 'gear_3',
      anchor: [0, 0, 0],
      axis: [0, 0, 1],
      axisB: [0, 0, 1],
      gearRatio: 24 / 32,
      motorSpeedRpm: 0,
      motorTorqueNm: 0,
      motorEnabled: false,
      currentAngleRad: 0,
    },
  ];

  // 1. Legacy scalar-only snapshot: must produce curved torque arcs (CCW, CW, CCW) and NO fabricated axis reaction arrows
  const scalarSim: LivePhysicsSimulation = {
    success: true,
    duration_s: 2.0,
    step_count: 200,
    step_size_s: 0.01,
    peak_joint_forces: { rev_gear_1: 0.66, rev_gear_2: 1.54, rev_gear_3: 2.78 },
    collisions: [],
    trajectories: [
      {
        part_id: 'gear_1',
        samples: [
          { time_s: 0, position_m: [0, 0, 0], orientation_quat: [0, 0, 0, 1], linear_velocity_m_s: [0, 0, 0], angular_velocity_rad_s: [0, 0, 0] },
          { time_s: 0.1, position_m: [0, 0, 0], orientation_quat: [0, 0, 0.3, 0.95], linear_velocity_m_s: [0, 0, 0], angular_velocity_rad_s: [0, 0, 6.2831853] },
        ],
      },
      {
        part_id: 'gear_2',
        samples: [
          { time_s: 0, position_m: [0, 0, 0], orientation_quat: [0, 0, 0, 1], linear_velocity_m_s: [0, 0, 0], angular_velocity_rad_s: [0, 0, 0] },
          { time_s: 0.1, position_m: [0, 0, 0], orientation_quat: [0, 0, -0.2, 0.98], linear_velocity_m_s: [0, 0, 0], angular_velocity_rad_s: [0, 0, -4.1887902] },
        ],
      },
      {
        part_id: 'gear_3',
        samples: [
          { time_s: 0, position_m: [0, 0, 0], orientation_quat: [0, 0, 0, 1], linear_velocity_m_s: [0, 0, 0], angular_velocity_rad_s: [0, 0, 0] },
          { time_s: 0.1, position_m: [0, 0, 0], orientation_quat: [0, 0, 0.15, 0.99], linear_velocity_m_s: [0, 0, 0], angular_velocity_rad_s: [0, 0, 3.14159265] },
        ],
      },
    ],
  };

  const visualsAt0 = buildKinematicsForceVisuals({
    parts: [base, g1, g2, g3],
    joints,
    livePhysicsSimulation: scalarSim,
    livePhysicsTimeSec: 0,
    activeWorkbench: 'simulation',
    isSimulatingPhysics: true,
  });

  assert.equal(visualsAt0.length, 3);
  assert.ok(visualsAt0.every((v) => v.shape === 'torque_arc'));
  assert.ok(visualsAt0[0].force[2] > 0, 'gear_1 rotates CCW (+Z)');
  assert.ok(visualsAt0[1].force[2] < 0, 'gear_2 rotates CW (-Z)');
  assert.ok(visualsAt0[2].force[2] > 0, 'gear_3 rotates CCW (+Z)');
  assert.ok(visualsAt0[0].arcRadius! < 0.018, 'gear_1 arc fits within gear_1 radius');
  assert.ok(visualsAt0[1].arcRadius! < 0.026, 'gear_2 arc fits within gear_2 radius');
  assert.ok(visualsAt0[2].arcRadius! < 0.034, 'gear_3 arc fits within gear_3 radius');

  // Verify arcRadius stays constant when gear_2 rotates 45 degrees (no AABB pulsing)
  const g2Rotated: CadPart = { ...g2, rotation: [0, 0, Math.PI / 4] };
  const visualsRotated = buildKinematicsForceVisuals({
    parts: [base, g1, g2Rotated, g3],
    joints,
    livePhysicsSimulation: scalarSim,
    livePhysicsTimeSec: 0.1,
    activeWorkbench: 'simulation',
    isSimulatingPhysics: true,
  });
  assert.ok(
    Math.abs(visualsRotated[1].arcRadius! - visualsAt0[1].arcRadius!) < 1e-9,
    'torque arc radius must not pulse as gear rotates'
  );

  // 2. Full 3D joint_reactions payload: renders true 3D radial bearing reaction (along +Y, NOT fake +Z)
  const fullSim: LivePhysicsSimulation = {
    ...scalarSim,
    joint_reactions: [
      {
        joint_id: 'rev_gear_2',
        peak_force_on_a_n: [0, -12.5, 0] as [number, number, number],
        peak_torque_on_a_nm: [0, 0, 0] as [number, number, number],
        samples: [
          {
            time_s: 0.1,
            force_on_a_n: [0, -12.5, 0] as [number, number, number],
            torque_on_a_nm: [0, 0, 0] as [number, number, number],
          },
        ],
      },
    ],
  };
  const visualsWithReactions = buildKinematicsForceVisuals({
    parts: [base, g1, g2, g3],
    joints,
    livePhysicsSimulation: fullSim,
    livePhysicsTimeSec: 0.1,
    activeWorkbench: 'simulation',
    isSimulatingPhysics: true,
  });
  const react2 = visualsWithReactions.find((v) => v.id === 'kin_react_rev_gear_2');
  assert.ok(react2, 'true 3D reaction vector should be rendered');
  assert.equal(react2.shape, 'arrow');
  // Reaction ON moving gear_2 is -force_on_a_n = [0, +12.5, 0]
  assert.ok(Math.abs(react2.force[0]) < 1e-6);
  assert.ok(Math.abs(react2.force[1] - 12.5) < 1e-6);
  assert.ok(Math.abs(react2.force[2]) < 1e-6);
});

test('selectForceCalloutCandidates deduplicates symmetric planetary labels, suppresses noise, and respects hover/modes', () => {
  const anchors: ForceCalloutAnchor[] = [
    {
      id: 'sun_drive',
      category: 'motor_drive',
      label: 'M = 10 Н·м · 60 об/мин',
      colorHex: 0x10b981,
      magnitudeN: 10,
      worldOrigin: [0, 0, 0],
      worldAnchor: [0, 0.015, 0],
      worldOutward: [0, 1, 0],
      isPrimaryDrive: true,
    },
    {
      id: 'carrier_spin',
      category: 'motor_drive',
      label: 'ω = 15 об/мин',
      colorHex: 0x38bdf8,
      magnitudeN: 1.57,
      worldOrigin: [0, 0, 0],
      worldAnchor: [0, 0.028, 0],
      worldOutward: [0, 1, 0],
    },
    // Three symmetric planet gears with identical angular speed
    ...[1, 2, 3].map((idx) => ({
      id: `planet_spin_${idx}`,
      category: 'motor_drive' as const,
      label: 'ω = 30 об/мин',
      colorHex: 0x38bdf8,
      magnitudeN: 3.14,
      worldOrigin: [0.02 * idx, 0, 0] as [number, number, number],
      worldAnchor: [0.02 * idx, 0.01, 0] as [number, number, number],
      worldOutward: [0, 1, 0] as [number, number, number],
    })),
    // One strong gear contact + three weak 0.5 N noise contacts
    {
      id: 'mesh_peak',
      category: 'contact',
      label: 'F_t = 6.2 Н',
      colorHex: 0xf97316,
      magnitudeN: 6.2,
      worldOrigin: [0.01, 0.01, 0],
      worldAnchor: [0.02, 0.01, 0],
      worldOutward: [1, 0, 0],
    },
    ...[1, 2, 3].map((idx) => ({
      id: `mesh_noise_${idx}`,
      category: 'contact' as const,
      label: 'F_t = 0.5 Н',
      colorHex: 0xf97316,
      magnitudeN: 0.5,
      worldOrigin: [-0.01 * idx, 0, 0] as [number, number, number],
      worldAnchor: [-0.01 * idx, 0.01, 0] as [number, number, number],
      worldOutward: [0, 1, 0] as [number, number, number],
    })),
    // Bearing reactions
    {
      id: 'react_peak',
      category: 'reaction',
      label: 'R = 3.8 Н',
      colorHex: 0x22d3ee,
      magnitudeN: 3.8,
      worldOrigin: [0, -0.02, 0],
      worldAnchor: [0, -0.03, 0],
      worldOutward: [0, -1, 0],
    },
    {
      id: 'react_small',
      category: 'reaction',
      label: 'R = 1.1 Н',
      colorHex: 0x22d3ee,
      magnitudeN: 1.1,
      worldOrigin: [0.02, 0.02, 0],
      worldAnchor: [0.03, 0.03, 0],
      worldOutward: [1, 1, 0],
    },
  ];

  // Auto mode: suppresses 0.5 N noise (<14% of 6.2 N), deduplicates 3 planets into 1 with duplicateCount=3, caps at 6
  const autoRes = selectForceCalloutCandidates({
    anchors,
    mode: 'auto',
    categoryFilter: DEFAULT_FORCE_CATEGORY_FILTER,
    maxAutoLabels: 6,
  });
  assert.ok(autoRes.selected.length <= 6);
  assert.ok(autoRes.selected.some((s) => s.anchor.id === 'sun_drive'));
  assert.ok(autoRes.selected.some((s) => s.anchor.id === 'mesh_peak'));
  assert.ok(autoRes.selected.some((s) => s.anchor.id === 'react_peak'));
  assert.ok(!autoRes.selected.some((s) => s.anchor.id.startsWith('mesh_noise_')));
  const planetRep = autoRes.selected.find((s) => s.anchor.label === 'ω = 30 об/мин');
  assert.ok(planetRep, 'deduplicated planet speed representative should be included');
  assert.equal(planetRep.duplicateCount, 3);

  // Hovering a normally suppressed noise vector must reveal it immediately
  const hoveredNoise = selectForceCalloutCandidates({
    anchors,
    mode: 'auto',
    categoryFilter: DEFAULT_FORCE_CATEGORY_FILTER,
    hoveredId: 'mesh_noise_2',
    maxAutoLabels: 5,
  });
  assert.ok(hoveredNoise.selected.some((s) => s.anchor.id === 'mesh_noise_2' && s.hovered));

  // Hover-only mode shows nothing when nothing is hovered, and only the hovered item otherwise
  const hoverEmpty = selectForceCalloutCandidates({
    anchors,
    mode: 'hover',
    categoryFilter: DEFAULT_FORCE_CATEGORY_FILTER,
    hoveredId: null,
  });
  assert.equal(hoverEmpty.selected.length, 0);
  const hoverOne = selectForceCalloutCandidates({
    anchors,
    mode: 'hover',
    categoryFilter: DEFAULT_FORCE_CATEGORY_FILTER,
    hoveredId: 'carrier_spin',
  });
  assert.equal(hoverOne.selected.length, 1);
  assert.equal(hoverOne.selected[0].anchor.id, 'carrier_spin');

  // Off mode returns zero labels
  const offRes = selectForceCalloutCandidates({
    anchors,
    mode: 'off',
    categoryFilter: DEFAULT_FORCE_CATEGORY_FILTER,
  });
  assert.equal(offRes.selected.length, 0);

  // Category filtering hides disabled categories
  const noReactions = selectForceCalloutCandidates({
    anchors,
    mode: 'all',
    categoryFilter: { ...DEFAULT_FORCE_CATEGORY_FILTER, reaction: false },
  });
  assert.ok(noReactions.selected.every((s) => s.anchor.category !== 'reaction'));
});

test('layoutScreenCallouts resolves coaxial and dense clustered labels with zero overlaps inside viewport bounds', () => {
  // Simulate 10 tightly clustered & coaxial planetary gearbox labels at center (400, 300)
  const candidates: ScreenCalloutCandidate[] = [
    { id: 'coax_1', category: 'motor_drive', label: 'M = 10 Н·м · 60 об/мин', duplicateCount: 1, colorHex: 0x10b981, ax: 400, ay: 300, ox: 400, oy: 300, dirX: 0, dirY: -1, width: 150, height: 22, priority: 360, hovered: false },
    { id: 'coax_2', category: 'motor_drive', label: 'ω = 15 об/мин', duplicateCount: 1, colorHex: 0x38bdf8, ax: 400, ay: 300, ox: 400, oy: 300, dirX: 0, dirY: -1, width: 108, height: 22, priority: 220, hovered: false },
    { id: 'coax_3', category: 'reaction', label: 'R = 3.8 Н', duplicateCount: 1, colorHex: 0x22d3ee, ax: 402, ay: 301, ox: 400, oy: 300, dirX: -1, dirY: 0.4, width: 82, height: 22, priority: 250, hovered: false },
    { id: 'c_4', category: 'contact', label: 'F_t = 6.2 Н', duplicateCount: 1, colorHex: 0xf97316, ax: 424, ay: 318, ox: 405, oy: 305, dirX: 1, dirY: 0.6, width: 88, height: 22, priority: 300, hovered: false },
    { id: 'c_5', category: 'contact', label: 'F_t = 0.5 Н', duplicateCount: 1, colorHex: 0xf97316, ax: 382, ay: 274, ox: 395, oy: 290, dirX: -0.6, dirY: -1, width: 88, height: 22, priority: 292, hovered: false },
    { id: 'c_6', category: 'contact', label: 'F_t = 0.5 Н', duplicateCount: 1, colorHex: 0xf97316, ax: 425, ay: 312, ox: 410, oy: 302, dirX: 0.8, dirY: 0.5, width: 88, height: 22, priority: 291, hovered: false },
    { id: 'c_7', category: 'reaction', label: 'R = 1.1 Н', duplicateCount: 1, colorHex: 0x22d3ee, ax: 416, ay: 278, ox: 405, oy: 290, dirX: 0.5, dirY: -0.8, width: 82, height: 22, priority: 245, hovered: false },
    { id: 'c_8', category: 'reaction', label: 'R = 1.7 Н', duplicateCount: 1, colorHex: 0x22d3ee, ax: 380, ay: 325, ox: 392, oy: 312, dirX: -0.7, dirY: 0.7, width: 82, height: 22, priority: 246, hovered: false },
    { id: 'c_9', category: 'motor_drive', label: 'ω = 30 об/мин', duplicateCount: 3, colorHex: 0x38bdf8, ax: 418, ay: 266, ox: 418, oy: 280, dirX: 0.4, dirY: -1, width: 126, height: 22, priority: 225, hovered: false },
    { id: 'c_10', category: 'applied_fea', label: 'F = 120 Н', duplicateCount: 1, colorHex: 0xff3b30, ax: 372, ay: 298, ox: 390, oy: 298, dirX: -1, dirY: 0, width: 84, height: 22, priority: 410, hovered: false },
  ];

  const bounds = {
    x: 0,
    y: 0,
    width: 800,
    height: 600,
    padTop: 56,
    padRight: 16,
    padBottom: 56,
    padLeft: 16,
  };
  const placed = layoutScreenCallouts(candidates, bounds, 7);
  const visible = placed.filter((p) => !p.hiddenByOverlap);
  assert.equal(visible.length, candidates.length, 'all 10 labels should fit cleanly in 800x600');

  // Verify zero pairwise box overlaps and strict safe viewport clamping
  for (let i = 0; i < visible.length; i++) {
    const a = visible[i];
    assert.ok(a.boxX >= bounds.padLeft - 1, `${a.id} left bound`);
    assert.ok(a.boxY >= bounds.padTop - 1, `${a.id} top bound`);
    assert.ok(a.boxX + a.width <= bounds.width - bounds.padRight + 1, `${a.id} right bound`);
    assert.ok(a.boxY + a.height <= bounds.height - bounds.padBottom + 1, `${a.id} bottom bound`);
    for (let j = i + 1; j < visible.length; j++) {
      const b = visible[j];
      const overlapX = Math.min(a.boxX + a.width, b.boxX + b.width) - Math.max(a.boxX, b.boxX);
      const overlapY = Math.min(a.boxY + a.height, b.boxY + b.height) - Math.max(a.boxY, b.boxY);
      assert.ok(
        !(overlapX > 0 && overlapY > 0),
        `labels ${a.id} and ${b.id} must not overlap (overlapX=${overlapX}, overlapY=${overlapY})`
      );
    }
  }

  // Verify subscript parsing and hit-testing
  const runs = parseCalloutTextRuns('F_t = 6.2 Н');
  assert.deepEqual(runs, [
    { text: 'F', subscript: false },
    { text: 't', subscript: true },
    { text: ' = 6.2 Н', subscript: false },
  ]);

  const hitPill = hitTestForceCallouts(
    visible[0].boxX + 10,
    visible[0].boxY + 10,
    visible,
    []
  );
  assert.equal(hitPill, visible[0].id);

  const hitArrow = hitTestForceCallouts(415, 311, [], [
    { id: 'c_4', ox: 405, oy: 305, ax: 424, ay: 318 },
  ]);
  assert.equal(hitArrow, 'c_4');
});
