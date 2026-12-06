import test from 'node:test';
import assert from 'node:assert/strict';
import http from 'node:http';
import type { AddressInfo } from 'node:net';
import type {
  CadPart,
  DestructionSimConfig,
  KinematicJoint,
  MaterialSpec,
  MeshGeometryData,
} from '../../types/cad';
import { DEFAULT_MATERIALS } from '../materials';
import {
  buildRustSceneSyncPlan,
  resolveRustEndpoint,
  resolveRustMaterialForPart,
} from '../rust_scene_sync';
import {
  bakeNativeCoupledSimulation,
  probeWindowsMcpServer,
  RustBakeCancelledError,
} from '../native_bridge';

function makeDummyMesh(size = 0.04): MeshGeometryData {
  const h = size / 2;
  return {
    vertices: new Float32Array([-h, -h, -h, h, -h, -h, 0, h, h]),
    normals: new Float32Array([0, 0, 1, 0, 0, 1, 0, 0, 1]),
    indices: new Uint32Array([0, 1, 2]),
    vertexCount: 3,
    triangleCount: 1,
    boundingBox: { min: [-h, -h, -h], max: [h, h, h] },
    volume: size ** 3,
    surfaceArea: 6 * size * size,
    mass: 0.25,
    centerOfMass: [0, 0, 0],
    inertiaTensor: [1e-4, 1e-4, 1e-4],
    isWatertight: true,
    isManifold: true,
    isOutwardOriented: true,
    eulerCharacteristic: 2,
    eulerGenus: 0,
    weldedVertexCount: 3,
    uniqueEdgeCount: 3,
    boundaryEdgesCount: 0,
    nonManifoldEdgesCount: 0,
    inconsistentEdgesCount: 0,
    degenerateTrianglesCount: 0,
    zeroNormalsCount: 0,
    detectedPlanarFaces: [],
  };
}

function makeDualGearClashScene(): {
  parts: CadPart[];
  joints: KinematicJoint[];
  config: DestructionSimConfig;
} {
  // Mirrors Web Studio `gears_clash_destruction` preset (Z1=18, Z2=22, module=2.2mm -> pitchSum=44.0mm, outerSum=48.4mm, initial dist=50.8mm)
  const gearA: CadPart = {
    id: 'clash_gear_left',
    name: 'Левая шестерня Z=18',
    materialId: 'steel_1045',
    visible: true,
    isFixed: false,
    position: [-0.0254, 0, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    dag: [
      {
        id: 'n_gear_a',
        name: 'Spur Gear Z=18',
        type: 'spur_gear',
        enabled: true,
        params: {
          teeth: 18,
          module: 2.2,
          face_width: 0.016,
          pressure_angle_deg: 20,
          bore_diameter: 0.012,
        },
      },
    ],
    mesh: makeDummyMesh(0.052),
  };

  const gearB: CadPart = {
    id: 'clash_gear_right',
    name: 'Правая шестерня Z=22',
    materialId: 'alu_6061',
    visible: true,
    isFixed: false,
    position: [0.0254, 0, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    dag: [
      {
        id: 'n_gear_b',
        name: 'Spur Gear Z=22',
        type: 'spur_gear',
        enabled: true,
        params: {
          teeth: 22,
          module: 2.2,
          face_width: 0.012,
          pressure_angle_deg: 20,
          bore_diameter: 0.014,
        },
      },
    ],
    mesh: makeDummyMesh(0.052),
  };

  const bench: CadPart = {
    id: 'test_rig_bench',
    name: 'Станина стенда',
    materialId: 'steel_1020',
    visible: true,
    isFixed: true,
    position: [0, -0.04, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    dag: [
      {
        id: 'n_bench',
        name: 'Rig Bench',
        type: 'box',
        enabled: true,
        params: { width: 0.16, height: 0.012, depth: 0.08 },
      },
    ],
    mesh: makeDummyMesh(0.1),
  };

  const joints: KinematicJoint[] = [
    {
      id: 'rev_left',
      name: 'Вал левой шестерни',
      type: 'revolute',
      partA: 'test_rig_bench',
      partB: 'clash_gear_left',
      anchor: [-0.0254, 0, 0],
      axis: [0, 0, 1],
      motorEnabled: true,
      motorSpeedRpm: 180,
      motorTorqueNm: 240,
      currentAngleRad: 0,
    },
    {
      id: 'rev_right',
      name: 'Вал правой шестерни',
      type: 'revolute',
      partA: 'test_rig_bench',
      partB: 'clash_gear_right',
      anchor: [0.0254, 0, 0],
      axis: [0, 0, 1],
      motorEnabled: true,
      motorSpeedRpm: 180,
      motorTorqueNm: 240,
      currentAngleRad: 0,
    },
  ];

  const config: DestructionSimConfig = {
    scenarioMode: 'counter_clash',
    durationSec: 2.5,
    fps: 60,
    motorRpmLeft: 210,
    motorRpmRight: 210,
    impactTorqueNm: 280,
    brittleness: 0.65,
    shardCountPerPart: 24,
    gravityY: -9.81,
    restitution: 0.32,
    seed: 1337,
  };

  return { parts: [gearA, gearB, bench], joints, config };
}

test('resolveRustEndpoint normalizes proxy/http URLs and rejects unsafe schemes', () => {
  for (const proxyVal of ['', '  ', 'auto', 'same-origin', '/api']) {
    const r = resolveRustEndpoint(proxyVal);
    assert.equal(r.ok, true);
    if (r.ok) {
      assert.equal(r.isSameOriginProxy, true);
      assert.equal(r.mcpUrl, '/api/mcp');
      assert.equal(r.coupledSimBaseUrl, '/api/coupled-sim');
      assert.equal(r.statusUrl, '/api/rust/status');
    }
  }

  const direct = resolveRustEndpoint('http://127.0.0.1:8080///');
  assert.equal(direct.ok, true);
  if (direct.ok) {
    assert.equal(direct.isSameOriginProxy, false);
    assert.equal(direct.endpointUrl, 'http://127.0.0.1:8080');
    assert.equal(direct.mcpUrl, 'http://127.0.0.1:8080/message');
    assert.equal(direct.coupledSimBaseUrl, 'http://127.0.0.1:8080/api/coupled-sim');
  }

  for (const bad of ['javascript:alert(1)', 'file:///etc/passwd', 'not-a-url']) {
    const r = resolveRustEndpoint(bad);
    assert.equal(r.ok, false);
  }
});

test('resolveRustMaterialForPart maps built-ins canonically and defines custom materials', () => {
  const alu = resolveRustMaterialForPart('alu_6061', DEFAULT_MATERIALS);
  assert.equal(alu.rustMaterialId, 'aluminum_6061_t6');
  assert.equal(alu.defineMaterialOp, undefined);

  const steel = resolveRustMaterialForPart('steel_1045', DEFAULT_MATERIALS);
  assert.equal(steel.rustMaterialId, 'steel_carbon_aisi1045');
  assert.equal(steel.defineMaterialOp, undefined);

  const customMat: MaterialSpec = {
    id: 'inconel_718',
    name: 'Inconel 718',
    category: 'Metal',
    density: 8190,
    youngsModulus: 205e9,
    poissonsRatio: 0.29,
    yieldStrength: 1035e6,
    ultimateStrengthPa: 1240e6,
    hardeningModulusPa: 3.2e9,
    fractureStrain: 0.14,
    fractureEnergyJM2: 45000,
    frictionCoeff: 0.22,
    failureMode: 'ductile',
    colorHex: '#9ca3af',
    metalness: 0.85,
    roughness: 0.3,
  };

  const custom = resolveRustMaterialForPart('inconel_718', [
    ...DEFAULT_MATERIALS,
    customMat,
  ]);
  assert.equal(custom.rustMaterialId, 'inconel_718');
  assert.ok(custom.defineMaterialOp);
  assert.equal(custom.defineMaterialOp.tool, 'define_material');
  assert.equal(custom.defineMaterialOp.args.young_modulus_gpa, 205);
  assert.equal(custom.defineMaterialOp.args.failure_mode, 'ductile');
});

test('buildRustSceneSyncPlan converts gear module mm->m, closes air gap, maps ground joints & motors', () => {
  const { parts, joints, config } = makeDualGearClashScene();
  const plan = buildRustSceneSyncPlan(
    parts,
    joints,
    DEFAULT_MATERIALS,
    config,
    'high'
  );

  // First op must set units to meters
  assert.equal(plan.operations[0].tool, 'set_units');
  assert.equal(plan.operations[0].args.length_unit, 'm');

  // Bench excluded from active destructible parts
  assert.deepEqual(plan.activePartIds, ['clash_gear_left', 'clash_gear_right']);

  // Spur gear module converted from 2.2 mm -> 0.0022 m
  const gearPrimitives = plan.operations.filter(
    (op) =>
      op.tool === 'add_feature_primitive' &&
      op.args.primitive_type === 'spur_gear'
  );
  assert.equal(gearPrimitives.length, 2);
  const firstParams = gearPrimitives[0].args.params as Record<string, unknown>;
  assert.equal(firstParams.module, 0.0022);
  assert.equal(firstParams.teeth, 18);

  // Air-gap shafts (50.8 mm > outerSum 48.4 mm) closed to pitchSum + 0.55 mm = 44.55 mm
  const transforms = plan.operations.filter((op) => op.tool === 'transform_part');
  assert.equal(transforms.length, 2);
  const tLeft = transforms[0].args.translation as [number, number, number];
  const tRight = transforms[1].args.translation as [number, number, number];
  const newDist = Math.hypot(tRight[0] - tLeft[0], tRight[1] - tLeft[1]);
  assert.ok(
    Math.abs(newDist - 0.04455) < 1e-5,
    `Expected shaft spacing ~0.04455m, got ${newDist}`
  );

  // Joints mapped bench -> "ground", BOTH anchor_a and anchor_b match baked world shaft centers, plus automatic gear metadata coupling
  const createJoints = plan.operations.filter((op) => op.tool === 'create_joint');
  assert.equal(createJoints.length, 3);
  assert.equal(createJoints[0].args.part_a, 'ground');
  assert.deepEqual(createJoints[0].args.anchor_a, tLeft);
  assert.deepEqual(createJoints[0].args.anchor_b, tLeft);
  assert.equal(createJoints[1].args.part_a, 'ground');
  assert.deepEqual(createJoints[1].args.anchor_a, tRight);
  assert.deepEqual(createJoints[1].args.anchor_b, tRight);
  assert.equal(createJoints[2].args.joint_type, 'gear');

  // Both revolute joints receive motors driven by config RPM & torque
  const motors = plan.operations.filter((op) => op.tool === 'set_joint_motor');
  assert.equal(motors.length, 2);
  assert.equal(motors[0].args.max_force, 280);
  assert.ok(
    Math.abs(Number(motors[0].args.target_velocity) - (210 * 2 * Math.PI) / 60) < 1e-4
  );

  // Bake payload reflects high accuracy and full coupled FEM flags
  assert.equal(plan.bakePayload.accuracy_level, 'high');
  assert.equal(plan.bakePayload.enable_plasticity, true);
  assert.equal(plan.bakePayload.enable_fracture, true);
  assert.equal(plan.bakePayload.enable_contact, true);
  assert.equal(plan.bakePayload.async_mode, true);
  assert.equal(plan.bakePayload.length_unit, 'm');
});

test('buildRustSceneSyncPlan adds physical fixed_faces + ramp loads for single-part impact_crush', () => {
  const singlePart: CadPart = {
    id: 'crush_block',
    name: 'Тестовый блок',
    materialId: 'borosilicate_glass',
    visible: true,
    isFixed: false,
    position: [0, 0, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    dag: [
      {
        id: 'n_box',
        name: 'Box',
        type: 'box',
        enabled: true,
        params: { width: 0.04, height: 0.04, depth: 0.04 },
      },
    ],
    mesh: makeDummyMesh(0.04),
  };

  const config: DestructionSimConfig = {
    scenarioMode: 'impact_crush',
    durationSec: 1.5,
    fps: 60,
    motorRpmLeft: 0,
    motorRpmRight: 0,
    impactTorqueNm: 300,
    brittleness: 0.9,
    shardCountPerPart: 24,
    gravityY: -9.81,
    restitution: 0.25,
    seed: 42,
  };

  const plan = buildRustSceneSyncPlan(
    [singlePart],
    [],
    DEFAULT_MATERIALS,
    config,
    'ultra'
  );

  assert.equal(plan.bakePayload.accuracy_level, 'ultra');
  assert.equal(plan.bakePayload.enable_contact, false);
  assert.ok(Array.isArray(plan.bakePayload.fixed_faces));
  assert.ok(Array.isArray(plan.bakePayload.loads));
  assert.ok(plan.bakePayload.force_curve);
});

test('end-to-end Rust HTTP bridge round-trip (probe -> sync -> bake -> poll -> fragments/frames -> cancel)', async () => {
  const mcpCalls: { name: string; args: Record<string, unknown> }[] = [];
  const bakeRequests: Record<string, unknown>[] = [];
  const cancelledJobIds: string[] = [];
  let pollCount = 0;
  let holdJobPending = false;

  const server = http.createServer((req, res) => {
    const url = new URL(req.url || '/', 'http://127.0.0.1');
    const chunks: Buffer[] = [];
    req.on('data', (c) => chunks.push(c));
    req.on('end', () => {
      const bodyStr = Buffer.concat(chunks).toString('utf8');
      const body = bodyStr ? JSON.parse(bodyStr) : {};

      // JSON-RPC MCP endpoint
      if (req.method === 'POST' && url.pathname === '/message') {
        if (body.method === 'initialize') {
          res.writeHead(200, { 'Content-Type': 'application/json' });
          res.end(
            JSON.stringify({
              jsonrpc: '2.0',
              id: body.id,
              result: {
                protocolVersion: '2024-11-05',
                serverInfo: { name: 'mcp-cad-server-mock', version: '0.5.0-test' },
              },
            })
          );
          return;
        }

        if (body.method === 'tools/call') {
          const toolName = String(body.params?.name || '');
          const args = (body.params?.arguments || {}) as Record<string, unknown>;
          mcpCalls.push({ name: toolName, args });

          let payload: Record<string, unknown> = { ok: true, tool: toolName };
          if (toolName === 'list_parts') {
            payload = { parts: [{ id: 'stale_old_part' }] };
          }
          res.writeHead(200, { 'Content-Type': 'application/json' });
          res.end(
            JSON.stringify({
              jsonrpc: '2.0',
              id: body.id,
              result: {
                content: [{ type: 'text', text: JSON.stringify(payload) }],
                isError: false,
              },
            })
          );
          return;
        }
      }

      // POST /api/coupled-sim/bake
      if (req.method === 'POST' && url.pathname === '/api/coupled-sim/bake') {
        bakeRequests.push(body);
        pollCount = 0;
        const jobId = holdJobPending ? 'job_cancel_me' : 'job_test_001';
        res.writeHead(202, { 'Content-Type': 'application/json' });
        res.end(
          JSON.stringify({
            job_id: jobId,
            status: 'running',
            duration_s: body.duration_s,
          })
        );
        return;
      }

      // GET /api/coupled-sim/status/:jobId
      if (req.method === 'GET' && url.pathname.startsWith('/api/coupled-sim/status/')) {
        const jobId = url.pathname.split('/').pop() || '';
        pollCount += 1;
        if (holdJobPending || pollCount < 2) {
          res.writeHead(200, { 'Content-Type': 'application/json' });
          res.end(
            JSON.stringify({
              job: {
                job_id: jobId,
                state: 'running',
                progress_pct: 45,
              },
            })
          );
          return;
        }
        res.writeHead(200, { 'Content-Type': 'application/json' });
        res.end(
          JSON.stringify({
            job: {
              job_id: jobId,
              state: 'completed',
              simulation_id: 'sim_rust_001',
              frame_count: 2,
              elapsed_ms: 142,
              events: [
                {
                  event_type: 'tooth_shear',
                  frame_index: 1,
                  time_s: 0.05,
                  part_id: 'clash_gear_left',
                  description: 'Отрыв зуба при σ_vM > σ_u',
                },
              ],
            },
          })
        );
        return;
      }

      // POST /api/coupled-sim/cancel/:jobId
      if (req.method === 'POST' && url.pathname.startsWith('/api/coupled-sim/cancel/')) {
        const jobId = url.pathname.split('/').pop() || '';
        cancelledJobIds.push(jobId);
        res.writeHead(200, { 'Content-Type': 'application/json' });
        res.end(JSON.stringify({ cancelled: true, job_id: jobId }));
        return;
      }

      // GET /api/coupled-sim/fragments/:simId (P5-T15 schema)
      if (req.method === 'GET' && url.pathname === '/api/coupled-sim/fragments/sim_rust_001') {
        res.writeHead(200, { 'Content-Type': 'application/json' });
        res.end(
          JSON.stringify({
            simulation_id: 'sim_rust_001',
            fragments: [
              {
                fragment_id: 'frag_1',
                source_part_id: 'clash_gear_left',
                vertices_m: [0, 0, 0, 0.005, 0, 0, 0, 0.005, 0],
                indices: [0, 1, 2],
                bounding_radius_m: 0.004,
              },
            ],
          })
        );
        return;
      }

      // GET /api/coupled-sim/frames/:simId/:frameIdx (P5-T15 schema)
      if (req.method === 'GET' && url.pathname.startsWith('/api/coupled-sim/frames/sim_rust_001/')) {
        const idx = Number(url.pathname.split('/').pop() || '0');
        assert.equal(url.searchParams.get('include_mesh_fields'), 'true');
        assert.equal(url.searchParams.get('include_fragment_meshes'), 'false');
        res.writeHead(200, { 'Content-Type': 'application/json' });
        res.end(
          JSON.stringify({
            simulation_id: 'sim_rust_001',
            frame_index: idx,
            total_frames: 2,
            time_s: idx * 0.05,
            parts: [
              {
                part_id: 'clash_gear_left',
                node_count: 3,
                surface_reference_positions_m: [-0.01, 0, 0, 0.01, 0, 0, 0, 0.01, 0],
                surface_positions_m:
                  idx === 0
                    ? [-0.01, 0, 0, 0.01, 0, 0, 0, 0.01, 0]
                    : [-0.01, 0, 0, 0.0104, 0, 0, 0, 0.0106, 0],
                surface_indices: [0, 1, 2],
                surface_node_indices: [0, 1, 2],
                nodal_von_mises_mpa: idx === 0 ? [40, 80, 120] : [120, 420, 695],
                nodal_equiv_plastic_strain: idx === 0 ? [0, 0, 0] : [0, 0.01, 0.042],
                nodal_damage: idx === 0 ? [0, 0, 0] : [0, 0.3, 0.92],
                max_von_mises_mpa: idx === 0 ? 120 : 695,
                max_equiv_plastic_strain: idx === 0 ? 0.0 : 0.042,
                max_damage: idx === 0 ? 0.0 : 0.92,
                max_displacement_mm: idx === 0 ? 0.02 : 0.68,
                eroded_element_count: idx === 0 ? 0 : 12,
              },
            ],
            detached_fragments:
              idx === 1
                ? [
                    {
                      fragment_id: 'frag_1',
                      source_part_id: 'clash_gear_left',
                      position_m: [0.002, -0.004, 0.001],
                      orientation_quat: [0, 0, 0, 1],
                      linear_velocity_m_s: [0.8, -1.2, 0.2],
                      angular_velocity_rad_s: [12, 4, 20],
                      mass_kg: 0.012,
                    },
                  ]
                : [],
            energy_balance: {
              kinetic_j: 4.5,
              elastic_j: 1.8,
              plastic_j: idx === 0 ? 0 : 2.1,
              fracture_j: idx === 0 ? 0 : 0.9,
            },
          })
        );
        return;
      }

      res.writeHead(404);
      res.end();
    });
  });

  await new Promise<void>((resolve) => server.listen(0, '127.0.0.1', resolve));
  const { port } = server.address() as AddressInfo;
  const mockUrl = `http://127.0.0.1:${port}`;

  try {
    // 1. Probe verifies live Rust server connectivity
    const status = await probeWindowsMcpServer(mockUrl, true);
    assert.equal(status.connectedToWindowsExe, true);
    assert.equal(status.mode, 'windows_exe_connected');
    assert.equal(status.activeToolsCount, 45);
    assert.equal(status.serverVersion, '0.5.0-test');

    // 2. Full bake syncs scene, deletes stale part, runs HHT-α bake, fetches fragments & frames
    const { parts, joints, config } = makeDualGearClashScene();
    const receivedJobIds: string[] = [];
    const cache = await bakeNativeCoupledSimulation(
      mockUrl,
      parts,
      DEFAULT_MATERIALS,
      config,
      undefined,
      {
        joints,
        accuracyLevel: 'high',
        onJobId: (id) => receivedJobIds.push(id),
      }
    );

    assert.equal(cache.solverBackend, 'rust_fem_f64');
    assert.equal(cache.solverLabel, 'Rust FEM f64');
    assert.equal(cache.frames.length, 2);
    assert.deepEqual(receivedJobIds, ['job_test_001']);

    // Verify stale part was deleted before replaying scene
    assert.equal(mcpCalls[0].name, 'list_parts');
    assert.equal(mcpCalls[1].name, 'delete_part');
    assert.equal(mcpCalls[1].args.part_id, 'stale_old_part');
    assert.equal(mcpCalls[2].name, 'set_units');

    // Verify bake payload accuracy
    assert.equal(bakeRequests.length, 1);
    assert.equal(bakeRequests[0].accuracy_level, 'high');

    // Verify FEM surface mesh & detached fragment arrived in DestructionCache
    const f1 = cache.frames[1];
    assert.ok(f1.partStates['clash_gear_left']?.femSurfaceMesh);
    assert.equal(f1.partStates['clash_gear_left'].femSurfaceMesh?.vertexCount, 3);
    assert.equal(f1.metrics.peakStressMPa, 695);
    assert.equal(cache.shards.length, 1);
    assert.equal(cache.shards[0].id, 'frag_1');
    assert.equal(cache.shards[0].vertices.length, 9);
    assert.equal(f1.shardActive[0], 1);

    // 3. Verify cancellation aborts cleanly and sends POST /api/coupled-sim/cancel/:job_id
    holdJobPending = true;
    const ac = new AbortController();
    await assert.rejects(
      () =>
        bakeNativeCoupledSimulation(
          mockUrl,
          parts,
          DEFAULT_MATERIALS,
          config,
          undefined,
          {
            joints,
            accuracyLevel: 'standard',
            signal: ac.signal,
            onJobId: () => {
              setTimeout(() => ac.abort(), 30);
            },
          }
        ),
      (err: unknown) => err instanceof RustBakeCancelledError
    );

    // Allow fire-and-forget cancel HTTP POST to reach mock server
    await new Promise((r) => setTimeout(r, 80));
    assert.deepEqual(cancelledJobIds, ['job_cancel_me']);
  } finally {
    await new Promise<void>((resolve) => server.close(() => resolve()));
  }
});

test('buildRustSceneSyncPlan preserves prismatic motorLinearSpeedMs in m/s', () => {
  const pressPlate: CadPart = {
    id: 'press_plate',
    name: 'Press Plate',
    materialId: 'steel_1045',
    visible: true,
    isFixed: false,
    position: [0, 0, 0.03695],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    dag: [{ id: 'b', name: 'Box', type: 'box', enabled: true, params: { width: 0.06, height: 0.06, depth: 0.01 } }],
    mesh: makeDummyMesh(0.06),
  };
  const joint: KinematicJoint = {
    id: 'press_slider',
    name: 'press_slider (prismatic)',
    type: 'prismatic',
    partA: 'ground',
    partB: 'press_plate',
    anchor: [0, 0, 0.03195],
    axis: [0, 0, 1],
    limits: [0, -0.036],
    motorSpeedRpm: 0,
    motorLinearSpeedMs: -0.05,
    motorTorqueNm: 2000,
    motorEnabled: true,
    currentAngleRad: 0,
  };
  const cfg: DestructionSimConfig = {
    scenarioMode: 'impact_crush',
    durationSec: 2.0,
    fps: 60,
    motorRpmLeft: 0,
    motorRpmRight: 0,
    impactTorqueNm: 200,
    brittleness: 0.55,
    shardCountPerPart: 12,
    gravityY: -9.81,
    restitution: 0.3,
    seed: 42,
  };
  const plan = buildRustSceneSyncPlan([pressPlate], [joint], DEFAULT_MATERIALS, cfg, 'standard');
  const motorOp = plan.operations.find((op) => op.tool === 'set_joint_motor');
  assert.ok(motorOp, 'Expected set_joint_motor operation for prismatic joint');
  assert.equal(motorOp.args.target_velocity, -0.05);
  assert.equal(motorOp.args.max_force, 2000);
});

test('buildRustSceneSyncPlan aligns helix primitive upright along Y via [-90, 0, 0] rotation', () => {
  const spring: CadPart = {
    id: 'coil_spring_1',
    name: 'Helical Coil Spring',
    materialId: 'steel_1045',
    visible: true,
    isFixed: false,
    position: [0, 0.0325, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    dag: [
      {
        id: 'node_1',
        name: 'Helix',
        type: 'helix',
        enabled: true,
        params: {
          helix_radius: 0.0175,
          wire_radius: 0.0025,
          pitch: 0.012,
          height: 0.06,
          starts: 1,
          is_right_hand: true,
        },
      },
    ],
    mesh: makeDummyMesh(0.06),
  };
  const cfg: DestructionSimConfig = {
    scenarioMode: 'impact_crush',
    durationSec: 1.0,
    fps: 60,
    motorRpmLeft: 0,
    motorRpmRight: 0,
    impactTorqueNm: 100,
    brittleness: 0.55,
    shardCountPerPart: 12,
    gravityY: -9.81,
    restitution: 0.3,
    seed: 1,
  };
  const plan = buildRustSceneSyncPlan([spring], [], DEFAULT_MATERIALS, cfg, 'standard');
  const addOp = plan.operations.find((op) => op.tool === 'add_feature_primitive');
  assert.ok(addOp);
  const params = addOp.args.params as Record<string, unknown>;
  assert.deepEqual(params.rotation_deg, [-90, 0, 0]);
  assert.deepEqual(plan.bakePayload.fixed_faces, [{ part_id: 'coil_spring_1', face: 'min_y' }]);
  assert.equal((plan.bakePayload.loads as Array<{ face: string }>)[0].face, 'max_y');
});

test('P5-T44: buildRustSceneSyncPlan forwards distinct gear joint axis and axisB to create_joint axis_a/axis_b', () => {
  const { parts, joints, config } = makeDualGearClashScene();
  const gearJoint: KinematicJoint = {
    id: 'j_bevel_sync',
    name: 'Bevel Gear',
    type: 'gear',
    partA: 'clash_gear_left',
    partB: 'clash_gear_right',
    anchor: [0, 0, 0],
    axis: [0, 0, 1],
    axisB: [1, 0, 0],
    motorSpeedRpm: 0,
    motorTorqueNm: 0,
    motorEnabled: false,
    currentAngleRad: 0,
    gearRatio: 0.5,
  };
  const plan = buildRustSceneSyncPlan(
    parts,
    [...joints, gearJoint],
    DEFAULT_MATERIALS,
    config,
    'standard'
  );
  const gearOp = plan.operations.find(
    (op) => op.tool === 'create_joint' && op.args.joint_id === 'j_bevel_sync'
  );
  assert.ok(gearOp, 'Expected create_joint operation for j_bevel_sync');
  assert.deepEqual(gearOp.args.axis_a, [0, 0, 1]);
  assert.deepEqual(gearOp.args.axis_b, [1, 0, 0]);
  assert.equal(gearOp.args.ratio, 0.5);
});

test('P5-T45: buildRustSceneSyncPlan forwards limits_unit="rad" for revolute joints with limits and omits it for prismatic/unlimited joints', () => {
  const { parts, joints, config } = makeDualGearClashScene();
  const revLimits: [number, number] = [-Math.PI / 2, Math.PI / 3];
  const prismLimits: [number, number] = [-0.05, 0.12];

  const limitedRevolute: KinematicJoint = {
    ...joints[0],
    id: 'rev_left_limited',
    limits: revLimits,
  };
  const unlimitedRevolute: KinematicJoint = {
    ...joints[1],
    id: 'rev_right_unlimited',
    limits: undefined,
  };
  const limitedPrismatic: KinematicJoint = {
    id: 'prism_limited',
    name: 'Prismatic Slider',
    type: 'prismatic',
    partA: 'test_rig_bench',
    partB: 'clash_gear_right',
    anchor: [0.0254, 0, 0],
    axis: [1, 0, 0],
    limits: prismLimits,
    motorSpeedRpm: 0,
    motorLinearSpeedMs: 0.02,
    motorTorqueNm: 500,
    motorEnabled: true,
    currentAngleRad: 0,
  };
  const nonFiniteRevolute: KinematicJoint = {
    ...joints[0],
    id: 'rev_non_finite_limits',
    limits: [Number.NaN, Math.PI],
  };

  const plan = buildRustSceneSyncPlan(
    parts,
    [limitedRevolute, unlimitedRevolute, limitedPrismatic, nonFiniteRevolute],
    DEFAULT_MATERIALS,
    config,
    'standard'
  );

  // 1. Revolute joint with limits MUST emit limits_unit: 'rad' and preserve SI radians verbatim
  const revLimitedOp = plan.operations.find(
    (op) => op.tool === 'create_joint' && op.args.joint_id === 'rev_left_limited'
  );
  assert.ok(revLimitedOp, 'Expected create_joint operation for rev_left_limited');
  assert.equal(revLimitedOp.args.length_unit, 'm');
  assert.deepEqual(revLimitedOp.args.limits, [-Math.PI / 2, Math.PI / 3]);
  assert.notEqual(
    revLimitedOp.args.limits,
    revLimits,
    'Expected createArgs.limits to be a defensive copy, not a shared reference'
  );
  assert.equal(revLimitedOp.args.limits_unit, 'rad');

  // 2. Revolute joint without limits MUST NOT emit limits or limits_unit
  const revUnlimitedOp = plan.operations.find(
    (op) => op.tool === 'create_joint' && op.args.joint_id === 'rev_right_unlimited'
  );
  assert.ok(revUnlimitedOp, 'Expected create_joint operation for rev_right_unlimited');
  assert.equal(revUnlimitedOp.args.limits, undefined);
  assert.equal(revUnlimitedOp.args.limits_unit, undefined);

  // 3. Prismatic joint with limits MUST preserve linear meter limits without limits_unit='rad'
  const prismOp = plan.operations.find(
    (op) => op.tool === 'create_joint' && op.args.joint_id === 'prism_limited'
  );
  assert.ok(prismOp, 'Expected create_joint operation for prism_limited');
  assert.equal(prismOp.args.length_unit, 'm');
  assert.deepEqual(prismOp.args.limits, [-0.05, 0.12]);
  assert.equal(prismOp.args.limits_unit, undefined);

  // 4. Non-finite limits MUST be ignored instead of emitting invalid JSON null/NaN limits
  const nonFiniteOp = plan.operations.find(
    (op) => op.tool === 'create_joint' && op.args.joint_id === 'rev_non_finite_limits'
  );
  assert.ok(nonFiniteOp, 'Expected create_joint operation for rev_non_finite_limits');
  assert.equal(nonFiniteOp.args.limits, undefined);
  assert.equal(nonFiniteOp.args.limits_unit, undefined);
});

test('P5-T49: buildRustSceneSyncPlan computes world anchor_a and anchor_b from joint.anchor, joint.anchorB, and syncedPositions', () => {
  const assertVec3Close = (
    actual: unknown,
    expected: [number, number, number],
    label: string,
    tol = 1e-12
  ) => {
    assert.ok(Array.isArray(actual) && actual.length === 3, `${label}: expected Vec3`);
    for (let i = 0; i < 3; i++) {
      assert.ok(
        Math.abs(Number(actual[i]) - expected[i]) <= tol,
        `${label}[${i}]: expected ${expected[i]}, got ${actual[i]}`
      );
    }
  };

  const baseConfig: DestructionSimConfig = {
    scenarioMode: 'impact_crush',
    durationSec: 1.5,
    fps: 60,
    motorRpmLeft: 0,
    motorRpmRight: 0,
    impactTorqueNm: 150,
    brittleness: 0.5,
    shardCountPerPart: 12,
    gravityY: -9.81,
    restitution: 0.3,
    seed: 7,
  };

  // 1. Non-grounded two-body joints with distinct local anchor / anchorB, world positions, rotation, and scale
  const linkA: CadPart = {
    id: 'link_a',
    name: 'Link A',
    materialId: 'steel_1045',
    visible: true,
    isFixed: false,
    position: [0.02, 0.01, 0],
    rotation: [0, 0, Math.PI / 2], // +X maps to +Y
    scale: [2, 1, 1], // scale [0.05, 0, 0] -> [0.10, 0, 0], then rotate +90deg Z -> [0, 0.10, 0]
    dag: [{ id: 'na', name: 'Box A', type: 'box', enabled: true, params: { width: 0.1, height: 0.02, depth: 0.02 } }],
    mesh: makeDummyMesh(0.1),
  };
  const linkB: CadPart = {
    id: 'link_b',
    name: 'Link B',
    materialId: 'alu_6061',
    visible: true,
    isFixed: false,
    position: [0.02, 0.16, 0.01],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    dag: [{ id: 'nb', name: 'Box B', type: 'box', enabled: true, params: { width: 0.1, height: 0.02, depth: 0.02 } }],
    mesh: makeDummyMesh(0.1),
  };
  const bench: CadPart = {
    id: 'test_rig_bench',
    name: 'Static Bench',
    materialId: 'steel_1020',
    visible: true,
    isFixed: true,
    position: [0, -0.04, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    dag: [{ id: 'n_bench', name: 'Bench', type: 'box', enabled: true, params: { width: 0.3, height: 0.01, depth: 0.1 } }],
    mesh: makeDummyMesh(0.1),
  };

  const anchorAInput: [number, number, number] = [0.05, 0, 0];
  const anchorBInput: [number, number, number] = [0, -0.05, -0.005];
  const nonGroundedDistinct: KinematicJoint = {
    id: 'j_ab_distinct',
    name: 'Elbow Hinge',
    type: 'revolute',
    partA: 'link_a',
    partB: 'link_b',
    anchor: anchorAInput,
    anchorB: anchorBInput,
    axis: [0, 0, 1],
    motorSpeedRpm: 0,
    motorTorqueNm: 0,
    motorEnabled: false,
    currentAngleRad: 0,
  };

  // Non-grounded joint without anchorB -> anchorB defaults to partB local [0,0,0] => partB syncedPos
  const nonGroundedDefaultB: KinematicJoint = {
    id: 'j_ab_default_b',
    name: 'Center Pin',
    type: 'spherical',
    partA: 'link_a',
    partB: 'link_b',
    anchor: [0.01, 0.02, 0],
    axis: [0, 0, 1],
    motorSpeedRpm: 0,
    motorTorqueNm: 0,
    motorEnabled: false,
    currentAngleRad: 0,
  };

  // 2. Grounded offset pivot (anchor != [0,0,0], anchorB omitted): must NOT be overwritten by targetPos
  const groundedOffsetPivot: KinematicJoint = {
    id: 'j_ground_offset_pivot',
    name: 'Offset Ground Pivot',
    type: 'prismatic',
    partA: 'ground',
    partB: 'link_b',
    anchor: [0.02, 0.12, 0.005],
    axis: [0, 1, 0],
    motorSpeedRpm: 0,
    motorLinearSpeedMs: -0.02,
    motorTorqueNm: 200,
    motorEnabled: true,
    currentAngleRad: 0,
  };

  // 3. Grounded joint with explicit anchor & anchorB (including world-origin anchor [0,0,0] with non-zero anchorB)
  const groundedExplicitDual: KinematicJoint = {
    id: 'j_ground_explicit_dual',
    name: 'Ground Dual Anchor',
    type: 'prismatic',
    partA: 'World',
    partB: 'link_b',
    anchor: [0.02, 0.10, 0.01],
    anchorB: [0, -0.02, 0],
    axis: [0, 1, 0],
    motorSpeedRpm: 0,
    motorTorqueNm: 0,
    motorEnabled: false,
    currentAngleRad: 0,
  };
  const groundedOriginHinge: KinematicJoint = {
    id: 'j_ground_origin_hinge',
    name: 'Origin Hinge',
    type: 'revolute',
    partA: 'ground',
    partB: 'link_b',
    anchor: [0, 0, 0],
    anchorB: [-0.02, -0.16, -0.01],
    axis: [0, 0, 1],
    motorSpeedRpm: 0,
    motorTorqueNm: 0,
    motorEnabled: false,
    currentAngleRad: 0,
  };

  // 4. Static bench mapped to "ground" with explicit bench-local anchor & part-local anchorB
  const benchExplicitDual: KinematicJoint = {
    id: 'j_bench_explicit_dual',
    name: 'Bench Dual Anchor',
    type: 'fixed',
    partA: 'test_rig_bench',
    partB: 'link_b',
    anchor: [0.02, 0.15, 0.01], // bench pos [0,-0.04,0] + [0.02,0.15,0.01] = [0.02,0.11,0.01]
    anchorB: [0, -0.05, 0], // linkB pos [0.02,0.16,0.01] + [0,-0.05,0] = [0.02,0.11,0.01]
    axis: [0, 0, 1],
    motorSpeedRpm: 0,
    motorTorqueNm: 0,
    motorEnabled: false,
    currentAngleRad: 0,
  };

  // 5. Reversed grounded joints (partA active, partB = 'GROUND')
  const reversedExplicitDual: KinematicJoint = {
    id: 'j_rev_ground_b_dual',
    name: 'Reversed Ground Dual',
    type: 'revolute',
    partA: 'link_b',
    partB: 'GROUND',
    anchor: [0, -0.05, 0],
    anchorB: [0.02, 0.11, 0.01],
    axis: [0, 0, 1],
    motorSpeedRpm: 0,
    motorTorqueNm: 0,
    motorEnabled: false,
    currentAngleRad: 0,
  };
  const reversedSingleAnchor: KinematicJoint = {
    id: 'j_rev_ground_b_single',
    name: 'Reversed Ground Single',
    type: 'revolute',
    partA: 'link_b',
    partB: 'ground',
    anchor: [0.01, -0.03, 0],
    axis: [0, 0, 1],
    motorSpeedRpm: 0,
    motorTorqueNm: 0,
    motorEnabled: false,
    currentAngleRad: 0,
  };

  // 6. Centered grounded shaft with anchor == [0,0,0] (and undefined or [0,0,0] anchorB) preserves part center
  const centeredZeroAnchor: KinematicJoint = {
    id: 'j_centered_zero',
    name: 'Centered Shaft',
    type: 'revolute',
    partA: 'ground',
    partB: 'link_b',
    anchor: [0, 0, 0],
    axis: [0, 0, 1],
    motorSpeedRpm: 0,
    motorTorqueNm: 0,
    motorEnabled: false,
    currentAngleRad: 0,
  };
  const centeredBothZero: KinematicJoint = {
    id: 'j_centered_both_zero',
    name: 'Centered Both Zero',
    type: 'revolute',
    partA: 'link_b',
    partB: 'world',
    anchor: [0, 0, 0],
    anchorB: [0, 0, 0],
    axis: [0, 0, 1],
    motorSpeedRpm: 0,
    motorTorqueNm: 0,
    motorEnabled: false,
    currentAngleRad: 0,
  };

  const plan = buildRustSceneSyncPlan(
    [linkA, linkB, bench],
    [
      nonGroundedDistinct,
      nonGroundedDefaultB,
      groundedOffsetPivot,
      groundedExplicitDual,
      groundedOriginHinge,
      benchExplicitDual,
      reversedExplicitDual,
      reversedSingleAnchor,
      centeredZeroAnchor,
      centeredBothZero,
    ],
    DEFAULT_MATERIALS,
    baseConfig,
    'standard'
  );

  const findJoint = (id: string) => {
    const op = plan.operations.find((o) => o.tool === 'create_joint' && o.args.joint_id === id);
    assert.ok(op, `Expected create_joint op for ${id}`);
    return op.args;
  };

  // Check 1: Non-grounded distinct anchors with scale+rotation+translation
  const abDistinct = findJoint('j_ab_distinct');
  assert.equal(abDistinct.part_a, 'link_a');
  assert.equal(abDistinct.part_b, 'link_b');
  assertVec3Close(abDistinct.anchor_a, [0.02, 0.11, 0], 'j_ab_distinct.anchor_a');
  assertVec3Close(abDistinct.anchor_b, [0.02, 0.11, 0.005], 'j_ab_distinct.anchor_b');
  assert.notEqual(abDistinct.anchor_a, anchorAInput);
  assert.notEqual(abDistinct.anchor_b, anchorBInput);
  assert.notEqual(abDistinct.anchor_a, abDistinct.anchor_b);

  // Check 1b: Non-grounded default anchorB -> partB world origin
  const abDefaultB = findJoint('j_ab_default_b');
  // linkA: scale [0.01,0.02,0] -> [0.02,0.02,0], rot +90deg Z -> [-0.02,0.02,0], + pos [0.02,0.01,0] -> [0, 0.03, 0]
  assertVec3Close(abDefaultB.anchor_a, [0, 0.03, 0], 'j_ab_default_b.anchor_a');
  assertVec3Close(abDefaultB.anchor_b, [0.02, 0.16, 0.01], 'j_ab_default_b.anchor_b');

  // Check 2: Grounded offset pivot preserved verbatim (NOT overwritten by link_b.position [0.02,0.16,0.01])
  const offsetPivot = findJoint('j_ground_offset_pivot');
  assert.equal(offsetPivot.part_a, 'ground');
  assert.equal(offsetPivot.part_b, 'link_b');
  assertVec3Close(offsetPivot.anchor_a, [0.02, 0.12, 0.005], 'j_ground_offset_pivot.anchor_a');
  assertVec3Close(offsetPivot.anchor_b, [0.02, 0.12, 0.005], 'j_ground_offset_pivot.anchor_b');
  assert.notEqual(offsetPivot.anchor_a, offsetPivot.anchor_b);

  // Check 3: Grounded explicit dual anchors (distinct prismatic offset & world-origin hinge)
  const gDual = findJoint('j_ground_explicit_dual');
  assert.equal(gDual.part_a, 'ground');
  assertVec3Close(gDual.anchor_a, [0.02, 0.10, 0.01], 'j_ground_explicit_dual.anchor_a');
  assertVec3Close(gDual.anchor_b, [0.02, 0.14, 0.01], 'j_ground_explicit_dual.anchor_b');

  const gOrigin = findJoint('j_ground_origin_hinge');
  assertVec3Close(gOrigin.anchor_a, [0, 0, 0], 'j_ground_origin_hinge.anchor_a');
  assertVec3Close(gOrigin.anchor_b, [0, 0, 0], 'j_ground_origin_hinge.anchor_b');

  // Check 4: Bench-local anchor + part-local anchorB both transform to exact world hinge
  const bDual = findJoint('j_bench_explicit_dual');
  assert.equal(bDual.part_a, 'ground');
  assertVec3Close(bDual.anchor_a, [0.02, 0.11, 0.01], 'j_bench_explicit_dual.anchor_a');
  assertVec3Close(bDual.anchor_b, [0.02, 0.11, 0.01], 'j_bench_explicit_dual.anchor_b');

  // Check 5: Reversed grounded joints (partB -> "ground")
  const revDual = findJoint('j_rev_ground_b_dual');
  assert.equal(revDual.part_a, 'link_b');
  assert.equal(revDual.part_b, 'ground');
  assertVec3Close(revDual.anchor_a, [0.02, 0.11, 0.01], 'j_rev_ground_b_dual.anchor_a');
  assertVec3Close(revDual.anchor_b, [0.02, 0.11, 0.01], 'j_rev_ground_b_dual.anchor_b');

  const revSingle = findJoint('j_rev_ground_b_single');
  assertVec3Close(revSingle.anchor_a, [0.03, 0.13, 0.01], 'j_rev_ground_b_single.anchor_a');
  assertVec3Close(revSingle.anchor_b, [0.03, 0.13, 0.01], 'j_rev_ground_b_single.anchor_b');

  // Check 6: Zero-anchor grounded shafts keep centered part position
  const cZero = findJoint('j_centered_zero');
  assertVec3Close(cZero.anchor_a, [0.02, 0.16, 0.01], 'j_centered_zero.anchor_a');
  assertVec3Close(cZero.anchor_b, [0.02, 0.16, 0.01], 'j_centered_zero.anchor_b');

  const cBothZero = findJoint('j_centered_both_zero');
  assertVec3Close(cBothZero.anchor_a, [0.02, 0.16, 0.01], 'j_centered_both_zero.anchor_a');
  assertVec3Close(cBothZero.anchor_b, [0.02, 0.16, 0.01], 'j_centered_both_zero.anchor_b');

  // Check 7: Non-grounded joint between air-gap-shifted gears uses baked syncedPositions (not raw part.position)
  const { parts: gearParts, joints: gearJoints, config: clashConfig } = makeDualGearClashScene();
  const interGearJoint: KinematicJoint = {
    id: 'j_inter_gear_offset',
    name: 'Inter-Gear Offset Tie',
    type: 'spherical',
    partA: 'clash_gear_left',
    partB: 'clash_gear_right',
    anchor: [0.005, 0.002, 0],
    anchorB: [-0.004, -0.001, 0.003],
    axis: [0, 0, 1],
    motorSpeedRpm: 0,
    motorTorqueNm: 0,
    motorEnabled: false,
    currentAngleRad: 0,
  };
  const zeroAnchorGearLeft: KinematicJoint = {
    ...gearJoints[0],
    id: 'j_gear_left_zero_anchor',
    anchor: [0, 0, 0],
  };
  const clashPlan = buildRustSceneSyncPlan(
    gearParts,
    [zeroAnchorGearLeft, gearJoints[1], interGearJoint],
    DEFAULT_MATERIALS,
    clashConfig,
    'standard'
  );
  const clashTransforms = clashPlan.operations.filter((o) => o.tool === 'transform_part');
  const tLeft = clashTransforms[0].args.translation as [number, number, number];
  const tRight = clashTransforms[1].args.translation as [number, number, number];

  const interOp = clashPlan.operations.find(
    (o) => o.tool === 'create_joint' && o.args.joint_id === 'j_inter_gear_offset'
  );
  assert.ok(interOp, 'Expected create_joint op for j_inter_gear_offset');
  assertVec3Close(
    interOp.args.anchor_a,
    [tLeft[0] + 0.005, tLeft[1] + 0.002, tLeft[2]],
    'j_inter_gear_offset.anchor_a (uses shifted syncedPositions)'
  );
  assertVec3Close(
    interOp.args.anchor_b,
    [tRight[0] - 0.004, tRight[1] - 0.001, tRight[2] + 0.003],
    'j_inter_gear_offset.anchor_b (uses shifted syncedPositions)'
  );

  const zeroGearOp = clashPlan.operations.find(
    (o) => o.tool === 'create_joint' && o.args.joint_id === 'j_gear_left_zero_anchor'
  );
  assert.ok(zeroGearOp, 'Expected create_joint op for j_gear_left_zero_anchor');
  assert.deepEqual(zeroGearOp.args.anchor_a, tLeft);
  assert.deepEqual(zeroGearOp.args.anchor_b, tLeft);
});

test('buildRustSceneSyncPlan maps sculpt clay blanks, subdivide_mesh, and sculpt_stroke cleanly', () => {
  const sculptPart: CadPart = {
    id: 'sculpt_clay_sphere',
    name: 'Sculpt Sphere',
    materialId: 'steel_1045',
    visible: true,
    position: [0, 0, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    mesh: {
      positions: new Float32Array([0, 0, 0, 0.01, 0, 0, 0, 0.01, 0]),
      normals: new Float32Array([0, 0, 1, 0, 0, 1, 0, 0, 1]),
      indices: new Uint32Array([0, 1, 2]),
      vertexCount: 3,
      triangleCount: 1,
      boundingBox: { min: [0, 0, 0], max: [0.01, 0.01, 0] },
      volumeM3: 0.00001,
      massKg: 0.078,
      surfaceAreaM2: 0.001,
    },
    dag: [
      {
        id: 'n1',
        name: 'Clay Sphere',
        type: 'sculpt_clay_sphere',
        params: { radius: 0.036, subdivisions: 4 },
        enabled: true,
      },
      {
        id: 'n2',
        name: 'Subdivide',
        type: 'subdivide_mesh',
        params: { iterations: 1, smooth_factor: 0.12 },
        enabled: true,
      },
      {
        id: 'n3',
        name: 'Brush',
        type: 'sculpt_stroke',
        params: {
          brush: 'clay_buildup',
          radius_mm: 12,
          strength: 0.6,
          invert: false,
          falloff: 'smooth',
          symmetry_x: true,
          dyntopo_enabled: true,
          points: [{ position: [0.01, 0.01, 0.03], normal: [0, 0, 1] }],
        },
        enabled: true,
      },
    ],
  };

  const bustPart: CadPart = {
    ...sculptPart,
    id: 'sculpt_bust_blank',
    name: 'Bust',
    dag: [
      {
        id: 'b1',
        name: 'Bust Blank',
        type: 'sculpt_bust_blank',
        params: { scale: 0.036, subdivisions: 3 },
        enabled: true,
      },
    ],
  };

  const plan = buildRustSceneSyncPlan(
    [sculptPart, bustPart],
    [],
    DEFAULT_MATERIALS,
    {
      durationSec: 0.01,
      fps: 30,
      loadDirection: [0, -1, 0],
      externalForceN: 100,
      enableFracture: false,
    } as DestructionSimConfig,
    'standard'
  );

  const primOps = plan.operations.filter((o) => o.tool === 'add_feature_primitive');
  assert.equal(primOps.length, 2);
  assert.equal(primOps[0].args.primitive_type, 'sculpt_clay_sphere');
  assert.equal(primOps[1].args.primitive_type, 'sculpt_bust_blank');

  const subOp = plan.operations.find((o) => o.tool === 'subdivide_mesh');
  assert.ok(subOp, 'Expected subdivide_mesh op in Rust sync plan');
  assert.equal(subOp.args.iterations, 1);

  const strokeOp = plan.operations.find((o) => o.tool === 'sculpt_stroke');
  assert.ok(strokeOp, 'Expected sculpt_stroke op in Rust sync plan');
  assert.equal(strokeOp.args.brush, 'clay_buildup');
  assert.equal(strokeOp.args.length_unit, 'm');
});

test('P5-T71: buildRustSceneSyncPlan defers boolean_* after all create_part/transform_part ops and skips unavailable tools with warnings', () => {
  const config: DestructionSimConfig = {
    scenarioMode: 'impact_crush',
    durationSec: 1.0,
    fps: 60,
    motorRpmLeft: 0,
    motorRpmRight: 0,
    impactTorqueNm: 150,
    brittleness: 0.5,
    shardCountPerPart: 12,
    gravityY: -9.81,
    restitution: 0.3,
    seed: 42,
  };

  // Reverse order + chained dependency:
  // target_a (index 0) uses tool_b (index 1) and tool_c (index 2);
  // tool_b (index 1) itself uses tool_c (index 2).
  // Also target_a has a disabled boolean referencing missing tool (should emit no warning).
  const partA: CadPart = {
    id: 'target_a',
    name: 'Target A',
    materialId: 'steel_1045',
    visible: true,
    isFixed: false,
    position: [0.02, 0, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    dag: [
      { id: 'a_box', name: 'Box', type: 'box', enabled: true, params: { width: 0.05, height: 0.05, depth: 0.05 } },
      { id: 'a_diff_b', name: 'Diff B', type: 'boolean_difference', enabled: true, params: { tool_part_id: 'tool_b' } },
      { id: 'a_inter_c', name: 'Inter C', type: 'boolean_intersection', enabled: true, params: { tool_part_id: 'tool_c' } },
      { id: 'a_disabled', name: 'Disabled', type: 'boolean_union', enabled: false, params: { tool_part_id: 'deleted_ghost' } },
    ],
    mesh: makeDummyMesh(0.05),
  };

  const partB: CadPart = {
    id: 'tool_b',
    name: 'Tool B',
    materialId: 'alu_6061',
    visible: true,
    isFixed: false,
    position: [0.03, 0, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    dag: [
      { id: 'b_cyl', name: 'Cyl', type: 'cylinder', enabled: true, params: { radius: 0.01, height: 0.06 } },
      { id: 'b_union_c', name: 'Union C', type: 'boolean_union', enabled: true, params: { tool_part_id: 'tool_c' } },
    ],
    mesh: makeDummyMesh(0.06),
  };

  const partC: CadPart = {
    id: 'tool_c',
    name: 'Tool C',
    materialId: 'steel_1020',
    visible: true,
    isFixed: false,
    position: [0.01, 0.01, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    dag: [
      { id: 'c_sph', name: 'Sphere', type: 'sphere', enabled: true, params: { radius: 0.02 } },
    ],
    mesh: makeDummyMesh(0.04),
  };

  // Forward order: target_d (index 3) references already-created tool_c (index 2)
  const partD: CadPart = {
    id: 'target_d',
    name: 'Target D (bool-only)',
    materialId: 'steel_1045',
    visible: true,
    isFixed: false,
    position: [0.1, 0, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    dag: [
      { id: 'd_union_c', name: 'Union C', type: 'boolean_union', enabled: true, params: { tool_part_id: 'tool_c' } },
    ],
    mesh: makeDummyMesh(0.03),
  };

  const joint: KinematicJoint = {
    id: 'j_ab',
    name: 'Pin',
    type: 'revolute',
    partA: 'target_a',
    partB: 'tool_b',
    anchor: [0, 0, 0],
    axis: [0, 0, 1],
    motorSpeedRpm: 0,
    motorTorqueNm: 0,
    motorEnabled: false,
    currentAngleRad: 0,
  };

  const plan = buildRustSceneSyncPlan(
    [partA, partB, partC, partD],
    [joint],
    DEFAULT_MATERIALS,
    config,
    'standard'
  );

  assert.equal(plan.warnings.length, 0, `Unexpected warnings: ${plan.warnings.join('; ')}`);

  const boolTools = new Set(['boolean_union', 'boolean_difference', 'boolean_intersection']);
  const firstBoolIdx = plan.operations.findIndex((o) => boolTools.has(o.tool));
  const lastTransformIdx = plan.operations.reduce(
    (acc, o, idx) => (o.tool === 'transform_part' ? idx : acc),
    -1
  );
  const lastCreateIdx = plan.operations.reduce(
    (acc, o, idx) => (o.tool === 'create_part' ? idx : acc),
    -1
  );
  const firstJointIdx = plan.operations.findIndex((o) => o.tool === 'create_joint');

  assert.ok(firstBoolIdx > lastCreateIdx, 'All create_part ops must precede any boolean_* op');
  assert.ok(firstBoolIdx > lastTransformIdx, 'All transform_part ops must precede any boolean_* op');
  assert.ok(firstJointIdx > firstBoolIdx, 'All boolean_* ops must precede create_joint ops');

  // Verify fallback box was emitted for bool-only partD before its boolean_union
  const partDBoxIdx = plan.operations.findIndex(
    (o) => o.tool === 'add_feature_primitive' && o.args.part_id === 'target_d'
  );
  assert.ok(partDBoxIdx >= 0 && partDBoxIdx < firstBoolIdx);

  // Verify chained order: tool_b's boolean_union(tool_c) runs before target_a's boolean_difference(tool_b),
  // and target_a preserves its DAG order (boolean_difference before boolean_intersection).
  const boolOps = plan.operations.filter((o) => boolTools.has(o.tool));
  assert.deepEqual(
    boolOps.map((o) => [o.tool, o.args.target_part_id, o.args.tool_part_id]),
    [
      ['boolean_union', 'tool_b', 'tool_c'],
      ['boolean_difference', 'target_a', 'tool_b'],
      ['boolean_intersection', 'target_a', 'tool_c'],
      ['boolean_union', 'target_d', 'tool_c'],
    ]
  );

  // Now test missing/deleted, hidden, static bench, self-reference, and empty tool_part_id
  const hiddenTool: CadPart = { ...partC, id: 'hidden_tool', name: 'Hidden Tool', visible: false };
  const staticBench: CadPart = {
    id: 'static_bench',
    name: 'Static Support Bench',
    materialId: 'steel_1020',
    visible: true,
    isFixed: true,
    position: [0, -0.05, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    dag: [{ id: 'sb', name: 'Bench', type: 'box', enabled: true, params: { width: 0.2, height: 0.01, depth: 0.2 } }],
    mesh: makeDummyMesh(0.2),
  };
  const partWithBadTools: CadPart = {
    id: 'part_bad_tools',
    name: 'Part With Bad Tools',
    materialId: 'steel_1045',
    visible: true,
    isFixed: false,
    position: [0, 0, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    dag: [
      { id: 'bt_box', name: 'Box', type: 'box', enabled: true, params: { width: 0.04, height: 0.04, depth: 0.04 } },
      { id: 'bt_missing', name: 'Missing', type: 'boolean_difference', enabled: true, params: { tool_part_id: 'deleted_tool' } },
      { id: 'bt_hidden', name: 'Hidden', type: 'boolean_union', enabled: true, params: { tool_part_id: 'hidden_tool' } },
      { id: 'bt_static', name: 'Static', type: 'boolean_intersection', enabled: true, params: { tool_part_id: 'static_bench' } },
      { id: 'bt_self', name: 'Self', type: 'boolean_difference', enabled: true, params: { tool_part_id: 'part_bad_tools' } },
      { id: 'bt_empty', name: 'Empty', type: 'boolean_union', enabled: true, params: { tool_part_id: '   ' } },
      { id: 'bt_valid', name: 'Valid', type: 'boolean_difference', enabled: true, params: { tool_part_id: 'tool_c' } },
    ],
    mesh: makeDummyMesh(0.04),
  };

  const safePlan = buildRustSceneSyncPlan(
    [partWithBadTools, hiddenTool, staticBench, partC],
    [],
    DEFAULT_MATERIALS,
    config,
    'standard'
  );

  assert.deepEqual(safePlan.syncedPartIds, ['part_bad_tools', 'tool_c']);
  const safeBoolOps = safePlan.operations.filter((o) => boolTools.has(o.tool));
  assert.equal(safeBoolOps.length, 1);
  assert.deepEqual(safeBoolOps[0], {
    tool: 'boolean_difference',
    args: { target_part_id: 'part_bad_tools', tool_part_id: 'tool_c' },
  });
  assert.equal(safePlan.warnings.length, 5);
  assert.ok(safePlan.warnings.some((w) => w.includes('deleted_tool')));
  assert.ok(safePlan.warnings.some((w) => w.includes('hidden_tool')));
  assert.ok(safePlan.warnings.some((w) => w.includes('static_bench')));
  assert.ok(safePlan.warnings.some((w) => w.includes('совпадают')));
  assert.ok(safePlan.warnings.some((w) => w.includes('не указан tool_part_id')));
});

test('P5-T78: buildRustSceneSyncPlan rotates local joint.axis and joint.axisB into baked world frame while preserving world grounded axes', () => {
  const assertVec3Close = (
    actual: unknown,
    expected: [number, number, number],
    label: string,
    tol = 1e-12
  ) => {
    assert.ok(Array.isArray(actual) && actual.length === 3, `${label}: expected Vec3`);
    for (let i = 0; i < 3; i++) {
      assert.ok(
        Math.abs(Number(actual[i]) - expected[i]) <= tol,
        `${label}[${i}]: expected ${expected[i]}, got ${actual[i]}`
      );
    }
  };

  const baseConfig: DestructionSimConfig = {
    scenarioMode: 'impact_crush',
    durationSec: 1.0,
    fps: 60,
    motorRpmLeft: 0,
    motorRpmRight: 0,
    impactTorqueNm: 150,
    brittleness: 0.5,
    shardCountPerPart: 12,
    gravityY: -9.81,
    restitution: 0.3,
    seed: 11,
  };

  // partA: +90 deg Z + non-uniform scale [2, 3, 1] -> local +X=[1,0,0] maps to world +Y=[0,1,0] (unscaled),
  // local +Y=[0,1,0] maps to world -X=[-1,0,0], local +Z=[0,0,1] maps to world +Z=[0,0,1].
  const armA: CadPart = {
    id: 'arm_a',
    name: 'Arm A',
    materialId: 'steel_1045',
    visible: true,
    isFixed: false,
    position: [0.05, 0, 0],
    rotation: [0, 0, Math.PI / 2],
    scale: [2, 3, 1],
    dag: [{ id: 'na', name: 'Box A', type: 'box', enabled: true, params: { width: 0.08, height: 0.02, depth: 0.02 } }],
    mesh: makeDummyMesh(0.08),
  };

  // partB: +90 deg X -> R_x(pi/2): [0,1,0]->[0,0,1], [0,0,1]->[0,-1,0], [1,0,0]->[1,0,0].
  const armB: CadPart = {
    id: 'arm_b',
    name: 'Arm B',
    materialId: 'alu_6061',
    visible: true,
    isFixed: false,
    position: [0.05, 0.08, 0],
    rotation: [Math.PI / 2, 0, 0],
    scale: [1, 2, 1],
    dag: [{ id: 'nb', name: 'Box B', type: 'box', enabled: true, params: { width: 0.08, height: 0.02, depth: 0.02 } }],
    mesh: makeDummyMesh(0.08),
  };

  // partC: combined RPY [pi/2, 0, pi/2] -> R_z(pi/2)*R_x(pi/2):
  // [1,0,0] -> [0,1,0], [0,1,0] -> [0,0,1], [0,0,1] -> [1,0,0].
  const armC: CadPart = {
    id: 'arm_c',
    name: 'Arm C',
    materialId: 'steel_1045',
    visible: true,
    isFixed: false,
    position: [0.1, 0.08, 0],
    rotation: [Math.PI / 2, 0, Math.PI / 2],
    scale: [1, 1, 1],
    dag: [{ id: 'nc', name: 'Box C', type: 'box', enabled: true, params: { width: 0.06, height: 0.02, depth: 0.02 } }],
    mesh: makeDummyMesh(0.06),
  };

  // Rotated static bench (+90 deg Y -> R_y(pi/2): [0,0,1]->[1,0,0], [1,0,0]->[0,0,-1])
  const tiltedBench: CadPart = {
    id: 'tilted_rig_bench',
    name: 'Tilted Bench',
    materialId: 'steel_1020',
    visible: true,
    isFixed: true,
    position: [0, -0.05, 0],
    rotation: [0, Math.PI / 2, 0],
    scale: [1, 1, 1],
    dag: [{ id: 'nb_bench', name: 'Bench', type: 'box', enabled: true, params: { width: 0.2, height: 0.02, depth: 0.1 } }],
    mesh: makeDummyMesh(0.2),
  };

  const rawPrismAxis: [number, number, number] = [1, 0, 0];
  const rawGearAxisA: [number, number, number] = [0, 1, 0];
  const rawGearAxisB: [number, number, number] = [0, 0, 1];

  const joints: KinematicJoint[] = [
    {
      id: 'j_non_ground_prism',
      name: 'Rotated Prismatic',
      type: 'prismatic',
      partA: 'arm_a',
      partB: 'arm_b',
      anchor: [0.02, 0, 0],
      anchorB: [0, 0, 0],
      axis: rawPrismAxis,
      motorSpeedRpm: 0,
      motorLinearSpeedMs: 0.01,
      motorTorqueNm: 50,
      motorEnabled: false,
      currentAngleRad: 0,
    },
    {
      id: 'j_non_ground_rev',
      name: 'Rotated Revolute',
      type: 'revolute',
      partA: 'arm_c',
      partB: 'arm_b',
      anchor: [0, 0, 0],
      axis: [0, 1, 0],
      motorSpeedRpm: 0,
      motorTorqueNm: 0,
      motorEnabled: false,
      currentAngleRad: 0,
    },
    {
      id: 'j_gear_explicit',
      name: 'Rotated Gear Explicit',
      type: 'gear',
      partA: 'arm_a',
      partB: 'arm_b',
      anchor: [0, 0, 0],
      axis: rawGearAxisA,
      axisB: rawGearAxisB,
      gearRatio: 0.5,
      motorSpeedRpm: 0,
      motorTorqueNm: 0,
      motorEnabled: false,
      currentAngleRad: 0,
    },
    {
      id: 'j_gear_fallback_b',
      name: 'Rotated Gear Fallback B',
      type: 'gear',
      partA: 'arm_b',
      partB: 'arm_c',
      anchor: [0, 0, 0],
      axis: [0, 0, 1],
      gearRatio: 1.0,
      motorSpeedRpm: 0,
      motorTorqueNm: 0,
      motorEnabled: false,
      currentAngleRad: 0,
    },
    {
      id: 'j_ground_world_axis',
      name: 'Grounded World Axis on Rotated Part',
      type: 'revolute',
      partA: 'ground',
      partB: 'arm_b',
      anchor: [0, 0, 0],
      axis: [0, 1, 0],
      motorSpeedRpm: 0,
      motorTorqueNm: 0,
      motorEnabled: false,
      currentAngleRad: 0,
    },
    {
      id: 'j_tilted_bench_axis',
      name: 'Tilted Bench Axis',
      type: 'prismatic',
      partA: 'tilted_rig_bench',
      partB: 'arm_b',
      anchor: [0, 0, 0],
      axis: [0, 0, 1],
      motorSpeedRpm: 0,
      motorTorqueNm: 0,
      motorEnabled: false,
      currentAngleRad: 0,
    },
    {
      id: 'j_reversed_ground',
      name: 'Reversed Ground on Rotated Part A',
      type: 'revolute',
      partA: 'arm_b',
      partB: 'WORLD',
      anchor: [0, 0, 0],
      axis: [0, 0, 1],
      motorSpeedRpm: 0,
      motorTorqueNm: 0,
      motorEnabled: false,
      currentAngleRad: 0,
    },
  ];

  const plan = buildRustSceneSyncPlan(
    [armA, armB, armC, tiltedBench],
    joints,
    DEFAULT_MATERIALS,
    baseConfig,
    'standard'
  );

  const findJoint = (id: string) => {
    const op = plan.operations.find((o) => o.tool === 'create_joint' && o.args.joint_id === id);
    assert.ok(op, `Expected create_joint op for ${id}`);
    return op.args;
  };

  // 1. Non-grounded prismatic: arm_a local +X rotated +90deg Z -> world +Y (not scaled by scale=[2,3,1])
  const prismOp = findJoint('j_non_ground_prism');
  assertVec3Close(prismOp.axis, [0, 1, 0], 'j_non_ground_prism.axis');
  assert.notEqual(prismOp.axis, rawPrismAxis, 'Expected defensive copy for axis');

  // 2. Non-grounded revolute: arm_c local +Y rotated [pi/2, 0, pi/2] -> world +Z
  const revOp = findJoint('j_non_ground_rev');
  assertVec3Close(revOp.axis, [0, 0, 1], 'j_non_ground_rev.axis');

  // 3. Gear explicit: axis_a rotated by arm_a ([0,1,0] -> [-1,0,0]), axis_b rotated by arm_b ([0,0,1] -> [0,-1,0])
  const gearExplicit = findJoint('j_gear_explicit');
  assertVec3Close(gearExplicit.axis_a, [-1, 0, 0], 'j_gear_explicit.axis_a');
  assertVec3Close(gearExplicit.axis_b, [0, -1, 0], 'j_gear_explicit.axis_b');
  assertVec3Close(gearExplicit.axis, [-1, 0, 0], 'j_gear_explicit.axis');
  assert.notEqual(gearExplicit.axis_a, rawGearAxisA);
  assert.notEqual(gearExplicit.axis_b, rawGearAxisB);
  assert.notEqual(gearExplicit.axis, gearExplicit.axis_a);

  // 4. Gear without explicit axisB: axis_a rotated by arm_b ([0,0,1] -> [0,-1,0]), axis_b rotated by arm_c ([0,0,1] -> [1,0,0])
  const gearFallback = findJoint('j_gear_fallback_b');
  assertVec3Close(gearFallback.axis_a, [0, -1, 0], 'j_gear_fallback_b.axis_a');
  assertVec3Close(gearFallback.axis_b, [1, 0, 0], 'j_gear_fallback_b.axis_b');

  // 5. World-grounded joint preserves world axis [0,1,0] regardless of arm_b rotation
  const groundWorld = findJoint('j_ground_world_axis');
  assertVec3Close(groundWorld.axis, [0, 1, 0], 'j_ground_world_axis.axis');

  // 6. Tilted static bench mapped to ground transforms its local [0,0,1] by bench R_y(pi/2) -> [1,0,0]
  const tiltedBenchOp = findJoint('j_tilted_bench_axis');
  assert.equal(tiltedBenchOp.part_a, 'ground');
  assertVec3Close(tiltedBenchOp.axis, [1, 0, 0], 'j_tilted_bench_axis.axis');

  // 7. Reversed grounded joint (partA = arm_b, partB = 'WORLD') rotates arm_b local [0,0,1] -> [0,-1,0]
  const revGround = findJoint('j_reversed_ground');
  assert.equal(revGround.part_b, 'ground');
  assertVec3Close(revGround.axis, [0, -1, 0], 'j_reversed_ground.axis');

  // 8. Auto-synthesized shaft & gear joints on tilted spur gears without explicit joints
  const { parts: rawGearParts, config: clashConfig } = makeDualGearClashScene();
  const tiltedGearA: CadPart = { ...rawGearParts[0], rotation: [Math.PI / 2, 0, 0] };
  const zRotatedGearB: CadPart = { ...rawGearParts[1], rotation: [0, 0, Math.PI / 22] };
  const autoPlan = buildRustSceneSyncPlan(
    [tiltedGearA, zRotatedGearB],
    [],
    DEFAULT_MATERIALS,
    clashConfig,
    'standard'
  );
  const autoRevA = autoPlan.operations.find(
    (o) => o.tool === 'create_joint' && o.args.joint_id === `auto_rev_${tiltedGearA.id}`
  );
  const autoRevB = autoPlan.operations.find(
    (o) => o.tool === 'create_joint' && o.args.joint_id === `auto_rev_${zRotatedGearB.id}`
  );
  const autoGear = autoPlan.operations.find(
    (o) =>
      o.tool === 'create_joint' &&
      o.args.joint_id === `auto_gear_${tiltedGearA.id}_${zRotatedGearB.id}`
  );
  assert.ok(autoRevA && autoRevB && autoGear, 'Expected auto-synthesized gear joints');
  assertVec3Close(autoRevA.args.axis, [0, -1, 0], 'auto_rev tiltedGearA axis');
  assertVec3Close(autoRevB.args.axis, [0, 0, 1], 'auto_rev zRotatedGearB axis');
  assertVec3Close(autoGear.args.axis_a, [0, -1, 0], 'auto_gear axis_a');
  assertVec3Close(autoGear.args.axis_b, [0, 0, 1], 'auto_gear axis_b');
});

test('P5-T79: buildRustSceneSyncPlan does not force set_joint_motor on passive inter-link or secondary joints while preserving counter_clash and torque_overload gear drives', () => {
  const { parts, joints, config } = makeDualGearClashScene();

  // 1. counter_clash: include secondary passive grounded joints (both before and after primary),
  // passive inter-link revolute/prismatic joints, and an active inter-link prismatic actuator.
  const secondaryPrismBefore: KinematicJoint = {
    id: 'j_sec_prism_before',
    name: 'Secondary Axial Guide',
    type: 'prismatic',
    partA: 'test_rig_bench',
    partB: 'clash_gear_left',
    anchor: [-0.0254, 0, 0],
    axis: [0, 0, 1],
    motorSpeedRpm: 0,
    motorLinearSpeedMs: 0,
    motorTorqueNm: 0,
    motorEnabled: false,
    currentAngleRad: 0,
  };
  const secondaryRevAfter: KinematicJoint = {
    id: 'j_sec_rev_after',
    name: 'Secondary Grounded Bearing',
    type: 'revolute',
    partA: 'clash_gear_right',
    partB: 'ground',
    anchor: [0, 0, 0],
    axis: [0, 0, 1],
    motorSpeedRpm: 0,
    motorTorqueNm: 0,
    motorEnabled: false,
    currentAngleRad: 0,
  };
  const passiveInterRev: KinematicJoint = {
    id: 'j_inter_passive_rev',
    name: 'Passive Inter-Link Revolute',
    type: 'revolute',
    partA: 'clash_gear_left',
    partB: 'clash_gear_right',
    anchor: [0.02, 0, 0],
    axis: [0, 0, 1],
    motorSpeedRpm: 99,
    motorTorqueNm: 77,
    motorEnabled: false,
    currentAngleRad: 0,
  };
  const passiveInterPrism: KinematicJoint = {
    id: 'j_inter_passive_prism',
    name: 'Passive Inter-Link Prismatic',
    type: 'prismatic',
    partA: 'clash_gear_right',
    partB: 'clash_gear_left',
    anchor: [0, 0, 0],
    axis: [1, 0, 0],
    motorSpeedRpm: 0,
    motorLinearSpeedMs: 0.1,
    motorTorqueNm: 55,
    motorEnabled: false,
    currentAngleRad: 0,
  };
  const activeInterPrism: KinematicJoint = {
    id: 'j_inter_active_prism',
    name: 'Active Inter-Link Actuator',
    type: 'prismatic',
    partA: 'clash_gear_left',
    partB: 'clash_gear_right',
    anchor: [0, 0, 0],
    axis: [1, 0, 0],
    motorSpeedRpm: 0,
    motorLinearSpeedMs: 0.035,
    motorTorqueNm: 42,
    motorEnabled: true,
    currentAngleRad: 0,
  };

  const clashPlan = buildRustSceneSyncPlan(
    parts,
    [
      secondaryPrismBefore,
      joints[0], // rev_left (primary grounded for clash_gear_left)
      joints[1], // rev_right (primary grounded for clash_gear_right)
      secondaryRevAfter,
      passiveInterRev,
      passiveInterPrism,
      activeInterPrism,
    ],
    DEFAULT_MATERIALS,
    config,
    'standard'
  );

  const clashMotors = clashPlan.operations.filter((o) => o.tool === 'set_joint_motor');
  assert.deepEqual(
    clashMotors.map((m) => m.args.joint_id),
    ['rev_left', 'rev_right', 'j_inter_active_prism']
  );
  assert.ok(
    Math.abs(Number(clashMotors[0].args.target_velocity) - (210 * 2 * Math.PI) / 60) < 1e-4
  );
  assert.equal(clashMotors[0].args.max_force, 280);
  assert.ok(
    Math.abs(Number(clashMotors[1].args.target_velocity) - (210 * 2 * Math.PI) / 60) < 1e-4
  );
  assert.equal(clashMotors[1].args.max_force, 280);
  // Active inter-link actuator keeps its own speed & torque without DestructionSimConfig overwrite
  assert.equal(clashMotors[2].args.target_velocity, 0.035);
  assert.equal(clashMotors[2].args.max_force, 42);

  // 2. torque_overload: passive braked primary shaft on driven gear gets braking torque,
  // while secondary grounded and passive inter-link joints do not get set_joint_motor.
  const overloadConfig: DestructionSimConfig = {
    ...config,
    scenarioMode: 'torque_overload',
    motorRpmLeft: 180,
    motorRpmRight: -120,
    impactTorqueNm: 260,
  };
  const passiveDrivenShaft: KinematicJoint = {
    ...joints[1],
    motorEnabled: false,
    motorSpeedRpm: 0,
    motorTorqueNm: 0,
  };
  const overloadPlan = buildRustSceneSyncPlan(
    parts,
    [joints[0], passiveDrivenShaft, secondaryRevAfter, passiveInterRev],
    DEFAULT_MATERIALS,
    overloadConfig,
    'standard'
  );

  const overloadMotors = overloadPlan.operations.filter((o) => o.tool === 'set_joint_motor');
  assert.deepEqual(
    overloadMotors.map((m) => m.args.joint_id),
    ['rev_left', 'rev_right']
  );
  assert.ok(
    Math.abs(Number(overloadMotors[0].args.target_velocity) - (180 * 2 * Math.PI) / 60) < 1e-4
  );
  assert.equal(overloadMotors[0].args.max_force, 260);
  assert.equal(overloadMotors[1].args.target_velocity, 0);
  assert.equal(overloadMotors[1].args.max_force, Number((260 * 0.85).toFixed(4)));

  // 3. Non-gear 2-link mechanism under default counter_clash mode:
  // passive inter-link and passive grounded joints must remain unmotorized.
  const linkA: CadPart = {
    id: 'link_a',
    name: 'Link A',
    materialId: 'steel_1045',
    visible: true,
    isFixed: false,
    position: [0, 0, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    dag: [{ id: 'ba', name: 'Box A', type: 'box', enabled: true, params: { width: 0.08, height: 0.02, depth: 0.02 } }],
    mesh: makeDummyMesh(0.08),
  };
  const linkB: CadPart = {
    id: 'link_b',
    name: 'Link B',
    materialId: 'alu_6061',
    visible: true,
    isFixed: false,
    position: [0.08, 0, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    dag: [{ id: 'bb', name: 'Box B', type: 'box', enabled: true, params: { width: 0.08, height: 0.02, depth: 0.02 } }],
    mesh: makeDummyMesh(0.08),
  };
  const mechPlan = buildRustSceneSyncPlan(
    [linkA, linkB],
    [
      {
        id: 'j_ground_drive_a',
        name: 'Drive A',
        type: 'revolute',
        partA: 'ground',
        partB: 'link_a',
        anchor: [0, 0, 0],
        axis: [0, 0, 1],
        motorSpeedRpm: 60,
        motorTorqueNm: 50,
        motorEnabled: true,
        currentAngleRad: 0,
      },
      {
        id: 'j_ab_passive',
        name: 'Passive Link Hinge',
        type: 'revolute',
        partA: 'link_a',
        partB: 'link_b',
        anchor: [0.04, 0, 0],
        anchorB: [-0.04, 0, 0],
        axis: [0, 0, 1],
        motorSpeedRpm: 0,
        motorTorqueNm: 0,
        motorEnabled: false,
        currentAngleRad: 0,
      },
      {
        id: 'j_ground_passive_b',
        name: 'Passive Guide B',
        type: 'prismatic',
        partA: 'ground',
        partB: 'link_b',
        anchor: [0.08, 0, 0],
        axis: [1, 0, 0],
        motorSpeedRpm: 0,
        motorLinearSpeedMs: 0,
        motorTorqueNm: 0,
        motorEnabled: false,
        currentAngleRad: 0,
      },
    ],
    DEFAULT_MATERIALS,
    config,
    'standard'
  );

  const mechMotors = mechPlan.operations.filter((o) => o.tool === 'set_joint_motor');
  assert.deepEqual(
    mechMotors.map((m) => m.args.joint_id),
    ['j_ground_drive_a']
  );
});




