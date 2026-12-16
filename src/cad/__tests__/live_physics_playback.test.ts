import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import {
  applyLivePhysicsPoseToParts,
  hasPlayablePhysicsSimulation,
  resolvePhysicsPlaybackDurationSec,
  sampleLivePhysicsPosesAtTime,
} from '../live_physics_playback';
import type { LivePhysicsSimulation } from '../live_sync_adapter';
import type { CadPart } from '../../types/cad';
import { createEmptyMeshGeometry } from '../mesh_metrics';

function quatZ(rad: number): [number, number, number, number] {
  const q = new THREE.Quaternion().setFromAxisAngle(
    new THREE.Vector3(0, 0, 1),
    rad
  );
  return [q.x, q.y, q.z, q.w];
}

function makeTestPart(id: string, isFixed = false): CadPart {
  return {
    id,
    name: id,
    materialId: 'steel_1045',
    dag: [],
    mesh: createEmptyMeshGeometry(),
    visible: true,
    isFixed,
    position: [0, 0, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
  };
}

const sampleSim: LivePhysicsSimulation = {
  success: true,
  duration_s: 1.0,
  step_count: 60,
  step_size_s: 1 / 60,
  peak_joint_forces: { j_gear: 12.5 },
  collisions: [],
  trajectories: [
    {
      part_id: 'pinion',
      samples: [
        {
          time_s: 0.0,
          position_m: [0, 0, 0],
          orientation_quat: quatZ(0),
          linear_velocity_m_s: [0, 0, 0],
          angular_velocity_rad_s: [0, 0, 2],
        },
        {
          time_s: 0.5,
          position_m: [0.01, 0, 0],
          orientation_quat: quatZ(1.0),
          linear_velocity_m_s: [0.02, 0, 0],
          angular_velocity_rad_s: [0, 0, 2],
        },
        {
          time_s: 1.0,
          position_m: [0.02, 0, 0],
          orientation_quat: quatZ(2.0),
          linear_velocity_m_s: [0.02, 0, 0],
          angular_velocity_rad_s: [0, 0, 2],
        },
      ],
    },
  ],
};

test('hasPlayablePhysicsSimulation detects multi-sample trajectories', () => {
  assert.equal(hasPlayablePhysicsSimulation(sampleSim), true);
  assert.equal(
    hasPlayablePhysicsSimulation({
      ...sampleSim,
      trajectories: [
        {
          part_id: 'pinion',
          samples: [sampleSim.trajectories[0].samples[0]],
        },
      ],
    }),
    false
  );
  assert.equal(hasPlayablePhysicsSimulation(null), false);
});

test('resolvePhysicsPlaybackDurationSec uses duration_s or last sample time', () => {
  assert.ok(Math.abs(resolvePhysicsPlaybackDurationSec(sampleSim) - 1.0) < 1e-9);
  assert.ok(
    Math.abs(
      resolvePhysicsPlaybackDurationSec({ ...sampleSim, duration_s: 0 }) - 1.0
    ) < 1e-9
  );
});

test('sampleLivePhysicsPosesAtTime interpolates position and quaternion slerp', () => {
  const poses = sampleLivePhysicsPosesAtTime(sampleSim, 0.25);
  const pinion = poses.get('pinion');
  assert.ok(pinion);
  assert.ok(Math.abs(pinion.position[0] - 0.005) < 1e-6);
  assert.ok(Math.abs(pinion.rotation[2] - 0.5) < 1e-5);
});

test('applyLivePhysicsPoseToParts updates non-fixed parts and keeps fixed parts at origin', () => {
  const parts = [makeTestPart('housing', true), makeTestPart('pinion', false)];
  const updated = applyLivePhysicsPoseToParts(parts, sampleSim, 0.75);
  assert.deepEqual(updated[0].position, [0, 0, 0]);
  assert.deepEqual(updated[0].rotation, [0, 0, 0]);
  assert.ok(Math.abs(updated[1].position[0] - 0.015) < 1e-6);
  assert.ok(Math.abs(updated[1].rotation[2] - 1.5) < 1e-5);
});
