import * as THREE from 'three';
import type { CadPart } from '../types/cad';
import type {
  LivePhysicsSample,
  LivePhysicsSimulation,
} from './live_sync_adapter';

export interface InterpolatedBodyPose {
  position: [number, number, number];
  rotation: [number, number, number];
}

const _p0 = new THREE.Vector3();
const _p1 = new THREE.Vector3();
const _pOut = new THREE.Vector3();
const _q0 = new THREE.Quaternion();
const _q1 = new THREE.Quaternion();
const _qOut = new THREE.Quaternion();
const _eulerOut = new THREE.Euler(0, 0, 0, 'XYZ');

/**
 * Returns true if the `LivePhysicsSimulation` payload contains at least one
 * multi-sample rigid-body trajectory suitable for animated playback.
 */
export function hasPlayablePhysicsSimulation(
  sim: LivePhysicsSimulation | null | undefined
): sim is LivePhysicsSimulation {
  if (!sim || !Array.isArray(sim.trajectories)) return false;
  return sim.trajectories.some(
    (t) => Array.isArray(t.samples) && t.samples.length > 1
  );
}

/**
 * Computes effective playback duration (in seconds) from `sim.duration_s`
 * or the maximum sample timestamp across trajectories.
 */
export function resolvePhysicsPlaybackDurationSec(
  sim: LivePhysicsSimulation | null | undefined
): number {
  if (!sim) return 0;
  let maxSampleTime = Number.isFinite(sim.duration_s) ? sim.duration_s : 0;
  for (const traj of sim.trajectories || []) {
    const last = traj.samples?.[traj.samples.length - 1];
    if (last && Number.isFinite(last.time_s) && last.time_s > maxSampleTime) {
      maxSampleTime = last.time_s;
    }
  }
  return Math.max(0, maxSampleTime);
}

function findSampleBracketIndex(
  samples: readonly LivePhysicsSample[],
  timeSec: number
): number {
  let lo = 0;
  let hi = samples.length - 2;
  while (lo <= hi) {
    const mid = (lo + hi) >> 1;
    if (samples[mid + 1].time_s < timeSec) {
      lo = mid + 1;
    } else if (samples[mid].time_s > timeSec) {
      hi = mid - 1;
    } else {
      return mid;
    }
  }
  return Math.max(0, Math.min(samples.length - 2, lo));
}

function interpolateSamplePose(
  samples: readonly LivePhysicsSample[],
  timeSec: number
): InterpolatedBodyPose | null {
  if (!samples || samples.length === 0) return null;

  if (samples.length === 1 || timeSec <= samples[0].time_s) {
    const s = samples[0];
    _q0
      .set(
        s.orientation_quat[0],
        s.orientation_quat[1],
        s.orientation_quat[2],
        s.orientation_quat[3]
      )
      .normalize();
    _eulerOut.setFromQuaternion(_q0, 'XYZ');
    return {
      position: [s.position_m[0], s.position_m[1], s.position_m[2]],
      rotation: [_eulerOut.x, _eulerOut.y, _eulerOut.z],
    };
  }

  const lastIdx = samples.length - 1;
  if (timeSec >= samples[lastIdx].time_s) {
    const s = samples[lastIdx];
    _q0
      .set(
        s.orientation_quat[0],
        s.orientation_quat[1],
        s.orientation_quat[2],
        s.orientation_quat[3]
      )
      .normalize();
    _eulerOut.setFromQuaternion(_q0, 'XYZ');
    return {
      position: [s.position_m[0], s.position_m[1], s.position_m[2]],
      rotation: [_eulerOut.x, _eulerOut.y, _eulerOut.z],
    };
  }

  const idx = findSampleBracketIndex(samples, timeSec);
  const s0 = samples[idx];
  const s1 = samples[idx + 1];
  const span = s1.time_s - s0.time_s;
  const alpha =
    span > 1e-12 ? Math.max(0, Math.min(1, (timeSec - s0.time_s) / span)) : 0;

  _p0.set(s0.position_m[0], s0.position_m[1], s0.position_m[2]);
  _p1.set(s1.position_m[0], s1.position_m[1], s1.position_m[2]);
  _pOut.lerpVectors(_p0, _p1, alpha);

  _q0
    .set(
      s0.orientation_quat[0],
      s0.orientation_quat[1],
      s0.orientation_quat[2],
      s0.orientation_quat[3]
    )
    .normalize();
  _q1
    .set(
      s1.orientation_quat[0],
      s1.orientation_quat[1],
      s1.orientation_quat[2],
      s1.orientation_quat[3]
    )
    .normalize();
  _qOut.slerpQuaternions(_q0, _q1, alpha);
  _eulerOut.setFromQuaternion(_qOut, 'XYZ');

  return {
    position: [_pOut.x, _pOut.y, _pOut.z],
    rotation: [_eulerOut.x, _eulerOut.y, _eulerOut.z],
  };
}

/**
 * Samples interpolated rigid-body poses (`position` in meters, `rotation` as XYZ Euler radians)
 * for all parts in `sim.trajectories` at `timeSec`.
 */
export function sampleLivePhysicsPosesAtTime(
  sim: LivePhysicsSimulation,
  timeSec: number
): Map<string, InterpolatedBodyPose> {
  const poses = new Map<string, InterpolatedBodyPose>();
  const safeTime = Number.isFinite(timeSec) ? Math.max(0, timeSec) : 0;

  for (const traj of sim.trajectories) {
    const pose = interpolateSamplePose(traj.samples, safeTime);
    if (pose) {
      poses.set(traj.part_id, pose);
    }
  }
  return poses;
}

/**
 * Applies interpolated rigid-body trajectory poses from `sim` at `timeSec` onto `parts`.
 * Fixed parts and parts absent from `sim.trajectories` remain at `[0, 0, 0]`.
 */
export function applyLivePhysicsPoseToParts(
  parts: readonly CadPart[],
  sim: LivePhysicsSimulation | null | undefined,
  timeSec: number
): CadPart[] {
  if (!sim || !Array.isArray(sim.trajectories) || sim.trajectories.length === 0) {
    return parts as CadPart[];
  }
  const poses = sampleLivePhysicsPosesAtTime(sim, timeSec);
  return parts.map((part) => {
    if (part.isFixed) {
      if (
        part.position[0] === 0 &&
        part.position[1] === 0 &&
        part.position[2] === 0 &&
        part.rotation[0] === 0 &&
        part.rotation[1] === 0 &&
        part.rotation[2] === 0
      ) {
        return part;
      }
      return {
        ...part,
        position: [0, 0, 0],
        rotation: [0, 0, 0],
      };
    }
    const pose = poses.get(part.id);
    if (!pose) {
      return part;
    }
    return {
      ...part,
      position: pose.position,
      rotation: pose.rotation,
    };
  });
}
