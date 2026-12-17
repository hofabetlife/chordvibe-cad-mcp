import * as THREE from 'three';
import type {
  CadPart,
  DestructionCache,
  DestructionCacheFrame,
  EngineeringWorkbench,
  FeaBoundaryCondition,
  FeaSimulationResult,
  KinematicJoint,
} from '../types/cad';
import type { LivePhysicsSimulation } from './live_sync_adapter';

export type ForceVectorCategory =
  | 'applied_fea'
  | 'contact'
  | 'reaction'
  | 'motor_drive';

export interface ForceVectorVisual {
  id: string;
  category: ForceVectorCategory;
  origin: [number, number, number];
  force: [number, number, number];
  magnitudeN: number;
  label?: string;
  colorHex: number;
  /** When true, arrow tip touches `origin` (shaft extends opposite to force direction). Ideal for compressive surface loads. */
  tipAtOrigin: boolean;
  /** Render above solid geometry (depthTest = false) so internal contact/joint vectors remain visible. */
  alwaysOnTop: boolean;
  /** Visual radius scale (1 = primary arrow with label, < 1 = companion distributed face arrow). */
  radiusScale: number;
  /** Normalized display length multiplier (computed by `computeForceArrowLength`). */
  lengthScale: number;
}

export interface FixedSupportVisual {
  id: string;
  position: [number, number, number];
  normal: [number, number, number];
  size: number;
}

export interface PartWorldAabb {
  min: [number, number, number];
  max: [number, number, number];
  center: [number, number, number];
  size: [number, number, number];
  diag: number;
}

const DEFAULT_PART_AABB: PartWorldAabb = {
  min: [-0.02, -0.02, -0.02],
  max: [0.02, 0.02, 0.02],
  center: [0, 0, 0],
  size: [0.04, 0.04, 0.04],
  diag: Math.hypot(0.04, 0.04, 0.04),
};

function trimTrailingZeros(text: string): string {
  return text.replace(/(\.\d*?[1-9])0+$/, '$1').replace(/\.0+$/, '');
}

/**
 * Formats a force magnitude in Newtons into concise Russian engineering units (`Н`, `кН`, `МН`).
 */
export function formatForceMagnitudeRu(forceN: number): string {
  const abs = Math.abs(forceN);
  if (!Number.isFinite(abs) || abs < 1e-6) return '0 Н';
  if (abs < 1000) {
    const rounded = abs >= 100 ? Math.round(abs).toString() : trimTrailingZeros(abs.toFixed(1));
    return `${rounded} Н`;
  }
  if (abs < 1_000_000) {
    const kn = abs / 1000;
    const formatted = kn >= 100 ? Math.round(kn).toString() : trimTrailingZeros(kn.toFixed(kn >= 10 ? 1 : 2));
    return `${formatted} кН`;
  }
  const mn = abs / 1_000_000;
  return `${trimTrailingZeros(mn.toFixed(2))} МН`;
}

/**
 * Formats a torque magnitude in N·m into concise Russian units.
 */
export function formatTorqueMagnitudeRu(torqueNm: number): string {
  const abs = Math.abs(torqueNm);
  if (!Number.isFinite(abs) || abs < 1e-6) return '0 Н·м';
  const val = abs >= 10 ? Math.round(abs).toString() : trimTrailingZeros(abs.toFixed(1));
  return `${val} Н·м`;
}

/**
 * Computes world-space axis-aligned bounding box of a `CadPart` including position, Euler XYZ rotation, and scale.
 */
export function computePartWorldAabb(
  part: CadPart,
  overridePose?: {
    position?: [number, number, number];
    rotation?: [number, number, number];
    quaternion?: [number, number, number, number];
  }
): PartWorldAabb {
  const bb = part.mesh?.boundingBox;
  if (!bb) return DEFAULT_PART_AABB;

  const pos = overridePose?.position ?? part.position ?? [0, 0, 0];
  const scale = part.scale ?? [1, 1, 1];
  const quat = overridePose?.quaternion
    ? new THREE.Quaternion(
        overridePose.quaternion[0],
        overridePose.quaternion[1],
        overridePose.quaternion[2],
        overridePose.quaternion[3]
      ).normalize()
    : new THREE.Quaternion().setFromEuler(
        new THREE.Euler(
          overridePose?.rotation?.[0] ?? part.rotation?.[0] ?? 0,
          overridePose?.rotation?.[1] ?? part.rotation?.[1] ?? 0,
          overridePose?.rotation?.[2] ?? part.rotation?.[2] ?? 0,
          'XYZ'
        )
      );

  const mat = new THREE.Matrix4().compose(
    new THREE.Vector3(pos[0], pos[1], pos[2]),
    quat,
    new THREE.Vector3(scale[0] || 1, scale[1] || 1, scale[2] || 1)
  );

  const localMin = bb.min;
  const localMax = bb.max;
  const min: [number, number, number] = [Infinity, Infinity, Infinity];
  const max: [number, number, number] = [-Infinity, -Infinity, -Infinity];
  const v = new THREE.Vector3();

  for (let ix = 0; ix < 2; ix++) {
    const x = ix === 0 ? localMin[0] : localMax[0];
    for (let iy = 0; iy < 2; iy++) {
      const y = iy === 0 ? localMin[1] : localMax[1];
      for (let iz = 0; iz < 2; iz++) {
        const z = iz === 0 ? localMin[2] : localMax[2];
        v.set(x, y, z).applyMatrix4(mat);
        if (v.x < min[0]) min[0] = v.x;
        if (v.y < min[1]) min[1] = v.y;
        if (v.z < min[2]) min[2] = v.z;
        if (v.x > max[0]) max[0] = v.x;
        if (v.y > max[1]) max[1] = v.y;
        if (v.z > max[2]) max[2] = v.z;
      }
    }
  }

  if (!Number.isFinite(min[0])) return DEFAULT_PART_AABB;

  const size: [number, number, number] = [
    Math.max(1e-5, max[0] - min[0]),
    Math.max(1e-5, max[1] - min[1]),
    Math.max(1e-5, max[2] - min[2]),
  ];
  return {
    min,
    max,
    center: [
      (min[0] + max[0]) * 0.5,
      (min[1] + max[1]) * 0.5,
      (min[2] + max[2]) * 0.5,
    ],
    size,
    diag: Math.hypot(size[0], size[1], size[2]),
  };
}

function transformPartLocalPoint(
  part: CadPart,
  localPt: [number, number, number]
): [number, number, number] {
  const scale = part.scale ?? [1, 1, 1];
  const rot = part.rotation ?? [0, 0, 0];
  const pos = part.position ?? [0, 0, 0];
  const v = new THREE.Vector3(
    localPt[0] * (scale[0] || 1),
    localPt[1] * (scale[1] || 1),
    localPt[2] * (scale[2] || 1)
  );
  v.applyEuler(new THREE.Euler(rot[0], rot[1], rot[2], 'XYZ'));
  return [v.x + pos[0], v.y + pos[1], v.z + pos[2]];
}

interface FaceRegionFrame {
  center: [number, number, number];
  outwardNormal: [number, number, number];
  tangentU: [number, number, number];
  tangentV: [number, number, number];
  spanU: number;
  spanV: number;
  isPlanarFace: boolean;
}

function resolveFaceRegionFrame(
  bounds: PartWorldAabb,
  region: string
): FaceRegionFrame {
  const [cx, cy, cz] = bounds.center;
  const [sx, sy, sz] = bounds.size;

  switch (region.toLowerCase()) {
    case 'min_x':
    case 'left':
      return {
        center: [bounds.min[0], cy, cz],
        outwardNormal: [-1, 0, 0],
        tangentU: [0, 1, 0],
        tangentV: [0, 0, 1],
        spanU: sy,
        spanV: sz,
        isPlanarFace: true,
      };
    case 'max_x':
    case 'right':
      return {
        center: [bounds.max[0], cy, cz],
        outwardNormal: [1, 0, 0],
        tangentU: [0, 1, 0],
        tangentV: [0, 0, 1],
        spanU: sy,
        spanV: sz,
        isPlanarFace: true,
      };
    case 'min_y':
    case 'bottom':
      return {
        center: [cx, bounds.min[1], cz],
        outwardNormal: [0, -1, 0],
        tangentU: [1, 0, 0],
        tangentV: [0, 0, 1],
        spanU: sx,
        spanV: sz,
        isPlanarFace: true,
      };
    case 'max_y':
    case 'top':
    case 'cap_top':
      return {
        center: [cx, bounds.max[1], cz],
        outwardNormal: [0, 1, 0],
        tangentU: [1, 0, 0],
        tangentV: [0, 0, 1],
        spanU: sx,
        spanV: sz,
        isPlanarFace: true,
      };
    case 'min_z':
    case 'back':
    case 'cap_bottom':
      return {
        center: [cx, cy, bounds.min[2]],
        outwardNormal: [0, 0, -1],
        tangentU: [1, 0, 0],
        tangentV: [0, 1, 0],
        spanU: sx,
        spanV: sy,
        isPlanarFace: true,
      };
    case 'max_z':
    case 'front':
      return {
        center: [cx, cy, bounds.max[2]],
        outwardNormal: [0, 0, 1],
        tangentU: [1, 0, 0],
        tangentV: [0, 1, 0],
        spanU: sx,
        spanV: sy,
        isPlanarFace: true,
      };
    default:
      return {
        center: [bounds.max[0], cy, cz],
        outwardNormal: [1, 0, 0],
        tangentU: [0, 1, 0],
        tangentV: [0, 0, 1],
        spanU: sy,
        spanV: sz,
        isPlanarFace: false,
      };
  }
}

function buildCompanionOffsets(
  frame: FaceRegionFrame,
  minSpanThreshold: number
): [number, number, number][] {
  if (!frame.isPlanarFace) return [];
  const hasU = frame.spanU > minSpanThreshold;
  const hasV = frame.spanV > minSpanThreshold;
  if (!hasU && !hasV) return [];

  const uStep = hasU ? frame.spanU * 0.28 : 0;
  const vStep = hasV ? frame.spanV * 0.28 : 0;
  const pairs: [number, number][] =
    hasU && hasV
      ? [
          [-uStep, -vStep],
          [uStep, -vStep],
          [-uStep, vStep],
          [uStep, vStep],
        ]
      : hasU
        ? [
            [-uStep, 0],
            [uStep, 0],
          ]
        : [
            [0, -vStep],
            [0, vStep],
          ];

  return pairs.map(([du, dv]) => [
    frame.center[0] + frame.tangentU[0] * du + frame.tangentV[0] * dv,
    frame.center[1] + frame.tangentU[1] * du + frame.tangentV[1] * dv,
    frame.center[2] + frame.tangentU[2] * du + frame.tangentV[2] * dv,
  ]);
}

export function buildFeaForceAndSupportVisuals(params: {
  parts: readonly CadPart[];
  selectedPartId: string;
  feaResult: FeaSimulationResult | null;
  draftConditions?: readonly FeaBoundaryCondition[];
  activeWorkbench: EngineeringWorkbench;
}): {
  forces: ForceVectorVisual[];
  supports: FixedSupportVisual[];
} {
  const { parts, selectedPartId, feaResult, draftConditions, activeWorkbench } = params;
  const forces: ForceVectorVisual[] = [];
  const supports: FixedSupportVisual[] = [];

  // In FEA workbench, show live draftConditions when user is configuring loads;
  // otherwise show solved feaResult.conditions if available.
  const useDraft =
    activeWorkbench === 'fea' &&
    Boolean(draftConditions && draftConditions.length > 0);
  const conditions = useDraft
    ? draftConditions!
    : feaResult?.conditions ?? [];

  if (conditions.length === 0) {
    return { forces, supports };
  }

  const targetPart =
    (!useDraft && feaResult
      ? parts.find((p) => p.id === feaResult.partId)
      : undefined) ||
    parts.find((p) => p.id === selectedPartId) ||
    parts[0];

  if (!targetPart || !targetPart.visible) {
    return { forces, supports };
  }

  const bounds = computePartWorldAabb(targetPart);
  const supportSize = Math.max(0.004, Math.min(0.025, bounds.diag * 0.055));

  conditions.forEach((cond, idx) => {
    if (cond.type === 'fixed') {
      if (cond.position && (cond.region === 'point' || cond.region === 'edge')) {
        supports.push({
          id: `fea_fix_${idx}`,
          position: transformPartLocalPoint(targetPart, cond.position),
          normal: [0, 1, 0],
          size: supportSize,
        });
      } else {
        const frame = resolveFaceRegionFrame(bounds, cond.region);
        supports.push({
          id: `fea_fix_${idx}_c`,
          position: frame.center,
          normal: frame.outwardNormal,
          size: supportSize,
        });
        const extras = buildCompanionOffsets(frame, bounds.diag * 0.08);
        extras.forEach((pt, eIdx) => {
          supports.push({
            id: `fea_fix_${idx}_${eIdx}`,
            position: pt,
            normal: frame.outwardNormal,
            size: supportSize * 0.85,
          });
        });
      }
      return;
    }

    if (cond.type === 'force' && cond.forceVector) {
      const [fx, fy, fz] = cond.forceVector;
      const mag = Math.hypot(fx, fy, fz);
      if (!Number.isFinite(mag) || mag <= 1e-6) return;

      const ux = fx / mag;
      const uy = fy / mag;
      const uz = fz / mag;
      const label = `F = ${formatForceMagnitudeRu(mag)}`;

      if (cond.position && (cond.region === 'point' || cond.region === 'edge')) {
        const origin = transformPartLocalPoint(targetPart, cond.position);
        forces.push({
          id: `fea_force_${idx}`,
          category: 'applied_fea',
          origin,
          force: [fx, fy, fz],
          magnitudeN: mag,
          label,
          colorHex: 0xff3b30,
          tipAtOrigin: false,
          alwaysOnTop: true,
          radiusScale: 1,
          lengthScale: 1,
        });
        return;
      }

      const frame = resolveFaceRegionFrame(bounds, cond.region);
      const dotNormal =
        ux * frame.outwardNormal[0] +
        uy * frame.outwardNormal[1] +
        uz * frame.outwardNormal[2];
      // Compressive / pushing into the face: put tip on face so arrow sits cleanly outside the body
      const tipAtOrigin = dotNormal < -0.15;

      forces.push({
        id: `fea_force_${idx}_primary`,
        category: 'applied_fea',
        origin: frame.center,
        force: [fx, fy, fz],
        magnitudeN: mag,
        label,
        colorHex: 0xff3b30,
        tipAtOrigin,
        alwaysOnTop: false,
        radiusScale: 1,
        lengthScale: 1,
      });

      const companions = buildCompanionOffsets(frame, bounds.diag * 0.08);
      companions.forEach((pt, cIdx) => {
        forces.push({
          id: `fea_force_${idx}_c_${cIdx}`,
          category: 'applied_fea',
          origin: pt,
          force: [fx, fy, fz],
          magnitudeN: mag,
          colorHex: 0xff3b30,
          tipAtOrigin,
          alwaysOnTop: false,
          radiusScale: 0.65,
          lengthScale: 0.85,
        });
      });
    }
  });

  return { forces, supports };
}

function getWorldJointAnchorAndAxis(
  joint: KinematicJoint,
  partsById: Map<string, CadPart>
): { origin: [number, number, number]; axis: [number, number, number] } {
  const partA = partsById.get(joint.partA);
  const partB = partsById.get(joint.partB);
  const origin =
    partA && joint.partA !== 'ground' && joint.partA !== 'world'
      ? transformPartLocalPoint(partA, joint.anchor)
      : joint.anchor;

  const axisSource = partA && joint.partA !== 'ground' && joint.partA !== 'world' ? partA : partB;
  const rawAxis = new THREE.Vector3(joint.axis[0], joint.axis[1], joint.axis[2]);
  if (axisSource) {
    rawAxis.applyEuler(
      new THREE.Euler(
        axisSource.rotation[0],
        axisSource.rotation[1],
        axisSource.rotation[2],
        'XYZ'
      )
    );
  }
  if (rawAxis.lengthSq() < 1e-9) rawAxis.set(0, 0, 1);
  rawAxis.normalize();

  return {
    origin,
    axis: [rawAxis.x, rawAxis.y, rawAxis.z],
  };
}

function buildTorqueCoupleVectors(params: {
  idPrefix: string;
  center: [number, number, number];
  axis: [number, number, number];
  leverRadius: number;
  torqueNm: number;
  signedDirection: number;
  colorHex: number;
  label: string;
}): ForceVectorVisual[] {
  const { idPrefix, center, axis, leverRadius, torqueNm, signedDirection, colorHex, label } = params;
  const magTorque = Math.abs(torqueNm);
  if (magTorque <= 1e-6 || leverRadius <= 1e-6) return [];

  const aVec = new THREE.Vector3(axis[0], axis[1], axis[2]).normalize();
  const ref = Math.abs(aVec.x) < 0.8 ? new THREE.Vector3(1, 0, 0) : new THREE.Vector3(0, 1, 0);
  const radial = new THREE.Vector3().crossVectors(aVec, ref).normalize();
  const tangent = new THREE.Vector3().crossVectors(aVec, radial).normalize();
  const dirSign = signedDirection >= 0 ? 1 : -1;
  const equivForceN = magTorque / Math.max(0.005, leverRadius);

  const p1: [number, number, number] = [
    center[0] + radial.x * leverRadius,
    center[1] + radial.y * leverRadius,
    center[2] + radial.z * leverRadius,
  ];
  const f1: [number, number, number] = [
    tangent.x * equivForceN * dirSign,
    tangent.y * equivForceN * dirSign,
    tangent.z * equivForceN * dirSign,
  ];

  const p2: [number, number, number] = [
    center[0] - radial.x * leverRadius,
    center[1] - radial.y * leverRadius,
    center[2] - radial.z * leverRadius,
  ];
  const f2: [number, number, number] = [-f1[0], -f1[1], -f1[2]];

  return [
    {
      id: `${idPrefix}_t1`,
      category: 'motor_drive',
      origin: p1,
      force: f1,
      magnitudeN: equivForceN,
      label,
      colorHex,
      tipAtOrigin: false,
      alwaysOnTop: true,
      radiusScale: 0.82,
      lengthScale: 0.85,
    },
    {
      id: `${idPrefix}_t2`,
      category: 'motor_drive',
      origin: p2,
      force: f2,
      magnitudeN: equivForceN,
      colorHex,
      tipAtOrigin: false,
      alwaysOnTop: true,
      radiusScale: 0.82,
      lengthScale: 0.85,
    },
  ];
}

/**
 * Extracts active contact force vectors, hub reaction vectors, external ramp loads,
 * and motor drive torque vectors for the current coupled FEM / destruction frame.
 */
export function buildDestructionForceVisuals(params: {
  cache: DestructionCache;
  frame: DestructionCacheFrame;
  parts: readonly CadPart[];
  joints: readonly KinematicJoint[];
}): ForceVectorVisual[] {
  const { cache, frame, parts, joints } = params;
  const visuals: ForceVectorVisual[] = [];
  const partsById = new Map(parts.map((p) => [p.id, p]));

  // 1. Dynamic contact force vectors at exact world contact points
  for (let i = 0; i < (frame.contactForces?.length ?? 0); i++) {
    const cf = frame.contactForces![i];
    const mag = Math.hypot(...cf.resultantForceN);
    if (!Number.isFinite(mag) || mag <= 1e-3) continue;
    visuals.push({
      id: `destr_contact_${i}`,
      category: 'contact',
      origin: cf.pointM,
      force: cf.resultantForceN,
      magnitudeN: mag,
      label: `F_c = ${formatForceMagnitudeRu(mag)}`,
      colorHex: 0xf97316,
      tipAtOrigin: false,
      alwaysOnTop: true,
      radiusScale: 1,
      lengthScale: 1,
    });
  }

  // 2. Hub / bearing reaction force vectors
  for (let i = 0; i < (frame.hubReactions?.length ?? 0); i++) {
    const hr = frame.hubReactions![i];
    const mag = Math.hypot(...hr.reactionForceN);
    if (!Number.isFinite(mag) || mag <= 1e-3) continue;

    const part = partsById.get(hr.partId);
    const matchingJoint = joints.find(
      (j) =>
        j.id === hr.hubName ||
        j.partA === hr.partId ||
        j.partB === hr.partId
    );
    let origin: [number, number, number] = [0, 0, 0];
    if (matchingJoint) {
      origin = getWorldJointAnchorAndAxis(matchingJoint, partsById).origin;
    } else if (part) {
      origin = computePartWorldAabb(part, frame.partStates[part.id]).center;
    }

    visuals.push({
      id: `destr_hub_${i}`,
      category: 'reaction',
      origin,
      force: hr.reactionForceN,
      magnitudeN: mag,
      label: `R = ${formatForceMagnitudeRu(mag)}`,
      colorHex: 0x22d3ee,
      tipAtOrigin: false,
      alwaysOnTop: true,
      radiusScale: 0.9,
      lengthScale: 0.92,
    });
  }

  // 3. External applied face loads (e.g. impact_crush press load with force curve)
  if (cache.appliedLoads && cache.appliedLoads.length > 0) {
    let curveScale = 1;
    if (cache.forceCurve) {
      const amp = Number.isFinite(cache.forceCurve.amplitude)
        ? cache.forceCurve.amplitude
        : 1;
      if (cache.forceCurve.type === 'ramp' && cache.forceCurve.durationS > 1e-9) {
        curveScale =
          amp * Math.min(1, Math.max(0.1, frame.timeSec / cache.forceCurve.durationS));
      } else {
        curveScale = amp;
      }
    }

    cache.appliedLoads.forEach((load, idx) => {
      const part = partsById.get(load.partId);
      if (!part) return;
      const fx = load.force[0] * curveScale;
      const fy = load.force[1] * curveScale;
      const fz = load.force[2] * curveScale;
      const mag = Math.hypot(fx, fy, fz);
      if (!Number.isFinite(mag) || mag <= 1e-3) return;

      const bounds = computePartWorldAabb(part, frame.partStates[part.id]);
      const faceFrame = resolveFaceRegionFrame(bounds, load.face);
      const ux = fx / mag;
      const uy = fy / mag;
      const uz = fz / mag;
      const dotNormal =
        ux * faceFrame.outwardNormal[0] +
        uy * faceFrame.outwardNormal[1] +
        uz * faceFrame.outwardNormal[2];
      const tipAtOrigin = dotNormal < -0.15;

      visuals.push({
        id: `destr_load_${idx}`,
        category: 'applied_fea',
        origin: faceFrame.center,
        force: [fx, fy, fz],
        magnitudeN: mag,
        label: `F = ${formatForceMagnitudeRu(mag)}`,
        colorHex: 0xff3b30,
        tipAtOrigin,
        alwaysOnTop: false,
        radiusScale: 1,
        lengthScale: 1,
      });
    });
  }

  // 4. Driving motor torque couple on motorized gears/shafts when in gear clash / overload
  if (cache.config.scenarioMode !== 'impact_crush' && cache.config.impactTorqueNm > 0) {
    const activeNonFixed = parts.filter((p) => p.visible && !p.isFixed);
    const leftPart = activeNonFixed[0];
    if (leftPart && Math.abs(cache.config.motorRpmLeft) > 1e-3) {
      const bounds = computePartWorldAabb(leftPart, frame.partStates[leftPart.id]);
      const lever = Math.max(0.012, Math.min(bounds.size[0], bounds.size[1]) * 0.36);
      visuals.push(
        ...buildTorqueCoupleVectors({
          idPrefix: 'destr_drive_0',
          center: bounds.center,
          axis: [0, 0, 1],
          leverRadius: lever,
          torqueNm: cache.config.impactTorqueNm,
          signedDirection: cache.config.motorRpmLeft,
          colorHex: 0x10b981,
          label: `M = ${formatTorqueMagnitudeRu(cache.config.impactTorqueNm)}`,
        })
      );
    }
  }

  return visuals;
}

/**
 * Extracts motor actuation force/torque vectors and collision impulse vectors for kinematics/physics mode.
 */
export function buildKinematicsForceVisuals(params: {
  parts: readonly CadPart[];
  joints: readonly KinematicJoint[];
  livePhysicsSimulation?: LivePhysicsSimulation | null;
  livePhysicsTimeSec?: number;
  activeWorkbench: EngineeringWorkbench;
  isSimulatingPhysics?: boolean;
}): ForceVectorVisual[] {
  const {
    parts,
    joints,
    livePhysicsSimulation,
    livePhysicsTimeSec = 0,
    activeWorkbench,
    isSimulatingPhysics = false,
  } = params;

  const hasLivePhysics = Boolean(
    livePhysicsSimulation &&
      (Object.keys(livePhysicsSimulation.peak_joint_forces ?? {}).length > 0 ||
        (livePhysicsSimulation.collisions?.length ?? 0) > 0)
  );

  if (activeWorkbench !== 'simulation' && !isSimulatingPhysics && !hasLivePhysics) {
    return [];
  }

  const visuals: ForceVectorVisual[] = [];
  const partsById = new Map(parts.map((p) => [p.id, p]));

  for (const j of joints) {
    const { origin, axis } = getWorldJointAnchorAndAxis(j, partsById);
    const peakForceN = livePhysicsSimulation?.peak_joint_forces?.[j.id];
    const targetPart =
      (j.partB !== 'ground' && j.partB !== 'world' ? partsById.get(j.partB) : undefined) ||
      (j.partA !== 'ground' && j.partA !== 'world' ? partsById.get(j.partA) : undefined);
    const bounds = targetPart ? computePartWorldAabb(targetPart) : DEFAULT_PART_AABB;

    if (j.type === 'prismatic' && (j.motorEnabled || (peakForceN && peakForceN > 1e-3))) {
      const mag = peakForceN && peakForceN > 1e-3 ? peakForceN : Math.max(1, Math.abs(j.motorTorqueNm));
      const sign = (j.motorLinearSpeedMs ?? 0) < 0 ? -1 : 1;
      visuals.push({
        id: `kin_prism_${j.id}`,
        category: 'motor_drive',
        origin,
        force: [axis[0] * mag * sign, axis[1] * mag * sign, axis[2] * mag * sign],
        magnitudeN: mag,
        label: `F = ${formatForceMagnitudeRu(mag)}`,
        colorHex: 0x10b981,
        tipAtOrigin: false,
        alwaysOnTop: true,
        radiusScale: 0.95,
        lengthScale: 0.95,
      });
    } else if (
      (j.type === 'revolute' || j.type === 'gear') &&
      j.motorEnabled &&
      Math.abs(j.motorTorqueNm) > 1e-4
    ) {
      const lever = Math.max(0.012, Math.min(bounds.size[0], bounds.size[1], bounds.diag * 0.5) * 0.38);
      const label =
        peakForceN && peakForceN > 1e-3
          ? `M = ${formatTorqueMagnitudeRu(j.motorTorqueNm)} · ${formatForceMagnitudeRu(peakForceN)}`
          : `M = ${formatTorqueMagnitudeRu(j.motorTorqueNm)}`;
      visuals.push(
        ...buildTorqueCoupleVectors({
          idPrefix: `kin_rev_${j.id}`,
          center: origin,
          axis,
          leverRadius: lever,
          torqueNm: j.motorTorqueNm,
          signedDirection: j.motorSpeedRpm >= 0 ? 1 : -1,
          colorHex: 0x10b981,
          label,
        })
      );
    } else if (peakForceN && peakForceN > 1e-3) {
      visuals.push({
        id: `kin_react_${j.id}`,
        category: 'reaction',
        origin,
        force: [axis[0] * peakForceN, axis[1] * peakForceN, axis[2] * peakForceN],
        magnitudeN: peakForceN,
        label: `R = ${formatForceMagnitudeRu(peakForceN)}`,
        colorHex: 0x22d3ee,
        tipAtOrigin: false,
        alwaysOnTop: true,
        radiusScale: 0.85,
        lengthScale: 0.85,
      });
    }
  }

  // Collision impulse vectors active near current playback timestamp
  if (livePhysicsSimulation?.collisions?.length) {
    livePhysicsSimulation.collisions.forEach((col, idx) => {
      if (
        !col.contact_normal ||
        !col.max_impulse ||
        col.max_impulse <= 1e-6 ||
        Math.abs(col.time_s - livePhysicsTimeSec) > 0.12
      ) {
        return;
      }
      const pA = partsById.get(col.body_a);
      const pB = partsById.get(col.body_b);
      if (!pA && !pB) return;
      const cA = pA ? computePartWorldAabb(pA).center : computePartWorldAabb(pB!).center;
      const cB = pB ? computePartWorldAabb(pB).center : cA;
      const mid: [number, number, number] = [
        (cA[0] + cB[0]) * 0.5,
        (cA[1] + cB[1]) * 0.5,
        (cA[2] + cB[2]) * 0.5,
      ];
      const dt = Math.max(0.002, livePhysicsSimulation.step_size_s || 0.016);
      const approxForceN = col.max_impulse / dt;
      const n = col.contact_normal;
      visuals.push({
        id: `kin_col_${idx}`,
        category: 'contact',
        origin: mid,
        force: [n[0] * approxForceN, n[1] * approxForceN, n[2] * approxForceN],
        magnitudeN: approxForceN,
        label: `F_imp ≈ ${formatForceMagnitudeRu(approxForceN)}`,
        colorHex: 0xf97316,
        tipAtOrigin: false,
        alwaysOnTop: true,
        radiusScale: 1,
        lengthScale: 1,
      });
    });
  }

  return visuals;
}

/**
 * Computes normalized display arrow lengths (in scene meters) given scene diagonal and visual magnitudes.
 */
export function computeForceArrowLengths(
  visuals: readonly ForceVectorVisual[],
  sceneDiag: number
): number[] {
  if (visuals.length === 0) return [];
  const safeDiag = Number.isFinite(sceneDiag) && sceneDiag > 1e-5 ? sceneDiag : 0.1;
  const baseLen = Math.max(0.018, Math.min(0.42, safeDiag * 0.25));
  let maxMag = 0;
  for (const v of visuals) {
    if (Number.isFinite(v.magnitudeN) && v.magnitudeN > maxMag) {
      maxMag = v.magnitudeN;
    }
  }
  const denom = maxMag > 1e-9 ? maxMag : 1;
  return visuals.map((v) => {
    const ratio = Math.sqrt(Math.max(0, v.magnitudeN) / denom);
    const clampedRatio = 0.48 + 0.67 * Math.min(1, ratio);
    return baseLen * clampedRatio * (v.lengthScale || 1);
  });
}
