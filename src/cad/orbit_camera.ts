export type Vec3Tuple = [number, number, number];

export interface OrbitCameraBasis {
  /** Unit vector pointing right on screen (+X in camera space). */
  right: Vec3Tuple;
  /** Unit vector pointing up on screen (+Y in camera space). */
  up: Vec3Tuple;
  /** Unit vector pointing from camera eye toward target (-Z in camera space). */
  forward: Vec3Tuple;
}

/**
 * Computes the world-space eye position of the spherical orbit camera
 * matching `CadViewport3D` (`theta` azimuth around Y, `phi` polar angle from +Y).
 */
export function computeOrbitEyePosition(
  target: Vec3Tuple,
  radius: number,
  theta: number,
  phi: number
): Vec3Tuple {
  const sinPhi = Math.sin(phi);
  const cosPhi = Math.cos(phi);
  return [
    target[0] + radius * sinPhi * Math.cos(theta),
    target[1] + radius * cosPhi,
    target[2] + radius * sinPhi * Math.sin(theta),
  ];
}

/**
 * Computes the camera-local orthonormal basis (`right`, `up`, `forward`) in world
 * coordinates for a right-handed `lookAt(eye, target, [0, 1, 0])` orbit camera.
 */
export function computeOrbitCameraBasis(
  theta: number,
  phi: number
): OrbitCameraBasis {
  const sinPhi = Math.sin(phi);
  const cosPhi = Math.cos(phi);
  const sinTheta = Math.sin(theta);
  const cosTheta = Math.cos(theta);

  // Outward unit radial vector zAxis = normalize(eye - target)
  const zx = sinPhi * cosTheta;
  const zy = cosPhi;
  const zz = sinPhi * sinTheta;

  // Continuous horizontal right axis: xAxis = (sin(theta), 0, -cos(theta)).
  // Keeping right independent of sign(sin(phi)) prevents a 180-degree roll flip
  // when orbiting vertically past the poles (phi = 0 or phi = pi).
  const rx = sinTheta;
  const ry = 0;
  const rz = -cosTheta;

  // yAxis = zAxis × xAxis = (-cos(phi)*cos(theta), sin(phi), -cos(phi)*sin(theta))
  const ux = zy * rz - zz * ry;
  const uy = zz * rx - zx * rz;
  const uz = zx * ry - zy * rx;

  return {
    right: [rx, ry, rz],
    up: [ux, uy, uz],
    forward: [-zx, -zy, -zz],
  };
}

/**
 * Computes the world-space target translation delta for screen-space camera panning.
 *
 * Dragging the pointer right (`dx > 0`) moves the target along `-right` so the
 * model tracks rightward with the cursor. Dragging down (`dy > 0`) moves the
 * target along `+up` so the model tracks downward with the cursor.
 */
export function computeOrbitPanDelta(
  theta: number,
  phi: number,
  radius: number,
  dx: number,
  dy: number,
  sensitivity = 0.0015
): Vec3Tuple {
  const { right, up } = computeOrbitCameraBasis(theta, phi);
  const panSpeed = radius * sensitivity;
  const rightScale = -dx * panSpeed;
  const upScale = dy * panSpeed;

  return [
    right[0] * rightScale + up[0] * upScale,
    right[1] * rightScale + up[1] * upScale,
    right[2] * rightScale + up[2] * upScale,
  ];
}

export type OrbitPivotSource = 'object' | 'origin';

export interface OrbitCameraPose {
  target: Vec3Tuple;
  radius: number;
  theta: number;
  phi: number;
}

export interface ResolvedOrbitPivot {
  pivot: Vec3Tuple;
  source: OrbitPivotSource;
}

export interface OrbitDragAnchor {
  pivot: Vec3Tuple;
  source: OrbitPivotSource;
  startTheta: number;
  startPhi: number;
  radius: number;
  /** Offset `(target - pivot)` expressed in the camera's `(right, up, zAxis)` basis. */
  localTargetOffset: Vec3Tuple;
}

export interface CreateOrbitDragAnchorOptions {
  /**
   * When true and the center ray hits an object within `[minRadius, maxRadius]`,
   * re-anchors `pose.target` to the hit point and `pose.radius` to `|eye - hitPoint|`
   * with zero camera movement so subsequent wheel zoom and pan speed match the hit depth.
   * Set to false for orthographic projection where `radius` controls frustum zoom.
   */
  reanchorOnHit?: boolean;
  minRadius?: number;
  maxRadius?: number;
}

export const WORLD_ORIGIN: Vec3Tuple = [0, 0, 0];

function dot3(a: Vec3Tuple, b: Vec3Tuple): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

function isFiniteVec3(v: Vec3Tuple | null | undefined): v is Vec3Tuple {
  return (
    Array.isArray(v) &&
    v.length === 3 &&
    Number.isFinite(v[0]) &&
    Number.isFinite(v[1]) &&
    Number.isFinite(v[2])
  );
}

/**
 * Resolves the orbit rotation pivot:
 * - If a ray cast from the center of the camera hits an object in the scene,
 *   that hit point becomes the center of the rotation axis (`source: 'object'`).
 * - Otherwise, the world coordinate origin `(0, 0, 0)` is used (`source: 'origin'`).
 */
export function resolveOrbitPivot(
  centerRayHitPoint: Vec3Tuple | null
): ResolvedOrbitPivot {
  if (isFiniteVec3(centerRayHitPoint)) {
    return {
      pivot: [centerRayHitPoint[0], centerRayHitPoint[1], centerRayHitPoint[2]],
      source: 'object',
    };
  }
  return {
    pivot: [WORLD_ORIGIN[0], WORLD_ORIGIN[1], WORLD_ORIGIN[2]],
    source: 'origin',
  };
}

/**
 * Locks an orbit drag anchor around the resolved pivot without causing any visual
 * camera jump at drag start.
 */
export function createOrbitDragAnchor(
  pose: OrbitCameraPose,
  centerRayHitPoint: Vec3Tuple | null,
  options?: CreateOrbitDragAnchorOptions
): { anchor: OrbitDragAnchor; pose: OrbitCameraPose } {
  const { pivot, source } = resolveOrbitPivot(centerRayHitPoint);
  const reanchorOnHit = options?.reanchorOnHit ?? true;
  const minRadius = options?.minRadius ?? 0.015;
  const maxRadius = options?.maxRadius ?? 8.0;

  const eye = computeOrbitEyePosition(
    pose.target,
    pose.radius,
    pose.theta,
    pose.phi
  );
  const { right, up, forward } = computeOrbitCameraBasis(pose.theta, pose.phi);
  const zAxis: Vec3Tuple = [-forward[0], -forward[1], -forward[2]];

  let effectiveTarget: Vec3Tuple = [
    pose.target[0],
    pose.target[1],
    pose.target[2],
  ];
  let effectiveRadius = pose.radius;

  if (source === 'object' && reanchorOnHit) {
    const eyeToPivot: Vec3Tuple = [
      pivot[0] - eye[0],
      pivot[1] - eye[1],
      pivot[2] - eye[2],
    ];
    const forwardDist = dot3(eyeToPivot, forward);
    const totalDist = Math.hypot(eyeToPivot[0], eyeToPivot[1], eyeToPivot[2]);
    const perpDist = Math.hypot(
      dot3(eyeToPivot, right),
      dot3(eyeToPivot, up)
    );

    // Re-anchor directly onto the center-ray hit point only when it lies on the
    // view axis in front of the eye and within the valid zoom radius range.
    if (
      forwardDist > 0 &&
      totalDist >= minRadius &&
      totalDist <= maxRadius &&
      perpDist <= 1e-4 * Math.max(1, totalDist)
    ) {
      effectiveTarget = [pivot[0], pivot[1], pivot[2]];
      effectiveRadius = totalDist;
    }
  }

  const rel: Vec3Tuple = [
    effectiveTarget[0] - pivot[0],
    effectiveTarget[1] - pivot[1],
    effectiveTarget[2] - pivot[2],
  ];

  const localTargetOffset: Vec3Tuple = [
    dot3(rel, right),
    dot3(rel, up),
    dot3(rel, zAxis),
  ];

  return {
    anchor: {
      pivot,
      source,
      startTheta: pose.theta,
      startPhi: pose.phi,
      radius: effectiveRadius,
      localTargetOffset,
    },
    pose: {
      target: effectiveTarget,
      radius: effectiveRadius,
      theta: pose.theta,
      phi: pose.phi,
    },
  };
}

/**
 * Advances spherical orbit angles `(theta, phi)` from screen-space drag deltas.
 * Vertical orbit (`phi`) is unconstrained so the model can rotate 360°+ vertically,
 * and horizontal drag reverses yaw sign while upside down (`sin(phi) < 0`) so
 * dragging right continues to rotate the model rightward on screen.
 */
export function stepOrbitAngles(
  theta: number,
  phi: number,
  dx: number,
  dy: number,
  sensitivity = 0.008
): { theta: number; phi: number } {
  const yawSign = Math.sin(phi) < 0 ? -1 : 1;
  return {
    theta: theta + yawSign * dx * sensitivity,
    phi: phi - dy * sensitivity,
  };
}

/**
 * Rotates the camera rig rigidly around `anchor.pivot` to `(nextTheta, nextPhi)`.
 * Preserves the exact Euclidean distance from `eye` to `anchor.pivot` and keeps
 * `anchor.pivot` pinned at its exact camera-space (screen) coordinates with zero
 * cumulative floating-point drift.
 */
export function applyOrbitRotationFromAnchor(
  anchor: OrbitDragAnchor,
  nextTheta: number,
  nextPhi: number,
  minPhi = -Infinity,
  maxPhi = Infinity
): OrbitCameraPose {
  const phi = Math.max(minPhi, Math.min(maxPhi, nextPhi));
  const { right, up, forward } = computeOrbitCameraBasis(nextTheta, phi);
  const zAxis: Vec3Tuple = [-forward[0], -forward[1], -forward[2]];
  const [lr, lu, lz] = anchor.localTargetOffset;

  const target: Vec3Tuple = [
    anchor.pivot[0] + lr * right[0] + lu * up[0] + lz * zAxis[0],
    anchor.pivot[1] + lr * right[1] + lu * up[1] + lz * zAxis[1],
    anchor.pivot[2] + lr * right[2] + lu * up[2] + lz * zAxis[2],
  ];

  return {
    target,
    radius: anchor.radius,
    theta: nextTheta,
    phi,
  };
}

export interface OrbitPivotIndicatorState {
  visible: boolean;
  /** Horizontal position (%) inside the viewport container. */
  xPct: number;
  /** Vertical position (%) inside the viewport container. */
  yPct: number;
}

/**
 * Determines whether the subtle orbit-pivot crosshair should be shown and where
 * it sits in the viewport container. Shown exclusively while actively orbiting
 * around a surface hit point on a 3D object (never for world-origin fallback or at rest).
 */
export function computeOrbitPivotIndicatorState(
  isOrbiting: boolean,
  pivotSource: OrbitPivotSource | 'idle',
  viewportLayout: 'single' | 'quad'
): OrbitPivotIndicatorState {
  return {
    visible: isOrbiting && pivotSource === 'object',
    xPct: viewportLayout === 'quad' ? 25 : 50,
    yPct: viewportLayout === 'quad' ? 25 : 50,
  };
}
