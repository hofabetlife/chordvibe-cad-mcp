import test from 'node:test';
import assert from 'node:assert/strict';
import {
  applyOrbitRotationFromAnchor,
  computeOrbitCameraBasis,
  computeOrbitEyePosition,
  computeOrbitPanDelta,
  computeOrbitPivotIndicatorState,
  createOrbitDragAnchor,
  OrbitCameraPose,
  resolveOrbitPivot,
  stepOrbitAngles,
  Vec3Tuple,
} from '../orbit_camera';

function dot(a: Vec3Tuple, b: Vec3Tuple): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

function len(v: Vec3Tuple): number {
  return Math.hypot(v[0], v[1], v[2]);
}

function dist(a: Vec3Tuple, b: Vec3Tuple): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

/**
 * Projects a world point into camera-local coordinates `(screenX, screenY, depth)`
 * where `+screenX` is right, `+screenY` is up, and `+depth` is forward along view ray.
 */
function projectIntoCameraSpace(
  point: Vec3Tuple,
  target: Vec3Tuple,
  radius: number,
  theta: number,
  phi: number
): [number, number, number] {
  const eye = computeOrbitEyePosition(target, radius, theta, phi);
  const { right, up, forward } = computeOrbitCameraBasis(theta, phi);
  const rel: Vec3Tuple = [
    point[0] - eye[0],
    point[1] - eye[1],
    point[2] - eye[2],
  ];
  return [dot(rel, right), dot(rel, up), dot(rel, forward)];
}

test('direct front view (theta=90deg) and 180deg-rotated back view (theta=270deg) both pan model in cursor direction', () => {
  const origin: Vec3Tuple = [0, 0, 0];
  const radius = 0.2;
  const dx = 40; // drag right
  const dy = 0;

  // Front view: eye on +Z looking toward origin
  const frontTheta = Math.PI / 2;
  const phi = Math.PI / 2;
  const frontDelta = computeOrbitPanDelta(frontTheta, phi, radius, dx, dy);
  assert.ok(frontDelta[0] < 0, 'front view drag-right moves target along -X');
  assert.ok(Math.abs(frontDelta[2]) < 1e-12);

  const frontBefore = projectIntoCameraSpace(origin, origin, radius, frontTheta, phi);
  const frontAfter = projectIntoCameraSpace(origin, frontDelta, radius, frontTheta, phi);
  assert.ok(
    frontAfter[0] > frontBefore[0],
    'front view drag-right moves object right on screen'
  );

  // Rotated 180 deg around Y axis: eye on -Z looking toward origin
  const backTheta = (3 * Math.PI) / 2;
  const backDelta = computeOrbitPanDelta(backTheta, phi, radius, dx, dy);
  assert.ok(
    backDelta[0] > 0,
    '180deg-rotated view drag-right must move target along +X (opposite of front view)'
  );
  assert.ok(Math.abs(backDelta[2]) < 1e-12);

  const backBefore = projectIntoCameraSpace(origin, origin, radius, backTheta, phi);
  const backAfter = projectIntoCameraSpace(origin, backDelta, radius, backTheta, phi);
  assert.ok(
    backAfter[0] > backBefore[0],
    '180deg-rotated view drag-right must still move object right on screen'
  );
  assert.ok(
    Math.abs((backAfter[0] - backBefore[0]) - (frontAfter[0] - frontBefore[0])) < 1e-12,
    'screen-space horizontal displacement magnitude must match across 180deg rotation'
  );
});

test('90deg side view (theta=0) pans horizontally along Z with zero depth drift', () => {
  const origin: Vec3Tuple = [0, 0, 0];
  const radius = 0.25;
  const theta = 0; // eye on +X looking toward origin
  const phi = Math.PI / 2;

  const delta = computeOrbitPanDelta(theta, phi, radius, 50, 0);
  assert.ok(Math.abs(delta[0]) < 1e-12, 'horizontal pan at theta=0 must not shift depth X');
  assert.ok(delta[2] > 0, 'drag-right from +X moves target along +Z so object moves to -Z (screen right)');

  const before = projectIntoCameraSpace(origin, origin, radius, theta, phi);
  const after = projectIntoCameraSpace(origin, delta, radius, theta, phi);
  assert.ok(after[0] > before[0], 'object moves right on screen');
  assert.ok(Math.abs(after[2] - before[2]) < 1e-12, 'camera depth remains unchanged');
});

test('panning matches cursor direction across all azimuth and elevation angles with orthonormal basis', () => {
  const origin: Vec3Tuple = [0.01, -0.02, 0.03];
  const initialTarget: Vec3Tuple = [0.01, -0.02, 0.03];
  const radius = 0.18;

  const phis = [
    -Math.PI,
    -Math.PI / 2,
    -0.15,
    0,
    0.15,
    Math.PI / 6,
    Math.PI / 3,
    Math.PI / 2,
    (2 * Math.PI) / 3,
    Math.PI - 0.15,
    Math.PI,
    Math.PI + 0.4,
    (3 * Math.PI) / 2,
  ];
  for (const phi of phis) {
    for (let deg = 0; deg < 360; deg += 15) {
      const theta = (deg * Math.PI) / 180;
      const basis = computeOrbitCameraBasis(theta, phi);

      // Strict orthonormal basis
      assert.ok(Math.abs(len(basis.right) - 1) < 1e-12);
      assert.ok(Math.abs(len(basis.up) - 1) < 1e-12);
      assert.ok(Math.abs(len(basis.forward) - 1) < 1e-12);
      assert.ok(Math.abs(dot(basis.right, basis.up)) < 1e-12);
      assert.ok(Math.abs(dot(basis.right, basis.forward)) < 1e-12);
      assert.ok(Math.abs(dot(basis.up, basis.forward)) < 1e-12);

      // Drag right (+30px) and down (+20px)
      const delta = computeOrbitPanDelta(theta, phi, radius, 30, 20);
      assert.ok(
        Math.abs(dot(delta, basis.forward)) < 1e-12,
        `pan delta must stay strictly in the view plane at theta=${deg}, phi=${phi}`
      );

      const newTarget: Vec3Tuple = [
        initialTarget[0] + delta[0],
        initialTarget[1] + delta[1],
        initialTarget[2] + delta[2],
      ];
      const before = projectIntoCameraSpace(origin, initialTarget, radius, theta, phi);
      const after = projectIntoCameraSpace(origin, newTarget, radius, theta, phi);

      const expectedDx = 30 * radius * 0.0015;
      const expectedDy = -20 * radius * 0.0015; // dy > 0 moves object down (-screenY)
      assert.ok(Math.abs((after[0] - before[0]) - expectedDx) < 1e-12);
      assert.ok(Math.abs((after[1] - before[1]) - expectedDy) < 1e-12);
      assert.ok(Math.abs(after[2] - before[2]) < 1e-12);
    }
  }
});

test('resolveOrbitPivot selects center-ray object hit point or falls back to world origin (0,0,0)', () => {
  const hit = resolveOrbitPivot([0.045, 0.012, -0.03]);
  assert.equal(hit.source, 'object');
  assert.deepEqual(hit.pivot, [0.045, 0.012, -0.03]);

  const miss = resolveOrbitPivot(null);
  assert.equal(miss.source, 'origin');
  assert.deepEqual(miss.pivot, [0, 0, 0]);

  const bad = resolveOrbitPivot([NaN, 0, 0]);
  assert.equal(bad.source, 'origin');
  assert.deepEqual(bad.pivot, [0, 0, 0]);
});

test('orbiting when center ray hits an object pivots around the exact hit point with zero jump', () => {
  const startPose: OrbitCameraPose = {
    target: [0.05, 0.01, -0.02],
    radius: 0.25,
    theta: Math.PI / 4,
    phi: Math.PI / 3,
  };
  const eyeBefore = computeOrbitEyePosition(
    startPose.target,
    startPose.radius,
    startPose.theta,
    startPose.phi
  );
  const { forward } = computeOrbitCameraBasis(startPose.theta, startPose.phi);

  // Simulate an object surface hit along the center camera ray at distance 0.14m from eye
  const hitDist = 0.14;
  const hitPoint: Vec3Tuple = [
    eyeBefore[0] + forward[0] * hitDist,
    eyeBefore[1] + forward[1] * hitDist,
    eyeBefore[2] + forward[2] * hitDist,
  ];

  const { anchor, pose: anchoredPose } = createOrbitDragAnchor(startPose, hitPoint, {
    reanchorOnHit: true,
  });

  assert.equal(anchor.source, 'object');
  assert.ok(dist(anchor.pivot, hitPoint) < 1e-12);
  assert.ok(dist(anchoredPose.target, hitPoint) < 1e-12, 'target re-anchors onto hitPoint');
  assert.ok(Math.abs(anchoredPose.radius - hitDist) < 1e-12, 'radius matches eye-to-hit distance');

  // Zero camera eye jump on mousedown/anchor
  const eyeAnchored = computeOrbitEyePosition(
    anchoredPose.target,
    anchoredPose.radius,
    anchoredPose.theta,
    anchoredPose.phi
  );
  assert.ok(dist(eyeAnchored, eyeBefore) < 1e-12, 'eye position must not jump when locking hit pivot');

  // Rotate across several azimuth/elevation steps
  const steps: [number, number][] = [
    [startPose.theta + 0.6, startPose.phi - 0.2],
    [startPose.theta + Math.PI, startPose.phi + 0.35],
    [startPose.theta - 1.2, 0.15],
  ];
  for (const [nextTheta, nextPhi] of steps) {
    const rotated = applyOrbitRotationFromAnchor(anchor, nextTheta, nextPhi);
    assert.ok(dist(rotated.target, hitPoint) < 1e-12, 'orbit target stays at hitPoint');

    const eyeAfter = computeOrbitEyePosition(
      rotated.target,
      rotated.radius,
      rotated.theta,
      rotated.phi
    );
    assert.ok(
      Math.abs(dist(eyeAfter, hitPoint) - hitDist) < 1e-12,
      'eye stays at exact hitDist sphere around hitPoint'
    );

    // Hit point remains dead-center (screenX = 0, screenY = 0, depth = hitDist)
    const camSpace = projectIntoCameraSpace(
      hitPoint,
      rotated.target,
      rotated.radius,
      rotated.theta,
      rotated.phi
    );
    assert.ok(Math.abs(camSpace[0]) < 1e-12);
    assert.ok(Math.abs(camSpace[1]) < 1e-12);
    assert.ok(Math.abs(camSpace[2] - hitDist) < 1e-12);
  }
});

test('orthographic hit orbit keeps frustum radius unchanged while still orbiting exact hit point', () => {
  const startPose: OrbitCameraPose = {
    target: [0.02, 0.0, 0.01],
    radius: 0.3,
    theta: 0.5,
    phi: 1.1,
  };
  const eyeBefore = computeOrbitEyePosition(
    startPose.target,
    startPose.radius,
    startPose.theta,
    startPose.phi
  );
  const { forward } = computeOrbitCameraBasis(startPose.theta, startPose.phi);
  const hitDist = 0.12;
  const hitPoint: Vec3Tuple = [
    eyeBefore[0] + forward[0] * hitDist,
    eyeBefore[1] + forward[1] * hitDist,
    eyeBefore[2] + forward[2] * hitDist,
  ];

  const { anchor, pose: anchoredPose } = createOrbitDragAnchor(startPose, hitPoint, {
    reanchorOnHit: false,
  });

  assert.equal(anchoredPose.radius, startPose.radius, 'ortho frustum radius must not jump');
  const rotated = applyOrbitRotationFromAnchor(anchor, startPose.theta + 1.1, startPose.phi - 0.25);
  assert.equal(rotated.radius, startPose.radius);

  const eyeAfter = computeOrbitEyePosition(
    rotated.target,
    rotated.radius,
    rotated.theta,
    rotated.phi
  );
  assert.ok(Math.abs(dist(eyeAfter, hitPoint) - hitDist) < 1e-12);

  const camSpace = projectIntoCameraSpace(
    hitPoint,
    rotated.target,
    rotated.radius,
    rotated.theta,
    rotated.phi
  );
  assert.ok(Math.abs(camSpace[0]) < 1e-12);
  assert.ok(Math.abs(camSpace[1]) < 1e-12);
  assert.ok(Math.abs(camSpace[2] - hitDist) < 1e-12);
});

test('orbiting when center ray misses all objects pivots around world origin (0,0,0) with zero jump', () => {
  const worldOrigin: Vec3Tuple = [0, 0, 0];
  // Camera was panned far away from world origin so center ray misses any object at origin
  const startPose: OrbitCameraPose = {
    target: [0.18, -0.06, 0.09],
    radius: 0.22,
    theta: Math.PI / 6,
    phi: Math.PI / 3,
  };
  const eyeBefore = computeOrbitEyePosition(
    startPose.target,
    startPose.radius,
    startPose.theta,
    startPose.phi
  );
  const eyeDistToOriginBefore = dist(eyeBefore, worldOrigin);
  const originCamSpaceBefore = projectIntoCameraSpace(
    worldOrigin,
    startPose.target,
    startPose.radius,
    startPose.theta,
    startPose.phi
  );

  const { anchor, pose: anchoredPose } = createOrbitDragAnchor(startPose, null);
  assert.equal(anchor.source, 'origin');
  assert.deepEqual(anchor.pivot, worldOrigin);

  // Zero jump at drag start
  const poseAtStart = applyOrbitRotationFromAnchor(
    anchor,
    startPose.theta,
    startPose.phi
  );
  assert.ok(dist(poseAtStart.target, startPose.target) < 1e-12);
  const eyeAtStart = computeOrbitEyePosition(
    anchoredPose.target,
    anchoredPose.radius,
    anchoredPose.theta,
    anchoredPose.phi
  );
  assert.ok(dist(eyeAtStart, eyeBefore) < 1e-12);

  // Orbit across multiple angles including 180deg and over-the-pole vertical angles
  const testAngles: [number, number][] = [
    [startPose.theta + 0.75, startPose.phi],
    [startPose.theta + Math.PI, startPose.phi],
    [startPose.theta + 1.8, startPose.phi - 0.45],
    [startPose.theta - 2.1, startPose.phi + 0.5],
    [startPose.theta + 0.3, -0.5],
    [startPose.theta + 0.3, Math.PI + 0.5],
    [startPose.theta + 2 * Math.PI, startPose.phi], // full 360deg returns to start
  ];

  for (const [nextTheta, nextPhi] of testAngles) {
    const rotated = applyOrbitRotationFromAnchor(anchor, nextTheta, nextPhi);
    const eyeAfter = computeOrbitEyePosition(
      rotated.target,
      rotated.radius,
      rotated.theta,
      rotated.phi
    );

    // Distance from camera eye to world origin (0,0,0) is strictly preserved
    assert.ok(
      Math.abs(dist(eyeAfter, worldOrigin) - eyeDistToOriginBefore) < 1e-12,
      'eye must orbit on a sphere centered at world origin (0,0,0)'
    );

    // World origin (0,0,0) remains pinned at its exact camera-space coordinates
    const originCamSpaceAfter = projectIntoCameraSpace(
      worldOrigin,
      rotated.target,
      rotated.radius,
      rotated.theta,
      rotated.phi
    );
    assert.ok(Math.abs(originCamSpaceAfter[0] - originCamSpaceBefore[0]) < 1e-12);
    assert.ok(Math.abs(originCamSpaceAfter[1] - originCamSpaceBefore[1]) < 1e-12);
    assert.ok(Math.abs(originCamSpaceAfter[2] - originCamSpaceBefore[2]) < 1e-12);
  }

  // Verify 180-degree yaw mirrors eye X/Z around the world Y axis through (0,0,0)
  const rotated180 = applyOrbitRotationFromAnchor(
    anchor,
    startPose.theta + Math.PI,
    startPose.phi
  );
  const eye180 = computeOrbitEyePosition(
    rotated180.target,
    rotated180.radius,
    rotated180.theta,
    rotated180.phi
  );
  assert.ok(Math.abs(eye180[0] + eyeBefore[0]) < 1e-12, '180deg yaw negates eye.x around world origin');
  assert.ok(Math.abs(eye180[1] - eyeBefore[1]) < 1e-12, 'pure yaw preserves eye.y');
  assert.ok(Math.abs(eye180[2] + eyeBefore[2]) < 1e-12, '180deg yaw negates eye.z around world origin');

  // Verify full 360-degree yaw returns exactly to start pose
  const rotated360 = applyOrbitRotationFromAnchor(
    anchor,
    startPose.theta + 2 * Math.PI,
    startPose.phi
  );
  const eye360 = computeOrbitEyePosition(
    rotated360.target,
    rotated360.radius,
    rotated360.theta,
    rotated360.phi
  );
  assert.ok(dist(eye360, eyeBefore) < 1e-12);
  assert.ok(dist(rotated360.target, startPose.target) < 1e-12);
});

test('orbit pivot indicator is visible only while actively orbiting an object surface hit point', () => {
  assert.deepEqual(
    computeOrbitPivotIndicatorState(false, 'object', 'single'),
    { visible: false, xPct: 50, yPct: 50 }
  );
  assert.deepEqual(
    computeOrbitPivotIndicatorState(true, 'origin', 'single'),
    { visible: false, xPct: 50, yPct: 50 }
  );
  assert.deepEqual(
    computeOrbitPivotIndicatorState(true, 'idle', 'single'),
    { visible: false, xPct: 50, yPct: 50 }
  );
  assert.deepEqual(
    computeOrbitPivotIndicatorState(true, 'object', 'single'),
    { visible: true, xPct: 50, yPct: 50 }
  );
  assert.deepEqual(
    computeOrbitPivotIndicatorState(true, 'object', 'quad'),
    { visible: true, xPct: 25, yPct: 25 }
  );
});

test('vertical orbit is unconstrained past poles without basis flip and preserves drag direction', () => {
  const startPose: OrbitCameraPose = {
    target: [0, 0, 0],
    radius: 0.25,
    theta: Math.PI / 2,
    phi: Math.PI / 2,
  };
  const { anchor } = createOrbitDragAnchor(startPose, null);

  // Drag continuously past top pole (phi < 0) and past bottom pole (phi > Math.PI)
  let theta = startPose.theta;
  let phi = startPose.phi;
  for (let i = 0; i < 400; i++) {
    const next = stepOrbitAngles(theta, phi, 0, 4); // drag down -> phi decreases below 0 and -2*PI
    theta = next.theta;
    phi = next.phi;
  }
  assert.ok(phi < -Math.PI, 'phi should freely pass below -PI without clamping');

  const rotatedOver = applyOrbitRotationFromAnchor(anchor, theta, phi);
  assert.equal(rotatedOver.phi, phi);

  // Verify continuous camera basis across phi = 0 and phi = Math.PI (no 180-deg right-axis flip)
  const basisAbove = computeOrbitCameraBasis(Math.PI / 4, 0.01);
  const basisBelow = computeOrbitCameraBasis(Math.PI / 4, -0.01);
  assert.ok(dot(basisAbove.right, basisBelow.right) > 0.9999);
  assert.ok(dot(basisAbove.up, basisBelow.up) > 0.999);

  // Upside-down horizontal drag (sin(phi) < 0) still rotates model rightward on dx > 0
  const upsideDownPhi = -Math.PI / 2;
  const upsideDownTheta = Math.PI / 2;
  const nextUpsideDown = stepOrbitAngles(upsideDownTheta, upsideDownPhi, 25, 0);
  const pointFront: Vec3Tuple = [0, 0, -0.05];
  const before = projectIntoCameraSpace(pointFront, [0, 0, 0], 0.25, upsideDownTheta, upsideDownPhi);
  const after = projectIntoCameraSpace(pointFront, [0, 0, 0], 0.25, nextUpsideDown.theta, nextUpsideDown.phi);
  assert.ok(after[0] > before[0], 'dragging right while upside down must move front point right on screen');
});
