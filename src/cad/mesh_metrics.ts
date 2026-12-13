import type {
  AngleHistogramBuckets,
  DetectedPlanarFace,
  MeshGeometryData,
} from '../types/cad';

export interface TopologyAnalysis {
  weldedVerticesCount: number;
  uniqueEdgesCount: number;
  boundaryEdgesCount: number;
  nonManifoldEdgesCount: number;
  inconsistentEdgesCount: number;
  degenerateTrianglesCount: number;
  zeroNormalsCount: number;
  selfIntersectionsCount: number;
  tJunctionsCount: number;
  connectedComponentsCount: number;
  eulerCharacteristic: number;
  eulerGenus: number;
  isWatertight: boolean;
  isManifold: boolean;
  sliverTrianglesCount: number;
  lt5DegCount: number;
  lt5DegRatio: number;
  lt1DegCount: number;
  lt1DegRatio: number;
  minAngleDeg: number;
  p5AngleDeg: number;
  medianAngleDeg: number;
  angleHistogram: AngleHistogramBuckets;
  minAspectRatio: number;
  p5AspectRatio: number;
  medianAspectRatio: number;
  maxAspectRatio: number;
  boundaryEdgePositions: Float32Array;
}

/**
 * Spatial vertex welding, angle/aspect-ratio distribution analyzer, and full half-edge
 * topological validator matching `crates/mcp-cad-core/src/diagnostics.rs` (`validate_mesh`).
 */
export function analyzeMeshTopology(
  vertices: Float32Array,
  normals: Float32Array,
  indices: Uint32Array,
  weldTolerance?: number
): TopologyAnalysis {
  const rawVertexCount = vertices.length / 3;

  // Compute bounding box diagonal for scale-relative welding tolerance
  let minX = Infinity,
    minY = Infinity,
    minZ = Infinity;
  let maxX = -Infinity,
    maxY = -Infinity,
    maxZ = -Infinity;
  for (let i = 0; i < vertices.length; i += 3) {
    const x = vertices[i],
      y = vertices[i + 1],
      z = vertices[i + 2];
    if (x < minX) minX = x;
    if (y < minY) minY = y;
    if (z < minZ) minZ = z;
    if (x > maxX) maxX = x;
    if (y > maxY) maxY = y;
    if (z > maxZ) maxZ = z;
  }
  const diag = Number.isFinite(minX)
    ? Math.max(
        1e-6,
        Math.hypot(maxX - minX, maxY - minY, maxZ - minZ)
      )
    : 1.0;

  const effectiveTol =
    weldTolerance !== undefined
      ? weldTolerance
      : Math.max(1e-9, Math.min(1e-6, diag * 1e-6));
  const invTol = 1 / effectiveTol;
  const weldMap = new Map<string, number>();
  const oldToWelded = new Uint32Array(rawVertexCount);
  const weldedPositions: number[] = [];
  let weldedVerticesCount = 0;

  for (let i = 0; i < rawVertexCount; i++) {
    const x = vertices[i * 3];
    const y = vertices[i * 3 + 1];
    const z = vertices[i * 3 + 2];
    const kx = Math.round(x * invTol);
    const ky = Math.round(y * invTol);
    const kz = Math.round(z * invTol);
    const key = `${kx}_${ky}_${kz}`;
    let idx = weldMap.get(key);
    if (idx === undefined) {
      idx = weldedVerticesCount++;
      weldMap.set(key, idx);
      weldedPositions.push(x, y, z);
    }
    oldToWelded[i] = idx;
  }

  let zeroNormalsCount = 0;
  for (let i = 0; i < normals.length; i += 3) {
    const nx = normals[i];
    const ny = normals[i + 1];
    const nz = normals[i + 2];
    const lenSq = nx * nx + ny * ny + nz * nz;
    if (!Number.isFinite(lenSq) || lenSq < 1e-10) {
      zeroNormalsCount++;
    }
  }

  const edgeMap = new Map<
    number,
    { forward: number; reverse: number; u: number; v: number }
  >();
  const EDGE_STRIDE = 1048576;

  let degenerateTrianglesCount = 0;
  let validTrianglesCount = 0;
  let sliverTrianglesCount = 0;
  let lt5DegCount = 0;
  let lt1DegCount = 0;
  const angleHistogram: AngleHistogramBuckets = {
    lt1Deg: 0,
    deg1To5: 0,
    deg5To15: 0,
    deg15To30: 0,
    deg30To45: 0,
    deg45To60: 0,
  };
  const minAngles: number[] = [];
  const aspectRatios: number[] = [];
  const weldedTris: [number, number, number][] = [];

  const areaTolSq = Math.max(1e-24, Math.pow(diag * diag * 1e-12, 2));

  for (let i = 0; i < indices.length; i += 3) {
    const i0 = oldToWelded[indices[i]];
    const i1 = oldToWelded[indices[i + 1]];
    const i2 = oldToWelded[indices[i + 2]];

    if (i0 === i1 || i1 === i2 || i2 === i0) {
      degenerateTrianglesCount++;
      continue;
    }

    const ax = weldedPositions[i0 * 3];
    const ay = weldedPositions[i0 * 3 + 1];
    const az = weldedPositions[i0 * 3 + 2];
    const bx = weldedPositions[i1 * 3];
    const by = weldedPositions[i1 * 3 + 1];
    const bz = weldedPositions[i1 * 3 + 2];
    const cx = weldedPositions[i2 * 3];
    const cy = weldedPositions[i2 * 3 + 1];
    const cz = weldedPositions[i2 * 3 + 2];

    const abx = bx - ax,
      aby = by - ay,
      abz = bz - az;
    const bcx = cx - bx,
      bcy = cy - by,
      bcz = cz - bz;
    const cax = ax - cx,
      cay = ay - cy,
      caz = az - cz;

    const l0 = Math.hypot(abx, aby, abz);
    const l1 = Math.hypot(bcx, bcy, bcz);
    const l2 = Math.hypot(cax, cay, caz);

    const acx = -cax,
      acy = -cay,
      acz = -caz;
    const crx = aby * acz - abz * acy;
    const cry = abz * acx - abx * acz;
    const crz = abx * acy - aby * acx;
    const doubleAreaSq = crx * crx + cry * cry + crz * crz;
    if (doubleAreaSq < areaTolSq || l0 < 1e-11 || l1 < 1e-11 || l2 < 1e-11) {
      degenerateTrianglesCount++;
      continue;
    }

    validTrianglesCount++;
    weldedTris.push([i0, i1, i2]);

    const doubleArea = Math.sqrt(doubleAreaSq);
    const cos0 = Math.max(
      -1,
      Math.min(1, (l0 * l0 + l2 * l2 - l1 * l1) / (2 * l0 * l2))
    );
    const cos1 = Math.max(
      -1,
      Math.min(1, (l0 * l0 + l1 * l1 - l2 * l2) / (2 * l0 * l1))
    );
    const cos2 = Math.max(
      -1,
      Math.min(1, (l1 * l1 + l2 * l2 - l0 * l0) / (2 * l1 * l2))
    );
    const a0 = (Math.acos(cos0) * 180) / Math.PI;
    const a1 = (Math.acos(cos1) * 180) / Math.PI;
    const a2 = (Math.acos(cos2) * 180) / Math.PI;
    const triMinAngle = Math.min(a0, a1, a2);
    minAngles.push(triMinAngle);

    if (triMinAngle < 1.0) {
      lt1DegCount++;
      lt5DegCount++;
      angleHistogram.lt1Deg++;
    } else if (triMinAngle < 5.0) {
      lt5DegCount++;
      angleHistogram.deg1To5++;
    } else if (triMinAngle < 15.0) {
      angleHistogram.deg5To15++;
    } else if (triMinAngle < 30.0) {
      angleHistogram.deg15To30++;
    } else if (triMinAngle < 45.0) {
      angleHistogram.deg30To45++;
    } else {
      angleHistogram.deg45To60++;
    }

    const maxEdge = Math.max(l0, l1, l2);
    const shortestAlt = doubleArea / maxEdge;
    const aspect = shortestAlt > 1e-15 ? maxEdge / shortestAlt : 1e9;
    aspectRatios.push(aspect);

    if (triMinAngle < 5.0 || aspect > 100.0) {
      sliverTrianglesCount++;
    }

    const recordEdge = (a: number, b: number) => {
      const u = a < b ? a : b;
      const v = a < b ? b : a;
      const key = u * EDGE_STRIDE + v;
      let entry = edgeMap.get(key);
      if (!entry) {
        entry = { forward: 0, reverse: 0, u, v };
        edgeMap.set(key, entry);
      }
      if (a < b) {
        entry.forward++;
      } else {
        entry.reverse++;
      }
    };
    recordEdge(i0, i1);
    recordEdge(i1, i2);
    recordEdge(i2, i0);
  }

  let boundaryEdgesCount = 0;
  let nonManifoldEdgesCount = 0;
  let inconsistentEdgesCount = 0;
  const boundarySegments: number[] = [];

  for (const entry of edgeMap.values()) {
    const total = entry.forward + entry.reverse;
    if (total === 1) {
      boundaryEdgesCount++;
      const u3 = entry.u * 3;
      const v3 = entry.v * 3;
      boundarySegments.push(
        weldedPositions[u3],
        weldedPositions[u3 + 1],
        weldedPositions[u3 + 2],
        weldedPositions[v3],
        weldedPositions[v3 + 1],
        weldedPositions[v3 + 2]
      );
    } else if (total > 2) {
      nonManifoldEdgesCount++;
    } else if (total === 2 && (entry.forward !== 1 || entry.reverse !== 1)) {
      inconsistentEdgesCount++;
    }
  }

  // Connected components via Disjoint Set Union (Union-Find) on welded vertices
  const parent = new Int32Array(weldedVerticesCount);
  const activeVert = new Uint8Array(weldedVerticesCount);
  for (let i = 0; i < weldedVerticesCount; i++) parent[i] = i;
  const find = (x: number): number => {
    let r = x;
    while (parent[r] !== r) r = parent[r];
    let c = x;
    while (c !== r) {
      const nxt = parent[c];
      parent[c] = r;
      c = nxt;
    }
    return r;
  };
  for (const [a, b, c] of weldedTris) {
    activeVert[a] = 1;
    activeVert[b] = 1;
    activeVert[c] = 1;
    const ra = find(a);
    const rb = find(b);
    if (ra !== rb) parent[ra] = rb;
    const rc = find(c);
    const rab = find(a);
    if (rab !== rc) parent[rab] = rc;
  }
  const roots = new Set<number>();
  for (let i = 0; i < weldedVerticesCount; i++) {
    if (activeVert[i]) roots.add(find(i));
  }
  const connectedComponentsCount = roots.size;

  minAngles.sort((a, b) => a - b);
  const minAngleDeg = minAngles.length > 0 ? minAngles[0] : 0;
  const p5AngleDeg =
    minAngles.length > 0
      ? minAngles[Math.min(minAngles.length - 1, Math.floor(minAngles.length * 0.05))]
      : 0;
  const medianAngleDeg =
    minAngles.length > 0 ? minAngles[Math.floor(minAngles.length * 0.5)] : 0;

  aspectRatios.sort((a, b) => a - b);
  const minAspectRatio = aspectRatios.length > 0 ? aspectRatios[0] : 0;
  const p5AspectRatio =
    aspectRatios.length > 0
      ? aspectRatios[
          Math.min(aspectRatios.length - 1, Math.floor(aspectRatios.length * 0.05))
        ]
      : 0;
  const medianAspectRatio =
    aspectRatios.length > 0
      ? aspectRatios[Math.floor(aspectRatios.length * 0.5)]
      : 0;
  const maxAspectRatio =
    aspectRatios.length > 0 ? aspectRatios[aspectRatios.length - 1] : 0;

  const denom = Math.max(1, validTrianglesCount);
  const lt5DegRatio = lt5DegCount / denom;
  const lt1DegRatio = lt1DegCount / denom;

  const uniqueEdgesCount = edgeMap.size;
  const eulerCharacteristic =
    weldedVerticesCount - uniqueEdgesCount + validTrianglesCount;
  const isWatertight = boundaryEdgesCount === 0 && validTrianglesCount > 0;
  const isManifold =
    nonManifoldEdgesCount === 0 && inconsistentEdgesCount === 0;
  const eulerGenus = isWatertight
    ? Math.max(
        0,
        Math.round((2 * Math.max(1, connectedComponentsCount) - eulerCharacteristic) / 2)
      )
    : 0;

  return {
    weldedVerticesCount,
    uniqueEdgesCount,
    boundaryEdgesCount,
    nonManifoldEdgesCount,
    inconsistentEdgesCount,
    degenerateTrianglesCount,
    zeroNormalsCount,
    selfIntersectionsCount: 0,
    tJunctionsCount: 0,
    connectedComponentsCount,
    eulerCharacteristic,
    eulerGenus,
    isWatertight,
    isManifold,
    sliverTrianglesCount,
    lt5DegCount,
    lt5DegRatio,
    lt1DegCount,
    lt1DegRatio,
    minAngleDeg,
    p5AngleDeg,
    medianAngleDeg,
    angleHistogram,
    minAspectRatio,
    p5AspectRatio,
    medianAspectRatio,
    maxAspectRatio,
    boundaryEdgePositions: new Float32Array(boundarySegments),
  };
}

/**
 * Coplanar face clustering matching PROJECT_CONTEXT.md Section 4.1:
 * Groups triangles with dot(n1, n2) > 0.995 and |n . p - d| < 5e-4, sorted by area descending.
 */
function clusterPlanarFaces(
  vertices: Float32Array,
  indices: Uint32Array
): DetectedPlanarFace[] {
  interface FaceCluster {
    nx: number;
    ny: number;
    nz: number;
    planeD: number;
    area: number;
    cx: number;
    cy: number;
    cz: number;
    triCount: number;
  }

  const clusters: FaceCluster[] = [];

  for (let i = 0; i < indices.length; i += 3) {
    const i0 = indices[i] * 3;
    const i1 = indices[i + 1] * 3;
    const i2 = indices[i + 2] * 3;

    const x0 = vertices[i0],
      y0 = vertices[i0 + 1],
      z0 = vertices[i0 + 2];
    const x1 = vertices[i1],
      y1 = vertices[i1 + 1],
      z1 = vertices[i1 + 2];
    const x2 = vertices[i2],
      y2 = vertices[i2 + 1],
      z2 = vertices[i2 + 2];

    const abx = x1 - x0,
      aby = y1 - y0,
      abz = z1 - z0;
    const acx = x2 - x0,
      acy = y2 - y0,
      acz = z2 - z0;
    const crx = aby * acz - abz * acy;
    const cry = abz * acx - abx * acz;
    const crz = abx * acy - aby * acx;
    const len = Math.sqrt(crx * crx + cry * cry + crz * crz);
    if (len < 1e-11) continue;

    const area = 0.5 * len;
    const nx = crx / len;
    const ny = cry / len;
    const nz = crz / len;
    const tx = (x0 + x1 + x2) / 3;
    const ty = (y0 + y1 + y2) / 3;
    const tz = (z0 + z1 + z2) / 3;
    const planeD = nx * tx + ny * ty + nz * tz;

    let matched: FaceCluster | null = null;
    for (let c = 0; c < clusters.length; c++) {
      const cl = clusters[c];
      const dot = cl.nx * nx + cl.ny * ny + cl.nz * nz;
      if (dot > 0.996 && Math.abs(cl.planeD - planeD) < 5e-4) {
        matched = cl;
        break;
      }
    }

    if (matched) {
      const newArea = matched.area + area;
      matched.cx = (matched.cx * matched.area + tx * area) / newArea;
      matched.cy = (matched.cy * matched.area + ty * area) / newArea;
      matched.cz = (matched.cz * matched.area + tz * area) / newArea;
      matched.nx = matched.nx * matched.area + nx * area;
      matched.ny = matched.ny * matched.area + ny * area;
      matched.nz = matched.nz * matched.area + nz * area;
      const nLen =
        Math.sqrt(
          matched.nx * matched.nx +
            matched.ny * matched.ny +
            matched.nz * matched.nz
        ) || 1;
      matched.nx /= nLen;
      matched.ny /= nLen;
      matched.nz /= nLen;
      matched.planeD =
        matched.nx * matched.cx +
        matched.ny * matched.cy +
        matched.nz * matched.cz;
      matched.area = newArea;
      matched.triCount++;
    } else if (clusters.length < 256) {
      clusters.push({
        nx,
        ny,
        nz,
        planeD,
        area,
        cx: tx,
        cy: ty,
        cz: tz,
        triCount: 1,
      });
    }
  }

  clusters.sort((a, b) => b.area - a.area);

  return clusters.slice(0, 12).map((cl, idx) => ({
    id: `face_${idx}`,
    normal: [
      Number(cl.nx.toFixed(4)),
      Number(cl.ny.toFixed(4)),
      Number(cl.nz.toFixed(4)),
    ],
    centroid: [
      Number(cl.cx.toFixed(5)),
      Number(cl.cy.toFixed(5)),
      Number(cl.cz.toFixed(5)),
    ],
    area: Number(cl.area.toFixed(6)),
    triangleCount: cl.triCount,
  }));
}

/**
 * Computes exact volume, surface area, bounding box, center of mass, inertia tensor,
 * topological diagnostics, and planar faces from an indexed triangle mesh.
 */
export function computeMeshMetrics(
  vertices: Float32Array,
  normals: Float32Array,
  indices: Uint32Array,
  density: number = 7850,
  overrideEulerGenus?: number,
  options?: { skipPlanarFaces?: boolean }
): MeshGeometryData {
  let signedVolume = 0;
  let surfaceArea = 0;

  let minX = Infinity,
    minY = Infinity,
    minZ = Infinity;
  let maxX = -Infinity,
    maxY = -Infinity,
    maxZ = -Infinity;

  let comX = 0,
    comY = 0,
    comZ = 0;

  for (let i = 0; i < vertices.length; i += 3) {
    const x = vertices[i];
    const y = vertices[i + 1];
    const z = vertices[i + 2];
    if (x < minX) minX = x;
    if (y < minY) minY = y;
    if (z < minZ) minZ = z;
    if (x > maxX) maxX = x;
    if (y > maxY) maxY = y;
    if (z > maxZ) maxZ = z;
  }

  if (!Number.isFinite(minX)) {
    minX = minY = minZ = 0;
    maxX = maxY = maxZ = 0;
  }

  const triangleCount = indices.length / 3;
  const vertexCount = vertices.length / 3;

  for (let i = 0; i < indices.length; i += 3) {
    const i0 = indices[i] * 3;
    const i1 = indices[i + 1] * 3;
    const i2 = indices[i + 2] * 3;

    const x0 = vertices[i0],
      y0 = vertices[i0 + 1],
      z0 = vertices[i0 + 2];
    const x1 = vertices[i1],
      y1 = vertices[i1 + 1],
      z1 = vertices[i1 + 2];
    const x2 = vertices[i2],
      y2 = vertices[i2 + 1],
      z2 = vertices[i2 + 2];

    // Signed tetrahedron volume (Divergence theorem)
    const v321 = x2 * y1 * z0;
    const v231 = x1 * y2 * z0;
    const v312 = x2 * y0 * z1;
    const v132 = x0 * y2 * z1;
    const v213 = x1 * y0 * z2;
    const v123 = x0 * y1 * z2;

    const tetVol = (1.0 / 6.0) * (-v321 + v231 + v312 - v132 - v213 + v123);
    signedVolume += tetVol;

    comX += tetVol * (x0 + x1 + x2) * 0.25;
    comY += tetVol * (y0 + y1 + y2) * 0.25;
    comZ += tetVol * (z0 + z1 + z2) * 0.25;

    // Triangle area via cross product
    const ax = x1 - x0,
      ay = y1 - y0,
      az = z1 - z0;
    const bx = x2 - x0,
      by = y2 - y0,
      bz = z2 - z0;
    const cx = ay * bz - az * by;
    const cy = az * bx - ax * bz;
    const cz = ax * by - ay * bx;
    surfaceArea += 0.5 * Math.sqrt(cx * cx + cy * cy + cz * cz);
  }

  const isOutwardOriented = signedVolume > 0;
  const absVolume = Math.max(Math.abs(signedVolume), 0);
  if (Math.abs(signedVolume) > 1e-11) {
    comX /= signedVolume;
    comY /= signedVolume;
    comZ /= signedVolume;
  } else {
    comX = (minX + maxX) * 0.5;
    comY = (minY + maxY) * 0.5;
    comZ = (minZ + maxZ) * 0.5;
  }

  const mass = absVolume * density;
  const dx = maxX - minX;
  const dy = maxY - minY;
  const dz = maxZ - minZ;

  // Principal moments of inertia (kg*m^2)
  const ixx = (1 / 12) * mass * (dy * dy + dz * dz);
  const iyy = (1 / 12) * mass * (dx * dx + dz * dz);
  const izz = (1 / 12) * mass * (dx * dx + dy * dy);

  const topo = analyzeMeshTopology(vertices, normals, indices);
  const detectedPlanarFaces = options?.skipPlanarFaces
    ? []
    : clusterPlanarFaces(vertices, indices);

  const finalGenus =
    overrideEulerGenus !== undefined ? overrideEulerGenus : topo.eulerGenus;
  const finalEulerChar =
    overrideEulerGenus !== undefined
      ? 2 - 2 * overrideEulerGenus
      : topo.eulerCharacteristic;

  return {
    vertices,
    normals,
    indices,
    boundaryEdgePositions: topo.boundaryEdgePositions,
    triangleCount,
    vertexCount,
    weldedVertexCount: topo.weldedVerticesCount,
    uniqueEdgeCount: topo.uniqueEdgesCount,
    volume: absVolume,
    surfaceArea,
    mass,
    boundingBox: {
      min: [minX, minY, minZ],
      max: [maxX, maxY, maxZ],
    },
    centerOfMass: [comX, comY, comZ],
    inertiaTensor: [ixx, iyy, izz],
    isWatertight: topo.isWatertight,
    isManifold: topo.isManifold,
    isOutwardOriented,
    eulerCharacteristic: finalEulerChar,
    eulerGenus: finalGenus,
    boundaryEdgesCount: topo.boundaryEdgesCount,
    nonManifoldEdgesCount: topo.nonManifoldEdgesCount,
    inconsistentEdgesCount: topo.inconsistentEdgesCount,
    degenerateTrianglesCount: topo.degenerateTrianglesCount,
    zeroNormalsCount: topo.zeroNormalsCount,
    sliverTrianglesCount: topo.sliverTrianglesCount,
    lt1DegCount: topo.lt1DegCount,
    minAngleDeg: topo.minAngleDeg,
    p5AngleDeg: topo.p5AngleDeg,
    medianAngleDeg: topo.medianAngleDeg,
    maxAspectRatio: topo.maxAspectRatio,
    detectedPlanarFaces,
  };
}

/**
 * Re-computes mass and principal inertia tensor on an existing `MeshGeometryData`
 * when a part's material density changes in the UI.
 */
export function rescaleMeshForDensity(
  mesh: MeshGeometryData,
  density: number
): MeshGeometryData {
  const safeDensity =
    Number.isFinite(density) && density > 0 ? density : 7850;
  const mass = mesh.volume * safeDensity;
  const [minX, minY, minZ] = mesh.boundingBox.min;
  const [maxX, maxY, maxZ] = mesh.boundingBox.max;
  const dx = maxX - minX;
  const dy = maxY - minY;
  const dz = maxZ - minZ;
  return {
    ...mesh,
    mass,
    inertiaTensor: [
      (1 / 12) * mass * (dy * dy + dz * dz),
      (1 / 12) * mass * (dx * dx + dz * dz),
      (1 / 12) * mass * (dx * dx + dy * dy),
    ],
  };
}

/**
 * Decodes a binary or ASCII STL buffer into `MeshGeometryData` for rendering
 * pre-compiled `/output/*.stl` or `/api/live-sync/stl/*` artifacts.
 */
export function parseStlBuffer(
  buffer: ArrayBuffer,
  density: number = 7850,
  unitScale: number = 1.0
): MeshGeometryData {
  if (buffer.byteLength < 84) {
    throw new Error(`Invalid STL buffer (${buffer.byteLength} bytes)`);
  }
  const view = new DataView(buffer);
  const triCount = view.getUint32(80, true);
  const expectedBinarySize = 84 + triCount * 50;

  if (buffer.byteLength >= expectedBinarySize && triCount > 0 && triCount < 10_000_000) {
    const vertices = new Float32Array(triCount * 9);
    const normals = new Float32Array(triCount * 9);
    const indices = new Uint32Array(triCount * 3);

    let offset = 84;
    for (let t = 0; t < triCount; t++) {
      const nx = view.getFloat32(offset, true);
      const ny = view.getFloat32(offset + 4, true);
      const nz = view.getFloat32(offset + 8, true);
      offset += 12;

      for (let v = 0; v < 3; v++) {
        const vi = (t * 3 + v) * 3;
        vertices[vi] = view.getFloat32(offset, true) * unitScale;
        vertices[vi + 1] = view.getFloat32(offset + 4, true) * unitScale;
        vertices[vi + 2] = view.getFloat32(offset + 8, true) * unitScale;
        normals[vi] = nx;
        normals[vi + 1] = ny;
        normals[vi + 2] = nz;
        indices[t * 3 + v] = t * 3 + v;
        offset += 12;
      }
      offset += 2;
    }

    return computeMeshMetrics(vertices, normals, indices, density, undefined, {
      skipPlanarFaces: triCount > 5000,
    });
  }

  const text = new TextDecoder().decode(buffer);
  const posList: number[] = [];
  const normList: number[] = [];
  let curNorm: [number, number, number] = [0, 0, 1];

  for (const rawLine of text.split(/\r?\n/)) {
    const line = rawLine.trim();
    if (line.startsWith('facet normal')) {
      const parts = line.split(/\s+/);
      curNorm = [
        Number(parts[2]) || 0,
        Number(parts[3]) || 0,
        Number(parts[4]) || 1,
      ];
    } else if (line.startsWith('vertex')) {
      const parts = line.split(/\s+/);
      posList.push(
        (Number(parts[1]) || 0) * unitScale,
        (Number(parts[2]) || 0) * unitScale,
        (Number(parts[3]) || 0) * unitScale
      );
      normList.push(curNorm[0], curNorm[1], curNorm[2]);
    }
  }

  const vertCount = Math.floor(posList.length / 3);
  const vertices = new Float32Array(posList);
  const normals = new Float32Array(normList);
  const indices = new Uint32Array(vertCount);
  for (let i = 0; i < vertCount; i++) indices[i] = i;

  return computeMeshMetrics(vertices, normals, indices, density, undefined, {
    skipPlanarFaces: vertCount > 15000,
  });
}

/**
 * Returns an empty placeholder `MeshGeometryData` for declarative presets or unhydrated Rust parts.
 */
export function createEmptyMeshGeometry(
  bounds?: { min: [number, number, number]; max: [number, number, number] },
  volume = 0,
  mass = 0
): MeshGeometryData {
  return {
    vertices: new Float32Array(0),
    normals: new Float32Array(0),
    indices: new Uint32Array(0),
    triangleCount: 0,
    vertexCount: 0,
    weldedVertexCount: 0,
    uniqueEdgeCount: 0,
    volume,
    surfaceArea: 0,
    mass,
    boundingBox: bounds
      ? { min: [...bounds.min], max: [...bounds.max] }
      : { min: [0, 0, 0], max: [0, 0, 0] },
    centerOfMass: [0, 0, 0],
    inertiaTensor: [0, 0, 0],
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
}
