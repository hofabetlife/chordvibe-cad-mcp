import { MeshGeometryData } from '../types/cad';
import { computeMeshMetrics } from './mesh_metrics';

const EPSILON = 1e-7;

type Vector3 = [number, number, number];

function vSub(a: Vector3, b: Vector3): Vector3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

function vAdd(a: Vector3, b: Vector3): Vector3 {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

function vScale(a: Vector3, s: number): Vector3 {
  return [a[0] * s, a[1] * s, a[2] * s];
}

function vDot(a: Vector3, b: Vector3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

function vCross(a: Vector3, b: Vector3): Vector3 {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

function vNorm(a: Vector3): number {
  return Math.hypot(a[0], a[1], a[2]);
}

function vNormalize(a: Vector3): Vector3 {
  const len = vNorm(a);
  return len > 1e-12 ? [a[0] / len, a[1] / len, a[2] / len] : [0, 0, 1];
}

export interface CsgVertex {
  pos: Vector3;
  normal: Vector3;
}

export class CsgPlane {
  normal: Vector3;
  w: number;

  constructor(normal: Vector3, w: number) {
    this.normal = normal;
    this.w = w;
  }

  static fromPoints(a: Vector3, b: Vector3, c: Vector3): CsgPlane | null {
    const normal = vCross(vSub(b, a), vSub(c, a));
    const len = vNorm(normal);
    if (len < 1e-12) return null;
    const unitN: Vector3 = [normal[0] / len, normal[1] / len, normal[2] / len];
    const w = vDot(unitN, a);
    return new CsgPlane(unitN, w);
  }

  clone(): CsgPlane {
    return new CsgPlane([this.normal[0], this.normal[1], this.normal[2]], this.w);
  }

  flip(): void {
    this.normal = [-this.normal[0], -this.normal[1], -this.normal[2]];
    this.w = -this.w;
  }

  splitPolygon(
    poly: CsgPolygon,
    coplanarFront: CsgPolygon[],
    coplanarBack: CsgPolygon[],
    front: CsgPolygon[],
    back: CsgPolygon[]
  ): void {
    const types: number[] = [];
    let hasFront = false;
    let hasBack = false;

    for (const v of poly.vertices) {
      const t = vDot(this.normal, v.pos) - this.w;
      if (t > EPSILON) {
        hasFront = true;
        types.push(1); // Front
      } else if (t < -EPSILON) {
        hasBack = true;
        types.push(-1); // Back
      } else {
        types.push(0); // Coplanar
      }
    }

    if (!hasFront && !hasBack) {
      if (vDot(this.normal, poly.plane.normal) > 0.0) {
        coplanarFront.push(poly);
      } else {
        coplanarBack.push(poly);
      }
    } else if (hasFront && !hasBack) {
      front.push(poly);
    } else if (!hasFront && hasBack) {
      back.push(poly);
    } else {
      // SPANNING: split polygon
      const fVerts: CsgVertex[] = [];
      const bVerts: CsgVertex[] = [];
      const count = poly.vertices.length;

      for (let i = 0; i < count; i++) {
        const j = (i + 1) % count;
        const ti = types[i];
        const tj = types[j];
        const vi = poly.vertices[i];
        const vj = poly.vertices[j];

        if (ti !== -1) fVerts.push(vi);
        if (ti !== 1) bVerts.push(vi);

        if ((ti === 1 && tj === -1) || (ti === -1 && tj === 1)) {
          const pi = vi.pos;
          const pj = vj.pos;

          // Deterministic canonical ordering of edge endpoints for exact bitwise matching
          const isOrdered =
            pi[0] !== pj[0]
              ? pi[0] < pj[0]
              : pi[1] !== pj[1]
                ? pi[1] < pj[1]
                : pi[2] < pj[2];
          const p0 = isOrdered ? pi : pj;
          const p1 = isOrdered ? pj : pi;
          const diff = vSub(p1, p0);
          const denom = vDot(this.normal, diff);
          const tFrac =
            Math.abs(denom) > 1e-14
              ? Math.max(0, Math.min(1, (this.w - vDot(this.normal, p0)) / denom))
              : 0.5;
          const pMid: Vector3 = [
            p0[0] + diff[0] * tFrac,
            p0[1] + diff[1] * tFrac,
            p0[2] + diff[2] * tFrac,
          ];

          const edgeLen = Math.max(1e-12, Math.hypot(pj[0] - pi[0], pj[1] - pi[1], pj[2] - pi[2]));
          const currDist = Math.hypot(pMid[0] - pi[0], pMid[1] - pi[1], pMid[2] - pi[2]);
          const interpT = Math.max(0, Math.min(1, currDist / edgeLen));
          const nMid = vNormalize(vAdd(vi.normal, vScale(vSub(vj.normal, vi.normal), interpT)));
          const vMid: CsgVertex = { pos: pMid, normal: nMid };
          fVerts.push(vMid);
          bVerts.push(vMid);
        }
      }

      if (fVerts.length >= 3) {
        front.push(new CsgPolygon(fVerts, poly.plane.clone()));
      }
      if (bVerts.length >= 3) {
        back.push(new CsgPolygon(bVerts, poly.plane.clone()));
      }
    }
  }
}

export class CsgPolygon {
  vertices: CsgVertex[];
  plane: CsgPlane;

  constructor(vertices: CsgVertex[], plane?: CsgPlane) {
    this.vertices = vertices.map((v) => ({
      pos: [v.pos[0], v.pos[1], v.pos[2]],
      normal: [v.normal[0], v.normal[1], v.normal[2]],
    }));
    if (plane) {
      this.plane = plane.clone();
    } else {
      const p = CsgPlane.fromPoints(
        vertices[0].pos,
        vertices[1].pos,
        vertices[2].pos
      );
      this.plane = p || new CsgPlane([0, 1, 0], 0);
    }
  }

  clone(): CsgPolygon {
    return new CsgPolygon(this.vertices, this.plane);
  }

  flip(): void {
    this.vertices.reverse();
    for (const v of this.vertices) {
      v.normal = [-v.normal[0], -v.normal[1], -v.normal[2]];
    }
    this.plane.flip();
  }
}

export class CsgBspNode {
  plane: CsgPlane | null = null;
  front: CsgBspNode | null = null;
  back: CsgBspNode | null = null;
  polygons: CsgPolygon[] = [];

  static fromMesh(mesh: MeshGeometryData): CsgBspNode {
    const polygons: CsgPolygon[] = [];
    const verts = mesh.vertices;
    const normals = mesh.normals;
    const idx = mesh.indices;

    for (let i = 0; i < idx.length; i += 3) {
      const i0 = idx[i] * 3;
      const i1 = idx[i + 1] * 3;
      const i2 = idx[i + 2] * 3;

      const p0: Vector3 = [verts[i0], verts[i0 + 1], verts[i0 + 2]];
      const p1: Vector3 = [verts[i1], verts[i1 + 1], verts[i1 + 2]];
      const p2: Vector3 = [verts[i2], verts[i2 + 1], verts[i2 + 2]];

      const n0: Vector3 = [normals[i0], normals[i0 + 1], normals[i0 + 2]];
      const n1: Vector3 = [normals[i1], normals[i1 + 1], normals[i1 + 2]];
      const n2: Vector3 = [normals[i2], normals[i2 + 1], normals[i2 + 2]];

      const plane = CsgPlane.fromPoints(p0, p1, p2);
      if (plane) {
        polygons.push(
          new CsgPolygon(
            [
              { pos: p0, normal: n0 },
              { pos: p1, normal: n1 },
              { pos: p2, normal: n2 },
            ],
            plane
          )
        );
      }
    }

    const node = new CsgBspNode();
    node.build(polygons);
    return node;
  }

  invert(): void {
    for (const poly of this.polygons) {
      poly.flip();
    }
    if (this.plane) this.plane.flip();
    if (this.front) this.front.invert();
    if (this.back) this.back.invert();
    const temp = this.front;
    this.front = this.back;
    this.back = temp;
  }

  clipPolygons(polygons: CsgPolygon[]): CsgPolygon[] {
    if (!this.plane) return polygons.slice();
    let frontList: CsgPolygon[] = [];
    let backList: CsgPolygon[] = [];

    for (const poly of polygons) {
      this.plane.splitPolygon(poly, frontList, backList, frontList, backList);
    }

    if (this.front) frontList = this.front.clipPolygons(frontList);
    if (this.back) {
      backList = this.back.clipPolygons(backList);
    } else {
      backList = [];
    }

    return frontList.concat(backList);
  }

  clipTo(other: CsgBspNode): void {
    this.polygons = other.clipPolygons(this.polygons);
    if (this.front) this.front.clipTo(other);
    if (this.back) this.back.clipTo(other);
  }

  allPolygons(): CsgPolygon[] {
    let result = this.polygons.slice();
    if (this.front) result = result.concat(this.front.allPolygons());
    if (this.back) result = result.concat(this.back.allPolygons());
    return result;
  }

  build(polygons: CsgPolygon[]): void {
    if (polygons.length === 0) return;
    if (!this.plane) {
      this.plane = polygons[0].plane.clone();
    }
    const frontList: CsgPolygon[] = [];
    const backList: CsgPolygon[] = [];

    for (const poly of polygons) {
      this.plane.splitPolygon(
        poly,
        this.polygons,
        this.polygons,
        frontList,
        backList
      );
    }

    if (frontList.length > 0) {
      if (!this.front) this.front = new CsgBspNode();
      this.front.build(frontList);
    }
    if (backList.length > 0) {
      if (!this.back) this.back = new CsgBspNode();
      this.back.build(backList);
    }
  }
}

/**
 * Converts a collection of CSG polygons back into a watertight MeshGeometryData.
 */
export function polygonsToMeshGeometry(
  polygons: CsgPolygon[],
  density: number = 7850
): MeshGeometryData {
  if (polygons.length === 0) {
    return computeMeshMetrics(
      new Float32Array(0),
      new Float32Array(0),
      new Uint32Array(0),
      density
    );
  }

  // Triangulate polygons into triangle list
  const triVertices: number[] = [];
  const triNormals: number[] = [];
  const triIndices: number[] = [];
  let vCount = 0;

  for (const poly of polygons) {
    const v = poly.vertices;
    if (v.length < 3) continue;

    // Ear clipping / fan triangulation from vertex 0
    for (let k = 1; k < v.length - 1; k++) {
      const v0 = v[0];
      const v1 = v[k];
      const v2 = v[k + 1];

      triVertices.push(
        v0.pos[0], v0.pos[1], v0.pos[2],
        v1.pos[0], v1.pos[1], v1.pos[2],
        v2.pos[0], v2.pos[1], v2.pos[2]
      );
      triNormals.push(
        v0.normal[0], v0.normal[1], v0.normal[2],
        v1.normal[0], v1.normal[1], v1.normal[2],
        v2.normal[0], v2.normal[1], v2.normal[2]
      );
      triIndices.push(vCount, vCount + 1, vCount + 2);
      vCount += 3;
    }
  }

  return computeMeshMetrics(
    new Float32Array(triVertices),
    new Float32Array(triNormals),
    new Uint32Array(triIndices),
    density
  );
}

/**
 * Computes CSG Boolean Union of two 3D meshes: A ∪ B
 */
export function csgUnionMesh(
  meshA: MeshGeometryData,
  meshB: MeshGeometryData,
  density: number = 7850
): MeshGeometryData {
  if (meshA.indices.length === 0) {
    return computeMeshMetrics(meshB.vertices, meshB.normals, meshB.indices, density);
  }
  if (meshB.indices.length === 0) {
    return computeMeshMetrics(meshA.vertices, meshA.normals, meshA.indices, density);
  }

  const a = CsgBspNode.fromMesh(meshA);
  const b = CsgBspNode.fromMesh(meshB);

  a.clipTo(b);
  b.clipTo(a);
  b.invert();
  b.clipTo(a);
  b.invert();

  a.build(b.allPolygons());
  return polygonsToMeshGeometry(a.allPolygons(), density);
}

/**
 * Computes CSG Boolean Difference of two 3D meshes: A \ B (A minus B)
 */
export function csgDifferenceMesh(
  meshA: MeshGeometryData,
  meshB: MeshGeometryData,
  density: number = 7850
): MeshGeometryData {
  if (meshA.indices.length === 0 || meshB.indices.length === 0) {
    return computeMeshMetrics(meshA.vertices, meshA.normals, meshA.indices, density);
  }

  const a = CsgBspNode.fromMesh(meshA);
  const b = CsgBspNode.fromMesh(meshB);

  a.invert();
  a.clipTo(b);
  b.clipTo(a);
  b.invert();
  b.clipTo(a);
  b.invert();

  a.build(b.allPolygons());
  a.invert();
  return polygonsToMeshGeometry(a.allPolygons(), density);
}

/**
 * Computes CSG Boolean Intersection of two 3D meshes: A ∩ B
 */
export function csgIntersectionMesh(
  meshA: MeshGeometryData,
  meshB: MeshGeometryData,
  density: number = 7850
): MeshGeometryData {
  if (meshA.indices.length === 0 || meshB.indices.length === 0) {
    return computeMeshMetrics(new Float32Array(0), new Float32Array(0), new Uint32Array(0), density);
  }

  const a = CsgBspNode.fromMesh(meshA);
  const b = CsgBspNode.fromMesh(meshB);

  a.invert();
  b.clipTo(a);
  b.invert();
  a.clipTo(b);
  b.clipTo(a);

  a.build(b.allPolygons());
  a.invert();
  return polygonsToMeshGeometry(a.allPolygons(), density);
}

/**
 * P5-T129: stitches the open seams that BSP CSG leaves behind. Splitting polygons by
 * cutter planes creates T-junctions (a vertex of one polygon lying in the middle of an
 * edge of its neighbour) and zero-height fan triangles, so the raw output reports open
 * boundary edges, `isWatertight = false` and `eulerGenus = 0` even when the solid is
 * closed. This pass welds coincident vertices, drops zero-height triangles and splits
 * every triangle edge that carries a T-junction vertex, iterating until no open
 * half-edge has a vertex lying on it. The geometry (and volume) is unchanged.
 */
export function stitchCsgTJunctions(
  mesh: MeshGeometryData,
  density: number = 7850
): MeshGeometryData {
  return stitchTriangleSoup(mesh.vertices, mesh.indices, density) ?? mesh;
}

/**
 * P5-T129: BSP difference `A \ B` followed by `stitchCsgTJunctions`, computing the mesh
 * metrics only once (on the stitched result).
 */
export function csgDifferenceStitchedMesh(
  meshA: MeshGeometryData,
  meshB: MeshGeometryData,
  density: number = 7850
): MeshGeometryData {
  if (meshA.indices.length === 0 || meshB.indices.length === 0) {
    return computeMeshMetrics(meshA.vertices, meshA.normals, meshA.indices, density);
  }
  const a = CsgBspNode.fromMesh(meshA);
  const b = CsgBspNode.fromMesh(meshB);
  a.invert();
  a.clipTo(b);
  b.clipTo(a);
  b.invert();
  b.clipTo(a);
  b.invert();
  a.build(b.allPolygons());
  a.invert();

  const verts: number[] = [];
  for (const poly of a.allPolygons()) {
    const v = poly.vertices;
    for (let k = 1; k < v.length - 1; k++) {
      verts.push(...v[0].pos, ...v[k].pos, ...v[k + 1].pos);
    }
  }
  const vf = new Float32Array(verts);
  const idx = new Uint32Array(vf.length / 3).map((_, i) => i);
  return (
    stitchTriangleSoup(vf, idx, density) ??
    computeMeshMetrics(vf, new Float32Array(vf.length), idx, density)
  );
}

function stitchTriangleSoup(
  src: Float32Array,
  srcIdx: Uint32Array,
  density: number
): MeshGeometryData | null {
  if (srcIdx.length === 0) return null;
  const bbMin = [Infinity, Infinity, Infinity];
  const bbMax = [-Infinity, -Infinity, -Infinity];
  for (let i = 0; i < src.length; i += 3) {
    for (let k = 0; k < 3; k++) {
      if (src[i + k] < bbMin[k]) bbMin[k] = src[i + k];
      if (src[i + k] > bbMax[k]) bbMax[k] = src[i + k];
    }
  }
  const diag = Math.hypot(bbMax[0] - bbMin[0], bbMax[1] - bbMin[1], bbMax[2] - bbMin[2]);
  if (!(diag > 0) || !Number.isFinite(diag)) return null;
  // Weld within 2.5x the rounding weld tolerance of `computeMeshMetrics` (<= 1e-6 * diag) so
  // stitched vertices stay distinct there. T-junction vertices may sit off the neighbouring
  // edge by up to the BSP plane EPSILON (1e-7), hence the separate on-line tolerance.
  const metricsTol = Math.max(1e-9, Math.min(1e-6, Math.max(1e-6, diag) * 1e-6));
  const weldTol = Math.max(2.5 * metricsTol, diag * 1e-5);
  const onLineTol = Math.max(5e-7, diag * 5e-6);
  // Same zero-area criterion as `analyzeMeshTopology` (with a 4x margin).
  const degenerateDoubleArea = 4 * Math.max(1e-12, diag * diag * 1e-12);

  // 1. Weld coincident vertices (grid hash with 27-cell neighbourhood lookup).
  const pos: number[] = [];
  const grid = new Map<number, number[]>();
  const cellOf = (v: number) => Math.floor(v / weldTol);
  // Numeric cell hash (collisions only add distance checks).
  const cellKey = (x: number, y: number, z: number) =>
    (Math.imul(x, 73856093) ^ Math.imul(y, 19349663) ^ Math.imul(z, 83492791)) | 0;
  const remap = new Uint32Array(src.length / 3);
  for (let i = 0; i < src.length / 3; i++) {
    const x = src[i * 3];
    const y = src[i * 3 + 1];
    const z = src[i * 3 + 2];
    const cx = cellOf(x);
    const cy = cellOf(y);
    const cz = cellOf(z);
    let found = -1;
    for (let dx = -1; dx <= 1 && found < 0; dx++) {
      for (let dy = -1; dy <= 1 && found < 0; dy++) {
        for (let dz = -1; dz <= 1 && found < 0; dz++) {
          const bucket = grid.get(cellKey(cx + dx, cy + dy, cz + dz));
          if (!bucket) continue;
          for (const w of bucket) {
            if (
              Math.abs(pos[w * 3] - x) <= weldTol &&
              Math.abs(pos[w * 3 + 1] - y) <= weldTol &&
              Math.abs(pos[w * 3 + 2] - z) <= weldTol
            ) {
              found = w;
              break;
            }
          }
        }
      }
    }
    if (found < 0) {
      found = pos.length / 3;
      pos.push(x, y, z);
      const key = cellKey(cx, cy, cz);
      const bucket = grid.get(key);
      if (bucket) bucket.push(found);
      else grid.set(key, [found]);
    }
    remap[i] = found;
  }

  const P = (i: number): Vector3 => [pos[i * 3], pos[i * 3 + 1], pos[i * 3 + 2]];
  // Height of c above the line through a-b (0 for collinear points).
  const heightAbove = (a: number, b: number, c: number): number => {
    const ab = vSub(P(b), P(a));
    const len = Math.hypot(ab[0], ab[1], ab[2]);
    if (len <= 0) return 0;
    const cr = vCross(ab, vSub(P(c), P(a)));
    return Math.hypot(cr[0], cr[1], cr[2]) / len;
  };

  // Zero-area triangles (BSP fan "caps" with a vertex on the opposite edge) are reported as
  // degenerate and skipped by `analyzeMeshTopology`; drop them here and close the seam they
  // leave by splitting the neighbour across that edge.
  const isDegenerate = (tri: [number, number, number]): boolean => {
    const [a, b, c] = tri;
    if (a === b || b === c || a === c) return true;
    const cr = vCross(vSub(P(b), P(a)), vSub(P(c), P(a)));
    return Math.hypot(cr[0], cr[1], cr[2]) < degenerateDoubleArea;
  };

  // Union-find over welded vertices for edge collapses.
  const parent = new Int32Array(pos.length / 3).map((_, i) => i);
  const find = (v: number): number => {
    let r = v;
    while (parent[r] !== r) r = parent[r];
    while (parent[v] !== r) {
      const n = parent[v];
      parent[v] = r;
      v = n;
    }
    return r;
  };
  const collapseLen = Math.max(4 * onLineTol, diag * 1e-5);

  const nv = pos.length / 3;
  let tris: [number, number, number][] = [];
  for (let t = 0; t < srcIdx.length; t += 3) {
    tris.push([remap[srcIdx[t]], remap[srcIdx[t + 1]], remap[srcIdx[t + 2]]]);
  }

  // 2. Alternate cap removal and T-junction splitting until every half-edge is matched.
  for (let pass = 0; pass < 64; pass++) {
    // Tiny degenerate triangles (shortest edge below `collapseLen`) are removed by collapsing
    // that edge; zero-area caps with long edges are dropped and re-closed by the T-split below.
    let collapsed = false;
    for (const tri of tris) {
      if (!isDegenerate(tri)) continue;
      const [a, b, c] = tri.map(find) as [number, number, number];
      if (a === b || b === c || a === c) continue;
      const edges: [number, number][] = [
        [a, b],
        [b, c],
        [c, a],
      ];
      let best = edges[0];
      let bestLen = Infinity;
      for (const [x, y] of edges) {
        const d = vSub(P(y), P(x));
        const l = Math.hypot(d[0], d[1], d[2]);
        if (l < bestLen) {
          bestLen = l;
          best = [x, y];
        }
      }
      if (bestLen <= collapseLen) {
        parent[Math.max(best[0], best[1])] = Math.min(best[0], best[1]);
        collapsed = true;
      }
    }
    if (collapsed) {
      tris = tris.map((t) => t.map(find) as [number, number, number]);
    }
    tris = tris.filter((tri) => !isDegenerate(tri));

    const halfEdges = new Set<number>();
    for (const [a, b, c] of tris) {
      halfEdges.add(a * nv + b);
      halfEdges.add(b * nv + c);
      halfEdges.add(c * nv + a);
    }
    const isOpen = (a: number, b: number) => !halfEdges.has(b * nv + a);
    const candidateSet = new Set<number>();
    for (const [a, b, c] of tris) {
      if (isOpen(a, b)) {
        candidateSet.add(a);
        candidateSet.add(b);
      }
      if (isOpen(b, c)) {
        candidateSet.add(b);
        candidateSet.add(c);
      }
      if (isOpen(c, a)) {
        candidateSet.add(c);
        candidateSet.add(a);
      }
    }
    if (candidateSet.size === 0) break;
    const candidates = [...candidateSet];

    const pointsOnEdge = (a: number, b: number, apex: number): number[] => {
      const pa = P(a);
      const ab = vSub(P(b), pa);
      const len2 = vDot(ab, ab);
      if (len2 <= 0) return [];
      const len = Math.sqrt(len2);
      const hits: { v: number; t: number }[] = [];
      for (const v of candidates) {
        if (v === a || v === b || v === apex) continue;
        const t = vDot(vSub(P(v), pa), ab) / len2;
        if (t * len <= metricsTol * 0.5 || (1 - t) * len <= metricsTol * 0.5) continue;
        if (heightAbove(a, b, v) <= onLineTol) hits.push({ v, t });
      }
      hits.sort((p, q) => p.t - q.t);
      return hits.map((h) => h.v);
    };

    let changed = false;
    const next: [number, number, number][] = [];
    for (const tri of tris) {
      let split = false;
      for (let e = 0; e < 3 && !split; e++) {
        const a = tri[e];
        const b = tri[(e + 1) % 3];
        const c = tri[(e + 2) % 3];
        if (!isOpen(a, b)) continue;
        const mids = pointsOnEdge(a, b, c);
        if (mids.length === 0) continue;
        const chain = [a, ...mids, b];
        for (let k = 0; k < chain.length - 1; k++) {
          next.push([chain[k], chain[k + 1], c]);
        }
        split = true;
      }
      if (split) changed = true;
      else next.push(tri);
    }
    tris = next;
    if (!changed) break;
  }

  // 3. Fill tiny residual boundary loops (e.g. a single missing sliver triangle between
  //    near-coincident BSP fragments) with a fan oriented against the open half-edges.
  {
    const halfEdges = new Set<number>();
    for (const [a, b, c] of tris) {
      halfEdges.add(a * nv + b);
      halfEdges.add(b * nv + c);
      halfEdges.add(c * nv + a);
    }
    const nextOpen = new Map<number, number>();
    let ambiguous = false;
    for (const [a, b, c] of tris) {
      for (const [x, y] of [
        [a, b],
        [b, c],
        [c, a],
      ]) {
        if (halfEdges.has(y * nv + x)) continue;
        if (nextOpen.has(x)) ambiguous = true;
        nextOpen.set(x, y);
      }
    }
    if (!ambiguous && nextOpen.size > 0) {
      const visited = new Set<number>();
      const maxLoopPerimeter = diag * 0.02;
      for (const start of nextOpen.keys()) {
        if (visited.has(start)) continue;
        const loop: number[] = [];
        let v: number | undefined = start;
        while (v !== undefined && !visited.has(v) && loop.length <= 16) {
          visited.add(v);
          loop.push(v);
          v = nextOpen.get(v);
        }
        if (v !== start || loop.length < 3 || loop.length > 16) continue;
        let perimeter = 0;
        for (let k = 0; k < loop.length; k++) {
          const d = vSub(P(loop[(k + 1) % loop.length]), P(loop[k]));
          perimeter += Math.hypot(d[0], d[1], d[2]);
        }
        if (perimeter > maxLoopPerimeter) continue;
        const fill: [number, number, number][] = [];
        for (let k = 1; k < loop.length - 1; k++) {
          fill.push([loop[0], loop[k + 1], loop[k]]);
        }
        if (fill.every((t) => !isDegenerate(t))) tris.push(...fill);
      }
    }
  }

  const outV = new Float32Array(tris.length * 9);
  const outN = new Float32Array(tris.length * 9);
  const outI = new Uint32Array(tris.length * 3);
  for (let t = 0; t < tris.length; t++) {
    const [a, b, c] = tris[t];
    const pa = P(a);
    const pb = P(b);
    const pc = P(c);
    const n = vCross(vSub(pb, pa), vSub(pc, pa));
    const nl = Math.hypot(n[0], n[1], n[2]) || 1;
    const pts = [pa, pb, pc];
    for (let k = 0; k < 3; k++) {
      outV[t * 9 + k * 3] = pts[k][0];
      outV[t * 9 + k * 3 + 1] = pts[k][1];
      outV[t * 9 + k * 3 + 2] = pts[k][2];
      outN[t * 9 + k * 3] = n[0] / nl;
      outN[t * 9 + k * 3 + 1] = n[1] / nl;
      outN[t * 9 + k * 3 + 2] = n[2] / nl;
      outI[t * 3 + k] = t * 3 + k;
    }
  }
  return computeMeshMetrics(outV, outN, outI, density);
}
