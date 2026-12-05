/**
 * Dynamic Topology (Dyntopo) Adaptive Triangular Mesh & Local Remeshing Kernel.
 *
 * Implements professional local sculpting remeshing with hysteresis:
 *   1. Longest-edge-first curved (Phong/PN) edge splitting when edge length > L_max
 *   2. Link-condition-verified manifold edge collapsing when edge length < L_min
 *   3. Delaunay / minimum-angle edge flipping to eliminate sliver triangles
 *   4. Normal-orthogonal tangential relaxation to keep triangles isotropic
 *   5. Incremental 1-ring normal updates & fast wireframe edge extraction
 *
 * Hysteresis ratio L_max / L_min > 2.0 prevents split/collapse oscillation.
 */

export interface DyntopoRemeshParams {
  /** Target edge length in meters */
  targetEdgeM: number;
  /** Split edges longer than targetEdgeM * splitFactor (default 1.48) */
  splitFactor?: number;
  /** Collapse edges shorter than targetEdgeM * collapseFactor (default 0.48) */
  collapseFactor?: number;
  /** Symmetry plane locks so vertices on x=0 / y=0 / z=0 never drift off the mirror plane */
  symmetryX?: boolean;
  symmetryY?: boolean;
  symmetryZ?: boolean;
  /** Global safety triangle cap for interactive browser framerate */
  maxTriangles?: number;
  /** Max splits per remesh pass */
  maxSplitsPerPass?: number;
  /** Max collapses per remesh pass */
  maxCollapsesPerPass?: number;
  /** Tangential relaxation strength in [0..0.5] */
  relaxStrength?: number;
  /** Optional vertex weight map (e.g. Move brush grab weights) kept interpolated across splits/collapses */
  vertexWeights?: Map<number, number>;
  /** Optional vertex symmetry branch map (e.g. Move brush branch index) kept propagated across splits/collapses */
  vertexBranches?: Map<number, number>;
}

export interface DyntopoPassStats {
  splits: number;
  collapses: number;
  flips: number;
  activeTriangles: number;
  activeVertices: number;
}

interface EdgeTriInfo {
  triId: number;
  isForward: boolean;
  opp: number;
}

const SYM_PLANE_EPS = 1e-6;
const EDGE_STRIDE = 1048576; // 2^20 (> 1M vertices; safe key < 2^40 < MAX_SAFE_INTEGER)
const CELL_OFFSET = 512;
const CELL_STRIDE = 1024;
const CELL_STRIDE2 = 1048576;

export function packEdgeKey(a: number, b: number): number {
  return a < b ? a * EDGE_STRIDE + b : b * EDGE_STRIDE + a;
}

function packCellKey(ix: number, iy: number, iz: number): number {
  const ox = ix < -512 ? 0 : ix > 511 ? 1023 : ix + CELL_OFFSET;
  const oy = iy < -512 ? 0 : iy > 511 ? 1023 : iy + CELL_OFFSET;
  const oz = iz < -512 ? 0 : iz > 511 ? 1023 : iz + CELL_OFFSET;
  return ox * CELL_STRIDE2 + oy * CELL_STRIDE + oz;
}

export class DynamicSculptMesh {
  /** Flat xyz positions [x0, y0, z0, ...] (may contain inactive slots) */
  pos: number[];
  /** Flat smooth vertex normals [nx0, ny0, nz0, ...] */
  norm: number[];
  /** 1 = vertex alive, 0 = vertex freed by collapse */
  vertActive: number[];
  /** Incident active triangle IDs per vertex */
  vertTris: number[][];
  /** Flat triangle vertex indices [a0, b0, c0, ...] */
  tris: number[];
  /** 1 = triangle alive, 0 = triangle deleted */
  triActive: number[];

  private freeVertIds: number[] = [];
  private freeTriIds: number[] = [];
  private _activeVertCount = 0;
  private _activeTriCount = 0;
  public topologyModified = false;

  /** Incremental spatial hash grid for O(brush) vertex & edge lookups */
  private gridCellSize = 0;
  private gridInvCellSize = 0;
  private gridCells: Map<number, number[]> | null = null;
  private vertCellKey: number[] = [];
  private _compactMapBuf: Int32Array = new Int32Array(0);
  private _edgeSeenSet: Set<number> = new Set();

  /** Optional mapping back to un-welded raw vertices when topology has not been modified */
  public readonly initialRawVertexCount: number;
  public readonly initialWeldedToRaw: number[][] | null;

  constructor(
    weldedPositions: Float64Array | number[],
    weldedNormals: Float64Array | number[],
    weldedTriangles: Uint32Array | number[],
    initialRawVertexCount?: number,
    initialWeldedToRaw?: number[][] | null
  ) {
    const vCount = Math.floor(weldedPositions.length / 3);
    const tCount = Math.floor(weldedTriangles.length / 3);

    this.pos = Array.from(weldedPositions);
    this.norm = Array.from(weldedNormals);
    this.vertActive = new Array(vCount).fill(1);
    this.vertTris = Array.from({ length: vCount }, () => []);
    this.tris = Array.from(weldedTriangles);
    this.triActive = new Array(tCount).fill(1);
    this._activeVertCount = vCount;
    this._activeTriCount = tCount;

    for (let t = 0; t < tCount; t++) {
      const a = this.tris[t * 3];
      const b = this.tris[t * 3 + 1];
      const c = this.tris[t * 3 + 2];
      this.vertTris[a].push(t);
      this.vertTris[b].push(t);
      this.vertTris[c].push(t);
    }

    this.initialRawVertexCount = initialRawVertexCount ?? vCount;
    this.initialWeldedToRaw = initialWeldedToRaw ?? null;
  }

  get activeVertexCount(): number {
    return this._activeVertCount;
  }

  get activeTriangleCount(): number {
    return this._activeTriCount;
  }

  get vertexSlotLimit(): number {
    return this.vertActive.length;
  }

  private allocVert(
    x: number,
    y: number,
    z: number,
    nx: number,
    ny: number,
    nz: number
  ): number {
    let vId: number;
    if (this.freeVertIds.length > 0) {
      vId = this.freeVertIds.pop()!;
      const v3 = vId * 3;
      this.pos[v3] = x;
      this.pos[v3 + 1] = y;
      this.pos[v3 + 2] = z;
      this.norm[v3] = nx;
      this.norm[v3 + 1] = ny;
      this.norm[v3 + 2] = nz;
      this.vertActive[vId] = 1;
      this.vertTris[vId].length = 0;
    } else {
      vId = this.vertActive.length;
      this.pos.push(x, y, z);
      this.norm.push(nx, ny, nz);
      this.vertActive.push(1);
      this.vertTris.push([]);
    }
    this._activeVertCount++;
    if (this.gridCells) {
      this.insertVertIntoGrid(vId, x, y, z);
    }
    return vId;
  }

  private freeVert(vId: number): void {
    if (!this.vertActive[vId]) return;
    if (this.gridCells) {
      this.removeVertFromGrid(vId);
    }
    this.vertActive[vId] = 0;
    this.vertTris[vId].length = 0;
    this.freeVertIds.push(vId);
    this._activeVertCount--;
  }

  private insertVertIntoGrid(vId: number, x: number, y: number, z: number): void {
    if (!this.gridCells) return;
    const inv = this.gridInvCellSize;
    const key = packCellKey(
      Math.floor(x * inv),
      Math.floor(y * inv),
      Math.floor(z * inv)
    );
    while (this.vertCellKey.length <= vId) this.vertCellKey.push(-1);
    this.vertCellKey[vId] = key;
    let bucket = this.gridCells.get(key);
    if (!bucket) {
      bucket = [];
      this.gridCells.set(key, bucket);
    }
    bucket.push(vId);
  }

  private removeVertFromGrid(vId: number): void {
    if (!this.gridCells || vId >= this.vertCellKey.length) return;
    const oldKey = this.vertCellKey[vId];
    if (oldKey < 0) return;
    const bucket = this.gridCells.get(oldKey);
    if (bucket) {
      for (let i = 0; i < bucket.length; i++) {
        if (bucket[i] === vId) {
          bucket[i] = bucket[bucket.length - 1];
          bucket.pop();
          break;
        }
      }
      if (bucket.length === 0) {
        this.gridCells.delete(oldKey);
      }
    }
    this.vertCellKey[vId] = -1;
  }

  /**
   * Initializes (or reuses) an incremental 3D vertex spatial hash grid.
   */
  ensureSpatialGrid(cellSizeM: number): void {
    const target = Math.max(0.001, cellSizeM);
    if (
      this.gridCells &&
      this.gridCellSize >= target * 0.45 &&
      this.gridCellSize <= target * 2.2
    ) {
      return;
    }
    this.gridCellSize = target;
    this.gridInvCellSize = 1 / target;
    this.gridCells = new Map();
    const limit = this.vertActive.length;
    this.vertCellKey = new Array(limit).fill(-1);
    for (let v = 0; v < limit; v++) {
      if (!this.vertActive[v]) continue;
      const v3 = v * 3;
      this.insertVertIntoGrid(v, this.pos[v3], this.pos[v3 + 1], this.pos[v3 + 2]);
    }
  }

  /**
   * Updates grid bin membership only for vertices whose positions changed.
   */
  updateVerticesInGrid(vertices: Iterable<number>): void {
    if (!this.gridCells) return;
    const inv = this.gridInvCellSize;
    for (const v of vertices) {
      if (!this.vertActive[v]) continue;
      const v3 = v * 3;
      const newKey = packCellKey(
        Math.floor(this.pos[v3] * inv),
        Math.floor(this.pos[v3 + 1] * inv),
        Math.floor(this.pos[v3 + 2] * inv)
      );
      const oldKey = v < this.vertCellKey.length ? this.vertCellKey[v] : -1;
      if (newKey !== oldKey) {
        if (oldKey >= 0) this.removeVertFromGrid(v);
        while (this.vertCellKey.length <= v) this.vertCellKey.push(-1);
        this.vertCellKey[v] = newKey;
        let bucket = this.gridCells.get(newKey);
        if (!bucket) {
          bucket = [];
          this.gridCells.set(newKey, bucket);
        }
        bucket.push(v);
      }
    }
  }

  /**
   * Appends candidate active vertices whose spatial hash cells overlap [min..max].
   */
  queryVerticesInBox(
    minX: number,
    minY: number,
    minZ: number,
    maxX: number,
    maxY: number,
    maxZ: number,
    outVerts: number[]
  ): void {
    outVerts.length = 0;
    if (!this.gridCells) {
      for (let v = 0; v < this.vertActive.length; v++) {
        if (this.vertActive[v]) outVerts.push(v);
      }
      return;
    }
    const inv = this.gridInvCellSize;
    const x0 = Math.floor(minX * inv);
    const y0 = Math.floor(minY * inv);
    const z0 = Math.floor(minZ * inv);
    const x1 = Math.floor(maxX * inv);
    const y1 = Math.floor(maxY * inv);
    const z1 = Math.floor(maxZ * inv);
    for (let ix = x0; ix <= x1; ix++) {
      for (let iy = y0; iy <= y1; iy++) {
        for (let iz = z0; iz <= z1; iz++) {
          const bucket = this.gridCells.get(packCellKey(ix, iy, iz));
          if (!bucket) continue;
          for (let k = 0; k < bucket.length; k++) {
            outVerts.push(bucket[k]);
          }
        }
      }
    }
  }

  private addTri(a: number, b: number, c: number): number {
    let tId: number;
    if (this.freeTriIds.length > 0) {
      tId = this.freeTriIds.pop()!;
      const t3 = tId * 3;
      this.tris[t3] = a;
      this.tris[t3 + 1] = b;
      this.tris[t3 + 2] = c;
      this.triActive[tId] = 1;
    } else {
      tId = this.triActive.length;
      this.tris.push(a, b, c);
      this.triActive.push(1);
    }
    this.vertTris[a].push(tId);
    this.vertTris[b].push(tId);
    this.vertTris[c].push(tId);
    this._activeTriCount++;
    return tId;
  }

  private removeTri(tId: number): void {
    if (!this.triActive[tId]) return;
    this.triActive[tId] = 0;
    const t3 = tId * 3;
    const a = this.tris[t3];
    const b = this.tris[t3 + 1];
    const c = this.tris[t3 + 2];
    this.detachTriFromVert(a, tId);
    this.detachTriFromVert(b, tId);
    this.detachTriFromVert(c, tId);
    this.freeTriIds.push(tId);
    this._activeTriCount--;
  }

  private detachTriFromVert(vId: number, tId: number): void {
    const arr = this.vertTris[vId];
    for (let i = 0; i < arr.length; i++) {
      if (arr[i] === tId) {
        arr[i] = arr[arr.length - 1];
        arr.pop();
        return;
      }
    }
  }

  /**
   * Returns all active 1-ring neighbor vertex IDs of `vId`.
   */
  getNeighbors(vId: number): number[] {
    const out: number[] = [];
    const inc = this.vertTris[vId];
    for (let i = 0; i < inc.length; i++) {
      const t3 = inc[i] * 3;
      const a = this.tris[t3];
      const b = this.tris[t3 + 1];
      const c = this.tris[t3 + 2];
      if (a !== vId && !out.includes(a)) out.push(a);
      if (b !== vId && !out.includes(b)) out.push(b);
      if (c !== vId && !out.includes(c)) out.push(c);
    }
    return out;
  }

  /**
   * Finds all active triangles sharing edge (u, v).
   */
  findEdgeTris(u: number, v: number): EdgeTriInfo[] {
    const result: EdgeTriInfo[] = [];
    const inc = this.vertTris[u];
    for (let i = 0; i < inc.length; i++) {
      const tId = inc[i];
      if (!this.triActive[tId]) continue;
      const t3 = tId * 3;
      const a = this.tris[t3];
      const b = this.tris[t3 + 1];
      const c = this.tris[t3 + 2];

      if (a === u && b === v) {
        result.push({ triId: tId, isForward: true, opp: c });
      } else if (b === u && c === v) {
        result.push({ triId: tId, isForward: true, opp: a });
      } else if (c === u && a === v) {
        result.push({ triId: tId, isForward: true, opp: b });
      } else if (b === u && a === v) {
        result.push({ triId: tId, isForward: false, opp: c });
      } else if (c === u && b === v) {
        result.push({ triId: tId, isForward: false, opp: a });
      } else if (a === u && c === v) {
        result.push({ triId: tId, isForward: false, opp: b });
      }
    }
    return result;
  }

  edgeDistSq(u: number, v: number): number {
    const u3 = u * 3;
    const v3 = v * 3;
    const dx = this.pos[u3] - this.pos[v3];
    const dy = this.pos[u3 + 1] - this.pos[v3 + 1];
    const dz = this.pos[u3 + 2] - this.pos[v3 + 2];
    return dx * dx + dy * dy + dz * dz;
  }

  /**
   * Recomputes area-weighted smooth normals for a specific set of vertices
   * (or all active vertices if `vertexSet` is omitted).
   */
  recomputeNormals(vertexSet?: Iterable<number>): void {
    if (!vertexSet) {
      for (let v = 0; v < this.vertActive.length; v++) {
        if (!this.vertActive[v]) continue;
        const v3 = v * 3;
        this.norm[v3] = 0;
        this.norm[v3 + 1] = 0;
        this.norm[v3 + 2] = 0;
      }
      for (let t = 0; t < this.triActive.length; t++) {
        if (!this.triActive[t]) continue;
        const t3 = t * 3;
        const i0 = this.tris[t3] * 3;
        const i1 = this.tris[t3 + 1] * 3;
        const i2 = this.tris[t3 + 2] * 3;

        const ax = this.pos[i0],
          ay = this.pos[i0 + 1],
          az = this.pos[i0 + 2];
        const bx = this.pos[i1] - ax,
          by = this.pos[i1 + 1] - ay,
          bz = this.pos[i1 + 2] - az;
        const cx = this.pos[i2] - ax,
          cy = this.pos[i2 + 1] - ay,
          cz = this.pos[i2 + 2] - az;

        const nx = by * cz - bz * cy;
        const ny = bz * cx - bx * cz;
        const nz = bx * cy - by * cx;

        this.norm[i0] += nx;
        this.norm[i0 + 1] += ny;
        this.norm[i0 + 2] += nz;
        this.norm[i1] += nx;
        this.norm[i1 + 1] += ny;
        this.norm[i1 + 2] += nz;
        this.norm[i2] += nx;
        this.norm[i2 + 1] += ny;
        this.norm[i2 + 2] += nz;
      }
      for (let v = 0; v < this.vertActive.length; v++) {
        if (!this.vertActive[v]) continue;
        const v3 = v * 3;
        const nx = this.norm[v3];
        const ny = this.norm[v3 + 1];
        const nz = this.norm[v3 + 2];
        const len = Math.hypot(nx, ny, nz);
        if (len > 1e-12) {
          this.norm[v3] = nx / len;
          this.norm[v3 + 1] = ny / len;
          this.norm[v3 + 2] = nz / len;
        } else {
          this.norm[v3] = 0;
          this.norm[v3 + 1] = 1;
          this.norm[v3 + 2] = 0;
        }
      }
      return;
    }

    for (const v of vertexSet) {
      if (!this.vertActive[v]) continue;
      const inc = this.vertTris[v];
      let snx = 0,
        sny = 0,
        snz = 0;
      for (let i = 0; i < inc.length; i++) {
        const t = inc[i];
        if (!this.triActive[t]) continue;
        const t3 = t * 3;
        const i0 = this.tris[t3] * 3;
        const i1 = this.tris[t3 + 1] * 3;
        const i2 = this.tris[t3 + 2] * 3;

        const ax = this.pos[i0],
          ay = this.pos[i0 + 1],
          az = this.pos[i0 + 2];
        const bx = this.pos[i1] - ax,
          by = this.pos[i1 + 1] - ay,
          bz = this.pos[i1 + 2] - az;
        const cx = this.pos[i2] - ax,
          cy = this.pos[i2 + 1] - ay,
          cz = this.pos[i2 + 2] - az;

        snx += by * cz - bz * cy;
        sny += bz * cx - bx * cz;
        snz += bx * cy - by * cx;
      }
      const v3 = v * 3;
      const len = Math.hypot(snx, sny, snz);
      if (len > 1e-12) {
        this.norm[v3] = snx / len;
        this.norm[v3 + 1] = sny / len;
        this.norm[v3 + 2] = snz / len;
      }
    }
  }

  /**
   * Splits edge (u, v) at its curvature-aware Phong midpoint, preserving CCW winding & manifoldness.
   * Returns new vertex ID or -1 if edge cannot be safely split.
   */
  splitEdge(u: number, v: number, params: DyntopoRemeshParams): number {
    if (!this.vertActive[u] || !this.vertActive[v] || u === v) return -1;
    const adj = this.findEdgeTris(u, v);
    if (adj.length === 0 || adj.length > 2) return -1;
    if (adj.length === 2 && adj[0].opp === adj[1].opp) return -1;

    const u3 = u * 3;
    const v3 = v * 3;

    const ux = this.pos[u3],
      uy = this.pos[u3 + 1],
      uz = this.pos[u3 + 2];
    const vx = this.pos[v3],
      vy = this.pos[v3 + 1],
      vz = this.pos[v3 + 2];

    const nux = this.norm[u3],
      nuy = this.norm[u3 + 1],
      nuz = this.norm[u3 + 2];
    const nvx = this.norm[v3],
      nvy = this.norm[v3 + 1],
      nvz = this.norm[v3 + 2];

    const mxLin = 0.5 * (ux + vx);
    const myLin = 0.5 * (uy + vy);
    const mzLin = 0.5 * (uz + vz);

    // Phong / PN-triangle tangent projection for smooth curved subdivision
    const nDot = nux * nvx + nuy * nvy + nuz * nvz;
    const alpha = nDot > 0.35 ? 0.28 : 0.0;

    let mx = mxLin;
    let my = myLin;
    let mz = mzLin;

    if (alpha > 0) {
      const du = (mxLin - ux) * nux + (myLin - uy) * nuy + (mzLin - uz) * nuz;
      const dv = (mxLin - vx) * nvx + (myLin - vy) * nvy + (mzLin - vz) * nvz;
      const mux = mxLin - du * nux;
      const muy = myLin - du * nuy;
      const muz = mzLin - du * nuz;
      const mvx = mxLin - dv * nvx;
      const mvy = myLin - dv * nvy;
      const mvz = mzLin - dv * nvz;
      const px = 0.5 * (mux + mvx);
      const py = 0.5 * (muy + mvy);
      const pz = 0.5 * (muz + mvz);
      mx = (1 - alpha) * mxLin + alpha * px;
      my = (1 - alpha) * myLin + alpha * py;
      mz = (1 - alpha) * mzLin + alpha * pz;
    }

    // Preserve exact symmetry planes when splitting an on-plane edge
    if (params.symmetryX && Math.abs(ux) < SYM_PLANE_EPS && Math.abs(vx) < SYM_PLANE_EPS) {
      mx = 0;
    }
    if (params.symmetryY && Math.abs(uy) < SYM_PLANE_EPS && Math.abs(vy) < SYM_PLANE_EPS) {
      my = 0;
    }
    if (params.symmetryZ && Math.abs(uz) < SYM_PLANE_EPS && Math.abs(vz) < SYM_PLANE_EPS) {
      mz = 0;
    }

    let mnx = nux + nvx;
    let mny = nuy + nvy;
    let mnz = nuz + nvz;
    const mnLen = Math.hypot(mnx, mny, mnz);
    if (mnLen > 1e-10) {
      mnx /= mnLen;
      mny /= mnLen;
      mnz /= mnLen;
    } else {
      mnx = 0;
      mny = 1;
      mnz = 0;
    }

    const m = this.allocVert(mx, my, mz, mnx, mny, mnz);

    for (let i = 0; i < adj.length; i++) {
      const { triId, isForward, opp } = adj[i];
      this.removeTri(triId);
      if (isForward) {
        this.addTri(u, m, opp);
        this.addTri(m, v, opp);
      } else {
        this.addTri(v, m, opp);
        this.addTri(m, u, opp);
      }
    }

    if (params.vertexWeights) {
      const wu = params.vertexWeights.get(u);
      const wv = params.vertexWeights.get(v);
      if (wu !== undefined || wv !== undefined) {
        const wm = 0.5 * ((wu ?? 0) + (wv ?? 0));
        if (wm > 1e-6) {
          params.vertexWeights.set(m, wm);
          if (params.vertexBranches) {
            const bu = params.vertexBranches.get(u);
            const bv = params.vertexBranches.get(v);
            if (bu !== undefined || bv !== undefined) {
              const chosen =
                bu !== undefined && bv !== undefined
                  ? (wu ?? 0) >= (wv ?? 0)
                    ? bu
                    : bv
                  : (bu ?? bv)!;
              params.vertexBranches.set(m, chosen);
            }
          }
        }
      }
    }

    this.topologyModified = true;
    return m;
  }

  /**
   * Collapses short interior manifold edge (u, v) into `u`, verifying link condition & no triangle flips.
   * Returns surviving vertex ID `u` or -1 if collapse is unsafe.
   */
  collapseEdge(
    u: number,
    v: number,
    lMaxSq: number,
    params: DyntopoRemeshParams
  ): number {
    if (!this.vertActive[u] || !this.vertActive[v] || u === v) return -1;
    const adj = this.findEdgeTris(u, v);
    if (adj.length !== 2) return -1;
    if (adj[0].isForward === adj[1].isForward) return -1;

    const a = adj[0].opp;
    const b = adj[1].opp;
    if (a === b || !this.vertActive[a] || !this.vertActive[b]) return -1;

    // Valence guard on opposite vertices so we don't create degree-2 pockets
    if (this.vertTris[a].length <= 3 || this.vertTris[b].length <= 3) return -1;

    // Topological Link Condition: N(u) ∩ N(v) must equal {a, b} (size exactly 2)
    const nu = this.getNeighbors(u);
    const nv = this.getNeighbors(v);
    if (nu.length <= 3 || nv.length <= 3) return -1;

    const nuSet = new Set(nu);
    let commonCount = 0;
    for (let i = 0; i < nv.length; i++) {
      if (nuSet.has(nv[i])) {
        commonCount++;
        if (commonCount > 2) return -1;
      }
    }
    if (commonCount !== 2) return -1;

    // Compute target position respecting symmetry planes
    const u3 = u * 3;
    const v3 = v * 3;
    let tx = 0.5 * (this.pos[u3] + this.pos[v3]);
    let ty = 0.5 * (this.pos[u3 + 1] + this.pos[v3 + 1]);
    let tz = 0.5 * (this.pos[u3 + 2] + this.pos[v3 + 2]);

    if (params.symmetryX) {
      const uOnX = Math.abs(this.pos[u3]) < SYM_PLANE_EPS;
      const vOnX = Math.abs(this.pos[v3]) < SYM_PLANE_EPS;
      if (uOnX && vOnX) {
        tx = 0;
      } else if (uOnX) {
        tx = 0;
        ty = this.pos[u3 + 1];
        tz = this.pos[u3 + 2];
      } else if (vOnX) {
        tx = 0;
        ty = this.pos[v3 + 1];
        tz = this.pos[v3 + 2];
      }
    }
    if (params.symmetryY) {
      const uOnY = Math.abs(this.pos[u3 + 1]) < SYM_PLANE_EPS;
      const vOnY = Math.abs(this.pos[v3 + 1]) < SYM_PLANE_EPS;
      if (uOnY && vOnY) {
        ty = 0;
      } else if (uOnY) {
        tx = this.pos[u3];
        ty = 0;
        tz = this.pos[u3 + 2];
      } else if (vOnY) {
        tx = this.pos[v3];
        ty = 0;
        tz = this.pos[v3 + 2];
      }
    }
    if (params.symmetryZ) {
      const uOnZ = Math.abs(this.pos[u3 + 2]) < SYM_PLANE_EPS;
      const vOnZ = Math.abs(this.pos[v3 + 2]) < SYM_PLANE_EPS;
      if (uOnZ && vOnZ) {
        tz = 0;
      } else if (uOnZ) {
        tx = this.pos[u3];
        ty = this.pos[u3 + 1];
        tz = 0;
      } else if (vOnZ) {
        tx = this.pos[v3];
        ty = this.pos[v3 + 1];
        tz = 0;
      }
    }

    const delT0 = adj[0].triId;
    const delT1 = adj[1].triId;

    // Validate all remaining incident triangles of u and v against foldover / hysteresis violation
    const checkTris = [...this.vertTris[u], ...this.vertTris[v]];
    for (let i = 0; i < checkTris.length; i++) {
      const tId = checkTris[i];
      if (tId === delT0 || tId === delT1 || !this.triActive[tId]) continue;
      const t3 = tId * 3;
      const p0 = this.tris[t3];
      const p1 = this.tris[t3 + 1];
      const p2 = this.tris[t3 + 2];

      const ox0 = this.pos[p0 * 3],
        oy0 = this.pos[p0 * 3 + 1],
        oz0 = this.pos[p0 * 3 + 2];
      const ox1 = this.pos[p1 * 3],
        oy1 = this.pos[p1 * 3 + 1],
        oz1 = this.pos[p1 * 3 + 2];
      const ox2 = this.pos[p2 * 3],
        oy2 = this.pos[p2 * 3 + 1],
        oz2 = this.pos[p2 * 3 + 2];

      const oldNx = (oy1 - oy0) * (oz2 - oz0) - (oz1 - oz0) * (oy2 - oy0);
      const oldNy = (oz1 - oz0) * (ox2 - ox0) - (ox1 - ox0) * (oz2 - oz0);
      const oldNz = (ox1 - ox0) * (oy2 - oy0) - (oy1 - oy0) * (ox2 - ox0);
      const oldLen = Math.hypot(oldNx, oldNy, oldNz);

      const nx0 = p0 === u || p0 === v ? tx : ox0;
      const ny0 = p0 === u || p0 === v ? ty : oy0;
      const nz0 = p0 === u || p0 === v ? tz : oz0;
      const nx1 = p1 === u || p1 === v ? tx : ox1;
      const ny1 = p1 === u || p1 === v ? ty : oy1;
      const nz1 = p1 === u || p1 === v ? tz : oz1;
      const nx2 = p2 === u || p2 === v ? tx : ox2;
      const ny2 = p2 === u || p2 === v ? ty : oy2;
      const nz2 = p2 === u || p2 === v ? tz : oz2;

      const e01Sq = (nx1 - nx0) ** 2 + (ny1 - ny0) ** 2 + (nz1 - nz0) ** 2;
      const e12Sq = (nx2 - nx1) ** 2 + (ny2 - ny1) ** 2 + (nz2 - nz1) ** 2;
      const e20Sq = (nx0 - nx2) ** 2 + (ny0 - ny2) ** 2 + (nz0 - nz2) ** 2;

      // Do not allow collapse to immediately produce an edge exceeding L_max (hysteresis!)
      if (e01Sq > lMaxSq * 0.92 || e12Sq > lMaxSq * 0.92 || e20Sq > lMaxSq * 0.92) {
        return -1;
      }

      const newNx = (ny1 - ny0) * (nz2 - nz0) - (nz1 - nz0) * (ny2 - ny0);
      const newNy = (nz1 - nz0) * (nx2 - nx0) - (nx1 - nx0) * (nz2 - nz0);
      const newNz = (nx1 - nx0) * (ny2 - ny0) - (ny1 - ny0) * (nx2 - nx0);
      const newLen = Math.hypot(newNx, newNy, newNz);

      if (newLen < 1e-16) return -1;
      if (oldLen > 1e-16) {
        const dot = (oldNx * newNx + oldNy * newNy + oldNz * newNz) / (oldLen * newLen);
        if (dot < 0.45) return -1;
      }
    }

    // Commit collapse: remove the 2 shared triangles, move u -> (tx,ty,tz), rewire v -> u
    this.removeTri(delT0);
    this.removeTri(delT1);

    this.pos[u3] = tx;
    this.pos[u3 + 1] = ty;
    this.pos[u3 + 2] = tz;

    const vTrisSnapshot = [...this.vertTris[v]];
    for (let i = 0; i < vTrisSnapshot.length; i++) {
      const tId = vTrisSnapshot[i];
      if (!this.triActive[tId]) continue;
      const t3 = tId * 3;
      const p0 = this.tris[t3] === v ? u : this.tris[t3];
      const p1 = this.tris[t3 + 1] === v ? u : this.tris[t3 + 1];
      const p2 = this.tris[t3 + 2] === v ? u : this.tris[t3 + 2];
      this.removeTri(tId);
      if (p0 !== p1 && p1 !== p2 && p2 !== p0) {
        this.addTri(p0, p1, p2);
      }
    }

    if (params.vertexWeights) {
      const wu = params.vertexWeights.get(u);
      const wv = params.vertexWeights.get(v);
      if (wu !== undefined || wv !== undefined) {
        const wMerged = 0.5 * ((wu ?? 0) + (wv ?? 0));
        if (wMerged > 1e-6) {
          params.vertexWeights.set(u, wMerged);
        } else {
          params.vertexWeights.delete(u);
        }
      }
      params.vertexWeights.delete(v);
    }
    if (params.vertexBranches) {
      const bu = params.vertexBranches.get(u);
      const bv = params.vertexBranches.get(v);
      if (bu === undefined && bv !== undefined) {
        params.vertexBranches.set(u, bv);
      }
      params.vertexBranches.delete(v);
    }

    this.freeVert(v);
    if (this.gridCells) {
      this.updateVerticesInGrid([u]);
    }
    this.topologyModified = true;
    return u;
  }

  /**
   * Computes minimum cosine-based angle quality proxy (higher = closer to equilateral) of triangle (i0, i1, i2).
   * Returns { minSin, nx, ny, nz } where minSin = 2*Area / (maxEdge * secondEdge) in [0..sqrt(3)/2].
   */
  private triQuality(i0: number, i1: number, i2: number): {
    minAngleRad: number;
    nx: number;
    ny: number;
    nz: number;
    area2: number;
  } {
    const a3 = i0 * 3,
      b3 = i1 * 3,
      c3 = i2 * 3;
    const ax = this.pos[a3],
      ay = this.pos[a3 + 1],
      az = this.pos[a3 + 2];
    const bx = this.pos[b3],
      by = this.pos[b3 + 1],
      bz = this.pos[b3 + 2];
    const cx = this.pos[c3],
      cy = this.pos[c3 + 1],
      cz = this.pos[c3 + 2];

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
    if (l0 < 1e-12 || l1 < 1e-12 || l2 < 1e-12) {
      return { minAngleRad: 0, nx: 0, ny: 0, nz: 0, area2: 0 };
    }

    const acx = -cax,
      acy = -cay,
      acz = -caz;
    const crx = aby * acz - abz * acy;
    const cry = abz * acx - abx * acz;
    const crz = abx * acy - aby * acx;
    const area2 = Math.hypot(crx, cry, crz);
    if (area2 < 1e-16) {
      return { minAngleRad: 0, nx: 0, ny: 0, nz: 0, area2: 0 };
    }

    const cos0 = Math.max(-1, Math.min(1, (l0 * l0 + l2 * l2 - l1 * l1) / (2 * l0 * l2)));
    const cos1 = Math.max(-1, Math.min(1, (l0 * l0 + l1 * l1 - l2 * l2) / (2 * l0 * l1)));
    const cos2 = Math.max(-1, Math.min(1, (l1 * l1 + l2 * l2 - l0 * l0) / (2 * l1 * l2)));
    const minAngleRad = Math.min(Math.acos(cos0), Math.acos(cos1), Math.acos(cos2));

    return {
      minAngleRad,
      nx: crx / area2,
      ny: cry / area2,
      nz: crz / area2,
      area2,
    };
  }

  /**
   * Flips interior manifold edge (u, v) -> (a, b) if it improves minimum triangle angle without folding.
   */
  flipEdge(u: number, v: number, maxDiagSq: number): boolean {
    if (!this.vertActive[u] || !this.vertActive[v] || u === v) return false;
    const adj = this.findEdgeTris(u, v);
    if (adj.length !== 2 || adj[0].isForward === adj[1].isForward) return false;

    const fwd = adj[0].isForward ? adj[0] : adj[1];
    const rev = adj[0].isForward ? adj[1] : adj[0];
    const a = fwd.opp;
    const b = rev.opp;
    if (a === b || !this.vertActive[a] || !this.vertActive[b]) return false;

    // Ensure edge (a, b) does not already exist
    if (this.findEdgeTris(a, b).length > 0) return false;

    // Do not create an over-long edge
    if (this.edgeDistSq(a, b) > maxDiagSq) return false;

    // Valence guard on u and v
    if (this.vertTris[u].length <= 3 || this.vertTris[v].length <= 3) return false;

    const qOld1 = this.triQuality(u, v, a);
    const qOld2 = this.triQuality(v, u, b);
    if (qOld1.area2 < 1e-16 || qOld2.area2 < 1e-16) return false;

    // Don't flip across sharp creases (> ~65 deg dihedral)
    const oldDihedral = qOld1.nx * qOld2.nx + qOld1.ny * qOld2.ny + qOld1.nz * qOld2.nz;
    if (oldDihedral < 0.4) return false;

    // New CCW triangles: (a, b, v) and (b, a, u)
    const qNew1 = this.triQuality(a, b, v);
    const qNew2 = this.triQuality(b, a, u);
    if (qNew1.area2 < 1e-16 || qNew2.area2 < 1e-16) return false;

    const avgOldNx = qOld1.nx + qOld2.nx;
    const avgOldNy = qOld1.ny + qOld2.ny;
    const avgOldNz = qOld1.nz + qOld2.nz;
    if (
      qNew1.nx * avgOldNx + qNew1.ny * avgOldNy + qNew1.nz * avgOldNz < 0.35 ||
      qNew2.nx * avgOldNx + qNew2.ny * avgOldNy + qNew2.nz * avgOldNz < 0.35
    ) {
      return false;
    }

    const minOld = Math.min(qOld1.minAngleRad, qOld2.minAngleRad);
    const minNew = Math.min(qNew1.minAngleRad, qNew2.minAngleRad);

    // Require strict improvement (> ~2 deg) to avoid flip ping-pong
    if (minNew <= minOld + 0.035) return false;

    this.removeTri(fwd.triId);
    this.removeTri(rev.triId);
    this.addTri(a, b, v);
    this.addTri(b, a, u);
    this.topologyModified = true;
    return true;
  }

  /**
   * Collects unique undirected edges `(u < v)` incident to `seedVertices`.
   */
  private collectLocalEdges(seedVertices: Set<number>): [number, number][] {
    const edgeSet = this._edgeSeenSet;
    edgeSet.clear();
    const edges: [number, number][] = [];

    for (const v of seedVertices) {
      if (!this.vertActive[v]) continue;
      const inc = this.vertTris[v];
      for (let i = 0; i < inc.length; i++) {
        const tId = inc[i];
        if (!this.triActive[tId]) continue;
        const t3 = tId * 3;
        const a = this.tris[t3];
        const b = this.tris[t3 + 1];
        const c = this.tris[t3 + 2];

        const k0 = a < b ? a * EDGE_STRIDE + b : b * EDGE_STRIDE + a;
        if (!edgeSet.has(k0)) {
          edgeSet.add(k0);
          edges.push(a < b ? [a, b] : [b, a]);
        }
        const k1 = b < c ? b * EDGE_STRIDE + c : c * EDGE_STRIDE + b;
        if (!edgeSet.has(k1)) {
          edgeSet.add(k1);
          edges.push(b < c ? [b, c] : [c, b]);
        }
        const k2 = c < a ? c * EDGE_STRIDE + a : a * EDGE_STRIDE + c;
        if (!edgeSet.has(k2)) {
          edgeSet.add(k2);
          edges.push(c < a ? [c, a] : [a, c]);
        }
      }
    }

    return edges;
  }

  /**
   * Runs one adaptive local Dyntopo remeshing pass strictly over `regionVertices` (+ new midpoints).
   * Enforces the hysteresis band [L_min, L_max], Delaunay edge flips, tangential vertex relaxation,
   * and local 1-ring smooth normal updates.
   */
  remeshLocalRegion(
    regionVertices: Set<number>,
    params: DyntopoRemeshParams
  ): DyntopoPassStats {
    if (regionVertices.size === 0) {
      return {
        splits: 0,
        collapses: 0,
        flips: 0,
        activeTriangles: this._activeTriCount,
        activeVertices: this._activeVertCount,
      };
    }

    const targetEdgeM = Math.max(0.00025, params.targetEdgeM);
    const splitFactor = Math.max(1.25, params.splitFactor ?? 1.48);
    const collapseFactor = Math.min(0.65, Math.max(0.2, params.collapseFactor ?? 0.48));

    const lMax = targetEdgeM * splitFactor;
    const lMin = targetEdgeM * collapseFactor;
    const lMaxSq = lMax * lMax;
    const lMinSq = lMin * lMin;

    const maxTriangles = params.maxTriangles ?? 80000;
    const maxSplits = params.maxSplitsPerPass ?? 750;
    const maxCollapses = params.maxCollapsesPerPass ?? 550;

    // Expand working vertex set with 1-ring so edge flips & normals cover boundary transitions cleanly
    const activeRegion = new Set<number>(regionVertices);
    for (const v of regionVertices) {
      if (!this.vertActive[v]) continue;
      const nbrs = this.getNeighbors(v);
      for (let i = 0; i < nbrs.length; i++) {
        activeRegion.add(nbrs[i]);
      }
    }

    // 1. Longest-edge-first splitting (adaptive multi-subpass up to 3 rounds so extreme stretches converge)
    let totalSplits = 0;
    for (let round = 0; round < 3; round++) {
      if (this._activeTriCount >= maxTriangles || totalSplits >= maxSplits) break;
      const edges = this.collectLocalEdges(regionVertices);
      const longEdges: { u: number; v: number; lenSq: number }[] = [];
      for (let i = 0; i < edges.length; i++) {
        const [u, v] = edges[i];
        // Only split edges where at least one endpoint is in the core brush region
        if (!regionVertices.has(u) && !regionVertices.has(v)) continue;
        const lenSq = this.edgeDistSq(u, v);
        if (lenSq > lMaxSq) {
          longEdges.push({ u, v, lenSq });
        }
      }
      if (longEdges.length === 0) break;

      longEdges.sort((a, b) => b.lenSq - a.lenSq);
      let roundSplits = 0;
      for (let i = 0; i < longEdges.length; i++) {
        if (this._activeTriCount >= maxTriangles || totalSplits >= maxSplits) break;
        const { u, v } = longEdges[i];
        if (this.edgeDistSq(u, v) <= lMaxSq) continue;
        const m = this.splitEdge(u, v, params);
        if (m >= 0) {
          regionVertices.add(m);
          activeRegion.add(m);
          totalSplits++;
          roundSplits++;
        }
      }
      if (roundSplits === 0) break;
    }

    // 2. Shortest-edge-first collapsing (on compressed / pinched edges < L_min)
    let totalCollapses = 0;
    const edgesForCollapse = this.collectLocalEdges(regionVertices);
    const shortEdges: { u: number; v: number; lenSq: number }[] = [];
    for (let i = 0; i < edgesForCollapse.length; i++) {
      const [u, v] = edgesForCollapse[i];
      if (!regionVertices.has(u) && !regionVertices.has(v)) continue;
      const lenSq = this.edgeDistSq(u, v);
      if (lenSq < lMinSq) {
        shortEdges.push({ u, v, lenSq });
      }
    }
    shortEdges.sort((a, b) => a.lenSq - b.lenSq);

    for (let i = 0; i < shortEdges.length; i++) {
      if (totalCollapses >= maxCollapses || this._activeTriCount <= 32) break;
      const { u, v } = shortEdges[i];
      if (!this.vertActive[u] || !this.vertActive[v]) continue;
      if (this.edgeDistSq(u, v) >= lMinSq) continue;
      const kept = this.collapseEdge(u, v, lMaxSq, params);
      if (kept >= 0) {
        activeRegion.add(kept);
        totalCollapses++;
      }
    }

    // 3. Delaunay / minimum-angle edge flipping to remove slivers
    let totalFlips = 0;
    const maxDiagSq = lMaxSq * 1.25;
    for (let pass = 0; pass < 2; pass++) {
      const edges = this.collectLocalEdges(activeRegion);
      let passFlips = 0;
      for (let i = 0; i < edges.length; i++) {
        const [u, v] = edges[i];
        if (!this.vertActive[u] || !this.vertActive[v]) continue;
        if (this.flipEdge(u, v, maxDiagSq)) {
          passFlips++;
          totalFlips++;
        }
      }
      if (passFlips === 0) break;
    }

    // 4. Local tangential relaxation (slides vertices along tangent plane toward equilateral shapes)
    const relaxStrength = Math.max(0, Math.min(0.45, params.relaxStrength ?? 0.22));
    if (relaxStrength > 1e-4) {
      this.recomputeNormals(activeRegion);
      const relaxCandidates = Array.from(regionVertices).filter((v) => this.vertActive[v]);
      const nextOffsets = new Map<number, [number, number, number]>();

      for (let i = 0; i < relaxCandidates.length; i++) {
        const v = relaxCandidates[i];
        const nbrs = this.getNeighbors(v);
        if (nbrs.length < 3) continue;
        let cx = 0,
          cy = 0,
          cz = 0;
        for (let j = 0; j < nbrs.length; j++) {
          const n3 = nbrs[j] * 3;
          cx += this.pos[n3];
          cy += this.pos[n3 + 1];
          cz += this.pos[n3 + 2];
        }
        const inv = 1 / nbrs.length;
        const v3 = v * 3;
        const dx = cx * inv - this.pos[v3];
        const dy = cy * inv - this.pos[v3 + 1];
        const dz = cz * inv - this.pos[v3 + 2];

        const nx = this.norm[v3];
        const ny = this.norm[v3 + 1];
        const nz = this.norm[v3 + 2];
        const dotN = dx * nx + dy * ny + dz * nz;

        // Strictly tangential displacement (preserves volume & sculpted profile)
        let tx = (dx - dotN * nx) * relaxStrength;
        let ty = (dy - dotN * ny) * relaxStrength;
        let tz = (dz - dotN * nz) * relaxStrength;

        if (params.symmetryX && Math.abs(this.pos[v3]) < SYM_PLANE_EPS) tx = 0;
        if (params.symmetryY && Math.abs(this.pos[v3 + 1]) < SYM_PLANE_EPS) ty = 0;
        if (params.symmetryZ && Math.abs(this.pos[v3 + 2]) < SYM_PLANE_EPS) tz = 0;

        nextOffsets.set(v, [tx, ty, tz]);
      }

      for (const [v, [ox, oy, oz]] of nextOffsets) {
        const v3 = v * 3;
        this.pos[v3] += ox;
        this.pos[v3 + 1] += oy;
        this.pos[v3 + 2] += oz;
      }
    }

    // 5. Refresh smooth normals on affected region + 1-ring & sync spatial grid
    this.recomputeNormals(activeRegion);
    if (this.gridCells) {
      this.updateVerticesInGrid(activeRegion);
    }

    return {
      splits: totalSplits,
      collapses: totalCollapses,
      flips: totalFlips,
      activeTriangles: this._activeTriCount,
      activeVertices: this._activeVertCount,
    };
  }

  /**
   * Compacts active vertices and triangles into reusable growable Float32Array + Uint32Array buffers
   * (with 1.5x growth headroom) so live GPU uploads avoid per-frame reallocations.
   */
  exportCompactBuffersInto(
    existingVertices?: Float32Array,
    existingNormals?: Float32Array,
    existingIndices?: Uint32Array
  ): {
    vertices: Float32Array;
    normals: Float32Array;
    indices: Uint32Array;
    vertexCount: number;
    indexCount: number;
    reallocated: boolean;
  } {
    const vLimit = this.vertActive.length;
    if (this._compactMapBuf.length < vLimit) {
      this._compactMapBuf = new Int32Array(Math.max(vLimit, 256));
    }
    const oldToCompact = this._compactMapBuf;
    let compactVCount = 0;
    for (let v = 0; v < vLimit; v++) {
      if (this.vertActive[v]) {
        oldToCompact[v] = compactVCount++;
      } else {
        oldToCompact[v] = -1;
      }
    }

    const neededVertFloats = compactVCount * 3;
    const neededIndices = this._activeTriCount * 3;
    let reallocated = false;

    let vertices = existingVertices;
    let normals = existingNormals;
    if (!vertices || !normals || vertices.length < neededVertFloats || normals.length < neededVertFloats) {
      const cap = Math.max(neededVertFloats, Math.ceil(neededVertFloats * 1.5));
      vertices = new Float32Array(cap);
      normals = new Float32Array(cap);
      reallocated = true;
    }

    let indices = existingIndices;
    if (!indices || indices.length < neededIndices) {
      const cap = Math.max(neededIndices, Math.ceil(neededIndices * 1.5));
      indices = new Uint32Array(cap);
      reallocated = true;
    }

    for (let v = 0; v < vLimit; v++) {
      const cv = oldToCompact[v];
      if (cv < 0) continue;
      const v3 = v * 3;
      const c3 = cv * 3;
      vertices[c3] = this.pos[v3];
      vertices[c3 + 1] = this.pos[v3 + 1];
      vertices[c3 + 2] = this.pos[v3 + 2];
      normals[c3] = this.norm[v3];
      normals[c3 + 1] = this.norm[v3 + 1];
      normals[c3 + 2] = this.norm[v3 + 2];
    }

    let tOut = 0;
    for (let t = 0; t < this.triActive.length; t++) {
      if (!this.triActive[t]) continue;
      const t3 = t * 3;
      const a = oldToCompact[this.tris[t3]];
      const b = oldToCompact[this.tris[t3 + 1]];
      const c = oldToCompact[this.tris[t3 + 2]];
      if (a >= 0 && b >= 0 && c >= 0 && a !== b && b !== c && c !== a) {
        indices[tOut++] = a;
        indices[tOut++] = b;
        indices[tOut++] = c;
      }
    }

    return {
      vertices,
      normals,
      indices,
      vertexCount: compactVCount,
      indexCount: tOut,
      reallocated,
    };
  }

  /**
   * Compacts active vertices and triangles into exact-sized dense Float32Array + Uint32Array buffers
   * ready for final `MeshGeometryData` / `computeMeshMetrics`.
   */
  exportCompactBuffers(): {
    vertices: Float32Array;
    normals: Float32Array;
    indices: Uint32Array;
  } {
    const exactVerts = new Float32Array(this._activeVertCount * 3);
    const exactNorms = new Float32Array(this._activeVertCount * 3);
    const exactIdx = new Uint32Array(this._activeTriCount * 3);
    const res = this.exportCompactBuffersInto(exactVerts, exactNorms, exactIdx);
    return {
      vertices: res.vertices.subarray(0, res.vertexCount * 3),
      normals: res.normals.subarray(0, res.vertexCount * 3),
      indices: res.indices.subarray(0, res.indexCount),
    };
  }

  /**
   * Builds unique triangle edge line segment coordinates into a reusable growable buffer
   * using numeric edge keys (zero string allocations).
   */
  exportWireframeEdgePositionsInto(existing?: Float32Array): {
    positions: Float32Array;
    vertexCount: number;
    reallocated: boolean;
  } {
    const seen = this._edgeSeenSet;
    seen.clear();
    const maxSegments = Math.max(1, Math.ceil(this._activeTriCount * 1.6) + 64);
    const neededCap = maxSegments * 6;
    let out = existing;
    let reallocated = false;
    if (!out || out.length < neededCap) {
      out = new Float32Array(Math.ceil(neededCap * 1.35));
      reallocated = true;
    }

    let writeIdx = 0;
    const tris = this.tris;
    const pos = this.pos;

    for (let t = 0; t < this.triActive.length; t++) {
      if (!this.triActive[t]) continue;
      const t3 = t * 3;
      const a = tris[t3];
      const b = tris[t3 + 1];
      const c = tris[t3 + 2];

      const k0 = a < b ? a * EDGE_STRIDE + b : b * EDGE_STRIDE + a;
      if (!seen.has(k0)) {
        seen.add(k0);
        const u3 = a * 3;
        const v3 = b * 3;
        out[writeIdx++] = pos[u3];
        out[writeIdx++] = pos[u3 + 1];
        out[writeIdx++] = pos[u3 + 2];
        out[writeIdx++] = pos[v3];
        out[writeIdx++] = pos[v3 + 1];
        out[writeIdx++] = pos[v3 + 2];
      }

      const k1 = b < c ? b * EDGE_STRIDE + c : c * EDGE_STRIDE + b;
      if (!seen.has(k1)) {
        seen.add(k1);
        const u3 = b * 3;
        const v3 = c * 3;
        out[writeIdx++] = pos[u3];
        out[writeIdx++] = pos[u3 + 1];
        out[writeIdx++] = pos[u3 + 2];
        out[writeIdx++] = pos[v3];
        out[writeIdx++] = pos[v3 + 1];
        out[writeIdx++] = pos[v3 + 2];
      }

      const k2 = c < a ? c * EDGE_STRIDE + a : a * EDGE_STRIDE + c;
      if (!seen.has(k2)) {
        seen.add(k2);
        const u3 = c * 3;
        const v3 = a * 3;
        out[writeIdx++] = pos[u3];
        out[writeIdx++] = pos[u3 + 1];
        out[writeIdx++] = pos[u3 + 2];
        out[writeIdx++] = pos[v3];
        out[writeIdx++] = pos[v3 + 1];
        out[writeIdx++] = pos[v3 + 2];
      }
    }

    return {
      positions: out,
      vertexCount: writeIdx / 3,
      reallocated,
    };
  }

  exportWireframeEdgePositions(): Float32Array {
    const res = this.exportWireframeEdgePositionsInto();
    return res.positions.subarray(0, res.vertexCount * 3);
  }
}
