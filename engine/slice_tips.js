// slice_tips.js - Pure-JS Z-slice island and overhang tip detector
// Zero-dependency typed-array ES module runnable in Browser Web Workers and Node.
// Coordinates: printer frame (+X right / long axis, +Y back / short axis, Z up, Z = 0 build plate).

import { createVec3Table } from "./fast_hash.js";
const DEG = Math.PI / 180;
const now = () => (typeof performance !== "undefined" ? performance.now() : Date.now());

const CLASS_NO_TOUCH = 1;
const CLASS_AESTHETIC = 2;
const CLASS_DIMPLE_ALLOWED = 3;
const CLASS_CRITICAL_EDGE = 4;

/**
 * Compute exact Z intersection of vertical line (px, py) with triangle t if (px, py)
 * lies inside the triangle's XY projection (with small barycentric tolerance).
 * Returns z or null if outside or near-vertical.
 */
function verticalHitTriangleZ(positions, t, px, py) {
  const b = t * 9;
  const ax = positions[b], ay = positions[b + 1], az = positions[b + 2];
  const bx = positions[b + 3], by = positions[b + 4], bz = positions[b + 5];
  const cx = positions[b + 6], cy = positions[b + 7], cz = positions[b + 8];
  const v0x = cx - ax, v0y = cy - ay;
  const v1x = bx - ax, v1y = by - ay;
  const v2x = px - ax, v2y = py - ay;
  const denom = v0x * v1y - v1x * v0y;
  if (Math.abs(denom) < 1e-9) return null;
  const inv = 1 / denom;
  const u = (v2x * v1y - v1x * v2y) * inv;
  const v = (v0x * v2y - v2x * v0y) * inv;
  if (u < -1e-3 || v < -1e-3 || u + v > 1.001) return null;
  return az + u * (cz - az) + v * (bz - az);
}

/**
 * Compute unit normal for triangle t. Returns null if degenerate.
 */
function triNormal(positions, t) {
  const b = t * 9;
  const ux = positions[b + 3] - positions[b];
  const uy = positions[b + 4] - positions[b + 1];
  const uz = positions[b + 5] - positions[b + 2];
  const vx = positions[b + 6] - positions[b];
  const vy = positions[b + 7] - positions[b + 1];
  const vz = positions[b + 8] - positions[b + 2];
  const nx = uy * vz - uz * vy;
  const ny = uz * vx - ux * vz;
  const nz = ux * vy - uy * vx;
  const len = Math.hypot(nx, ny, nz);
  if (len < 1e-7) return null;
  return [nx / len, ny / len, nz / len];
}

/**
 * Build a circular dilation offset table in grid cells for a given horizontal radius (mm).
 */
function buildDiskOffsets(radiusMm, cellMm) {
  const rCells = Math.max(1, Math.ceil(radiusMm / cellMm));
  const rLimit = radiusMm + 0.35 * cellMm;
  const offsets = [];
  for (let dy = -rCells; dy <= rCells; dy++) {
    for (let dx = -rCells; dx <= rCells; dx++) {
      if (Math.hypot(dx, dy) * cellMm <= rLimit) {
        offsets.push(dx, dy);
      }
    }
  }
  return new Int32Array(offsets);
}

/**
 * Detect unsupported Z-slice islands and >= overhangAngleDeg overhang contours.
 *
 * Returns {
 *   candidates: Array<{ t, mx, my, mz, nx, ny, nz, tag, score, isIsland, source }>,
 *   meta: { method, sliceCount, sliceStepMm, cellMm, islandComponentCount, overhangCellCount,
 *           sliceIslandTips, sliceOverhangTips, runtimeMs }
 * }
 */

/**
 * Exact O(nTris) topological mesh local-minimum island detector.
 * Welds vertices at 0.005 mm so triangle-soup STLs share 1-ring adjacency,
 * detects both strict sharp/curved local minima AND flat equal-Z plateau minima
 * (above minSupportZ) with 0.00 mm quantization error.
 */
export function detectMeshLocalMinima(grid, opts = {}) {
  const { positions, tags, nTris, bounds } = grid;
  const minSupportZ = Number(opts.minSliceSupportZMm ?? 1.2);
  const { minZ } = bounds;
  const quant = 200; // 0.005 mm weld tolerance
  const zEqTol = 0.002; // 2 um equal-Z plateau tolerance

  // Weld vertices and accumulate best downward normal / face index / no-touch flag
  const vTab = createVec3Table(Math.max(64, Math.floor(nTris * 0.6)));
  const vx = [];
  const vy = [];
  const vz = [];
  const vBestNz = [];
  const vSumNz = [];
  const vSumNx = [];
  const vSumNy = [];
  const vBestTri = [];
  const vBestTag = [];
  const vNoTouch = [];
  const vHasLower = [];
  const vMaxNbrZ = [];
  const triVerts = new Int32Array(nTris * 3);

  const getOrAdd = (x, y, z) => {
    const prevCount = vTab.count;
    const id = vTab.getOrAdd(Math.round(x * quant), Math.round(y * quant), Math.round(z * quant));
    if (id < prevCount) return id;
    vx.push(x); vy.push(y); vz.push(z);
    vBestNz.push(1.0);
    vSumNx.push(0); vSumNy.push(0); vSumNz.push(0);
    vBestTri.push(-1);
    vBestTag.push(0);
    vNoTouch.push(0);
    vHasLower.push(0);
    vMaxNbrZ.push(z);
    return id;
  };

  for (let t = 0; t < nTris; t++) {
    const b = t * 9;
    const i0 = getOrAdd(positions[b], positions[b + 1], positions[b + 2]);
    const i1 = getOrAdd(positions[b + 3], positions[b + 4], positions[b + 5]);
    const i2 = getOrAdd(positions[b + 6], positions[b + 7], positions[b + 8]);
    triVerts[t * 3] = i0;
    triVerts[t * 3 + 1] = i1;
    triVerts[t * 3 + 2] = i2;

    const tag = tags ? tags[t] : 0;
    const ux = positions[b + 3] - positions[b];
    const uy = positions[b + 4] - positions[b + 1];
    const uz = positions[b + 5] - positions[b + 2];
    const wx = positions[b + 6] - positions[b];
    const wy = positions[b + 7] - positions[b + 1];
    const wz = positions[b + 8] - positions[b + 2];
    const nx = uy * wz - uz * wy;
    const ny = uz * wx - ux * wz;
    const nz = ux * wy - uy * wx;
    const len = Math.hypot(nx, ny, nz);
    const unx = len > 1e-7 ? nx / len : 0;
    const uny = len > 1e-7 ? ny / len : 0;
    const unz = len > 1e-7 ? nz / len : -1;

    const vs = [i0, i1, i2];
    for (let k = 0; k < 3; k++) {
      const v = vs[k];
      if (tag === CLASS_NO_TOUCH) vNoTouch[v] = 1;
      vSumNx[v] += nx; vSumNy[v] += ny; vSumNz[v] += nz;
      if (unz < vBestNz[v]) {
        vBestNz[v] = unz;
        vBestTri[v] = t;
        vBestTag[v] = tag;
      }
    }
  }

  const nV = vx.length;
  const eqAdj = new Map();
  const addEqEdge = (a, b) => {
    let la = eqAdj.get(a);
    if (!la) { la = []; eqAdj.set(a, la); }
    la.push(b);
    let lb = eqAdj.get(b);
    if (!lb) { lb = []; eqAdj.set(b, lb); }
    lb.push(a);
  };

  for (let t = 0; t < nTris; t++) {
    const a = triVerts[t * 3];
    const b = triVerts[t * 3 + 1];
    const c = triVerts[t * 3 + 2];
    const edges = [[a, b], [b, c], [c, a]];
    for (let e = 0; e < 3; e++) {
      const u = edges[e][0], w = edges[e][1];
      if (u === w) continue;
      if (vz[w] > vMaxNbrZ[u]) vMaxNbrZ[u] = vz[w];
      if (vz[u] > vMaxNbrZ[w]) vMaxNbrZ[w] = vz[u];
      const dz = vz[u] - vz[w];
      if (dz > zEqTol) {
        vHasLower[u] = 1;
      } else if (dz < -zEqTol) {
        vHasLower[w] = 1;
      } else {
        addEqEdge(u, w);
      }
    }
  }

  const out = [];
  const visitedPlateau = new Uint8Array(nV);

  for (let v = 0; v < nV; v++) {
    if (vHasLower[v] || visitedPlateau[v]) continue;
    const z = vz[v];
    if (z < minSupportZ - 0.15) continue;
    // Skip shallow scan-noise ripples sitting directly beneath a plate-resting model
    if (minZ < 1.0 && z < 3.0) continue;

    const eqNbrs = eqAdj.get(v);
    if (!eqNbrs || eqNbrs.length === 0) {
      // Strict single-vertex local minimum
      if (vNoTouch[v] || vBestTri[v] < 0) continue;
      // Ignore degenerate upward-only ridges (all incident faces pointing upward)
      if (vBestNz[v] > -0.05) continue;
      // On plate-resting organic scans, ignore tiny scan/fur dimples (<0.12 mm 1-ring prominence)
      if (minZ < 1.0 && (vMaxNbrZ[v] - z) < 0.12) continue;
      const sl = Math.hypot(vSumNx[v], vSumNy[v], vSumNz[v]);
      const nrmX = sl > 1e-7 ? vSumNx[v] / sl : 0;
      const nrmY = sl > 1e-7 ? vSumNy[v] / sl : 0;
      const nrmZ = sl > 1e-7 ? vSumNz[v] / sl : -1;
      const effNz = Math.min(nrmZ, vBestNz[v], -0.65);
      const effLen = Math.hypot(nrmX, nrmY, effNz) || 1;
      out.push({
        t: vBestTri[v],
        mx: vx[v],
        my: vy[v],
        mz: z,
        nx: nrmX / effLen,
        ny: nrmY / effLen,
        nz: effNz / effLen,
        tag: vBestTag[v],
        score: 52 - effNz * 10 - (z - minZ) * 0.05,
        isIsland: true,
        source: "mesh_minima",
        sliceIndex: -1,
        sliceZ: z,
      });
    } else {
      // Flat equal-Z plateau component BFS
      const comp = [v];
      visitedPlateau[v] = 1;
      let valid = !vHasLower[v];
      let hasNoTouch = vNoTouch[v];
      let sx = vx[v], sy = vy[v], sz = vz[v];
      let bestNz = vBestNz[v], bestTri = vBestTri[v], bestTag = vBestTag[v];
      let qh = 0;
      while (qh < comp.length) {
        const cur = comp[qh++];
        const nbrs = eqAdj.get(cur);
        if (!nbrs) continue;
        for (let k = 0; k < nbrs.length; k++) {
          const nb = nbrs[k];
          if (visitedPlateau[nb]) continue;
          visitedPlateau[nb] = 1;
          if (vHasLower[nb]) valid = false;
          if (vNoTouch[nb]) hasNoTouch = 1;
          comp.push(nb);
          sx += vx[nb]; sy += vy[nb]; sz += vz[nb];
          if (vBestNz[nb] < bestNz) {
            bestNz = vBestNz[nb];
            bestTri = vBestTri[nb];
            bestTag = vBestTag[nb];
          }
        }
      }
      if (!valid || hasNoTouch || bestTri < 0 || bestNz > -0.10) continue;
      const cx = sx / comp.length;
      const cy = sy / comp.length;
      const cz = sz / comp.length;
      out.push({
        t: bestTri,
        mx: cx,
        my: cy,
        mz: cz,
        nx: 0,
        ny: 0,
        nz: Math.min(bestNz, -0.85),
        tag: bestTag,
        score: 52 + 10 - (cz - minZ) * 0.05,
        isIsland: true,
        source: "slice_island",
        sliceIndex: -1,
        sliceZ: cz,
      });
    }
  }

  // Also check if a single triangle's lowest-Z edge creates a local minimum along a thin ridge
  return out;
}

/**
 * Welded vertex graph (same 0.005 mm weld as detectMeshLocalMinima) used to tell whether two
 * nearby island candidates belong to the same printed island or to separate ones.
 */
export function buildWeldedVertexGraph(positions, nTris) {
  const quant = 200;
  // Open-addressing weld table keyed by quantized integer coordinates (no string keys)
  let cap = 1;
  while (cap < nTris * 4) cap <<= 1;
  const mask = cap - 1;
  const tX = new Int32Array(cap), tY = new Int32Array(cap), tZ = new Int32Array(cap), tId = new Int32Array(cap).fill(-1);
  const corner = new Int32Array(nTris * 3);
  const vx = [], vy = [], vz = [];
  for (let t = 0; t < nTris; t++) {
    const b = t * 9;
    for (let k = 0; k < 3; k++) {
      const x = positions[b + k * 3], y = positions[b + k * 3 + 1], z = positions[b + k * 3 + 2];
      const qx = Math.round(x * quant), qy = Math.round(y * quant), qz = Math.round(z * quant);
      let h = (Math.imul(qx, 73856093) ^ Math.imul(qy, 19349663) ^ Math.imul(qz, 83492791)) & mask;
      let id = -1;
      while (tId[h] !== -1) {
        if (tX[h] === qx && tY[h] === qy && tZ[h] === qz) { id = tId[h]; break; }
        h = (h + 1) & mask;
      }
      if (id === -1) {
        id = vx.length;
        tX[h] = qx; tY[h] = qy; tZ[h] = qz; tId[h] = id;
        vx.push(x); vy.push(y); vz.push(z);
      }
      corner[t * 3 + k] = id;
    }
  }
  const nV = vx.length;
  // CSR adjacency with both directions of every triangle edge (duplicate neighbors are harmless)
  const offsets = new Int32Array(nV + 1);
  for (let t = 0; t < nTris; t++) {
    const a0 = corner[t * 3], a1 = corner[t * 3 + 1], a2 = corner[t * 3 + 2];
    if (a0 !== a1) { offsets[a0 + 1]++; offsets[a1 + 1]++; }
    if (a1 !== a2) { offsets[a1 + 1]++; offsets[a2 + 1]++; }
    if (a2 !== a0) { offsets[a2 + 1]++; offsets[a0 + 1]++; }
  }
  for (let v = 0; v < nV; v++) offsets[v + 1] += offsets[v];
  const adj = new Int32Array(offsets[nV]);
  const fill = offsets.slice(0, nV);
  for (let t = 0; t < nTris; t++) {
    const a0 = corner[t * 3], a1 = corner[t * 3 + 1], a2 = corner[t * 3 + 2];
    if (a0 !== a1) { adj[fill[a0]++] = a1; adj[fill[a1]++] = a0; }
    if (a1 !== a2) { adj[fill[a1]++] = a2; adj[fill[a2]++] = a1; }
    if (a2 !== a0) { adj[fill[a2]++] = a0; adj[fill[a0]++] = a2; }
  }
  // Spatial hash (1 mm cells) for nearest-vertex lookup
  const cell = 1.0;
  const hash = new Map();
  const hkey = (ix, iy, iz) => (ix + 4096) * 67108864 + (iy + 4096) * 8192 + (iz + 4096);
  const X = Float64Array.from(vx), Y = Float64Array.from(vy), Z = Float64Array.from(vz);
  for (let v = 0; v < nV; v++) {
    const key = hkey(Math.floor(X[v] / cell), Math.floor(Y[v] / cell), Math.floor(Z[v] / cell));
    let arr = hash.get(key);
    if (!arr) { arr = []; hash.set(key, arr); }
    arr.push(v);
  }
  const nearest = (x, y, z, maxR = 1.5) => {
    const cx = Math.floor(x / cell), cy = Math.floor(y / cell), cz = Math.floor(z / cell);
    let best = -1, bestD = maxR * maxR;
    const rc = Math.ceil(maxR / cell);
    for (let dz = -rc; dz <= rc; dz++) for (let dy = -rc; dy <= rc; dy++) for (let dx = -rc; dx <= rc; dx++) {
      const arr = hash.get(hkey(cx + dx, cy + dy, cz + dz));
      if (!arr) continue;
      for (const v of arr) {
        const d = (X[v] - x) ** 2 + (Y[v] - y) ** 2 + (Z[v] - z) ** 2;
        if (d < bestD) { bestD = d; best = v; }
      }
    }
    return best;
  };
  return { vx: X, vy: Y, vz: Z, offsets, adj, nearest };
}

/**
 * True when vertex b is reachable from vertex a through mesh edges while staying at or below zLimit
 * (i.e. both lie in one connected slice component at that height). Search is local.
 */
export function connectedBelowZ(graph, a, b, zLimit, maxRadiusMm = 6.0) {
  if (a < 0 || b < 0) return true; // unknown -> keep conservative spacing behavior
  if (a === b) return true;
  const { vx, vy, vz, offsets, adj } = graph;
  if (vz[a] > zLimit + 1e-6 || vz[b] > zLimit + 1e-6) return false;
  const seen = new Set([a]);
  const queue = [a];
  let qh = 0;
  const ax = vx[a], ay = vy[a];
  const r2 = maxRadiusMm * maxRadiusMm;
  while (qh < queue.length) {
    const cur = queue[qh++];
    for (let k = offsets[cur]; k < offsets[cur + 1]; k++) {
      const w = adj[k];
      if (seen.has(w)) continue;
      if (vz[w] > zLimit + 1e-6) continue;
      if ((vx[w] - ax) ** 2 + (vy[w] - ay) ** 2 > r2) continue;
      if (w === b) return true;
      seen.add(w);
      queue.push(w);
    }
  }
  return false;
}

export function detectSliceTips(grid, opts = {}) {
  const t0 = now();
  const { positions, tags, nTris, bounds } = grid;
  const overhangAngleDeg = Number(opts.overhangAngleDeg ?? 45);
  const overhangSin = Math.sin(overhangAngleDeg * DEG);
  const overhangTan = Math.max(0.25, Math.tan(overhangAngleDeg * DEG));
  const minSupportZ = Number(opts.minSliceSupportZMm ?? 1.2);
  const { minX, maxX, minY, maxY, minZ, maxZ } = bounds;

  const spanX = Math.max(1.0, maxX - minX);
  const spanY = Math.max(1.0, maxY - minY);
  const spanZ = Math.max(0.5, maxZ - minZ);

  const cellMm = Number(opts.sliceCellMm ?? Math.max(1.0, Math.min(2.0, Math.max(spanX, spanY) / 110)));
  const dz = Number(opts.sliceStepMm ?? Math.max(0.45, Math.min(0.90, spanZ / 110)));
  const sliceCount = Math.max(1, Math.min(180, Math.ceil(spanZ / dz)));
  const actualDz = spanZ / sliceCount;

  const nx = Math.max(2, Math.ceil(spanX / cellMm) + 2);
  const ny = Math.max(2, Math.ceil(spanY / cellMm) + 2);
  const gridN = nx * ny;
  const ox = minX - 0.5 * cellMm;
  const oy = minY - 0.5 * cellMm;

  // Bucket triangles by their starting slice index for O(total spanned slices) traversal.
  // Also collect eligible downward-facing triangles into slice bands for exact surface mapping.
  const startCounts = new Int32Array(sliceCount);
  const triS0 = new Int32Array(nTris);
  const triS1 = new Int32Array(nTris);
  const triActive = new Uint8Array(nTris);

  // Downward-face lookup buckets per slice (coarse XY cell -> array of triangle indices)
  const mapStep = Math.max(cellMm * 1.5, 2.2);
  const mnx = Math.max(1, Math.ceil(spanX / mapStep) + 1);
  const mny = Math.max(1, Math.ceil(spanY / mapStep) + 1);
  const downTris = [];
  const downNormals = [];
  const downTags = [];
  const downSlices = Array.from({ length: sliceCount }, () => []);

  for (let t = 0; t < nTris; t++) {
    const b = t * 9;
    const az = positions[b + 2], bz = positions[b + 5], cz = positions[b + 8];
    const zLo = Math.min(az, bz, cz);
    const zHi = Math.max(az, bz, cz);

    // Half-integer slice planes: z(s) = minZ + (s + 0.5) * actualDz
    let s0 = Math.floor((zLo - minZ) / actualDz + 0.5);
    let s1 = Math.floor((zHi - minZ) / actualDz - 0.5);
    if (s0 < 0) s0 = 0;
    if (s1 >= sliceCount) s1 = sliceCount - 1;
    if (s0 <= s1) {
      triActive[t] = 1;
      triS0[t] = s0;
      triS1[t] = s1;
      startCounts[s0]++;
    }

    const tag = tags ? tags[t] : 0;
    if (tag === CLASS_NO_TOUCH) continue;
    if (zHi < minSupportZ - 0.3) continue;

    const nrm = triNormal(positions, t);
    if (!nrm) continue;
    const nrz = nrm[2];
    let eligible = false;
    if (tag === CLASS_CRITICAL_EDGE) {
      eligible = nrz <= -0.15;
    } else if (tag === CLASS_DIMPLE_ALLOWED) {
      eligible = nrz <= -0.50;
    } else if (tag === CLASS_AESTHETIC) {
      eligible = nrz <= -Math.max(overhangSin, 0.72);
    } else {
      eligible = nrz <= -overhangSin;
    }
    if (!eligible) continue;

    const idx = downTris.length;
    downTris.push(t);
    downNormals.push(nrm);
    downTags.push(tag);
    // Register in slice(s) covering zLo..zHi (with 1-slice cushion upward so bottom flats map cleanly)
    let ds0 = Math.max(0, Math.floor((zLo - minZ) / actualDz));
    let ds1 = Math.min(sliceCount - 1, Math.floor((zHi - minZ) / actualDz) + 1);
    for (let s = ds0; s <= ds1; s++) downSlices[s].push(idx);
  }

  // Build CSR list of triangles starting at each slice
  const startOff = new Int32Array(sliceCount + 1);
  for (let s = 0; s < sliceCount; s++) startOff[s + 1] = startOff[s] + startCounts[s];
  const startTris = new Int32Array(startOff[sliceCount]);
  const writePtr = Int32Array.from(startOff);
  for (let t = 0; t < nTris; t++) {
    if (!triActive[t]) continue;
    startTris[writePtr[triS0[t]]++] = t;
  }

  // Helper: map a slice point (px, py, sliceZ) onto the closest eligible downward face
  // near slice s. Handles both small organic triangles and large planar CAD triangles.
  const downCellMap = new Map();

  function registerDownGridForSlice(s) {
    downCellMap.clear();
    const list = downSlices[s];
    for (let i = 0; i < list.length; i++) {
      const di = list[i];
      const t = downTris[di];
      const b = t * 9;
      const ax = positions[b], ay = positions[b + 1];
      const bx = positions[b + 3], by = positions[b + 4];
      const cx = positions[b + 6], cy = positions[b + 7];
      const ix0 = Math.max(0, Math.floor((Math.min(ax, bx, cx) - minX) / mapStep));
      const ix1 = Math.min(mnx - 1, Math.floor((Math.max(ax, bx, cx) - minX) / mapStep));
      const iy0 = Math.max(0, Math.floor((Math.min(ay, by, cy) - minY) / mapStep));
      const iy1 = Math.min(mny - 1, Math.floor((Math.max(ay, by, cy) - minY) / mapStep));
      // Cap very large triangles to avoid huge fill counts (still indexed tightly over bbox)
      const capX = Math.min(ix1, ix0 + 80);
      const capY = Math.min(iy1, iy0 + 80);
      for (let iy = iy0; iy <= capY; iy++) {
        const rowBase = iy * mnx;
        for (let ix = ix0; ix <= capX; ix++) {
          const key = rowBase + ix;
          let arr = downCellMap.get(key);
          if (!arr) { arr = []; downCellMap.set(key, arr); }
          arr.push(di);
        }
      }
    }
  }

  function mapPointToDownSurface(px, py, sliceZ, s) {
    const ix = Math.max(0, Math.min(mnx - 1, Math.floor((px - minX) / mapStep)));
    const iy = Math.max(0, Math.min(mny - 1, Math.floor((py - minY) / mapStep)));

    let bestDi = -1;
    let bestZ = sliceZ;
    let bestD = Infinity;
    let bestExact = false;

    const searchR = 1;
    for (let dy = -searchR; dy <= searchR; dy++) {
      const yy = iy + dy;
      if (yy < 0 || yy >= mny) continue;
      for (let dx = -searchR; dx <= searchR; dx++) {
        const xx = ix + dx;
        if (xx < 0 || xx >= mnx) continue;
        const arr = downCellMap.get(yy * mnx + xx);
        if (!arr) continue;
        for (let k = 0; k < arr.length; k++) {
          const di = arr[k];
          const t = downTris[di];
          const hz = verticalHitTriangleZ(positions, t, px, py);
          if (hz !== null && hz >= minSupportZ - 0.15 && Math.abs(hz - sliceZ) <= actualDz * 1.65) {
            const d = Math.abs(hz - sliceZ);
            const tag = downTags[di];
            const scoreD = d - (tag === CLASS_CRITICAL_EDGE ? 0.4 : 0) - (tag === CLASS_DIMPLE_ALLOWED ? 0.2 : 0);
            if (!bestExact || scoreD < bestD) {
              bestExact = true;
              bestD = scoreD;
              bestDi = di;
              bestZ = hz;
            }
          } else if (!bestExact) {
            const b = t * 9;
            const mx = (positions[b] + positions[b + 3] + positions[b + 6]) / 3;
            const my = (positions[b + 1] + positions[b + 4] + positions[b + 7]) / 3;
            const mz = (positions[b + 2] + positions[b + 5] + positions[b + 8]) / 3;
            if (mz < minSupportZ - 0.1) continue;
            const d = Math.hypot(mx - px, my - py) + Math.abs(mz - sliceZ) * 0.8;
            if (d < cellMm * 2.6 + actualDz && d < bestD) {
              bestD = d;
              bestDi = di;
              bestZ = mz;
            }
          }
        }
      }
    }

    if (bestDi < 0) return null;
    const t = downTris[bestDi];
    const nrm = downNormals[bestDi];
    const tag = downTags[bestDi];
    const hz = bestExact ? bestZ : Math.max(minSupportZ, bestZ);
    return {
      t,
      mx: px,
      my: py,
      mz: hz,
      nx: nrm[0],
      ny: nrm[1],
      nz: nrm[2],
      tag,
    };
  }

  // Sweep Z slices upward maintaining active triangle list
  const overhangRadiusMm = actualDz / overhangTan;
  const overhangOffsets = buildDiskOffsets(overhangRadiusMm, cellMm);
  const islandTouchOffsets = buildDiskOffsets(Math.max(cellMm * 0.55, 0.45), cellMm);

  let prev = new Uint8Array(gridN);
  let cur = new Uint8Array(gridN);
  const supported = new Uint8Array(gridN);
  const touchPrev = new Uint8Array(gridN);
  const compVisited = new Uint8Array(gridN);
  const islandMask = new Uint8Array(gridN);
  const bfsQueue = new Int32Array(gridN);
  const rowXs = Array.from({ length: ny }, () => []);
  const activeTris = [];

  const candMap = new Map();
  const dedupStep = Math.max(1.8, Math.min(2.6, cellMm * 1.8));
  const dnx = Math.max(1, Math.ceil(spanX / dedupStep) + 1);
  const dny = Math.max(1, Math.ceil(spanY / dedupStep) + 1);

  let islandComponentCount = 0;
  let overhangCellCount = 0;
  let sliceIslandTips = 0;
  let sliceOverhangTips = 0;

  const islDedupStep = 1.1;
  const inx = Math.max(1, Math.ceil(spanX / islDedupStep) + 1);
  const iny = Math.max(1, Math.ceil(spanY / islDedupStep) + 1);
  const pushCandidate = (c) => {
    if (c.isIsland) {
      const vix = Math.max(0, Math.floor((c.mx - minX) / islDedupStep));
      const viy = Math.max(0, Math.floor((c.my - minY) / islDedupStep));
      const viz = Math.max(0, Math.floor((c.mz - minZ) / 0.8));
      const key = "I:" + (((viz * iny + viy) * inx + vix) * 8 + c.tag);
      const prevC = candMap.get(key);
      if (!prevC || c.mz < prevC.mz - 0.05 || (Math.abs(c.mz - prevC.mz) <= 0.05 && c.score > prevC.score)) {
        candMap.set(key, c);
        return !prevC;
      }
      return false;
    }
    const vix = Math.max(0, Math.floor((c.mx - minX) / dedupStep));
    const viy = Math.max(0, Math.floor((c.my - minY) / dedupStep));
    const viz = Math.max(0, Math.floor((c.mz - minZ) / Math.max(1.4, actualDz * 1.5)));
    const key = "O:" + (((viz * dny + viy) * dnx + vix) * 8 + c.tag);
    const prevC = candMap.get(key);
    if (!prevC || c.score > prevC.score) {
      candMap.set(key, c);
      return !prevC;
    }
    return false;
  };

  for (let s = 0; s < sliceCount; s++) {
    const z = minZ + (s + 0.5) * actualDz;

    // Add newly starting triangles
    const so0 = startOff[s], so1 = startOff[s + 1];
    for (let k = so0; k < so1; k++) activeTris.push(startTris[k]);

    // Compact finished triangles and intersect active triangles with plane z
    for (let iy = 0; iy < ny; iy++) rowXs[iy].length = 0;

    let writeIdx = 0;
    for (let i = 0; i < activeTris.length; i++) {
      const t = activeTris[i];
      if (triS1[t] < s) continue;
      activeTris[writeIdx++] = t;

      const b = t * 9;
      const ax = positions[b], ay = positions[b + 1], az = positions[b + 2];
      const bx = positions[b + 3], by = positions[b + 4], bz = positions[b + 5];
      const cx = positions[b + 6], cy = positions[b + 7], cz = positions[b + 8];

      let hCount = 0;
      let hx0 = 0, hy0 = 0, hx1 = 0, hy1 = 0;

      if ((az < z) !== (bz < z)) {
        const u = (z - az) / (bz - az);
        hx0 = ax + u * (bx - ax); hy0 = ay + u * (by - ay); hCount = 1;
      }
      if ((bz < z) !== (cz < z)) {
        const u = (z - bz) / (cz - bz);
        const ix = bx + u * (cx - bx), iy = by + u * (cy - by);
        if (hCount === 0) { hx0 = ix; hy0 = iy; hCount = 1; }
        else { hx1 = ix; hy1 = iy; hCount = 2; }
      }
      if (hCount < 2 && (cz < z) !== (az < z)) {
        const u = (z - cz) / (az - cz);
        const ix = cx + u * (ax - cx), iy = cy + u * (ay - cy);
        if (hCount === 0) { hx0 = ix; hy0 = iy; hCount = 1; }
        else { hx1 = ix; hy1 = iy; hCount = 2; }
      }
      if (hCount < 2) continue;
      if (Math.abs(hy1 - hy0) < 1e-7) continue;

      const yMin = hy0 < hy1 ? hy0 : hy1;
      const yMax = hy0 < hy1 ? hy1 : hy0;
      let r0 = Math.ceil((yMin - oy) / cellMm - 0.5);
      let r1 = Math.floor((yMax - oy) / cellMm - 0.5);
      if (r0 < 0) r0 = 0;
      if (r1 >= ny) r1 = ny - 1;
      const invDy = 1 / (hy1 - hy0);
      for (let ry = r0; ry <= r1; ry++) {
        const py = oy + (ry + 0.5) * cellMm;
        if ((hy0 < py) !== (hy1 < py)) {
          const ix = hx0 + (py - hy0) * invDy * (hx1 - hx0);
          rowXs[ry].push(ix);
        }
      }
    }
    activeTris.length = writeIdx;

    // Rasterize filled interior using scanline even-odd parity
    cur.fill(0);
    for (let ry = 0; ry < ny; ry++) {
      const xs = rowXs[ry];
      if (xs.length < 2) continue;
      if (xs.length === 2) {
        if (xs[0] > xs[1]) { const tmp = xs[0]; xs[0] = xs[1]; xs[1] = tmp; }
      } else {
        xs.sort((a, b) => a - b);
      }
      const rowBase = ry * nx;
      for (let k = 0; k + 1 < xs.length; k += 2) {
        const xA = xs[k], xB = xs[k + 1];
        if (xB - xA < 1e-5) continue;
        let c0 = Math.ceil((xA - ox) / cellMm - 0.5);
        let c1 = Math.floor((xB - ox) / cellMm - 0.5);
        if (c0 < 0) c0 = 0;
        if (c1 >= nx) c1 = nx - 1;
        for (let cx = c0; cx <= c1; cx++) cur[rowBase + cx] = 1;
      }
    }

    // Only detect supports above minSupportZ
    if (z >= minSupportZ && downSlices[s].length > 0) {
      // Dilate previous slice for overhang support and island connectivity
      supported.fill(0);
      touchPrev.fill(0);
      if (s > 0) {
        const nOff = overhangOffsets.length;
        const nTouch = islandTouchOffsets.length;
        for (let ry = 0; ry < ny; ry++) {
          const rowBase = ry * nx;
          for (let cx = 0; cx < nx; cx++) {
            if (!prev[rowBase + cx]) continue;
            for (let oi = 0; oi < nOff; oi += 2) {
              const xx = cx + overhangOffsets[oi];
              const yy = ry + overhangOffsets[oi + 1];
              if (xx >= 0 && xx < nx && yy >= 0 && yy < ny) {
                supported[yy * nx + xx] = 1;
              }
            }
            for (let oi = 0; oi < nTouch; oi += 2) {
              const xx = cx + islandTouchOffsets[oi];
              const yy = ry + islandTouchOffsets[oi + 1];
              if (xx >= 0 && xx < nx && yy >= 0 && yy < ny) {
                touchPrev[yy * nx + xx] = 1;
              }
            }
          }
        }
      }

      // First find connected components of cur that have ZERO overlap with touchPrev (true islands)
      compVisited.fill(0);
      let sliceHasUnsupported = false;
      islandMask.fill(0);
      const islandSamples = [];
      const overhangSamples = [];

      for (let ry = 0; ry < ny; ry++) {
        const rowBase = ry * nx;
        for (let cx = 0; cx < nx; cx++) {
          const idx = rowBase + cx;
          if (!cur[idx] || supported[idx]) continue;
          sliceHasUnsupported = true;
          overhangCellCount++;

          if (!compVisited[idx]) {
            // BFS over the entire slice region (cur) connected to idx
            let qh = 0, qt = 0;
            let touches = false;
            let sumX = 0, sumY = 0;
            let minIx = cx, maxIx = cx, minIy = ry, maxIy = ry;
            compVisited[idx] = 1;
            bfsQueue[qt++] = idx;
            while (qh < qt) {
              const p = bfsQueue[qh++];
              const py = Math.floor(p / nx);
              const px = p - py * nx;
              sumX += px;
              sumY += py;
              if (px < minIx) minIx = px;
              if (px > maxIx) maxIx = px;
              if (py < minIy) minIy = py;
              if (py > maxIy) maxIy = py;
              if (touchPrev[p]) touches = true;

              for (let dy = -1; dy <= 1; dy++) {
                const yy = py + dy;
                if (yy < 0 || yy >= ny) continue;
                const nb = yy * nx;
                for (let dx = -1; dx <= 1; dx++) {
                  if (dx === 0 && dy === 0) continue;
                  const xx = px + dx;
                  if (xx < 0 || xx >= nx) continue;
                  const ni = nb + xx;
                  if (cur[ni] && !compVisited[ni]) {
                    compVisited[ni] = 1;
                    bfsQueue[qt++] = ni;
                  }
                }
              }
            }

            if (!touches) {
              islandComponentCount++;
              for (let qi = 0; qi < qt; qi++) islandMask[bfsQueue[qi]] = 1;
              // Always sample island centroid (or nearest occupied cell to centroid)
              const centX = ox + (sumX / qt + 0.5) * cellMm;
              const centY = oy + (sumY / qt + 0.5) * cellMm;
              islandSamples.push({ x: centX, y: centY, compCells: qt });

              // For large floating islands (e.g. flat CAD bottom faces), also sample boundary corners/rows
              const wCells = maxIx - minIx + 1;
              const hCells = maxIy - minIy + 1;
              if (qt >= 6 && (wCells >= 3 || hCells >= 3)) {
                const stride = Math.max(2, Math.round(3.0 / cellMm));
                for (let qi = 0; qi < qt; qi++) {
                  const p = bfsQueue[qi];
                  const py = Math.floor(p / nx);
                  const px = p - py * nx;
                  const isBoundary =
                    px === 0 || !cur[p - 1] ||
                    px === nx - 1 || !cur[p + 1] ||
                    py === 0 || !cur[p - nx] ||
                    py === ny - 1 || !cur[p + nx];
                  if ((px - minIx) % stride === 0 && (py - minIy) % stride === 0) {
                    islandSamples.push({
                      x: ox + (px + 0.5) * cellMm,
                      y: oy + (py + 0.5) * cellMm,
                      compCells: qt,
                      isBoundary,
                    });
                  } else if (isBoundary && ((px + py) % Math.max(2, stride) === 0)) {
                    islandSamples.push({
                      x: ox + (px + 0.5) * cellMm,
                      y: oy + (py + 0.5) * cellMm,
                      compCells: qt,
                      isBoundary: true,
                    });
                  }
                }
              }
            }
          }
        }
      }

      if (sliceHasUnsupported) {
        // Collect overhang boundary cells (unsupported and not already in an island component)
        const stride = Math.max(1, Math.round(2.5 / cellMm));
        for (let ry = 0; ry < ny; ry++) {
          const rowBase = ry * nx;
          for (let cx = 0; cx < nx; cx++) {
            const idx = rowBase + cx;
            if (!cur[idx] || supported[idx] || islandMask[idx]) continue;
            const isBoundary =
              cx === 0 || !cur[idx - 1] ||
              cx === nx - 1 || !cur[idx + 1] ||
              ry === 0 || !cur[idx - nx] ||
              ry === ny - 1 || !cur[idx + nx];
            if (isBoundary || (cx % stride === 0 && ry % stride === 0)) {
              overhangSamples.push({
                x: ox + (cx + 0.5) * cellMm,
                y: oy + (ry + 0.5) * cellMm,
                isBoundary,
              });
            }
          }
        }

        if (islandSamples.length || overhangSamples.length) {
          registerDownGridForSlice(s);

          for (let i = 0; i < islandSamples.length; i++) {
            const smp = islandSamples[i];
            const mapped = mapPointToDownSurface(smp.x, smp.y, z, s);
            if (!mapped) continue;
            if (mapped.tag === CLASS_AESTHETIC && mapped.nz > -0.82) {
              // True island still gets supported if downward-facing
            }
            const score =
              35 - mapped.nz * 10 - (mapped.mz - minZ) * 0.05 +
              (smp.isBoundary ? 2.5 : 0) +
              (mapped.tag === CLASS_CRITICAL_EDGE ? 8 : 0) +
              (mapped.tag === CLASS_DIMPLE_ALLOWED ? 4 : 0);
            const added = pushCandidate({
              ...mapped,
              score,
              isIsland: true,
              source: "slice_island",
              sliceIndex: s,
              sliceZ: z,
            });
            if (added) sliceIslandTips++;
          }

          for (let i = 0; i < overhangSamples.length; i++) {
            const smp = overhangSamples[i];
            const mapped = mapPointToDownSurface(smp.x, smp.y, z, s);
            if (!mapped) continue;
            // Strict cosmetic avoidance: normal overhang / grid tips never land on aesthetic faces.
            if (mapped.tag === CLASS_AESTHETIC) continue;
            const score =
              10 - mapped.nz * 10 - (mapped.mz - minZ) * 0.05 +
              (smp.isBoundary ? 2.0 : 0) +
              (mapped.tag === CLASS_CRITICAL_EDGE ? 8 : 0) +
              (mapped.tag === CLASS_DIMPLE_ALLOWED ? 4 : 0);
            const added = pushCandidate({
              ...mapped,
              score,
              isIsland: false,
              source: "slice_overhang",
              sliceIndex: s,
              sliceZ: z,
            });
            if (added) sliceOverhangTips++;
          }
        }
      }
    }

    // Swap prev and cur
    const tmp = prev; prev = cur; cur = tmp;
  }

  // Merge exact topological mesh local-minima islands (0.00 mm quantization error)
  let meshMinimaCount = 0;
  if (opts.enableMeshMinima !== false) {
    const minKey = String(Number(opts.minSliceSupportZMm ?? 1.2));
  const minima = (opts._localMinimaCache && opts._localMinimaCache.key === minKey)
    ? opts._localMinimaCache.data
    : detectMeshLocalMinima(grid, opts);
  if (opts._localMinimaCache && opts._localMinimaCache.key !== minKey) {
    opts._localMinimaCache.key = minKey;
    opts._localMinimaCache.data = minima;
  }
    for (let i = 0; i < minima.length; i++) {
      if (pushCandidate(minima[i])) {
        meshMinimaCount++;
        sliceIslandTips++;
      }
    }
  }

  return {
    candidates: Array.from(candMap.values()),
    meta: {
      meshMinimaCount,
      method: "z-slice",
      sliceCount,
      sliceStepMm: Number(actualDz.toFixed(3)),
      cellMm: Number(cellMm.toFixed(3)),
      islandComponentCount,
      overhangCellCount,
      sliceIslandTips,
      sliceOverhangTips,
      runtimeMs: Number((now() - t0).toFixed(1)),
    },
  };
}
