// cup_detector.js - Pure-JS deterministic suction cup and trapped-resin detector.
// Zero-dependency ES module (Browser Web Worker + Headless Node; no DOM).
// Coordinates: printer frame (+X long, +Y short, +Z up). Units: mm.
//
// Method:
//   Slices the posed mesh onto a shared XY voxel grid across Z layers and runs a
//   top-down lateral+vertical flood-fill from the exterior boundary (and open sky
//   above zMax) down through each layer. Empty voxels that cannot reach the outside
//   boundary laterally on their layer or upward through already-vented layers are
//   trapped cavity voxels (unvented suction cups / air pockets). Connected trapped
//   components are measured for count, max volume (mm^3), and max cross-section
//   area (mm^2).

import { sliceMeshAtZ } from "./stl_slice.js";

const STATE_UNKNOWN = 0;
const STATE_SOLID = 1;
const STATE_EXTERNAL = 2;

export const DEFAULT_CUP_OPTIONS = Object.freeze({
  pixelMm: 1.25,
  layerStepMm: 1.5,
  maxGridDim: 110,
  maxSlices: 52,
  minCupAreaMm2: 10.0,
  minCupVolumeMm3: 20.0,
});

/**
 * Detect unvented suction cups / trapped pockets on a posed engine mesh
 * ({ triCount, verts, triZMin, triZMax, bounds }).
 *
 * @param {object} mesh
 * @param {object} [userOpts]
 */
export function detectSuctionCups(mesh, userOpts = {}) {
  const opts = { ...DEFAULT_CUP_OPTIONS, ...userOpts };
  const b = mesh && mesh.bounds;
  if (!b || !mesh.triCount) {
    return {
      cupCount: 0,
      maxCupVolumeMm3: 0,
      maxCupAreaMm2: 0,
      totalCupVolumeMm3: 0,
      cups: [],
    };
  }

  const spanX = Math.max(0.1, b.longMax - b.longMin);
  const spanY = Math.max(0.1, b.shortMax - b.shortMin);
  const spanZ = Math.max(0.1, b.zMax - b.zMin);

  // Adapt voxel pitch upward only for large meshes so runtime stays bounded.
  const minPix = Math.max(spanX, spanY) / Math.max(16, opts.maxGridDim - 2);
  const pixelMm = Math.max(opts.pixelMm, minPix);
  const minStep = spanZ / Math.max(3, opts.maxSlices);
  const layerStepMm = Math.max(opts.layerStepMm, minStep);

  // Include a 1-voxel air border around the mesh in XY so flood-fill starts cleanly outside.
  const originX = b.longMin - pixelMm;
  const originY = b.shortMin - pixelMm;
  const nX = Math.max(4, Math.ceil((spanX + 2 * pixelMm) / pixelMm) + 1);
  const nY = Math.max(4, Math.ceil((spanY + 2 * pixelMm) / pixelMm) + 1);
  const nZ = Math.max(2, Math.floor(spanZ / layerStepMm));
  const sliceSize = nX * nY;
  const totalVoxels = sliceSize * nZ;

  const state = new Uint8Array(totalVoxels);

  // Populate 3D solid occupancy grid using midpoint slice heights to avoid grazing flat caps.
  for (let k = 0; k < nZ; k++) {
    const z = b.zMin + (k + 0.5) * layerStepMm;
    if (z <= b.zMin + 1e-4 || z >= b.zMax - 1e-4) continue;
    const sl = sliceMeshAtZ(mesh, z, pixelMm);
    if (!sl || sl.empty || !sl.mask || !sl.bounds) continue;

    const sNL = sl.nLong;
    const sNS = sl.nShort;
    const sMask = sl.mask;
    const sMinX = sl.bounds.longMin;
    const sMinY = sl.bounds.shortMin;
    const zBase = k * sliceSize;

    for (let sj = 0; sj < sNS; sj++) {
      const wy = sMinY + (sj + 0.5) * pixelMm;
      const gy = Math.floor((wy - originY) / pixelMm);
      if (gy < 1 || gy >= nY - 1) continue;
      const rowS = sj * sNL;
      const rowG = zBase + gy * nX;
      for (let si = 0; si < sNL; si++) {
        if (!sMask[rowS + si]) continue;
        const wx = sMinX + (si + 0.5) * pixelMm;
        const gx = Math.floor((wx - originX) / pixelMm);
        if (gx < 1 || gx >= nX - 1) continue;
        state[rowG + gx] = STATE_SOLID;
      }
    }
  }

  // Top-down layer flood-fill: mark empty voxels reachable from the XY boundary
  // on the current layer or from vented (external) voxels in the layer directly above.
  const queue = new Int32Array(sliceSize);
  for (let k = nZ - 1; k >= 0; k--) {
    const zBase = k * sliceSize;
    const aboveBase = (k + 1) * sliceSize;
    const isTop = k === nZ - 1;
    let head = 0;
    let tail = 0;

    for (let y = 0; y < nY; y++) {
      const row = zBase + y * nX;
      const onYBorder = y === 0 || y === nY - 1;
      for (let x = 0; x < nX; x++) {
        const local = y * nX + x;
        const idx = row + x;
        if (state[idx] !== STATE_UNKNOWN) continue;
        const onBorder = onYBorder || x === 0 || x === nX - 1;
        const ventedAbove = isTop || state[aboveBase + local] === STATE_EXTERNAL;
        if (onBorder || ventedAbove) {
          state[idx] = STATE_EXTERNAL;
          queue[tail++] = local;
        }
      }
    }

    while (head < tail) {
      const local = queue[head++];
      const x = local % nX;
      const y = (local - x) / nX;
      if (x > 0) {
        const ni = local - 1;
        if (state[zBase + ni] === STATE_UNKNOWN) {
          state[zBase + ni] = STATE_EXTERNAL;
          queue[tail++] = ni;
        }
      }
      if (x + 1 < nX) {
        const ni = local + 1;
        if (state[zBase + ni] === STATE_UNKNOWN) {
          state[zBase + ni] = STATE_EXTERNAL;
          queue[tail++] = ni;
        }
      }
      if (y > 0) {
        const ni = local - nX;
        if (state[zBase + ni] === STATE_UNKNOWN) {
          state[zBase + ni] = STATE_EXTERNAL;
          queue[tail++] = ni;
        }
      }
      if (y + 1 < nY) {
        const ni = local + nX;
        if (state[zBase + ni] === STATE_UNKNOWN) {
          state[zBase + ni] = STATE_EXTERNAL;
          queue[tail++] = ni;
        }
      }
    }
  }

  // Group remaining UNKNOWN voxels (trapped pockets) with 3D 6-connected BFS.
  const visited = new Uint8Array(totalVoxels);
  const q3 = new Int32Array(totalVoxels);
  const layerCounts = new Int32Array(nZ);
  const voxelAreaMm2 = pixelMm * pixelMm;
  const voxelVolMm3 = voxelAreaMm2 * layerStepMm;
  const cups = [];

  for (let idx = 0; idx < totalVoxels; idx++) {
    if (state[idx] !== STATE_UNKNOWN || visited[idx]) continue;
    visited[idx] = 1;
    let head = 0;
    let tail = 0;
    q3[tail++] = idx;
    let minK = nZ;
    let maxK = -1;
    let count = 0;
    const touchedLayers = [];

    while (head < tail) {
      const cur = q3[head++];
      count++;
      const k = Math.floor(cur / sliceSize);
      const rem = cur - k * sliceSize;
      const y = Math.floor(rem / nX);
      const x = rem - y * nX;
      if (k < minK) minK = k;
      if (k > maxK) maxK = k;
      if (layerCounts[k] === 0) touchedLayers.push(k);
      layerCounts[k]++;

      if (x > 0) {
        const n = cur - 1;
        if (!visited[n] && state[n] === STATE_UNKNOWN) { visited[n] = 1; q3[tail++] = n; }
      }
      if (x + 1 < nX) {
        const n = cur + 1;
        if (!visited[n] && state[n] === STATE_UNKNOWN) { visited[n] = 1; q3[tail++] = n; }
      }
      if (y > 0) {
        const n = cur - nX;
        if (!visited[n] && state[n] === STATE_UNKNOWN) { visited[n] = 1; q3[tail++] = n; }
      }
      if (y + 1 < nY) {
        const n = cur + nX;
        if (!visited[n] && state[n] === STATE_UNKNOWN) { visited[n] = 1; q3[tail++] = n; }
      }
      if (k > 0) {
        const n = cur - sliceSize;
        if (!visited[n] && state[n] === STATE_UNKNOWN) { visited[n] = 1; q3[tail++] = n; }
      }
      if (k + 1 < nZ) {
        const n = cur + sliceSize;
        if (!visited[n] && state[n] === STATE_UNKNOWN) { visited[n] = 1; q3[tail++] = n; }
      }
    }

    let maxLayerCount = 0;
    for (let i = 0; i < touchedLayers.length; i++) {
      const lk = touchedLayers[i];
      if (layerCounts[lk] > maxLayerCount) maxLayerCount = layerCounts[lk];
      layerCounts[lk] = 0;
    }

    const volumeMm3 = count * voxelVolMm3;
    const maxAreaMm2 = maxLayerCount * voxelAreaMm2;
    if (volumeMm3 >= opts.minCupVolumeMm3 && maxAreaMm2 >= opts.minCupAreaMm2) {
      cups.push({
        volumeMm3: Number(volumeMm3.toFixed(1)),
        maxAreaMm2: Number(maxAreaMm2.toFixed(1)),
        zMinMm: Number((b.zMin + minK * layerStepMm).toFixed(2)),
        zMaxMm: Number((b.zMin + (maxK + 1) * layerStepMm).toFixed(2)),
      });
    }
  }

  cups.sort((a, b2) => b2.volumeMm3 - a.volumeMm3 || b2.maxAreaMm2 - a.maxAreaMm2);
  let maxCupVolumeMm3 = 0;
  let maxCupAreaMm2 = 0;
  let totalCupVolumeMm3 = 0;
  for (let i = 0; i < cups.length; i++) {
    totalCupVolumeMm3 += cups[i].volumeMm3;
    if (cups[i].volumeMm3 > maxCupVolumeMm3) maxCupVolumeMm3 = cups[i].volumeMm3;
    if (cups[i].maxAreaMm2 > maxCupAreaMm2) maxCupAreaMm2 = cups[i].maxAreaMm2;
  }

  return {
    cupCount: cups.length,
    maxCupVolumeMm3: Number(maxCupVolumeMm3.toFixed(1)),
    maxCupAreaMm2: Number(maxCupAreaMm2.toFixed(1)),
    totalCupVolumeMm3: Number(totalCupVolumeMm3.toFixed(1)),
    cups,
  };
}
