// autopose.js - Phase 4a Coarse-to-Fine Auto-Pose Search Engine
// Zero-dependency ES module (Browser Web Worker + Headless Node).
// Coordinates: printer frame (+X right / long axis, +Y back / short axis / vat hinge, Z up, Z = 0 plate).
//
// Pipeline:
//   Stage 1: Fast vectorized orientation sweep on downsampled faces (overhangs, No-Touch, Aesthetic, peak area, Z height)
//   Stage 2: Off-center plate placement sweep exploiting anisotropic vat membrane stiffness (T_short, alpha, clamp walls)
//   Stage 3: Fine verification with real Phase 2 runPeelSim on top candidates, returning Top K ranked poses

import {
  runPeelSim,
  sliceMeshAtZ,
  lcdToVatCoords,
} from "./index.js";
import {
  DEFAULT_CALIBRATION_PROFILE,
  mergeCalibration,
  toPeelSimParams,
} from "./calibration_profile.js";
import { runMonteCarloSim } from "./monte_carlo.js";
import {
  detectGeometricEdgeRuns,
  planNotchedBladeRun,
  bladePeelContacts,
} from "./notched_blade.js";
import { detectSuctionCups } from "./cup_detector.js";

const CLASS_NO_TOUCH = 1;
const CLASS_AESTHETIC = 2;
const CLASS_DIMPLE_ALLOWED = 3;
const CLASS_CRITICAL_EDGE = 4;

const DEG = Math.PI / 180;
function wrapDelta(d) {
  let v = d;
  while (v > 180) v -= 360;
  while (v < -180) v += 360;
  return v;
}

const now = () => (typeof performance !== "undefined" ? performance.now() : Date.now());

export const DEFAULT_AUTOPOSE_OPTIONS = Object.freeze({
  topK: 3,
  allowYawSearch: true,
  allowOffCenter: true,
  targetClearanceMm: 6.0,
  overhangAngleDeg: 45,
  plateMarginMm: 5.0,
  maxHeightMm: 195.0,
  maxSampleTris: 24000,
  stage1KeepCount: 6,
  stage3MaxCandidates: 14,
  stage3Layers: 13,
  stage3PixelMm: 1.0,
  stage3GridStepMm: 4.0,
  calibration: null,
  plateBounds: null,
  onProgress: null,
});

function buildRotMatrixXYZ(rxDeg, ryDeg, rzDeg) {
  const ax = rxDeg * DEG, ay = ryDeg * DEG, az = rzDeg * DEG;
  const cx = Math.cos(ax), sx = Math.sin(ax);
  const cy = Math.cos(ay), sy = Math.sin(ay);
  const cz = Math.cos(az), sz = Math.sin(az);
  // R = Rz * Ry * Rx
  const r00 = cz * cy;
  const r01 = cz * sy * sx - sz * cx;
  const r02 = cz * sy * cx + sz * sx;
  const r10 = sz * cy;
  const r11 = sz * sy * sx + cz * cx;
  const r12 = sz * sy * cx - cz * sx;
  const r20 = -sy;
  const r21 = cy * sx;
  const r22 = cy * cx;
  return [r00, r01, r02, r10, r11, r12, r20, r21, r22];
}

function computeBounds(positions) {
  let minX = Infinity, maxX = -Infinity;
  let minY = Infinity, maxY = -Infinity;
  let minZ = Infinity, maxZ = -Infinity;
  for (let i = 0; i < positions.length; i += 3) {
    const x = positions[i], y = positions[i + 1], z = positions[i + 2];
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
    if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
  }
  return {
    minX, maxX, minY, maxY, minZ, maxZ,
    cx: 0.5 * (minX + maxX),
    cy: 0.5 * (minY + maxY),
    cz: 0.5 * (minZ + maxZ),
    sx: maxX - minX,
    sy: maxY - minY,
    sz: maxZ - minZ,
  };
}

/**
 * Transform a flat triangle-soup Float32Array by a pose:
 *   { rotationDeg: { rx, ry, rz }, offsetMm: { x, y, z }, absoluteZ?: boolean }
 * Rotates XYZ about the mesh bounding-box center, shifts XY by offsetMm.x/y,
 * and places minZ at offsetMm.z (when absoluteZ !== false).
 * Returns a new Float32Array without mutating the input.
 */
export function transformPartPositions(positions, pose = {}) {
  const src = positions instanceof Float32Array ? positions : Float32Array.from(positions);
  const rot = pose.rotationDeg || pose.rotDeg || { rx: 0, ry: 0, rz: 0 };
  const rx = Number(Array.isArray(rot) ? rot[0] : (rot.rx ?? 0));
  const ry = Number(Array.isArray(rot) ? rot[1] : (rot.ry ?? 0));
  const rz = Number(Array.isArray(rot) ? rot[2] : (rot.rz ?? 0));

  const off = pose.offsetMm || { x: 0, y: 0, z: 0 };
  const ox = Number(Array.isArray(off) ? off[0] : (off.x ?? 0));
  const oy = Number(Array.isArray(off) ? off[1] : (off.y ?? 0));
  const hasOz = Array.isArray(off) ? off[2] !== undefined : off.z !== undefined;
  const oz = Number(Array.isArray(off) ? (off[2] ?? 0) : (off.z ?? 0));
  const absoluteZ = pose.absoluteZ !== false && hasOz;

  const b = computeBounds(src);
  const [r00, r01, r02, r10, r11, r12, r20, r21, r22] = buildRotMatrixXYZ(rx, ry, rz);

  const out = new Float32Array(src.length);
  let rotMinZ = Infinity;

  for (let i = 0; i < src.length; i += 3) {
    const px = src[i] - b.cx;
    const py = src[i + 1] - b.cy;
    const pz = src[i + 2] - b.cz;
    const nx = r00 * px + r01 * py + r02 * pz + b.cx + ox;
    const ny = r10 * px + r11 * py + r12 * pz + b.cy + oy;
    const nz = r20 * px + r21 * py + r22 * pz + b.cz;
    out[i] = nx;
    out[i + 1] = ny;
    out[i + 2] = nz;
    if (nz < rotMinZ) rotMinZ = nz;
  }

  const dz = absoluteZ ? (oz - rotMinZ) : oz;
  if (Math.abs(dz) > 1e-7) {
    for (let i = 2; i < out.length; i += 3) {
      out[i] += dz;
    }
  }
  return out;
}

/**
 * Transform positions and build an engine mesh object { triCount, verts, triZMin, triZMax, bounds }
 * in a single pass.
 */
function transformToEngineMesh(positions, origBounds, rx, ry, rz, targetCx, targetCy, targetMinZ) {
  const [r00, r01, r02, r10, r11, r12, r20, r21, r22] = buildRotMatrixXYZ(rx, ry, rz);
  const nFloats = positions.length;
  const triCount = Math.floor(nFloats / 9);
  const verts = new Float32Array(nFloats);
  const triZMin = new Float32Array(triCount);
  const triZMax = new Float32Array(triCount);

  const cx = origBounds.cx, cy = origBounds.cy, cz = origBounds.cz;
  const ox = targetCx - cx;
  const oy = targetCy - cy;

  let minX = Infinity, maxX = -Infinity;
  let minY = Infinity, maxY = -Infinity;
  let minZ = Infinity, maxZ = -Infinity;

  for (let i = 0; i < nFloats; i += 3) {
    const px = positions[i] - cx;
    const py = positions[i + 1] - cy;
    const pz = positions[i + 2] - cz;
    const nx = r00 * px + r01 * py + r02 * pz + cx + ox;
    const ny = r10 * px + r11 * py + r12 * pz + cy + oy;
    const nz = r20 * px + r21 * py + r22 * pz + cz;
    verts[i] = nx;
    verts[i + 1] = ny;
    verts[i + 2] = nz;
    if (nx < minX) minX = nx; if (nx > maxX) maxX = nx;
    if (ny < minY) minY = ny; if (ny > maxY) maxY = ny;
    if (nz < minZ) minZ = nz; if (nz > maxZ) maxZ = nz;
  }

  const dz = targetMinZ - minZ;
  for (let t = 0; t < triCount; t++) {
    const o = t * 9;
    const z0 = verts[o + 2] + dz;
    const z1 = verts[o + 5] + dz;
    const z2 = verts[o + 8] + dz;
    verts[o + 2] = z0;
    verts[o + 5] = z1;
    verts[o + 8] = z2;
    triZMin[t] = z0 < z1 ? (z0 < z2 ? z0 : z2) : (z1 < z2 ? z1 : z2);
    triZMax[t] = z0 > z1 ? (z0 > z2 ? z0 : z2) : (z1 > z2 ? z1 : z2);
  }

  return {
    triCount,
    verts,
    triZMin,
    triZMax,
    bounds: {
      longMin: minX,
      longMax: maxX,
      shortMin: minY,
      shortMax: maxY,
      zMin: targetMinZ,
      zMax: maxZ + dz,
    },
  };
}

/**
 * Pre-sample triangles for ultra-fast Stage 1 orientation scoring.
 */
function buildSampledFaces(positions, faceTags, origBounds, maxSampleTris) {
  const triCount = Math.floor(positions.length / 9);
  const stride = Math.max(1, Math.floor(triCount / maxSampleTris));
  const count = Math.ceil(triCount / stride);
  const scaleArea = triCount / count;

  const px = new Float32Array(count);
  const py = new Float32Array(count);
  const pz = new Float32Array(count);
  const nx = new Float32Array(count);
  const ny = new Float32Array(count);
  const nz = new Float32Array(count);
  const area = new Float32Array(count);
  const tags = new Uint8Array(count);

  let k = 0;
  for (let t = 0; t < triCount && k < count; t += stride) {
    const o = t * 9;
    const ax = positions[o], ay = positions[o + 1], az = positions[o + 2];
    const bx = positions[o + 3], by = positions[o + 4], bz = positions[o + 5];
    const cx = positions[o + 6], cy = positions[o + 7], cz = positions[o + 8];

    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const vx = cx - ax, vy = cy - ay, vz = cz - az;
    const crx = uy * vz - uz * vy;
    const cry = uz * vx - ux * vz;
    const crz = ux * vy - uy * vx;
    const len = Math.hypot(crx, cry, crz);
    if (len < 1e-10) continue;

    px[k] = (ax + bx + cx) / 3 - origBounds.cx;
    py[k] = (ay + by + cy) / 3 - origBounds.cy;
    pz[k] = (az + bz + cz) / 3 - origBounds.cz;
    nx[k] = crx / len;
    ny[k] = cry / len;
    nz[k] = crz / len;
    area[k] = 0.5 * len * scaleArea;
    tags[k] = faceTags ? faceTags[t] : 0;
    k++;
  }

  return { count: k, px, py, pz, nx, ny, nz, area, tags };
}

/**
 * Step 1 pose scoring: fast unsupported local-minima / island-start count.
 *
 * Builds a lower-envelope height map (lowest surface Z per XY cell) of the rotated part on a
 * coarse grid from surface samples. The sample cloud starts from the strided triangle centroids
 * (about MINIMA_SAMPLE_TRIS of them). Triangles whose longest edge exceeds MINIMA_SUBDIV_EDGE_MM
 * also get regular barycentric grid samples (spacing MINIMA_SUBDIV_SPACING_MM), so large planar
 * CAD faces fill adjacent cells continuously; extra samples are kept only where no sample already
 * sits in the same MINIMA_VOXEL_MM voxel, which keeps dense meshes near the original point count.
 * A cell is a downward local minimum when no cell within MINIMA_RADIUS_MM is lower; adjacent
 * minimum cells are clustered. A cluster whose lowest point is above the part's lowest point
 * (plus a small plate band) is an unsupported minimum: the start of an island or a dangling
 * appendage tip that needs its own support. Clusters at the bottom are plate contacts (flat
 * base) and are not counted.
 */
const MINIMA_SAMPLE_TRIS = 3000;
const MINIMA_CELL_MM = 1.5;
const MINIMA_RADIUS_MM = 4.5;
const MINIMA_PLATE_BAND_MM = 0.6;
const MINIMA_PENALTY_PER_COUNT = 600.0;
const MINIMA_SUBDIV_EDGE_MM = 1.5;
const MINIMA_SUBDIV_SPACING_MM = 1.0;
const MINIMA_VOXEL_MM = 1.25;
const MINIMA_GAP_FILL_MM = 3.0;
const MINIMA_SUBDIV_MAX_CANDIDATES = 4000000;

function buildMinimaCloud(positions, origBounds) {
  const triCount = Math.floor(positions.length / 9);
  const stride = Math.max(1, Math.floor(triCount / MINIMA_SAMPLE_TRIS));
  const cx = origBounds.cx, cy = origBounds.cy, cz = origBounds.cz;
  const valid = (o) => {
    for (let q = 0; q < 9; q++) if (!Number.isFinite(positions[o + q])) return false;
    return true;
  };
  const maxEdge = (o) => {
    const e1 = Math.hypot(positions[o + 3] - positions[o], positions[o + 4] - positions[o + 1], positions[o + 5] - positions[o + 2]);
    const e2 = Math.hypot(positions[o + 6] - positions[o + 3], positions[o + 7] - positions[o + 4], positions[o + 8] - positions[o + 5]);
    const e3 = Math.hypot(positions[o] - positions[o + 6], positions[o + 1] - positions[o + 7], positions[o + 2] - positions[o + 8]);
    return Math.max(e1, e2, e3);
  };
  const xs = [], ys = [], zs = [];
  // 1. Original strided centroid samples.
  for (let t = 0; t < triCount; t += stride) {
    const o = t * 9;
    if (!valid(o)) continue;
    xs.push((positions[o] + positions[o + 3] + positions[o + 6]) / 3 - cx);
    ys.push((positions[o + 1] + positions[o + 4] + positions[o + 7]) / 3 - cy);
    zs.push((positions[o + 2] + positions[o + 5] + positions[o + 8]) / 3 - cz);
  }
  // 2. Subdivision candidates on large triangles, only for coarsely triangulated CAD meshes
  // (median longest edge above MINIMA_SUBDIV_EDGE_MM). Densely tessellated meshes already have
  // centroids in nearly every cell, so their original cloud is kept unchanged.
  const edges = new Float64Array(triCount);
  let edgeCount = 0;
  for (let t = 0; t < triCount; t++) {
    const o = t * 9;
    if (!valid(o)) continue;
    edges[edgeCount++] = maxEdge(o);
  }
  const sortedEdges = edges.subarray(0, edgeCount);
  sortedEdges.sort();
  const medianEdge = edgeCount > 0 ? sortedEdges[edgeCount >> 1] : 0;
  const coarseMesh = medianEdge > MINIMA_SUBDIV_EDGE_MM;
  let spacing = MINIMA_SUBDIV_SPACING_MM;
  for (let iter = 0; coarseMesh && iter < 20; iter++) {
    let est = 0;
    for (let t = 0; t < triCount; t++) {
      const o = t * 9;
      if (!valid(o)) continue;
      const e = maxEdge(o);
      if (e > MINIMA_SUBDIV_EDGE_MM) {
        const n = Math.max(1, Math.ceil(e / spacing));
        est += ((n + 1) * (n + 2)) / 2;
      }
    }
    if (est <= MINIMA_SUBDIV_MAX_CANDIDATES) break;
    spacing *= Math.sqrt(est / MINIMA_SUBDIV_MAX_CANDIDATES) * 1.05;
  }
  const voxel = MINIMA_VOXEL_MM;
  const occupied = new Set();
  const key = (px, py, pz) => Math.floor(px / voxel) + "," + Math.floor(py / voxel) + "," + Math.floor(pz / voxel);
  for (let i = 0; i < xs.length; i++) occupied.add(key(xs[i], ys[i], zs[i]));
  // Gap fill only: an extra sample is added only where no original centroid sample lies within
  // MINIMA_GAP_FILL_MM, so densely sampled meshes keep their original cloud.
  const gap = MINIMA_GAP_FILL_MM;
  const gap2 = gap * gap;
  const baseHash = new Map();
  const hkey = (a, b, c) => a + "," + b + "," + c;
  const baseCount = xs.length;
  for (let i = 0; i < baseCount; i++) {
    const hk = hkey(Math.floor(xs[i] / gap), Math.floor(ys[i] / gap), Math.floor(zs[i] / gap));
    let arr = baseHash.get(hk);
    if (!arr) { arr = []; baseHash.set(hk, arr); }
    arr.push(i);
  }
  const nearBase = (px, py, pz) => {
    const ci = Math.floor(px / gap), cj = Math.floor(py / gap), ck = Math.floor(pz / gap);
    for (let a = -1; a <= 1; a++) {
      for (let b = -1; b <= 1; b++) {
        for (let c = -1; c <= 1; c++) {
          const arr = baseHash.get(hkey(ci + a, cj + b, ck + c));
          if (!arr) continue;
          for (let q = 0; q < arr.length; q++) {
            const i = arr[q];
            const dx = xs[i] - px, dy = ys[i] - py, dz = zs[i] - pz;
            if (dx * dx + dy * dy + dz * dz <= gap2) return true;
          }
        }
      }
    }
    return false;
  };
  for (let t = 0; t < triCount; t++) {
    const o = t * 9;
    if (!valid(o)) continue;
    const e = maxEdge(o);
    if (!coarseMesh || !(e > MINIMA_SUBDIV_EDGE_MM)) continue;
    const n = Math.max(1, Math.ceil(e / spacing));
    const ax = positions[o], ay = positions[o + 1], az = positions[o + 2];
    const bx = positions[o + 3], by = positions[o + 4], bz = positions[o + 5];
    const qx = positions[o + 6], qy = positions[o + 7], qz = positions[o + 8];
    for (let ia = 0; ia <= n; ia++) {
      for (let ib = 0; ib <= n - ia; ib++) {
        const wa = ia / n, wb = ib / n, wc = 1 - wa - wb;
        const px = wc * ax + wa * bx + wb * qx - cx;
        const py = wc * ay + wa * by + wb * qy - cy;
        const pz = wc * az + wa * bz + wb * qz - cz;
        const kk = key(px, py, pz);
        if (occupied.has(kk)) continue;
        if (nearBase(px, py, pz)) continue;
        occupied.add(kk);
        xs.push(px); ys.push(py); zs.push(pz);
      }
    }
  }
  const k = xs.length;
  const x = Float32Array.from(xs), y = Float32Array.from(ys), z = Float32Array.from(zs);
  const diag = Math.hypot(origBounds.sx, origBounds.sy, origBounds.sz);
  const gridN = Math.ceil(diag / MINIMA_CELL_MM) + 6;
  const lo = new Float32Array(gridN * gridN);
  lo.fill(Infinity);
  return {
    count: k, x, y, z, gridN,
    lo,
    flag: new Uint8Array(gridN * gridN),
    label: new Int32Array(gridN * gridN),
    queue: new Int32Array(gridN * gridN),
    rot: new Float64Array(9),
    // Dirty bbox written by the previous call; reset before the next call.
    pI0: 0, pI1: -1, pJ0: 0, pJ1: -1,
  };
}

const FIRST_LAYER_BAND_MM = 0.45;
const EARLY_RAMP_TOP_MM = 3.0;

/**
 * Classify a first-layer footprint using 2D principal-axis spans and area.
 * Handles rotated straight edges cleanly without confusing diagonal bbox for a face.
 */
function classifyFirstLayerFootprint(areaMm2, majorMm, minorMm) {
  if (areaMm2 <= 75.0 && majorMm <= 16.0) return "corner";
  if (minorMm <= 7.0 || (majorMm / Math.max(minorMm, 0.5) >= 3.0 && minorMm <= 14.0)) return "edge";
  return "face";
}

function firstLayerStartPenaltyFast(fl, heightMm = 0) {
  if (!fl) return 0;
  // Penalize long abrupt flat-edge or face starts while keeping penalty bounded below 1 unsupported minimum (600).
  // A tall part resting on a flat base (height >= 0.9 * base span) is self-supporting, so temper its face penalty.
  const isSelfSupportingBase = fl.type === "face" && fl.spanMm > 1.0 && heightMm >= fl.spanMm * 0.9;
  const spanPen = Math.max(0, fl.spanMm - 10.0) * (isSelfSupportingBase ? 1.4 : 3.2);
  const areaPen = Math.min(isSelfSupportingBase ? 90.0 : 220.0, Math.max(0, fl.areaMm2 - 40.0) * (isSelfSupportingBase ? 0.06 : 0.14));
  const typePen = fl.type === "face" ? (isSelfSupportingBase ? 35.0 : 85.0) : (fl.type === "edge" ? 55.0 : 0.0);
  const rampPen = Math.min(60.0, Math.max(0, fl.earlyAreaRamp - 45.0) * 0.35);
  return Math.min(isSelfSupportingBase ? 165.0 : 390.0, spanPen + areaPen + typePen + rampPen);
}

function analyzeBottomEnvelope(cloud, R) {
  const emptyFl = { type: "corner", spanMm: 0, minorMm: 0, areaMm2: 0, earlyAreaRamp: 0 };
  if (!cloud || cloud.count < 1) return { unsupportedMinima: 0, firstLayerStart: emptyFl };
  const { count, x, y, z, gridN, lo, flag, label, queue } = cloud;
  const W = gridN;
  const r00 = R[0], r01 = R[1], r02 = R[2], r10 = R[3], r11 = R[4], r12 = R[5], r20 = R[6], r21 = R[7], r22 = R[8];
  const cell = MINIMA_CELL_MM;
  const off = 0.5 * W * cell;
  // Reset only the rectangle touched by the previous call (lo starts as Infinity).
  for (let j = cloud.pJ0; j <= cloud.pJ1; j++) {
    const base = j * W;
    for (let i = cloud.pI0; i <= cloud.pI1; i++) {
      const k = base + i;
      lo[k] = Infinity;
      flag[k] = 0;
      label[k] = 0;
    }
  }
  let minZ = Infinity;
  let i0 = W, i1 = -1, j0 = W, j1 = -1;
  for (let i = 0; i < count; i++) {
    const px = r00 * x[i] + r01 * y[i] + r02 * z[i];
    const py = r10 * x[i] + r11 * y[i] + r12 * z[i];
    const pz = r20 * x[i] + r21 * y[i] + r22 * z[i];
    if (pz < minZ) minZ = pz;
    let gi = Math.floor((px + off) / cell);
    let gj = Math.floor((py + off) / cell);
    if (gi < 1) gi = 1; else if (gi > W - 2) gi = W - 2;
    if (gj < 1) gj = 1; else if (gj > W - 2) gj = W - 2;
    if (gi < i0) i0 = gi; if (gi > i1) i1 = gi;
    if (gj < j0) j0 = gj; if (gj > j1) j1 = gj;
    const k = gj * W + gi;
    if (pz < lo[k]) lo[k] = pz;
  }
  cloud.pI0 = i0; cloud.pI1 = i1; cloud.pJ0 = j0; cloud.pJ1 = j1;
  if (i1 < i0) return { unsupportedMinima: 0, firstLayerStart: emptyFl };
  const rad = Math.max(1, Math.round(MINIMA_RADIUS_MM / cell));
  const plateZ = minZ + MINIMA_PLATE_BAND_MM;
  for (let j = j0; j <= j1; j++) {
    for (let i = i0; i <= i1; i++) {
      const k = j * W + i;
      const zz = lo[k];
      let isMin = 0;
      if (zz < Infinity && zz > plateZ) {
        isMin = 1;
        for (let dj = -rad; dj <= rad && isMin; dj++) {
          const jj = j + dj;
          if (jj < 0 || jj >= W) continue;
          for (let di = -rad; di <= rad; di++) {
            const ii = i + di;
            if (ii < 0 || ii >= W) continue;
            if (lo[jj * W + ii] < zz - 1e-4) { isMin = 0; break; }
          }
        }
      }
      flag[k] = isMin;
    }
  }
  // Cluster minimum cells that lie within 2 cells of each other (stay inside this call's bbox).
  let clusters = 0;
  for (let j = j0; j <= j1; j++) {
    for (let i = i0; i <= i1; i++) {
      const k0 = j * W + i;
      if (!flag[k0] || label[k0]) continue;
      clusters++;
      let head = 0, tail = 0;
      queue[tail++] = k0;
      label[k0] = clusters;
      while (head < tail) {
        const k = queue[head++];
        const ci = k % W;
        const cj = (k - ci) / W;
        for (let dj = -2; dj <= 2; dj++) {
          const jj = cj + dj;
          if (jj < j0 || jj > j1) continue;
          for (let di = -2; di <= 2; di++) {
            const ii = ci + di;
            if (ii < i0 || ii > i1) continue;
            const q = jj * W + ii;
            if (!flag[q] || label[q]) continue;
            label[q] = clusters;
            queue[tail++] = q;
          }
        }
      }
    }
  }
  // Measure first-layer footprint and early 0-3 mm area ramp from the same lower-envelope grid.
  const flCut = minZ + FIRST_LAYER_BAND_MM;
  const rampCut = minZ + EARLY_RAMP_TOP_MM;
  const cellArea = cell * cell;
  let flCount = 0, rampCount = 0;
  let sumX = 0, sumY = 0, sumXX = 0, sumYY = 0, sumXY = 0;
  let flMinX = Infinity, flMaxX = -Infinity, flMinY = Infinity, flMaxY = -Infinity;
  for (let j = j0; j <= j1; j++) {
    const base = j * W;
    const cy = (j + 0.5) * cell - off;
    for (let i = i0; i <= i1; i++) {
      const zz = lo[base + i];
      if (zz <= rampCut) {
        rampCount++;
        if (zz <= flCut) {
          const cx = (i + 0.5) * cell - off;
          flCount++;
          sumX += cx;
          sumY += cy;
          sumXX += cx * cx;
          sumYY += cy * cy;
          sumXY += cx * cy;
          if (cx < flMinX) flMinX = cx; if (cx > flMaxX) flMaxX = cx;
          if (cy < flMinY) flMinY = cy; if (cy > flMaxY) flMaxY = cy;
        }
      }
    }
  }
  let flArea = flCount * cellArea;
  let flSpan = cell;
  let flMinor = cell;
  if (flCount > 1) {
    const inv = 1 / flCount;
    const mx = sumX * inv, my = sumY * inv;
    const vxx = Math.max(0, sumXX * inv - mx * mx);
    const vyy = Math.max(0, sumYY * inv - my * my);
    const vxy = sumXY * inv - mx * my;
    const tr = vxx + vyy;
    const disc = Math.sqrt(Math.max(0, (vxx - vyy) * (vxx - vyy) + 4 * vxy * vxy));
    const lMax = 0.5 * (tr + disc);
    const lMin = Math.max(0, 0.5 * (tr - disc));
    // For a uniform strip/rectangle of side L, variance is L^2 / 12 => L = sqrt(12 * var).
    flSpan = Math.max(cell, Math.sqrt(12 * lMax));
    flMinor = Math.max(cell, Math.sqrt(12 * lMin));
    // Cap PCA span slightly by actual bbox diagonal to avoid overshoot on curved shapes.
    const diag = Math.hypot((flMaxX - flMinX) + cell, (flMaxY - flMinY) + cell);
    if (flSpan > diag) flSpan = diag;
  }
  const rampArea = rampCount * cellArea;
  const earlyAreaRamp = Math.max(0, (rampArea - flArea) / EARLY_RAMP_TOP_MM);
  const flType = classifyFirstLayerFootprint(flArea, flSpan, flMinor);
  return {
    unsupportedMinima: clusters,
    firstLayerStart: {
      type: flType,
      spanMm: flSpan,
      minorMm: flMinor,
      areaMm2: flArea,
      earlyAreaRamp,
    },
  };
}

/**
 * Evaluate one orientation on sampled faces (Stage 1).
 */
function scoreOrientationFast(sample, rx, ry, rz, cosOverhang, maxX, maxY, maxZ) {
  const [r00, r01, r02, r10, r11, r12, r20, r21, r22] = buildRotMatrixXYZ(rx, ry, rz);
  const { count, px, py, pz, nx, ny, nz, area, tags } = sample;

  let minX = Infinity, hiX = -Infinity;
  let minY = Infinity, hiY = -Infinity;
  let minZ = Infinity, hiZ = -Infinity;

  let overhangAreaMm2 = 0;
  let noTouchOverhangMm2 = 0;
  let aestheticOverhangMm2 = 0;
  let projectedXYAreaMm2 = 0;

  // 16 Z-bins to estimate peak cross-sectional peel area
  const bins = new Float64Array(16);

  // First pass for bounds + overhang metrics
  for (let i = 0; i < count; i++) {
    const x = r00 * px[i] + r01 * py[i] + r02 * pz[i];
    const y = r10 * px[i] + r11 * py[i] + r12 * pz[i];
    const z = r20 * px[i] + r21 * py[i] + r22 * pz[i];
    if (x < minX) minX = x; if (x > hiX) hiX = x;
    if (y < minY) minY = y; if (y > hiY) hiY = y;
    if (z < minZ) minZ = z; if (z > hiZ) hiZ = z;

    const rnz = r20 * nx[i] + r21 * ny[i] + r22 * nz[i];
    const a = area[i];
    projectedXYAreaMm2 += Math.abs(rnz) * a * 0.5;

    if (rnz < -cosOverhang) {
      const proj = -rnz * a;
      overhangAreaMm2 += proj;
      const tg = tags[i];
      if (tg === CLASS_NO_TOUCH) noTouchOverhangMm2 += proj;
      else if (tg === CLASS_AESTHETIC) aestheticOverhangMm2 += proj;
    }
  }

  const sizeX = hiX - minX;
  const sizeY = hiY - minY;
  const heightMm = hiZ - minZ;

  // Check print volume fit
  if (sizeX > maxX || sizeY > maxY || heightMm > maxZ) {
    return null;
  }

  // Second pass for Z-slice cross-section peak proxy
  const invH = heightMm > 1e-3 ? 15.999 / heightMm : 0;
  for (let i = 0; i < count; i++) {
    const z = r20 * px[i] + r21 * py[i] + r22 * pz[i];
    const rnz = r20 * nx[i] + r21 * ny[i] + r22 * nz[i];
    const bi = Math.max(0, Math.min(15, Math.floor((z - minZ) * invH)));
    // Faces with larger |rnz| contribute to horizontal cross-section change; vertical walls contribute perimeter
    bins[bi] += (0.35 + 0.65 * Math.abs(rnz)) * area[i];
  }
  let peakBin = 0;
  for (let b = 0; b < 16; b++) {
    if (bins[b] > peakBin) peakBin = bins[b];
  }
  // Normalize peak bin to approximate mm^2 cross-section
  const estPeakAreaMm2 = peakBin * 0.45;

  // Unsupported local minima / island starts + first-layer start footprint and early area ramp
  let unsupportedMinima = 0;
  let firstLayerStart = null;
  if (sample.minimaCloud) {
    const Rm = sample.minimaCloud.rot;
    Rm[0] = r00; Rm[1] = r01; Rm[2] = r02; Rm[3] = r10; Rm[4] = r11; Rm[5] = r12; Rm[6] = r20; Rm[7] = r21; Rm[8] = r22;
    const env = analyzeBottomEnvelope(sample.minimaCloud, Rm);
    unsupportedMinima = env.unsupportedMinima;
    firstLayerStart = env.firstLayerStart;
  }
  const flPenalty = firstLayerStartPenaltyFast(firstLayerStart, heightMm);

  // Lower penalty = better
  const penalty =
    noTouchOverhangMm2 * 18.0 +
    aestheticOverhangMm2 * 2.8 +
    overhangAreaMm2 * 0.35 +
    estPeakAreaMm2 * 2.4 +
    heightMm * 2.2 +
    (sizeX * sizeY) * 0.06 +
    unsupportedMinima * MINIMA_PENALTY_PER_COUNT +
    flPenalty;

  return {
    rx, ry, rz,
    sizeX, sizeY, heightMm,
    overhangAreaMm2,
    noTouchOverhangMm2,
    aestheticOverhangMm2,
    projectedXYAreaMm2,
    estPeakAreaMm2,
    unsupportedMinima,
    firstLayerStart,
    stage1Penalty: penalty,
  };
}

/**
 * Membrane stiffness proxy at a candidate LCD center (cx, cy).
 * Higher value => closer to stiffer vat clamp walls / lower film deflection / less snap.
 */
function membraneStiffnessProxy(vat, cx, cy, sizeX, sizeY) {
  const [u, v] = lcdToVatCoords(vat, cx, cy);
  const halfL = 0.5 * vat.L_long_mm;
  const halfS = 0.5 * vat.L_short_mm;
  const distLong = Math.max(6.0, halfL - Math.abs(u) - 0.35 * sizeX);
  const distShort = Math.max(6.0, halfS - Math.abs(v) - 0.35 * sizeY);
  // Stiffness ~ T_long / distLong^2 + T_short / distShort^2
  const kMem = (vat.T_long_N_per_mm / (distLong * distLong)) + (vat.T_short_N_per_mm / (distShort * distShort));
  // Tilting vat peels from front (-short) toward hinge (+short); front (-v) drops first with clean peel angle,
  // while back (+v) near the hinge has low peel angle and snaps harder. Reward front-corner clamp proximity.
  const hingeBonus = vat.vat_type === "tilting" ? (1.0 - 0.32 * (v / halfS)) : 1.0;
  return kMem * hingeBonus;
}

/**
 * Extract fast representative redundant-tree support contacts for Stage 3 peel evaluation.
 */
function extractFastContacts(mesh, faceTags, cosOverhang, zMinPlate) {
  const verts = mesh.verts;
  const triCount = mesh.triCount;
  const cellSize = 4.0;
  const cells = new Map();
  const stride = Math.max(1, Math.floor(triCount / 40000));

  for (let t = 0; t < triCount; t += stride) {
    const tag = faceTags ? faceTags[t] : 0;
    if (tag === CLASS_NO_TOUCH) continue;
    const o = t * 9;
    const ax = verts[o], ay = verts[o + 1], az = verts[o + 2];
    const bx = verts[o + 3], by = verts[o + 4], bz = verts[o + 5];
    const cx = verts[o + 6], cy = verts[o + 7], cz = verts[o + 8];
    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const vx = cx - ax, vy = cy - ay, vz = cz - az;
    const crx = uy * vz - uz * vy;
    const cry = uz * vx - ux * vz;
    const crz = ux * vy - uy * vx;
    const len = Math.hypot(crx, cry, crz);
    if (len < 1e-10) continue;
    const nz = crz / len;
    if (nz >= -cosOverhang) continue;

    const mx = (ax + bx + cx) / 3;
    const my = (ay + by + cy) / 3;
    const mz = (az + bz + cz) / 3;
    if (mz < zMinPlate - 0.5) continue;

    const gx = Math.floor(mx / cellSize);
    const gy = Math.floor(my / cellSize);
    const key = gx * 4096 + gy;
    const prev = cells.get(key);
    if (!prev || mz < prev.zMm) {
      const isBaseAnchor = mz <= zMinPlate + 16.0 && tag !== CLASS_AESTHETIC;
      cells.set(key, {
        longMm: mx,
        shortMm: my,
        zMm: mz,
        kind: "tip",
        tipDiameterMm: isBaseAnchor ? 0.58 : (tag === CLASS_AESTHETIC ? 0.30 : (tag === CLASS_CRITICAL_EDGE ? 0.48 : 0.45)),
        neckDiameterMm: isBaseAnchor ? 1.15 : 1.05,
        trunkDiameterMm: 2.20,
        heightMm: Math.max(2.0, mz),
        lateralOffsetMm: isBaseAnchor ? 1.1 : 1.6,
        trunkCount: isBaseAnchor ? 3 : 2,
        braceSpacingMm: 10.0,
      });
    }
  }

  return Array.from(cells.values());
}

/**
 * Fast, physically grounded support estimate from Stage 3 overhang contacts.
 * Approximates tip count, shared multi-trunk support volume (mm^3), tallest support
 * height (mm), and elevated island/appendage tip count.
 */
function estimateSupportCost(contacts, zMinPlate, unsupportedMinima = 0) {
  const n = contacts ? contacts.length : 0;
  if (n === 0) {
    return {
      tipCount: 0,
      volumeMm3: 0,
      maxHeightMm: 0,
      appendageTips: Math.max(0, Number.isFinite(unsupportedMinima) ? unsupportedMinima : 0),
    };
  }

  // Bin contacts on the same 4 mm grid to identify isolated elevated downward local minima.
  const cellSize = 4.0;
  const grid = new Map();
  let maxHeightMm = 0;
  let volumeMm3 = 0;

  for (let i = 0; i < n; i++) {
    const c = contacts[i];
    const h = Math.max(0.5, Number(c.zMm ?? 0));
    if (h > maxHeightMm) maxHeightMm = h;

    const dTip = Number(c.tipDiameterMm ?? 0.45);
    const dNeck = Number(c.neckDiameterMm ?? 1.05);
    const dTrunk = Number(c.trunkDiameterMm ?? 2.20);
    const trunkCount = Math.max(1, Math.round(Number(c.trunkCount ?? 2)));
    const lTip = Math.min(2.0, 0.25 * h);
    const lNeck = Math.min(4.0, 0.35 * h);
    const lTrunk = Math.max(0.0, h - lTip - lNeck);

    const aTip = 0.25 * Math.PI * dTip * dTip;
    const aNeck = 0.25 * Math.PI * dNeck * dNeck;
    const aTrunk = 0.25 * Math.PI * dTrunk * dTrunk;
    // Assume partial trunk sharing across nearby tips (0.55x) plus modest bracing & raft allowance.
    const rawVol =
      0.5 * (aTip + aNeck) * lTip +
      aNeck * lNeck +
      0.55 * aTrunk * lTrunk * (1.0 + 0.35 * (trunkCount - 1)) +
      0.10 * h +
      2.4;
    volumeMm3 += rawVol;

    const gx = Math.floor(c.longMm / cellSize);
    const gy = Math.floor(c.shortMm / cellSize);
    grid.set(gx * 4096 + gy, { gx, gy, z: c.zMm });
  }

  // Count elevated overhang contacts that sit at or below all neighboring contacts
  // (isolated appendage/island starts above the plate band).
  let localMinContacts = 0;
  const elevatedCutoff = zMinPlate + 6.0;
  for (const node of grid.values()) {
    if (node.z <= elevatedCutoff) continue;
    let isLocalMin = true;
    for (let dy = -1; dy <= 1 && isLocalMin; dy++) {
      for (let dx = -1; dx <= 1; dx++) {
        if (dx === 0 && dy === 0) continue;
        const nb = grid.get((node.gx + dx) * 4096 + (node.gy + dy));
        if (nb && nb.z < node.z - 0.6) {
          isLocalMin = false;
          break;
        }
      }
    }
    if (isLocalMin) localMinContacts++;
  }

  const minimaFloor = Math.max(0, Number.isFinite(unsupportedMinima) ? unsupportedMinima : 0);
  const appendageTips = Math.max(localMinContacts, minimaFloor);

  return {
    tipCount: n,
    volumeMm3: Number(volumeMm3.toFixed(1)),
    maxHeightMm: Number(maxHeightMm.toFixed(2)),
    appendageTips,
  };
}

/**
 * Measure exact first-layer footprint (type, span, area) and early 0-3 mm area ramp on a posed mesh.
 */
function measureFirstLayerStartMesh(mesh, pixelMm = 0.85) {
  const zMin = mesh.bounds.zMin;
  const zMax = mesh.bounds.zMax;
  const partH = Math.max(0.1, zMax - zMin);
  const z0 = zMin + Math.min(0.08, partH * 0.25);
  const s0 = sliceMeshAtZ(mesh, z0, pixelMm);

  let area0 = s0.empty ? 0 : s0.areaMm2;
  let majorMm = 0;
  let minorMm = 0;
  if (!s0.empty && s0.mask) {
    const nL = s0.nLong, nS = s0.nShort, mask = s0.mask;
    let cnt = 0, sumX = 0, sumY = 0, sumXX = 0, sumYY = 0, sumXY = 0;
    let minI = nL, maxI = -1, minJ = nS, maxJ = -1;
    for (let j = 0; j < nS; j++) {
      const row = j * nL;
      for (let i = 0; i < nL; i++) {
        if (!mask[row + i]) continue;
        cnt++;
        sumX += i;
        sumY += j;
        sumXX += i * i;
        sumYY += j * j;
        sumXY += i * j;
        if (i < minI) minI = i; if (i > maxI) maxI = i;
        if (j < minJ) minJ = j; if (j > maxJ) maxJ = j;
      }
    }
    if (cnt > 0) {
      const inv = 1 / cnt;
      const mx = sumX * inv, my = sumY * inv;
      const vxx = Math.max(0, sumXX * inv - mx * mx);
      const vyy = Math.max(0, sumYY * inv - my * my);
      const vxy = sumXY * inv - mx * my;
      const tr = vxx + vyy;
      const disc = Math.sqrt(Math.max(0, (vxx - vyy) * (vxx - vyy) + 4 * vxy * vxy));
      const lMax = 0.5 * (tr + disc);
      const lMin = Math.max(0, 0.5 * (tr - disc));
      majorMm = Math.max(pixelMm, Math.sqrt(12 * lMax) * pixelMm);
      minorMm = Math.max(pixelMm, Math.sqrt(12 * lMin) * pixelMm);
      const diag = Math.hypot((maxI - minI + 1) * pixelMm, (maxJ - minJ + 1) * pixelMm);
      if (majorMm > diag) majorMm = diag;
    }
  }

  // Sample slices over the first ~3 mm above zMin for the early area ramp (mm^2 / mm).
  const probeOffsets = [1.0, 2.0, 3.0];
  let maxEarlyArea = area0;
  let lastZ = z0;
  for (let p = 0; p < probeOffsets.length; p++) {
    const zp = zMin + probeOffsets[p];
    if (zp >= zMax - 0.05) continue;
    const sp = sliceMeshAtZ(mesh, zp, Math.max(1.0, pixelMm));
    if (!sp.empty && sp.areaMm2 > maxEarlyArea) maxEarlyArea = sp.areaMm2;
    lastZ = zp;
  }
  const dz = Math.max(0.5, lastZ - z0);
  const earlyAreaRamp = Math.max(0, (maxEarlyArea - area0) / dz);
  const type = classifyFirstLayerFootprint(area0, majorMm, minorMm);

  return {
    type,
    spanMm: Number(majorMm.toFixed(2)),
    areaMm2: Number(area0.toFixed(1)),
    earlyAreaRamp: Number(earlyAreaRamp.toFixed(2)),
    minorMm: Number(minorMm.toFixed(2)),
  };
}

/**
 * Evaluate one full candidate with real Phase 2 runPeelSim (Stage 3).
 */
function evaluateCandidateStage3(positions, faceTags, origBounds, cand, simParams, opts) {
  const cosOverhang = Math.cos(opts.overhangAngleDeg * DEG);
  const mesh = transformToEngineMesh(
    positions,
    origBounds,
    cand.rx, cand.ry, cand.rz,
    cand.plateCenterX, cand.plateCenterY,
    cand.targetMinZ
  );

  const zLo = mesh.bounds.zMin + 2.0;
  const zHi = Math.max(zLo + 2.0, mesh.bounds.zMax - 4.0);
  const nLayers = Math.max(6, opts.stage3Layers);
  const contacts = extractFastContacts(mesh, faceTags, cosOverhang, mesh.bounds.zMin);

  const layers = [];
  let peakAreaMm2 = 0;

  for (let i = 0; i < nLayers; i++) {
    const frac = nLayers > 1 ? i / (nLayers - 1) : 0.5;
    const z = zLo + frac * Math.max(1.0, zHi - zLo);
    const ps = sliceMeshAtZ(mesh, z, opts.stage3PixelMm);
    if (ps.empty) continue;
    if (ps.areaMm2 > peakAreaMm2) peakAreaMm2 = ps.areaMm2;

    // Active support points at this Z (contacts whose tip Z >= layer Z)
    const supPts = [];
    for (let c = 0; c < contacts.length; c++) {
      if (contacts[c].zMm >= z - 0.5) {
        supPts.push([contacts[c].longMm, contacts[c].shortMm]);
      }
    }

    layers.push({
      zMm: Number(z.toFixed(2)),
      partSlice: ps,
      supportPoints: supPts,
      partAreaMm2: ps.areaMm2,
      partPerimeterMm: ps.perimeterMm,
      minWallMm: ps.minWallMm,
    });
  }

  const peel = runPeelSim({
    vat: simParams.vat,
    resin: simParams.resin,
    layers,
    contacts,
    isLcdOrigin: true,
    gridStepMm: opts.stage3GridStepMm,
    includeFields: false,
  });

  const heightMm = mesh.bounds.zMax - mesh.bounds.zMin;
  const peelMargin = peel.minMargin;
  const firstLayerStart = measureFirstLayerStartMesh(mesh, Math.min(opts.stage3PixelMm, 1.0));
  const supportEstimate = estimateSupportCost(contacts, mesh.bounds.zMin, cand.unsupportedMinima ?? 0);
  const cupInfo = detectSuctionCups(mesh);

  // First-layer start penalty: penalizes long abrupt edge/face starts relative to clean corner starts.
  // Tall parts resting on a flat base (self-supporting) take a lighter face penalty than thin flat plates.
  const isSelfSupportingBase =
    firstLayerStart.type === "face" &&
    firstLayerStart.spanMm > 1.0 &&
    heightMm >= firstLayerStart.spanMm * 0.9;
  const flPenalty =
    firstLayerStart.type === "corner"
      ? Math.min(4.0, firstLayerStart.earlyAreaRamp * 0.03)
      : isSelfSupportingBase
        ? Math.min(
            14.0,
            4.0 +
            Math.max(0, firstLayerStart.spanMm - 14.0) * 0.14 +
            Math.min(6.0, firstLayerStart.areaMm2 * 0.005)
          )
        : Math.min(
            36.0,
            (firstLayerStart.type === "face" ? 10.0 : 7.0) +
            Math.max(0, firstLayerStart.spanMm - 10.0) * 0.26 +
            Math.min(14.0, firstLayerStart.areaMm2 * 0.012) +
            Math.min(7.0, Math.max(0, firstLayerStart.earlyAreaRamp - 40.0) * 0.04)
          );
  const minimaPenalty = Number.isFinite(cand.unsupportedMinima) && cand.unsupportedMinima > 0
    ? cand.unsupportedMinima * 7.0
    : 0.0;
  // Balanced support-cost term: rewards poses with fewer elevated appendage tips, shorter stems,
  // and lower support resin volume without overwhelming peel margin on thin plates.
  const supportCostPenalty =
    Math.min(18.0, supportEstimate.tipCount * 0.06) +
    Math.min(16.0, supportEstimate.volumeMm3 * 0.0018) +
    Math.min(10.0, supportEstimate.maxHeightMm * 0.08) +
    Math.min(20.0, supportEstimate.appendageTips * 1.1);
  // Penalize unvented suction cups / trapped air-resin pockets detected via top-down cavity flood-fill.
  const cupPenalty =
    cupInfo.cupCount > 0
      ? Math.min(
          280.0,
          180.0 +
          cupInfo.cupCount * 40.0 +
          cupInfo.maxCupVolumeMm3 * 0.005 +
          cupInfo.maxCupAreaMm2 * 0.03
        )
      : 0.0;

  // Composite score (higher is better):
  // - Strongly rewards peel margin (especially crossing STOP 1.0x and WARN 3.0x)
  // - Strongly penalizes No-Touch overhangs
  // - Moderately penalizes Aesthetic overhangs, peak cross-section area, height, and abrupt first-layer starts
  const marginScore =
    Math.min(peelMargin, 6.0) * 42.0 +
    (peelMargin >= simParams.resin.peelMarginStop ? 28.0 : -35.0 * (simParams.resin.peelMarginStop - peelMargin)) +
    (peelMargin >= simParams.resin.peelMarginWarn ? 18.0 : 0.0);

  const penalty =
    cand.noTouchOverhangMm2 * 0.14 +
    cand.aestheticOverhangMm2 * 0.025 +
    peakAreaMm2 * 0.012 +
    heightMm * 0.18 +
    flPenalty +
    minimaPenalty +
    supportCostPenalty +
    cupPenalty;

  const score = Number((marginScore - penalty).toFixed(2));

  const rationaleParts = [];
  if (cand.rx === 0 && cand.ry === 0 && cand.rz === 0) {
    rationaleParts.push("Baseline orientation");
  } else {
    rationaleParts.push("Tilted (" + cand.rx + ", " + cand.ry + ", " + cand.rz + " deg)");
  }
  if (cand.posLabel && cand.posLabel !== "center") {
    rationaleParts.push("shifted " + cand.posLabel + " toward stiffer vat film edge");
  } else {
    rationaleParts.push("centered on build plate");
  }
  rationaleParts.push(
    "peel margin " + peelMargin.toFixed(2) + "x (" + peel.verdict + ", " + peel.dominantFailureMode + " at z=" + peel.worstLayerZMm.toFixed(1) + " mm)"
  );
  if (Number.isFinite(cand.unsupportedMinima)) {
    rationaleParts.push(cand.unsupportedMinima + " unsupported local minima");
  }
  rationaleParts.push(
    "first-layer " + firstLayerStart.type + " start (span " + firstLayerStart.spanMm.toFixed(1) + " mm, area " + firstLayerStart.areaMm2.toFixed(0) + " mm2, ramp " + firstLayerStart.earlyAreaRamp.toFixed(1) + " mm2/mm)"
  );
  rationaleParts.push(
    "est. " + supportEstimate.tipCount + " tips (" + supportEstimate.appendageTips + " appendage), " +
    supportEstimate.volumeMm3.toFixed(0) + " mm3, maxH " + supportEstimate.maxHeightMm.toFixed(1) + " mm"
  );
  if (cupInfo.cupCount > 0) {
    rationaleParts.push(
      cupInfo.cupCount + " suction cup" + (cupInfo.cupCount === 1 ? "" : "s") +
      " (max " + cupInfo.maxCupVolumeMm3.toFixed(0) + " mm3, " + cupInfo.maxCupAreaMm2.toFixed(0) + " mm2)"
    );
  }
  if (cand.noTouchOverhangMm2 < 1.0) {
    rationaleParts.push("zero No-Touch overhang");
  } else {
    rationaleParts.push("No-Touch overhang " + cand.noTouchOverhangMm2.toFixed(0) + " mm2");
  }

  return {
    label: cand.label,
    posLabel: cand.posLabel,
    rotationDeg: { rx: cand.rx, ry: cand.ry, rz: cand.rz },
    offsetMm: {
      x: Number((cand.plateCenterX - origBounds.cx).toFixed(2)),
      y: Number((cand.plateCenterY - origBounds.cy).toFixed(2)),
      z: Number(cand.targetMinZ.toFixed(2)),
    },
    plateCenterMm: {
      x: Number(cand.plateCenterX.toFixed(2)),
      y: Number(cand.plateCenterY.toFixed(2)),
    },
    peelMargin: Number(peelMargin.toFixed(3)),
    verdict: peel.verdict,
    dominantFailureMode: peel.dominantFailureMode,
    worstZMm: Number(peel.worstLayerZMm.toFixed(2)),
    peakAreaMm2: Number(peakAreaMm2.toFixed(1)),
    heightMm: Number(heightMm.toFixed(2)),
    noTouchOverhangMm2: Number(cand.noTouchOverhangMm2.toFixed(1)),
    aestheticOverhangMm2: Number(cand.aestheticOverhangMm2.toFixed(1)),
    unsupportedMinima: cand.unsupportedMinima ?? null,
    firstLayerStart: {
      type: firstLayerStart.type,
      spanMm: firstLayerStart.spanMm,
      areaMm2: firstLayerStart.areaMm2,
      earlyAreaRamp: firstLayerStart.earlyAreaRamp,
    },
    supportEstimate,
    cupCount: cupInfo.cupCount,
    maxCupVolumeMm3: cupInfo.maxCupVolumeMm3,
    maxCupAreaMm2: cupInfo.maxCupAreaMm2,
    score,
    rationale: rationaleParts.join("; "),
    _mcData: { layers, contacts },
  };
}

/**
 * Measure first-layer peel margin over the opening 3 mm above zMin using Phase 2 runPeelSim.
 */
function measureEarlyPeelMargin(mesh, contacts, simParams, pixelMm = 1.0, gridStepMm = 4.0) {
  const zMin = mesh.bounds.zMin;
  const zMax = mesh.bounds.zMax;
  const offsets = [0.15, 0.5, 1.0, 2.0, 3.0];
  const layers = [];
  for (let i = 0; i < offsets.length; i++) {
    const z = zMin + offsets[i];
    if (z >= zMax - 0.05) continue;
    const ps = sliceMeshAtZ(mesh, z, pixelMm);
    if (ps.empty) continue;
    const supPts = [];
    for (let c = 0; c < contacts.length; c++) {
      if (contacts[c].zMm >= z - 0.8) supPts.push([contacts[c].longMm, contacts[c].shortMm]);
    }
    layers.push({
      zMm: Number(z.toFixed(2)),
      partSlice: ps,
      supportPoints: supPts,
      partAreaMm2: ps.areaMm2,
      partPerimeterMm: ps.perimeterMm,
      minWallMm: ps.minWallMm,
    });
  }
  if (!layers.length) return { minMargin: 0, dominantFailureMode: "empty_slice", worstZMm: zMin };
  const peel = runPeelSim({
    vat: simParams.vat,
    resin: simParams.resin,
    layers,
    contacts,
    isLcdOrigin: true,
    gridStepMm,
    includeFields: false,
  });
  return {
    minMargin: Number(peel.minMargin.toFixed(3)),
    dominantFailureMode: peel.dominantFailureMode,
    worstZMm: Number(peel.worstLayerZMm.toFixed(2)),
  };
}

/**
 * Step 4: For flat-edged parts, evaluate single-axis continuous notched-blade edge starts
 * against the best 2-axis corner start using first-layer peel margin.
 */
function compareBladeEdgeVsCornerStart(positions, faceTags, origBounds, evaluated, simParams, opts, plateInfo) {
  const triCount = Math.floor(positions.length / 9);
  if (triCount > 60000) return null;

  // Locate best 2-axis corner start already evaluated in Stage 3.
  const cornerCand = evaluated.find((c) => {
    const rx = Math.abs(c.rotationDeg.rx), ry = Math.abs(c.rotationDeg.ry);
    return rx >= 8 && ry >= 8 && c.firstLayerStart && c.firstLayerStart.type === "corner";
  });
  if (!cornerCand) return null;

  const cosOverhang = Math.cos(opts.overhangAngleDeg * DEG);
  const cornerMesh = transformToEngineMesh(
    positions, origBounds,
    cornerCand.rotationDeg.rx, cornerCand.rotationDeg.ry, cornerCand.rotationDeg.rz,
    cornerCand.plateCenterMm.x, cornerCand.plateCenterMm.y, cornerCand.offsetMm.z
  );
  const cornerContacts = extractFastContacts(cornerMesh, faceTags, cosOverhang, cornerMesh.bounds.zMin);
  // Ensure corner tip contact anchors the opening layers when overhang discretization misses the sub-4mm tip.
  if (!cornerContacts.some((c) => c.zMm <= cornerMesh.bounds.zMin + 0.35)) {
    const lowX = 0.5 * (cornerMesh.bounds.longMin + cornerMesh.bounds.longMax);
    const lowY = 0.5 * (cornerMesh.bounds.shortMin + cornerMesh.bounds.shortMax);
    let bestZ = Infinity, bx = lowX, by = lowY;
    for (let i = 0; i < cornerMesh.verts.length; i += 3) {
      const z = cornerMesh.verts[i + 2];
      if (z < bestZ) { bestZ = z; bx = cornerMesh.verts[i]; by = cornerMesh.verts[i + 1]; }
    }
    cornerContacts.push({
      longMm: bx, shortMm: by, zMm: Math.max(0.5, bestZ),
      kind: "tip", tipDiameterMm: 0.58, neckDiameterMm: 1.15, trunkDiameterMm: 2.20,
      heightMm: Math.max(2.0, bestZ), lateralOffsetMm: 1.1, trunkCount: 3, braceSpacingMm: 10.0,
    });
  }
  const cornerEarly = measureEarlyPeelMargin(cornerMesh, cornerContacts, simParams, Math.min(opts.stage3PixelMm, 1.0), opts.stage3GridStepMm);

  // Test canonical single-axis edge-start tilts at front-right / front-left (stiffest front clamp corners).
  const singleAxisRots = [
    { rx: 45, ry: 0, rz: 0 },
    { rx: 45, ry: 0, rz: 90 },
    { rx: 0, ry: 45, rz: 0 },
    { rx: -45, ry: 0, rz: 90 },
  ];
  const { usableMinX, usableMaxX, usableMinY, usableMaxY, centerPlateX, centerPlateY } = plateInfo;
  const maxSpanX = Math.max(10, usableMaxX - usableMinX);
  const maxSpanY = Math.max(10, usableMaxY - usableMinY);

  let bestBlade = null;
  for (let r = 0; r < singleAxisRots.length; r++) {
    const rot = singleAxisRots[r];
    const tmp = transformToEngineMesh(positions, origBounds, rot.rx, rot.ry, rot.rz, centerPlateX, centerPlateY, opts.targetClearanceMm);
    const sx = tmp.bounds.longMax - tmp.bounds.longMin;
    const sy = tmp.bounds.shortMax - tmp.bounds.shortMin;
    const sz = tmp.bounds.zMax - tmp.bounds.zMin;
    if (sx > maxSpanX || sy > maxSpanY || sz > opts.maxHeightMm) continue;

    const placeOptions = opts.allowOffCenter
      ? [
          { x: Math.max(centerPlateX, usableMaxX - 0.5 * sx), y: Math.min(centerPlateY, usableMinY + 0.5 * sy), posLabel: "front-right" },
          { x: Math.min(centerPlateX, usableMinX + 0.5 * sx), y: Math.min(centerPlateY, usableMinY + 0.5 * sy), posLabel: "front-left" },
        ]
      : [{ x: centerPlateX, y: centerPlateY, posLabel: "center" }];

    // Pick stiffest front placement for this rotation.
    placeOptions.sort((a, b) =>
      membraneStiffnessProxy(simParams.vat, b.x, b.y, sx, sy) - membraneStiffnessProxy(simParams.vat, a.x, a.y, sx, sy)
    );
    const pl = placeOptions[0];
    const mesh = transformToEngineMesh(positions, origBounds, rot.rx, rot.ry, rot.rz, pl.x, pl.y, opts.targetClearanceMm);

    const edgeRuns = detectGeometricEdgeRuns(
      {
        positions: mesh.verts,
        tags: faceTags,
        bounds: {
          minX: mesh.bounds.longMin, maxX: mesh.bounds.longMax,
          minY: mesh.bounds.shortMin, maxY: mesh.bounds.shortMax,
          minZ: mesh.bounds.zMin, maxZ: mesh.bounds.zMax,
        },
      },
      { bladeMode: "on", bladeMaxHeightMm: 18.0, bladeMinRunLengthMm: 8.0 }
    );
    // Keep runs along the starting low edge (within 2.5 mm of zMin).
    const lowRuns = edgeRuns.filter((pts) => {
      let minZ = Infinity;
      for (let i = 0; i < pts.length; i++) if (pts[i].z < minZ) minZ = pts[i].z;
      return minZ <= mesh.bounds.zMin + 2.5;
    });
    if (!lowRuns.length) continue;

    const blades = lowRuns
      .map((pts, idx) => planNotchedBladeRun(pts, { bladeMode: "on" }, idx, 0.8))
      .filter(Boolean);
    if (!blades.length) continue;

    const totalBladeLen = blades.reduce((acc, b) => acc + Number(b.lengthMm || 0), 0);
    if (totalBladeLen < 10.0) continue;

    const bContacts = bladePeelContacts(blades);
    const tipContacts = extractFastContacts(mesh, faceTags, cosOverhang, mesh.bounds.zMin);
    const combinedContacts = bContacts.concat(tipContacts);

    const bladeEarly = measureEarlyPeelMargin(mesh, combinedContacts, simParams, Math.min(opts.stage3PixelMm, 1.0), opts.stage3GridStepMm);

    // Also run full-height peel summary for reporting & potential promotion.
    const flStart = measureFirstLayerStartMesh(mesh, Math.min(opts.stage3PixelMm, 1.0));
    const supEst = estimateSupportCost(combinedContacts, mesh.bounds.zMin, 0);
    const entry = {
      rotationDeg: rot,
      offsetMm: {
        x: Number((pl.x - origBounds.cx).toFixed(2)),
        y: Number((pl.y - origBounds.cy).toFixed(2)),
        z: Number(opts.targetClearanceMm.toFixed(2)),
      },
      plateCenterMm: { x: Number(pl.x.toFixed(2)), y: Number(pl.y.toFixed(2)) },
      posLabel: pl.posLabel,
      bladeCount: blades.length,
      bladeLengthMm: Number(totalBladeLen.toFixed(2)),
      firstLayerPeelMargin: bladeEarly.minMargin,
      firstLayerFailureMode: bladeEarly.dominantFailureMode,
      firstLayerSpanMm: flStart.spanMm,
      firstLayerStart: {
        type: flStart.type,
        spanMm: flStart.spanMm,
        areaMm2: flStart.areaMm2,
        earlyAreaRamp: flStart.earlyAreaRamp,
      },
      supportEstimate: supEst,
      heightMm: Number((mesh.bounds.zMax - mesh.bounds.zMin).toFixed(2)),
      _mesh: mesh,
      _contacts: combinedContacts,
    };
    if (!bestBlade || entry.firstLayerPeelMargin > bestBlade.firstLayerPeelMargin) {
      bestBlade = entry;
    }
  }

  if (!bestBlade) return null;

  const chosenMode = bestBlade.firstLayerPeelMargin > cornerEarly.minMargin ? "blade_edge" : "corner";
  const marginDelta = Number((bestBlade.firstLayerPeelMargin - cornerEarly.minMargin).toFixed(3));

  const comparison = {
    applicable: true,
    cornerStart: {
      rotationDeg: { ...cornerCand.rotationDeg },
      offsetMm: { ...cornerCand.offsetMm },
      posLabel: cornerCand.posLabel,
      firstLayerPeelMargin: cornerEarly.minMargin,
      firstLayerFailureMode: cornerEarly.dominantFailureMode,
      peelMargin: cornerCand.peelMargin,
      firstLayerSpanMm: cornerCand.firstLayerStart.spanMm,
      score: cornerCand.score,
    },
    bladeEdgeStart: {
      rotationDeg: { ...bestBlade.rotationDeg },
      offsetMm: { ...bestBlade.offsetMm },
      posLabel: bestBlade.posLabel,
      bladeCount: bestBlade.bladeCount,
      bladeLengthMm: bestBlade.bladeLengthMm,
      firstLayerPeelMargin: bestBlade.firstLayerPeelMargin,
      firstLayerFailureMode: bestBlade.firstLayerFailureMode,
      firstLayerSpanMm: bestBlade.firstLayerSpanMm,
    },
    chosenMode,
    marginDelta,
  };

  return { comparison, bestBlade, cornerCand };
}

/**
 * Coarse-to-fine Auto-Pose Search.
 *
 * @param {Float32Array | { positions?: Float32Array, verts?: Float32Array, faceTags?: Uint8Array, tags?: Uint8Array }} partMesh
 * @param {object} [userOptions]
 */
export function searchAutoPose(partMesh, userOptions = {}) {
  const t0 = now();
  const opts = { ...DEFAULT_AUTOPOSE_OPTIONS, ...userOptions };
  const positions = partMesh instanceof Float32Array ? partMesh : (partMesh.positions || partMesh.verts);
  if (!positions || positions.length < 9) {
    throw new Error("searchAutoPose requires a non-empty triangle mesh.");
  }
  const faceTags = opts.faceTags || (partMesh instanceof Float32Array ? null : (partMesh.faceTags || partMesh.tags || null));

  const cal = mergeCalibration(DEFAULT_CALIBRATION_PROFILE, opts.calibration || {});
  const simParams = toPeelSimParams(cal);
  const vat = simParams.vat;

  // Usable XY placement bounds: stay inside LCD print area (and inside optional plateBounds)
  const lcdW = vat.lcd_long_mm;
  const lcdH = vat.lcd_short_mm;
  const pb = opts.plateBounds || { minX: 0, maxX: lcdW, minY: 0, maxY: lcdH };
  const usableMinX = Math.max(pb.minX ?? 0, 0) + opts.plateMarginMm;
  const usableMaxX = Math.min(pb.maxX ?? lcdW, lcdW) - opts.plateMarginMm;
  const usableMinY = Math.max(pb.minY ?? 0, 0) + opts.plateMarginMm;
  const usableMaxY = Math.min(pb.maxY ?? lcdH, lcdH) - opts.plateMarginMm;
  const maxSpanX = Math.max(10, usableMaxX - usableMinX);
  const maxSpanY = Math.max(10, usableMaxY - usableMinY);

  const origBounds = computeBounds(positions);
  const cosOverhang = Math.cos(opts.overhangAngleDeg * DEG);
  const sample = buildSampledFaces(positions, faceTags, origBounds, opts.maxSampleTris);

  if (opts.onProgress) opts.onProgress({ stage: 1, pct: 10, detail: "Global orientation sweep" });

  // ------------------------------------------------------------------ Stage 1: Global orientation sweep
  // Coarse-to-fine multi-stage sweep resolved to 1 deg on rx, ry and rz:
  //   Stage 1: globalAngleStepDeg grid over the full orientation space (rx/rz -180..180, ry -90..90)
  //   Stage 1b: 3 deg sweep of the local neighborhood around the top diverse basins
  //   Stage 1c: 1 deg sweep (neighborhood + coordinate descent + per-axis line sweeps) around each basin
  const globalStep = Math.max(5, Math.round(Number(opts.globalAngleStepDeg ?? 6)));
  const mediumStep = 3;
  const sweepSample = buildSampledFaces(positions, faceTags, origBounds, Math.min(opts.maxSampleTris, 900));
  const minimaCloud = buildMinimaCloud(positions, origBounds);
  sample.minimaCloud = minimaCloud;
  sweepSample.minimaCloud = minimaCloud;
  const wrap180 = (a) => {
    let v = Math.round(a);
    while (v > 180) v -= 360;
    while (v < -180) v += 360;
    return v;
  };
  const orientScores = [];
  const seenOrient = new Set();
  let baselineOrient = null;
  const addOrient = (rx, ry, rz) => {
    rx = wrap180(rx); ry = Math.round(ry); rz = wrap180(rz);
    const key = rx + "," + ry + "," + rz;
    if (seenOrient.has(key)) return null;
    seenOrient.add(key);
    const sc = scoreOrientationFast(sweepSample, rx, ry, rz, cosOverhang, maxSpanX, maxSpanY, opts.maxHeightMm);
    if (!sc) return null;
    orientScores.push(sc);
    return sc;
  };

  for (let rx = -180; rx < 180; rx += globalStep) {
    for (let ry = -90; ry <= 90; ry += globalStep) {
      if (!opts.allowYawSearch) { addOrient(rx, ry, 0); continue; }
      for (let rz = -180; rz < 180; rz += globalStep) addOrient(rx, ry, rz);
    }
  }
  // Anchor orientations (0/0/0 baseline and 90 deg yaw) are always scored
  addOrient(0, 0, 0);
  if (opts.allowYawSearch) addOrient(0, 0, 90);
  const globalCount = orientScores.length;

  // Fallback if baseline somehow exceeded strict LCD bounds
  baselineOrient = orientScores.find(o => o.rx === 0 && o.ry === 0 && o.rz === 0) || null;
  if (!baselineOrient) {
    baselineOrient = scoreOrientationFast(sample, 0, 0, 0, cosOverhang, 9999, 9999, 9999);
  }
  // Score everything on the sweep sample so penalties are comparable across stages.
  orientScores.sort((a, b) => a.stage1Penalty - b.stage1Penalty || a.rx - b.rx || a.ry - b.ry || a.rz - b.rz);

  // Pick diverse basins from the global sweep (at least 15 deg apart)
  const basinSeeds = [];
  const basinTarget = Math.max(opts.stage1KeepCount, Math.round(Number(opts.refineBasinCount ?? 10)));
  for (let i = 0; i < orientScores.length && basinSeeds.length < basinTarget; i++) {
    const o = orientScores[i];
    let tooClose = false;
    for (let k = 0; k < basinSeeds.length; k++) {
      const p = basinSeeds[k];
      const dAng = Math.hypot(wrapDelta(o.rx - p.rx), o.ry - p.ry, wrapDelta(o.rz - p.rz) * 0.7);
      if (dAng < 15.0) { tooClose = true; break; }
    }
    if (!tooClose) basinSeeds.push(o);
  }

  const yawOk = (rz) => opts.allowYawSearch || wrap180(rz) === 0;
  const evalCached = (rx, ry, rz) => {
    rx = wrap180(rx); ry = Math.round(ry); rz = wrap180(rz);
    if (!yawOk(rz)) return null;
    const key = rx + "," + ry + "," + rz;
    if (refineCache.has(key)) return refineCache.get(key);
    const sc = scoreOrientationFast(sweepSample, rx, ry, rz, cosOverhang, maxSpanX, maxSpanY, opts.maxHeightMm);
    refineCache.set(key, sc);
    if (sc && !seenOrient.has(key)) { seenOrient.add(key); orientScores.push(sc); }
    return sc;
  };
  const refineCache = new Map();
  const better = (a, b) => a && (!b || a.stage1Penalty < b.stage1Penalty - 1e-9);
  let mediumCount = 0;
  let fineCount = 0;

  // ---------------------------------------------------------- Stage 1b: 3 deg neighborhood sweep around each basin
  if (opts.onProgress) opts.onProgress({ stage: 1, pct: 20, detail: "Refining top orientations in 3 deg steps" });
  const mediumBest = [];
  for (const seed of basinSeeds) {
    let best = seed;
    const R = globalStep;
    for (let dx = -R; dx <= R; dx += mediumStep) {
      for (let dy = -R; dy <= R; dy += mediumStep) {
        for (let dz = (opts.allowYawSearch ? -R : 0); dz <= R; dz += mediumStep) {
          const sc = evalCached(seed.rx + dx, seed.ry + dy, seed.rz + dz);
          mediumCount++;
          if (better(sc, best)) best = sc;
        }
      }
    }
    mediumBest.push(best);
  }

  // ---------------------------------------------------------- Stage 1c: true 1 deg sweep around each basin
  if (opts.onProgress) opts.onProgress({ stage: 1, pct: 26, detail: "Refining orientations to 1 deg" });
  const fineBest = [];
  const fineOneDeg = (start) => {
    let best = start;
    // 1 deg neighborhood: all offsets -2..2 on each axis
    for (let dx = -2; dx <= 2; dx++) {
      for (let dy = -2; dy <= 2; dy++) {
        for (let dz = (opts.allowYawSearch ? -2 : 0); dz <= 2; dz++) {
          const sc = evalCached(best.rx + dx, best.ry + dy, best.rz + dz);
          fineCount++;
          if (better(sc, best)) best = sc;
        }
      }
    }
    // 1 deg coordinate descent (with diagonals) until a local optimum at 1 deg precision
    for (let round = 0; round < 12; round++) {
      let improved = false;
      const axes = opts.allowYawSearch ? [0, 1, 2] : [0, 1];
      const trials = [];
      for (const ax of axes) for (const d of [-1, 1]) { const t = [0, 0, 0]; t[ax] = d; trials.push(t); }
      for (let a = 0; a < axes.length; a++) {
        for (let b = a + 1; b < axes.length; b++) {
          for (const sa of [-1, 1]) for (const sb of [-1, 1]) {
            const t = [0, 0, 0]; t[axes[a]] = sa; t[axes[b]] = sb; trials.push(t);
          }
        }
      }
      for (const t of trials) {
        const sc = evalCached(best.rx + t[0], best.ry + t[1], best.rz + t[2]);
        fineCount++;
        if (better(sc, best)) { best = sc; improved = true; }
      }
      if (!improved) break;
    }
    // 1 deg line sweeps along each axis (+/- mediumStep neighborhood) so no 1 deg improvement is missed
    for (let pass = 0; pass < 2; pass++) {
      let improved = false;
      const axes = opts.allowYawSearch ? [0, 1, 2] : [0, 1];
      for (const ax of axes) {
        const base = [best.rx, best.ry, best.rz];
        for (let d = -mediumStep - 2; d <= mediumStep + 2; d++) {
          if (d === 0) continue;
          const t = base.slice(); t[ax] += d;
          const sc = evalCached(t[0], t[1], t[2]);
          fineCount++;
          if (better(sc, best)) { best = sc; improved = true; }
        }
      }
      if (!improved) break;
    }
    return best;
  };
  for (const m of mediumBest) fineBest.push(fineOneDeg(m));

  orientScores.sort((a, b) => a.stage1Penalty - b.stage1Penalty || a.rx - b.rx || a.ry - b.ry || a.rz - b.rz);

  // Deduplicate top orientations (at least 15 deg apart in angle space)
  const topOrients = [];
  for (let i = 0; i < orientScores.length && topOrients.length < opts.stage1KeepCount; i++) {
    const o = orientScores[i];
    let tooClose = false;
    for (let k = 0; k < topOrients.length; k++) {
      const p = topOrients[k];
      const dAng = Math.hypot(o.rx - p.rx, o.ry - p.ry, (o.rz - p.rz) * 0.7);
      if (dAng < 15.0) { tooClose = true; break; }
    }
    if (!tooClose) topOrients.push(o);
  }

  // Always include baseline (0,0,0) and 90-deg yaw (0,0,90) in Stage 2 so off-center & plate-axis swaps are always tested
  if (!topOrients.some(o => o.rx === 0 && o.ry === 0 && o.rz === 0)) {
    topOrients.push(baselineOrient);
  }
  if (opts.allowYawSearch && !topOrients.some(o => o.rx === 0 && o.ry === 0 && o.rz === 90)) {
    const yaw90 = orientScores.find(o => o.rx === 0 && o.ry === 0 && o.rz === 90);
    if (yaw90) topOrients.push(yaw90);
  }

  // Re-score the orientations that continue to Stage 2 on the full Stage 1 sample so placement
  // sizes and overhang penalties match the full-resolution proxy (sweep sample is only for coverage).
  for (let i = 0; i < topOrients.length; i++) {
    const o = topOrients[i];
    const full = scoreOrientationFast(sample, o.rx, o.ry, o.rz, cosOverhang, maxSpanX, maxSpanY, opts.maxHeightMm);
    if (full) topOrients[i] = full;
  }

  // Previous coarse anchor grid (kept so orientations the earlier search relied on stay verified)
  const legacyGrid = [
    [0, 0],
    [15, 0], [-15, 0], [30, 0], [-30, 0], [45, 0], [-45, 0],
    [0, 15], [0, -15], [0, 30], [0, -30], [0, 45], [0, -45],
    [20, 20], [20, -20], [-20, 20], [-20, -20],
    [35, 25], [35, -25], [-35, 25], [-35, -25],
    [45, 30], [-45, 30], [30, -45], [-30, -45],
    [60, 0], [-60, 0], [0, 60], [0, -60],
  ];
  const legacyYaws = opts.allowYawSearch ? [0, 30, -30, 60, 90] : [0];
  const legacyOrients = [];
  for (let i = 0; i < legacyGrid.length; i++) {
    const [rx, ry] = legacyGrid[i];
    const yaws = (rx === 0 && ry === 0) ? (opts.allowYawSearch ? [0, 45, 90] : [0]) : legacyYaws;
    for (let j = 0; j < yaws.length; j++) {
      const rz = yaws[j];
      if (topOrients.some(o => o.rx === rx && o.ry === ry && o.rz === rz)) continue;
      const sc = scoreOrientationFast(sample, rx, ry, rz, cosOverhang, maxSpanX, maxSpanY, opts.maxHeightMm);
      if (sc) legacyOrients.push(sc);
    }
  }
  legacyOrients.sort((a, b) => a.stage1Penalty - b.stage1Penalty);
  const legacyKeep = Math.max(0, Math.round(Number(opts.legacyAnchorKeepCount ?? 6)));
  const legacyTop = [];
  for (let i = 0; i < legacyOrients.length && legacyTop.length < legacyKeep; i++) {
    const o = legacyOrients[i];
    const dup = topOrients.concat(legacyTop).some(p => Math.hypot(wrapDelta(o.rx - p.rx), o.ry - p.ry, wrapDelta(o.rz - p.rz) * 0.7) < 8.0);
    if (!dup) legacyTop.push(o);
  }

  if (opts.onProgress) opts.onProgress({ stage: 2, pct: 35, detail: "Off-center plate search" });

  // ------------------------------------------------------------------ Stage 2: Off-Center Plate Search
  const stage2Candidates = [];
  const centerPlateX = 0.5 * (usableMinX + usableMaxX);
  const centerPlateY = 0.5 * (usableMinY + usableMaxY);

  for (let i = 0; i < topOrients.length; i++) {
    const o = topOrients[i];
    const halfX = 0.5 * o.sizeX;
    const halfY = 0.5 * o.sizeY;
    const loX = Math.min(centerPlateX, usableMinX + halfX);
    const hiX = Math.max(centerPlateX, usableMaxX - halfX);
    const loY = Math.min(centerPlateY, usableMinY + halfY);
    const hiY = Math.max(centerPlateY, usableMaxY - halfY);

    const placements = [{ x: centerPlateX, y: centerPlateY, posLabel: "center" }];
    if (opts.allowOffCenter) {
      placements.push(
        { x: loX, y: hiY, posLabel: "back-left" },
        { x: hiX, y: hiY, posLabel: "back-right" },
        { x: loX, y: loY, posLabel: "front-left" },
        { x: hiX, y: loY, posLabel: "front-right" },
        { x: centerPlateX, y: hiY, posLabel: "back-edge" },
        { x: loX, y: centerPlateY, posLabel: "left-edge" },
        { x: hiX, y: centerPlateY, posLabel: "right-edge" }
      );
    }

    // Score each placement with membrane stiffness proxy and keep best 2 per orientation
    const scoredPlaces = placements.map(pl => ({
      ...o,
      plateCenterX: pl.x,
      plateCenterY: pl.y,
      posLabel: pl.posLabel,
      targetMinZ: (o.rx === 0 && o.ry === 0 && o.rz === 0 && pl.posLabel === "center")
        ? Math.max(opts.targetClearanceMm, origBounds.minZ)
        : opts.targetClearanceMm,
      kProxy: membraneStiffnessProxy(vat, pl.x, pl.y, o.sizeX, o.sizeY),
    }));
    scoredPlaces.sort((a, b) => b.kProxy - a.kProxy);

    // Keep best 2 off-center placements for top orientations and anchored poses (0/0/0, 0/0/90)
    const isAnchoredOrient = (o.rx === 0 && o.ry === 0 && (o.rz === 0 || o.rz === 90));
    const keepPerOrient = (i < 4 || isAnchoredOrient) ? 2 : 1;
    // For anchored orientations, include best front-biased AND best left/back-edge placement to cover both peel regimes
    const pickedPlaces = scoredPlaces.slice(0, Math.min(keepPerOrient, scoredPlaces.length));
    if (isAnchoredOrient) {
      const alt = scoredPlaces.find(pl => (pl.posLabel === "back-left" || pl.posLabel === "left-edge") && !pickedPlaces.includes(pl));
      if (alt) pickedPlaces.push(alt);
    }
    for (let k = 0; k < pickedPlaces.length; k++) {
      const p = pickedPlaces[k];
      const isAnchoredPose = (p.rx === 0 && p.ry === 0 && (p.rz === 0 || p.rz === 90));
      stage2Candidates.push({
        ...p,
        label: (p.rx === 0 && p.ry === 0 && p.rz === 0 ? "Baseline" : "Tilt " + p.rx + "/" + p.ry + "/" + p.rz) + " (" + p.posLabel + ")",
        stage2RankScore: p.kProxy * 12000.0 - p.stage1Penalty * 0.001 + (isAnchoredPose ? 25.0 : 0.0),
      });
    }
  }

  stage2Candidates.sort((a, b) => b.stage2RankScore - a.stage2RankScore);
  const stage3Queue = stage2Candidates.slice(0, opts.stage3MaxCandidates);
  // Add best placements of the legacy anchor orientations so earlier verified poses are never lost
  for (const o of legacyTop) {
    const halfX = 0.5 * o.sizeX;
    const halfY = 0.5 * o.sizeY;
    const loX = Math.min(centerPlateX, usableMinX + halfX);
    const hiX = Math.max(centerPlateX, usableMaxX - halfX);
    const loY = Math.min(centerPlateY, usableMinY + halfY);
    const hiY = Math.max(centerPlateY, usableMaxY - halfY);
    const placements = [{ x: centerPlateX, y: centerPlateY, posLabel: "center" }];
    if (opts.allowOffCenter) {
      placements.push(
        { x: loX, y: hiY, posLabel: "back-left" },
        { x: hiX, y: hiY, posLabel: "back-right" },
        { x: loX, y: loY, posLabel: "front-left" },
        { x: hiX, y: loY, posLabel: "front-right" }
      );
    }
    const scored = placements.map(pl => ({ ...o, plateCenterX: pl.x, plateCenterY: pl.y, posLabel: pl.posLabel, targetMinZ: opts.targetClearanceMm, kProxy: membraneStiffnessProxy(vat, pl.x, pl.y, o.sizeX, o.sizeY) }));
    scored.sort((a, b) => b.kProxy - a.kProxy);
    for (const p of scored.slice(0, 2)) {
      stage2Candidates.push(p);
      stage3Queue.push({
        ...p,
        label: "Tilt " + p.rx + "/" + p.ry + "/" + p.rz + " (" + p.posLabel + ")",
        stage2RankScore: p.kProxy * 12000.0 - p.stage1Penalty * 0.001,
      });
    }
  }

  // If any top Stage 1 orientation forms an unvented suction cup, add flipped (+180 deg)
  // and sideways/tilted drainage candidates so cup-free poses are always verified in Stage 3.
  let hasStage1Cup = false;
  for (let i = 0; i < Math.min(3, topOrients.length); i++) {
    const o = topOrients[i];
    const tmp = transformToEngineMesh(positions, origBounds, o.rx, o.ry, o.rz, centerPlateX, centerPlateY, opts.targetClearanceMm);
    const cupChk = detectSuctionCups(tmp, { pixelMm: 2.5, layerStepMm: 3.0, maxSlices: 20 });
    if (cupChk.cupCount > 0) { hasStage1Cup = true; break; }
  }
  if (hasStage1Cup) {
    const drainRots = [
      [180, 0, 0],
      [135, 0, 0],
      [-135, 0, 0],
      [90, 0, 0],
      [-90, 0, 0],
      [0, 90, 0],
      [0, -90, 0],
      [45, 0, 0],
    ];
    for (const [drx, dry, drz] of drainRots) {
      if (stage3Queue.some((q) => Math.abs(wrapDelta(q.rx - drx)) < 6 && Math.abs(q.ry - dry) < 6 && Math.abs(wrapDelta(q.rz - drz)) < 6)) continue;
      const sc = scoreOrientationFast(sample, drx, dry, drz, cosOverhang, maxSpanX, maxSpanY, opts.maxHeightMm);
      if (!sc) continue;
      const halfX = 0.5 * sc.sizeX;
      const halfY = 0.5 * sc.sizeY;
      const plX = opts.allowOffCenter ? Math.min(centerPlateX, usableMinX + halfX) : centerPlateX;
      const plY = opts.allowOffCenter ? Math.min(centerPlateY, usableMinY + halfY) : centerPlateY;
      const drainCand = {
        ...sc,
        plateCenterX: plX,
        plateCenterY: plY,
        posLabel: opts.allowOffCenter ? "front-left" : "center",
        targetMinZ: opts.targetClearanceMm,
        kProxy: membraneStiffnessProxy(vat, plX, plY, sc.sizeX, sc.sizeY),
        label: "Drain " + drx + "/" + dry + "/" + drz + " (" + (opts.allowOffCenter ? "front-left" : "center") + ")",
        stage2RankScore: 0,
      };
      stage3Queue.push(drainCand);
    }
  }

  if (opts.onProgress) opts.onProgress({ stage: 3, pct: 55, detail: "Phase 2 peel verification" });

  // ------------------------------------------------------------------ Stage 3: Fine Phase 2 Peel Verification
  // Always evaluate original baseline pose as reference
  const baselineResult = evaluateCandidateStage3(
    positions,
    faceTags,
    origBounds,
    {
      ...baselineOrient,
      plateCenterX: origBounds.cx,
      plateCenterY: origBounds.cy,
      posLabel: "center",
      targetMinZ: Math.max(0.5, origBounds.minZ),
      label: "Baseline (original)",
    },
    simParams,
    opts
  );

  const evaluated = [];
  for (let i = 0; i < stage3Queue.length; i++) {
    const res = evaluateCandidateStage3(positions, faceTags, origBounds, stage3Queue[i], simParams, opts);
    evaluated.push(res);
    if (opts.onProgress) {
      opts.onProgress({
        stage: 3,
        pct: Math.round(55 + (40 * (i + 1)) / stage3Queue.length),
        detail: "Verified " + (i + 1) + "/" + stage3Queue.length + " poses",
      });
    }
  }

  evaluated.sort((a, b) => b.score - a.score);

  // Deduplicate top K recommendations so each recommendation is distinct
  const recommendations = [];
  for (let i = 0; i < evaluated.length && recommendations.length < opts.topK; i++) {
    const c = evaluated[i];
    const dup = recommendations.some(r =>
      Math.abs(r.rotationDeg.rx - c.rotationDeg.rx) < 5 &&
      Math.abs(r.rotationDeg.ry - c.rotationDeg.ry) < 5 &&
      Math.abs(r.rotationDeg.rz - c.rotationDeg.rz) < 5 &&
      Math.hypot(r.offsetMm.x - c.offsetMm.x, r.offsetMm.y - c.offsetMm.y) < 10
    );
    if (!dup) {
      recommendations.push({ rank: recommendations.length + 1, ...c });
    }
  }

  // Step 4: For flat-edged parts, compare single-axis continuous notched blade edge start
  // against the best 2-axis corner start using first-layer peel margin.
  let startComparison = null;
  const cmpRes = compareBladeEdgeVsCornerStart(
    positions,
    faceTags,
    origBounds,
    evaluated,
    simParams,
    opts,
    { usableMinX, usableMaxX, usableMinY, usableMaxY, centerPlateX, centerPlateY }
  );
  if (cmpRes) {
    startComparison = cmpRes.comparison;
    const bb = cmpRes.bestBlade;
    // Compute full-height peel summary for the winning blade-edge pose when promoting it.
    if (startComparison.chosenMode === "blade_edge") {
      const m = bb._mesh;
      const zLo = m.bounds.zMin + 0.5;
      const zHi = Math.max(zLo + 2.0, m.bounds.zMax - 2.0);
      const nL = Math.max(6, opts.stage3Layers);
      const layers = [];
      let peakA = 0;
      for (let i = 0; i < nL; i++) {
        const z = zLo + (nL > 1 ? i / (nL - 1) : 0.5) * Math.max(1.0, zHi - zLo);
        const ps = sliceMeshAtZ(m, z, opts.stage3PixelMm);
        if (ps.empty) continue;
        if (ps.areaMm2 > peakA) peakA = ps.areaMm2;
        const supPts = [];
        for (let c = 0; c < bb._contacts.length; c++) {
          if (bb._contacts[c].zMm >= z - 0.8) supPts.push([bb._contacts[c].longMm, bb._contacts[c].shortMm]);
        }
        layers.push({ zMm: Number(z.toFixed(2)), partSlice: ps, supportPoints: supPts, partAreaMm2: ps.areaMm2, partPerimeterMm: ps.perimeterMm, minWallMm: ps.minWallMm });
      }
      const peelFull = runPeelSim({ vat: simParams.vat, resin: simParams.resin, layers, contacts: bb._contacts, isLcdOrigin: true, gridStepMm: opts.stage3GridStepMm, includeFields: false });
      startComparison.bladeEdgeStart.peelMargin = Number(peelFull.minMargin.toFixed(3));
      const bladeRec = {
        rank: 1,
        label: "Blade-edge " + bb.rotationDeg.rx + "/" + bb.rotationDeg.ry + "/" + bb.rotationDeg.rz + " (" + bb.posLabel + ")",
        posLabel: bb.posLabel,
        startMode: "blade_edge",
        rotationDeg: { ...bb.rotationDeg },
        offsetMm: { ...bb.offsetMm },
        plateCenterMm: { ...bb.plateCenterMm },
        peelMargin: Number(peelFull.minMargin.toFixed(3)),
        verdict: peelFull.verdict,
        dominantFailureMode: peelFull.dominantFailureMode,
        worstZMm: Number(peelFull.worstLayerZMm.toFixed(2)),
        peakAreaMm2: Number(peakA.toFixed(1)),
        heightMm: bb.heightMm,
        noTouchOverhangMm2: 0,
        aestheticOverhangMm2: 0,
        unsupportedMinima: 0,
        firstLayerStart: bb.firstLayerStart,
        supportEstimate: bb.supportEstimate,
        score: Number((cmpRes.cornerCand.score + Math.max(0.01, startComparison.marginDelta * 10.0)).toFixed(2)),
        rationale: "Single-axis blade-edge start (" + bb.bladeLengthMm.toFixed(1) + " mm notched blade) beat 2-axis corner start on first-layer peel margin (" +
          startComparison.bladeEdgeStart.firstLayerPeelMargin.toFixed(3) + "x vs " +
          startComparison.cornerStart.firstLayerPeelMargin.toFixed(3) + "x)",
        _mcData: { layers, contacts: bb._contacts },
      };
      // Promote blade-edge pose to rank 1 while retaining the best corner-start pose in recommendations.
      const kept = recommendations.filter((r) =>
        !(Math.abs(r.rotationDeg.rx - bb.rotationDeg.rx) < 5 && Math.abs(r.rotationDeg.ry - bb.rotationDeg.ry) < 5 && Math.abs(r.rotationDeg.rz - bb.rotationDeg.rz) < 5)
      );
      recommendations.length = 0;
      recommendations.push(bladeRec, ...kept.slice(0, Math.max(0, opts.topK - 1)));
      for (let i = 0; i < recommendations.length; i++) recommendations[i].rank = i + 1;
    } else if (recommendations[0]) {
      recommendations[0].startMode = "corner";
    }
    delete bb._mesh;
    delete bb._contacts;
  }

  // Fast Monte Carlo print confidence pass on baseline + Top K recommendations
  const mcTrials = Math.max(0, Math.round(Number(opts.mcTrials ?? 40)));
  const mcPreset = opts.mcPreset || "typical";
  const attachMc = (cand, seedOffset) => {
    if (!cand) return;
    if (mcTrials > 0 && cand._mcData && cand._mcData.layers && cand._mcData.layers.length) {
      const mc = runMonteCarloSim({
        layers: cand._mcData.layers,
        contacts: cand._mcData.contacts,
        vat: simParams.vat,
        resin: simParams.resin,
        isLcdOrigin: true,
        trialCount: mcTrials,
        maxLayers: cand._mcData.layers.length,
        gridStepMm: 6.0,
        seed: 20261221 + seedOffset * 97,
        preset: mcPreset,
      });
      cand.successProbability = mc.successProbability;
      cand.successPct = mc.successPct;
      cand.ciLow = mc.ciLow;
      cand.ciHigh = mc.ciHigh;
    }
    delete cand._mcData;
  };
  attachMc(baselineResult, 0);
  for (let i = 0; i < recommendations.length; i++) attachMc(recommendations[i], i + 1);
  for (let i = 0; i < evaluated.length; i++) delete evaluated[i]._mcData;

  const runtimeMs = Number((now() - t0).toFixed(1));
  if (opts.onProgress) opts.onProgress({ stage: 3, pct: 100, detail: "Auto-Pose complete" });

  return {
    baseline: baselineResult,
    recommendations,
    angleSweep: {
      globalStepDeg: globalStep,
      mediumStepDeg: mediumStep,
      fineStepDeg: 1,
      globalOrientations: globalCount,
      mediumEvaluations: mediumCount,
      fineEvaluations: fineCount,
      basinsRefined: fineBest.length,
      refinedBasins: fineBest.map((o) => ({ rx: o.rx, ry: o.ry, rz: o.rz, stage1Penalty: Number(o.stage1Penalty.toFixed(2)) })),
    },
    candidatesEvaluated: {
      stage1Orientations: orientScores.length,
      stage2Placements: stage2Candidates.length,
      stage3Verified: evaluated.length,
    },
    startComparison,
    calibration: cal,
    runtimeMs,
  };
}
