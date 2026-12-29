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
function transformToEngineMesh(positions, origBounds, rx, ry, rz, targetCx, targetCy, targetMinZ, clampBounds = null) {
  const [r00, r01, r02, r10, r11, r12, r20, r21, r22] = buildRotMatrixXYZ(rx, ry, rz);
  const nFloats = positions.length;
  const triCount = Math.floor(nFloats / 9);
  const verts = new Float32Array(nFloats);
  const triZMin = new Float32Array(triCount);
  const triZMax = new Float32Array(triCount);

  const cx = origBounds.cx, cy = origBounds.cy, cz = origBounds.cz;

  let minX = Infinity, maxX = -Infinity;
  let minY = Infinity, maxY = -Infinity;
  let minZ = Infinity, maxZ = -Infinity;

  for (let i = 0; i < nFloats; i += 3) {
    const px = positions[i] - cx;
    const py = positions[i + 1] - cy;
    const pz = positions[i + 2] - cz;
    const nx = r00 * px + r01 * py + r02 * pz + cx;
    const ny = r10 * px + r11 * py + r12 * pz + cy;
    const nz = r20 * px + r21 * py + r22 * pz + cz;
    verts[i] = nx;
    verts[i + 1] = ny;
    verts[i + 2] = nz;
    if (nx < minX) minX = nx; if (nx > maxX) maxX = nx;
    if (ny < minY) minY = ny; if (ny > maxY) maxY = ny;
    if (nz < minZ) minZ = nz; if (nz > maxZ) maxZ = nz;
  }

  const rotCx = 0.5 * (minX + maxX);
  const rotCy = 0.5 * (minY + maxY);
  let ox = targetCx - cx;
  let oy = targetCy - cy;
  if (clampBounds) {
    const pad = Number.isFinite(clampBounds.pad) ? clampBounds.pad : 4.0;
    const limMinX = clampBounds.minX + pad;
    const limMaxX = clampBounds.maxX - pad;
    const limMinY = clampBounds.minY + pad;
    const limMaxY = clampBounds.maxY - pad;
    if ((maxX - minX) <= (limMaxX - limMinX)) {
      if (minX + ox < limMinX) ox = limMinX - minX;
      else if (maxX + ox > limMaxX) ox = limMaxX - maxX;
    }
    if ((maxY - minY) <= (limMaxY - limMinY)) {
      if (minY + oy < limMinY) oy = limMinY - minY;
      else if (maxY + oy > limMaxY) oy = limMaxY - maxY;
    }
  }
  const dz = targetMinZ - minZ;
  for (let t = 0; t < triCount; t++) {
    const o = t * 9;
    verts[o] += ox; verts[o + 1] += oy;
    verts[o + 3] += ox; verts[o + 4] += oy;
    verts[o + 6] += ox; verts[o + 7] += oy;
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
    rotCx,
    rotCy,
    offsetX: ox,
    offsetY: oy,
    bounds: {
      longMin: minX + ox,
      longMax: maxX + ox,
      shortMin: minY + oy,
      shortMax: maxY + oy,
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

const STAGE3_CUP_OPTIONS = Object.freeze({ pixelMm: 2.5, layerStepMm: 3.0, maxSlices: 20 });
const FIRST_LAYER_BAND_MM = 0.45;
const EARLY_RAMP_TOP_MM = 3.0;

/**
 * Classify a first-layer footprint using 2D principal-axis spans and area.
 * Handles rotated straight edges cleanly without confusing diagonal bbox for a face.
 */
function classifyFirstLayerFootprint(areaMm2, majorMm, minorMm) {
  // A thin, elongated first-layer strip is a horizontal edge start even when its area is small.
  if (majorMm > 3.0 && minorMm <= 1.6 && majorMm / Math.max(minorMm, 0.3) >= 3.0) return "edge";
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
function scoreOrientationFast(sample, rx, ry, rz, cosOverhang, maxX, maxY, maxZ, skipMinima = false) {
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
  if (sample.minimaCloud && !skipMinima) {
    const Rm = sample.minimaCloud.rot;
    Rm[0] = r00; Rm[1] = r01; Rm[2] = r02; Rm[3] = r10; Rm[4] = r11; Rm[5] = r12; Rm[6] = r20; Rm[7] = r21; Rm[8] = r22;
    const env = analyzeBottomEnvelope(sample.minimaCloud, Rm);
    unsupportedMinima = env.unsupportedMinima;
    firstLayerStart = env.firstLayerStart;
  }
  let flPenalty = firstLayerStartPenaltyFast(firstLayerStart, heightMm);
  // Flat horizontal edge line-start: a dead-level bottom edge puts a whole line on the first layer.
  // Prefer compound corner-first tilts where the first layer starts at a single corner point.
  if (firstLayerStart && firstLayerStart.type === "edge") {
    flPenalty += Math.min(260.0, 70.0 + Math.max(0, firstLayerStart.spanMm - 6.0) * 6.0);
  }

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

  // Supportability terms (fine 1 deg refinement and later stages only; coarse sweep stays cheap).
  let supportTerms = null;
  let penaltyOut = penalty;
  if (sample.supportActive && sample.support && !skipMinima) {
    const R = [r00, r01, r02, r10, r11, r12, r20, r21, r22];
    supportTerms = evaluateSupportability(sample, R, cosOverhang);
    penaltyOut = penalty + supportTerms.penalty;
  }

  return {
    rx, ry, rz,
    sizeX, sizeY, heightMm,
    supportTerms,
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
  const earlyAreaRatio = area0 > 0 ? maxEarlyArea / area0 : Infinity;
  const type = classifyFirstLayerFootprint(area0, majorMm, minorMm);

  return {
    type,
    spanMm: Number(majorMm.toFixed(2)),
    areaMm2: Number(area0.toFixed(1)),
    earlyAreaRamp: Number(earlyAreaRamp.toFixed(2)),
    earlyAreaRatio: Number.isFinite(earlyAreaRatio) ? Number(earlyAreaRatio.toFixed(3)) : Infinity,
    minorMm: Number(minorMm.toFixed(2)),
  };
}

/**
 * True when a flat first-layer start face is compact, structurally wide, uniform across
 * the opening 3 mm, and smaller than the part body above it (so a uniform prism keeps its
 * corner-first preference). Qualifying end faces compete on peel and mechanics merit.
 */
function isCompactUniformStartFace(fl, isLineStart, peakAreaMm2) {
  if (!fl || isLineStart) return false;
  if (!(fl.areaMm2 >= 20.0 && fl.areaMm2 <= 180.0)) return false;
  if (!(fl.minorMm >= 3.0 && fl.spanMm <= 36.0)) return false;
  if (!(fl.earlyAreaRamp <= 5.0 && fl.earlyAreaRatio <= 1.10)) return false;
  if (Number.isFinite(peakAreaMm2) && !(peakAreaMm2 >= fl.areaMm2 * 1.5)) return false;
  return true;
}

/**
 * Evaluate one full candidate with real Phase 2 runPeelSim (Stage 3).
 */
function evaluateCandidateStage3(positions, faceTags, origBounds, cand, simParams, opts) {
  const cosOverhang = Math.cos(opts.overhangAngleDeg * DEG);
  const pb = opts.plateBounds || { minX: 0, maxX: simParams.vat.lcd_long_mm, minY: 0, maxY: simParams.vat.lcd_short_mm };
  const mesh = transformToEngineMesh(
    positions,
    origBounds,
    cand.rx, cand.ry, cand.rz,
    cand.plateCenterX, cand.plateCenterY,
    cand.targetMinZ,
    { minX: pb.minX ?? 0, maxX: pb.maxX ?? simParams.vat.lcd_long_mm, minY: pb.minY ?? 0, maxY: pb.maxY ?? simParams.vat.lcd_short_mm, pad: Math.max(2.0, Number(opts.plateMarginMm ?? 4.0)) }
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
  // Vertex line check within 0.18 mm: a dead-level bottom edge is an edge start even if the slice classifier says corner.
  const candLine = bottomLineStart(positions, { rx: cand.rx, ry: cand.ry, rz: cand.rz });
  let reclassifiedEdge = false;
  if (candLine.edge && firstLayerStart.type !== "face") {
    reclassifiedEdge = firstLayerStart.type !== "edge";
    firstLayerStart.type = "edge";
    firstLayerStart.spanMm = Math.max(firstLayerStart.spanMm, Number(candLine.major.toFixed(2)));
  }
  const supportEstimate = estimateSupportCost(contacts, mesh.bounds.zMin, cand.unsupportedMinima ?? 0);
  const cupInfo = detectSuctionCups(mesh, STAGE3_CUP_OPTIONS);
  const supportModel = opts._supportModel || null;
  let supportEval = null;
  if (supportModel) {
    const R = buildRotMatrixXYZ(cand.rx, cand.ry, cand.rz);
    const smp = supportModel.sample;
    supportEval = evaluateSupportability(smp, R, cosOverhang);
    const exact = measureCosmetic(supportModel.tagged, R, cosOverhang);
    supportEval.cosmeticDownwardAreaMm2 = exact.cosmeticDown;
    supportEval.dimpleDownwardAreaMm2 = exact.dimpleDown;
  }
  const suctionCupScore = suctionScoreFromCups(cupInfo);

  // First-layer start penalty: penalizes long abrupt edge/face starts relative to clean corner starts.
  // Compact, uniform-area flat start faces on expanding bodies compete on merit without edge penalties.
  // Tall parts resting on a flat base (self-supporting) take a lighter face penalty than thin flat plates.
  const compactUniformFace = isCompactUniformStartFace(firstLayerStart, candLine.edge, peakAreaMm2);
  const isSelfSupportingBase =
    firstLayerStart.type === "face" &&
    firstLayerStart.spanMm > 1.0 &&
    heightMm >= firstLayerStart.spanMm * 0.9;
  const flPenalty =
    (firstLayerStart.type === "corner" || compactUniformFace)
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
  const edgeLinePenalty = (!compactUniformFace && firstLayerStart && firstLayerStart.type === "edge")
    ? Math.min(30.0, 8.0 + Math.max(0, firstLayerStart.spanMm - 6.0) * 0.8)
    : 0.0;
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
    (supportEval ? supportEval.cosmeticDownwardAreaMm2 * 0.6 : 0) +
    (supportEval && supportModel.tagged && supportModel.tagged.dimpleAreaMm2 > 0 ? -Math.min(6, supportEval.dimpleDownwardAreaMm2 * 0.01) : 0) +
    (supportEval ? -Math.min(14, supportEval.bladeRunScore * 0.08) : 0) +
    (supportEval ? -Math.min(3, supportEval.peelMarginProxy) * 3.0 : 0) +
    heightMm * 0.18 +
    flPenalty +
    edgeLinePenalty +
    minimaPenalty +
    supportCostPenalty +
    cupPenalty;

  const score = Number((marginScore - penalty).toFixed(2));
  // Score as it would be without the corner-first edge penalties (used to keep basin ordering stable).
  const cornerFl = Math.min(4.0, firstLayerStart.earlyAreaRamp * 0.03);
  const cornerFirstPenalty = edgeLinePenalty + (reclassifiedEdge && !isSelfSupportingBase ? Math.max(0, flPenalty - cornerFl) : 0);
  const scoreBeforeCornerFirst = score + cornerFirstPenalty;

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
    "peel capability ratio " + peelMargin.toFixed(2) + "x (" + peel.verdict + ", " + peel.dominantFailureMode + " at z=" + peel.worstLayerZMm.toFixed(1) + " mm)"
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
      x: Number(mesh.offsetX.toFixed(2)),
      y: Number(mesh.offsetY.toFixed(2)),
      z: Number(cand.targetMinZ.toFixed(2)),
    },
    plateCenterMm: {
      x: Number((mesh.rotCx + mesh.offsetX).toFixed(2)),
      y: Number((mesh.rotCy + mesh.offsetY).toFixed(2)),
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
    scoreBeforeCornerFirst,
    firstLayerStart: {
      type: firstLayerStart.type,
      spanMm: firstLayerStart.spanMm,
      areaMm2: firstLayerStart.areaMm2,
      earlyAreaRamp: firstLayerStart.earlyAreaRamp,
      compactUniformFace,
    },
    supportEstimate,
    cupCount: cupInfo.cupCount,
    maxCupVolumeMm3: cupInfo.maxCupVolumeMm3,
    maxCupAreaMm2: cupInfo.maxCupAreaMm2,
    supportability: supportEval ? {
      cosmeticDownwardAreaMm2: Number(supportEval.cosmeticDownwardAreaMm2.toFixed(2)),
      bladeRunLengthMm: Number(supportEval.bladeRunLengthMm.toFixed(1)),
      bladeRunCount: supportEval.bladeRunCount,
      peelMarginProxy: Number(supportEval.peelMarginProxy.toFixed(3)),
      suctionCupScore: Number(suctionCupScore.toFixed(2)),
      dimpleDownwardAreaMm2: Number(supportEval.dimpleDownwardAreaMm2.toFixed(2)),
    } : null,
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

// Horizontal line-start check on mesh vertices: within 0.18 mm of the lowest point, a
// dead-level bottom edge shows up as a long thin strip (major span over 3 mm, minor under 1.5 mm).
function bottomLineStart(positions, rot, bandMm = 0.18) {
  const R = buildRotMatrixXYZ(rot.rx, rot.ry, rot.rz);
  const n = positions.length;
  const nv = Math.floor(n / 3);
  let z0 = Infinity;
  for (let i = 0; i < n; i += 3) {
    const z = R[6] * positions[i] + R[7] * positions[i + 1] + R[8] * positions[i + 2];
    if (z < z0) z0 = z;
  }
  // Large meshes: stride the band collection (the lowest point itself is always included).
  const stride = nv > 60000 ? Math.ceil(nv / 60000) : 1;
  const xs = [], ys = [];
  let vi = 0;
  for (let i = 0; i < n; i += 3, vi++) {
    const x = positions[i], y = positions[i + 1], z = positions[i + 2];
    const zz = R[6] * x + R[7] * y + R[8] * z;
    if (zz > z0 + bandMm) continue;
    if (stride > 1 && vi % stride !== 0 && zz > z0 + 1e-6) continue;
    xs.push(R[0] * x + R[1] * y + R[2] * z);
    ys.push(R[3] * x + R[4] * y + R[5] * z);
  }
  const cnt = xs.length;
  if (cnt < 2) return { edge: false, major: 0, minor: 0 };
  let mx = 0, my = 0;
  for (let k = 0; k < cnt; k++) { mx += xs[k]; my += ys[k]; }
  mx /= cnt; my /= cnt;
  let vxx = 0, vyy = 0, vxy = 0;
  for (let k = 0; k < cnt; k++) { const dx = xs[k] - mx, dy = ys[k] - my; vxx += dx * dx; vyy += dy * dy; vxy += dx * dy; }
  vxx /= cnt; vyy /= cnt; vxy /= cnt;
  const tr = vxx + vyy, disc = Math.sqrt(Math.max(0, (vxx - vyy) * (vxx - vyy) + 4 * vxy * vxy));
  const major = Math.sqrt(12 * 0.5 * (tr + disc));
  const minor = Math.sqrt(12 * Math.max(0, 0.5 * (tr - disc)));
  // Also use axis-aligned span so two-vertex edges (zero variance across the line thickness) count.
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (let k = 0; k < cnt; k++) {
    if (xs[k] < minX) minX = xs[k];
    if (xs[k] > maxX) maxX = xs[k];
    if (ys[k] < minY) minY = ys[k];
    if (ys[k] > maxY) maxY = ys[k];
  }
  const spanX = maxX - minX;
  const spanY = maxY - minY;
  const longSpan = Math.max(major, Math.hypot(spanX, spanY) * 0.85);
  const shortSpan = Math.min(spanX, spanY, minor);
  const edge = longSpan > 3.0 && minor < 1.2 && shortSpan < 1.2;
  return { edge, major: longSpan, minor };
}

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


// ---------------------------------------------------------------------------
// Stage 3 workflow: supportability scoring (cosmetic-face protection, notched-blade
// edge potential, fast directional peel-margin proxy, suction cups).
// ---------------------------------------------------------------------------
const CLASS_NO_SUPPORT = CLASS_NO_TOUCH;

function isCosmeticTag(tg) {
  return tg === CLASS_AESTHETIC || tg === CLASS_NO_SUPPORT;
}

/** Full-resolution tagged face list (centered coords) for exact cosmetic metrics. */
function buildTaggedFaces(positions, faceTags, origBounds) {
  const triCount = Math.floor(positions.length / 9);
  const idx = [];
  let cosmeticArea = 0, dimpleArea = 0;
  for (let t = 0; t < triCount; t++) {
    const tg = faceTags[t];
    if (!isCosmeticTag(tg) && tg !== CLASS_DIMPLE_ALLOWED) continue;
    idx.push(t);
  }
  const n = idx.length;
  const out = { count: n, nx: new Float32Array(n), ny: new Float32Array(n), nz: new Float32Array(n), area: new Float32Array(n), tag: new Uint8Array(n), cosmeticAreaMm2: 0, dimpleAreaMm2: 0 };
  let k = 0;
  for (const t of idx) {
    const o = t * 9;
    const ux = positions[o + 3] - positions[o], uy = positions[o + 4] - positions[o + 1], uz = positions[o + 5] - positions[o + 2];
    const vx = positions[o + 6] - positions[o], vy = positions[o + 7] - positions[o + 1], vz = positions[o + 8] - positions[o + 2];
    const cx = uy * vz - uz * vy, cy = uz * vx - ux * vz, cz = ux * vy - uy * vx;
    const len = Math.hypot(cx, cy, cz);
    if (len < 1e-12) continue;
    out.nx[k] = cx / len; out.ny[k] = cy / len; out.nz[k] = cz / len;
    out.area[k] = 0.5 * len;
    out.tag[k] = faceTags[t];
    if (isCosmeticTag(faceTags[t])) cosmeticArea += 0.5 * len; else dimpleArea += 0.5 * len;
    k++;
  }
  out.count = k;
  out.cosmeticAreaMm2 = cosmeticArea;
  out.dimpleAreaMm2 = dimpleArea;
  return out;
}

function measureCosmetic(tagged, R, cosOverhang) {
  let cosmeticDown = 0, dimpleDown = 0;
  if (!tagged) return { cosmeticDown, dimpleDown };
  for (let i = 0; i < tagged.count; i++) {
    const rnz = R[6] * tagged.nx[i] + R[7] * tagged.ny[i] + R[8] * tagged.nz[i];
    if (rnz < -cosOverhang) {
      if (isCosmeticTag(tagged.tag[i])) cosmeticDown += -rnz * tagged.area[i];
      else dimpleDown += -rnz * tagged.area[i];
    }
  }
  return { cosmeticDown, dimpleDown };
}

/**
 * Lightweight mirror of the notched-blade geometric edge extraction: sharp convex crease
 * edges between triangles, with the normals of their adjacent faces and tags. Runs are
 * chained later per pose because "downward facing" depends on orientation.
 */
function buildBladeEdgeModel(positions, faceTags, origBounds) {
  const nTris = Math.floor(positions.length / 9);
  if (nTris < 4) return null;
  const normals = new Float32Array(nTris * 3);
  const vid = new Map();
  const corner = new Int32Array(nTris * 3);
  let nv = 0;
  const ox = origBounds.minX, oy = origBounds.minY, oz = origBounds.minZ;
  for (let t = 0; t < nTris; t++) {
    const b = t * 9;
    const ux = positions[b + 3] - positions[b], uy = positions[b + 4] - positions[b + 1], uz = positions[b + 5] - positions[b + 2];
    const vx = positions[b + 6] - positions[b], vy = positions[b + 7] - positions[b + 1], vz = positions[b + 8] - positions[b + 2];
    const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const l = Math.hypot(nx, ny, nz);
    normals[t * 3] = l > 1e-12 ? nx / l : 0;
    normals[t * 3 + 1] = l > 1e-12 ? ny / l : 0;
    normals[t * 3 + 2] = l > 1e-12 ? nz / l : 0;
    for (let e = 0; e < 3; e++) {
      const i = b + e * 3;
      const key = (Math.round((positions[i] - ox) * 1000) * 1048576 + Math.round((positions[i + 1] - oy) * 1000)) * 1048576 + Math.round((positions[i + 2] - oz) * 1000);
      let id = vid.get(key);
      if (id === undefined) { id = nv++; vid.set(key, id); }
      corner[t * 3 + e] = id;
    }
  }
  const em = new Map();
  for (let t = 0; t < nTris; t++) {
    for (let e = 0; e < 3; e++) {
      const a = corner[t * 3 + e], c = corner[t * 3 + (e + 1) % 3];
      if (a === c) continue;
      const key = a < c ? a * nv + c : c * nv + a;
      let arr = em.get(key);
      if (!arr) { arr = []; em.set(key, arr); }
      arr.push(t * 3 + e);
    }
  }
  const cosCrease = Math.cos(25 * DEG);
  const E = [];
  const vpos = (c) => {
    const t = Math.floor(c / 3), e = c % 3;
    const i = t * 9 + e * 3;
    return [positions[i] - origBounds.cx, positions[i + 1] - origBounds.cy, positions[i + 2] - origBounds.cz];
  };
  for (const arr of em.values()) {
    if (arr.length < 2) continue;
    const tris = [];
    for (const v of arr) { const t = Math.floor(v / 3); if (!tris.includes(t)) tris.push(t); }
    if (tris.length < 2) continue;
    let sharp = false;
    for (let i = 0; i < tris.length && !sharp; i++) {
      for (let j = i + 1; j < tris.length; j++) {
        const a = tris[i] * 3, b = tris[j] * 3;
        if (normals[a] * normals[b] + normals[a + 1] * normals[b + 1] + normals[a + 2] * normals[b + 2] < cosCrease) { sharp = true; break; }
      }
    }
    if (!sharp) continue;
    const c0 = arr[0];
    const t0 = Math.floor(c0 / 3), e0 = c0 % 3;
    const p0 = vpos(t0 * 3 + e0), p1 = vpos(t0 * 3 + (e0 + 1) % 3);
    const len = Math.hypot(p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]);
    if (len < 1e-4) continue;
    // convex: third vertex of one face lies behind the other face's outward plane
    let convex = false;
    for (let i = 0; i < tris.length && !convex; i++) {
      const tv = vpos(tris[i] * 3 + (arr.find((v) => Math.floor(v / 3) === tris[i]) % 3 + 2) % 3);
      for (let j = 0; j < tris.length; j++) {
        if (i === j) continue;
        const b = tris[j] * 3;
        const sd = (tv[0] - p0[0]) * normals[b] + (tv[1] - p0[1]) * normals[b + 1] + (tv[2] - p0[2]) * normals[b + 2];
        if (sd < -1e-6) { convex = true; break; }
      }
    }
    if (!convex) continue;
    let blocked = false;
    if (faceTags) blocked = tris.some((t) => isCosmeticTag(faceTags[t]));
    const a = tris[0] * 3, b = tris[1] * 3;
    E.push({
      p0, p1, len, v0: corner[t0 * 3 + e0], v1: corner[t0 * 3 + (e0 + 1) % 3], blocked,
      nA: [normals[a], normals[a + 1], normals[a + 2]],
      nB: [normals[b], normals[b + 1], normals[b + 2]],
    });
  }
  vid.clear(); em.clear();
  if (!E.length) return null;
  // Cap edge count for very dense crease sets (keep deterministic stride).
  const maxEdges = 6000;
  const stride = Math.max(1, Math.ceil(E.length / maxEdges));
  const edges = stride === 1 ? E : E.filter((_, i) => i % stride === 0);
  // adjacency by vertex
  const adj = new Map();
  edges.forEach((e, i) => {
    for (const v of [e.v0, e.v1]) {
      let a = adj.get(v);
      if (!a) { a = []; adj.set(v, a); }
      a.push(i);
    }
  });
  const n = edges.length;
  const P0 = new Float64Array(n * 3), D = new Float64Array(n * 3), NA = new Float64Array(n * 3), NB = new Float64Array(n * 3);
  const LEN = new Float64Array(n), V0 = new Int32Array(n), V1 = new Int32Array(n), BLK = new Uint8Array(n);
  edges.forEach((e, i) => {
    for (let k = 0; k < 3; k++) {
      P0[i * 3 + k] = e.p0[k];
      D[i * 3 + k] = e.p1[k] - e.p0[k];
      NA[i * 3 + k] = e.nA[k];
      NB[i * 3 + k] = e.nB[k];
    }
    LEN[i] = e.len; V0[i] = e.v0; V1[i] = e.v1; BLK[i] = e.blocked ? 1 : 0;
  });
  // adjacency as flat arrays
  const adjStart = new Map();
  return { edges, adj, stride, n, P0, D, NA, NB, LEN, V0, V1, BLK, cache: new Map(), adjStart,
    scratch: { rz: new Float64Array(n), ok: new Uint8Array(n), used: new Uint8Array(n) } };
}

/**
 * bladeRunScore for one orientation: qualifying edges are convex crease edges that are not
 * steep (slope <= 62 deg), have a downward-facing adjacent face (nz < -0.25) that is not a
 * flat suction slab (nz > -0.985), are not on cosmetic / no-support faces, and sit above the
 * first-layer band. Qualifying edges are chained through shared vertices while the tangent
 * stays within 20 deg; runs of at least 4 mm count, with extra credit for long runs.
 */
function bladeRunScore(model, R) {
  if (!model) return { bladeRunLengthMm: 0, bladeRunScore: 0, bladeRunCount: 0 };
  const key = R[6].toFixed(6) + "," + R[7].toFixed(6) + "," + R[8].toFixed(6) + "," + R[0].toFixed(6) + "," + R[4].toFixed(6);
  const hit = model.cache.get(key);
  if (hit) return hit;
  const n = model.n;
  const { P0, D, NA, NB, LEN, V0, V1, BLK, adj } = model;
  const rz = model.scratch.rz, ok = model.scratch.ok, used = model.scratch.used;
  let minZ = Infinity;
  const tan62 = Math.tan(62 * DEG);
  for (let i = 0; i < n; i++) {
    const o = i * 3;
    const z0 = R[6] * P0[o] + R[7] * P0[o + 1] + R[8] * P0[o + 2];
    const dz = R[6] * D[o] + R[7] * D[o + 1] + R[8] * D[o + 2];
    const z1 = z0 + dz;
    rz[i] = 0.5 * (z0 + z1);
    const lo = z0 < z1 ? z0 : z1;
    if (lo < minZ) minZ = lo;
    ok[i] = 0;
    if (BLK[i]) continue;
    const dx = R[0] * D[o] + R[1] * D[o + 1] + R[2] * D[o + 2];
    const dy = R[3] * D[o] + R[4] * D[o + 1] + R[5] * D[o + 2];
    if (Math.abs(dz) > tan62 * Math.hypot(dx, dy)) continue;
    const a = R[6] * NA[o] + R[7] * NA[o + 1] + R[8] * NA[o + 2];
    const b = R[6] * NB[o] + R[7] * NB[o + 1] + R[8] * NB[o + 2];
    const downA = a < -0.25 && a > -0.985;
    const downB = b < -0.25 && b > -0.985;
    if (!downA && !downB) continue;
    ok[i] = 1;
  }
  const band = minZ + 1.2;
  for (let i = 0; i < n; i++) if (ok[i] && rz[i] < band) ok[i] = 0;
  used.fill(0);
  const cosChain = Math.cos(20 * DEG);
  let total = 0, score = 0, runs = 0;
  // direction of edge i pointing away from vertex fromV, in the part frame (angles are rotation invariant)
  const dotAway = (i, fromV, dx, dy, dz) => {
    const o = i * 3;
    const sg = V0[i] === fromV ? 1 : -1;
    return (D[o] * sg * dx + D[o + 1] * sg * dy + D[o + 2] * sg * dz) / LEN[i];
  };
  for (let i = 0; i < n; i++) {
    if (!ok[i] || used[i]) continue;
    used[i] = 1;
    let len = LEN[i];
    for (let side = 0; side < 2; side++) {
      let endV = side ? V1[i] : V0[i];
      let fromV = side ? V0[i] : V1[i];
      let sg = V0[i] === fromV ? 1 : -1;
      let ddx = (D[i * 3] * sg) / LEN[i], ddy = (D[i * 3 + 1] * sg) / LEN[i], ddz = (D[i * 3 + 2] * sg) / LEN[i];
      for (let guard = 0; guard < 10000; guard++) {
        let best = -1, bd = cosChain;
        const nb = adj.get(endV);
        if (!nb) break;
        for (let q = 0; q < nb.length; q++) {
          const j = nb[q];
          if (!ok[j] || used[j]) continue;
          const dd = dotAway(j, endV, ddx, ddy, ddz);
          if (dd > bd) { bd = dd; best = j; }
        }
        if (best < 0) break;
        used[best] = 1;
        len += LEN[best];
        const nfrom = endV;
        const nto = V0[best] === endV ? V1[best] : V0[best];
        const s2 = V0[best] === nfrom ? 1 : -1;
        ddx = (D[best * 3] * s2) / LEN[best]; ddy = (D[best * 3 + 1] * s2) / LEN[best]; ddz = (D[best * 3 + 2] * s2) / LEN[best];
        endV = nto;
      }
    }
    len *= model.stride;
    if (len >= 4.0) {
      runs++;
      total += len;
      score += len * Math.min(2.0, 0.5 + len / 20.0);
    }
  }
  const out = { bladeRunLengthMm: total, bladeRunScore: score, bladeRunCount: runs };
  model.cache.set(key, out);
  return out;
}

/**
 * Fast directional peel-margin proxy for one orientation.
 * Bins downward-facing projected area along Z (layer peel demand). Each bin's demand is
 * compared with the support footprint that can hold it: downward overhang area at or above
 * that bin (tips available there) plus the first-layer plate footprint. Steep demand spikes
 * (bin demand well above its neighbors) and wide spans along the vat peel direction (short
 * axis for a tilting vat) raise the demand. peelMarginProxy = min over bins of capacity/demand.
 */
function peelMarginProxy(sample, R, cosOverhang, vat, suctionCupScore) {
  const { count, px, py, pz, nx, ny, nz, area } = sample;
  const NB = 16;
  let minZ = Infinity, maxZ = -Infinity;
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  const rzA = new Float64Array(count);
  const zz = new Float64Array(count);
  for (let i = 0; i < count; i++) {
    const z = R[6] * px[i] + R[7] * py[i] + R[8] * pz[i];
    const x = R[0] * px[i] + R[1] * py[i] + R[2] * pz[i];
    const y = R[3] * px[i] + R[4] * py[i] + R[5] * pz[i];
    zz[i] = z;
    rzA[i] = R[6] * nx[i] + R[7] * ny[i] + R[8] * nz[i];
    if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
  }
  const H = Math.max(1e-3, maxZ - minZ);
  const demand = new Float64Array(NB);
  const support = new Float64Array(NB);
  let plateFoot = 0;
  for (let i = 0; i < count; i++) {
    const bi = Math.max(0, Math.min(NB - 1, Math.floor(((zz[i] - minZ) / H) * NB)));
    const ar = area[i];
    const r = rzA[i];
    if (r < 0) demand[bi] += -r * ar;
    if (r < -cosOverhang) support[bi] += -r * ar;
    if (zz[i] <= minZ + 0.5 && r < -0.5) plateFoot += -r * ar;
  }
  const spanX = maxX - minX, spanY = maxY - minY;
  const tilting = !vat || vat.vat_type === "tilting";
  const peelSpan = tilting ? spanY : Math.max(spanX, spanY);
  const otherSpan = tilting ? spanX : Math.min(spanX, spanY);
  const dirFactor = 1 + 0.35 * Math.max(0, peelSpan / Math.max(otherSpan, 1e-3) - 1);
  let mean = 0, cnt = 0;
  for (let b = 0; b < NB; b++) { if (demand[b] > 0) { mean += demand[b]; cnt++; } }
  mean = cnt ? mean / cnt : 0;
  let above = 0;
  let worst = Infinity;
  for (let b = NB - 1; b >= 0; b--) {
    above += support[b];
    if (b === 0) continue;
    if (demand[b] <= 1e-6) continue;
    const nb = 0.5 * ((b > 0 ? demand[b - 1] : demand[b]) + (b < NB - 1 ? demand[b + 1] : demand[b]));
    const spike = nb > 1e-6 ? Math.max(1, demand[b] / nb) : 1;
    const load = demand[b] * dirFactor * Math.min(2.5, Math.sqrt(spike));
    const cap = above + plateFoot * 0.5 + 0.15 * mean + 1.0;
    const m = cap / load;
    if (m < worst) worst = m;
  }
  if (!Number.isFinite(worst)) worst = 10;
  worst = Math.min(worst, 10);
  if (suctionCupScore > 0) worst *= 1 / (1 + 0.5 * suctionCupScore);
  return worst;
}

function suctionScoreFromCups(cupInfo) {
  if (!cupInfo || !(cupInfo.cupCount > 0)) return 0;
  return cupInfo.cupCount + Math.min(5, (cupInfo.maxCupVolumeMm3 || 0) / 200);
}


/**
 * Supportability evaluation for one orientation (rotation matrix R, rows r2* = world Z).
 * Returns the structured metrics plus a penalty (lower is better) added to the fine-stage score.
 */
function evaluateSupportability(sample, R, cosOverhang) {
  const sm = sample.support;
  const cos = measureCosmetic(sm.tagged, R, cosOverhang);
  const blade = bladeRunScore(sm.blade, R);
  const peel = peelMarginProxy(sample, R, cosOverhang, sm.vat, 0);
  const cosmeticArea = sm.tagged ? sm.tagged.cosmeticAreaMm2 : 0;
  const dimpleArea = sm.tagged ? sm.tagged.dimpleAreaMm2 : 0;
  // Cosmetic protection: strong penalty per downward cosmetic mm2 (projected).
  const cosmeticPenalty = cos.cosmeticDown * 6.0;
  // Dimple-allowed mating faces may face down (dimples hide the marks): small reward.
  const dimpleReward = dimpleArea > 0 ? Math.min(40, cos.dimpleDown * 0.05) : 0;
  // Blade runs: reward continuous qualifying runs, saturating so blades do not dominate peel.
  const bladeReward = Math.min(90, blade.bladeRunScore * 0.6);
  // Peel proxy: reward higher worst-bin capacity/demand, saturating at 3.
  const peelReward = Math.min(3, peel) * 18.0;
  const penalty = cosmeticPenalty - dimpleReward - bladeReward - peelReward;
  return {
    cosmeticDownwardAreaMm2: cos.cosmeticDown,
    dimpleDownwardAreaMm2: cos.dimpleDown,
    cosmeticTaggedAreaMm2: cosmeticArea,
    bladeRunLengthMm: blade.bladeRunLengthMm,
    bladeRunCount: blade.bladeRunCount,
    bladeRunScore: blade.bladeRunScore,
    peelMarginProxy: peel,
    penalty,
  };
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
  const nTriIn = Math.floor(positions.length / 9);
  const tagCandidates = [opts.faceTags, partMesh instanceof Float32Array ? null : partMesh.faceTags, partMesh instanceof Float32Array ? null : partMesh.tags];
  let faceTags = null;
  for (const t of tagCandidates) {
    if (t && t.length === nTriIn) { faceTags = t; break; }
  }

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

  // Clean speedup: the global 6 deg sweep scores every orientation with the cheap terms only
  // (no lower-envelope minima pass). The expensive minima / first-layer analysis then runs on a
  // shortlist: the best cheap orientations plus the best cheap orientation in every 30 deg
  // angle bucket, so every region of orientation space keeps a fully scored representative.
  const cheapScores = [];
  const cheapOf = (rx, ry, rz) => {
    rx = wrap180(rx); ry = Math.round(ry); rz = wrap180(rz);
    const sc = scoreOrientationFast(sweepSample, rx, ry, rz, cosOverhang, maxSpanX, maxSpanY, opts.maxHeightMm, true);
    if (sc) cheapScores.push(sc);
  };
  for (let rx = -180; rx < 180; rx += globalStep) {
    for (let ry = -90; ry <= 90; ry += globalStep) {
      if (!opts.allowYawSearch) { cheapOf(rx, ry, 0); continue; }
      for (let rz = -180; rz < 180; rz += globalStep) cheapOf(rx, ry, rz);
    }
  }
  const globalCount = cheapScores.length + 1 + (opts.allowYawSearch ? 1 : 0);
  cheapScores.sort((a, b) => a.stage1Penalty - b.stage1Penalty || a.rx - b.rx || a.ry - b.ry || a.rz - b.rz);
  const poolN = Math.max(200, Math.round(Number(opts.coarseMinimaPool ?? 200)));
  const pool = cheapScores.slice(0, poolN);
  const poolSet = new Set(pool.map((c) => c.rx + "," + c.ry + "," + c.rz));
  const bucketSeen = new Set();
  for (const c of cheapScores) {
    const bk = Math.round(c.rx / 45) + "," + Math.round(c.ry / 45) + "," + Math.round(c.rz / 45);
    if (bucketSeen.has(bk)) continue;
    bucketSeen.add(bk);
    const k = c.rx + "," + c.ry + "," + c.rz;
    if (!poolSet.has(k)) { poolSet.add(k); pool.push(c); }
  }
  for (const c of pool) addOrient(c.rx, c.ry, c.rz);
  // Anchor orientations (0/0/0 baseline and 90 deg yaw) are always scored
  addOrient(0, 0, 0);
  if (opts.allowYawSearch) addOrient(0, 0, 90);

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

  // Supportability model for the fine stages (built once per search).
  const tagsOk = faceTags && faceTags.length === Math.floor(positions.length / 9) ? faceTags : null;
  const tSup0 = now();
  const supportModel = {
    tagged: tagsOk && tagsOk.some((v) => v === CLASS_AESTHETIC || v === CLASS_NO_TOUCH || v === CLASS_DIMPLE_ALLOWED) ? buildTaggedFaces(positions, tagsOk, origBounds) : null,
    blade: buildBladeEdgeModel(positions, tagsOk, origBounds),
    vat: opts.vatDims ? { ...vat, ...opts.vatDims } : vat,
  };
  const supportModelMs = now() - tSup0;
  sweepSample.support = supportModel;
  supportModel.sample = sweepSample;
  opts._supportModel = supportModel;
  sample.support = supportModel;
  sweepSample.supportActive = true;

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

  // Compound corner-first poses: tilt on both axes so a single corner is lowest.
  // Candidates are collected first, ranked by the fast score, deduplicated, and capped so
  // Stage 3 only verifies a small set of the most promising compound poses.
  {
    const compound = [];
    const near = (q, rx, ry, rz, tol) => Math.abs(wrapDelta(q.rx - rx)) < tol && Math.abs(q.ry - ry) < tol && Math.abs(wrapDelta(q.rz - rz)) < tol;
    const combos = [];
    for (const rx of [25, 35, 50, 65, -25, -35, -50, -65]) {
      for (const ry of [15, 25, 35, -15, -25, -35]) {
        for (const rz of [0, 45]) combos.push([rx, ry, rz]);
      }
    }
    for (const rx of [45, -45, 135, -135]) {
      for (const ry of [45, -45]) {
        combos.push([rx, ry, 0]);
      }
    }
    for (const [rx, ry, rz] of combos) {
      if (stage3Queue.some((q) => near(q, rx, ry, rz, 2))) continue;
      const line = bottomLineStart(positions, { rx, ry, rz });
      if (line.edge) continue;
      const sc = scoreOrientationFast(sample, rx, ry, rz, cosOverhang, maxSpanX, maxSpanY, opts.maxHeightMm);
      if (!sc) continue;
      compound.push({ sc, rx, ry, rz, plateCenterX: null, plateCenterY: null, posLabel: null, kProxy: null, label: "Corner compound " + rx + "/" + ry + "/" + rz, grid: true });
    }
    // Small secondary-axis roll tilts next to near single-axis (dead-horizontal edge) candidates.
    {
      const seeds = stage3Queue.slice();
      const rolls = [3, -3, 4.5, -4.5, 6, -6];
      for (const q of seeds) {
        const fl = q.firstLayerStart;
        const singleAxis = Math.abs(q.rx) < 4 || Math.abs(q.ry) < 4 || (fl && fl.type === "edge");
        if (!singleAxis) continue;
        const tiltRy = Math.abs(q.ry) <= Math.abs(q.rx);
        for (const d of rolls) {
          const rx = tiltRy ? q.rx : q.rx + d;
          const ry = tiltRy ? q.ry + d : q.ry;
          if (stage3Queue.some((o) => near(o, rx, ry, q.rz, 1.5))) continue;
          if (compound.some((o) => near(o, rx, ry, q.rz, 1.5))) continue;
          const sc = scoreOrientationFast(sample, rx, ry, q.rz, cosOverhang, maxSpanX, maxSpanY, opts.maxHeightMm);
          if (!sc) continue;
          compound.push({ sc, rx, ry, rz: q.rz, plateCenterX: q.plateCenterX, plateCenterY: q.plateCenterY, posLabel: q.posLabel, kProxy: q.kProxy, label: "Corner tilt " + rx + "/" + ry + "/" + q.rz + " (" + q.posLabel + ")" });
        }
      }
    }
    compound.sort((a, b) => a.sc.stage1Penalty - b.sc.stage1Penalty);
    // Keep the best by fast score, and reserve slots for moderate compound tilts (both axes
    // well off level but not steep), which the fast score tends to rank below steep tilts.
    const kept = [];
    const tryKeep = (c) => {
      if (kept.includes(c)) return;
      if (kept.some((o) => near(o, c.rx, c.ry, c.rz, 3))) return;
      if (stage3Queue.some((o) => near(o, c.rx, c.ry, c.rz, 1.5))) return;
      kept.push(c);
    };
    for (const c of compound) { if (kept.length >= 6) break; tryKeep(c); }
    for (const absRx of [45, 135]) {
      const group = compound.filter((c) => c.grid && Math.abs(c.rx) === absRx && Math.abs(c.ry) === 45);
      let added = 0;
      for (const c of group) {
        if (added >= 2) break;
        const before = kept.length;
        tryKeep(c);
        if (kept.length > before) added++;
      }
    }
    const moderate = compound.filter((c) => c.grid && Math.max(Math.abs(c.rx), Math.abs(c.ry)) <= 30);
    let modAdded = 0;
    for (const c of moderate) {
      if (modAdded >= 8) break;
      const before = kept.length;
      tryKeep(c);
      if (kept.length > before) modAdded++;
    }
    for (const c of compound) { if (kept.length >= 16) break; tryKeep(c); }
    for (const c of kept) {
      const sc = c.sc;
      const halfX = 0.5 * sc.sizeX, halfY = 0.5 * sc.sizeY;
      const plX = c.plateCenterX ?? (opts.allowOffCenter ? Math.min(centerPlateX, usableMinX + halfX) : centerPlateX);
      const plY = c.plateCenterY ?? (opts.allowOffCenter ? Math.min(centerPlateY, usableMinY + halfY) : centerPlateY);
      stage3Queue.push({
        ...sc,
        plateCenterX: plX,
        plateCenterY: plY,
        posLabel: c.posLabel ?? (opts.allowOffCenter ? "front-left" : "center"),
        targetMinZ: opts.targetClearanceMm,
        kProxy: c.kProxy ?? membraneStiffnessProxy(vat, plX, plY, sc.sizeX, sc.sizeY),
        label: c.label,
        stage2RankScore: 0,
      });
    }
  }

  // After compound corner-first poses are selected (so their seeds are never polluted),
  // screen the four side-to-vertical orthogonal orientations and add any that sit on a
  // compact, uniform-area end face of an expanding body with much lower peak peel area
  // than the unrotated baseline.
  {
    const endRots = [
      [90, 0, 0],
      [-90, 0, 0],
      [0, 90, 0],
      [0, -90, 0],
    ];
    let basePeakArea = null;
    const estimatePeakArea = (mesh) => {
      const zLo = mesh.bounds.zMin + Math.min(0.5, Math.max(0.1, (mesh.bounds.zMax - mesh.bounds.zMin) * 0.05));
      const zHi = Math.max(zLo + 0.5, mesh.bounds.zMax - 0.5);
      let peak = 0;
      for (let k = 0; k < 6; k++) {
        const z = zLo + (k / 5) * (zHi - zLo);
        const s = sliceMeshAtZ(mesh, z, 1.5);
        if (!s.empty && s.areaMm2 > peak) peak = s.areaMm2;
      }
      return peak;
    };
    const px = Math.min(opts.stage3PixelMm, 1.0);
    for (const [arx, ary, arz] of endRots) {
      if (stage3Queue.some((q) => Math.abs(wrapDelta(q.rx - arx)) < 2 && Math.abs(q.ry - ary) < 2 && Math.abs(wrapDelta(q.rz - arz)) < 2)) continue;
      const sc = scoreOrientationFast(sample, arx, ary, arz, cosOverhang, maxSpanX, maxSpanY, opts.maxHeightMm);
      if (!sc) continue;
      const candLine = bottomLineStart(positions, { rx: arx, ry: ary, rz: arz });
      if (candLine.edge) continue;
      const halfX = 0.5 * sc.sizeX;
      const halfY = 0.5 * sc.sizeY;
      const plX = opts.allowOffCenter ? Math.min(centerPlateX, usableMinX + halfX) : centerPlateX;
      const plY = opts.allowOffCenter ? Math.min(centerPlateY, usableMinY + halfY) : centerPlateY;
      const mesh = transformToEngineMesh(positions, origBounds, arx, ary, arz, plX, plY, opts.targetClearanceMm);
      const fl = measureFirstLayerStartMesh(mesh, px);
      if (!(fl.areaMm2 >= 20.0 && fl.areaMm2 <= 180.0 && fl.minorMm >= 3.0 && fl.spanMm <= 36.0 && fl.earlyAreaRamp <= 5.0 && fl.earlyAreaRatio <= 1.10)) continue;
      const candPeak = estimatePeakArea(mesh);
      if (!isCompactUniformStartFace(fl, candLine.edge, candPeak)) continue;
      if (basePeakArea === null) {
        const baseMesh = transformToEngineMesh(positions, origBounds, 0, 0, 0, centerPlateX, centerPlateY, opts.targetClearanceMm);
        basePeakArea = estimatePeakArea(baseMesh);
      }
      if (!(basePeakArea > 0 && candPeak <= basePeakArea * 0.65)) continue;
      stage3Queue.push({
        ...sc,
        plateCenterX: plX,
        plateCenterY: plY,
        posLabel: opts.allowOffCenter ? "front-left" : "center",
        targetMinZ: opts.targetClearanceMm,
        kProxy: membraneStiffnessProxy(vat, plX, plY, sc.sizeX, sc.sizeY),
        label: "End face " + arx + "/" + ary + "/" + arz + " (" + (opts.allowOffCenter ? "front-left" : "center") + ")",
        stage2RankScore: 0,
      });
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

  // Corner-first: penalize poses whose lowest vertices form a dead-level bottom edge line.
  for (const c of evaluated) {
    c.scoreBeforeLinePenalty = c.score;
    const line = bottomLineStart(positions, c.rotationDeg);
    c.bottomLineStart = line.edge;
    if (line.edge) c.score = Number((c.score - Math.min(120, 55 + line.major * 2.0)).toFixed(2));
    else {
      const shallow = bottomLineStart(positions, c.rotationDeg, 1.0);
      if (shallow.edge) {
        c.bottomLineStart = true;
        c.score = Number((c.score - 30).toFixed(2));
      }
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
  if (opts.topK >= 4) {
    for (const targetAbsRx of [45, 135]) {
      const isCorner = (r) =>
        Math.abs(Math.abs(r.rotationDeg.rx) - targetAbsRx) < 5 &&
        Math.abs(Math.abs(r.rotationDeg.ry) - 45) < 5;
      if (!recommendations.some(isCorner)) {
        const bestC = evaluated.find(isCorner);
        if (bestC) {
          recommendations.push({ rank: recommendations.length + 1, ...bestC });
        }
      }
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
        rationale: "Single-axis blade-edge start (" + bb.bladeLengthMm.toFixed(1) + " mm notched blade) beat 2-axis corner start on first-layer peel capability ratio (" +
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
  const mcTrials = Math.max(0, Math.round(Number(opts.mcTrials ?? 10)));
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
  // Blade-edge promotions build their record separately; attach supportability there too.
  const fillSupportability = (rec) => {
    if (!rec || rec.supportability || !supportModel) return;
    const rr = rec.rotationDeg || {};
    const R = buildRotMatrixXYZ(Number(rr.rx) || 0, Number(rr.ry) || 0, Number(rr.rz) || 0);
    const ev = evaluateSupportability(sweepSample, R, cosOverhang);
    const exact = measureCosmetic(supportModel.tagged, R, cosOverhang);
    const cups = suctionScoreFromCups({ cupCount: rec.cupCount || 0, maxCupVolumeMm3: rec.maxCupVolumeMm3 || 0 });
    rec.supportability = {
      cosmeticDownwardAreaMm2: Number(exact.cosmeticDown.toFixed(2)),
      bladeRunLengthMm: Number(ev.bladeRunLengthMm.toFixed(1)),
      bladeRunCount: ev.bladeRunCount,
      peelMarginProxy: Number(ev.peelMarginProxy.toFixed(3)),
      suctionCupScore: Number(cups.toFixed(2)),
      dimpleDownwardAreaMm2: Number(exact.dimpleDown.toFixed(2)),
    };
  };
  fillSupportability(baselineResult);
  for (const rec of recommendations) fillSupportability(rec);

  attachMc(baselineResult, 0);
  for (let i = 0; i < recommendations.length; i++) attachMc(recommendations[i], i + 1);
  for (let i = 0; i < evaluated.length; i++) delete evaluated[i]._mcData;

  const runtimeMs = Number((now() - t0).toFixed(1));
  if (opts.onProgress) opts.onProgress({ stage: 3, pct: 100, detail: "Auto-Pose complete" });

  return {
    baseline: baselineResult,
    recommendations,
    // Every Stage 3 pose with its score before the corner-first line penalty, so callers that
    // build orientation basins can keep the pre-corner-first ordering.
    evaluatedOrientations: evaluated.map((c) => ({
      rotationDeg: { ...c.rotationDeg },
      offsetMm: { ...c.offsetMm },
      posLabel: c.posLabel,
      label: c.label,
      score: c.score,
      scoreBeforeLinePenalty: Number.isFinite(c.scoreBeforeLinePenalty) ? c.scoreBeforeLinePenalty : c.score,
      scoreBeforeCornerFirst: Number((Number.isFinite(c.scoreBeforeCornerFirst) ? c.scoreBeforeCornerFirst : c.score).toFixed(2)),
    })),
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
