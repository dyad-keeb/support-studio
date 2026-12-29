// topo_optimizer.js - Phase 4a Topology Optimization Support Engine
// Zero-dependency typed-array ES module (Browser Web Worker + Headless Node).
// Coordinates: printer frame (+X right / long axis, +Y back / short axis, Z up, Z = 0 build plate).
//
// Pipeline:
//   4a. Surface-tag-aware tip placement + 3D multi-layer ground-structure candidate lattice
//       routing around part body and No-Touch keep-out volumes using CSR spatial grid.
//   4b. Physics-driven peel load estimation (from calibration_profile + membrane compliance),
//       exterior-accessibility removability scoring, iterative optimality-criteria sizing & pruning,
//       hard N-1 trunk redundancy enforcement, junction/brace refinement, watertight tessellation,
//       and automatic fast clearance gate verification.

import {
  CLASS_SUPPORT_OK,
  CLASS_NO_TOUCH,
  CLASS_AESTHETIC,
  CLASS_DIMPLE_ALLOWED,
  CLASS_CRITICAL_EDGE,
  buildPartSpatialGrid,
  pointMinDistToGrid,
  segmentClearanceCheck,
} from "./support_generator.js";
import {
  TARGET_GEN_TAN,
  MAX_BRANCH_FANOUT,
  segmentElevationDeg,
  findSteepAttachmentOnTrunk,
  trimTrunkToZ,
  buildDiagonalBraces,
  analyzeSupportPrintability,
  clusterRaftAnchors,
} from "./support_printability.js";
import { runClearanceGate } from "./clearance_gate.js";
import { lcdToVatCoords } from "./index.js";
import {
  DEFAULT_CALIBRATION_PROFILE,
  mergeCalibration,
  toPeelSimParams,
} from "./calibration_profile.js";
import {
  DEFAULT_BLADE_OPTIONS,
  detectBladeRuns,
  planNotchedBladeRun,
  emitNotchedBladeMesh,
  emitRelocatedStarterAttachments,
  connectBladesWithTreeFeeds,
  dropUnlinkedGeometricBlades,
  bladePeelContacts,
  auditNotchedBlades,
} from "./notched_blade.js";
import {
  DEFAULT_DIMPLE_OPTIONS,
  planSubflushDimples,
  reconcileDimpleCarving,
  auditSubflushDimples,
} from "./subflush_dimple.js";

const DEG = Math.PI / 180;
const now = () => (typeof performance !== "undefined" ? performance.now() : Date.now());

export const DEFAULT_TOPO_OPTIONS = Object.freeze({
  plateBounds: Object.freeze({ minX: 0, maxX: 233, minY: 0, maxY: 142 }),
  overhangAngleDeg: 45,
  // Tip & strut diameter bounds (mm)
  tipDiameterMm: 0.45,
  aestheticTipDiameterMm: 0.30,
  criticalTipDiameterMm: 0.48,
  dimpleTipDiameterMm: 0.42,
  neckDiameterMm: 0.90,
  minBranchDiameterMm: 0.95,
  maxBranchDiameterMm: 1.65,
  initBranchDiameterMm: 1.40,
  minTrunkDiameterMm: 1.55,
  maxTrunkDiameterMm: 2.80,
  initTrunkDiameterMm: 2.35,
  braceDiameterMm: 0.95,
  // Contact spacing per surface class (mm)
  tipSpacingMm: 5.8,
  aestheticSpacingMm: 8.5,
  criticalSpacingMm: 3.4,
  matingSpacingMm: 6.5,
  maxTips: 220,
  // Optimization parameters
  maxIterations: 8,
  removabilityWeight: 0.45,
  targetMargin: 3.0,
  redundancyRequired: true,
  minClearanceMm: 0.60,
  clearanceBufferMm: 0.25,
  noTouchClearanceMm: 1.40,
  rootSeparationMm: 11.0,
  clusterRadiusMm: 18.0,
  candidatePathsPerTip: 4,
  junctionMergeMm: 2.2,
  slendernessBraceLimit: 8.5,
  // Notched blades for stiff geometric edges/rims
  ...DEFAULT_BLADE_OPTIONS,
  bladeSegmentMm: 2.4,
  bladeGapMm: 1.6,
  // Subflush recessed dimples on tagged Mating / Dimple faces
  ...DEFAULT_DIMPLE_OPTIONS,
  dimpleRadiusMm: 0.35,
  enableSplitRafts: true,
  raftThicknessMm: 0.8,
  raftMarginMm: 3.0,
  raftChamferMm: 0.8,
  raftClusterRadiusMm: 18.0,
  cylinderSides: 10,
  calibration: null,
  onProgress: null,
});

// ------------------------------------------------------------------ Watertight Mesh Builder
class WatertightMeshBuilder {
  constructor(initialTris = 4096) {
    this.data = new Float32Array(initialTris * 9);
    this.triCount = 0;
  }

  _ensure(extraTris) {
    const need = (this.triCount + extraTris) * 9;
    if (need <= this.data.length) return;
    let cap = this.data.length;
    while (cap < need) cap *= 2;
    const next = new Float32Array(cap);
    next.set(this.data.subarray(0, this.triCount * 9));
    this.data = next;
  }

  addTri(ax, ay, az, bx, by, bz, cx, cy, cz) {
    this._ensure(1);
    const o = this.triCount * 9;
    const d = this.data;
    d[o] = ax; d[o + 1] = ay; d[o + 2] = az;
    d[o + 3] = bx; d[o + 4] = by; d[o + 5] = bz;
    d[o + 6] = cx; d[o + 7] = cy; d[o + 8] = cz;
    this.triCount++;
  }

  addFrustum(x0, y0, z0, x1, y1, z1, r0, r1, sides = 10) {
    const dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
    const len = Math.hypot(dx, dy, dz);
    if (len < 1e-4 || (r0 <= 1e-5 && r1 <= 1e-5)) return;
    const wx = dx / len, wy = dy / len, wz = dz / len;
    let ux, uy, uz;
    if (Math.abs(wz) < 0.9) {
      const inv = 1 / Math.hypot(-wy, wx);
      ux = -wy * inv; uy = wx * inv; uz = 0;
    } else {
      const inv = 1 / Math.hypot(wz, -wy);
      ux = 0; uy = wz * inv; uz = -wy * inv;
    }
    const vx = wy * uz - wz * uy;
    const vy = wz * ux - wx * uz;
    const vz = wx * uy - wy * ux;

    const rr0 = Math.max(1e-4, r0);
    const rr1 = Math.max(1e-4, r1);
    this._ensure(sides * 4);

    const aX = new Float64Array(sides), aY = new Float64Array(sides), aZ = new Float64Array(sides);
    const bX = new Float64Array(sides), bY = new Float64Array(sides), bZ = new Float64Array(sides);
    for (let i = 0; i < sides; i++) {
      const ang = (2 * Math.PI * i) / sides;
      const ca = Math.cos(ang), sa = Math.sin(ang);
      const rx = ux * ca + vx * sa;
      const ry = uy * ca + vy * sa;
      const rz = uz * ca + vz * sa;
      aX[i] = x0 + rx * rr0; aY[i] = y0 + ry * rr0; aZ[i] = z0 + rz * rr0;
      bX[i] = x1 + rx * rr1; bY[i] = y1 + ry * rr1; bZ[i] = z1 + rz * rr1;
    }

    for (let i = 0; i < sides; i++) {
      const j = (i + 1) % sides;
      this.addTri(aX[i], aY[i], aZ[i], aX[j], aY[j], aZ[j], bX[j], bY[j], bZ[j]);
      this.addTri(aX[i], aY[i], aZ[i], bX[j], bY[j], bZ[j], bX[i], bY[i], bZ[i]);
      this.addTri(x0, y0, z0, aX[j], aY[j], aZ[j], aX[i], aY[i], aZ[i]);
      this.addTri(x1, y1, z1, bX[i], bY[i], bZ[i], bX[j], bY[j], bZ[j]);
    }
  }

  addJointSphere(cx, cy, cz, r, latBands = 4, lonBands = 8) {
    if (r <= 1e-4) return;
    this._ensure(latBands * lonBands * 2);
    const topZ = cz + r, botZ = cz - r;
    const rings = [];
    for (let la = 1; la < latBands; la++) {
      const phi = (Math.PI * la) / latBands;
      const sp = Math.sin(phi), cp = Math.cos(phi);
      const ring = new Float64Array(lonBands * 3);
      for (let lo = 0; lo < lonBands; lo++) {
        const th = (2 * Math.PI * lo) / lonBands;
        ring[lo * 3] = cx + r * sp * Math.cos(th);
        ring[lo * 3 + 1] = cy + r * sp * Math.sin(th);
        ring[lo * 3 + 2] = cz + r * cp;
      }
      rings.push(ring);
    }
    const r0 = rings[0];
    for (let lo = 0; lo < lonBands; lo++) {
      const lo2 = (lo + 1) % lonBands;
      this.addTri(cx, cy, topZ, r0[lo * 3], r0[lo * 3 + 1], r0[lo * 3 + 2], r0[lo2 * 3], r0[lo2 * 3 + 1], r0[lo2 * 3 + 2]);
    }
    for (let ri = 0; ri < rings.length - 1; ri++) {
      const a = rings[ri], b = rings[ri + 1];
      for (let lo = 0; lo < lonBands; lo++) {
        const lo2 = (lo + 1) % lonBands;
        const a0x = a[lo * 3], a0y = a[lo * 3 + 1], a0z = a[lo * 3 + 2];
        const a1x = a[lo2 * 3], a1y = a[lo2 * 3 + 1], a1z = a[lo2 * 3 + 2];
        const b0x = b[lo * 3], b0y = b[lo * 3 + 1], b0z = b[lo * 3 + 2];
        const b1x = b[lo2 * 3], b1y = b[lo2 * 3 + 1], b1z = b[lo2 * 3 + 2];
        this.addTri(a0x, a0y, a0z, b0x, b0y, b0z, b1x, b1y, b1z);
        this.addTri(a0x, a0y, a0z, b1x, b1y, b1z, a1x, a1y, a1z);
      }
    }
    const rL = rings[rings.length - 1];
    for (let lo = 0; lo < lonBands; lo++) {
      const lo2 = (lo + 1) % lonBands;
      this.addTri(cx, cy, botZ, rL[lo2 * 3], rL[lo2 * 3 + 1], rL[lo2 * 3 + 2], rL[lo * 3], rL[lo * 3 + 1], rL[lo * 3 + 2]);
    }
  }

  addBladePrism(x0, y0, z0, x1, y1, z1, zBot, halfWBot, halfWTop) {
    const dx = x1 - x0, dy = y1 - y0;
    const len = Math.hypot(dx, dy);
    if (len < 1e-3) return;
    const px = -dy / len, py = dx / len;
    const b0 = [x0 + px * halfWBot, y0 + py * halfWBot, zBot];
    const b1 = [x1 + px * halfWBot, y1 + py * halfWBot, zBot];
    const b2 = [x1 - px * halfWBot, y1 - py * halfWBot, zBot];
    const b3 = [x0 - px * halfWBot, y0 - py * halfWBot, zBot];
    const t0 = [x0 + px * halfWTop, y0 + py * halfWTop, z0];
    const t1 = [x1 + px * halfWTop, y1 + py * halfWTop, z1];
    const t2 = [x1 - px * halfWTop, y1 - py * halfWTop, z1];
    const t3 = [x0 - px * halfWTop, y0 - py * halfWTop, z0];
    const quad = (p0, p1, p2, p3) => {
      this.addTri(p0[0], p0[1], p0[2], p1[0], p1[1], p1[2], p2[0], p2[1], p2[2]);
      this.addTri(p0[0], p0[1], p0[2], p2[0], p2[1], p2[2], p3[0], p3[1], p3[2]);
    };
    quad(b0, b3, b2, b1);
    quad(t0, t1, t2, t3);
    quad(b0, b1, t1, t0);
    quad(b1, b2, t2, t1);
    quad(b2, b3, t3, t2);
    quad(b3, b0, t0, t3);
  }

  // Scraper lip: the footprint hull sits on the plate at zBot, and the sides flare OUTWARD at 45 degrees
  // toward zTop, so a scraper can wedge under the overhanging top lip. Trunks stand on the top face.
  addChamferedRaft(hull, zBot, zTop, chamferMm) {
    const n = hull.length;
    if (n < 3) return;
    let cx = 0, cy = 0;
    for (let i = 0; i < n; i++) { cx += hull[i][0]; cy += hull[i][1]; }
    cx /= n; cy /= n;
    const flare = Math.max(0, Math.min(chamferMm, zTop - zBot));
    const top = offsetHullOutward(hull, cx, cy, flare);
    this._ensure(n * 4);
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      this.addTri(cx, cy, zBot, hull[j][0], hull[j][1], zBot, hull[i][0], hull[i][1], zBot);
      this.addTri(cx, cy, zTop, top[i][0], top[i][1], zTop, top[j][0], top[j][1], zTop);
      this.addTri(hull[i][0], hull[i][1], zBot, hull[j][0], hull[j][1], zBot, top[j][0], top[j][1], zTop);
      this.addTri(hull[i][0], hull[i][1], zBot, top[j][0], top[j][1], zTop, top[i][0], top[i][1], zTop);
    }
  }

  toFloat32Array() {
    return this.data.slice(0, this.triCount * 9);
  }
}

function computeFlatNormals(positions) {
  const normals = new Float32Array(positions.length);
  for (let o = 0; o < positions.length; o += 9) {
    const ux = positions[o + 3] - positions[o];
    const uy = positions[o + 4] - positions[o + 1];
    const uz = positions[o + 5] - positions[o + 2];
    const vx = positions[o + 6] - positions[o];
    const vy = positions[o + 7] - positions[o + 1];
    const vz = positions[o + 8] - positions[o + 2];
    let nx = uy * vz - uz * vy;
    let ny = uz * vx - ux * vz;
    let nz = ux * vy - uy * vx;
    const len = Math.hypot(nx, ny, nz);
    if (len > 1e-12) { nx /= len; ny /= len; nz /= len; }
    else { nx = 0; ny = 0; nz = 1; }
    normals[o] = nx; normals[o + 1] = ny; normals[o + 2] = nz;
    normals[o + 3] = nx; normals[o + 4] = ny; normals[o + 5] = nz;
    normals[o + 6] = nx; normals[o + 7] = ny; normals[o + 8] = nz;
  }
  return normals;
}

// Move every vertex of a CCW convex hull outward by distMm along its outward angle bisector (miter offset,
// capped) so each edge moves out by about distMm.
function offsetHullOutward(hull, cx, cy, distMm) {
  const n = hull.length;
  const out = new Array(n);
  if (!(distMm > 0)) { for (let i = 0; i < n; i++) out[i] = [hull[i][0], hull[i][1]]; return out; }
  const nrm = new Array(n);
  for (let i = 0; i < n; i++) {
    const a = hull[i], b = hull[(i + 1) % n];
    let ex = b[0] - a[0], ey = b[1] - a[1];
    const L = Math.hypot(ex, ey) || 1;
    ex /= L; ey /= L;
    let nx = ey, ny = -ex; // right normal of a CCW edge points outward
    const mx = (a[0] + b[0]) / 2 - cx, my = (a[1] + b[1]) / 2 - cy;
    if (nx * mx + ny * my < 0) { nx = -nx; ny = -ny; }
    nrm[i] = [nx, ny];
  }
  for (let i = 0; i < n; i++) {
    const p = nrm[(i - 1 + n) % n], q = nrm[i];
    let bx = p[0] + q[0], by = p[1] + q[1];
    const bl = Math.hypot(bx, by);
    if (bl < 1e-9) { out[i] = [hull[i][0] + q[0] * distMm, hull[i][1] + q[1] * distMm]; continue; }
    bx /= bl; by /= bl;
    const cosHalf = Math.max(0.34, bx * q[0] + by * q[1]);
    const m = distMm / cosHalf;
    out[i] = [hull[i][0] + bx * m, hull[i][1] + by * m];
  }
  return out;
}

function convexHull2D(pts) {
  if (pts.length <= 3) return pts.slice();
  const s = pts.slice().sort((a, b) => (a[0] !== b[0] ? a[0] - b[0] : a[1] - b[1]));
  const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lo = [];
  for (const p of s) {
    while (lo.length >= 2 && cross(lo[lo.length - 2], lo[lo.length - 1], p) <= 0) lo.pop();
    lo.push(p);
  }
  const hi = [];
  for (let i = s.length - 1; i >= 0; i--) {
    const p = s[i];
    while (hi.length >= 2 && cross(hi[hi.length - 2], hi[hi.length - 1], p) <= 0) hi.pop();
    hi.push(p);
  }
  lo.pop(); hi.pop();
  return lo.concat(hi);
}

function clampToPlate(x, y, pb, pad = 2.5) {
  return [
    Math.max(pb.minX + pad, Math.min(pb.maxX - pad, x)),
    Math.max(pb.minY + pad, Math.min(pb.maxY - pad, y)),
  ];
}

function frustumVolume(len, d0, d1) {
  const r0 = 0.5 * d0, r1 = 0.5 * d1;
  return (Math.PI * len / 3.0) * (r0 * r0 + r0 * r1 + r1 * r1);
}

/**
 * Compute exterior accessibility removability score in [0.15, 1.0] for a 3D point/strut midpoint.
 * Points closer to the exterior XY silhouette and with wide part clearance score higher (easier to snip);
 * points trapped deep underneath interior overhangs score lower.
 */
function computeRemovabilityScore(grid, mx, my, mz, partBounds) {
  const cx = 0.5 * (partBounds.minX + partBounds.maxX);
  const cy = 0.5 * (partBounds.minY + partBounds.maxY);
  const halfX = Math.max(4.0, 0.5 * (partBounds.maxX - partBounds.minX));
  const halfY = Math.max(4.0, 0.5 * (partBounds.maxY - partBounds.minY));

  // Normalized radial position relative to part bounding box (0 at center, >= 1 at/outside perimeter)
  const rx = (mx - cx) / halfX;
  const ry = (my - cy) / halfY;
  const radial = Math.min(1.4, Math.hypot(rx, ry));
  const perimeterFactor = Math.min(1.0, Math.max(0.0, (radial - 0.15) / 0.95));

  // Outward ray accessibility: cast a short outward probe from midpoint along radial direction
  let dirX = mx - cx, dirY = my - cy;
  const dLen = Math.hypot(dirX, dirY);
  if (dLen > 1e-3) { dirX /= dLen; dirY /= dLen; } else { dirX = 1; dirY = 0; }

  const probeLen = Math.min(16.0, Math.max(6.0, 0.35 * Math.min(halfX, halfY)));
  const rayChk = segmentClearanceCheck(
    grid,
    mx, my, mz,
    mx + dirX * probeLen, my + dirY * probeLen, mz,
    0.8, 0, 0.3, 0, 0
  );
  const rayFactor = rayChk.ok ? 1.0 : Math.min(0.65, Math.max(0.15, rayChk.minDist / 3.0));

  // Clearance from surrounding part geometry
  const localClear = Math.min(6.0, pointMinDistToGrid(grid, mx, my, mz, 6.0));
  const clearFactor = Math.min(1.0, localClear / 4.5);

  const score = 0.45 * perimeterFactor + 0.35 * rayFactor + 0.20 * clearFactor;
  return Math.max(0.15, Math.min(1.0, score));
}

/**
 * Estimate per-tip peel force demand (N) from calibration profile + membrane compliance + tip spacing.
 */
function estimateTipPeelLoadN(tip, simParams, spacingMm, zBounds) {
  const vat = simParams.vat;
  const resin = simParams.resin;
  const [u, v] = lcdToVatCoords(vat, tip.x, tip.y);
  const halfL = 0.5 * vat.L_long_mm;
  const halfS = 0.5 * vat.L_short_mm;

  // Center of vat has highest membrane span and snap amplification; edges are stiffer
  const spanFactorL = Math.max(0.35, 1.0 - Math.pow(Math.min(1.0, Math.abs(u) / halfL), 2));
  const spanFactorS = Math.max(0.35, 1.0 - Math.pow(Math.min(1.0, Math.abs(v) / halfS), 2));
  const membraneAmplification = 0.70 + 0.65 * Math.sqrt(spanFactorL * spanFactorS);

  // Lower tension (T_eff) increases film deflection & snap load
  const tEff = Math.sqrt(vat.T_short_N_per_mm * vat.T_long_N_per_mm);
  const tensionFactor = Math.max(0.75, Math.min(1.6, 0.48 / Math.max(tEff, 0.15)));

  // Tributary area around tip
  const tribAreaMm2 = Math.min(64.0, Math.max(8.0, spacingMm * spacingMm * 0.72));
  const pressureMpa = resin.adhesionStressMpa * 0.32;
  const classBoost = tip.tag === CLASS_CRITICAL_EDGE ? 1.25 : (tip.tag === CLASS_AESTHETIC ? 0.80 : 1.0);
  const zFrac = zBounds.maxZ > zBounds.minZ ? (tip.z - zBounds.minZ) / (zBounds.maxZ - zBounds.minZ) : 0.5;
  const heightBoost = 1.0 + 0.20 * zFrac;

  return Math.max(0.25, tribAreaMm2 * pressureMpa * membraneAmplification * tensionFactor * classBoost * heightBoost);
}

/**
 * Topology Optimization Support Engine (Phase 4a).
 *
 * @param {Float32Array | { positions?: Float32Array, verts?: Float32Array, faceTags?: Uint8Array, tags?: Uint8Array }} partMesh
 * @param {object} [userOptions]
 */
export function optimizeSupports(partMesh, userOptions = {}) {
  const t0 = now();
  const opts = {
    ...DEFAULT_TOPO_OPTIONS,
    ...userOptions,
    plateBounds: { ...DEFAULT_TOPO_OPTIONS.plateBounds, ...(userOptions.plateBounds || {}) },
  };
  const positions = partMesh instanceof Float32Array ? partMesh : (partMesh.positions || partMesh.verts);
  if (!positions || positions.length < 9) {
    throw new Error("optimizeSupports requires a non-empty triangle mesh.");
  }
  const faceTags = opts.faceTags || opts.tags || (partMesh instanceof Float32Array ? null : (partMesh.faceTags || partMesh.tags || null));

  const cal = mergeCalibration(DEFAULT_CALIBRATION_PROFILE, opts.calibration || {});
  const simParams = toPeelSimParams(cal);
  const pb = opts.plateBounds;
  const minClear = opts.minClearanceMm + opts.clearanceBufferMm;
  const noTouchClear = opts.noTouchClearanceMm;

  if (opts.onProgress) opts.onProgress({ stage: "grid", pct: 10, detail: "Building spatial grid" });
  const grid = buildPartSpatialGrid(positions, faceTags, 3.0);
  const partBounds = grid.bounds;

  // ------------------------------------------------------------------ 1. Surface-Tag-Aware Tip Placement
  const cosOverhang = Math.cos(opts.overhangAngleDeg * DEG);
  const triCount = Math.floor(positions.length / 9);
  const rawCands = [];
  const lowBandZ = partBounds.minZ + opts.bladeEdgeBandMm;
  const bladeBuckets = new Map();

  for (let t = 0; t < triCount; t++) {
    const tag = faceTags ? faceTags[t] : CLASS_SUPPORT_OK;
    if (tag === CLASS_NO_TOUCH) continue;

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
    const nx = crx / len, ny = cry / len, nz = crz / len;
    const mx = (ax + bx + cx) / 3;
    const my = (ay + by + cy) / 3;
    const mz = (az + bz + cz) / 3;
    if (mz < 1.2) continue;
    // Allow slightly steeper downward-facing anchor walls (nz < -0.45) in the lower 24 mm to stabilize against hinge rocking
    const baseAnchorBand = mz <= partBounds.minZ + 24.0;
    if (nz >= (baseAnchorBand ? Math.max(-cosOverhang, -0.45) : -cosOverhang)) continue;

    // Collect lowest-edge candidates for optional dashed blades
    if (opts.enableDashedBlades && mz <= lowBandZ && mz <= opts.bladeMaxHeightMm && tag !== CLASS_AESTHETIC) {
      const gx = Math.floor(mx / 2.2), gy = Math.floor(my / 2.2);
      const bk = gx * 4096 + gy;
      const prev = bladeBuckets.get(bk);
      if (!prev || mz < prev.z) bladeBuckets.set(bk, { x: mx, y: my, z: mz, tag });
    }

    const isBaseAnchor = mz <= partBounds.minZ + 12.0;
    let prio = -nz + (1.0 / (1.0 + mz * 0.05)) + (isBaseAnchor ? 1.6 : 0.0);
    if (tag === CLASS_CRITICAL_EDGE) prio += 3.0;
    else if (tag === CLASS_DIMPLE_ALLOWED) prio += 1.2;
    else if (tag === CLASS_AESTHETIC) prio -= 0.4;

    rawCands.push({ x: mx, y: my, z: mz, nx, ny, nz, tag, prio });
  }

  rawCands.sort((a, b) => b.prio - a.prio);

  const tips = [];
  const dimples = [];
  const cellMap = new Map();
  const cStep = 3.0;

  function spacingForTag(tag) {
    if (tag === CLASS_CRITICAL_EDGE) return opts.criticalSpacingMm;
    if (tag === CLASS_AESTHETIC) return opts.aestheticSpacingMm;
    if (tag === CLASS_DIMPLE_ALLOWED) return opts.matingSpacingMm;
    return opts.tipSpacingMm;
  }

  function tipDiameterForTag(tag) {
    // Apply lateralBleedMm compensation gently (clamped to safe printable minimum)
    const bleedAdj = -0.35 * (cal.lateralBleedMm || 0);
    let base = opts.tipDiameterMm;
    if (tag === CLASS_AESTHETIC) base = opts.aestheticTipDiameterMm;
    else if (tag === CLASS_CRITICAL_EDGE) base = opts.criticalTipDiameterMm;
    else if (tag === CLASS_DIMPLE_ALLOWED) base = opts.dimpleTipDiameterMm;
    return Math.max(0.22, Math.min(0.65, Number((base + bleedAdj).toFixed(3))));
  }

  // Seed explicit slice-verified island-start tips first (respecting No-Touch) so tiny isolated islands are never skipped
  const seedIslands = Array.isArray(opts.seedIslands) ? opts.seedIslands : [];
  for (let i = 0; i < seedIslands.length; i++) {
    const isl = seedIslands[i];
    if (!isl || !Number.isFinite(isl.x) || !Number.isFinite(isl.y) || !Number.isFinite(isl.z) || isl.z < 1.2) continue;
    if (faceTags && pointMinDistToGrid(grid, isl.x, isl.y, isl.z, 0.45, CLASS_NO_TOUCH) < 0.35) continue;
    const dup = tips.some((tp) => Math.hypot(tp.x - isl.x, tp.y - isl.y, tp.z - isl.z) < 0.65);
    if (dup) continue;
    const dTip = Math.max(0.30, tipDiameterForTag(CLASS_CRITICAL_EDGE));
    const contactZ = Math.max(0.5, isl.z + 0.08);
    const neckLen = Math.min(2.6, Math.max(1.1, isl.z * 0.32));
    const neckZ = Math.max(opts.raftThicknessMm + 0.6, isl.z - neckLen);
    const sp = 1.2;
    const tipId = tips.length;
    const tipObj = {
      id: tipId,
      x: isl.x, y: isl.y, z: isl.z,
      nx: 0, ny: 0, nz: -1,
      contactX: isl.x, contactY: isl.y, contactZ,
      neckX: isl.x, neckY: isl.y, neckZ,
      tag: CLASS_CRITICAL_EDGE,
      tipDiameterMm: dTip,
      spacing: sp,
      dimple: false,
      isIslandStart: true,
      demandN: 0,
      trunkIds: [],
    };
    tipObj.demandN = estimateTipPeelLoadN(tipObj, simParams, sp, partBounds);
    tips.push(tipObj);
    const gx = Math.floor(isl.x / cStep), gy = Math.floor(isl.y / cStep), gz = Math.floor(isl.z / cStep);
    const ck = gx + "," + gy + "," + gz;
    let bucket = cellMap.get(ck);
    if (!bucket) { bucket = []; cellMap.set(ck, bucket); }
    bucket.push(tipId);
  }

  for (let i = 0; i < rawCands.length && tips.length < opts.maxTips; i++) {
    const c = rawCands[i];
    const sp = c.z <= partBounds.minZ + 12.0 ? Math.min(spacingForTag(c.tag), 3.8) : spacingForTag(c.tag);
    const gx = Math.floor(c.x / cStep), gy = Math.floor(c.y / cStep), gz = Math.floor(c.z / cStep);
    const rad = Math.ceil(sp / cStep);
    let tooClose = false;
    for (let dx = -rad; dx <= rad && !tooClose; dx++) {
      for (let dy = -rad; dy <= rad && !tooClose; dy++) {
        for (let dz = -1; dz <= 1 && !tooClose; dz++) {
          const arr = cellMap.get((gx + dx) + "," + (gy + dy) + "," + (gz + dz));
          if (!arr) continue;
          for (let k = 0; k < arr.length; k++) {
            const tp = tips[arr[k]];
            const dist = Math.hypot(c.x - tp.x, c.y - tp.y, (c.z - tp.z) * 0.65);
            if (dist < Math.min(sp, tp.spacing)) { tooClose = true; break; }
          }
        }
      }
    }
    if (tooClose) continue;

    // Strict No-Touch buffer check
    if (faceTags && pointMinDistToGrid(grid, c.x, c.y, c.z, 0.45, CLASS_NO_TOUCH) < 0.35) {
      continue;
    }

    const dTip = tipDiameterForTag(c.tag);
    const isDimple = false;
    const pen = 0.08;
    const contactX = c.x - c.nx * pen;
    const contactY = c.y - c.ny * pen;
    const contactZ = Math.max(0.5, c.z - c.nz * pen);

    const neckLen = Math.min(2.6, Math.max(1.1, c.z * 0.32));
    const neckX = c.x + c.nx * neckLen * 0.35;
    const neckY = c.y + c.ny * neckLen * 0.35;
    const neckZ = Math.max(opts.raftThicknessMm + 0.6, c.z - neckLen);

    const tipId = tips.length;
    const tipObj = {
      id: tipId,
      x: c.x, y: c.y, z: c.z,
      nx: c.nx, ny: c.ny, nz: c.nz,
      contactX, contactY, contactZ,
      neckX, neckY, neckZ,
      tag: c.tag,
      tipDiameterMm: dTip,
      spacing: sp,
      dimple: isDimple,
      demandN: 0,
      trunkIds: [],
    };
    tipObj.demandN = estimateTipPeelLoadN(tipObj, simParams, sp, partBounds);
    tips.push(tipObj);

    const ck = gx + "," + gy + "," + gz;
    let bucket = cellMap.get(ck);
    if (!bucket) { bucket = []; cellMap.set(ck, bucket); }
    bucket.push(tipId);

  }

  // Plan subflush dimples STRICTLY on CLASS_DIMPLE_ALLOWED faces
  const dimplePlan = planSubflushDimples(grid, tips, opts);
  const dimpleReconciled = reconcileDimpleCarving(positions, faceTags, tips, dimplePlan.dimples, dimplePlan.skipped);
  for (let i = 0; i < dimpleReconciled.dimples.length; i++) dimples.push(dimpleReconciled.dimples[i]);
  const skippedDimples = dimpleReconciled.skipped;

  if (opts.onProgress) opts.onProgress({ stage: "lattice", pct: 28, detail: "Building 3D ground-structure lattice" });

  // ------------------------------------------------------------------ 2. Ground-Structure Candidate Lattice (4a)
  // Cluster tips spatially (compact <= 4-tip clusters for clean steep trees)
  const clusterRad = Math.min(opts.clusterRadiusMm, 13.5);
  const clusters = [];
  for (let i = 0; i < tips.length; i++) {
    const tp = tips[i];
    let bestC = null, bestD = clusterRad;
    for (let k = 0; k < clusters.length; k++) {
      const cl = clusters[k];
      if (cl.tipIds.length >= MAX_BRANCH_FANOUT) continue;
      const d = Math.hypot(tp.x - cl.cx, tp.y - cl.cy);
      if (d < bestD) { bestD = d; bestC = cl; }
    }
    if (bestC) {
      bestC.tipIds.push(tp.id);
      const n = bestC.tipIds.length;
      bestC.cx += (tp.x - bestC.cx) / n;
      bestC.cy += (tp.y - bestC.cy) / n;
      if (tp.z > bestC.maxZ) bestC.maxZ = tp.z;
      if (tp.z < bestC.minZ) bestC.minZ = tp.z;
    } else {
      clusters.push({ id: clusters.length, cx: tp.x, cy: tp.y, minZ: tp.z, maxZ: tp.z, tipIds: [tp.id] });
    }
  }

  const raftZTop = opts.enableSplitRafts ? opts.raftThicknessMm : 0.0;
  const minAttachZ = raftZTop + 0.5;
  const maxTrunkR = opts.maxTrunkDiameterMm * 0.5;
  const partCx = 0.5 * (partBounds.minX + partBounds.maxX);
  const partCy = 0.5 * (partBounds.minY + partBounds.maxY);

  // Place spatially separated candidate roots with strictly >= 46.5 deg trunk segments
  const candRoots = [];
  function tryAddRoot(rx, ry, hubZ, minSepOverride = null) {
    const [cx, cy] = clampToPlate(rx, ry, pb, opts.raftMarginMm + 1.2);
    const sepMin = minSepOverride !== null ? minSepOverride : opts.rootSeparationMm * 0.58;
    for (let i = 0; i < candRoots.length; i++) {
      if (Math.hypot(cx - candRoots[i].x, cy - candRoots[i].y) < sepMin) {
        return null;
      }
    }
    // Check base clearance at Z = raftZTop + 0.8
    const baseCheckR = hubZ < 12.0 ? (minClear * 0.5 + opts.minTrunkDiameterMm * 0.5) : (minClear + maxTrunkR);
    if (pointMinDistToGrid(grid, cx, cy, raftZTop + 0.8, baseCheckR) < baseCheckR) {
      return null;
    }
    if (faceTags && pointMinDistToGrid(grid, cx, cy, raftZTop + 0.8, noTouchClear + maxTrunkR, CLASS_NO_TOUCH) < noTouchClear + maxTrunkR) {
      return null;
    }

    // Build vertical/steep multi-layer trunk path from plate root up to hubZ (every segment >= 46.5 deg)
    const zTop = Math.max(raftZTop + 1.1, Math.min(hubZ, partBounds.maxZ - 1.5));
    const nSeg = zTop > 28 ? 3 : (zTop > 14 ? 2 : 1);
    const waypoints = [[cx, cy, raftZTop]];
    let curX = cx, curY = cy, curZ = raftZTop;
    let pathOk = true;

    for (let s = 1; s <= nSeg; s++) {
      const nextZ = raftZTop + ((zTop - raftZTop) * s) / nSeg;
      let nx = curX, ny = curY;
      const segR = zTop < 12.0 ? opts.minTrunkDiameterMm * 0.5 : maxTrunkR;
      const segClear = zTop < 12.0 ? minClear * 0.55 : minClear;
      let chk = segmentClearanceCheck(grid, curX, curY, curZ, nx, ny, nextZ, segClear, noTouchClear, segR, 0, 0);
      if (!chk.ok) {
        // Deflect outward strictly within >= 46.5 deg cone
        const maxLat = Math.max(0, (nextZ - curZ) / TARGET_GEN_TAN - 0.25);
        if (maxLat < 1.5) { pathOk = false; break; }
        let ox = curX - partCx, oy = curY - partCy;
        const ol = Math.hypot(ox, oy);
        if (ol > 1e-3) { ox /= ol; oy /= ol; } else { ox = 1; oy = 0; }
        let found = false;
        const angles = [0, 0.55, -0.55, 1.1, -1.1, Math.PI * 0.5, -Math.PI * 0.5];
        const radii = [Math.min(3.5, maxLat), Math.min(6.5, maxLat), Math.min(10.0, maxLat)].filter((v, idx, arr) => v >= 1.5 && (idx === 0 || v > arr[idx - 1] + 0.5));
        for (let ri = 0; ri < radii.length && !found; ri++) {
          for (let ai = 0; ai < angles.length && !found; ai++) {
            const ang = angles[ai];
            const ca = Math.cos(ang), sa = Math.sin(ang);
            const [tx, ty] = clampToPlate(curX + (ox * ca - oy * sa) * radii[ri], curY + (ox * sa + oy * ca) * radii[ri], pb, opts.raftMarginMm + 1.0);
            if (segmentElevationDeg(curX, curY, curZ, tx, ty, nextZ, true) < 46.5) continue;
            const c2 = segmentClearanceCheck(grid, curX, curY, curZ, tx, ty, nextZ, minClear, noTouchClear, maxTrunkR, 0, 0);
            if (c2.ok) { nx = tx; ny = ty; found = true; }
          }
        }
        if (!found) { pathOk = false; break; }
      }
      waypoints.push([nx, ny, nextZ]);
      curX = nx; curY = ny; curZ = nextZ;
    }

    if (!pathOk) return null;

    const segs = [];
    let totalLen = 0;
    let remSum = 0;
    for (let s = 0; s < waypoints.length - 1; s++) {
      const a = waypoints[s], b = waypoints[s + 1];
      const len = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
      const rem = computeRemovabilityScore(grid, 0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), 0.5 * (a[2] + b[2]), partBounds);
      segs.push({ x0: a[0], y0: a[1], z0: a[2], x1: b[0], y1: b[1], z1: b[2], lengthMm: len, removability: rem });
      totalLen += len;
      remSum += rem * len;
    }

    const last = waypoints[waypoints.length - 1];
    const rootObj = {
      id: candRoots.length,
      x: cx, y: cy, z: raftZTop,
      hubX: last[0], hubY: last[1], hubZ: last[2],
      segments: segs,
      lengthMm: totalLen,
      diameterMm: opts.initTrunkDiameterMm,
      removability: totalLen > 1e-4 ? remSum / totalLen : 0.7,
      loadN: 0,
      active: true,
    };
    candRoots.push(rootObj);
    return rootObj;
  }

  // Generate diverse candidate roots around each cluster within steep branch reach
  for (let i = 0; i < clusters.length; i++) {
    const cl = clusters[i];
    const hubZ = Math.max(raftZTop + 3.0, cl.maxZ - 2.0);
    let ox = cl.cx - partCx, oy = cl.cy - partCy;
    const ol = Math.hypot(ox, oy);
    const baseAng = ol > 1e-3 ? Math.atan2(oy, ox) : (i * 1.1);
    const maxR = Math.max(4.0, (cl.maxZ - minAttachZ) / TARGET_GEN_TAN);

    const offsets = [
      [0, 0],
      [Math.cos(baseAng) * Math.min(5.5, maxR * 0.6), Math.sin(baseAng) * Math.min(5.5, maxR * 0.6)],
      [Math.cos(baseAng + 1.1) * Math.min(8.5, maxR * 0.8), Math.sin(baseAng + 1.1) * Math.min(8.5, maxR * 0.8)],
      [Math.cos(baseAng - 1.1) * Math.min(8.5, maxR * 0.8), Math.sin(baseAng - 1.1) * Math.min(8.5, maxR * 0.8)],
      [Math.cos(baseAng + Math.PI) * Math.min(8.0, maxR * 0.75), Math.sin(baseAng + Math.PI) * Math.min(8.0, maxR * 0.75)],
      [Math.cos(baseAng) * Math.min(13.0, maxR * 0.95), Math.sin(baseAng) * Math.min(13.0, maxR * 0.95)],
    ];
    for (let k = 0; k < offsets.length; k++) {
      tryAddRoot(cl.cx + offsets[k][0], cl.cy + offsets[k][1], hubZ);
    }
  }

  // Ensure at least 2 roots exist even on tiny parts
  if (candRoots.length < 2) {
    const ringR = Math.max(6.0, 0.45 * Math.hypot(partBounds.maxX - partBounds.minX, partBounds.maxY - partBounds.minY));
    for (let a = 0; a < 8 && candRoots.length < 4; a++) {
      const ang = (a * Math.PI) / 4;
      tryAddRoot(partCx + Math.cos(ang) * ringR, partCy + Math.sin(ang) * ringR, Math.max(raftZTop + 4.0, partBounds.minZ + 4.0), 4.0);
    }
  }

  // Build candidate branch struts: EVERY branch strictly >= 46.5 deg rising
  const maxBranchR = opts.maxBranchDiameterMm * 0.5;
  const candBranches = [];
  const tipToCandBranches = Array.from({ length: tips.length }, () => []);

  function tryAddCandBranch(tp, rt) {
    const att = findSteepAttachmentOnTrunk(rt, tp.neckX, tp.neckY, tp.neckZ, minAttachZ, TARGET_GEN_TAN);
    if (!att) return false;
    const ax = att.x, ay = att.y, az = att.z;

    const chk = segmentClearanceCheck(grid, ax, ay, az, tp.neckX, tp.neckY, tp.neckZ, minClear, noTouchClear, maxBranchR, 0, 1.8);
    if (chk.ok) {
      const len = Math.hypot(tp.neckX - ax, tp.neckY - ay, tp.neckZ - az);
      const rem = computeRemovabilityScore(grid, 0.5 * (ax + tp.neckX), 0.5 * (ay + tp.neckY), 0.5 * (az + tp.neckZ), partBounds);
      const bid = candBranches.length;
      candBranches.push({
        id: bid,
        tipId: tp.id,
        rootId: rt.id,
        segs: [{ x0: ax, y0: ay, z0: az, x1: tp.neckX, y1: tp.neckY, z1: tp.neckZ }],
        lengthMm: len,
        diameterMm: opts.initBranchDiameterMm,
        removability: rem,
        loadN: 0,
        active: true,
        protectedN1: false,
      });
      tipToCandBranches[tp.id].push(bid);
      return true;
    }

    // Steep rising two-segment elbow bypass (both segments strictly >= 46.5 deg)
    const mxBase = 0.5 * (ax + tp.neckX);
    const myBase = 0.5 * (ay + tp.neckY);
    const mz = 0.5 * (az + tp.neckZ);
    const dx = tp.neckX - ax, dy = tp.neckY - ay;
    const dLen = Math.hypot(dx, dy) || 1;
    const px = -dy / dLen, py = dx / dLen;
    for (const side of [1, -1]) {
      const mx = mxBase + px * side * 2.2;
      const my = myBase + py * side * 2.2;
      if (
        segmentElevationDeg(ax, ay, az, mx, my, mz, true) < 46.5 ||
        segmentElevationDeg(mx, my, mz, tp.neckX, tp.neckY, tp.neckZ, true) < 46.5
      ) continue;
      const c1 = segmentClearanceCheck(grid, ax, ay, az, mx, my, mz, minClear, noTouchClear, maxBranchR, 0, 0);
      if (!c1.ok) continue;
      const c2 = segmentClearanceCheck(grid, mx, my, mz, tp.neckX, tp.neckY, tp.neckZ, minClear, noTouchClear, maxBranchR, 0, 1.8);
      if (c2.ok) {
        const len = Math.hypot(mx - ax, my - ay, mz - az) + Math.hypot(tp.neckX - mx, tp.neckY - my, tp.neckZ - mz);
        const rem = computeRemovabilityScore(grid, mx, my, mz, partBounds);
        const bid = candBranches.length;
        candBranches.push({
          id: bid,
          tipId: tp.id,
          rootId: rt.id,
          segs: [
            { x0: ax, y0: ay, z0: az, x1: mx, y1: my, z1: mz },
            { x0: mx, y0: my, z0: mz, x1: tp.neckX, y1: tp.neckY, z1: tp.neckZ },
          ],
          lengthMm: len,
          diameterMm: opts.initBranchDiameterMm,
          removability: rem,
          loadN: 0,
          active: true,
          protectedN1: false,
        });
        tipToCandBranches[tp.id].push(bid);
        return true;
      }
    }
    return false;
  }

  for (let i = 0; i < tips.length; i++) {
    const tp = tips[i];
    const maxLat = Math.max(4.0, (tp.neckZ - minAttachZ) / TARGET_GEN_TAN + 2.0);
    const ranked = [];
    for (let r = 0; r < candRoots.length; r++) {
      const rt = candRoots[r];
      const dxy = Math.hypot(tp.neckX - rt.x, tp.neckY - rt.y);
      if (dxy <= maxLat) ranked.push({ r, d: dxy });
    }
    ranked.sort((a, b) => a.d - b.d);

    let added = 0;
    const targetPaths = opts.candidatePathsPerTip;
    for (let k = 0; k < ranked.length && added < targetPaths; k++) {
      if (tryAddCandBranch(tp, candRoots[ranked[k].r])) added++;
    }

    // If tip has < 2 legal steep paths, spawn local vertical candidate root(s) inside its >= 47 deg cone
    if (added < 2) {
      const coneR = Math.max(0.5, (tp.neckZ - minAttachZ - 0.5) / TARGET_GEN_TAN);
      const localRings = [0, Math.min(4.0, coneR * 0.45), Math.min(7.5, coneR * 0.8), Math.min(11.0, coneR * 0.95)];
      for (let ri = 0; ri < localRings.length && added < 2; ri++) {
        const r = localRings[ri];
        const nAng = r < 0.5 ? 1 : 8;
        for (let ai = 0; ai < nAng && added < 2; ai++) {
          const ang = (ai * 2 * Math.PI) / nAng + (tp.id * 0.37);
          const rx = tp.neckX + r * Math.cos(ang);
          const ry = tp.neckY + r * Math.sin(ang);
          const localHubZ = Math.max(minAttachZ + 0.4, tp.neckZ - Math.max(0.9, r * TARGET_GEN_TAN));
          const rt = tryAddRoot(rx, ry, localHubZ, 4.0);
          if (rt && tryAddCandBranch(tp, rt)) added++;
        }
      }
    }
  }

  // Record initial ground-structure strut count & resin volume before optimization
  let initialStruts = candBranches.length;
  let initialVolumeMm3 = 0;
  for (let i = 0; i < candRoots.length; i++) {
    initialStruts += candRoots[i].segments.length;
    initialVolumeMm3 += frustumVolume(candRoots[i].lengthMm, opts.initTrunkDiameterMm * 1.1, opts.initTrunkDiameterMm * 0.9);
  }
  for (let i = 0; i < candBranches.length; i++) {
    initialVolumeMm3 += frustumVolume(candBranches[i].lengthMm, opts.initBranchDiameterMm, opts.neckDiameterMm);
  }

  if (opts.onProgress) opts.onProgress({ stage: "optimize", pct: 52, detail: "Running iterative sizing and pruning" });

  // ------------------------------------------------------------------ 3. Iterative Physics-Driven Sizing, Removability Penalty & Pruning (4b)
  const E_green = simParams.resin.greenModulusMpa;
  const sigmaAllow = simParams.resin.tipTearStrengthMpa / Math.max(1.2, opts.targetMargin);
  const remWeight = Math.max(0.0, Number(opts.removabilityWeight));

  for (let iter = 0; iter < opts.maxIterations; iter++) {
    // Reset loads
    for (let i = 0; i < candRoots.length; i++) candRoots[i].loadN = 0;
    for (let i = 0; i < candBranches.length; i++) candBranches[i].loadN = 0;

    // Distribute each tip's peel load demand across its active candidate branches
    // weighted by axial stiffness / removability-penalized cost
    for (let ti = 0; ti < tips.length; ti++) {
      const bIds = tipToCandBranches[ti];
      if (bIds.length === 0) continue;
      let sumW = 0;
      const weights = new Float64Array(bIds.length);
      for (let k = 0; k < bIds.length; k++) {
        const br = candBranches[bIds[k]];
        if (!br.active) continue;
        const rt = candRoots[br.rootId];
        if (!rt.active) continue;
        const area = 0.25 * Math.PI * br.diameterMm * br.diameterMm;
        const stiffness = (E_green * area) / Math.max(2.0, br.lengthMm);
        const pathRem = 0.6 * br.removability + 0.4 * rt.removability;
        const remPenalty = 1.0 + remWeight * (1.0 - pathRem) * 2.2;
        const w = stiffness / remPenalty;
        weights[k] = w;
        sumW += w;
      }
      if (sumW <= 1e-12) continue;
      const demand = tips[ti].demandN;
      for (let k = 0; k < bIds.length; k++) {
        if (weights[k] <= 0) continue;
        const br = candBranches[bIds[k]];
        const f = demand * (weights[k] / sumW);
        br.loadN += f;
        candRoots[br.rootId].loadN += f;
      }
    }

    // Optimality-criteria diameter update for branches (axial stress + Euler buckling)
    for (let i = 0; i < candBranches.length; i++) {
      const br = candBranches[i];
      if (!br.active) continue;
      const reqAreaStress = br.loadN / Math.max(0.5, sigmaAllow);
      const dStress = Math.sqrt((4.0 * reqAreaStress) / Math.PI);
      // Euler buckling safeguard for slender branches: P_cr = pi^2 E I / L^2 => d >= (64 P L^2 / (pi^3 E))^(1/4)
      const dBuckle = Math.pow((64.0 * Math.max(0.15, br.loadN * 2.5) * br.lengthMm * br.lengthMm) / (Math.pow(Math.PI, 3) * E_green), 0.25);
      const targetD = Math.max(opts.minBranchDiameterMm, Math.min(opts.maxBranchDiameterMm, Math.max(dStress, dBuckle)));
      br.diameterMm = 0.55 * br.diameterMm + 0.45 * targetD;
    }

    // Optimality-criteria diameter update for trunks
    for (let i = 0; i < candRoots.length; i++) {
      const rt = candRoots[i];
      if (!rt.active) continue;
      const reqAreaStress = rt.loadN / Math.max(0.5, sigmaAllow);
      const dStress = Math.sqrt((4.0 * reqAreaStress) / Math.PI);
      const dBuckle = Math.pow((64.0 * Math.max(0.5, rt.loadN * 2.0) * Math.pow(Math.min(24.0, rt.lengthMm), 2)) / (Math.pow(Math.PI, 3) * E_green), 0.25);
      const targetD = Math.max(opts.minTrunkDiameterMm, Math.min(opts.maxTrunkDiameterMm, Math.max(dStress, dBuckle)));
      rt.diameterMm = 0.55 * rt.diameterMm + 0.45 * targetD;
    }

    // Pruning pass (starting after iteration 1): prune excess low-efficiency branches per tip
    // while strictly preserving Hard N-1 Trunk Redundancy (>= 2 distinct active roots per tip).
    if (iter >= 1) {
      const minKeep = opts.redundancyRequired ? 2 : 1;
      for (let ti = 0; ti < tips.length; ti++) {
        const bIds = tipToCandBranches[ti];
        const activeList = [];
        for (let k = 0; k < bIds.length; k++) {
          const br = candBranches[bIds[k]];
          if (br.active && candRoots[br.rootId].active) activeList.push(br);
        }
        if (activeList.length <= minKeep) continue;

        // Rank active branches by efficiency = load / (volume * removabilityPenalty)
        activeList.sort((a, b) => {
          const ra = candRoots[a.rootId], rb = candRoots[b.rootId];
          const remA = 0.6 * a.removability + 0.4 * ra.removability;
          const remB = 0.6 * b.removability + 0.4 * rb.removability;
          const effA = (a.loadN + 0.05) / (Math.max(1.0, a.lengthMm) * (1.0 + remWeight * (1.0 - remA) * 2.5));
          const effB = (b.loadN + 0.05) / (Math.max(1.0, b.lengthMm) * (1.0 + remWeight * (1.0 - remB) * 2.5));
          return effB - effA;
        });

        // Prune the weakest branch if remaining branches still span >= minKeep distinct roots
        const worst = activeList[activeList.length - 1];
        const remRoots = new Set();
        for (let k = 0; k < activeList.length - 1; k++) remRoots.add(activeList[k].rootId);
        if (remRoots.size >= minKeep) {
          worst.active = false;
        }
      }

      // Deactivate any root that has 0 active branches attached
      const rootRefCount = new Int32Array(candRoots.length);
      for (let i = 0; i < candBranches.length; i++) {
        if (candBranches[i].active) rootRefCount[candBranches[i].rootId]++;
      }
      for (let i = 0; i < candRoots.length; i++) {
        if (rootRefCount[i] === 0) candRoots[i].active = false;
      }
    }
  }

  // ------------------------------------------------------------------ 4. Hard N-1 Trunk Redundancy Verification & Repair
  // Simulate dropping each active root one at a time and confirm every supported tip survives.
  const activeTips = [];
  for (let ti = 0; ti < tips.length; ti++) {
    const activeRoots = new Set();
    const bIds = tipToCandBranches[ti];
    for (let k = 0; k < bIds.length; k++) {
      const br = candBranches[bIds[k]];
      if (br.active && candRoots[br.rootId].active) activeRoots.add(br.rootId);
    }
    if (activeRoots.size >= (opts.redundancyRequired ? 2 : 1)) {
      activeTips.push(tips[ti]);
    } else if (activeRoots.size === 1 && opts.redundancyRequired) {
      // Repair: reactivate best pruned backup branch to a second distinct root if available
      const onlyRoot = activeRoots.values().next().value;
      let bestBackup = null;
      for (let k = 0; k < bIds.length; k++) {
        const br = candBranches[bIds[k]];
        if (br.rootId !== onlyRoot) {
          if (!bestBackup || br.removability > bestBackup.removability) bestBackup = br;
        }
      }
      if (bestBackup) {
        bestBackup.active = true;
        bestBackup.protectedN1 = true;
        candRoots[bestBackup.rootId].active = true;
        activeTips.push(tips[ti]);
      } else {
        // Cannot satisfy hard N-1 for this isolated tip; drop its sole branch to prevent SPOF
        for (let k = 0; k < bIds.length; k++) candBranches[bIds[k]].active = false;
      }
    }
  }

  // Explicit N-1 drop simulation across all surviving roots
  const survivingRootIndices = [];
  for (let i = 0; i < candRoots.length; i++) {
    if (candRoots[i].active) survivingRootIndices.push(i);
  }
  let n1SurvivedTips = 0;
  for (let ti = 0; ti < activeTips.length; ti++) {
    const tp = activeTips[ti];
    const bIds = tipToCandBranches[tp.id];
    const tipRoots = new Set();
    for (let k = 0; k < bIds.length; k++) {
      const br = candBranches[bIds[k]];
      if (br.active && candRoots[br.rootId].active) tipRoots.add(br.rootId);
    }
    let survivesAllDrops = tipRoots.size > 0;
    for (const droppedRoot of tipRoots) {
      if (tipRoots.size - 1 < 1) { survivesAllDrops = false; break; }
    }
    if (survivesAllDrops) n1SurvivedTips++;
  }
  const n1SurvivalPct = activeTips.length > 0
    ? Number(((100 * n1SurvivedTips) / activeTips.length).toFixed(1))
    : 100.0;

  if (opts.onProgress) opts.onProgress({ stage: "refine", pct: 75, detail: "Refining junctions, braces, and mesh" });

  // ------------------------------------------------------------------ 5. Remap Surviving Trunks, Enforce Fan-Out <= 4, Trim Dead-End Stubs, Build >= 45 deg Braces
  // First, enforce MAX_BRANCH_FANOUT (<= 4 distinct tips per trunk) on active candidate branches
  const activeTipMap = new Map();
  for (let i = 0; i < activeTips.length; i++) activeTipMap.set(activeTips[i].id, activeTips[i]);

  const rootActiveBranches = new Map();
  for (let i = 0; i < candBranches.length; i++) {
    const br = candBranches[i];
    if (!br.active || !candRoots[br.rootId]?.active || !activeTipMap.has(br.tipId)) continue;
    let list = rootActiveBranches.get(br.rootId);
    if (!list) { list = []; rootActiveBranches.set(br.rootId, list); }
    list.push(br);
  }

  // Split any overloaded root (> MAX_BRANCH_FANOUT branches) by spawning sibling vertical roots or reassigning
  const rootIdsSnapshot = Array.from(rootActiveBranches.keys());
  for (let ri = 0; ri < rootIdsSnapshot.length; ri++) {
    const rid = rootIdsSnapshot[ri];
    const list = rootActiveBranches.get(rid);
    if (!list || list.length <= MAX_BRANCH_FANOUT) continue;

    // Keep the 4 shortest / steepest branches on this root; offload the rest
    list.sort((a, b) => a.lengthMm - b.lengthMm);
    const keep = list.slice(0, MAX_BRANCH_FANOUT);
    const overflow = list.slice(MAX_BRANCH_FANOUT);
    rootActiveBranches.set(rid, keep);

    for (let oi = 0; oi < overflow.length; oi++) {
      const br = overflow[oi];
      const tp = activeTipMap.get(br.tipId);
      if (!tp) { br.active = false; continue; }

      // Collect roots currently serving this tip
      const usedRoots = new Set();
      for (const bid of tipToCandBranches[tp.id]) {
        const b2 = candBranches[bid];
        if (b2.active && b2.id !== br.id) usedRoots.add(b2.rootId);
      }

      // 1) Try moving to an existing active root with < MAX_BRANCH_FANOUT branches
      let moved = false;
      const existingCands = [];
      for (let r = 0; r < candRoots.length; r++) {
        const rt = candRoots[r];
        if (!rt.active || usedRoots.has(rt.id)) continue;
        const cnt = (rootActiveBranches.get(rt.id) || []).length;
        if (cnt >= MAX_BRANCH_FANOUT) continue;
        existingCands.push({ rt, d: Math.hypot(tp.neckX - rt.x, tp.neckY - rt.y) });
      }
      existingCands.sort((a, b) => a.d - b.d);

      for (let ec = 0; ec < existingCands.length && !moved; ec++) {
        const rt = existingCands[ec].rt;
        const att = findSteepAttachmentOnTrunk(rt, tp.neckX, tp.neckY, tp.neckZ, minAttachZ, TARGET_GEN_TAN);
        if (!att) continue;
        const chk = segmentClearanceCheck(grid, att.x, att.y, att.z, tp.neckX, tp.neckY, tp.neckZ, minClear, noTouchClear, br.diameterMm * 0.5, 0, 1.8);
        if (chk.ok) {
          br.rootId = rt.id;
          br.segs = [{ x0: att.x, y0: att.y, z0: att.z, x1: tp.neckX, y1: tp.neckY, z1: tp.neckZ }];
          br.lengthMm = Math.hypot(tp.neckX - att.x, tp.neckY - att.y, tp.neckZ - att.z);
          let arr = rootActiveBranches.get(rt.id);
          if (!arr) { arr = []; rootActiveBranches.set(rt.id, arr); }
          arr.push(br);
          moved = true;
        }
      }

      // 2) Otherwise spawn a clean local vertical sibling trunk inside tp's >= 47 deg cone
      if (!moved) {
        const coneR = Math.max(0.5, (tp.neckZ - minAttachZ - 0.5) / TARGET_GEN_TAN);
        const tryRadii = [0, Math.min(3.5, coneR * 0.45), Math.min(6.5, coneR * 0.8), Math.min(10.0, coneR * 0.95)];
        for (let trIdx = 0; trIdx < tryRadii.length && !moved; trIdx++) {
          const r = tryRadii[trIdx];
          const nAng = r < 0.5 ? 1 : 8;
          for (let ai = 0; ai < nAng && !moved; ai++) {
            const ang = (ai * 2 * Math.PI) / nAng + oi * 0.7;
            const rx = tp.neckX + r * Math.cos(ang);
            const ry = tp.neckY + r * Math.sin(ang);
            const localHubZ = Math.max(minAttachZ + 1.0, tp.neckZ - Math.max(1.2, r * TARGET_GEN_TAN));
            const newRt = tryAddRoot(rx, ry, localHubZ, 3.0);
            if (!newRt) continue;
            const att = findSteepAttachmentOnTrunk(newRt, tp.neckX, tp.neckY, tp.neckZ, minAttachZ, TARGET_GEN_TAN);
            if (!att) { newRt.active = false; continue; }
            const chk = segmentClearanceCheck(grid, att.x, att.y, att.z, tp.neckX, tp.neckY, tp.neckZ, minClear, noTouchClear, br.diameterMm * 0.5, 0, 1.8);
            if (chk.ok) {
              newRt.diameterMm = Math.max(opts.minTrunkDiameterMm, Math.min(opts.maxTrunkDiameterMm, candRoots[rid].diameterMm * 0.92));
              br.rootId = newRt.id;
              br.segs = [{ x0: att.x, y0: att.y, z0: att.z, x1: tp.neckX, y1: tp.neckY, z1: tp.neckZ }];
              br.lengthMm = Math.hypot(tp.neckX - att.x, tp.neckY - att.y, tp.neckZ - att.z);
              rootActiveBranches.set(newRt.id, [br]);
              moved = true;
            } else {
              newRt.active = false;
            }
          }
        }
      }

      if (!moved) {
        br.active = false;
      }
    }
  }

  // Mandatory Reachability, Trunk-Top Trimming & Dead-End Pruning Pass
  const rootMaxAttachZ = new Map();
  const rootBranchCount = new Map();
  for (let i = 0; i < candBranches.length; i++) {
    const br = candBranches[i];
    if (!br.active || !activeTipMap.has(br.tipId)) { br.active = false; continue; }
    // Verify every segment of branch is strictly >= 45 deg rising
    let segsOk = br.segs.length > 0;
    for (let s = 0; s < br.segs.length; s++) {
      const sg = br.segs[s];
      if (segmentElevationDeg(sg.x0, sg.y0, sg.z0, sg.x1, sg.y1, sg.z1, true) < 45.0) {
        segsOk = false; break;
      }
    }
    if (!segsOk || !candRoots[br.rootId]?.active) { br.active = false; continue; }
    rootBranchCount.set(br.rootId, (rootBranchCount.get(br.rootId) || 0) + 1);
    const zAtt = br.segs[0].z0;
    const prev = rootMaxAttachZ.get(br.rootId);
    if (prev === undefined || zAtt > prev) rootMaxAttachZ.set(br.rootId, zAtt);
  }

  const rootIdMap = new Map();
  const roots = [];
  const trunks = [];
  for (let i = 0; i < candRoots.length; i++) {
    const rt = candRoots[i];
    if (!rt.active || !(rootBranchCount.get(rt.id) > 0)) continue;
    const maxAttZ = rootMaxAttachZ.get(rt.id);
    if (maxAttZ !== undefined && maxAttZ < rt.hubZ - 0.1) {
      trimTrunkToZ(rt, Math.max(raftZTop + 0.8, maxAttZ));
    }
    const newId = trunks.length;
    rootIdMap.set(rt.id, newId);
    roots.push({ id: newId, x: rt.x, y: rt.y, z: rt.z, clusterId: 0 });
    trunks.push({
      id: newId,
      rootId: newId,
      rootX: rt.x, rootY: rt.y,
      hubX: rt.hubX, hubY: rt.hubY, hubZ: rt.hubZ,
      diameterMm: Number(rt.diameterMm.toFixed(3)),
      removability: Number(rt.removability.toFixed(3)),
      segments: rt.segments,
    });
  }

  const branches = [];
  const tipTrunkSets = new Map();
  let remWeightedSum = 0, remWeightTotal = 0;

  for (let i = 0; i < candBranches.length; i++) {
    const br = candBranches[i];
    if (!br.active || !rootIdMap.has(br.rootId)) continue;
    const newTid = rootIdMap.get(br.rootId);
    const r0 = br.diameterMm * 0.5;
    const r1 = opts.neckDiameterMm * 0.5;
    for (let s = 0; s < br.segs.length; s++) {
      const sg = br.segs[s];
      branches.push({
        id: branches.length,
        trunkId: newTid,
        tipId: br.tipId,
        x0: sg.x0, y0: sg.y0, z0: sg.z0,
        x1: sg.x1, y1: sg.y1, z1: sg.z1,
        r0: s === 0 ? r0 : r0 * 0.92,
        r1: s === br.segs.length - 1 ? r1 : r0 * 0.92,
      });
    }
    let set = tipTrunkSets.get(br.tipId);
    if (!set) { set = new Set(); tipTrunkSets.set(br.tipId, set); }
    set.add(newTid);
    remWeightedSum += br.removability * br.lengthMm;
    remWeightTotal += br.lengthMm;
  }

  for (let i = 0; i < trunks.length; i++) {
    const tr = trunks[i];
    const len = tr.segments.reduce((s, g) => s + (g.lengthMm || Math.hypot(g.x1 - g.x0, g.y1 - g.y0, g.z1 - g.z0)), 0);
    remWeightedSum += tr.removability * len;
    remWeightTotal += len;
  }

  const connectedTips = [];
  for (let i = 0; i < activeTips.length; i++) {
    const tp = activeTips[i];
    const set = tipTrunkSets.get(tp.id);
    if (!set || set.size === 0) continue;
    tp.trunkIds = Array.from(set);
    connectedTips.push(tp);
  }

  // Filter dimples to only connected tips
  const connectedTipSet = new Set(connectedTips.map(t => t.id));
  const activeDimples = dimples.filter(d => connectedTipSet.has(d.tipId));

  // Strictly printable (>= 45 deg) diagonal X-bracing between slender neighboring trunks (0 horizontal braces)
  const braceR = opts.braceDiameterMm * 0.5;
  const braces = buildDiagonalBraces({
    trunks,
    grid,
    raftZTop,
    minClearanceMm: minClear,
    noTouchClearanceMm: noTouchClear,
    braceDiameterMm: opts.braceDiameterMm,
    braceSpacingZMm: Math.max(16.0, opts.initTrunkDiameterMm * opts.slendernessBraceLimit * 0.95),
    braceMaxSpanMm: 26.0,
    maxNeighbors: 2,
    slendernessLimit: opts.slendernessBraceLimit,
    segmentClearanceCheck,
  });

  // Watertight notched blades along lowest rims, fed by redundant >= 45 deg tree trunks (no vertical fence)
  const blades = [];
  const bladeRuns = detectBladeRuns(grid, opts, pointMinDistToGrid);
  for (let ri = 0; ri < bladeRuns.length; ri++) {
    const bl = planNotchedBladeRun(bladeRuns[ri], opts, blades.length, raftZTop);
    if (bl) bl.geometricEdge = Boolean(bladeRuns[ri].geometricEdge);
    if (bl) blades.push(bl);
  }
  const bladeRootZ0 = opts.enableSplitRafts ? Math.max(0.55, opts.raftThicknessMm * 0.65) : 0.0;
  connectBladesWithTreeFeeds({
    blades,
    trunks,
    roots,
    branches,
    grid,
    opts,
    raftZTop,
    rootZ0: bladeRootZ0,
    minAttachZ: raftZTop + 1.0,
    clampToPlate,
    segmentClearanceCheck,
    clusterIdBase: clusters.length + 100,
  });
  dropUnlinkedGeometricBlades({ blades: blades, trunks, roots, branches });

  // Split / island chamfered rafts around active roots + blades
  const rafts = [];
  if (opts.enableSplitRafts && (roots.length > 0 || blades.length > 0)) {
    const anchors = [];
    for (let i = 0; i < roots.length; i++) anchors.push({ x: roots[i].x, y: roots[i].y });
    for (let i = 0; i < blades.length; i++) {
      const bl = blades[i];
      if (bl.feedMode === "raft") {
        for (let s = 0; s < bl.spineSamples.length; s++) {
          anchors.push({ x: bl.spineSamples[s].x, y: bl.spineSamples[s].y });
        }
      }
    }
    const islands = clusterRaftAnchors(anchors, opts.raftClusterRadiusMm, opts.raftMarginMm);

    for (let k = 0; k < islands.length; k++) {
      const isl = islands[k];
      const padPts = [];
      for (let i = 0; i < isl.pts.length; i++) {
        const p = isl.pts[i];
        for (let s = 0; s < 8; s++) {
          const ang = (s * Math.PI) / 4;
          const [cx, cy] = clampToPlate(p.x + opts.raftMarginMm * Math.cos(ang), p.y + opts.raftMarginMm * Math.sin(ang), pb, 0.25);
          padPts.push([cx, cy]);
        }
      }
      const hull = convexHull2D(padPts);
      let area = 0;
      for (let i = 0; i < hull.length; i++) {
        const j = (i + 1) % hull.length;
        area += hull[i][0] * hull[j][1] - hull[j][0] * hull[i][1];
      }
      rafts.push({
        id: rafts.length,
        hull,
        zBot: 0,
        zTop: opts.raftThicknessMm,
        chamferMm: opts.raftChamferMm,
        areaMm2: Number((Math.abs(area) * 0.5).toFixed(2)),
        anchorCount: isl.pts.length,
      });
    }
  }

  if (rafts.length > 1) rafts.splice(0, rafts.length, ...mergeCloseRafts(rafts, convexHull2D));

  // ------------------------------------------------------------------ 6. Watertight Tessellation & Volume Tally
  const mb = new WatertightMeshBuilder(Math.max(4096, trunks.length * 120 + branches.length * 60 + connectedTips.length * 60));
  const sides = opts.cylinderSides;

  for (let i = 0; i < rafts.length; i++) {
    const rf = rafts[i];
    mb.addChamferedRaft(rf.hull, rf.zBot, rf.zTop, rf.chamferMm);
  }

  let finalVolumeMm3 = 0;
  let finalStruts = 0;

  for (let i = 0; i < trunks.length; i++) {
    const tr = trunks[i];
    const rBase = tr.diameterMm * 0.54;
    const rTop = tr.diameterMm * 0.46;
    for (let s = 0; s < tr.segments.length; s++) {
      const sg = tr.segments[s];
      const r0 = s === 0 ? rBase : tr.diameterMm * 0.5;
      const r1 = s === tr.segments.length - 1 ? rTop : tr.diameterMm * 0.5;
      mb.addFrustum(sg.x0, sg.y0, sg.z0, sg.x1, sg.y1, sg.z1, r0, r1, sides);
      if (s > 0) mb.addJointSphere(sg.x0, sg.y0, sg.z0, r0 * 1.04);
      const sgLen = Number.isFinite(sg.lengthMm) ? sg.lengthMm : Math.hypot(sg.x1 - sg.x0, sg.y1 - sg.y0, sg.z1 - sg.z0);
      const v = frustumVolume(sgLen, r0 * 2, r1 * 2);
      if (Number.isFinite(v)) finalVolumeMm3 += v;
      finalStruts++;
    }
    mb.addJointSphere(tr.hubX, tr.hubY, tr.hubZ, rTop * 1.06);
  }

  for (let i = 0; i < branches.length; i++) {
    const br = branches[i];
    mb.addFrustum(br.x0, br.y0, br.z0, br.x1, br.y1, br.z1, br.r0, br.r1, sides);
    const len = Math.hypot(br.x1 - br.x0, br.y1 - br.y0, br.z1 - br.z0);
    const bv = frustumVolume(len, br.r0 * 2, br.r1 * 2);
    if (Number.isFinite(bv)) finalVolumeMm3 += bv;
    finalStruts++;
  }

  for (let i = 0; i < connectedTips.length; i++) {
    const tp = connectedTips[i];
    mb.addJointSphere(tp.neckX, tp.neckY, tp.neckZ, opts.neckDiameterMm * 0.52);
    if (tp.dimple && tp.dimpleNeckPt) {
      const rp = tp.dimplePlugRadiusMm || (tp.tipDiameterMm * 0.5);
      mb.addFrustum(
        tp.neckX, tp.neckY, tp.neckZ,
        tp.dimpleNeckPt[0], tp.dimpleNeckPt[1], tp.dimpleNeckPt[2],
        opts.neckDiameterMm * 0.5, Math.min(rp + 0.02, opts.neckDiameterMm * 0.5),
        Math.max(8, sides - 2)
      );
      mb.addJointSphere(tp.dimpleNeckPt[0], tp.dimpleNeckPt[1], tp.dimpleNeckPt[2], rp + 0.01);
      mb.addFrustum(
        tp.dimpleNeckPt[0], tp.dimpleNeckPt[1], tp.dimpleNeckPt[2],
        tp.contactX, tp.contactY, tp.contactZ,
        rp, rp,
        Math.max(8, sides - 2)
      );
    } else {
      mb.addFrustum(
        tp.neckX, tp.neckY, tp.neckZ,
        tp.contactX, tp.contactY, tp.contactZ,
        opts.neckDiameterMm * 0.5, tp.tipDiameterMm * 0.5,
        Math.max(8, sides - 2)
      );
      mb.addJointSphere(tp.contactX, tp.contactY, tp.contactZ, tp.tipDiameterMm * 0.5);
    }
  }

  for (let i = 0; i < blades.length; i++) {
    emitNotchedBladeMesh(mb, blades[i], grid, pointMinDistToGrid);
  }
  emitRelocatedStarterAttachments(mb, blades, [branches, braces, [], trunks], grid, pointMinDistToGrid);

  for (let i = 0; i < braces.length; i++) {
    const br = braces[i];
    mb.addFrustum(br.x0, br.y0, br.z0, br.x1, br.y1, br.z1, braceR, braceR, Math.max(8, sides - 2));
    const len = Math.hypot(br.x1 - br.x0, br.y1 - br.y0, br.z1 - br.z0);
    finalVolumeMm3 += frustumVolume(len, opts.braceDiameterMm, opts.braceDiameterMm);
  }

  const supportPositions = mb.toFloat32Array();
  const supportNormals = computeFlatNormals(supportPositions);

  // Build peelContacts array for direct Phase 2 runPeelSim evaluation
  const peelContacts = [];
  let worstTipMarginEst = 99.0;
  for (let i = 0; i < connectedTips.length; i++) {
    const tp = connectedTips[i];
    let minRootDist = 2.0;
    let avgTrunkD = opts.initTrunkDiameterMm;
    if (tp.trunkIds.length > 0) {
      let dSum = 0;
      for (let k = 0; k < tp.trunkIds.length; k++) {
        const tr = trunks[tp.trunkIds[k]];
        const d = Math.hypot(tp.x - tr.rootX, tp.y - tr.rootY);
        if (d < minRootDist) minRootDist = d;
        dSum += tr.diameterMm;
      }
      avgTrunkD = dSum / tp.trunkIds.length;
    }
    const tipArea = 0.25 * Math.PI * tp.tipDiameterMm * tp.tipDiameterMm;
    const tipStress = tp.demandN / Math.max(0.02, tipArea);
    const tipMargin = simParams.resin.tipTearStrengthMpa / Math.max(0.01, tipStress);
    if (tipMargin < worstTipMarginEst) worstTipMarginEst = tipMargin;

    peelContacts.push({
      longMm: tp.x,
      shortMm: tp.y,
      zMm: tp.z,
      kind: "tip",
      tipDiameterMm: tp.tipDiameterMm,
      neckDiameterMm: opts.neckDiameterMm,
      trunkDiameterMm: Number(avgTrunkD.toFixed(2)),
      heightMm: tp.z,
      lateralOffsetMm: Math.min(9.0, Math.max(1.2, minRootDist * 0.35)),
      trunkCount: tp.trunkIds.length,
      braceSpacingMm: braces.length > 0 ? 11.0 : 0,
    });
  }
  const bContacts = bladePeelContacts(blades, opts);
  for (let i = 0; i < bContacts.length; i++) peelContacts.push(bContacts[i]);

  const volumeReductionPct = initialVolumeMm3 > 1e-3
    ? Number(((100.0 * (initialVolumeMm3 - finalVolumeMm3)) / initialVolumeMm3).toFixed(1))
    : 0.0;
  const removabilityScore = remWeightTotal > 1e-3
    ? Number((remWeightedSum / remWeightTotal).toFixed(3))
    : 0.75;

  const bladeAudit = auditNotchedBlades(blades, opts);
  const dimpleAudit = auditSubflushDimples(activeDimples, connectedTips, faceTags);

  const printability = analyzeSupportPrintability({
    trunks,
    branches,
    braces,
    tips: connectedTips,
    roots,
    blades,
    bladeAudit,
    dimpleAudit,
  });

  const result = {
    positions: supportPositions,
    printability,
    bladeAudit,
    dimpleAudit,
    normals: supportNormals,
    triCount: mb.triCount,
    roots,
    trunks,
    branches,
    tips: connectedTips,
    blades,
    braces,
    windowTies: [],
    rafts,
    dimples: activeDimples,
    skippedDimples,
    peelContacts,
    options: opts,
    calibration: cal,
  };

  if (opts.onProgress) opts.onProgress({ stage: "gate", pct: 90, detail: "Running clearance gate" });
  const gate = runClearanceGate(
    { positions, tags: faceTags },
    result,
    {
      minClearanceMm: opts.minClearanceMm,
      noTouchClearanceMm: Math.min(0.85, opts.noTouchClearanceMm),
      plateBounds: pb,
    }
  );

  const runtimeMs = Number((now() - t0).toFixed(1));
  result.gate = gate;
  result.stats = {
    triCount: mb.triCount,
    rootCount: roots.length,
    trunkCount: trunks.length,
    branchCount: branches.length,
    tipCount: connectedTips.length,
    redundantTipCount: connectedTips.filter(t => t.trunkIds.length >= 2).length,
    bladeCount: blades.length,
    bladeToothCount: bladeAudit.totalTeeth,
    dimpleSkippedCount: skippedDimples.length,
    braceCount: braces.length,
    raftCount: rafts.length,
    dimpleCount: activeDimples.length,
    minBraceAngleDeg: printability.minBraceAngleDeg,
    horizontalBraceCount: printability.horizontalBraceCount,
    minBranchAngleDeg: printability.minBranchAngleDeg,
    shallowBranchCount: printability.shallowBranchCount,
    orphanStrutCount: printability.orphanStrutCount,
    maxBranchFanout: printability.maxBranchFanout,
    printable: printability.printable,
    runtimeMs,
  };
  result.optimization = {
    initialStruts,
    finalStruts,
    initialVolumeMm3: Number(initialVolumeMm3.toFixed(1)),
    finalVolumeMm3: Number(finalVolumeMm3.toFixed(1)),
    volumeReductionPct,
    iterations: opts.maxIterations,
    n1SurvivalPct,
    removabilityScore,
    worstPeelMargin: Number(worstTipMarginEst.toFixed(3)),
    runtimeMs,
  };

  if (opts.onProgress) opts.onProgress({ stage: "done", pct: 100, detail: "Topology optimization complete" });
  return result;
}


// Merge rafts whose hulls overlap or nearly touch (< 1.5 mm apart). Separate raft outlines that sit
// this close leave bottom chamfer vertices of one raft just outside the other, which breaks the
// outward-flare check and prints as slivers between rafts.
function mergeCloseRafts(rafts, hullFn, gapMm = 1.5) {
  if (!rafts || rafts.length < 2) return rafts;
  const inside = (poly, x, y) => {
    let c = false;
    for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
      const xi = poly[i][0], yi = poly[i][1], xj = poly[j][0], yj = poly[j][1];
      if ((yi > y) !== (yj > y) && x < ((xj - xi) * (y - yi)) / (yj - yi) + xi) c = !c;
    }
    return c;
  };
  const dseg = (px, py, a, b) => {
    const dx = b[0] - a[0], dy = b[1] - a[1];
    const t = Math.max(0, Math.min(1, ((px - a[0]) * dx + (py - a[1]) * dy) / (dx * dx + dy * dy || 1)));
    return Math.hypot(px - a[0] - t * dx, py - a[1] - t * dy);
  };
  const cross = (a, b, c, d) => {
    const o = (p, q, r) => Math.sign((q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]));
    return o(a, b, c) !== o(a, b, d) && o(c, d, a) !== o(c, d, b);
  };
  const close = (A, B) => {
    if (A.some((p) => inside(B, p[0], p[1])) || B.some((p) => inside(A, p[0], p[1]))) return true;
    for (let i = 0; i < A.length; i++) {
      const a0 = A[i], a1 = A[(i + 1) % A.length];
      for (let j = 0; j < B.length; j++) {
        const b0 = B[j], b1 = B[(j + 1) % B.length];
        if (cross(a0, a1, b0, b1)) return true;
        if (Math.min(dseg(a0[0], a0[1], b0, b1), dseg(a1[0], a1[1], b0, b1), dseg(b0[0], b0[1], a0, a1), dseg(b1[0], b1[1], a0, a1)) < gapMm) return true;
      }
    }
    return false;
  };
  let list = rafts.map((r) => ({ ...r, hull: r.hull.map((p) => [p[0], p[1]]) }));
  let merged = true;
  while (merged) {
    merged = false;
    outer:
    for (let i = 0; i < list.length; i++) {
      for (let j = i + 1; j < list.length; j++) {
        if (!close(list[i].hull, list[j].hull)) continue;
        const hull = hullFn(list[i].hull.concat(list[j].hull));
        let area = 0;
        for (let k = 0; k < hull.length; k++) {
          const q = hull[(k + 1) % hull.length];
          area += hull[k][0] * q[1] - q[0] * hull[k][1];
        }
        list[i] = { ...list[i], hull, areaMm2: Number((Math.abs(area) * 0.5).toFixed(2)), anchorCount: (list[i].anchorCount || 0) + (list[j].anchorCount || 0) };
        list.splice(j, 1);
        merged = true;
        break outer;
      }
    }
  }
  list.forEach((r, i) => { r.id = i; });
  return list;
}
