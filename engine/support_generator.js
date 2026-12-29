import { sliceMesh } from "../slicer.js";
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
import {
  DEFAULT_BLADE_OPTIONS,
  detectBladeRuns,
  planNotchedBladeRun,
  emitNotchedBladeMesh,
  emitRelocatedStarterAttachments,
  planBladeUndersideButtresses,
  connectBladesWithTreeFeeds,
  dropUnlinkedGeometricBlades,
  bladePeelContacts,
  auditNotchedBlades,
} from "./notched_blade.js";
import {
  detectSliceTips,
  buildWeldedVertexGraph,
  connectedBelowZ,
} from "./slice_tips.js";
import {
  DEFAULT_BAY_OPTIONS,
  createGlobalLattice,
  gradeAndAlignTips,
  partitionTipsIntoBays,
  buildBayPillarGrid,
  buildBayHalfPitchSubGrid,
  clampToBayInner,
  segmentsCross2D,
  auditBayRouting,
  auditLatticeRegularity,
  computePillarDiameterMm,
} from "./pillar_bays.js";
import {
  DEFAULT_DIMPLE_OPTIONS,
  planSubflushDimples,
  reconcileDimpleCarving,
  carveSubflushDimples,
  auditSubflushDimples,
} from "./subflush_dimple.js";
import {
  normalizeSupportStyle,
  getStylePresetOverrides,
  resolveSupportStyle,
} from "./support_style.js";
import {
  CONTOURED_RAFT_DEFAULTS,
  buildContouredRafts,
} from "./contoured_raft.js";
import {
  refineSupportStiffness,
} from "./stiffness_refiner.js";
import {
  buildFlowRoutes,
  buildCrotchFillets,
  splicePillarRoutes,
  buildSharedNecks,
  applyEllipticalArmSections,
  analyzeRouteSections,
} from "./support_flow.js";

// support_generator.js - Phase 3a Parametric Special Support Library
// Zero-dependency typed-array ES module runnable in Browser Web Workers and Node.
// Coordinates: printer frame (+X right / long axis, +Y back / short axis, Z up, Z = 0 build plate).

export const CLASS_SUPPORT_OK = 0;
export const CLASS_NO_TOUCH = 1;
export const CLASS_AESTHETIC = 2;
export const CLASS_DIMPLE_ALLOWED = 3;
export const CLASS_CRITICAL_EDGE = 4;

export const DEFAULT_SUPPORT_OPTIONS = Object.freeze({
  plateBounds: Object.freeze({ minX: 0, maxX: 233, minY: 0, maxY: 142 }),
  supportStyle: "bay_lattice",
  overhangAngleDeg: 45,
  enableSliceTips: true,
  ...DEFAULT_BAY_OPTIONS,
  // Tip and strut diameters (mm)
  tipDiameterMm: 0.45,
  aestheticTipDiameterMm: 0.30,
  criticalTipDiameterMm: 0.48,
  dimpleTipDiameterMm: 0.42,
  neckDiameterMm: 0.78,
  branchDiameterMm: 0.96,
  trunkDiameterMm: 1.40,
  braceDiameterMm: 0.70,
  maxBranchSpanMm: 10.0,
  maxBranchLateralMm: 6.8,
  // Contact spacing per surface class (mm)
  tipSpacingMm: 5.5,
  aestheticSpacingMm: 8.5,
  criticalSpacingMm: 3.2,
  matingSpacingMm: 6.5,
  islandMinSpacingMm: 1.25,
  sliceIslandSpacingMm: 2.4,
  maxTips: 240,
  // Multi-trunk redundancy and clearance
  enableRedundantTrees: true,
  minTrunksPerCluster: 2,
  rootSeparationMm: 12.0,
  clusterRadiusMm: 18.0,
  minClearanceMm: 0.55,
  noTouchClearanceMm: 1.50,
  // Notched blade supports for stiff geometric lower edges/rims
  ...DEFAULT_BLADE_OPTIONS,
  bladeSegmentMm: 2.4,
  bladeGapMm: 1.6,
  // Subflush recessed dimples on tagged Mating / Dimple faces
  ...DEFAULT_DIMPLE_OPTIONS,
  dimpleRadiusMm: 0.35,
  // Cross-bracing and sacrificial window ties
  enableCrossBracing: true,
  braceSpacingZMm: 12.0,
  braceMaxSpanMm: 26.0,
  // Near-horizontal sacrificial window ties are not printable (< 45 deg), so off by default
  enableWindowTies: false,
  windowTieDiameterMm: 0.90,
  windowMinGapMm: 8.0,
  windowMaxGapMm: 32.0,
  // Split / island rafts with chamfered pry tabs
  enableSplitRafts: true,
  raftThicknessMm: 0.8,
  raftMarginMm: 3.0,
  raftChamferMm: 0.8,
  raftClusterRadiusMm: 18.0,
  // Contoured raft: disk seats around roots/blade feet joined by slim MST tie strips (Increment 3)
  contouredRaft: true,
  ...CONTOURED_RAFT_DEFAULTS,
  // Primitive tessellation
  cylinderSides: 10,
});

const DEG = Math.PI / 180;
const now = () => (typeof performance !== "undefined" ? performance.now() : Date.now());

// ------------------------------------------------------------------ Mesh Builder (Watertight Outward Solids)
class MeshBuilder {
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

  // Watertight tapered cylinder (frustum) from p0 to p1 with radii r0, r1.
  addFrustum(x0, y0, z0, x1, y1, z1, r0, r1, sides = 10) {
    const dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
    const len = Math.hypot(dx, dy, dz);
    if (len < 1e-4 || (r0 <= 1e-5 && r1 <= 1e-5)) return;
    const wx = dx / len, wy = dy / len, wz = dz / len;
    // Orthonormal basis (u, v, w) with u x v = w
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
      const ang = (i * 2 * Math.PI) / sides;
      const c = Math.cos(ang), s = Math.sin(ang);
      const rx = c * ux + s * vx;
      const ry = c * uy + s * vy;
      const rz = c * uz + s * vz;
      aX[i] = x0 + rr0 * rx; aY[i] = y0 + rr0 * ry; aZ[i] = Math.max(0, z0 + rr0 * rz);
      bX[i] = x1 + rr1 * rx; bY[i] = y1 + rr1 * ry; bZ[i] = z1 + rr1 * rz;
    }

    for (let i = 0; i < sides; i++) {
      const j = (i + 1) % sides;
      // Side quad (outward radial)
      this.addTri(aX[i], aY[i], aZ[i], aX[j], aY[j], aZ[j], bX[j], bY[j], bZ[j]);
      this.addTri(aX[i], aY[i], aZ[i], bX[j], bY[j], bZ[j], bX[i], bY[i], bZ[i]);
      // Bottom cap (outward -w)
      this.addTri(x0, y0, z0, aX[j], aY[j], aZ[j], aX[i], aY[i], aZ[i]);
      // Top cap (outward +w)
      this.addTri(x1, y1, z1, bX[i], bY[i], bZ[i], bX[j], bY[j], bZ[j]);
    }
  }

  // Single continuous watertight tube along a polyline with per-station radii (parallel-transport frames,
  // averaged vertex tangents). Side quads only between stations, one bottom cap at pts[0], one top cap
  // at pts[n-1]: no internal caps and no joint beads at intermediate stations.
  addSweptTube(pts, radii, sides = 12) {
    const P = [], R = [];
    for (let i = 0; i < pts.length; i++) {
      const p = pts[i];
      if (P.length && Math.hypot(p[0] - P[P.length - 1][0], p[1] - P[P.length - 1][1], p[2] - P[P.length - 1][2]) < 1e-5) {
        R[R.length - 1] = radii[i];
        continue;
      }
      P.push([p[0], p[1], p[2]]);
      R.push(radii[i]);
    }
    const n = P.length;
    if (n < 2) return;
    if (n === 2) {
      this.addFrustum(P[0][0], P[0][1], P[0][2], P[1][0], P[1][1], P[1][2], R[0], R[1], sides);
      return;
    }
    const unit = (x, y, z) => { const l = Math.hypot(x, y, z) || 1; return [x / l, y / l, z / l]; };
    const seg = [];
    for (let i = 0; i < n - 1; i++) seg.push(unit(P[i + 1][0] - P[i][0], P[i + 1][1] - P[i][1], P[i + 1][2] - P[i][2]));
    const T = new Array(n);
    T[0] = seg[0];
    T[n - 1] = seg[n - 2];
    for (let i = 1; i < n - 1; i++) {
      const a = seg[i - 1], b = seg[i];
      const sx = a[0] + b[0], sy = a[1] + b[1], sz = a[2] + b[2];
      T[i] = Math.hypot(sx, sy, sz) < 1e-6 ? b : unit(sx, sy, sz);
    }
    const U = new Array(n), V = new Array(n);
    {
      const [wx, wy, wz] = T[0];
      let ux, uy, uz;
      if (Math.abs(wz) < 0.9) {
        const inv = 1 / Math.hypot(-wy, wx);
        ux = -wy * inv; uy = wx * inv; uz = 0;
      } else {
        const inv = 1 / Math.hypot(wz, -wy);
        ux = 0; uy = wz * inv; uz = -wy * inv;
      }
      U[0] = [ux, uy, uz];
      V[0] = [wy * uz - wz * uy, wz * ux - wx * uz, wx * uy - wy * ux];
    }
    for (let i = 1; i < n; i++) {
      const a = T[i - 1], b = T[i], u = U[i - 1];
      // Minimal rotation taking a to b (Rodrigues), applied to the previous u.
      const kx = a[1] * b[2] - a[2] * b[1], ky = a[2] * b[0] - a[0] * b[2], kz = a[0] * b[1] - a[1] * b[2];
      const sn = Math.hypot(kx, ky, kz);
      const cs = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
      let rx = u[0], ry = u[1], rz = u[2];
      if (sn > 1e-12) {
        const ax = kx / sn, ay = ky / sn, az = kz / sn;
        const c = cs, s = sn;
        const cx = ay * u[2] - az * u[1], cy = az * u[0] - ax * u[2], cz = ax * u[1] - ay * u[0];
        const d = (ax * u[0] + ay * u[1] + az * u[2]) * (1 - c);
        rx = u[0] * c + cx * s + ax * d;
        ry = u[1] * c + cy * s + ay * d;
        rz = u[2] * c + cz * s + az * d;
      } else if (cs < 0) {
        rx = -u[0]; ry = -u[1]; rz = -u[2];
      }
      // Re-orthogonalize against t_i.
      const d2 = rx * b[0] + ry * b[1] + rz * b[2];
      rx -= d2 * b[0]; ry -= d2 * b[1]; rz -= d2 * b[2];
      let l = Math.hypot(rx, ry, rz);
      if (l < 1e-8) {
        if (Math.abs(b[2]) < 0.9) { rx = -b[1]; ry = b[0]; rz = 0; } else { rx = 0; ry = b[2]; rz = -b[1]; }
        l = Math.hypot(rx, ry, rz);
      }
      U[i] = [rx / l, ry / l, rz / l];
      const uu = U[i];
      V[i] = [b[1] * uu[2] - b[2] * uu[1], b[2] * uu[0] - b[0] * uu[2], b[0] * uu[1] - b[1] * uu[0]];
    }
    const RX = [], RY = [], RZ = [];
    for (let i = 0; i < n; i++) {
      const rr = Math.max(1e-4, R[i]);
      const u = U[i], v = V[i], p = P[i];
      const xs = new Float64Array(sides), ys = new Float64Array(sides), zs = new Float64Array(sides);
      for (let k = 0; k < sides; k++) {
        const ang = (k * 2 * Math.PI) / sides;
        const c = Math.cos(ang), s = Math.sin(ang);
        xs[k] = p[0] + rr * (c * u[0] + s * v[0]);
        ys[k] = p[1] + rr * (c * u[1] + s * v[1]);
        zs[k] = Math.max(0, p[2] + rr * (c * u[2] + s * v[2]));
      }
      RX.push(xs); RY.push(ys); RZ.push(zs);
    }
    this._ensure((n - 1) * sides * 2 + sides * 2);
    for (let i = 0; i < n - 1; i++) {
      for (let k = 0; k < sides; k++) {
        const j = (k + 1) % sides;
        this.addTri(RX[i][k], RY[i][k], RZ[i][k], RX[i][j], RY[i][j], RZ[i][j], RX[i + 1][j], RY[i + 1][j], RZ[i + 1][j]);
        this.addTri(RX[i][k], RY[i][k], RZ[i][k], RX[i + 1][j], RY[i + 1][j], RZ[i + 1][j], RX[i + 1][k], RY[i + 1][k], RZ[i + 1][k]);
      }
    }
    const b0 = P[0], b1 = P[n - 1], e = n - 1;
    for (let k = 0; k < sides; k++) {
      const j = (k + 1) % sides;
      // Bottom cap (outward -t0)
      this.addTri(b0[0], b0[1], b0[2], RX[0][j], RY[0][j], RZ[0][j], RX[0][k], RY[0][k], RZ[0][k]);
      // Top cap (outward +t_{n-1})
      this.addTri(b1[0], b1[1], b1[2], RX[e][k], RY[e][k], RZ[e][k], RX[e][j], RY[e][j], RZ[e][j]);
    }
  }

  // Elliptical-section sweep for flow routes: same parallel-transport frames, ring count and caps
  // as addSweptTube, but each ring point is placed on the equal-area ellipse with semi-axis
  // r*sqrt(alpha) along the vertical-plane normal and r/sqrt(alpha) along the lateral axis
  // (t x z). Stations with alpha = 1 reproduce addSweptTube exactly (same vertices).
  addSweptEllipse(pts, radii, aspects, sides = 16) {
    if (!aspects || aspects.every((a) => !(a > 1.0001))) return this.addSweptTube(pts, radii, sides);
    const P = [], R = [], AL = [];
    for (let i = 0; i < pts.length; i++) {
      const p = pts[i];
      if (P.length && Math.hypot(p[0] - P[P.length - 1][0], p[1] - P[P.length - 1][1], p[2] - P[P.length - 1][2]) < 1e-5) {
        R[R.length - 1] = radii[i];
        AL[AL.length - 1] = aspects[i];
        continue;
      }
      P.push([p[0], p[1], p[2]]);
      R.push(radii[i]);
      AL.push(aspects[i] > 1 ? aspects[i] : 1);
    }
    const n = P.length;
    if (n < 3) return this.addSweptTube(pts, radii, sides);
    const unit = (x, y, z) => { const l = Math.hypot(x, y, z) || 1; return [x / l, y / l, z / l]; };
    const seg = [];
    for (let i = 0; i < n - 1; i++) seg.push(unit(P[i + 1][0] - P[i][0], P[i + 1][1] - P[i][1], P[i + 1][2] - P[i][2]));
    const T = new Array(n);
    T[0] = seg[0];
    T[n - 1] = seg[n - 2];
    for (let i = 1; i < n - 1; i++) {
      const a = seg[i - 1], b = seg[i];
      const sx = a[0] + b[0], sy = a[1] + b[1], sz = a[2] + b[2];
      T[i] = Math.hypot(sx, sy, sz) < 1e-6 ? b : unit(sx, sy, sz);
    }
    const U = new Array(n), V = new Array(n);
    {
      const [wx, wy, wz] = T[0];
      let ux, uy, uz;
      if (Math.abs(wz) < 0.9) {
        const inv = 1 / Math.hypot(-wy, wx);
        ux = -wy * inv; uy = wx * inv; uz = 0;
      } else {
        const inv = 1 / Math.hypot(wz, -wy);
        ux = 0; uy = wz * inv; uz = -wy * inv;
      }
      U[0] = [ux, uy, uz];
      V[0] = [wy * uz - wz * uy, wz * ux - wx * uz, wx * uy - wy * ux];
    }
    for (let i = 1; i < n; i++) {
      const a = T[i - 1], b = T[i], u = U[i - 1];
      const kx = a[1] * b[2] - a[2] * b[1], ky = a[2] * b[0] - a[0] * b[2], kz = a[0] * b[1] - a[1] * b[2];
      const sn = Math.hypot(kx, ky, kz);
      const cs = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
      let rx = u[0], ry = u[1], rz = u[2];
      if (sn > 1e-12) {
        const ax = kx / sn, ay = ky / sn, az = kz / sn;
        const c = cs, s = sn;
        const cx = ay * u[2] - az * u[1], cy = az * u[0] - ax * u[2], cz = ax * u[1] - ay * u[0];
        const d = (ax * u[0] + ay * u[1] + az * u[2]) * (1 - c);
        rx = u[0] * c + cx * s + ax * d;
        ry = u[1] * c + cy * s + ay * d;
        rz = u[2] * c + cz * s + az * d;
      } else if (cs < 0) {
        rx = -u[0]; ry = -u[1]; rz = -u[2];
      }
      const d2 = rx * b[0] + ry * b[1] + rz * b[2];
      rx -= d2 * b[0]; ry -= d2 * b[1]; rz -= d2 * b[2];
      let l = Math.hypot(rx, ry, rz);
      if (l < 1e-8) {
        if (Math.abs(b[2]) < 0.9) { rx = -b[1]; ry = b[0]; rz = 0; } else { rx = 0; ry = b[2]; rz = -b[1]; }
        l = Math.hypot(rx, ry, rz);
      }
      U[i] = [rx / l, ry / l, rz / l];
      const uu = U[i];
      V[i] = [b[1] * uu[2] - b[2] * uu[1], b[2] * uu[0] - b[0] * uu[2], b[0] * uu[1] - b[1] * uu[0]];
    }
    const RX = [], RY = [], RZ = [];
    for (let i = 0; i < n; i++) {
      const rr = Math.max(1e-4, R[i]);
      const al = AL[i];
      const u = U[i], v = V[i], p = P[i], t = T[i];
      const xs = new Float64Array(sides), ys = new Float64Array(sides), zs = new Float64Array(sides);
      // lateral axis l = t x z (horizontal), vertical-plane normal m = l x t
      let lx = -t[1], ly = t[0], lz = 0;
      const hl = Math.hypot(lx, ly);
      const elliptical = al > 1.0001 && hl > 1e-6;
      if (elliptical) { lx /= hl; ly /= hl; }
      const mx = ly * t[2] - lz * t[1], my = lz * t[0] - lx * t[2], mz = lx * t[1] - ly * t[0];
      const sa = Math.sqrt(al), sb = 1 / sa;
      for (let k = 0; k < sides; k++) {
        const ang = (k * 2 * Math.PI) / sides;
        const c = Math.cos(ang), s = Math.sin(ang);
        let dx = c * u[0] + s * v[0];
        let dy = c * u[1] + s * v[1];
        let dz = c * u[2] + s * v[2];
        if (elliptical) {
          const dl = dx * lx + dy * ly + dz * lz;
          const dm = dx * mx + dy * my + dz * mz;
          dx = sb * dl * lx + sa * dm * mx;
          dy = sb * dl * ly + sa * dm * my;
          dz = sb * dl * lz + sa * dm * mz;
        }
        xs[k] = p[0] + rr * dx;
        ys[k] = p[1] + rr * dy;
        zs[k] = Math.max(0, p[2] + rr * dz);
      }
      RX.push(xs); RY.push(ys); RZ.push(zs);
    }
    this._ensure((n - 1) * sides * 2 + sides * 2);
    for (let i = 0; i < n - 1; i++) {
      for (let k = 0; k < sides; k++) {
        const j = (k + 1) % sides;
        this.addTri(RX[i][k], RY[i][k], RZ[i][k], RX[i][j], RY[i][j], RZ[i][j], RX[i + 1][j], RY[i + 1][j], RZ[i + 1][j]);
        this.addTri(RX[i][k], RY[i][k], RZ[i][k], RX[i + 1][j], RY[i + 1][j], RZ[i + 1][j], RX[i + 1][k], RY[i + 1][k], RZ[i + 1][k]);
      }
    }
    const b0 = P[0], b1 = P[n - 1], e = n - 1;
    for (let k = 0; k < sides; k++) {
      const j = (k + 1) % sides;
      this.addTri(b0[0], b0[1], b0[2], RX[0][j], RY[0][j], RZ[0][j], RX[0][k], RY[0][k], RZ[0][k]);
      this.addTri(b1[0], b1[1], b1[2], RX[e][k], RY[e][k], RZ[e][k], RX[e][j], RY[e][j], RZ[e][j]);
    }
  }

  // Watertight icosahedron joint sphere (20 outward triangles, zero polar degeneracy).
  addJointSphere(cx, cy, cz, r) {
    if (r <= 1e-4) return;
    this._ensure(20);
    for (let f = 0; f < 20; f++) {
      const i0 = ICO_FACES[f * 3] * 3;
      const i1 = ICO_FACES[f * 3 + 1] * 3;
      const i2 = ICO_FACES[f * 3 + 2] * 3;
      this.addTri(
        cx + r * ICO_VERTS[i0], cy + r * ICO_VERTS[i0 + 1], cz + r * ICO_VERTS[i0 + 2],
        cx + r * ICO_VERTS[i1], cy + r * ICO_VERTS[i1 + 1], cz + r * ICO_VERTS[i1 + 2],
        cx + r * ICO_VERTS[i2], cy + r * ICO_VERTS[i2 + 1], cz + r * ICO_VERTS[i2 + 2]
      );
    }
  }

  // Watertight dashed blade segment prism (slightly wider base tapering to top crest).
  addBladePrism(x0, y0, zTop0, x1, y1, zTop1, zBot, halfWBot, halfWTop) {
    const dx = x1 - x0, dy = y1 - y0;
    const len = Math.hypot(dx, dy);
    if (len < 1e-3) return;
    const nx = -dy / len, ny = dx / len;
    const zt0 = Math.max(zBot + 0.2, zTop0);
    const zt1 = Math.max(zBot + 0.2, zTop1);

    // CCW bottom ring in XY
    const bx0 = x0 - nx * halfWBot, by0 = y0 - ny * halfWBot;
    const bx1 = x1 - nx * halfWBot, by1 = y1 - ny * halfWBot;
    const bx2 = x1 + nx * halfWBot, by2 = y1 + ny * halfWBot;
    const bx3 = x0 + nx * halfWBot, by3 = y0 + ny * halfWBot;
    // CCW top ring in XY
    const tx0 = x0 - nx * halfWTop, ty0 = y0 - ny * halfWTop;
    const tx1 = x1 - nx * halfWTop, ty1 = y1 - ny * halfWTop;
    const tx2 = x1 + nx * halfWTop, ty2 = y1 + ny * halfWTop;
    const tx3 = x0 + nx * halfWTop, ty3 = y0 + ny * halfWTop;

    this._ensure(12);
    // Bottom cap (-Z)
    this.addTri(bx0, by0, zBot, bx2, by2, zBot, bx1, by1, zBot);
    this.addTri(bx0, by0, zBot, bx3, by3, zBot, bx2, by2, zBot);
    // Top cap (+Z)
    this.addTri(tx0, ty0, zt0, tx1, ty1, zt1, tx2, ty2, zt1);
    this.addTri(tx0, ty0, zt0, tx2, ty2, zt1, tx3, ty3, zt0);
    // 4 sides
    const bX = [bx0, bx1, bx2, bx3], bY = [by0, by1, by2, by3];
    const tX = [tx0, tx1, tx2, tx3], tY = [ty0, ty1, ty2, ty3], tZ = [zt0, zt1, zt1, zt0];
    for (let i = 0; i < 4; i++) {
      const j = (i + 1) % 4;
      this.addTri(bX[i], bY[i], zBot, bX[j], bY[j], zBot, tX[j], tY[j], tZ[j]);
      this.addTri(bX[i], bY[i], zBot, tX[j], tY[j], tZ[j], tX[i], tY[i], tZ[i]);
    }
  }

  // Watertight split island raft with 45-degree undercut chamfered pry edge.
  // Scraper lip: the footprint hull sits on the plate at zBot, and the sides flare OUTWARD at 45 degrees
  // toward zTop, so a scraper can wedge under the overhanging top lip. Trunks stand on the top face.
  addChamferedRaft(hullCCW, zBot, zTop, chamferMm, plateBounds = null) {
    const k = hullCCW.length;
    if (k < 3) return;
    const pad = 0.2;
    const clampXY = plateBounds
      ? (p) => [
          Math.max(plateBounds.minX + pad, Math.min(plateBounds.maxX - pad, p[0])),
          Math.max(plateBounds.minY + pad, Math.min(plateBounds.maxY - pad, p[1])),
        ]
      : (p) => [p[0], p[1]];
    const base = hullCCW.map(clampXY);
    let cx = 0, cy = 0;
    for (let i = 0; i < k; i++) { cx += base[i][0]; cy += base[i][1]; }
    cx /= k; cy /= k;
    const flare = Math.max(0, Math.min(chamferMm, zTop - zBot));
    const top = offsetHullOutward(base, cx, cy, flare).map(clampXY);
    this._ensure(k * 4);
    for (let i = 0; i < k; i++) {
      const j = (i + 1) % k;
      // Bottom cap (-Z)
      this.addTri(cx, cy, zBot, base[j][0], base[j][1], zBot, base[i][0], base[i][1], zBot);
      // 45-degree outward flare from the plate up to the top lip
      this.addTri(base[i][0], base[i][1], zBot, base[j][0], base[j][1], zBot, top[j][0], top[j][1], zTop);
      this.addTri(base[i][0], base[i][1], zBot, top[j][0], top[j][1], zTop, top[i][0], top[i][1], zTop);
      // Top cap (+Z)
      this.addTri(cx, cy, zTop, top[i][0], top[i][1], zTop, top[j][0], top[j][1], zTop);
    }
  }

  toFloat32Array() {
    const out = this.data.slice(0, this.triCount * 9);
    for (let i = 2; i < out.length; i += 3) {
      if (out[i] < 0) out[i] = 0;
    }
    return out;
  }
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

// Precomputed unit icosahedron (12 vertices, 20 outward CCW faces)
const PHI = (1 + Math.sqrt(5)) / 2;
const ICO_LEN = Math.hypot(1, PHI);
const ICO_A = 1 / ICO_LEN, ICO_B = PHI / ICO_LEN;
const ICO_VERTS = new Float32Array([
  -ICO_A,  ICO_B, 0,   ICO_A,  ICO_B, 0,  -ICO_A, -ICO_B, 0,   ICO_A, -ICO_B, 0,
   0, -ICO_A,  ICO_B,  0,  ICO_A,  ICO_B,  0, -ICO_A, -ICO_B,  0,  ICO_A, -ICO_B,
   ICO_B, 0, -ICO_A,   ICO_B, 0,  ICO_A,  -ICO_B, 0, -ICO_A,  -ICO_B, 0,  ICO_A,
]);
const ICO_FACES = new Uint8Array([
  0,11,5,  0,5,1,  0,1,7,  0,7,10,  0,10,11,
  1,5,9,   5,11,4, 11,10,2, 10,7,6, 7,1,8,
  3,9,4,   3,4,2,  3,2,6,  3,6,8,   3,8,9,
  4,9,5,   2,4,11, 6,2,10, 8,6,7,   9,8,1,
]);

// ------------------------------------------------------------------ Spatial Hash Grid (Two-Level AABB CSR)
// Triangles are binned into every cell overlapped by their AABB so large flat CAD faces
// are never missed by small-radius queries. Triangles whose AABB spans many fine cells go
// into a coarser 5x grid (and any extraordinarily huge triangles into a tiny fallback list).
export function buildPartSpatialGrid(positions, tags, cellSizeMm = 3.0) {
  const nTris = Math.floor(positions.length / 9);
  let minX = Infinity, maxX = -Infinity;
  let minY = Infinity, maxY = -Infinity;
  let minZ = Infinity, maxZ = -Infinity;

  for (let i = 0; i < positions.length; i += 3) {
    const x = positions[i], y = positions[i + 1], z = positions[i + 2];
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
    if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
  }
  if (!Number.isFinite(minX)) { minX = maxX = minY = maxY = minZ = maxZ = 0; }

  const invCell = 1 / cellSizeMm;
  const nx = Math.max(1, Math.min(256, Math.ceil((maxX - minX) * invCell) + 1));
  const ny = Math.max(1, Math.min(256, Math.ceil((maxY - minY) * invCell) + 1));
  const nz = Math.max(1, Math.min(256, Math.ceil((maxZ - minZ) * invCell) + 1));
  const nCells = nx * ny * nz;
  const counts = new Int32Array(nCells);

  const coarseCellSize = cellSizeMm * 5.0;
  const invCoarse = 1 / coarseCellSize;
  const cnx = Math.max(1, Math.min(64, Math.ceil((maxX - minX) * invCoarse) + 1));
  const cny = Math.max(1, Math.min(64, Math.ceil((maxY - minY) * invCoarse) + 1));
  const cnz = Math.max(1, Math.min(64, Math.ceil((maxZ - minZ) * invCoarse) + 1));
  const nCoarseCells = cnx * cny * cnz;
  const coarseCounts = new Int32Array(nCoarseCells);

  const centroids = new Float32Array(nTris * 3);
  const triRadius = new Float32Array(nTris);
  // Tier per triangle: 0 = fine grid, 1 = coarse grid, 2 = huge fallback list
  const triTier = new Uint8Array(nTris);
  const triBox = new Int32Array(nTris * 6);
  const hugeList = [];

  const MAX_FINE_CELLS = 27;
  const MAX_COARSE_CELLS = 64;

  let totalFineEntries = 0;
  let totalCoarseEntries = 0;

  for (let t = 0; t < nTris; t++) {
    const b = t * 9;
    const ax = positions[b], ay = positions[b + 1], az = positions[b + 2];
    const bx = positions[b + 3], by = positions[b + 4], bz = positions[b + 5];
    const cx = positions[b + 6], cy = positions[b + 7], cz = positions[b + 8];
    const mx = (ax + bx + cx) / 3;
    const my = (ay + by + cy) / 3;
    const mz = (az + bz + cz) / 3;
    centroids[t * 3] = mx;
    centroids[t * 3 + 1] = my;
    centroids[t * 3 + 2] = mz;
    const r0 = Math.hypot(ax - mx, ay - my, az - mz);
    const r1 = Math.hypot(bx - mx, by - my, bz - mz);
    const r2 = Math.hypot(cx - mx, cy - my, cz - mz);
    triRadius[t] = r0 > r1 ? (r0 > r2 ? r0 : r2) : (r1 > r2 ? r1 : r2);

    const tx0 = ax < bx ? (ax < cx ? ax : cx) : (bx < cx ? bx : cx);
    const tx1 = ax > bx ? (ax > cx ? ax : cx) : (bx > cx ? bx : cx);
    const ty0 = ay < by ? (ay < cy ? ay : cy) : (by < cy ? by : cy);
    const ty1 = ay > by ? (ay > cy ? ay : cy) : (by > cy ? by : cy);
    const tz0 = az < bz ? (az < cz ? az : cz) : (bz < cz ? bz : cz);
    const tz1 = az > bz ? (az > cz ? az : cz) : (bz > cz ? bz : cz);

    let ix0 = Math.floor((tx0 - minX) * invCell); if (ix0 < 0) ix0 = 0; else if (ix0 >= nx) ix0 = nx - 1;
    let ix1 = Math.floor((tx1 - minX) * invCell); if (ix1 < 0) ix1 = 0; else if (ix1 >= nx) ix1 = nx - 1;
    let iy0 = Math.floor((ty0 - minY) * invCell); if (iy0 < 0) iy0 = 0; else if (iy0 >= ny) iy0 = ny - 1;
    let iy1 = Math.floor((ty1 - minY) * invCell); if (iy1 < 0) iy1 = 0; else if (iy1 >= ny) iy1 = ny - 1;
    let iz0 = Math.floor((tz0 - minZ) * invCell); if (iz0 < 0) iz0 = 0; else if (iz0 >= nz) iz0 = nz - 1;
    let iz1 = Math.floor((tz1 - minZ) * invCell); if (iz1 < 0) iz1 = 0; else if (iz1 >= nz) iz1 = nz - 1;

    const nFine = (ix1 - ix0 + 1) * (iy1 - iy0 + 1) * (iz1 - iz0 + 1);
    if (nFine <= MAX_FINE_CELLS) {
      triTier[t] = 0;
      const tb = t * 6;
      triBox[tb] = ix0; triBox[tb + 1] = ix1;
      triBox[tb + 2] = iy0; triBox[tb + 3] = iy1;
      triBox[tb + 4] = iz0; triBox[tb + 5] = iz1;
      totalFineEntries += nFine;
      for (let iz = iz0; iz <= iz1; iz++) {
        const zOff = iz * ny;
        for (let iy = iy0; iy <= iy1; iy++) {
          const yOff = (zOff + iy) * nx;
          for (let ix = ix0; ix <= ix1; ix++) counts[yOff + ix]++;
        }
      }
      continue;
    }

    let cix0 = Math.floor((tx0 - minX) * invCoarse); if (cix0 < 0) cix0 = 0; else if (cix0 >= cnx) cix0 = cnx - 1;
    let cix1 = Math.floor((tx1 - minX) * invCoarse); if (cix1 < 0) cix1 = 0; else if (cix1 >= cnx) cix1 = cnx - 1;
    let ciy0 = Math.floor((ty0 - minY) * invCoarse); if (ciy0 < 0) ciy0 = 0; else if (ciy0 >= cny) ciy0 = cny - 1;
    let ciy1 = Math.floor((ty1 - minY) * invCoarse); if (ciy1 < 0) ciy1 = 0; else if (ciy1 >= cny) ciy1 = cny - 1;
    let ciz0 = Math.floor((tz0 - minZ) * invCoarse); if (ciz0 < 0) ciz0 = 0; else if (ciz0 >= cnz) ciz0 = cnz - 1;
    let ciz1 = Math.floor((tz1 - minZ) * invCoarse); if (ciz1 < 0) ciz1 = 0; else if (ciz1 >= cnz) ciz1 = cnz - 1;

    const nCoarse = (cix1 - cix0 + 1) * (ciy1 - ciy0 + 1) * (ciz1 - ciz0 + 1);
    if (nCoarse <= MAX_COARSE_CELLS) {
      triTier[t] = 1;
      const tb = t * 6;
      triBox[tb] = cix0; triBox[tb + 1] = cix1;
      triBox[tb + 2] = ciy0; triBox[tb + 3] = ciy1;
      triBox[tb + 4] = ciz0; triBox[tb + 5] = ciz1;
      totalCoarseEntries += nCoarse;
      for (let iz = ciz0; iz <= ciz1; iz++) {
        const zOff = iz * cny;
        for (let iy = ciy0; iy <= ciy1; iy++) {
          const yOff = (zOff + iy) * cnx;
          for (let ix = cix0; ix <= cix1; ix++) coarseCounts[yOff + ix]++;
        }
      }
    } else {
      triTier[t] = 2;
      hugeList.push(t);
    }
  }

  const offsets = new Int32Array(nCells + 1);
  for (let c = 0; c < nCells; c++) offsets[c + 1] = offsets[c] + counts[c];
  const indices = new Int32Array(totalFineEntries);
  const cursor = offsets.slice(0, nCells);

  const coarseOffsets = new Int32Array(nCoarseCells + 1);
  for (let c = 0; c < nCoarseCells; c++) coarseOffsets[c + 1] = coarseOffsets[c] + coarseCounts[c];
  const coarseIndices = new Int32Array(totalCoarseEntries);
  const coarseCursor = coarseOffsets.slice(0, nCoarseCells);

  for (let t = 0; t < nTris; t++) {
    const tier = triTier[t];
    if (tier === 0) {
      const tb = t * 6;
      const ix0 = triBox[tb], ix1 = triBox[tb + 1];
      const iy0 = triBox[tb + 2], iy1 = triBox[tb + 3];
      const iz0 = triBox[tb + 4], iz1 = triBox[tb + 5];
      for (let iz = iz0; iz <= iz1; iz++) {
        const zOff = iz * ny;
        for (let iy = iy0; iy <= iy1; iy++) {
          const yOff = (zOff + iy) * nx;
          for (let ix = ix0; ix <= ix1; ix++) {
            const cell = yOff + ix;
            indices[cursor[cell]++] = t;
          }
        }
      }
    } else if (tier === 1) {
      const tb = t * 6;
      const ix0 = triBox[tb], ix1 = triBox[tb + 1];
      const iy0 = triBox[tb + 2], iy1 = triBox[tb + 3];
      const iz0 = triBox[tb + 4], iz1 = triBox[tb + 5];
      for (let iz = iz0; iz <= iz1; iz++) {
        const zOff = iz * cny;
        for (let iy = iy0; iy <= iy1; iy++) {
          const yOff = (zOff + iy) * cnx;
          for (let ix = ix0; ix <= ix1; ix++) {
            const cell = yOff + ix;
            coarseIndices[coarseCursor[cell]++] = t;
          }
        }
      }
    }
  }

  const hugeTris = new Int32Array(hugeList);

  return {
    positions,
    tags: tags || null,
    nTris,
    bounds: { minX, maxX, minY, maxY, minZ, maxZ },
    cellSizeMm,
    invCell,
    nx, ny, nz,
    offsets,
    indices,
    coarseCellSize,
    invCoarse,
    cnx, cny, cnz,
    coarseOffsets,
    coarseIndices,
    hasCoarse: totalCoarseEntries > 0,
    hugeTris,
    centroids,
    triRadius,
  };
}

// Exact point-to-triangle squared distance in 3D (Ericson, Real-Time Collision Detection).
export function pointToTriDistSq(px, py, pz, positions, t) {
  const o = t * 9;
  const ax = positions[o], ay = positions[o + 1], az = positions[o + 2];
  const bx = positions[o + 3], by = positions[o + 4], bz = positions[o + 5];
  const cx = positions[o + 6], cy = positions[o + 7], cz = positions[o + 8];

  const abx = bx - ax, aby = by - ay, abz = bz - az;
  const acx = cx - ax, acy = cy - ay, acz = cz - az;
  const apx = px - ax, apy = py - ay, apz = pz - az;

  const d1 = abx * apx + aby * apy + abz * apz;
  const d2 = acx * apx + acy * apy + acz * apz;
  if (d1 <= 0 && d2 <= 0) return apx * apx + apy * apy + apz * apz;

  const bpx = px - bx, bpy = py - by, bpz = pz - bz;
  const d3 = abx * bpx + aby * bpy + abz * bpz;
  const d4 = acx * bpx + acy * bpy + acz * bpz;
  if (d3 >= 0 && d4 <= d3) return bpx * bpx + bpy * bpy + bpz * bpz;

  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    const v = d1 / (d1 - d3);
    const dx = apx - v * abx, dy = apy - v * aby, dz = apz - v * abz;
    return dx * dx + dy * dy + dz * dz;
  }

  const cpx = px - cx, cpy = py - cy, cpz = pz - cz;
  const d5 = abx * cpx + aby * cpy + abz * cpz;
  const d6 = acx * cpx + acy * cpy + acz * cpz;
  if (d6 >= 0 && d5 <= d6) return cpx * cpx + cpy * cpy + cpz * cpz;

  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    const w = d2 / (d2 - d6);
    const dx = apx - w * acx, dy = apy - w * acy, dz = apz - w * acz;
    return dx * dx + dy * dy + dz * dz;
  }

  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
    const w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    const dx = bpx - w * (cx - bx), dy = bpy - w * (cy - by), dz = bpz - w * (cz - bz);
    return dx * dx + dy * dy + dz * dz;
  }

  const denom = 1 / (va + vb + vc);
  const v = vb * denom;
  const w = vc * denom;
  const dx = apx - abx * v - acx * w;
  const dy = apy - aby * v - acy * w;
  const dz = apz - abz * v - acz * w;
  return dx * dx + dy * dy + dz * dz;
}

// Minimum distance from point (px, py, pz) to part triangles within searchRadiusMm.
export function pointMinDistToGrid(grid, px, py, pz, searchRadiusMm, onlyTag = -1, earlyExitDist = -1) {
  const { minX, maxX, minY, maxY, minZ, maxZ } = grid.bounds;
  if (
    px < minX - searchRadiusMm || px > maxX + searchRadiusMm ||
    py < minY - searchRadiusMm || py > maxY + searchRadiusMm ||
    pz < minZ - searchRadiusMm || pz > maxZ + searchRadiusMm
  ) {
    return Infinity;
  }

  const earlyExitSafe = earlyExitDist > 1e-9 ? earlyExitDist - 1e-9 : -1;
  const earlyExitSq = earlyExitSafe > 0 ? earlyExitSafe * earlyExitSafe : -1;
  const initR = earlyExitDist > 1e-9 ? Math.min(searchRadiusMm, earlyExitDist + 1e-4) : searchRadiusMm;
  let bestSq = initR * initR;
  let bestLen = initR;
  const { offsets, indices, centroids, triRadius, positions, tags, nx, ny, nz, invCell } = grid;

  // 1. Fine AABB-binned grid: every fine triangle whose closest point is within searchRadiusMm
  // overlaps at least one cell in [px - searchRadiusMm, px + searchRadiusMm].
  let ix0 = Math.floor((px - searchRadiusMm - minX) * invCell); if (ix0 < 0) ix0 = 0;
  let ix1 = Math.floor((px + searchRadiusMm - minX) * invCell); if (ix1 >= nx) ix1 = nx - 1;
  let iy0 = Math.floor((py - searchRadiusMm - minY) * invCell); if (iy0 < 0) iy0 = 0;
  let iy1 = Math.floor((py + searchRadiusMm - minY) * invCell); if (iy1 >= ny) iy1 = ny - 1;
  let iz0 = Math.floor((pz - searchRadiusMm - minZ) * invCell); if (iz0 < 0) iz0 = 0;
  let iz1 = Math.floor((pz + searchRadiusMm - minZ) * invCell); if (iz1 >= nz) iz1 = nz - 1;

  for (let iz = iz0; iz <= iz1; iz++) {
    const zOff = iz * ny;
    for (let iy = iy0; iy <= iy1; iy++) {
      const yOff = (zOff + iy) * nx;
      for (let ix = ix0; ix <= ix1; ix++) {
        const cell = yOff + ix;
        const start = offsets[cell], end = offsets[cell + 1];
        for (let k = start; k < end; k++) {
          const t = indices[k];
          if (onlyTag >= 0 && (!tags || tags[t] !== onlyTag)) continue;
          const dx = px - centroids[t * 3];
          const dy = py - centroids[t * 3 + 1];
          const dz = pz - centroids[t * 3 + 2];
          const bound = bestLen + triRadius[t];
          if (dx * dx + dy * dy + dz * dz > bound * bound) continue;
          const dSq = pointToTriDistSq(px, py, pz, positions, t);
          if (dSq < bestSq) {
            if (earlyExitSq > 0 && dSq < earlyExitSq) return Math.sqrt(dSq);
            bestSq = dSq;
            bestLen = Math.sqrt(dSq);
          }
        }
      }
    }
  }

  // 2. Coarse AABB-binned grid for large triangles
  if (grid.hasCoarse) {
    const { coarseOffsets, coarseIndices, cnx, cny, cnz, invCoarse } = grid;
    let cix0 = Math.floor((px - bestLen - minX) * invCoarse); if (cix0 < 0) cix0 = 0;
    let cix1 = Math.floor((px + bestLen - minX) * invCoarse); if (cix1 >= cnx) cix1 = cnx - 1;
    let ciy0 = Math.floor((py - bestLen - minY) * invCoarse); if (ciy0 < 0) ciy0 = 0;
    let ciy1 = Math.floor((py + bestLen - minY) * invCoarse); if (ciy1 >= cny) ciy1 = cny - 1;
    let ciz0 = Math.floor((pz - bestLen - minZ) * invCoarse); if (ciz0 < 0) ciz0 = 0;
    let ciz1 = Math.floor((pz + bestLen - minZ) * invCoarse); if (ciz1 >= cnz) ciz1 = cnz - 1;

    for (let iz = ciz0; iz <= ciz1; iz++) {
      const zOff = iz * cny;
      for (let iy = ciy0; iy <= ciy1; iy++) {
        const yOff = (zOff + iy) * cnx;
        for (let ix = cix0; ix <= cix1; ix++) {
          const cell = yOff + ix;
          const start = coarseOffsets[cell], end = coarseOffsets[cell + 1];
          for (let k = start; k < end; k++) {
            const t = coarseIndices[k];
            if (onlyTag >= 0 && (!tags || tags[t] !== onlyTag)) continue;
            const dx = px - centroids[t * 3];
            const dy = py - centroids[t * 3 + 1];
            const dz = pz - centroids[t * 3 + 2];
            const bound = bestLen + triRadius[t];
            if (dx * dx + dy * dy + dz * dz > bound * bound) continue;
            const dSq = pointToTriDistSq(px, py, pz, positions, t);
            if (dSq < bestSq) {
              if (earlyExitSq > 0 && dSq < earlyExitSq) return Math.sqrt(dSq);
              bestSq = dSq;
              bestLen = Math.sqrt(dSq);
            }
          }
        }
      }
    }
  }

  // 3. Huge triangle fallback (triangles spanning > 64 coarse cells)
  const hugeTris = grid.hugeTris;
  if (hugeTris && hugeTris.length > 0) {
    for (let k = 0; k < hugeTris.length; k++) {
      const t = hugeTris[k];
      if (onlyTag >= 0 && (!tags || tags[t] !== onlyTag)) continue;
      const dx = px - centroids[t * 3];
      const dy = py - centroids[t * 3 + 1];
      const dz = pz - centroids[t * 3 + 2];
      const bound = bestLen + triRadius[t];
      if (dx * dx + dy * dy + dz * dz > bound * bound) continue;
      const dSq = pointToTriDistSq(px, py, pz, positions, t);
      if (dSq < bestSq) {
        if (earlyExitSq > 0 && dSq < earlyExitSq) return Math.sqrt(dSq);
        bestSq = dSq;
        bestLen = Math.sqrt(dSq);
      }
    }
  }

  return bestSq < searchRadiusMm * searchRadiusMm ? Math.sqrt(bestSq) : Infinity;
}

// Check segment clearance against part grid (samples along segment, skipping endpoints within excludeStart/End).
export function segmentClearanceCheck(grid, x0, y0, z0, x1, y1, z1, minClearMm, noTouchClearMm, radiusMm = 0, excludeStartMm = 0, excludeEndMm = 0, exactMinDist = false) {
  const dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
  const len = Math.hypot(dx, dy, dz);
  if (len < 1e-4) return { ok: true, minDist: Infinity, noTouchDist: Infinity };
  const tStart = Math.min(1, excludeStartMm / len);
  const tEnd = Math.max(0, 1 - excludeEndMm / len);
  if (tEnd <= tStart) return { ok: true, minDist: Infinity, noTouchDist: Infinity };

  const stepMm = 0.9;
  const steps = Math.max(2, Math.ceil(((tEnd - tStart) * len) / stepMm));
  const searchR = Math.max(minClearMm, noTouchClearMm) + radiusMm + 0.5;
  let worstDist = Infinity;
  let worstNoTouch = Infinity;

  for (let i = 0; i <= steps; i++) {
    const u = tStart + (tEnd - tStart) * (i / steps);
    const px = x0 + dx * u, py = y0 + dy * u, pz = z0 + dz * u;
    const d = pointMinDistToGrid(grid, px, py, pz, searchR, -1, exactMinDist ? -1 : (minClearMm + radiusMm)) - radiusMm;
    if (d < worstDist) worstDist = d;
    if (d < minClearMm) return { ok: false, minDist: d, noTouchDist: worstNoTouch, hitPt: [px, py, pz] };
    if (grid.tags && noTouchClearMm > minClearMm) {
      const dNT = pointMinDistToGrid(grid, px, py, pz, noTouchClearMm + radiusMm + 0.3, CLASS_NO_TOUCH, exactMinDist ? -1 : (noTouchClearMm + radiusMm)) - radiusMm;
      if (dNT < worstNoTouch) worstNoTouch = dNT;
      if (dNT < noTouchClearMm) return { ok: false, minDist: worstDist, noTouchDist: dNT, hitPt: [px, py, pz] };
    }
  }
  return { ok: true, minDist: worstDist, noTouchDist: worstNoTouch };
}

// ------------------------------------------------------------------ 2D Convex Hull (Andrew's Monotone Chain)
function convexHull2D(points) {
  if (points.length <= 3) return points.slice();
  const pts = points.slice().sort((a, b) => (a[0] !== b[0] ? a[0] - b[0] : a[1] - b[1]));
  const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lower = [];
  for (let i = 0; i < pts.length; i++) {
    while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], pts[i]) <= 0) lower.pop();
    lower.push(pts[i]);
  }
  const upper = [];
  for (let i = pts.length - 1; i >= 0; i--) {
    while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], pts[i]) <= 0) upper.pop();
    upper.push(pts[i]);
  }
  lower.pop();
  upper.pop();
  return lower.concat(upper);
}

function clampToPlate(x, y, pb, pad = 1.0) {
  return [
    Math.max(pb.minX + pad, Math.min(pb.maxX - pad, x)),
    Math.max(pb.minY + pad, Math.min(pb.maxY - pad, y)),
  ];
}

// ------------------------------------------------------------------ Binary STL Encoder
export function encodeBinarySTL(positions, headerText = "Support Studio Phase 3 Supports") {
  const n = Math.floor(positions.length / 9);
  const buf = new ArrayBuffer(84 + n * 50);
  const bytes = new Uint8Array(buf);
  const dv = new DataView(buf);
  for (let i = 0; i < Math.min(80, headerText.length); i++) bytes[i] = headerText.charCodeAt(i) & 0x7f;
  dv.setUint32(80, n, true);
  let o = 84;
  for (let t = 0; t < n; t++, o += 50) {
    const b = t * 9;
    const ax = positions[b], ay = positions[b + 1], az = positions[b + 2];
    const ux = positions[b + 3] - ax, uy = positions[b + 4] - ay, uz = positions[b + 5] - az;
    const vx = positions[b + 6] - ax, vy = positions[b + 7] - ay, vz = positions[b + 8] - az;
    let nx = uy * vz - uz * vy;
    let ny = uz * vx - ux * vz;
    let nz = ux * vy - uy * vx;
    const len = Math.hypot(nx, ny, nz) || 1;
    nx /= len; ny /= len; nz /= len;
    dv.setFloat32(o, nx, true);
    dv.setFloat32(o + 4, ny, true);
    dv.setFloat32(o + 8, nz, true);
    for (let k = 0; k < 9; k++) dv.setFloat32(o + 12 + k * 4, positions[b + k], true);
    dv.setUint16(o + 48, 0, true);
  }
  return buf;
}

// ------------------------------------------------------------------ Subflush Recessed Dimples Helper
export { carveSubflushDimples };

export function applyRecessedDimples(partMesh, dimples = [], tags = null) {
  const src = partMesh instanceof Float32Array ? partMesh : (partMesh.positions || partMesh.verts);
  const srcTags = tags || (partMesh instanceof Float32Array ? null : (partMesh.faceTags || partMesh.tags || null));
  const cutterBuilder = new MeshBuilder(Math.max(64, dimples.length * 40));

  if (!dimples.length) {
    return {
      dimpleCount: 0,
      carvedCount: 0,
      skippedCount: 0,
      recessedVertexCount: 0,
      cutterPositions: new Float32Array(0),
      previewPositions: new Float32Array(src),
      carvedDimples: [],
      skippedDimples: [],
    };
  }

  for (let d = 0; d < dimples.length; d++) {
    const dm = dimples[d];
    const [ix, iy, iz] = dm.inwardNormal || [-dm.nx, -dm.ny, -dm.nz];
    const rm = Number(dm.mouthRadiusMm ?? dm.radiusMm ?? 0.35);
    const rb = Number(dm.bottomRadiusMm ?? Math.max(0.18, rm - dm.depthMm * 0.267));
    const depth = Number(dm.depthMm ?? 0.30);
    cutterBuilder.addFrustum(
      dm.x - ix * 0.05, dm.y - iy * 0.05, dm.z - iz * 0.05,
      dm.x + ix * depth, dm.y + iy * depth, dm.z + iz * depth,
      rm, rb, 16
    );
  }

  const carved = carveSubflushDimples(src, dimples, srcTags);
  return {
    dimpleCount: dimples.length,
    carvedCount: carved.carvedCount,
    skippedCount: carved.skippedCount,
    recessedVertexCount: Math.max(0, carved.outputTriCount - carved.originalTriCount),
    cutterPositions: cutterBuilder.toFloat32Array(),
    previewPositions: carved.positions,
    carvedDimples: carved.carvedDimples,
    skippedDimples: carved.skippedDimples,
    runtimeMs: carved.runtimeMs,
  };
}

// A gently rising straight edge bordering a near-horizontal downward ledge gets a continuous
// blade whose contact registers as a dense chain of ~0.9 mm contacts, while the flat ledge itself
// is already held by evenly spaced pin tips. Such blades are left to the pins so contact spacing
// stays even; horizontal/steep edges and edges beside sloped faces keep their blades.
function dropSlopedFlatLedgeBlades(grid, bladeEdges) {
  const { positions, nTris } = grid;
  let flatTris = null;
  for (let i = bladeEdges.length - 1; i >= 0; i--) {
    const bl = bladeEdges[i];
    if (!bl.geometricEdge) continue;
    const dx = bl.x1 - bl.x0, dy = bl.y1 - bl.y0, dz = bl.z1 - bl.z0;
    const xy = Math.hypot(dx, dy);
    const slope = Math.atan2(Math.abs(dz), xy) / DEG;
    if (slope < 3.0 || slope > 14.0) continue;
    if (!flatTris) {
      flatTris = [];
      for (let t = 0; t < nTris; t++) {
        const b = t * 9;
        const ux = positions[b + 3] - positions[b], uy = positions[b + 4] - positions[b + 1], uz = positions[b + 5] - positions[b + 2];
        const vx = positions[b + 6] - positions[b], vy = positions[b + 7] - positions[b + 1], vz = positions[b + 8] - positions[b + 2];
        const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        const len = Math.hypot(nx, ny, nz);
        if (len < 1e-9 || nz / len > -0.975) continue;
        flatTris.push(b);
      }
    }
    const L2 = dx * dx + dy * dy + dz * dz || 1;
    let flat = false;
    let ledgeWidth = 0;
    for (let fi = 0; fi < flatTris.length && !flat; fi++) {
      const b = flatTris[fi];
      // The flat face must actually border the blade edge: one of its triangle edges lies on the blade line.
      for (let e = 0; e < 3 && !flat; e++) {
        const i0 = b + e * 3, i1 = b + ((e + 1) % 3) * 3;
        let onLine = true, tMin = Infinity, tMax = -Infinity;
        for (const ii of [i0, i1]) {
          const px = positions[ii], py = positions[ii + 1], pz = positions[ii + 2];
          const tt = ((px - bl.x0) * dx + (py - bl.y0) * dy + (pz - bl.z0) * dz) / L2;
          const dist = Math.hypot(px - bl.x0 - dx * tt, py - bl.y0 - dy * tt, pz - bl.z0 - dz * tt);
          if (dist > 0.45) { onLine = false; break; }
          tMin = Math.min(tMin, tt); tMax = Math.max(tMax, tt);
        }
        if (onLine && Math.min(tMax, 0.9) - Math.max(tMin, 0.1) > 0.05) {
          flat = true;
          // Horizontal reach of this bordering flat triangle away from the edge.
          for (let k = 0; k < 3; k++) {
            const ii = b + k * 3;
            const px = positions[ii], py = positions[ii + 1], pz = positions[ii + 2];
            const tv = ((px - bl.x0) * dx + (py - bl.y0) * dy + (pz - bl.z0) * dz) / L2;
            const hx = px - bl.x0 - dx * tv, hy = py - bl.y0 - dy * tv;
            ledgeWidth = Math.max(ledgeWidth, Math.hypot(hx, hy));
          }
        }
      }
    }
    // Only a ledge wide enough to carry its own pin tips replaces the blade; a narrow lip keeps it.
    if (flat && ledgeWidth >= 1.0) bladeEdges.splice(i, 1);
  }
}

// ------------------------------------------------------------------ Candidate Contact Detection
function detectContactsAndLowestEdges(grid, opts, precomputedBladeRuns = null) {
  const { positions, tags, nTris, bounds } = grid;
  const overhangSin = Math.sin(opts.overhangAngleDeg * DEG);
  const { minX, maxX, minY, maxY, minZ } = bounds;

  const xyStep = 1.5;
  const gnx = Math.max(1, Math.ceil((maxX - minX) / xyStep) + 1);
  const gny = Math.max(1, Math.ceil((maxY - minY) / xyStep) + 1);
  const xyMinZ = new Float32Array(gnx * gny);
  xyMinZ.fill(Infinity);
  const xyMinTri = new Int32Array(gnx * gny);
  xyMinTri.fill(-1);

  const vStep = 2.2;
  const vnx = Math.max(1, Math.ceil((maxX - minX) / vStep) + 1);
  const vny = Math.max(1, Math.ceil((maxY - minY) / vStep) + 1);
  const voxelBest = new Map();

  for (let t = 0; t < nTris; t++) {
    const b = t * 9;
    const ax = positions[b], ay = positions[b + 1], az = positions[b + 2];
    const bx = positions[b + 3], by = positions[b + 4], bz = positions[b + 5];
    const cx = positions[b + 6], cy = positions[b + 7], cz = positions[b + 8];
    const mx = (ax + bx + cx) / 3;
    const my = (ay + by + cy) / 3;
    const mz = (az + bz + cz) / 3;

    const gix = Math.min(gnx - 1, Math.max(0, Math.floor((mx - minX) / xyStep)));
    const giy = Math.min(gny - 1, Math.max(0, Math.floor((my - minY) / xyStep)));
    const gi = giy * gnx + gix;
    if (mz < xyMinZ[gi]) {
      xyMinZ[gi] = mz;
      xyMinTri[gi] = t;
    }

    const tag = tags ? tags[t] : CLASS_SUPPORT_OK;
    if (tag === CLASS_NO_TOUCH) continue; // STRICT: zero contacts on No-Touch

    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const vx = cx - ax, vy = cy - ay, vz = cz - az;
    let nx = uy * vz - uz * vy;
    let ny = uz * vx - ux * vz;
    let nz = ux * vy - uy * vx;
    const area2 = Math.hypot(nx, ny, nz);
    if (area2 < 1e-7) continue;
    nx /= area2; ny /= area2; nz /= area2;

    let eligible = false;
    if (tag === CLASS_CRITICAL_EDGE) {
      eligible = nz <= -0.15;
    } else if (tag === CLASS_DIMPLE_ALLOWED) {
      eligible = nz <= -0.50;
    } else if (tag === CLASS_AESTHETIC) {
      eligible = nz <= -Math.max(overhangSin, 0.72);
    } else {
      eligible = nz <= -overhangSin;
    }
    if (!eligible || mz < 1.2) continue;

    const vix = Math.floor((mx - minX) / vStep);
    const viy = Math.floor((my - minY) / vStep);
    const viz = Math.floor((mz - minZ) / vStep);
    const vKey = ((viz * vny + viy) * vnx + vix) * 8 + tag;
    const prev = voxelBest.get(vKey);
    const score = -nz * 10 - (mz - minZ) * 0.05 + (tag === CLASS_CRITICAL_EDGE ? 8 : 0) + (tag === CLASS_DIMPLE_ALLOWED ? 4 : 0);
    if (!prev || score > prev.score) {
      voxelBest.set(vKey, { t, mx, my, mz, nx, ny, nz, tag, score });
    }
  }

  // Detect lowest plate-facing edge contours for watertight notched blades
  const raftZTopForBlades = opts.enableSplitRafts ? opts.raftThicknessMm : 0.0;
  const bladeRuns = (opts.bladeMode === "off" || opts.enableDashedBlades === false)
    ? []
    : (precomputedBladeRuns !== null ? precomputedBladeRuns : detectBladeRuns(grid, opts, pointMinDistToGrid));
  if (opts._poseCache && !opts._poseCache.bladeRuns && opts.bladeMode !== "off" && opts.enableDashedBlades !== false) {
    opts._poseCache.bladeRuns = bladeRuns;
  }
  const bladeEdges = [];
  for (let ri = 0; ri < bladeRuns.length; ri++) {
    const bl = planNotchedBladeRun(bladeRuns[ri], opts, bladeEdges.length, raftZTopForBlades);
    if (bl) bl.geometricEdge = Boolean(bladeRuns[ri].geometricEdge);
    if (bl) bladeEdges.push(bl);
  }
  dropSlopedFlatLedgeBlades(grid, bladeEdges);

  const rawCands = Array.from(voxelBest.values());
  for (let i = 0; i < rawCands.length; i++) {
    const c = rawCands[i];
    const gix = Math.min(gnx - 1, Math.max(0, Math.floor((c.mx - minX) / xyStep)));
    const giy = Math.min(gny - 1, Math.max(0, Math.floor((c.my - minY) / xyStep)));
    let isIsland = true;
    for (let dy = -1; dy <= 1 && isIsland; dy++) {
      const yy = giy + dy;
      if (yy < 0 || yy >= gny) continue;
      for (let dx = -1; dx <= 1; dx++) {
        const xx = gix + dx;
        if (xx < 0 || xx >= gnx) continue;
        if (xyMinZ[yy * gnx + xx] < c.mz - 0.8) { isIsland = false; break; }
      }
    }
    c.isIsland = isIsland;
    c.source = "surface_overhang";
    if (isIsland) c.score += 20;
    if (c.tag === CLASS_AESTHETIC && !isIsland && c.nz > -0.82) {
      c.skip = true;
    }
  }

  let sliceMeta = null;
  if (opts.enableSliceTips !== false) {
    const sliceKey = [
      Number(opts.overhangAngleDeg ?? 45),
      Number(opts.minSliceSupportZMm ?? 1.2),
      opts.sliceCellMm ?? "",
      opts.sliceStepMm ?? "",
      opts.enableMeshMinima !== false ? 1 : 0,
    ].join("|");
    let sliceRes = opts._poseCache && opts._poseCache.sliceRes && opts._poseCache.sliceRes.key === sliceKey
      ? opts._poseCache.sliceRes.data
      : null;
    if (!sliceRes) {
      sliceRes = detectSliceTips(grid, opts._poseCache && opts._poseCache.localMinima ? { ...opts, _localMinimaCache: opts._poseCache.localMinima } : opts);
      if (opts._poseCache) {
        if (!opts._poseCache.sliceRes) opts._poseCache.sliceRes = { key: null, data: null };
        opts._poseCache.sliceRes.key = sliceKey;
        opts._poseCache.sliceRes.data = sliceRes;
      }
    }
    sliceMeta = sliceRes.meta;
    for (let i = 0; i < sliceRes.candidates.length; i++) {
      rawCands.push(sliceRes.candidates[i]);
    }
  }

  const distToBladePolyline = (x, y, z, bl, excludeWedge = true) => {
    const pts = bl.spineSamples && bl.spineSamples.length >= 2
      ? bl.spineSamples
      : [{ x: bl.x0, y: bl.y0, zEdge: bl.z0, s: 0 }, { x: bl.x1, y: bl.y1, zEdge: bl.z1, s: bl.lengthMm || 1 }];
    const w = excludeWedge ? bl.crackStarterEndCut : null;
    const wedges = excludeWedge ? (Array.isArray(bl.crackStarterEnds) && bl.crackStarterEnds.length ? bl.crackStarterEnds : (w ? [w] : [])) : [];
    let best = Infinity;
    for (let k = 1; k < pts.length; k++) {
      const a = pts[k - 1], b = pts[k];
      const az = a.zEdge ?? a.z ?? a.zTop ?? 0;
      const bz = b.zEdge ?? b.z ?? b.zTop ?? 0;
      const dx = b.x - a.x, dy = b.y - a.y, dz = bz - az;
      const l2 = dx * dx + dy * dy + dz * dz;
      const u = l2 > 1e-8 ? Math.max(0, Math.min(1, ((x - a.x) * dx + (y - a.y) * dy + (z - az) * dz) / l2)) : 0;
      if (w && a.s !== undefined && b.s !== undefined) {
        const sHit = a.s + (b.s - a.s) * u;
        if (wedges.some((ww) => sHit > ww.sStart + 0.05 && sHit < ww.sEnd - 0.05)) continue;
      }
      const d = Math.hypot(x - (a.x + dx * u), y - (a.y + dy * u), z - (az + dz * u));
      if (d < best) best = d;
    }
    return best;
  };

  // Plan grounded underside buttresses up front so tip suppression only runs along
  // blades that are guaranteed grounded to the raft (never along elevated tree-fed blades
  // that may be dropped during Stage 4c or carry neighboring redundancy on large parts).
  const _earlyRaftZTop = opts.enableSplitRafts !== false ? Number(opts.raftThicknessMm ?? 0.8) : 0.0;
  planBladeUndersideButtresses({
    blades: bladeEdges,
    grid,
    opts,
    raftZTop: _earlyRaftZTop,
    pointMinDistFn: pointMinDistToGrid,
  });

  const nearAnyBlade = (x, y, z, tolMm) => {
    for (let b = 0; b < bladeEdges.length; b++) {
      const bl = bladeEdges[b];
      if (!bl || (bl.feedMode !== "raft" && !bl.undersideButtress)) continue;
      if (distToBladePolyline(x, y, z, bl, false) < tolMm) return true;
    }
    return false;
  };

  // Check if a non-island overhang point sits on a thin-wall lip (<= xyTol laterally,
  // within [-zBelow, +zAbove] vertically) cantilevered directly off a continuous grounded blade.
  const nearGroundedBladeBand = (x, y, z, xyTol, zBelow, zAbove, cornerWrappedOnly = false) => {
    for (let b = 0; b < bladeEdges.length; b++) {
      const bl = bladeEdges[b];
      if (!bl || (bl.feedMode !== "raft" && !bl.undersideButtress)) continue;
      if (cornerWrappedOnly && !bl.cornerWrapped) continue;
      const pts = bl.spineSamples && bl.spineSamples.length >= 2
        ? bl.spineSamples
        : [{ x: bl.x0, y: bl.y0, zEdge: bl.z0 }, { x: bl.x1, y: bl.y1, zEdge: bl.z1 }];
      for (let k = 1; k < pts.length; k++) {
        const a = pts[k - 1], bp = pts[k];
        const az = a.zEdge ?? a.z ?? a.zTop ?? 0;
        const bz = bp.zEdge ?? bp.z ?? bp.zTop ?? 0;
        const dx = bp.x - a.x, dy = bp.y - a.y, dz = bz - az;
        const l2 = dx * dx + dy * dy + dz * dz;
        const u = l2 > 1e-8 ? Math.max(0, Math.min(1, ((x - a.x) * dx + (y - a.y) * dy + (z - az) * dz) / l2)) : 0;
        const dxy = Math.hypot(x - (a.x + dx * u), y - (a.y + dy * u));
        const zDiff = z - (az + dz * u);
        if (dxy <= xyTol && zDiff >= -zBelow && zDiff <= zAbove) return true;
      }
    }
    return false;
  };

  const spacingForCand = (c) =>
    c.tag === CLASS_CRITICAL_EDGE ? opts.criticalSpacingMm :
    c.tag === CLASS_AESTHETIC ? opts.aestheticSpacingMm :
    c.tag === CLASS_DIMPLE_ALLOWED ? opts.matingSpacingMm :
    opts.tipSpacingMm;

  const makeTipObj = (id, c, spacing) => ({
    id,
    x: c.mx, y: c.my, z: c.mz,
    nx: c.nx, ny: c.ny, nz: c.nz,
    tag: c.tag,
    isIsland: Boolean(c.isIsland),
    source: c.source || "surface_overhang",
    sliceIndex: c.sliceIndex !== undefined ? c.sliceIndex : -1,
    tipDiameterMm:
      c.tag === CLASS_AESTHETIC ? opts.aestheticTipDiameterMm :
      c.tag === CLASS_CRITICAL_EDGE ? opts.criticalTipDiameterMm :
      c.tag === CLASS_DIMPLE_ALLOWED ? opts.dimpleTipDiameterMm :
      opts.tipDiameterMm,
    spacing,
    faceIndex: c.t,
    trunkIds: [],
  });

  // Partition into:
  //   1) Hard-required true islands (mesh_minima & slice_island) - NEVER suppressed by tipSpacingMm!
  //   2) Critical-edge & secondary overhang candidates - placed via deterministic Poisson-disk / blue-noise sampling.
  const islandMinSpacingMm = Math.max(0.8, Number(opts.islandMinSpacingMm ?? 1.25));
  const sliceIslandSpacingMm = Math.max(islandMinSpacingMm, Number(opts.sliceIslandSpacingMm ?? 2.4));
  const meshMinimaCands = [];
  const sliceIslandCands = [];
  const overhangCands = [];

  for (let i = 0; i < rawCands.length; i++) {
    const c = rawCands[i];
    if (c.skip) continue;
    if (tags && pointMinDistToGrid(grid, c.mx, c.my, c.mz, 0.75, CLASS_NO_TOUCH) < 0.75) {
      continue;
    }
    if (c.source === "mesh_minima") {
      meshMinimaCands.push(c);
    } else if (c.source === "slice_island") {
      sliceIslandCands.push(c);
    } else {
      overhangCands.push(c);
    }
  }

  const tips = [];
  let islandGraph = null;
  const islandMergeCheckMm = Math.max(0.02, Number(opts.islandMergeCheckMm ?? 0.06));
  const islandLimit = Math.max(opts.maxTips, meshMinimaCands.length);

  // Pass 1a: Exact mesh local-minima islands (lowest-Z first, deterministic XY tie-break)
  meshMinimaCands.sort((a, b) => (a.mz - b.mz) || (a.mx - b.mx) || (a.my - b.my));
  for (let i = 0; i < meshMinimaCands.length && tips.length < islandLimit; i++) {
    const c = meshMinimaCands[i];
    // Continuous-crest blades anchor their full edge; skip redundant mesh_minima tips right on the crest.
    if (c.tag !== CLASS_CRITICAL_EDGE && c.tag !== CLASS_DIMPLE_ALLOWED && (nearAnyBlade(c.mx, c.my, c.mz, 1.0) || nearGroundedBladeBand(c.mx, c.my, c.mz, 1.5, 0.65, 0.65, true))) {
      continue;
    }
    const closeTips = [];
    for (let j = 0; j < tips.length; j++) {
      const tp = tips[j];
      const d = Math.hypot(c.mx - tp.x, c.my - tp.y, (c.mz - tp.z) * 1.5);
      if (d < islandMinSpacingMm) closeTips.push(tp);
    }
    let tooClose = closeTips.length > 0;
    if (tooClose) {
      // A nearby accepted tip only covers this minimum if both sit in the same connected
      // slice component just above the higher of the two. Separate islands that start close
      // together (e.g. a small nub beside a supported toe) still need their own anchor.
      if (!islandGraph) islandGraph = buildWeldedVertexGraph(grid.positions, grid.nTris);
      const vc = islandGraph.nearest(c.mx, c.my, c.mz, 0.05);
      let covered = false;
      for (const tp of closeTips) {
        const vt = islandGraph.nearest(tp.x, tp.y, tp.z, 0.6);
        const zLimit = Math.max(c.mz, tp.z) + islandMergeCheckMm;
        if (connectedBelowZ(islandGraph, vc, vt, zLimit)) { covered = true; break; }
      }
      if (!covered && vc >= 0) tooClose = false;
    }
    if (tooClose) continue;
    tips.push(makeTipObj(tips.length, c, spacingForCand(c)));
  }

  // Pass 1b: Slice-detected islands (lowest-Z first; dedup tighter than ordinary overhang spacing)
  sliceIslandCands.sort((a, b) => (a.mz - b.mz) || (b.score - a.score) || (a.mx - b.mx) || (a.my - b.my));
  for (let i = 0; i < sliceIslandCands.length && tips.length < opts.maxTips; i++) {
    const c = sliceIslandCands[i];
    if (c.tag !== CLASS_CRITICAL_EDGE && c.tag !== CLASS_DIMPLE_ALLOWED && (nearAnyBlade(c.mx, c.my, c.mz, 1.15) || nearGroundedBladeBand(c.mx, c.my, c.mz, 1.5, 0.65, 0.65, true))) {
      continue;
    }
    let tooClose = false;
    for (let j = 0; j < tips.length; j++) {
      const tp = tips[j];
      const dz = Math.abs(c.mz - tp.z);
      const minSep = dz < 0.35 ? Math.max(sliceIslandSpacingMm, opts.tipSpacingMm) : sliceIslandSpacingMm;
      const d = Math.hypot(c.mx - tp.x, c.my - tp.y, dz * 1.2);
      if (d < minSep) { tooClose = true; break; }
    }
    if (tooClose) continue;
    tips.push(makeTipObj(tips.length, c, spacingForCand(c)));
  }

  // Pass 2: Deterministic Poisson-disk / blue-noise sampling across overhang candidates.
  // Preserves all island anchors and blade segments; spaces secondary overhang tips uniformly
  // (prioritizing the ideal annulus [r, 1.55*r] around accepted tips, then farthest-point blue-noise fill).
  const hasGroundedBladeForOnly = Boolean(opts.bladeOnly && (bladeEdges || []).some((bl) => bl && (bl.feedMode === 'raft' || bl.undersideButtress)));
  const pool = [];
  const bladeSuppressMm = 1.15;
  for (let i = 0; !hasGroundedBladeForOnly && i < overhangCands.length; i++) {
    const c = overhangCands[i];
    const isTrueIslandSrc = c.source === "mesh_minima" || c.source === "slice_island";
    if (c.tag !== CLASS_CRITICAL_EDGE && c.tag !== CLASS_DIMPLE_ALLOWED && (
      nearAnyBlade(c.mx, c.my, c.mz, bladeSuppressMm) ||
      (!isTrueIslandSrc && (
        nearGroundedBladeBand(c.mx, c.my, c.mz, 3.0, 1.0, 1.5, false) ||
        nearGroundedBladeBand(c.mx, c.my, c.mz, 3.6, 1.0, 1.5, true)
      ))
    )) {
      continue;
    }
    const sp = spacingForCand(c);
    pool.push({ c, sp, nnDist: Infinity, active: true });
  }

  // Initialize nearest-neighbor distance of every pool candidate to already-accepted hard anchors
  const updatePoolNN = (tx, ty, tz, tSp) => {
    for (let i = 0; i < pool.length; i++) {
      const item = pool[i];
      if (!item.active) continue;
      const d = Math.hypot(item.c.mx - tx, item.c.my - ty, (item.c.mz - tz) * 0.7);
      const minReq = Math.min(item.sp, tSp);
      if (d < minReq) {
        item.active = false;
      } else if (d < item.nnDist) {
        item.nnDist = d;
      }
    }
  };

  // Seed pool NN distances against hard-required island tips and active blade contact crests
  for (let j = 0; j < tips.length; j++) {
    updatePoolNN(tips[j].x, tips[j].y, tips[j].z, tips[j].spacing);
  }

  // Also pre-order pool deterministically so ties break reproducibly
  pool.sort((a, b) => {
    const pA = (a.c.tag === CLASS_CRITICAL_EDGE ? 4 : 0) + (a.c.tag === CLASS_DIMPLE_ALLOWED ? 1 : 0) + (a.c.isIsland ? 1 : 0);
    const pB = (b.c.tag === CLASS_CRITICAL_EDGE ? 4 : 0) + (b.c.tag === CLASS_DIMPLE_ALLOWED ? 1 : 0) + (b.c.isIsland ? 1 : 0);
    if (pA !== pB) return pB - pA;
    return (b.c.score - a.c.score) || (a.c.mz - b.c.mz) || (a.c.mx - b.c.mx) || (a.c.my - b.c.my);
  });

  // Active Poisson-disk selection loop
  while (tips.length < opts.maxTips) {
    let bestIdx = -1;
    let bestTier = -1; // 3=critical/dimple, 2=ideal Poisson ring [r, 1.55*r], 1=farthest-point blue-noise fill
    let bestVal = -Infinity;

    for (let i = 0; i < pool.length; i++) {
      const item = pool[i];
      if (!item.active) continue;
      const c = item.c;
      const r = item.sp;
      const isCrit = c.tag === CLASS_CRITICAL_EDGE || c.tag === CLASS_DIMPLE_ALLOWED;

      if (isCrit) {
        const val = (c.tag === CLASS_CRITICAL_EDGE ? 100 : 50) + c.score;
        if (bestTier < 3 || (bestTier === 3 && val > bestVal)) {
          bestTier = 3; bestVal = val; bestIdx = i;
        }
        continue;
      }

      const nn = item.nnDist;
      if (Number.isFinite(nn) && nn >= r && nn <= r * 1.55) {
        // Blue-noise ring preference: closest to ideal hex-packed spacing ~1.12 * r, tie-break by downward score
        const target = r * 1.12;
        const val = -Math.abs(nn - target) + c.score * 0.04;
        if (bestTier < 2 || (bestTier === 2 && val > bestVal)) {
          bestTier = 2; bestVal = val; bestIdx = i;
        }
      } else if (bestTier <= 1) {
        // Farthest-point blue-noise seed for disconnected overhang islands/regions
        const val = Number.isFinite(nn) ? nn + c.score * 0.02 : 1e6 + c.score - c.mz * 0.05;
        if (bestTier < 1 || val > bestVal) {
          bestTier = 1; bestVal = val; bestIdx = i;
        }
      }
    }

    if (bestIdx < 0) break;
    const chosen = pool[bestIdx];
    chosen.active = false;
    const tp = makeTipObj(tips.length, chosen.c, chosen.sp);
    tips.push(tp);
    updatePoolNN(tp.x, tp.y, tp.z, tp.spacing);
  }

  return { tips, bladeEdges, sliceMeta, reinforcementCandidates: pool.map((item) => item.c) };
}

// ------------------------------------------------------------------ Window Cutout Tie Detection
function detectWindowTies(grid, opts) {
  if (!opts.enableWindowTies) return [];
  const { positions, tags, nTris, bounds } = grid;
  const { minZ, maxZ } = bounds;
  if (maxZ - minZ < 15) return [];

  const ties = [];
  const zBands = [
    minZ + 0.30 * (maxZ - minZ),
    minZ + 0.50 * (maxZ - minZ),
    minZ + 0.70 * (maxZ - minZ),
  ];

  for (let zi = 0; zi < zBands.length && ties.length < 6; zi++) {
    const zTarget = zBands[zi];
    const walls = [];
    for (let t = 0; t < nTris; t++) {
      if (tags && tags[t] === CLASS_NO_TOUCH) continue;
      const mz = grid.centroids[t * 3 + 2];
      if (Math.abs(mz - zTarget) > 1.2) continue;
      const b = t * 9;
      const ux = positions[b + 3] - positions[b], uy = positions[b + 4] - positions[b + 1], uz = positions[b + 5] - positions[b + 2];
      const vx = positions[b + 6] - positions[b], vy = positions[b + 7] - positions[b + 1], vz = positions[b + 8] - positions[b + 2];
      let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
      const len = Math.hypot(nx, ny, nz);
      if (len < 1e-6) continue;
      nx /= len; ny /= len; nz /= len;
      if (Math.abs(nz) > 0.35) continue;
      const mx = grid.centroids[t * 3], my = grid.centroids[t * 3 + 1];
      let dup = false;
      for (let w = 0; w < walls.length; w++) {
        if (Math.hypot(walls[w].x - mx, walls[w].y - my) < 5.0) { dup = true; break; }
      }
      if (!dup) walls.push({ x: mx, y: my, z: mz, nx, ny, nz });
      if (walls.length >= 60) break;
    }

    for (let i = 0; i < walls.length && ties.length < 6; i++) {
      const a = walls[i];
      for (let j = i + 1; j < walls.length; j++) {
        const b = walls[j];
        const dx = b.x - a.x, dy = b.y - a.y;
        const dist = Math.hypot(dx, dy);
        if (dist < opts.windowMinGapMm || dist > opts.windowMaxGapMm) continue;
        // A tie between walls at nearly the same height is a near-horizontal strut, which is not
        // printable (< 45 deg) and fails the printability gate. Keep only ties at 45 deg or steeper.
        const tieLen = Math.hypot(dist, b.z - a.z);
        if (tieLen < 1e-6 || Math.abs(b.z - a.z) / tieLen < Math.SQRT1_2 - 1e-6) continue;
        const ux = dx / dist, uy = dy / dist;
        if (a.nx * ux + a.ny * uy < 0.75) continue;
        if (b.nx * (-ux) + b.ny * (-uy) < 0.75) continue;
        const chk = segmentClearanceCheck(
          grid, a.x, a.y, a.z, b.x, b.y, b.z,
          opts.minClearanceMm, opts.noTouchClearanceMm,
          opts.windowTieDiameterMm * 0.5, 1.8, 1.8
        );
        if (!chk.ok) continue;
        const midX = 0.5 * (a.x + b.x), midY = 0.5 * (a.y + b.y), midZ = 0.5 * (a.z + b.z);
        let near = false;
        for (let k = 0; k < ties.length; k++) {
          if (Math.hypot(ties[k].midX - midX, ties[k].midY - midY, ties[k].midZ - midZ) < 12.0) {
            near = true; break;
          }
        }
        if (near) continue;
        ties.push({
          id: ties.length,
          x0: a.x, y0: a.y, z0: a.z,
          x1: b.x, y1: b.y, z1: b.z,
          midX, midY, midZ,
          lengthMm: dist,
          diameterMm: opts.windowTieDiameterMm,
        });
        break;
      }
    }
  }
  return ties;
}

// ------------------------------------------------------------------ Main Support Generator
// ------------------------------------------------------------------ Z-band self-healing helpers
function normalizeReinforceZBands(raw) {
  if (!Array.isArray(raw)) return [];
  const out = [];
  for (const b of raw) {
    if (!b) continue;
    const z0 = Number(b.zMinMm), z1 = Number(b.zMaxMm);
    if (!Number.isFinite(z0) || !Number.isFinite(z1)) continue;
    out.push({
      zMinMm: Math.min(z0, z1),
      zMaxMm: Math.max(z0, z1),
      gradeBoost: Math.max(0, Math.min(2, Math.round(Number(b.gradeBoost ?? 1)))),
      densityScale: Math.max(1, Math.min(2.5, Number(b.densityScale ?? 1.35))),
    });
  }
  return out;
}


function normalizeAntiRockBands(raw) {
  if (!Array.isArray(raw)) return [];
  const out = [];
  for (const b of raw) {
    if (!b) continue;
    const z1 = Number(b.zMaxMm ?? b.zMm);
    if (!Number.isFinite(z1)) continue;
    const z0 = Number.isFinite(Number(b.zMinMm)) ? Number(b.zMinMm) : 0;
    out.push({
      zMinMm: Math.min(z0, z1),
      zMaxMm: Math.max(z0, z1),
      dirX: Number.isFinite(Number(b.dirX)) ? Number(b.dirX) : null,
      dirY: Number.isFinite(Number(b.dirY)) ? Number(b.dirY) : null,
    });
  }
  return out;
}

/**
 * Anti-rocking outriggers. Hinge rocking depends on the XY spread (rMin) and load eccentricity
 * (dEcc) of the contacts attached at or below the failing layer, not on neck thickness. For each
 * rocking band, add a few stabilizer tips on downward faces at or below the band, preferring the
 * peel-eccentricity (tension) side and the direction that widens the narrow axis of the attached
 * contact footprint. Cosmetic and no-touch faces are never used.
 */
function addAntiRockOutriggers(tips, candidates, bands, grid, opts, bladeEdges = []) {
  const report = { bands: bands.length, addedTips: 0, addedByBand: [] };
  if (!bands.length || !Array.isArray(candidates) || !candidates.length) return report;
  const pos = grid.positions;
  const groundedBlades = (bladeEdges || []).filter((bl) => bl && (bl.feedMode === "raft" || bl.undersideButtress));
  for (const band of bands) {
    const zTop = band.zMaxMm + 0.5;
    const attached = tips.filter((t) => t.z <= zTop && t.z >= 1.0);
    for (const bl of groundedBlades) {
      const ss = bl.spineSamples || [];
      const step = Math.max(1, Math.floor(ss.length / 8));
      for (let i = 0; i < ss.length; i += step) {
        const sp = ss[i];
        const sz = sp.zEdge ?? sp.zTop ?? 0;
        if (sz <= zTop && sz >= 0.5) attached.push({ x: sp.x, y: sp.y, z: sz });
      }
    }
    let added = 0;
    if (attached.length >= 1) {
      let cx = 0, cy = 0;
      for (const t of attached) { cx += t.x; cy += t.y; }
      cx /= attached.length; cy /= attached.length;
      // Covariance of the attached footprint -> minor principal axis.
      let cxx = 0, cyy = 0, cxy = 0;
      for (const t of attached) { const dx = t.x - cx, dy = t.y - cy; cxx += dx * dx; cyy += dy * dy; cxy += dx * dy; }
      const theta = 0.5 * Math.atan2(2 * cxy, cxx - cyy); // major axis angle
      const minor = { x: -Math.sin(theta), y: Math.cos(theta) };
      // If grounded blades + tips already form a wide 2D footprint along the minor axis, skip redundant outriggers.
      let minMinor = Infinity, maxMinor = -Infinity;
      for (const t of attached) {
        const p = (t.x - cx) * minor.x + (t.y - cy) * minor.y;
        if (p < minMinor) minMinor = p;
        if (p > maxMinor) maxMinor = p;
      }
      if (groundedBlades.length > 0 && (maxMinor - minMinor) >= 4.5) {
        report.addedByBand.push(0);
        continue;
      }
      // Tension side: explicit direction if given, otherwise from the contact centroid toward the
      // centroid of the part cross-section around the band (peel load acts over the printed area).
      let tx = band.dirX, ty = band.dirY;
      if (tx === null || ty === null || Math.hypot(tx, ty) < 1e-6) {
        let sx = 0, sy = 0, n = 0;
        const zA = band.zMaxMm - 6, zB = band.zMaxMm + 2;
        for (let i = 0; i + 2 < pos.length; i += 3) {
          const z = pos[i + 2];
          if (z >= zA && z <= zB) { sx += pos[i]; sy += pos[i + 1]; n++; }
        }
        tx = n ? sx / n - cx : 0;
        ty = n ? sy / n - cy : 0;
      }
      const tl = Math.hypot(tx, ty);
      if (tl > 1e-6) { tx /= tl; ty /= tl; } else { tx = 0; ty = 0; }
      const pool = candidates.filter((c) => c.mz <= zTop && c.mz >= 1.2 && c.tag !== CLASS_AESTHETIC && c.tag !== CLASS_NO_TOUCH);
      const cap = 6;
      const minSep = 3.0;
      const chosen = [];
      while (added < cap) {
        let best = null, bestScore = -Infinity;
        for (const c of pool) {
          let tooClose = false;
          for (const t of tips) {
            if (Math.hypot(c.mx - t.x, c.my - t.y, (c.mz - t.z) * 0.7) < minSep) { tooClose = true; break; }
          }
          if (tooClose) continue;
          const dx = c.mx - cx, dy = c.my - cy;
          const alongMinor = Math.abs(dx * minor.x + dy * minor.y);
          const tension = dx * tx + dy * ty;
          // Distance from the nearest attached contact: rewards points that extend the footprint.
          let near = Infinity;
          for (const t of attached) near = Math.min(near, Math.hypot(c.mx - t.x, c.my - t.y));
          for (const t of chosen) near = Math.min(near, Math.hypot(c.mx - t.x, c.my - t.y));
          const score = 1.0 * alongMinor + 0.8 * Math.max(0, tension) + 0.35 * Math.min(near, 20) + (c.score || 0) * 0.05;
          if (score > bestScore) { bestScore = score; best = c; }
        }
        if (!best) break;
        const tp = makeTipObjLocal(tips.length, best, minSep, opts);
        tp.antiRockOutrigger = true;
        tp.zBandReinforced = true;
        tips.push(tp);
        chosen.push(tp);
        attached.push(tp);
        added++;
      }
    }
    report.addedTips += added;
    report.addedByBand.push(added);
  }
  return report;
}

function spacingForCandLocal(c, opts) {
  return c.tag === CLASS_CRITICAL_EDGE ? opts.criticalSpacingMm :
    c.tag === CLASS_AESTHETIC ? opts.aestheticSpacingMm :
    c.tag === CLASS_DIMPLE_ALLOWED ? opts.matingSpacingMm :
    opts.tipSpacingMm;
}

function makeTipObjLocal(id, c, spacing, opts) {
  return {
    id,
    x: c.mx, y: c.my, z: c.mz,
    nx: c.nx, ny: c.ny, nz: c.nz,
    tag: c.tag,
    isIsland: Boolean(c.isIsland),
    source: c.source || "surface_overhang",
    sliceIndex: c.sliceIndex !== undefined ? c.sliceIndex : -1,
    tipDiameterMm:
      c.tag === CLASS_AESTHETIC ? opts.aestheticTipDiameterMm :
      c.tag === CLASS_CRITICAL_EDGE ? opts.criticalTipDiameterMm :
      c.tag === CLASS_DIMPLE_ALLOWED ? opts.dimpleTipDiameterMm :
      opts.tipDiameterMm,
    spacing,
    faceIndex: c.t,
    trunkIds: [],
  };
}

/** Upgrade tip grade (light -> medium -> heavy) for tips inside reinforced Z-bands. */
function applyZBandGradeBoost(tips, bands, opts) {
  const heavyD = Number(opts.heavyTipDiameterMm ?? 0.55);
  const mediumD = Number(opts.mediumTipDiameterMm ?? opts.tipDiameterMm ?? 0.45);
  let upgraded = 0;
  for (const tp of tips) {
    let boost = 0;
    for (const b of bands) if (tp.z >= b.zMinMm && tp.z <= b.zMaxMm) boost = Math.max(boost, b.gradeBoost);
    if (!boost) continue;
    if (tp.tag === CLASS_AESTHETIC || tp.tag === CLASS_DIMPLE_ALLOWED) continue;
    const before = tp.tipGrade || "medium";
    let g = before;
    for (let k = 0; k < boost; k++) g = g === "light" ? "medium" : "heavy";
    if (g === before) continue;
    tp.tipGrade = g;
    const target = g === "heavy" ? heavyD : mediumD;
    tp.tipDiameterMm = Math.max(Number(tp.tipDiameterMm) || 0, target);
    tp.zBandReinforced = true;
    upgraded++;
  }
  return upgraded;
}

// ------------------------------------------------------------------ Cosmetic-face avoidance
// Strict rule: no normal overhang / grid tip on CLASS_AESTHETIC or CLASS_NO_TOUCH faces.
// Island anchors on aesthetic faces move to the nearest non-cosmetic downward triangle of the
// same connected downward-surface patch when one exists. Only when that whole patch is
// cosmetic-tagged does a true island keep ONE minimal light fallback tip (cosmeticFallback).
function buildDownwardPatchIndex(grid) {
  const { positions, tags, nTris } = grid;
  const nzOf = new Float32Array(nTris);
  const down = new Uint8Array(nTris);
  for (let t = 0; t < nTris; t++) {
    const b = t * 9;
    const ux = positions[b + 3] - positions[b], uy = positions[b + 4] - positions[b + 1], uz = positions[b + 5] - positions[b + 2];
    const vx = positions[b + 6] - positions[b], vy = positions[b + 7] - positions[b + 1], vz = positions[b + 8] - positions[b + 2];
    const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const len = Math.hypot(nx, ny, nz);
    nzOf[t] = len > 1e-9 ? nz / len : 0;
    down[t] = nzOf[t] <= -0.15 ? 1 : 0;
  }
  const edgeMap = new Map();
  const vk = (o) => Math.round(positions[o] * 200) + "," + Math.round(positions[o + 1] * 200) + "," + Math.round(positions[o + 2] * 200);
  for (let t = 0; t < nTris; t++) {
    if (!down[t]) continue;
    const b = t * 9;
    const k = [vk(b), vk(b + 3), vk(b + 6)];
    for (let e = 0; e < 3; e++) {
      const a = k[e], c = k[(e + 1) % 3];
      const key = a < c ? a + "|" + c : c + "|" + a;
      let arr = edgeMap.get(key);
      if (!arr) { arr = []; edgeMap.set(key, arr); }
      arr.push(t);
    }
  }
  const patch = new Int32Array(nTris).fill(-1);
  let nPatch = 0;
  for (let t = 0; t < nTris; t++) {
    if (!down[t] || patch[t] >= 0) continue;
    const id = nPatch++;
    const stack = [t];
    patch[t] = id;
    while (stack.length) {
      const cur = stack.pop();
      const b = cur * 9;
      const k = [vk(b), vk(b + 3), vk(b + 6)];
      for (let e = 0; e < 3; e++) {
        const a = k[e], c = k[(e + 1) % 3];
        const key = a < c ? a + "|" + c : c + "|" + a;
        for (const nb of edgeMap.get(key) || []) {
          if (patch[nb] < 0) { patch[nb] = id; stack.push(nb); }
        }
      }
    }
  }
  return { patch, nzOf, down, nPatch };
}

function applyCosmeticAvoidance(tips, grid, opts) {
  const tags = grid.tags;
  const out = { tips, avoided: 0, fallback: 0, relocated: 0 };
  if (!tags) return out;
  const tagOf = (tp) => (tp.faceIndex >= 0 && tp.faceIndex < tags.length ? tags[tp.faceIndex] : tp.tag);
  const isCosmetic = (tg) => tg === CLASS_AESTHETIC || tg === CLASS_NO_TOUCH;
  const kept = [];
  const islandCosmetic = [];
  for (const tp of tips) {
    const tg = tagOf(tp);
    if (!isCosmetic(tg) && !isCosmetic(tp.tag)) { kept.push(tp); continue; }
    const island = Boolean(tp.isIsland) || tp.source === "mesh_minima" || tp.source === "slice_island";
    if (tg === CLASS_NO_TOUCH || tp.tag === CLASS_NO_TOUCH || !island) {
      out.avoided++;
      continue;
    }
    islandCosmetic.push(tp);
  }
  if (!islandCosmetic.length) {
    out.tips = kept;
    return out;
  }
  const idx = buildDownwardPatchIndex(grid);
  const { positions, nTris } = grid;
  const patchHasNonCosmetic = new Uint8Array(idx.nPatch);
  for (let t = 0; t < nTris; t++) {
    const p = idx.patch[t];
    if (p < 0) continue;
    if (!isCosmetic(tags[t])) patchHasNonCosmetic[p] = 1;
  }
  const fallbackByPatch = new Map();
  for (const tp of islandCosmetic) {
    const fi = tp.faceIndex;
    const p = fi >= 0 && fi < nTris ? idx.patch[fi] : -1;
    if (p >= 0 && patchHasNonCosmetic[p]) {
      // Relocate to the nearest non-cosmetic downward triangle in the same patch.
      let best = -1, bestD = Infinity;
      for (let t = 0; t < nTris; t++) {
        if (idx.patch[t] !== p || isCosmetic(tags[t])) continue;
        const b = t * 9;
        const mx = (positions[b] + positions[b + 3] + positions[b + 6]) / 3;
        const my = (positions[b + 1] + positions[b + 4] + positions[b + 7]) / 3;
        const mz = (positions[b + 2] + positions[b + 5] + positions[b + 8]) / 3;
        const d = Math.hypot(mx - tp.x, my - tp.y, mz - tp.z);
        if (d < bestD) { bestD = d; best = t; }
      }
      if (best >= 0) {
        const b = best * 9;
        const nx = (positions[b] + positions[b + 3] + positions[b + 6]) / 3;
        const ny = (positions[b + 1] + positions[b + 4] + positions[b + 7]) / 3;
        const nzp = (positions[b + 2] + positions[b + 5] + positions[b + 8]) / 3;
        const clash = kept.some((k) => Math.hypot(k.x - nx, k.y - ny, (k.z - nzp) * 0.7) < 1.0);
        out.avoided++;
        if (clash) continue;
        tp.x = nx; tp.y = ny; tp.z = nzp;
        tp.faceIndex = best;
        tp.tag = tags[best];
        tp.nz = idx.nzOf[best];
        tp.cosmeticRelocated = true;
        out.relocated++;
        kept.push(tp);
        continue;
      }
    }
    const key = p >= 0 ? "p" + p : "t" + tp.id;
    const prev = fallbackByPatch.get(key);
    if (prev) { out.avoided++; continue; }
    fallbackByPatch.set(key, tp);
  }
  for (const tp of fallbackByPatch.values()) {
    tp.cosmeticFallback = true;
    tp.tipGrade = "light";
    tp.tipDiameterMm = Number(opts.aestheticTipDiameterMm ?? 0.30);
    out.fallback++;
    kept.push(tp);
  }
  out.tips = kept;
  return out;
}

export function createSupportMeshBuilder(initialTris = 4096) {
  return new MeshBuilder(initialTris);
}

export function generateSupports(partMesh, userOptions = {}) {
  const t0 = now();
  const positions = partMesh instanceof Float32Array ? partMesh : (partMesh.positions || partMesh.verts);
  if (!positions || !positions.length) {
    throw new Error("generateSupports requires a non-empty triangle positions Float32Array");
  }
  const tags = userOptions.tags || (partMesh instanceof Float32Array ? null : (partMesh.tags || null));

  const explicitTrunkDiam = userOptions && userOptions.trunkDiameterMm !== undefined && userOptions.trunkDiameterMm !== null;
  const requestedStyle = normalizeSupportStyle(userOptions.supportStyle ?? DEFAULT_SUPPORT_OPTIONS.supportStyle);
  const baseOpts = {
    ...DEFAULT_SUPPORT_OPTIONS,
    ...userOptions,
    supportStyle: requestedStyle,
    plateBounds: { ...DEFAULT_SUPPORT_OPTIONS.plateBounds, ...(userOptions.plateBounds || {}) },
  };

  const poseCache = userOptions._poseCache || null;
  const grid = (poseCache && poseCache.grid) ? poseCache.grid : buildPartSpatialGrid(positions, tags, 3.0);
  if (poseCache && !poseCache.grid) poseCache.grid = grid;

  // Resolve geometry-driven support style before placing tips, blades, and pillars.
  const precomputedBladeRuns = requestedStyle === "dynamic"
    ? ((poseCache && poseCache.bladeRuns) || detectBladeRuns(grid, baseOpts, pointMinDistToGrid))
    : ((poseCache && poseCache.bladeRuns) ? poseCache.bladeRuns : null);
  if (poseCache && precomputedBladeRuns && !poseCache.bladeRuns) poseCache.bladeRuns = precomputedBladeRuns;
  const styleResolution = resolveSupportStyle(requestedStyle, grid, baseOpts, precomputedBladeRuns || []);
  const styleOverrides = getStylePresetOverrides(styleResolution.resolvedStyle);

  const opts = {
    ...DEFAULT_SUPPORT_OPTIONS,
    ...styleOverrides,
    ...userOptions,
    supportStyle: styleResolution.requestedStyle,
    requestedStyle: styleResolution.requestedStyle,
    resolvedStyle: styleResolution.resolvedStyle,
    styleReason: styleResolution.styleReason,
    autoGradePillarDiameters: userOptions && userOptions.autoGradePillarDiameters !== undefined
      ? Boolean(userOptions.autoGradePillarDiameters)
      : !explicitTrunkDiam,
    plateBounds: { ...DEFAULT_SUPPORT_OPTIONS.plateBounds, ...(userOptions.plateBounds || {}) },
  };
  if (opts.suppressAutoBlades && (userOptions.bladeMode === undefined || userOptions.bladeMode === "auto")) {
    opts.bladeMode = "off";
    opts.enableDashedBlades = false;
  }
  const pb = opts.plateBounds;

  // 1. Detect candidate contacts and lowest-edge dashed blades
  const { tips, bladeEdges, sliceMeta, reinforcementCandidates } = detectContactsAndLowestEdges(grid, opts, precomputedBladeRuns);

  // 1a-heal. Optional Z-band self-healing: add local redundant tip density (tighter pitch) only
  // inside the requested failing Z-bands, reusing overhang candidates the base spacing skipped.
  const reinforceZBands = normalizeReinforceZBands(opts.reinforceZBands);
  const zBandReinforcement = { bands: reinforceZBands, addedTips: 0, upgradedTips: 0, addedByBand: [] };
  if (reinforceZBands.length && Array.isArray(reinforcementCandidates)) {
    for (const band of reinforceZBands) {
      let added = 0;
      if (!(band.densityScale > 1.0001)) { zBandReinforcement.addedByBand.push(0); continue; }
      const inBand = reinforcementCandidates
        .filter((c) => c.mz >= band.zMinMm && c.mz <= band.zMaxMm)
        .sort((a, b) => (b.score - a.score) || (a.mz - b.mz) || (a.mx - b.mx) || (a.my - b.my));
      const baseInBand = tips.filter((t) => t.z >= band.zMinMm && t.z <= band.zMaxMm).length;
      const addCap = Math.max(2, Math.ceil(baseInBand * (band.densityScale - 1) * 1.5));
      for (const c of inBand) {
        if (added >= addCap || tips.length >= opts.maxTips + 80) break;
        if (c.tag === CLASS_AESTHETIC) continue;
        const tight = Math.max(1.4, spacingForCandLocal(c, opts) / band.densityScale);
        let tooClose = false;
        for (let j = 0; j < tips.length; j++) {
          const tp = tips[j];
          const d = Math.hypot(c.mx - tp.x, c.my - tp.y, (c.mz - tp.z) * 0.7);
          if (d < tight) { tooClose = true; break; }
        }
        if (tooClose) continue;
        const tp = makeTipObjLocal(tips.length, c, tight, opts);
        tp.zBandReinforced = true;
        tips.push(tp);
        added++;
      }
      zBandReinforcement.addedTips += added;
      zBandReinforcement.addedByBand.push(added);
    }
  }

  // 1a-rock. Optional anti-rocking outriggers: stabilizer tips at or below a hinge-rocking band
  // that widen the attached contact footprint and pull its centroid toward the peel load.
  const antiRockBands = normalizeAntiRockBands(opts.antiRockBands);
  const antiRockOutriggers = antiRockBands.length ? addAntiRockOutriggers(tips, reinforcementCandidates, antiRockBands, grid, opts, bladeEdges) : null;

  // 1a-seed. Slice-verified island closure: the optimizer's island-closing pass re-slices the
  // part plus supports and passes any floating island starts back as seedIslands. Add one
  // hard-required island tip at each seed that no existing tip already covers, so the island
  // gets its own attached support. No-touch faces are never seeded; cosmetic faces only when
  // allowAestheticIslandSeeds is set by the caller.
  const seedIslands = Array.isArray(opts.seedIslands) ? opts.seedIslands : [];
  const seededIslands = { requested: seedIslands.length, addedTips: 0, skippedCovered: 0, skippedProtected: 0 };
  for (let i = 0; i < seedIslands.length; i++) {
    const isl = seedIslands[i];
    if (!isl || !Number.isFinite(isl.x) || !Number.isFinite(isl.y) || !Number.isFinite(isl.z) || isl.z < 1.2) continue;
    if (pointMinDistToGrid(grid, isl.x, isl.y, isl.z, 0.6, CLASS_NO_TOUCH) < 0.35) { seededIslands.skippedProtected++; continue; }
    if (!opts.allowAestheticIslandSeeds && pointMinDistToGrid(grid, isl.x, isl.y, isl.z, 0.6, CLASS_AESTHETIC) < 0.35) { seededIslands.skippedProtected++; continue; }
    let covered = false;
    for (let j = 0; j < tips.length; j++) {
      const tp = tips[j];
      // A tip only covers the seed if it sits at essentially the same height (same island start).
      if (Math.abs(tp.z - isl.z) <= 0.35 && Math.hypot(tp.x - isl.x, tp.y - isl.y) <= 1.0) { covered = true; break; }
    }
    if (covered) { seededIslands.skippedCovered++; continue; }
    const tp = {
      id: tips.length,
      x: isl.x, y: isl.y, z: isl.z,
      nx: 0, ny: 0, nz: -1,
      tag: CLASS_CRITICAL_EDGE,
      isIsland: true,
      source: "slice_island",
      sliceIndex: -1,
      tipDiameterMm: Math.max(0.30, Number(opts.criticalTipDiameterMm ?? 0.48)),
      spacing: 1.2,
      faceIndex: -1,
      trunkIds: [],
      seededIsland: true,
    };
    tips.push(tp);
    seededIslands.addedTips++;
  }

  // 1a-cosmetic. Strict cosmetic-face avoidance (aesthetic / no-touch), with a single minimal
  // light fallback only for a true island whose whole downward patch is cosmetic-tagged.
  const cosmetic = applyCosmeticAvoidance(tips, grid, opts);
  if (cosmetic.tips !== tips) {
    tips.length = 0;
    for (const tp of cosmetic.tips) tips.push(tp);
  }
  // 1a-contact-guard. General surface-contact verification: never emit a tip floating in thin air.
  {
    const maxTipSurfaceDistMm = Number(opts.maxTipSurfaceDistMm ?? 0.25);
    let keptN = 0;
    for (let i = 0; i < tips.length; i++) {
      const tp = tips[i];
      const dSurf = pointMinDistToGrid(grid, tp.x, tp.y, tp.z, maxTipSurfaceDistMm + 0.15, -1);
      if (dSurf <= maxTipSurfaceDistMm) {
        tp.id = keptN;
        tips[keptN++] = tp;
      }
    }
    tips.length = keptN;
  }

  // 1b. Grade tips (heavy/medium/light), align row/column order, and assign non-overlapping local bays
  const tipGradeCounts = gradeAndAlignTips(tips, grid.bounds, opts);
  if (reinforceZBands.length) {
    zBandReinforcement.upgradedTips = applyZBandGradeBoost(tips, reinforceZBands, opts);
  }
  for (const tp of tips) {
    if (!tp.cosmeticFallback) continue;
    tp.tipGrade = "light";
    tp.tipDiameterMm = Number(opts.aestheticTipDiameterMm ?? 0.30);
  }
  tips.sort((a, b) => (a.rowIndex - b.rowIndex) || (a.colIndex - b.colIndex) || (a.z - b.z) || (a.x - b.x) || (a.y - b.y));
  for (let i = 0; i < tips.length; i++) tips[i].id = i;
  const globalLattice = createGlobalLattice(grid.bounds, opts);
  const bays = partitionTipsIntoBays(tips, grid.bounds, { ...opts, lattice: globalLattice });

  // 2. Plan subflush recessed dimples STRICTLY on Mating / Dimple faces
  const dimplePlan = planSubflushDimples(grid, tips, opts);
  const dimpleReconciled = reconcileDimpleCarving(positions, tags, tips, dimplePlan.dimples, dimplePlan.skipped);
  const dimples = dimpleReconciled.dimples;
  const skippedDimples = dimpleReconciled.skipped;
  const raftZTopPre = opts.enableSplitRafts ? opts.raftThicknessMm : 0.0;
  const minAttachZPre = raftZTopPre + 1.0;
  for (let i = 0; i < tips.length; i++) {
    const tp = tips[i];
    let neckDrop = Math.min(2.2, Math.max(1.0, tp.z * 0.35));
    const isHardIsland = tp.source === "mesh_minima" || tp.source === "slice_island";
    if (isHardIsland && tp.z - neckDrop < minAttachZPre + 2.0) {
      neckDrop = Math.max(0.55, Math.min(neckDrop, tp.z - (minAttachZPre + 2.0)));
    }
    const nLen = Math.hypot(tp.nx * 0.25, tp.ny * 0.25, -1.0);
    tp.neckX = tp.x + (tp.nx * 0.25 / nLen) * neckDrop;
    tp.neckY = tp.y + (tp.ny * 0.25 / nLen) * neckDrop;
    tp.neckZ = Math.max(raftZTopPre + 1.1, tp.z - (1.0 / nLen) * neckDrop);
  }

  // 3. Cluster tips into compact spatial regions (<= MAX_BRANCH_FANOUT tips per cluster)
  const clusterRad = Math.min(opts.clusterRadiusMm, 14.0);
  const clusters = [];
  for (let i = 0; i < tips.length; i++) {
    const tp = tips[i];
    let bestC = null, bestD = clusterRad;
    for (let c = 0; c < clusters.length; c++) {
      const cl = clusters[c];
      const d = Math.hypot(tp.x - cl.cx, tp.y - cl.cy, (tp.z - cl.cz) * 0.6);
      if (d < bestD && cl.tips.length < MAX_BRANCH_FANOUT) { bestD = d; bestC = cl; }
    }
    if (bestC) {
      bestC.tips.push(tp);
      const n = bestC.tips.length;
      bestC.cx += (tp.x - bestC.cx) / n;
      bestC.cy += (tp.y - bestC.cy) / n;
      bestC.cz += (tp.z - bestC.cz) / n;
      if (tp.neckZ < bestC.minNeckZ) bestC.minNeckZ = tp.neckZ;
      if (tp.neckZ > bestC.maxNeckZ) bestC.maxNeckZ = tp.neckZ;
    } else {
      clusters.push({
        id: clusters.length,
        cx: tp.x, cy: tp.y, cz: tp.z,
        minNeckZ: tp.neckZ, maxNeckZ: tp.neckZ,
        tips: [tp],
        trunkIds: [],
      });
    }
  }

  // 4. Route redundant multi-trunk trees with >= 45 deg trunks & branches and <= 4 fan-out per trunk
  let roots = [];
  let trunks = [];
  let branches = [];
  const partCenterX = 0.5 * (grid.bounds.minX + grid.bounds.maxX);
  const partCenterY = 0.5 * (grid.bounds.minY + grid.bounds.maxY);

  const wantTrunks = opts.enableRedundantTrees ? Math.max(2, opts.minTrunksPerCluster) : 1;
  const autoGrade = opts.autoGradePillarDiameters !== false;
  const baseCheckTrunkD = autoGrade ? Number(opts.shortPillarDiameterMm ?? 1.20) : opts.trunkDiameterMm;
  const trunkR = baseCheckTrunkD * 0.5;
  const branchR = opts.branchDiameterMm * 0.5;
  const neckR = opts.neckDiameterMm * 0.5;
  const maxBranchSpanMm = Math.max(4.0, Number(opts.maxBranchSpanMm ?? 10.0));
  const maxBranchLatMm = Math.max(1.5, Math.min(Number(opts.maxBranchLateralMm ?? 6.8), (maxBranchSpanMm - 0.1) / Math.sqrt(1 + TARGET_GEN_TAN * TARGET_GEN_TAN)));
  const raftZTop = opts.enableSplitRafts ? opts.raftThicknessMm : 0.0;
  const rootZ0 = opts.enableSplitRafts ? Math.max(0.55, opts.raftThicknessMm * 0.65) : 0.0;
  const minAttachZ = raftZTop + 1.0;

  function tryCandidateTrunk(hubX, hubY, hubZ, rx, ry, bay = null, row = -1, col = -1, isHalfPitch = false, gx = undefined, gy = undefined) {
    const cx = rx, cy = ry;
    const pad = opts.raftMarginMm + 1.0;
    if (cx < pb.minX + pad || cx > pb.maxX - pad || cy < pb.minY + pad || cy > pb.maxY - pad) {
      return null;
    }
    if (bay) {
      const ib = bay.innerBounds;
      if (cx < ib.minX - 1e-3 || cx > ib.maxX + 1e-3 || cy < ib.minY - 1e-3 || cy > ib.maxY + 1e-3) {
        return null;
      }
    }
    // Keep trunk strictly vertical: hub XY matches root XY exactly (90 deg elevation)
    const zTop = Math.max(minAttachZ + 0.5, hubZ);
    const checkD = autoGrade
      ? computePillarDiameterMm(Math.max(0.1, zTop - rootZ0), opts, { loadCount: MAX_BRANCH_FANOUT, hasHeavy: true })
      : opts.trunkDiameterMm;
    const chk = segmentClearanceCheck(
      grid, cx, cy, rootZ0, cx, cy, zTop,
      opts.minClearanceMm, opts.noTouchClearanceMm, checkD * 0.5, 0, 0
    );
    if (!chk.ok) return null;
    return {
      rx: cx,
      ry: cy,
      elbow: null,
      hubX: cx,
      hubY: cy,
      hubZ: zTop,
      minClear: chk.minDist,
      bayId: bay ? bay.id : -1,
      pillarRow: row,
      pillarCol: col,
      isHalfPitch: Boolean(isHalfPitch),
      gx,
      gy,
      isVertical: true,
    };
  }

    function addTrunkFromCandidate(ch, clusterId) {
    const rootId = roots.length;
    const bayId = ch.bayId !== undefined ? ch.bayId : -1;
    roots.push({
      id: rootId,
      x: ch.rx,
      y: ch.ry,
      z: 0,
      clusterId,
      bayId,
      pillarRow: ch.pillarRow !== undefined ? ch.pillarRow : -1,
      pillarCol: ch.pillarCol !== undefined ? ch.pillarCol : -1,
      isHalfPitch: Boolean(ch.isHalfPitch),
      gx: ch.gx,
      gy: ch.gy,
    });
    const trunkId = trunks.length;
    const segments = [
      { x0: ch.rx, y0: ch.ry, z0: rootZ0, x1: ch.hubX, y1: ch.hubY, z1: ch.hubZ },
    ];
    const tr = {
      id: trunkId,
      rootId,
      clusterId,
      bayId,
      pillarRow: ch.pillarRow !== undefined ? ch.pillarRow : -1,
      pillarCol: ch.pillarCol !== undefined ? ch.pillarCol : -1,
      isHalfPitch: Boolean(ch.isHalfPitch),
      gx: ch.gx,
      gy: ch.gy,
      isVertical: true,
      rootX: ch.rx, rootY: ch.ry,
      hubX: ch.hubX, hubY: ch.hubY, hubZ: ch.hubZ,
      diameterMm: autoGrade
        ? computePillarDiameterMm(Math.max(0.1, ch.hubZ - rootZ0), opts, { loadCount: 1, hasHeavy: false })
        : opts.trunkDiameterMm,
      segments,
    };
    trunks.push(tr);
    return tr;
  }

  const trunkTipSets = new Map();
  const getFanout = (tid) => {
    const s = trunkTipSets.get(tid);
    return s ? s.size : 0;
  };
  const recordTipOnTrunk = (tid, tipId) => {
    let s = trunkTipSets.get(tid);
    if (!s) { s = new Set(); trunkTipSets.set(tid, s); }
    s.add(tipId);
  };

  function tryConnectTipToTrunk(tp, tr) {
    if (getFanout(tr.id) >= MAX_BRANCH_FANOUT) return false;
    if (tp.trunkIds.includes(tr.id)) return false;

    const lat = Math.hypot(tr.rootX - tp.neckX, tr.rootY - tp.neckY);
    if (lat > maxBranchLatMm + 0.05) return false;

    let att = findSteepAttachmentOnTrunk(tr, tp.neckX, tp.neckY, tp.neckZ, minAttachZ, TARGET_GEN_TAN);
    let extendedToZ = null;

    if (att) {
      const segLen = Math.hypot(tp.neckX - att.x, tp.neckY - att.y, tp.neckZ - att.z);
      if (segLen > maxBranchSpanMm) att = null;
    }

    // If vertical pillar is close in XY but ends too low, extend pillar straight up instead of shooting a long branch
    if (!att && tr.isVertical) {
      const maxExtZ = tp.neckZ - Math.max(0.8, lat * TARGET_GEN_TAN);
      if (maxExtZ > tr.hubZ + 0.15 && maxExtZ >= minAttachZ) {
        const dzSpanCap = Math.sqrt(Math.max(0.25, maxBranchSpanMm * maxBranchSpanMm - lat * lat));
        const targetZ = Math.max(tr.hubZ + 0.18, Math.min(maxExtZ, tp.neckZ - Math.max(0.8, Math.min(dzSpanCap - 0.15, lat * TARGET_GEN_TAN))));
        const lenTry = Math.hypot(tp.neckX - tr.rootX, tp.neckY - tr.rootY, tp.neckZ - targetZ);
        if (lenTry <= maxBranchSpanMm && segmentElevationDeg(tr.rootX, tr.rootY, targetZ, tp.neckX, tp.neckY, tp.neckZ, true) >= 46.5) {
          const extD = autoGrade ? computePillarDiameterMm(Math.max(0.1, targetZ - rootZ0), opts, { loadCount: MAX_BRANCH_FANOUT, hasHeavy: true }) : tr.diameterMm;
          const extChk = segmentClearanceCheck(grid, tr.rootX, tr.rootY, tr.hubZ, tr.rootX, tr.rootY, targetZ, opts.minClearanceMm, opts.noTouchClearanceMm, extD * 0.5, 0, 0);
          if (extChk.ok) {
            att = { x: tr.rootX, y: tr.rootY, z: targetZ };
            extendedToZ = targetZ;
          }
        }
      }
    }

    if (!att) return false;

    const commitExtension = () => {
      if (extendedToZ === null) return;
      const last = tr.segments[tr.segments.length - 1];
      tr.segments.push({ x0: last.x1, y0: last.y1, z0: last.z1, x1: tr.rootX, y1: tr.rootY, z1: extendedToZ });
      tr.hubX = tr.rootX;
      tr.hubY = tr.rootY;
      tr.hubZ = extendedToZ;
    };

    const brR0 = Math.min(branchR, Number(tr.diameterMm || baseCheckTrunkD) * 0.45);
    const brR1 = Math.min(neckR, brR0);

    const chk = segmentClearanceCheck(
      grid, att.x, att.y, att.z, tp.neckX, tp.neckY, tp.neckZ,
      opts.minClearanceMm, opts.noTouchClearanceMm, brR0, 0, 1.4
    );
    if (chk.ok) {
      commitExtension();
      branches.push({
        id: branches.length,
        trunkId: tr.id,
        tipId: tp.id,
        x0: att.x, y0: att.y, z0: att.z,
        x1: tp.neckX, y1: tp.neckY, z1: tp.neckZ,
        r0: brR0,
        r1: brR1,
      });
      tp.trunkIds.push(tr.id);
      recordTipOnTrunk(tr.id, tp.id);
      return true;
    }

    // Steep rising 2-segment elbow bypass (both segments >= 46.5 deg AND <= maxBranchSpanMm)
    const mxBase = 0.5 * (att.x + tp.neckX);
    const myBase = 0.5 * (att.y + tp.neckY);
    const mz = 0.5 * (att.z + tp.neckZ);
    const dx = tp.neckX - att.x, dy = tp.neckY - att.y;
    const dLen = Math.hypot(dx, dy) || 1;
    const px = -dy / dLen, py = dx / dLen;
    for (const side of [1, -1]) {
      const mx = mxBase + px * side * 2.0;
      const my = myBase + py * side * 2.0;
      const l1 = Math.hypot(mx - att.x, my - att.y, mz - att.z);
      const l2 = Math.hypot(tp.neckX - mx, tp.neckY - my, tp.neckZ - mz);
      if (l1 > maxBranchSpanMm || l2 > maxBranchSpanMm) continue;
      if (
        segmentElevationDeg(att.x, att.y, att.z, mx, my, mz, true) < 46.5 ||
        segmentElevationDeg(mx, my, mz, tp.neckX, tp.neckY, tp.neckZ, true) < 46.5
      ) continue;
      const c1 = segmentClearanceCheck(grid, att.x, att.y, att.z, mx, my, mz, opts.minClearanceMm, opts.noTouchClearanceMm, brR0, 0, 0);
      if (!c1.ok) continue;
      const c2 = segmentClearanceCheck(grid, mx, my, mz, tp.neckX, tp.neckY, tp.neckZ, opts.minClearanceMm, opts.noTouchClearanceMm, brR0, 0, 1.6);
      if (c2.ok) {
        commitExtension();
        branches.push({
          id: branches.length, trunkId: tr.id, tipId: tp.id,
          x0: att.x, y0: att.y, z0: att.z,
          x1: mx, y1: my, z1: mz,
          r0: brR0, r1: brR0 * 0.9,
        });
        branches.push({
          id: branches.length, trunkId: tr.id, tipId: tp.id,
          x0: mx, y0: my, z0: mz,
          x1: tp.neckX, y1: tp.neckY, z1: tp.neckZ,
          r0: brR0 * 0.9, r1: brR1,
        });
        tp.trunkIds.push(tr.id);
        recordTipOnTrunk(tr.id, tp.id);
        return true;
      }
    }
    return false;
  }

  // Organize vertical backbone pillars in deterministic orthogonal rows strictly inside each bay.
  // Zero index-based angle offsets or jitter; every active bay gets >= 2 separated vertical pillars.
  const minBayPillars = Math.max(2, Number(opts.minPillarsPerBay || 2), wantTrunks);
  const baySpacing = Math.max(4.0, Number(opts.latticePitchMm || opts.pillarSpacingMm || 6.0));
  const baySepMin = Math.max(3.5, Math.min(opts.rootSeparationMm * 0.5, globalLattice.pitch - 0.1));
  const allowHalfPitch = opts.allowHalfPitchFallback !== false;

  for (let bi = 0; bi < bays.length; bi++) {
    const bay = bays[bi];
    const bayTips = bay.tipIds.map((id) => tips[id]).filter(Boolean);
    if (!bayTips.length) continue;

    // Sort bay tips cleanly in row/column order (deterministic)
    bayTips.sort((a, b) => (a.rowIndex - b.rowIndex) || (a.colIndex - b.colIndex) || (a.z - b.z) || (a.x - b.x) || (a.y - b.y));
    const maxHubZ = Math.max(minAttachZ + 1.2, ...bayTips.map((t) => t.neckZ - 1.2));

    // Step A: Build global XY lattice nodes belonging to this bay
    const latticeNodes = buildBayPillarGrid(bay, baySpacing);
    const halfPitchNodes = allowHalfPitch ? buildBayHalfPitchSubGrid(bay) : [];
    const validGrid = [];
    for (let li = 0; li < latticeNodes.length; li++) {
      const pt = latticeNodes[li];
      let reachCount = 0;
      let distSum = 0;
      for (let ti = 0; ti < bayTips.length; ti++) {
        const tp = bayTips[ti];
        const d = Math.hypot(pt.x - tp.neckX, pt.y - tp.neckY);
        distSum += d;
        const maxR = Math.max(0.5, (tp.neckZ - minAttachZ) / TARGET_GEN_TAN);
        if (d <= maxR) reachCount++;
      }
      const cand = tryCandidateTrunk(pt.x, pt.y, maxHubZ, pt.x, pt.y, bay, pt.row, pt.col, false, pt.gx, pt.gy);
      if (cand) validGrid.push({ cand, reachCount, distAvg: distSum / bayTips.length });
    }

    // Prioritize full-pitch lattice nodes covering the most tips, then closest average distance (direct paths)
    validGrid.sort((a, b) =>
      (b.reachCount - a.reachCount) ||
      (a.distAvg - b.distAvg) ||
      (a.cand.pillarRow - b.cand.pillarRow) ||
      (a.cand.pillarCol - b.cand.pillarCol)
    );

    // Choose initial separated vertical pillars on the global lattice (need enough for <=4 fan-out per pillar)
    const needPillars = Math.max(minBayPillars, Math.ceil((bayTips.length * wantTrunks) / MAX_BRANCH_FANOUT));
    const bayTrunks = [];
    for (let i = 0; i < validGrid.length && bayTrunks.length < needPillars; i++) {
      const c = validGrid[i].cand;
      let farEnough = true;
      for (let j = 0; j < bayTrunks.length; j++) {
        if (Math.hypot(c.rx - bayTrunks[j].rootX, c.ry - bayTrunks[j].rootY) < baySepMin) {
          farEnough = false; break;
        }
      }
      if (farEnough) {
        const tr = addTrunkFromCandidate(c, bay.id);
        bayTrunks.push(tr);
      }
    }

    // Step B: Route short, steep (>= 45 deg, or direct vertical 90 deg) legs strictly inside this bay.
    // Prioritize closest clear lattice column straight under the tip first, zero crossings, 0 cross-bay links.
    const maxBranchLat = maxBranchLatMm;
    const bayBranchStart = branches.length;
    const countCrossingsForCandidate = (tp, tr) => {
      const seg = { x0: tr.rootX, y0: tr.rootY, x1: tp.neckX, y1: tp.neckY };
      let hits = 0;
      for (let k = bayBranchStart; k < branches.length; k++) {
        const eb = branches[k];
        if (eb.tipId === tp.id || eb.trunkId === tr.id) continue;
        if (segmentsCross2D(seg, eb)) hits++;
      }
      return hits;
    };

    for (let ti = 0; ti < bayTips.length; ti++) {
      const tp = bayTips[ti];
      const legalConeR = Math.max(0.5, (tp.neckZ - minAttachZ) / TARGET_GEN_TAN);
      const shortR = Math.min(maxBranchLat, legalConeR);

      // Rank existing bay pillars: within short reach, zero crossings first, closest lateral dist (direct path) first
      const ranked = bayTrunks
        .filter((tr) => getFanout(tr.id) < MAX_BRANCH_FANOUT && !tp.trunkIds.includes(tr.id))
        .map((tr) => {
          const dxy = Math.hypot(tr.rootX - tp.neckX, tr.rootY - tp.neckY);
          const crossings = dxy <= shortR + 0.5 ? countCrossingsForCandidate(tp, tr) : 99;
          return { tr, dxy, crossings, shortOk: dxy <= shortR };
        })
        .sort((a, b) =>
          (a.shortOk === b.shortOk ? 0 : (a.shortOk ? -1 : 1)) ||
          (a.crossings - b.crossings) ||
          (a.dxy - b.dxy)
        );

      // First pass: strictly short, zero-crossing legs from existing bay lattice pillars
      for (let pi = 0; pi < ranked.length && tp.trunkIds.length < wantTrunks; pi++) {
        if (!ranked[pi].shortOk || ranked[pi].crossings > 0) continue;
        tryConnectTipToTrunk(tp, ranked[pi].tr);
      }

      // Second pass: add/reuse snapped global lattice nodes inside this bay (full-pitch FIRST, then half-pitch fallback).
      // Zero arbitrary off-grid radial offsets.
      if (tp.trunkIds.length < wantTrunks) {
        const nodeTiers = allowHalfPitch ? [latticeNodes, halfPitchNodes] : [latticeNodes];
        for (let tierIdx = 0; tierIdx < nodeTiers.length && tp.trunkIds.length < wantTrunks; tierIdx++) {
          const tierCandidates = nodeTiers[tierIdx]
            .map((pt) => ({ pt, lat: Math.hypot(pt.x - tp.neckX, pt.y - tp.neckY) }))
            .filter((item) => item.lat <= shortR + 0.05)
            .sort((a, b) => (a.lat - b.lat) || (a.pt.y - b.pt.y) || (a.pt.x - b.pt.x));

          for (let passNo = 0; passNo < 2 && tp.trunkIds.length < wantTrunks; passNo++) {
            const allowCrossing = passNo === 1;
            for (let oi = 0; oi < tierCandidates.length && tp.trunkIds.length < wantTrunks; oi++) {
              const { pt, lat } = tierCandidates[oi];
              const rx = pt.x;
              const ry = pt.y;

              // Check if this exact lattice node already hosts a bay pillar we can reuse
              let spotTaken = false;
              for (let j = 0; j < bayTrunks.length; j++) {
                const ex = bayTrunks[j];
                if (Math.hypot(rx - ex.rootX, ry - ex.rootY) < 0.6) {
                  spotTaken = true;
                  if (!tp.trunkIds.includes(ex.id) && getFanout(ex.id) < MAX_BRANCH_FANOUT) {
                    if (allowCrossing || countCrossingsForCandidate(tp, ex) === 0) {
                      tryConnectTipToTrunk(tp, ex);
                    }
                  }
                  break;
                }
              }
              if (spotTaken) continue;

              // Keep minimum separation from trunks already feeding this same tip (N-1 redundancy)
              let sepOk = true;
              const minTipTrunkSep = Math.min(2.8, Math.max(1.8, shortR * 0.42));
              for (let k = 0; k < tp.trunkIds.length; k++) {
                const ex = trunks[tp.trunkIds[k]];
                if (Math.hypot(rx - ex.rootX, ry - ex.rootY) < minTipTrunkSep) {
                  sepOk = false; break;
                }
              }
              if (!sepOk) continue;

              if (!allowCrossing && countCrossingsForCandidate(tp, { id: -1, rootX: rx, rootY: ry }) > 0) {
                continue;
              }

              const dzSpanCap = Math.sqrt(Math.max(0.25, maxBranchSpanMm * maxBranchSpanMm - lat * lat));
              const dzMin = Math.max(0.8, lat * TARGET_GEN_TAN);
              if (dzMin > dzSpanCap) continue;
              const localHubZ = Math.max(minAttachZ + 0.5, tp.neckZ - Math.min(dzSpanCap - 0.12, dzMin));
              const cand = tryCandidateTrunk(rx, ry, localHubZ, rx, ry, bay, pt.row, pt.col, pt.isHalfPitch, pt.gx, pt.gy);
              if (!cand) continue;
              const tr = addTrunkFromCandidate(cand, bay.id);
              if (!tryConnectTipToTrunk(tp, tr)) {
                trunks.pop();
                roots.pop();
              } else {
                bayTrunks.push(tr);
              }
            }
          }
        }
      }

      // Third pass (strictly capped): try any remaining bay pillar within maxBranchSpanMm
      for (let pi = 0; pi < ranked.length && tp.trunkIds.length < wantTrunks; pi++) {
        if (!ranked[pi].shortOk) continue;
        if (!tp.trunkIds.includes(ranked[pi].tr.id) && getFanout(ranked[pi].tr.id) < MAX_BRANCH_FANOUT) {
          tryConnectTipToTrunk(tp, ranked[pi].tr);
        }
      }

      // Fourth pass (if body occludes every ground pillar within 10 mm):
      // try a stepped 2-hop intermediate node from an existing bay pillar (each segment <= maxBranchSpanMm, >= 46.5 deg)
      if (tp.trunkIds.length === 0) {
        const outerLatMax = maxBranchLatMm * 2.0 - 0.4;
        const stepCands = bayTrunks
          .filter((tr) => getFanout(tr.id) < MAX_BRANCH_FANOUT && !tp.trunkIds.includes(tr.id))
          .map((tr) => ({ tr, dxy: Math.hypot(tr.rootX - tp.neckX, tr.rootY - tp.neckY) }))
          .filter((c) => c.dxy > maxBranchLatMm && c.dxy <= outerLatMax)
          .sort((a, b) => a.dxy - b.dxy);
        for (let ci = 0; ci < stepCands.length && tp.trunkIds.length === 0; ci++) {
          const tr = stepCands[ci].tr;
          const mx = 0.5 * (tr.rootX + tp.neckX);
          const my = 0.5 * (tr.rootY + tp.neckY);
          const hLat = Math.hypot(tp.neckX - mx, tp.neckY - my);
          if (hLat > maxBranchLatMm) continue;
          const dzMid = Math.max(0.8, hLat * TARGET_GEN_TAN);
          const mz = tp.neckZ - dzMid;
          if (mz < minAttachZ + 1.0) continue;
          const l2 = Math.hypot(tp.neckX - mx, tp.neckY - my, tp.neckZ - mz);
          if (l2 > maxBranchSpanMm) continue;
          const att = findSteepAttachmentOnTrunk(tr, mx, my, mz, minAttachZ, TARGET_GEN_TAN);
          if (!att) continue;
          const l1 = Math.hypot(mx - att.x, my - att.y, mz - att.z);
          if (l1 > maxBranchSpanMm) continue;
          const brR0 = Math.min(branchR, Number(tr.diameterMm || baseCheckTrunkD) * 0.45);
          const c1 = segmentClearanceCheck(grid, att.x, att.y, att.z, mx, my, mz, opts.minClearanceMm, opts.noTouchClearanceMm, brR0, 0, 0);
          if (!c1.ok) continue;
          const c2 = segmentClearanceCheck(grid, mx, my, mz, tp.neckX, tp.neckY, tp.neckZ, opts.minClearanceMm, opts.noTouchClearanceMm, brR0 * 0.9, 0, 1.4);
          if (!c2.ok) continue;
          branches.push({ id: branches.length, trunkId: tr.id, tipId: tp.id, x0: att.x, y0: att.y, z0: att.z, x1: mx, y1: my, z1: mz, r0: brR0, r1: brR0 * 0.9 });
          branches.push({ id: branches.length, trunkId: tr.id, tipId: tp.id, x0: mx, y0: my, z0: mz, x1: tp.neckX, y1: tp.neckY, z1: tp.neckZ, r0: brR0 * 0.9, r1: Math.min(neckR, brR0 * 0.9) });
          tp.trunkIds.push(tr.id);
          recordTipOnTrunk(tr.id, tp.id);
        }
      }
    }

    // Fifth pass (hard-required true islands ONLY): never drop a mesh_minima or slice_island tip!
    // First try any nearest global on-grid lattice pillar with relaxed minAttachZ (raftZTop + 0.45);
    // only if occluded or out of lattice cone, drop a clean vertical pin right under (neckX, neckY).
    const islandMinAttachZ = raftZTop + 0.45;
    for (let ti = 0; ti < bayTips.length; ti++) {
      const tp = bayTips[ti];
      if (tp.trunkIds.length > 0) continue;
      const isHardIsland = tp.source === "mesh_minima" || tp.source === "slice_island";
      if (!isHardIsland) continue;

      const latNodesAll = allowHalfPitch
        ? buildBayPillarGrid(bay, baySpacing).concat(buildBayHalfPitchSubGrid(bay))
        : buildBayPillarGrid(bay, baySpacing);
      const relaxConeR = Math.min(maxBranchLatMm, Math.max(0.5, (tp.neckZ - islandMinAttachZ) / TARGET_GEN_TAN));
      const cands = latNodesAll
        .map((pt) => ({ pt, lat: Math.hypot(pt.x - tp.neckX, pt.y - tp.neckY) }))
        .filter((it) => it.lat <= relaxConeR + 0.05)
        .sort((a, b) => (a.lat - b.lat) || (a.pt.isHalfPitch === b.pt.isHalfPitch ? 0 : (a.pt.isHalfPitch ? 1 : -1)));

      for (let ci = 0; ci < cands.length && tp.trunkIds.length === 0; ci++) {
        const { pt, lat } = cands[ci];
        let tr = bayTrunks.find((ex) => Math.hypot(ex.rootX - pt.x, ex.rootY - pt.y) < 0.6 && getFanout(ex.id) < MAX_BRANCH_FANOUT);
        let spawned = false;
        if (!tr) {
          const dzMin = Math.max(0.5, lat * TARGET_GEN_TAN);
          const localHubZ = Math.max(islandMinAttachZ + 0.35, tp.neckZ - dzMin);
          const cand = tryCandidateTrunk(pt.x, pt.y, localHubZ, pt.x, pt.y, bay, pt.row, pt.col, pt.isHalfPitch, pt.gx, pt.gy);
          if (!cand) continue;
          tr = addTrunkFromCandidate(cand, bay.id);
          spawned = true;
        }
        const attZ = Math.max(islandMinAttachZ, Math.min(tr.hubZ, tp.neckZ - Math.max(0.4, lat * TARGET_GEN_TAN)));
        if (attZ <= tp.neckZ - 0.35) {
          const segAng = segmentElevationDeg(tr.rootX, tr.rootY, attZ, tp.neckX, tp.neckY, tp.neckZ, true);
          const segLen = Math.hypot(tp.neckX - tr.rootX, tp.neckY - tr.rootY, tp.neckZ - attZ);
          if (segAng >= 46.5 && segLen <= maxBranchSpanMm) {
            const brR0 = Math.min(branchR, Number(tr.diameterMm || baseCheckTrunkD) * 0.45);
            const chk = segmentClearanceCheck(grid, tr.rootX, tr.rootY, attZ, tp.neckX, tp.neckY, tp.neckZ, opts.minClearanceMm, opts.noTouchClearanceMm, brR0, 0, 1.4);
            if (chk.ok) {
              if (attZ > tr.hubZ) { tr.hubZ = attZ; tr.segments[0].z1 = attZ; }
              branches.push({
                id: branches.length, trunkId: tr.id, tipId: tp.id,
                x0: tr.rootX, y0: tr.rootY, z0: attZ,
                x1: tp.neckX, y1: tp.neckY, z1: tp.neckZ,
                r0: brR0, r1: Math.min(neckR, brR0),
              });
              tp.trunkIds.push(tr.id);
              recordTipOnTrunk(tr.id, tp.id);
              if (spawned) bayTrunks.push(tr);
              continue;
            }
          }
        }
        if (spawned) {
          trunks.pop();
          roots.pop();
        }
      }

      // Absolute last resort: clean direct vertical pin right under (neckX, neckY) for lifted islands
      if (tp.trunkIds.length === 0 && tp.z >= 3.5) {
        const px = tp.neckX, py = tp.neckY;
        const pad = opts.raftMarginMm + 0.5;
        if (px >= pb.minX + pad && px <= pb.maxX - pad && py >= pb.minY + pad && py <= pb.maxY - pad) {
          const pinD = autoGrade
            ? computePillarDiameterMm(Math.max(0.1, tp.neckZ - rootZ0), opts, { loadCount: 1, hasHeavy: tp.tipGrade === "heavy" })
            : opts.trunkDiameterMm;
          const pinR = pinD * 0.5;
          const pinZTop = Math.max(rootZ0 + 0.35, Math.min(tp.neckZ - 0.15, tp.z - pinR - opts.minClearanceMm - 0.15));
          const chkPin = segmentClearanceCheck(grid, px, py, rootZ0, px, py, pinZTop, opts.minClearanceMm, opts.noTouchClearanceMm, pinR, 0, 0);
          const chkTip = segmentClearanceCheck(grid, px, py, pinZTop, tp.neckX, tp.neckY, tp.neckZ, opts.minClearanceMm, opts.noTouchClearanceMm, neckR, 0, 1.2);
          if (chkPin.ok && chkTip.ok) {
            const rootId = roots.length;
            roots.push({ id: rootId, x: px, y: py, z: 0, clusterId: bay.id, bayId: bay.id, pillarRow: -1, pillarCol: -1, isHalfPitch: false, isDirectIslandPin: true });
            const trunkId = trunks.length;
            const tr = {
              id: trunkId, rootId, clusterId: bay.id, bayId: bay.id,
              pillarRow: -1, pillarCol: -1, isHalfPitch: false, isVertical: true, isDirectIslandPin: true,
              rootX: px, rootY: py, hubX: px, hubY: py, hubZ: pinZTop,
              diameterMm: pinD,
              segments: [{ x0: px, y0: py, z0: rootZ0, x1: px, y1: py, z1: pinZTop }],
            };
            trunks.push(tr);
            bayTrunks.push(tr);
            branches.push({
              id: branches.length, trunkId: tr.id, tipId: tp.id,
              x0: px, y0: py, z0: pinZTop,
              x1: tp.neckX, y1: tp.neckY, z1: tp.neckZ,
              r0: Math.min(pinD * 0.45, neckR), r1: Math.min(pinD * 0.45, neckR),
            });
            tp.trunkIds.push(tr.id);
            recordTipOnTrunk(tr.id, tp.id);
          }
        }
      }
    }

    // Sixth pass (low-Z A-frame redundancy): when a low-Z tip's 45-deg cone is too narrow to hold
    // two regular lattice nodes, pair its lone trunk with a clean opposite-side A-frame partner trunk.
    if (wantTrunks >= 2 && Number(opts.braceSpacingZMm ?? 12.0) <= 6.0) {
      const padA = opts.raftMarginMm + 0.5;
      for (let ti = 0; ti < bayTips.length; ti++) {
        const tp = bayTips[ti];
        if (tp.trunkIds.length !== 1) continue;
        const tr0 = trunks[tp.trunkIds[0]];
        if (!tr0) continue;
        const relaxConeR = Math.min(maxBranchLatMm, Math.max(0.5, (tp.neckZ - islandMinAttachZ) / TARGET_GEN_TAN));
        if (relaxConeR < 1.25 || relaxConeR > 5.0) continue;

        // First try an existing bay trunk within the relaxed 45-deg cone (separated from tr0).
        let paired = false;
        const exCands = bayTrunks
          .filter((ex) => ex.id !== tr0.id && getFanout(ex.id) < MAX_BRANCH_FANOUT &&
            Math.hypot(ex.rootX - tr0.rootX, ex.rootY - tr0.rootY) >= 1.2)
          .map((ex) => ({ ex, lat: Math.hypot(ex.rootX - tp.neckX, ex.rootY - tp.neckY) }))
          .filter((it) => it.lat <= relaxConeR + 0.05)
          .sort((a, b) => a.lat - b.lat);
        for (let ci = 0; ci < exCands.length && !paired; ci++) {
          const { ex, lat } = exCands[ci];
          const attZ = Math.max(islandMinAttachZ, Math.min(ex.hubZ, tp.neckZ - Math.max(0.4, lat * TARGET_GEN_TAN)));
          if (attZ > tp.neckZ - 0.35) continue;
          const segAng = segmentElevationDeg(ex.rootX, ex.rootY, attZ, tp.neckX, tp.neckY, tp.neckZ, true);
          const segLen = Math.hypot(tp.neckX - ex.rootX, tp.neckY - ex.rootY, tp.neckZ - attZ);
          if (segAng < 46.5 || segLen > maxBranchSpanMm) continue;
          const brR0 = Math.min(branchR, Number(ex.diameterMm || baseCheckTrunkD) * 0.45);
          const chk = segmentClearanceCheck(grid, ex.rootX, ex.rootY, attZ, tp.neckX, tp.neckY, tp.neckZ, opts.minClearanceMm, opts.noTouchClearanceMm, brR0, 0, 1.4);
          if (!chk.ok) continue;
          if (attZ > ex.hubZ) { ex.hubZ = attZ; ex.segments[0].z1 = attZ; }
          branches.push({
            id: branches.length, trunkId: ex.id, tipId: tp.id,
            x0: ex.rootX, y0: ex.rootY, z0: attZ,
            x1: tp.neckX, y1: tp.neckY, z1: tp.neckZ,
            r0: brR0, r1: Math.min(neckR, brR0),
          });
          tp.trunkIds.push(ex.id);
          recordTipOnTrunk(ex.id, tp.id);
          paired = true;
        }
        if (paired) continue;

        // Otherwise spawn one clean opposite-side A-frame partner trunk inside the 45-deg cone.
        const dx0 = tp.neckX - tr0.rootX;
        const dy0 = tp.neckY - tr0.rootY;
        const baseAng = (dx0 * dx0 + dy0 * dy0 > 1e-4) ? Math.atan2(dy0, dx0) : 0;
        const rTry = Math.min(relaxConeR - 0.12, Math.max(1.25, relaxConeR * 0.78));
        const angOffsets = [0, 0.7854, -0.7854, 1.5708, -1.5708];
        for (let ai = 0; ai < angOffsets.length && !paired; ai++) {
          const ang = baseAng + angOffsets[ai];
          const rx = tp.neckX + Math.cos(ang) * rTry;
          const ry = tp.neckY + Math.sin(ang) * rTry;
          if (rx < pb.minX + padA || rx > pb.maxX - padA || ry < pb.minY + padA || ry > pb.maxY - padA) continue;
          if (Math.hypot(rx - tr0.rootX, ry - tr0.rootY) < 1.2) continue;
          let tooClose = false;
          for (let j = 0; j < bayTrunks.length; j++) {
            if (Math.hypot(rx - bayTrunks[j].rootX, ry - bayTrunks[j].rootY) < 1.0) { tooClose = true; break; }
          }
          if (tooClose) continue;
          const dzMin = Math.max(0.5, rTry * TARGET_GEN_TAN);
          const localHubZ = Math.max(islandMinAttachZ + 0.35, tp.neckZ - dzMin);
          const cand = tryCandidateTrunk(rx, ry, localHubZ, rx, ry, bay, -1, -1, true, rx, ry);
          if (!cand) continue;
          const tr = addTrunkFromCandidate(cand, bay.id);
          const attZ = Math.max(islandMinAttachZ, Math.min(tr.hubZ, tp.neckZ - Math.max(0.4, rTry * TARGET_GEN_TAN)));
          if (attZ <= tp.neckZ - 0.35) {
            const segAng = segmentElevationDeg(tr.rootX, tr.rootY, attZ, tp.neckX, tp.neckY, tp.neckZ, true);
            const segLen = Math.hypot(tp.neckX - tr.rootX, tp.neckY - tr.rootY, tp.neckZ - attZ);
            if (segAng >= 46.5 && segLen <= maxBranchSpanMm) {
              const brR0 = Math.min(branchR, Number(tr.diameterMm || baseCheckTrunkD) * 0.45);
              const chk = segmentClearanceCheck(grid, tr.rootX, tr.rootY, attZ, tp.neckX, tp.neckY, tp.neckZ, opts.minClearanceMm, opts.noTouchClearanceMm, brR0, 0, 1.4);
              if (chk.ok) {
                if (attZ > tr.hubZ) { tr.hubZ = attZ; tr.segments[0].z1 = attZ; }
                branches.push({
                  id: branches.length, trunkId: tr.id, tipId: tp.id,
                  x0: tr.rootX, y0: tr.rootY, z0: attZ,
                  x1: tp.neckX, y1: tp.neckY, z1: tp.neckZ,
                  r0: brR0, r1: Math.min(neckR, brR0),
                });
                tp.trunkIds.push(tr.id);
                recordTipOnTrunk(tr.id, tp.id);
                bayTrunks.push(tr);
                paired = true;
                continue;
              }
            }
          }
          trunks.pop();
          roots.pop();
        }
      }
    }

    // Stamp bayId on all branches created in this bay
    for (let k = bayBranchStart; k < branches.length; k++) {
      branches[k].bayId = bay.id;
    }
  }

    // 4b. Mandatory Graph Reachability, Trunk-Top Trimming & Dead-End Pruning Pass
  const activeTipIdSet = new Set();
  for (let i = 0; i < tips.length; i++) {
    if (tips[i].trunkIds.length > 0) activeTipIdSet.add(tips[i].id);
  }
  branches = branches.filter((br) =>
    activeTipIdSet.has(br.tipId) &&
    segmentElevationDeg(br.x0, br.y0, br.z0, br.x1, br.y1, br.z1, true) >= 45.0
  );

  // Compute highest branch attachment Z per trunk; drop trunks with 0 branches
  const trunkMaxZ = new Map();
  const tipAttachZ = new Map();
  const trunkHasBranch = new Set();
  for (let i = 0; i < branches.length; i++) {
    const br = branches[i];
    const tr = trunks[br.trunkId];
    if (!tr) continue;
    trunkHasBranch.add(br.trunkId);
    // Only consider the trunk-attached segment's z0. For 2-segment elbow branches the
    // second segment starts at the elbow (off the trunk), so take the lowest z0 per tip
    // on this trunk, which is the segment that starts on the trunk (matches topo mode).
    const key = br.trunkId + ":" + br.tipId;
    const prevStart = tipAttachZ.get(key);
    if (prevStart === undefined || br.z0 < prevStart.z) tipAttachZ.set(key, { trunkId: br.trunkId, z: br.z0 });
  }

  for (const att of tipAttachZ.values()) {
    const prev = trunkMaxZ.get(att.trunkId);
    if (prev === undefined || att.z > prev) trunkMaxZ.set(att.trunkId, att.z);
  }

  const oldToNewTrunk = new Map();
  const prunedRoots = [];
  const prunedTrunks = [];
  for (let i = 0; i < trunks.length; i++) {
    const tr = trunks[i];
    if (!trunkHasBranch.has(tr.id)) continue;
    const maxAttZ = trunkMaxZ.get(tr.id);
    if (maxAttZ !== undefined && maxAttZ < tr.hubZ - 0.1) {
      trimTrunkToZ(tr, Math.max(rootZ0 + 0.8, maxAttZ));
    }
    const newId = prunedTrunks.length;
    oldToNewTrunk.set(tr.id, newId);
    const newRoot = { id: newId, x: tr.rootX, y: tr.rootY, z: 0, clusterId: tr.clusterId, bayId: tr.bayId, pillarRow: tr.pillarRow, pillarCol: tr.pillarCol, isHalfPitch: Boolean(tr.isHalfPitch), gx: tr.gx, gy: tr.gy };
    prunedRoots.push(newRoot);
    prunedTrunks.push({ ...tr, id: newId, rootId: newId });
  }
  roots = prunedRoots;
  trunks = prunedTrunks;

  const remappedBranches = [];
  const tipTrunkMap = new Map();
  for (let i = 0; i < branches.length; i++) {
    const br = branches[i];
    const newTid = oldToNewTrunk.get(br.trunkId);
    if (newTid === undefined) continue;
    remappedBranches.push({ ...br, id: remappedBranches.length, trunkId: newTid });
    let s = tipTrunkMap.get(br.tipId);
    if (!s) { s = new Set(); tipTrunkMap.set(br.tipId, s); }
    s.add(newTid);
  }
  branches = remappedBranches;

  for (let i = 0; i < tips.length; i++) {
    const s = tipTrunkMap.get(tips[i].id);
    tips[i].trunkIds = s ? Array.from(s) : [];
  }

  // Record active pillar assignments back onto each bay
  for (let i = 0; i < bays.length; i++) {
    bays[i].trunkIds = [];
    bays[i].pillarCoords = [];
  }
  for (let i = 0; i < trunks.length; i++) {
    const tr = trunks[i];
    if (tr.bayId >= 0 && tr.bayId < bays.length) {
      bays[tr.bayId].trunkIds.push(tr.id);
      bays[tr.bayId].pillarCoords.push({ id: tr.id, x: tr.rootX, y: tr.rootY, row: tr.pillarRow, col: tr.pillarCol });
    }
  }

  // 4b-2. Plan vaulted buttress piers transitioning unobstructed blade undersides down to the raft
  planBladeUndersideButtresses({
    blades: bladeEdges,
    grid,
    opts,
    raftZTop,
    pointMinDistFn: pointMinDistToGrid,
  });

  // 4c. Tie elevated notched blade spines into planned organized backbone pillars (or local blade pillar bays)
  const bladeFeedStats = connectBladesWithTreeFeeds({
    blades: bladeEdges,
    trunks,
    roots,
    branches,
    tips,
    bays,
    lattice: globalLattice,
    grid,
    opts,
    raftZTop,
    rootZ0,
    minAttachZ,
    clampToPlate,
    segmentClearanceCheck,
    clusterIdBase: clusters.length + 100,
  });
  dropUnlinkedGeometricBlades({ blades: bladeEdges, trunks, roots, branches });

  // 4c-2. Post-blade fan-out & trunk-top trim guard: guarantee <= MAX_BRANCH_FANOUT unique
  // tipIds per trunk and trim any dangling stub above the trunk's highest active attachment.
  {
    const fanoutMap = new Map();
    const recordAllFanout = () => {
      fanoutMap.clear();
      for (let i = 0; i < branches.length; i++) {
        const br = branches[i];
        let s = fanoutMap.get(br.trunkId);
        if (!s) { s = new Set(); fanoutMap.set(br.trunkId, s); }
        s.add(br.tipId);
      }
    };
    const fanoutOf = (tid) => {
      const s = fanoutMap.get(tid);
      return s ? s.size : 0;
    };
    recordAllFanout();
    const guardPad = Math.max(0.5, Number(opts.raftMarginMm ?? 3.0) + 0.5);
    const guardMinAttachZ = Math.max(rootZ0 + 0.35, minAttachZ - 0.55);
    for (let ti = 0; ti < trunks.length; ti++) {
      const tr = trunks[ti];
      const tSet = fanoutMap.get(tr.id);
      if (!tSet || tSet.size <= MAX_BRANCH_FANOUT) continue;
      // Prefer rerouting blade_feed entries first, then longest tip legs.
      const entries = [];
      for (const tipId of tSet) {
        let isBlade = false;
        let lenSum = 0;
        let topBr = null;
        for (let bi = 0; bi < branches.length; bi++) {
          const br = branches[bi];
          if (br.trunkId !== tr.id || br.tipId !== tipId) continue;
          if (br.kind === "blade_feed" || br.bladeId !== undefined) isBlade = true;
          lenSum += Math.hypot(br.x1 - br.x0, br.y1 - br.y0, br.z1 - br.z0);
          if (!topBr || br.z1 > topBr.z1) topBr = br;
        }
        if (topBr) entries.push({ tipId, isBlade, lenSum, topBr });
      }
      entries.sort((a, b) => (a.isBlade === b.isBlade ? b.lenSum - a.lenSum : (a.isBlade ? -1 : 1)));
      const excessCount = tSet.size - MAX_BRANCH_FANOUT;
      let moved = 0;
      for (let ei = 0; ei < entries.length && moved < excessCount; ei++) {
        const entry = entries[ei];
        const targetX = entry.topBr.x1;
        const targetY = entry.topBr.y1;
        const targetZ = entry.topBr.z1;
        const brR = Math.max(0.30, Number(entry.topBr.r0 ?? 0.35));
        // Only single-segment branches can be cleanly rerouted without breaking an elbow chain.
        const segIdxs = [];
        for (let bi = 0; bi < branches.length; bi++) {
          if (branches[bi].trunkId === tr.id && branches[bi].tipId === entry.tipId) segIdxs.push(bi);
        }
        if (segIdxs.length !== 1) continue;
        const brObj = branches[segIdxs[0]];
        let newTid = -1;
        let attPt = null;
        let bestD = Infinity;
        for (let oj = 0; oj < trunks.length; oj++) {
          const otr = trunks[oj];
          if (otr.id === tr.id || fanoutOf(otr.id) >= MAX_BRANCH_FANOUT) continue;
          if (fanoutMap.get(otr.id)?.has(entry.tipId)) continue;
          const att = findSteepAttachmentOnTrunk(otr, targetX, targetY, targetZ, guardMinAttachZ, TARGET_GEN_TAN);
          if (!att) continue;
          const dxy = Math.hypot(targetX - att.x, targetY - att.y);
          if (dxy > maxBranchSpanMm + 2.0 || dxy >= bestD) continue;
          const chk = segmentClearanceCheck(grid, att.x, att.y, att.z, targetX, targetY, targetZ, opts.minClearanceMm, opts.noTouchClearanceMm, brR, 0, 1.0);
          if (!chk.ok) continue;
          bestD = dxy;
          newTid = otr.id;
          attPt = att;
        }
        if (newTid < 0) {
          // Plant a fresh short vertical pillar strictly inside plateBounds.
          for (let rad = 1.2; rad <= 3.6 && newTid < 0; rad += 0.4) {
            for (let k = 0; k < 16; k++) {
              const a = (k / 16) * Math.PI * 2;
              const rx = targetX + rad * Math.cos(a);
              const ry = targetY + rad * Math.sin(a);
              if (rx < pb.minX + guardPad || rx > pb.maxX - guardPad || ry < pb.minY + guardPad || ry > pb.maxY - guardPad) continue;
              let tooClose = false;
              for (let oj = 0; oj < trunks.length; oj++) {
                if (Math.hypot(trunks[oj].rootX - rx, trunks[oj].rootY - ry) < 1.2) { tooClose = true; break; }
              }
              if (tooClose) continue;
              const dz = Math.max(0.9, rad * TARGET_GEN_TAN);
              let zTop = Math.max(rootZ0 + 0.35, targetZ - dz);
              if (zTop >= targetZ - 0.4) continue;
              const deg = segmentElevationDeg(rx, ry, zTop, targetX, targetY, targetZ, true);
              if (deg < 45.0) continue;
              const pinD = autoGrade ? computePillarDiameterMm(Math.max(0.1, zTop - rootZ0), opts, { loadCount: 1, hasHeavy: entry.isBlade }) : opts.trunkDiameterMm;
              const pinR = pinD * 0.5;
              if (!segmentClearanceCheck(grid, rx, ry, rootZ0, rx, ry, zTop, opts.minClearanceMm, opts.noTouchClearanceMm, pinR, 0, 0).ok) continue;
              if (!segmentClearanceCheck(grid, rx, ry, zTop, targetX, targetY, targetZ, opts.minClearanceMm, opts.noTouchClearanceMm, brR, 0, 1.0).ok) continue;
              const newRootId = roots.length;
              newTid = trunks.length;
              roots.push({ id: newRootId, x: rx, y: ry, z: 0, clusterId: tr.clusterId, bayId: tr.bayId });
              trunks.push({
                id: newTid, rootId: newRootId, clusterId: tr.clusterId, bayId: tr.bayId,
                isVertical: true, rootX: rx, rootY: ry, hubX: rx, hubY: ry, hubZ: zTop,
                diameterMm: pinD,
                segments: [{ x0: rx, y0: ry, z0: rootZ0, x1: rx, y1: ry, z1: zTop }],
                tipIds: [], bladeId: brObj.bladeId,
              });
              attPt = { x: rx, y: ry, z: zTop, angleDeg: deg };
              break;
            }
          }
        }
        if (newTid >= 0 && attPt) {
          brObj.trunkId = newTid;
          brObj.x0 = attPt.x;
          brObj.y0 = attPt.y;
          brObj.z0 = attPt.z;
          brObj.angleDeg = Number(attPt.angleDeg.toFixed(1));
          if (!entry.isBlade && tips[entry.tipId]) {
            const tpObj = tips[entry.tipId];
            if (Array.isArray(tpObj.trunkIds)) {
              tpObj.trunkIds = tpObj.trunkIds.filter((id) => id !== tr.id);
              if (!tpObj.trunkIds.includes(newTid)) tpObj.trunkIds.push(newTid);
            }
          }
          recordAllFanout();
          moved++;
        }
      }
    }
    // Re-trim any trunk that ended up with a dangling stub above its highest trunk-attached branch.
    for (let ti = 0; ti < trunks.length; ti++) {
      const tr = trunks[ti];
      const segs = tr.segments || [];
      let maxSegZ = Number(tr.hubZ ?? 0);
      for (let s = 0; s < segs.length; s++) if (segs[s].z1 > maxSegZ) maxSegZ = segs[s].z1;
      let maxAttZ = -Infinity;
      for (let bi = 0; bi < branches.length; bi++) {
        const br = branches[bi];
        if (br.trunkId !== tr.id) continue;
        if (Math.hypot(br.x0 - tr.hubX, br.y0 - tr.hubY) <= 2.5 && br.z0 > maxAttZ) maxAttZ = br.z0;
      }
      if (Number.isFinite(maxAttZ) && maxSegZ - maxAttZ > 0.70) {
        trimTrunkToZ(tr, Math.max(rootZ0 + 0.8, maxAttZ));
      }
    }
  }

  // Tag any blade-spawned trunks/roots with a deterministic blade bayId (separate from tip bays)
  for (let i = 0; i < trunks.length; i++) {
    const tr = trunks[i];
    if (tr.bayId === undefined || tr.bayId < 0) {
      tr.bayId = bays.length + (tr.bladeId !== undefined ? tr.bladeId : 0);
      tr.isVertical = true;
      if (roots[tr.rootId]) roots[tr.rootId].bayId = tr.bayId;
    }
  }
  for (let i = 0; i < branches.length; i++) {
    const br = branches[i];
    const tr = trunks[br.trunkId];
    br.bayId = tr ? tr.bayId : -1;
  }

    // 4d. Finalize height- and load-graded pillar diameters and smoothly clamp branch roots
  const trunkLoadMap = new Map();
  const trunkHeavySet = new Set();
  for (let i = 0; i < branches.length; i++) {
    const br = branches[i];
    let s = trunkLoadMap.get(br.trunkId);
    if (!s) { s = new Set(); trunkLoadMap.set(br.trunkId, s); }
    s.add(br.tipId);
    if (br.kind === "blade_feed" || br.bladeId !== undefined) {
      trunkHeavySet.add(br.trunkId);
    } else {
      const tpObj = tips[br.tipId];
      if (tpObj && (tpObj.tipGrade === "heavy" || tpObj.isIsland)) trunkHeavySet.add(br.trunkId);
    }
  }
  for (let i = 0; i < trunks.length; i++) {
    const tr = trunks[i];
    const z0 = tr.segments && tr.segments.length ? tr.segments[0].z0 : rootZ0;
    const h = Math.max(0.1, tr.hubZ - z0);
    const loadCount = trunkLoadMap.get(tr.id) ? trunkLoadMap.get(tr.id).size : 1;
    const hasHeavy = trunkHeavySet.has(tr.id);
    if (autoGrade) {
      tr.diameterMm = computePillarDiameterMm(h, opts, { loadCount, hasHeavy });
    } else {
      tr.diameterMm = opts.trunkDiameterMm;
    }
    tr.heightMm = Number(h.toFixed(2));
    tr.loadCount = loadCount;
  }
  for (let i = 0; i < branches.length; i++) {
    const br = branches[i];
    const tr = trunks[br.trunkId];
    if (!tr) continue;
    const maxR0 = tr.diameterMm * 0.45;
    if (br.r0 > maxR0) br.r0 = maxR0;
    if (br.r1 > br.r0) br.r1 = br.r0;
  }

  // 5. Inter-trunk diagonal X-bracing (strictly >= 45 deg, ZERO horizontal braces)
  const braceR = opts.braceDiameterMm * 0.5;
  const braces = opts.enableCrossBracing
    ? buildDiagonalBraces({
        trunks,
        grid,
        raftZTop,
        minClearanceMm: opts.minClearanceMm,
        noTouchClearanceMm: opts.noTouchClearanceMm,
        braceDiameterMm: opts.braceDiameterMm,
        braceSpacingZMm: opts.braceSpacingZMm,
        braceMaxSpanMm: opts.braceMaxSpanMm,
        maxNeighbors: opts.braceMaxNeighbors ?? 2,
        slendernessLimit: opts.braceSlendernessLimit ?? 0,
        enforceSameBay: true,
        fullXBracing: opts.fullXBracing !== undefined ? Boolean(opts.fullXBracing) : true,
        segmentClearanceCheck,
      })
    : [];

  // Record brace assignments back onto each tip bay for break-away inspection
  for (let i = 0; i < bays.length; i++) bays[i].braceIds = [];
  for (let i = 0; i < braces.length; i++) {
    const bid = braces[i].bayId;
    if (bid >= 0 && bid < bays.length) bays[bid].braceIds.push(braces[i].id);
  }

  // 6. Sacrificial window ties
  const windowTies = detectWindowTies(grid, opts);

  // 7. Smart split / island rafts with 45-degree chamfered pry tabs
  const rafts = [];
  if (opts.enableSplitRafts) {
    const anchors = [];
    for (let i = 0; i < roots.length; i++) anchors.push({ x: roots[i].x, y: roots[i].y, kind: "root", refId: roots[i].id });
    const raftFootStrips = [];
    for (let i = 0; i < bladeEdges.length; i++) {
      const bl = bladeEdges[i];
      if (bl.feedMode === "raft") {
        for (let s = 0; s < bl.spineSamples.length; s++) {
          anchors.push({ x: bl.spineSamples[s].x, y: bl.spineSamples[s].y, kind: "blade", refId: i });
        }
        // Spine samples follow polyline vertices, so a straight foot can have samples only
        // near its ends. Resample the same spine so the raft can run under the whole foot.
        const ss = bl.spineSamples || [];
        if (ss.length >= 2) {
          const s0 = ss[0].s, s1 = ss[ss.length - 1].s;
          const span = Math.max(0, s1 - s0);
          const n = Math.max(1, Math.ceil(span / 1.5));
          const strip = [];
          for (let k = 0; k <= n; k++) {
            const target = s0 + span * (k / n);
            let idx = 0;
            while (idx < ss.length - 2 && ss[idx + 1].s < target) idx++;
            const a = ss[idx], b = ss[idx + 1];
            const f = Math.max(0, Math.min(1, (target - a.s) / Math.max(1e-6, b.s - a.s)));
            strip.push({ x: a.x + (b.x - a.x) * f, y: a.y + (b.y - a.y) * f });
          }
          raftFootStrips.push(strip);
          for (const p of strip) anchors.push({ x: p.x, y: p.y, kind: "blade", refId: i });
        }
      } else if (bl.undersideButtress && bl.undersideButtress.piers) {
        for (const pr of bl.undersideButtress.piers) {
          anchors.push({ x: pr.x0, y: pr.y0, kind: "blade", refId: i });
          anchors.push({ x: pr.x, y: pr.y, kind: "blade", refId: i });
          anchors.push({ x: pr.x1, y: pr.y1, kind: "blade", refId: i });
        }
      }
    }

    const islands = clusterRaftAnchors(anchors, opts.raftClusterRadiusMm, opts.raftMarginMm);

    if (opts.contouredRaft !== false && anchors.length) {
      const clusters = islands.map((isl) => isl.pts.map((p) => anchors.indexOf(p)));
      const raftQueryR = Number(opts.raftThicknessMm) + 3.0;
      const raftZTopQ = Number(opts.raftThicknessMm);
      const raftOpts = {
        ...opts,
        raftFootStrips,
        raftClearanceAt: (x, y, needDist) => {
          const qr = Number.isFinite(needDist) ? needDist + 0.05 : raftQueryR;
          if (grid.bounds.minZ > raftZTopQ + qr) return Infinity;
          const d2 = pointMinDistToGrid(grid, x, y, raftZTopQ, qr, -1);
          if (Number.isFinite(needDist) && d2 < needDist) return d2;
          const d1 = pointMinDistToGrid(grid, x, y, raftZTopQ * 0.5, qr, -1);
          if (Number.isFinite(needDist) && d1 < needDist) return d1;
          const d0 = pointMinDistToGrid(grid, x, y, 0.0, qr, -1);
          return Math.min(d2, d1, d0);
        },
      };
      const cr = buildContouredRafts(anchors, clusters, raftOpts, pb);
      if (cr.length) {
        rafts.push(...cr);
      }
    }
    if (rafts.length === 0)
    for (let k = 0; k < islands.length; k++) {
      const isl = islands[k];
      const padPts = [];
      const padR = opts.raftMarginMm;
      for (let i = 0; i < isl.pts.length; i++) {
        const p = isl.pts[i];
        for (let s = 0; s < 8; s++) {
          const ang = (s * Math.PI) / 4;
          const [cx, cy] = clampToPlate(p.x + padR * Math.cos(ang), p.y + padR * Math.sin(ang), pb, 0.25);
          padPts.push([cx, cy]);
        }
      }
      const hull = convexHull2D(padPts);
      let area = 0;
      for (let i = 0; i < hull.length; i++) {
        const j = (i + 1) % hull.length;
        area += hull[i][0] * hull[j][1] - hull[j][0] * hull[i][1];
      }
      area = Math.abs(area) * 0.5;
      rafts.push({
        id: rafts.length,
        hull,
        zBot: 0,
        zTop: opts.raftThicknessMm,
        chamferMm: opts.raftChamferMm,
        areaMm2: Number(area.toFixed(2)),
        anchorCount: isl.pts.length,
      });
    }
  }

  if (rafts.length > 1 && !rafts[0].contoured) rafts.splice(0, rafts.length, ...mergeCloseRafts(rafts, convexHull2D));

  // 7b. Post-gross-structure stiffness refinement: gated sweeping scaffold-to-tip arms,
  // smooth junction flare + thick approach + C1 late taper, and part discontinuity flags.
  let stiffnessRefinement = { enabled: false };
  let refinedJoints = [];
  let tipTapers = null;
  if (opts.stiffnessRefine !== false) {
    const refined = refineSupportStiffness(
      { tips, trunks, branches, braces, roots },
      grid,
      opts,
      { pointMinDistToGrid, segmentClearanceCheck },
    );
    branches = refined.branches;
    refinedJoints = refined.refinedJoints;
    tipTapers = refined.tipTapers;
    stiffnessRefinement = refined.report;
  }

  // 8. Tessellate all 5 support families into a single watertight, outward-oriented Float32Array
  const mb = new MeshBuilder(Math.max(4096, trunks.length * 120 + branches.length * 60 + tips.length * 60));
  const sides = opts.cylinderSides;
  // Touch-up chunk index: triangle ranges tagged by owner so later edits can drop or replace
  // one tip without re-slicing the part. Every emitted triangle belongs to exactly one chunk.
  const touchupChunks = [];
  let chunkKind = "shared";
  let chunkTip = -1;
  let chunkStart = 0;
  const beginChunk = (kind, tipId = -1) => {
    if (mb.triCount > chunkStart) touchupChunks.push({ kind: chunkKind, tipId: chunkTip, start: chunkStart, end: mb.triCount });
    chunkKind = kind;
    chunkTip = tipId;
    chunkStart = mb.triCount;
  };

  beginChunk("shared", -1);
  for (let i = 0; i < rafts.length; i++) {
    const rf = rafts[i];
    if (rf.contoured && rf.positions) {
      const rp = rf.positions;
      mb._ensure(Math.floor(rp.length / 9));
      for (let t = 0; t < rp.length; t += 9) {
        mb.addTri(rp[t], rp[t + 1], rp[t + 2], rp[t + 3], rp[t + 4], rp[t + 5], rp[t + 6], rp[t + 7], rp[t + 8]);
      }
    } else {
      mb.addChamferedRaft(rf.hull, rf.zBot, rf.zTop, rf.chamferMm, pb);
    }
  }

  // Flow routes: 1D beam routes with corner fillets (pillar -> arm -> neck -> contact), built
  // after the gross structure and stiffness refinement. Only meshing changes; the scaffold data
  // (trunks, branches, tips) is untouched.
  let flow = null;
  if (opts.stiffnessRefine !== false && opts.supportFlow !== false && tipTapers) {
    flow = buildFlowRoutes({ tips, trunks, branches, braces }, tipTapers, opts);
    if (opts.supportSharedNeck !== false) buildSharedNecks(flow, tips, opts);
    if (opts.supportSeamlessSplice !== false) splicePillarRoutes(flow, trunks, opts);
  }
  if (flow) applyEllipticalArmSections(flow, opts);
  if (flow && stiffnessRefinement && stiffnessRefinement.enabled) {
    const sec = flow.armSections || { armSectionAspect: 1, ellipticalArmCount: 0 };
    let minW = Infinity, sv = 0, ss = 0, sl = 0, nm = 0;
    const armRows = [];
    for (const rt of flow.routes) {
      if (!rt.aspect) continue;
      const m = analyzeRouteSections(rt);
      if (Number.isFinite(m.minWidthMm)) minW = Math.min(minW, m.minWidthMm);
      if (rt.armSection) {
        sv += m.vertStiffRatio; ss += m.stressMarginRatio; sl += m.latDeflRatio; nm++;
        armRows.push({
          tipId: rt.tipId, trunkId: rt.trunkId,
          armLenMm: Number(rt.armSection.armLenMm.toFixed(2)),
          peakAspect: Number(rt.armSection.peakAspect.toFixed(3)),
          minWidthMm: Number(m.minWidthMm.toFixed(3)),
          verticalStiffnessRatio: Number(m.vertStiffRatio.toFixed(4)),
          stressMarginRatio: Number(m.stressMarginRatio.toFixed(4)),
          lateralDeflectionRatio: Number(m.latDeflRatio.toFixed(4)),
        });
      }
    }
    stiffnessRefinement.armSectionAspect = sec.armSectionAspect;
    stiffnessRefinement.ellipticalArmCount = sec.ellipticalArmCount;
    stiffnessRefinement.minArmWidthMm = Number.isFinite(minW) ? Number(minW.toFixed(3)) : null;
    stiffnessRefinement.meanVerticalStiffnessGain = nm ? Number((sv / nm - 1).toFixed(4)) : 0;
    stiffnessRefinement.meanStressMarginGain = nm ? Number((ss / nm - 1).toFixed(4)) : 0;
    stiffnessRefinement.meanLateralDeflectionChange = nm ? Number((sl / nm - 1).toFixed(4)) : 0;
    stiffnessRefinement.armSections = armRows;
    stiffnessRefinement.directionalMechanics = {
      routes: flow.routes.filter((rt) => rt.aspect).map((rt) => {
        const m = analyzeRouteSections(rt);
        const P = rt.pts;
        let az = 0;
        for (let i = 1; i < P.length; i++) {
          const dx = P[i][0] - P[i - 1][0], dy = P[i][1] - P[i - 1][1];
          if (Math.hypot(dx, dy) > 0.2) { az = Math.atan2(dy, dx); break; }
        }
        return {
          tipId: rt.tipId,
          trunkId: rt.trunkId,
          neck: rt.neck,
          azimuthRad: az,
          verticalStiffnessRatio: m.vertStiffRatio,
          lateralDeflectionRatio: m.latDeflRatio,
          stressMarginRatio: m.stressMarginRatio,
          lateralStressRatio: m.latStressRatio,
          peakAspect: m.peakAspect,
          IvMm4: m.section.IvMm4,
          IlMm4: m.section.IlMm4,
          SvMm3: m.section.SvMm3,
          SlMm3: m.section.SlMm3,
          IvRatio: m.section.aspect,
          IlRatio: 1 / m.section.aspect,
          SvRatio: Math.sqrt(m.section.aspect),
          SlRatio: 1 / Math.sqrt(m.section.aspect),
          transitionKt: m.section.transitionKt,
          transitionKtRatio: m.section.transitionKtRatio,
        };
      }),
    };
  }

  beginChunk("shared", -1);
  for (let i = 0; i < trunks.length; i++) {
    const tr = trunks[i];
    const rBase = tr.diameterMm * 0.55;
    const rTop = tr.diameterMm * 0.45;
    let zTrim = flow && flow.trunkTrim.has(tr.id) ? flow.trunkTrim.get(tr.id) : null;
    // Even when the corner fillet is tiny, sink the shaft end below the hub so the flat top cap
    // and hub sphere stay buried inside the flow route's downward overlap.
    if (zTrim !== null) zTrim = Math.min(zTrim, tr.hubZ - 0.35);
    let trimmedTop = false;
    for (let s = 0; s < tr.segments.length; s++) {
      const sg = tr.segments[s];
      const r0 = s === 0 ? rBase : tr.diameterMm * 0.5;
      let r1 = s === tr.segments.length - 1 ? rTop : tr.diameterMm * 0.5;
      let z1 = sg.z1, x1 = sg.x1, y1 = sg.y1;
      if (zTrim !== null && s === tr.segments.length - 1 && zTrim < sg.z1 - 1e-6 && zTrim > sg.z0 + 0.05) {
        // Shaft ends at the start of the pillar->arm corner fillet; the flow route overlaps it below.
        const u = (zTrim - sg.z0) / Math.max(1e-9, sg.z1 - sg.z0);
        r1 = r0 + (r1 - r0) * u;
        z1 = zTrim;
        x1 = sg.x0 + (sg.x1 - sg.x0) * u;
        y1 = sg.y0 + (sg.y1 - sg.y0) * u;
        trimmedTop = true;
      }
      // Trimmed shafts share the flow route's ring count so the splice ring vertices line up.
      const shaftSides = trimmedTop && flow && flow.trunkSides && flow.trunkSides.has(tr.id) ? flow.trunkSides.get(tr.id) : sides;
      mb.addFrustum(sg.x0, sg.y0, sg.z0, x1, y1, z1, r0, r1, shaftSides);
      if (s > 0) mb.addJointSphere(sg.x0, sg.y0, sg.z0, r0 * 1.04);
    }
    if (!trimmedTop) mb.addJointSphere(tr.hubX, tr.hubY, tr.hubZ, Math.min(rTop * 1.08, Math.max(0.1, tr.hubZ - 0.02)));
  }

  for (let i = 0; i < branches.length; i++) {
    const br = branches[i];
    if (flow && flow.consumedBranchIdx.has(i)) {
      // absorbed into a flow route
      if (br.refined && br.armKey !== undefined) {
        let j = i;
        while (j < branches.length && branches[j].refined && branches[j].armKey === br.armKey) j++;
        i = j - 1;
      }
      continue;
    }
    beginChunk("tip", br.tipId !== undefined ? br.tipId : -1);
    if (br.refined && br.armKey !== undefined) {
      // Refined arm: mesh all consecutive sub-segments sharing armKey as one continuous tube.
      let j = i;
      const pts = [[br.x0, br.y0, br.z0]], radii = [br.r0];
      while (j < branches.length && branches[j].refined && branches[j].armKey === br.armKey) {
        const s = branches[j];
        pts.push([s.x1, s.y1, s.z1]);
        radii.push(s.r1);
        j++;
      }
      if (pts.length > 2) mb.addSweptTube(pts, radii, 12);
      else mb.addFrustum(br.x0, br.y0, br.z0, br.x1, br.y1, br.z1, br.r0, br.r1, sides);
      i = j - 1;
      continue;
    }
    mb.addFrustum(br.x0, br.y0, br.z0, br.x1, br.y1, br.z1, br.r0, br.r1, sides);
    if (br.kind === "blade_feed") {
      // Joint sphere at the blade anchor: the angled feed ends in a tilted cap, so on a diagonal
      // blade the low-end bottom corner on the far side of the feed can start as a loose sliver.
      // The sphere fills the full blade bottom width around the anchor and stays inside the blade.
      mb.addJointSphere(br.x1, br.y1, br.z1, br.r1);
    }
  }

  if (flow) {
    for (const rt of flow.routes) {
      beginChunk("tip", rt.tipId);
      if (rt.aspect) mb.addSweptEllipse(rt.pts, rt.radii, rt.aspect, flow.sides);
      else mb.addSweptTube(rt.pts, rt.radii, flow.sides);
    }
    if (flow.sharedNecks) for (const nk of flow.sharedNecks) {
      beginChunk("tip", nk.tipId !== undefined ? nk.tipId : -1);
      mb.addSweptTube(nk.pts, nk.radii, flow.sides);
    }
    if (opts.supportCrotch !== false) {
      flow.gussets = buildCrotchFillets(flow, opts);
      for (const g of flow.gussets) {
        beginChunk("tip", g.tipId !== undefined ? g.tipId : -1);
        if (opts.crotchMode === "sphere") { if (g.sphere) mb.addJointSphere(g.sphere.p[0], g.sphere.p[1], g.sphere.p[2], g.sphere.r); }
        else mb.addSweptTube(g.pts, g.radii, 12);
      }
    }
  }

  for (let i = 0; i < tips.length; i++) {
    const tp = tips[i];
    if (tp.trunkIds.length === 0) continue;
    beginChunk("tip", tp.id);
    if (flow && flow.tipsRouted.has(tp.id)) {
      // Routes already carry the late taper to the exact contact; keep the contact sphere.
      mb.addJointSphere(tp.contactX, tp.contactY, tp.contactZ, tp.tipDiameterMm * 0.5);
      continue;
    }
    mb.addJointSphere(tp.neckX, tp.neckY, tp.neckZ, opts.neckDiameterMm * 0.52);
    if (tp.dimple && tp.dimpleNeckPt) {
      const rp = tp.dimplePlugRadiusMm || (tp.tipDiameterMm * 0.5);
      // Lower cone stops at the subflush fracture neck inside the dimple (radial clearance to dimple rim!)
      mb.addFrustum(
        tp.neckX, tp.neckY, tp.neckZ,
        tp.dimpleNeckPt[0], tp.dimpleNeckPt[1], tp.dimpleNeckPt[2],
        opts.neckDiameterMm * 0.5, Math.min(rp + 0.02, opts.neckDiameterMm * 0.5),
        Math.max(8, sides - 2)
      );
      mb.addJointSphere(tp.dimpleNeckPt[0], tp.dimpleNeckPt[1], tp.dimpleNeckPt[2], rp + 0.01);
      // Short straight subflush plug embeds into the recessed dimple floor
      mb.addFrustum(
        tp.dimpleNeckPt[0], tp.dimpleNeckPt[1], tp.dimpleNeckPt[2],
        tp.contactX, tp.contactY, tp.contactZ,
        rp, rp,
        Math.max(8, sides - 2)
      );
    } else if (tipTapers && tipTapers.has(tp.id)) {
      // Refined late taper: smooth C1 radius profile from the thick approach at the neck
      // down to the unchanged contact radius.
      const tt = tipTapers.get(tp.id);
      const smp = tt.samples;
      const lerp = (u) => [
        tp.neckX + (tp.contactX - tp.neckX) * u,
        tp.neckY + (tp.contactY - tp.neckY) * u,
        tp.neckZ + (tp.contactZ - tp.neckZ) * u,
      ];
      const tPts = [], tR = [];
      for (let k = 0; k < smp.length; k++) { tPts.push(lerp(smp[k].u)); tR.push(smp[k].r); }
      mb.addSweptTube(tPts, tR, 12);
      mb.addJointSphere(tp.contactX, tp.contactY, tp.contactZ, tp.tipDiameterMm * 0.5);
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

  // (Refined swept arms are continuous tubes; no intermediate joint spheres are meshed.)

  beginChunk("shared", -1);
  for (let i = 0; i < bladeEdges.length; i++) {
    const bl = bladeEdges[i];
    if (bl && bl.feedMode === "tree" && !bl.undersideButtress) {
      bl.feedBranches = branches.filter((br) => br && br.bladeId === bl.id && (br.kind === "blade_feed" || br.bladeId !== undefined));
    }
    emitNotchedBladeMesh(mb, bl, grid, pointMinDistToGrid);
  }
  emitRelocatedStarterAttachments(mb, bladeEdges, [branches, braces, windowTies, trunks], grid, pointMinDistToGrid);

  for (let i = 0; i < braces.length; i++) {
    const br = braces[i];
    mb.addFrustum(br.x0, br.y0, br.z0, br.x1, br.y1, br.z1, braceR, braceR, Math.max(8, sides - 2));
  }

  for (let i = 0; i < windowTies.length; i++) {
    const wt = windowTies[i];
    const r = wt.diameterMm * 0.5;
    mb.addFrustum(wt.x0, wt.y0, wt.z0, wt.x1, wt.y1, wt.z1, r, r, 8);
  }

  beginChunk("shared", -1);
  let supportPositions = mb.toFloat32Array();
  const connectedTips = tips.filter(tp => tp.trunkIds.length > 0);
  const redundantTips = connectedTips.filter(tp => tp.trunkIds.length >= 2);
  const runtimeMs = now() - t0;

  const peelContacts = [];
  for (let i = 0; i < connectedTips.length; i++) {
    const tp = connectedTips[i];
    let minRootDist = 2.0;
    for (let k = 0; k < tp.trunkIds.length; k++) {
      const tr = trunks[tp.trunkIds[k]];
      const d = Math.hypot(tp.x - tr.rootX, tp.y - tr.rootY);
      if (d < minRootDist) minRootDist = d;
    }
    peelContacts.push({
      longMm: tp.x,
      shortMm: tp.y,
      zMm: tp.z,
      kind: "tip",
      tipDiameterMm: tp.tipDiameterMm,
      neckDiameterMm: opts.neckDiameterMm,
      trunkDiameterMm: (() => {
        if (!tp.trunkIds.length) return opts.trunkDiameterMm;
        let sum = 0;
        for (let k = 0; k < tp.trunkIds.length; k++) sum += trunks[tp.trunkIds[k]].diameterMm;
        return Number((sum / tp.trunkIds.length).toFixed(2));
      })(),
      heightMm: tp.z,
      lateralOffsetMm: Math.min(10.0, Math.max(1.2, minRootDist * 0.35)),
      trunkCount: tp.trunkIds.length,
      braceSpacingMm: opts.enableCrossBracing ? opts.braceSpacingZMm : 0,
    });
  }
  // Directional arm-section properties per tip contact (only when elliptical arms are active),
  // so support mechanics and Monte Carlo can model the vertical gain and the sideways trade-off.
  if (flow && stiffnessRefinement && stiffnessRefinement.directionalMechanics &&
      Number(stiffnessRefinement.armSectionAspect ?? 1) > 1.0001 && stiffnessRefinement.ellipticalArmCount > 0) {
    const byTip = new Map();
    for (const row of stiffnessRefinement.directionalMechanics.routes) {
      if (!byTip.has(row.tipId)) byTip.set(row.tipId, []);
      byTip.get(row.tipId).push(row);
    }
    for (let i = 0; i < connectedTips.length && i < peelContacts.length; i++) {
      const rows = byTip.get(connectedTips[i].id);
      if (!rows || !rows.length) continue;
      const mean = (f) => rows.reduce((acc, r) => acc + f(r), 0) / rows.length;
      peelContacts[i].armSectionDirectional = {
        IvMm4: mean((r) => r.IvMm4),
        IlMm4: mean((r) => r.IlMm4),
        SvMm3: mean((r) => r.SvMm3),
        SlMm3: mean((r) => r.SlMm3),
        verticalStiffnessRatio: mean((r) => r.verticalStiffnessRatio),
        lateralDeflectionRatio: mean((r) => r.lateralDeflectionRatio),
        stressMarginRatio: mean((r) => r.stressMarginRatio),
        lateralStressRatio: mean((r) => r.lateralStressRatio),
        azimuthRad: rows[0].azimuthRad,
        transitionKt: Math.max(...rows.map((r) => r.transitionKt)),
        transitionKtRatio: Math.max(...rows.map((r) => r.transitionKtRatio)),
        routeCount: rows.length,
      };
    }
  }
  const bContacts = bladePeelContacts(bladeEdges, opts);
  for (let i = 0; i < bContacts.length; i++) peelContacts.push(bContacts[i]);

  const connectedTipSet = new Set(connectedTips.map((t) => t.id));
  const activeDimples = dimples.filter((d) => connectedTipSet.has(d.tipId));
  const bladeAudit = auditNotchedBlades(bladeEdges, opts);
  const dimpleAudit = auditSubflushDimples(activeDimples, connectedTips, tags);

  const bayAudit = auditBayRouting({ tips: connectedTips, trunks, branches, bays });
  const latticeAudit = auditLatticeRegularity(trunks, globalLattice, 0.02);
  const bladeFeedBranchesFinal = branches.filter((br) => br.kind === "blade_feed" || br.bladeId !== undefined);
  const bladeBackboneFeedCount = bladeFeedBranchesFinal.filter((br) => br.reusedBackbonePillar).length;
  const bladeDedicatedFeedCount = bladeFeedBranchesFinal.length - bladeBackboneFeedCount;
  const bladeAnchorsTotal = bladeEdges.reduce((s, bl) => s + (bl.feedAnchors ? bl.feedAnchors.length : 0), 0);
  const bladeBackboneAnchorCount = bladeEdges.reduce((s, bl) => s + (bl.feedAnchors ? bl.feedAnchors.filter((a) => a.backboneReused).length : 0), 0);
  const bladeUnlinkedAnchors = bladeEdges.reduce((s, bl) => s + (Number(bl.unlinkedAnchorCount) || 0), 0);
  const bladeBayIds = new Set(trunks.filter((tr) => tr.bladeId !== undefined).map((tr) => tr.bayId));
  const bladeLinkage = {
    bladeCount: bladeEdges.length,
    anchorsTotal: bladeAnchorsTotal,
    linkedAnchors: bladeAnchorsTotal - bladeUnlinkedAnchors,
    unlinkedAnchors: bladeUnlinkedAnchors,
    backboneReusedAnchors: bladeBackboneAnchorCount,
    dedicatedOnlyAnchors: Math.max(0, (bladeAnchorsTotal - bladeUnlinkedAnchors) - bladeBackboneAnchorCount),
    backboneFeedBranches: bladeBackboneFeedCount,
    dedicatedFeedBranches: bladeDedicatedFeedCount,
    extendedPillars: bladeFeedStats.extendedPillars || 0,
    bladeBayCount: bladeBayIds.size,
  };

  const printability = analyzeSupportPrintability({
    trunks,
    branches,
    braces,
    tips: connectedTips,
    roots,
    windowTies,
    blades: bladeEdges,
    bladeAudit,
    dimpleAudit,
  });

  const islandClosure = closeResidualIslands(positions, supportPositions, grid, tags, opts, { trunks, branches, braces, blades: bladeEdges });
  supportPositions = islandClosure.positions;

  return {
    positions: supportPositions,
    touchupSnapshot: buildTouchupSnapshot({
      positions: supportPositions,
      chunks: touchupChunks,
      tips: connectedTips,
      trunks,
      roots,
      peelContacts,
      flow,
      options: opts,
      statsTipCount: connectedTips.length,
      triCount: mb.triCount,
    }),
    stiffnessRefinement,
    stiffnessReport: stiffnessRefinement,
    flowRoutes: flow ? flow.routes : null,
    printability,
    bladeAudit,
    dimpleAudit,
    sliceTips: sliceMeta,
    bays,
    lattice: globalLattice,
    latticeAudit,
    bayAudit,
    bladeLinkage,
    islandClosureReport: islandClosure.report,
    triCount: mb.triCount,
    roots,
    trunks,
    branches,
    tips: connectedTips,
    allCandidateTips: tips,
    blades: bladeEdges,
    windowTies,
    braces,
    rafts,
    dimples: activeDimples,
    skippedDimples,
    peelContacts,
    requestedStyle: styleResolution.requestedStyle,
    resolvedStyle: styleResolution.resolvedStyle,
    styleReason: styleResolution.styleReason,
    styleMetrics: styleResolution.metrics,
    options: opts,
    stats: {
      requestedStyle: styleResolution.requestedStyle,
      resolvedStyle: styleResolution.resolvedStyle,
      styleReason: styleResolution.styleReason,
      triCount: mb.triCount,
      rootCount: roots.length,
      trunkCount: trunks.length,
      branchCount: branches.length,
      tipCount: connectedTips.length,
      bayCount: bays.filter((b) => b.trunkIds.length > 0).length,
      totalBayGridCells: bays.length,
      verticalTrunkCount: trunks.filter((t) => t.isVertical).length,
      latticePitchMm: latticeAudit.latticePitchMm,
      latticeFullPitchCount: latticeAudit.fullPitchCount,
      latticeHalfPitchCount: latticeAudit.halfPitchCount,
      latticeOffGridCount: latticeAudit.offGridCount,
      latticeOnPct: latticeAudit.onLatticePct,
      latticeMaxDeviationMm: latticeAudit.maxDeviationMm,
      tipGrades: {
        heavy: connectedTips.filter((t) => t.tipGrade === "heavy").length,
        medium: connectedTips.filter((t) => t.tipGrade === "medium").length,
        light: connectedTips.filter((t) => t.tipGrade === "light").length,
      },
      candidateTipGrades: tipGradeCounts,
      zBandReinforcement: reinforceZBands.length ? zBandReinforcement : null,
      antiRockOutriggers,
      seededIslands,
      residualIslandClosure: islandClosure.report,
      sliceCount: sliceMeta ? sliceMeta.sliceCount : 0,
      sliceIslandCount: sliceMeta ? sliceMeta.islandComponentCount : 0,
      sliceOverhangTipCount: connectedTips.filter((t) => t.source === "slice_overhang").length,
      sliceIslandTipCount: connectedTips.filter((t) => t.source === "slice_island").length,
      redundantTipCount: redundantTips.length,
      redundantTipPct: bayAudit.redundantTipPct,
      crossBayBranchCount: bayAudit.crossBayBranchLinks,
      crossBayXYIntersections: bayAudit.crossBayXYIntersections,
      intraBayXYIntersections: bayAudit.intraBayXYIntersections,
      maxTipBranchLenMm: bayAudit.maxBranchLenMm,
      maxBladeFeedLenMm: Number(bladeFeedBranchesFinal.reduce((m, br) => Math.max(m, Math.hypot(br.x1 - br.x0, br.y1 - br.y0, br.z1 - br.z0)), 0).toFixed(1)),
      pillarDiameterRangeMm: trunks.length
        ? [Number(Math.min(...trunks.map((t) => t.diameterMm)).toFixed(2)), Number(Math.max(...trunks.map((t) => t.diameterMm)).toFixed(2))]
        : [0, 0],
      braceDiameterMm: Number(opts.braceDiameterMm.toFixed(2)),
      bladeCount: bladeEdges.length,
      bladeToothCount: bladeAudit.totalTeeth,
      bladeAnchorsTotal: bladeLinkage.anchorsTotal,
      bladeUnlinkedAnchors: bladeLinkage.unlinkedAnchors,
      bladeBackboneReusedAnchors: bladeLinkage.backboneReusedAnchors,
      bladeDedicatedOnlyAnchors: bladeLinkage.dedicatedOnlyAnchors,
      bladeBackboneFeedBranches: bladeLinkage.backboneFeedBranches,
      bladeDedicatedFeedBranches: bladeLinkage.dedicatedFeedBranches,
      bladeExtendedPillars: bladeLinkage.extendedPillars,
      bladeBayCount: bladeLinkage.bladeBayCount,
      windowTieCount: windowTies.length,
      braceCount: braces.length,
      crossBayBraceCount: printability.crossBayBraceCount || 0,
      intraBayBraceCount: braces.length - (printability.crossBayBraceCount || 0),
      raftCount: rafts.length,
      dimpleCount: activeDimples.length,
      dimpleSkippedCount: skippedDimples.length,
      cosmeticAvoidedCount: cosmetic.avoided,
      cosmeticFallbackCount: cosmetic.fallback,
      cosmeticRelocatedCount: cosmetic.relocated,
      minBraceAngleDeg: printability.minBraceAngleDeg,
      horizontalBraceCount: printability.horizontalBraceCount,
      minBranchAngleDeg: printability.minBranchAngleDeg,
      shallowBranchCount: printability.shallowBranchCount,
      orphanStrutCount: printability.orphanStrutCount,
      maxBranchFanout: printability.maxBranchFanout,
      printable: printability.printable,
      runtimeMs: Number(runtimeMs.toFixed(1)),
      stiffnessRefineMs: stiffnessRefinement.enabled ? stiffnessRefinement.runtimeMs : 0,
      sweptArmCount: stiffnessRefinement.enabled ? stiffnessRefinement.sweptArmCount : 0,
      straightArmCount: stiffnessRefinement.enabled ? stiffnessRefinement.straightArmCount : 0,
      partDiscontinuityCount: stiffnessRefinement.enabled ? stiffnessRefinement.partDiscontinuities.length : 0,
      partDiscontinuityBandsMm: stiffnessRefinement.enabled
        ? stiffnessRefinement.partDiscontinuities.map((b) => [b.zLoMm, b.zHiMm])
        : [],
    },
  };
}


// Additive residual-island closure. Runs on the finished support mesh, so the main tips,
// pillars, branches, and blades are never moved or re-clustered. Each floating slice island
// that remains gets its own small support that ties back into the existing scaffold:
//  - a part island gets a tip at the island with a neck below it, branched (>= 45 deg) to the
//    nearest existing trunk/branch/brace/blade spine, or dropped on a vertical/offset pin;
//  - an island that no full-clearance route can reach gets a thin connector to the nearest
//    existing support below it, as long as the connector does not enter the part;
//  - a support island (a support feature starting in mid-air) gets a short vertical link down
//    to the support material below it.
// New island tips are not added to peelContacts: extra tip contacts lower the Monte Carlo
// confidence even when they duplicate existing contacts, and these tips sit beside supports
// that are already counted.
function highestSurfaceBelow(positions, x, y, z, minDrop) {
  let best = -Infinity;
  for (let t = 0; t < positions.length; t += 9) {
    const az = positions[t + 2], bz = positions[t + 5], cz = positions[t + 8];
    if (Math.max(az, bz, cz) < best) continue;
    const ax = positions[t], ay = positions[t + 1];
    const bx = positions[t + 3], by = positions[t + 4];
    const cx = positions[t + 6], cy = positions[t + 7];
    const d = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
    if (Math.abs(d) < 1e-12) continue;
    const l1 = ((by - cy) * (x - cx) + (cx - bx) * (y - cy)) / d;
    const l2 = ((cy - ay) * (x - cx) + (ax - cx) * (y - cy)) / d;
    const l3 = 1 - l1 - l2;
    if (l1 < -1e-9 || l2 < -1e-9 || l3 < -1e-9) continue;
    const zz = l1 * az + l2 * bz + l3 * cz;
    if (zz <= z - minDrop && zz > best) best = zz;
  }
  return best;
}

// Island tip: stays at the neck radius through the approach, then tapers smoothly over the
// last short length down to the contact radius (no joint sphere, no abrupt radius step).
function addIslandTip(mb, x, y, neckZ, topZ, neckR, tipR) {
  const taperLen = Math.min(0.9, Math.max(0.2, (topZ - neckZ) * 0.45));
  const taperZ = topZ - taperLen;
  if (taperZ > neckZ + 0.05) mb.addFrustum(x, y, neckZ, x, y, taperZ, neckR, neckR, 8);
  mb.addFrustum(x, y, Math.max(neckZ, taperZ), x, y, topZ, neckR, tipR, 8);
}

function closeResidualIslands(partPositions, supportPositions, grid, tags, opts, structure) {
  const report = { checked: 0, partIslands: 0, supportIslands: 0, closedByBranch: 0, closedByPin: 0, closedByConnector: 0, closedByPartStrut: 0, closedByLink: 0, skippedProtected: 0, unresolved: 0 };
  if (opts.closeResidualIslands === false) return { positions: supportPositions, report: null };
  const { trunks, branches, braces, blades } = structure;
  const raftTop = opts.enableSplitRafts ? Number(opts.raftThicknessMm ?? 0.8) : 0.0;
  let positions = supportPositions;
  const tipR = Math.max(0.2, Number(opts.criticalTipDiameterMm ?? 0.48) * 0.5);
  const neckR = Math.max(tipR, Number(opts.neckDiameterMm ?? 0.78) * 0.5);
  const branchR = Math.max(0.35, Math.min(Number(opts.branchDiameterMm ?? 0.96) * 0.5, neckR));
  const minClear = Number(opts.minClearanceMm ?? 0.55);
  const noTouchClear = Number(opts.noTouchClearanceMm ?? 1.5);
  const maxSpan = Math.max(6, Number(opts.maxBranchSpanMm ?? 10));

  const skeleton = [];
  for (const t of trunks) for (const s of t.segments || []) skeleton.push({ x0: s.x0, y0: s.y0, z0: s.z0, x1: s.x1, y1: s.y1, z1: s.z1 });
  for (const b of branches) skeleton.push({ x0: b.x0, y0: b.y0, z0: b.z0, x1: b.x1, y1: b.y1, z1: b.z1 });
  for (const b of braces) skeleton.push({ x0: b.x0, y0: b.y0, z0: b.z0, x1: b.x1, y1: b.y1, z1: b.z1 });
  for (const bl of blades) {
    const ss = bl.spineSamples || [];
    for (let i = 0; i + 1 < ss.length; i++) {
      const a = ss[i], b = ss[i + 1];
      skeleton.push({ x0: a.x, y0: a.y, z0: (a.zBot + a.zTop) * 0.5, x1: b.x, y1: b.y, z1: (b.zBot + b.zTop) * 0.5 });
    }
  }

  const findIslands = () => {
    const combined = new Float32Array(partPositions.length + positions.length);
    combined.set(partPositions, 0);
    combined.set(positions, partPositions.length);
    const sl = sliceMesh(combined, 0.05);
    return (sl.islandList || []).filter((i) => !i.on_plate && i.z >= 1.2);
  };
  const isProtected = (x, y, z) => {
    if (!tags) return false;
    if (pointMinDistToGrid(grid, x, y, z, 0.6, CLASS_NO_TOUCH) < 0.35) return true;
    if (!opts.allowAestheticIslandSeeds && pointMinDistToGrid(grid, x, y, z, 0.6, CLASS_AESTHETIC) < 0.35) return true;
    return false;
  };

  const handled = [];
  let finalFloatingIslands = null;
  for (let pass = 0; pass < 3; pass++) {
    const islands = findIslands();
    if (pass === 0) report.checked = islands.length;
    if (!islands.length) { finalFloatingIslands = []; break; }
    const clusters = [];
    for (const f of islands) {
      if (handled.some((h) => Math.hypot(h.x - f.x, h.y - f.y) < 0.2 && Math.abs(h.z - f.z) < 0.12)) continue;
      clusters.push({ x: f.x, y: f.y, z: f.z, items: [f] });
    }
    if (!clusters.length) { finalFloatingIslands = islands; break; }
    const mb = new MeshBuilder(256);
    let addedAny = false;
    const partStrutsThisPass = [];
    for (const c of clusters) {
      const x = c.x, y = c.y, z = c.z;
      handled.push({ x, y, z });
      const partD = pointMinDistToGrid(grid, x, y, z, 2.0, -1);
      const isPart = partD < 0.3;
      let done = false;
      if (isPart) {
        report.partIslands++;
        if (isProtected(x, y, z)) { report.skippedProtected++; continue; }
        const neckZ = Math.max(raftTop + 0.3, z - 2.2);
        // Verify the vertical tip neck from neckZ up to just below the island does not pierce a solid floor.
        const neckClear = (z - neckZ <= 0.45) || segmentClearanceCheck(grid, x, y, neckZ, x, y, z - 0.35, 0.05, noTouchClear, tipR * 0.8, 0, 0.15).ok;
        // Branch to existing scaffold
        const cands = [];
        for (const s of skeleton) {
          const steps = 10;
          for (let k = 0; k <= steps; k++) {
            const u = k / steps;
            const ax = s.x0 + (s.x1 - s.x0) * u, ay = s.y0 + (s.y1 - s.y0) * u, az = s.z0 + (s.z1 - s.z0) * u;
            const lat = Math.hypot(ax - x, ay - y);
            const dz = neckZ - az;
            if (dz < 0.3) continue;
            const len = Math.hypot(lat, dz);
            if (len > maxSpan + 0.5) continue;
            if (lat > 0.6 && Math.atan2(dz, lat) < Math.PI / 4) continue;
            cands.push({ ax, ay, az, len, pin: false });
          }
        }
        if (neckZ - raftTop > 0.3) cands.push({ ax: x, ay: y, az: raftTop, len: neckZ - raftTop, pin: true });
        cands.sort((a, b) => a.len - b.len);
        for (const cd of (neckClear ? cands : [])) {
          const r = cd.pin ? 0.5 : branchR;
          const chk = segmentClearanceCheck(grid, cd.ax, cd.ay, cd.az, x, y, neckZ, minClear, noTouchClear, r, 0.3, 0.2);
          if (!chk.ok) continue;
          addIslandTip(mb, x, y, neckZ, z + 0.05, neckR, tipR);
          if (cd.pin) { mb.addFrustum(x, y, raftTop, x, y, neckZ, 0.55, neckR, 8); report.closedByPin++; }
          else { mb.addFrustum(cd.ax, cd.ay, cd.az, x, y, neckZ, branchR, neckR * 0.9, 8); report.closedByBranch++; }
          done = true;
          break;
        }
        // Offset pin beside the island when the column straight below is blocked
        if (!done && neckClear) {
          for (let rad = 0.8; rad <= 6.0 && !done; rad += 0.4) {
            for (let ai = 0; ai < 24 && !done; ai++) {
              const th = (ai * Math.PI) / 12;
              const px = x + rad * Math.cos(th), py = y + rad * Math.sin(th);
              const top = neckZ - rad;
              if (top < raftTop + 0.3) continue;
              const c1 = segmentClearanceCheck(grid, px, py, raftTop, px, py, top, minClear, noTouchClear, 0.5, 0, 0);
              if (!c1.ok) continue;
              const c2 = segmentClearanceCheck(grid, px, py, top, x, y, neckZ, minClear, noTouchClear, branchR, 0.2, 0.2);
              if (!c2.ok) continue;
              addIslandTip(mb, x, y, neckZ, z + 0.05, neckR, tipR);
              mb.addFrustum(px, py, raftTop, px, py, top, 0.55, 0.5, 8);
              mb.addFrustum(px, py, top, x, y, neckZ, branchR, neckR * 0.9, 8);
              report.closedByPin++;
              done = true;
            }
          }
        }
      } else {
        report.supportIslands++;
        const below = highestSurfaceBelow(positions, x, y, z, 0.08);
        if (Number.isFinite(below) && z - below < 12) {
          const chk = segmentClearanceCheck(grid, x, y, below, x, y, z, 0.1, 0.1, 0.2, 0.05, 0.05, true);
          if (chk.ok) {
            mb.addFrustum(x, y, below - 0.05, x, y, z + 0.05, 0.22, 0.22, 8);
            report.closedByLink++;
            done = true;
          }
        }
      }
      // Last resort: thin connector from the nearest existing support below to the island,
      // allowed only when it does not enter the part.
      if (!done) {
        let best = null;
        const sp = positions;
        const seen = new Set();
        for (let i = 0; i < sp.length; i += 3) {
          const ax = sp[i], ay = sp[i + 1], az = sp[i + 2];
          const dz = z - az;
          if (dz < 0.15 || dz > 6) continue;
          const lat = Math.hypot(ax - x, ay - y);
          if (lat > 5) continue;
          const key = ax.toFixed(1) + "," + ay.toFixed(1) + "," + az.toFixed(1);
          if (seen.has(key)) continue;
          seen.add(key);
          const len = Math.hypot(lat, dz);
          if (!best || len < best.len) {
            const r = 0.18;
            const endExcl = isPart ? 0.25 : 0.05;
            const chk = segmentClearanceCheck(grid, ax, ay, az, x, y, z + 0.02, 0.08, 0.08, r, 0.1, endExcl);
            if (chk.ok) best = { ax, ay, az, len };
          }
        }
        if (best) {
          mb.addFrustum(best.ax, best.ay, best.az, x, y, z + 0.04, 0.2, 0.18, 8);
          if (isPart) mb.addFrustum(x, y, z - 0.35, x, y, z + 0.04, tipR, tipR * 0.7, 8);
          report.closedByConnector++;
          done = true;
        }
      }
      // Part-on-part internal strut fallback for enclosed cavities / tunnel ceilings that cannot
      // reach the build plate or external scaffold from below. Never touches protected surfaces.
      if (!done && isPart) {
        if (partStrutsThisPass.some((p) => Math.hypot(p.x - x, p.y - y) < 0.9 && Math.abs(p.z - z) < 0.6)) {
          handled.pop();
          continue;
        }
        const strutR = Math.max(tipR, Math.min(neckR, 0.42));
        const tryFloor = (fx, fy) => {
          const floorZ = highestSurfaceBelow(partPositions, fx, fy, z, 0.35);
          if (!Number.isFinite(floorZ)) return false;
          const span = z - floorZ;
          if (span < 0.6 || span > 45) return false;
          const lat = Math.hypot(fx - x, fy - y);
          if (lat > 0.25 && span < lat) return false; // keep >= 45 deg
          if (isProtected(fx, fy, floorZ)) return false;
          const len = Math.hypot(lat, span);
          const localR = span < 2.5 ? tipR : strutR;
          const excl = Math.min(0.85, len * (span < 2.5 ? 0.35 : 0.25));
          const chk = segmentClearanceCheck(grid, fx, fy, floorZ, x, y, z, 0.12, noTouchClear, localR, excl, excl);
          if (!chk.ok) return false;
          const taper = Math.min(0.8, Math.max(0.2, len * 0.25));
          const uLo = taper / len;
          const uHi = 1 - taper / len;
          const xLo = fx + (x - fx) * uLo, yLo = fy + (y - fy) * uLo, zLo = floorZ + span * uLo;
          const xHi = fx + (x - fx) * uHi, yHi = fy + (y - fy) * uHi, zHi = floorZ + span * uHi;
          mb.addFrustum(fx, fy, floorZ - 0.05, xLo, yLo, zLo, tipR, localR, 8);
          if (uHi > uLo + 0.02) mb.addFrustum(xLo, yLo, zLo, xHi, yHi, zHi, localR, localR, 8);
          mb.addFrustum(uHi > uLo ? xHi : xLo, uHi > uLo ? yHi : yLo, uHi > uLo ? zHi : zLo, x, y, z + 0.05, localR, tipR, 8);
          partStrutsThisPass.push({ x, y, z });
          report.closedByPartStrut++;
          return true;
        };
        if (tryFloor(x, y)) {
          done = true;
        } else {
          for (let rad = 0.8; rad <= 3.0 && !done; rad += 0.7) {
            for (let ai = 0; ai < 8 && !done; ai++) {
              const th = (ai * Math.PI) / 4;
              if (tryFloor(x + rad * Math.cos(th), y + rad * Math.sin(th))) done = true;
            }
          }
        }
      }
      if (!done) report.unresolved++;
      if (done) addedAny = true;
    }
    if (!addedAny) { finalFloatingIslands = islands; break; }
    const extra = mb.toFloat32Array();
    const merged = new Float32Array(positions.length + extra.length);
    merged.set(positions, 0);
    merged.set(extra, positions.length);
    positions = merged;
  }
  if (finalFloatingIslands === null) finalFloatingIslands = findIslands();
  report.finalFloatingIslands = finalFloatingIslands;
  return { positions, report };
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


function buildTouchupSnapshot(src) {
  const opts = src.options || {};
  const tips = (src.tips || []).map((tp, index) => ({
    id: tp.id,
    index,
    x: tp.x, y: tp.y, z: tp.z,
    nx: tp.nx, ny: tp.ny, nz: tp.nz,
    tipGrade: tp.tipGrade || "medium",
    tipDiameterMm: tp.tipDiameterMm,
    trunkIds: Array.isArray(tp.trunkIds) ? tp.trunkIds.slice() : [],
    contactX: tp.contactX ?? tp.x,
    contactY: tp.contactY ?? tp.y,
    contactZ: tp.contactZ ?? tp.z,
    neckX: tp.neckX, neckY: tp.neckY, neckZ: tp.neckZ,
    bayId: tp.bayId,
  }));
  const trunks = (src.trunks || []).map((tr) => ({
    id: tr.id,
    bayId: tr.bayId,
    rootX: tr.rootX, rootY: tr.rootY,
    hubX: tr.hubX, hubY: tr.hubY, hubZ: tr.hubZ,
    diameterMm: tr.diameterMm,
    z0: tr.segments && tr.segments.length ? tr.segments[0].z0 : 0.55,
  }));
  const routes = src.flow && src.flow.routes ? src.flow.routes.map((rt) => ({
    tipId: rt.tipId,
    trunkId: rt.trunkId,
    pts: rt.pts.map((p) => [p[0], p[1], p[2]]),
    radii: rt.radii.slice(),
    aspect: rt.aspect ? rt.aspect.slice() : null,
    neck: rt.neck ? [rt.neck[0], rt.neck[1], rt.neck[2]] : null,
  })) : [];
  const tipPeel = [];
  const bladePeel = [];
  for (const c of src.peelContacts || []) {
    if (c && c.kind === "tip") tipPeel.push(c);
    else bladePeel.push(c);
  }
  return {
    chunks: src.chunks,
    flowSides: src.flow && src.flow.sides ? src.flow.sides : 16,
    tips,
    trunks,
    routes,
    tipPeelContacts: tipPeel,
    bladePeelContacts: bladePeel,
    grades: {
      light: Number(opts.lightTipDiameterMm ?? 0.30),
      medium: Number(opts.mediumTipDiameterMm ?? opts.tipDiameterMm ?? 0.45),
      heavy: Number(opts.heavyTipDiameterMm ?? 0.58),
    },
    neckDiameterMm: Number(opts.neckDiameterMm ?? 0.78),
    branchDiameterMm: Number(opts.branchDiameterMm ?? 0.96),
    trunkDiameterMm: Number(opts.trunkDiameterMm ?? 1.40),
    bayReachMm: Math.max(6.8, Number(opts.maxBranchLateralMm ?? 6.8)),
    armSectionAspect: Number(opts.armSectionAspect ?? 1.4),
    raftThicknessMm: opts.enableSplitRafts === false ? 0 : Number(opts.raftThicknessMm ?? 0.8),
    cylinderSides: Number(opts.cylinderSides ?? 10),
    triCount: src.triCount,
  };
}
