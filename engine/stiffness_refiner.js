import { sliceMeshAtZ } from "./stl_slice.js";
// stiffness_refiner.js - Post-gross-structure stiffness-gradient refinement (CM-83)
// Zero-dependency ES module (Browser Web Workers and Node).
//
// Runs after the final gross support structure is selected and before tessellation:
//   Pass 1: flag part stiffness discontinuities along Z (read-only on the part) and mark
//           tip arms whose contact sits near a flagged band.
//   Pass 2: gated smooth sweeping scaffold-to-tip arms (cubic Hermite, tangent to the
//           vertical pillar at the scaffold end and to the tip neck axis at the neck end).
//           Kept only when every sub-segment stays >= 45 deg, clearance to the part and
//           neighboring supports is preserved, and the knee turns are reduced.
//   Pass 3: smooth thickness profile along each arm: flared collar at the scaffold
//           junction -> thick stiff approach -> C1 late taper over the last short length
//           down to the unchanged contact radius.
//   Pass 4: final clearance / angle / contact verification with per-arm fallback.
// Scaffolding (roots, trunks, bays, braces, rafts, blades) is never modified.

const DEG = Math.PI / 180;
const now = () => (typeof performance !== "undefined" ? performance.now() : Date.now());

export const STIFFNESS_REFINE_DEFAULTS = Object.freeze({
  stiffnessRefine: true,
  stiffnessSweep: true,
  stiffnessMinAngleDeg: 45.05,
  stiffnessSweepMinArmMm: 2.6,
  stiffnessSweepMinKneeDeg: 12.0,
  stiffnessSweepSegments: 8,
  stiffnessApproachScale: 1.0,
  stiffnessFlareScale: 1.22,
  stiffnessLateTaperMinMm: 1.2,
  stiffnessLateTaperMaxMm: 2.2,
  stiffnessMaxDrDs: 0.16,
  stiffnessNeighborClearMm: 0.30,
  stiffnessPartClearMm: 0.55,
  partDiscontinuityStepMm: 1.0,
  partDiscontinuityPixelMm: 0.75,
  partDiscontinuityJumpRatio: 1.35,
});

// ------------------------------------------------------------------ small helpers
const vsub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const vlen = (a) => Math.hypot(a[0], a[1], a[2]);
const vnorm = (a) => { const l = vlen(a) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
const vdist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
function angleBetweenDeg(a, b) {
  const la = vlen(a), lb = vlen(b);
  if (la < 1e-9 || lb < 1e-9) return 0;
  const c = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (la * lb);
  return Math.acos(Math.max(-1, Math.min(1, c))) / DEG;
}
function elevationDeg(a, b) {
  const dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2];
  if (dz <= 0) return dz === 0 ? 0 : -1;
  return Math.atan2(dz, Math.hypot(dx, dy)) / DEG;
}
const smoothstep = (u) => { u = Math.max(0, Math.min(1, u)); return u * u * (3 - 2 * u); };
const smootherstepUnused = (u) => { u = Math.max(0, Math.min(1, u)); return u * u * u * (u * (u * 6 - 15) + 10); };

// ------------------------------------------------------------------ Part stiffness discontinuities
// Cross-section area and second moments (Ix, Iy about the section centroid) per Z slice,
// from oriented triangle/plane intersection segments (consistent for closed meshes).
// Raster (even-odd scanline) section: robust for shells, cavities and multi-body parts.
// Same even-odd scanline section as sliceMeshAtZ, restricted to triangles spanning z via
// precomputed z-buckets (identical numeric result, far fewer triangle visits).
function sliceSectionFast(mesh, z, px) {
  const { triCount, verts, bounds } = mesh;
  if (z <= bounds.zMin || z >= bounds.zMax) return { empty: true };
  const bk = mesh.buckets;
  let list;
  if (bk) {
    const bi = Math.max(0, Math.min(bk.n - 1, Math.floor((z - bounds.zMin) * bk.inv)));
    list = bk.lists[bi];
  } else {
    list = null;
  }
  const segs = [];
  let sMinU = Infinity, sMaxU = -Infinity, sMinV = Infinity, sMaxV = -Infinity;
  const count = list ? list.length : triCount;
  for (let q = 0; q < count; q++) {
    const t = list ? list[q] : q;
    if (mesh.triZMin[t] > z || mesh.triZMax[t] < z) continue;
    const b = t * 9;
    const u0 = verts[b], v0 = verts[b + 1], z0 = verts[b + 2];
    const u1 = verts[b + 3], v1 = verts[b + 4], z1 = verts[b + 5];
    const u2 = verts[b + 6], v2 = verts[b + 7], z2 = verts[b + 8];
    let pu0 = 0, pv0 = 0, pu1 = 0, pv1 = 0, hits = 0;
    for (let e = 0; e < 3; e++) {
      let au, av, az, bu, bv, bz;
      if (e === 0) { au = u0; av = v0; az = z0; bu = u1; bv = v1; bz = z1; }
      else if (e === 1) { au = u1; av = v1; az = z1; bu = u2; bv = v2; bz = z2; }
      else { au = u2; av = v2; az = z2; bu = u0; bv = v0; bz = z0; }
      if ((az <= z && bz > z) || (bz <= z && az > z)) {
        const frac = (z - az) / (bz - az);
        const iu = au + frac * (bu - au);
        const iv = av + frac * (bv - av);
        if (hits === 0) { pu0 = iu; pv0 = iv; } else { pu1 = iu; pv1 = iv; }
        hits++;
      }
    }
    if (hits === 2) {
      const len = Math.hypot(pu1 - pu0, pv1 - pv0);
      if (len > 1e-5) {
        segs.push(pu0, pv0, pu1, pv1);
        if (pu0 < sMinU) sMinU = pu0; if (pu0 > sMaxU) sMaxU = pu0;
        if (pu1 < sMinU) sMinU = pu1; if (pu1 > sMaxU) sMaxU = pu1;
        if (pv0 < sMinV) sMinV = pv0; if (pv0 > sMaxV) sMaxV = pv0;
        if (pv1 < sMinV) sMinV = pv1; if (pv1 > sMaxV) sMaxV = pv1;
      }
    }
  }
  if (segs.length === 0) return { empty: true };
  const pad = px;
  const longMin = sMinU - pad, longMax = sMaxU + pad;
  const shortMin = sMinV - pad, shortMax = sMaxV + pad;
  const nLong = Math.max(2, Math.ceil((longMax - longMin) / px));
  const nShort = Math.max(2, Math.ceil((shortMax - shortMin) / px));
  const mask = new Uint8Array(nLong * nShort);
  const crossings = [];
  for (let j = 0; j < nShort; j++) {
    const v = shortMin + (j + 0.5) * px;
    crossings.length = 0;
    for (let s = 0; s < segs.length; s += 4) {
      const v0 = segs[s + 1], v1 = segs[s + 3];
      if ((v0 <= v && v1 > v) || (v1 <= v && v0 > v)) {
        const t = (v - v0) / (v1 - v0);
        crossings.push(segs[s] + t * (segs[s + 2] - segs[s]));
      }
    }
    if (crossings.length < 2) continue;
    crossings.sort((a, b) => a - b);
    const rowOff = j * nLong;
    for (let k = 0; k + 1 < crossings.length; k += 2) {
      const i0 = Math.max(0, Math.floor((crossings[k] - longMin) / px));
      const i1 = Math.min(nLong - 1, Math.floor((crossings[k + 1] - longMin) / px));
      for (let i = i0; i <= i1; i++) mask[rowOff + i] = 1;
    }
  }
  return { empty: false, mask, nLong, nShort, bounds: { longMin, longMax, shortMin, shortMax } };
}

function buildZBuckets(mesh, bucketMm = 2.0) {
  const { triCount, triZMin, triZMax, bounds } = mesh;
  const n = Math.max(1, Math.ceil((bounds.zMax - bounds.zMin) / bucketMm) + 1);
  const lists = Array.from({ length: n }, () => []);
  const inv = 1 / bucketMm;
  for (let t = 0; t < triCount; t++) {
    let b0 = Math.floor((triZMin[t] - bounds.zMin) * inv);
    let b1 = Math.floor((triZMax[t] - bounds.zMin) * inv);
    if (b0 < 0) b0 = 0;
    if (b1 >= n) b1 = n - 1;
    for (let b = b0; b <= b1; b++) lists[b].push(t);
  }
  mesh.buckets = { n, inv, lists };
}

function rasterSection(mesh, z, px) {
  const sl = mesh.buckets ? sliceSectionFast(mesh, z, px) : sliceMeshAtZ(mesh, z, px);
  if (sl.empty || !sl.mask || !sl.mask.length) return { area: 0, ix: 0, iy: 0 };
  const { mask, nLong, nShort, bounds } = sl;
  const a1 = px * px;
  let n = 0, su = 0, sv = 0, suu = 0, svv = 0;
  for (let j = 0; j < nShort; j++) {
    const v = bounds.shortMin + (j + 0.5) * px;
    const off = j * nLong;
    for (let i = 0; i < nLong; i++) {
      if (!mask[off + i]) continue;
      const u = bounds.longMin + (i + 0.5) * px;
      n++; su += u; sv += v; suu += u * u; svv += v * v;
    }
  }
  if (!n) return { area: 0, ix: 0, iy: 0 };
  const cu = su / n, cv = sv / n;
  // Ix = integral v^2 dA, Iy = integral u^2 dA about the centroid, plus pixel self-inertia.
  const ix = (svv - n * cv * cv) * a1 + n * a1 * px * px / 12;
  const iy = (suu - n * cu * cu) * a1 + n * a1 * px * px / 12;
  return { area: n * a1, ix, iy };
}

/**
 * Detect sharp cross-section / bending-stiffness jumps in the part along Z.
 * Read-only: never modifies the input positions.
 * @returns {{ bands: Array, slices: number, stepMm: number }}
 */
export function detectPartStiffnessDiscontinuities(positions, options = {}) {
  const o = { ...STIFFNESS_REFINE_DEFAULTS, ...options };
  const nTris = Math.floor(positions.length / 9);
  if (!nTris) return { bands: [], slices: 0, stepMm: 0 };
  const triZMin = new Float32Array(nTris), triZMax = new Float32Array(nTris);
  let zMin = Infinity, zMax = -Infinity;
  for (let t = 0; t < nTris; t++) {
    const b = t * 9;
    const lo = Math.min(positions[b + 2], positions[b + 5], positions[b + 8]);
    const hi = Math.max(positions[b + 2], positions[b + 5], positions[b + 8]);
    triZMin[t] = lo; triZMax[t] = hi;
    if (lo < zMin) zMin = lo;
    if (hi > zMax) zMax = hi;
  }
  const H = zMax - zMin;
  if (!(H > 0.5)) return { bands: [], slices: 0, stepMm: 0 };
  let step = o.partDiscontinuityStepMm;
  const maxSlices = 600;
  if (H / step > maxSlices) step = H / maxSlices;
  const zs = [];
  for (let z = zMin + step * 0.5; z < zMax; z += step) zs.push(z);
  const mesh = { triCount: nTris, verts: positions, triZMin, triZMax, bounds: { zMin, zMax } };
  buildZBuckets(mesh, 2.0);
  const secs = zs.map((z) => rasterSection(mesh, z, o.partDiscontinuityPixelMm));
  // Floor keeps near-empty slices (tips, thin lips) from producing unbounded ratios.
  const ratio = (a, b) => Math.max(a, b) / Math.max(Math.min(a, b), 1.0);
  const flags = [];
  for (let i = 1; i < secs.length; i++) {
    const a = secs[i - 1], b = secs[i];
    if (a.area < 0.5 && b.area < 0.5) continue;
    const rA = ratio(a.area, b.area);
    const rI = (a.area >= 2.0 && b.area >= 2.0) ? Math.max(ratio(a.ix, b.ix), ratio(a.iy, b.iy)) : 1;
    // Compare stiffness proxy EI ~ E * I (E constant): use the governing second moment.
    const jump = Math.max(rA, rI);
    if (jump >= o.partDiscontinuityJumpRatio) {
      flags.push({ i, z: 0.5 * (zs[i - 1] + zs[i]), areaRatio: rA, inertiaRatio: rI, jump });
    }
  }
  // Merge consecutive flagged slice pairs into bands.
  const bands = [];
  for (const f of flags) {
    const last = bands[bands.length - 1];
    if (last && f.i - last.lastI <= 2) {
      last.zHi = f.z; last.lastI = f.i;
      last.areaRatio = Math.max(last.areaRatio, f.areaRatio);
      last.inertiaRatio = Math.max(last.inertiaRatio, f.inertiaRatio);
      last.jump = Math.max(last.jump, f.jump);
    } else {
      bands.push({ zLo: f.z, zHi: f.z, lastI: f.i, areaRatio: f.areaRatio, inertiaRatio: f.inertiaRatio, jump: f.jump });
    }
  }
  const out = bands.map((b, k) => {
    const sev = b.jump >= 3 ? "high" : b.jump >= 1.8 ? "medium" : "low";
    return {
      id: k,
      zLoMm: Number(b.zLo.toFixed(2)),
      zHiMm: Number(b.zHi.toFixed(2)),
      zMidMm: Number((0.5 * (b.zLo + b.zHi)).toFixed(2)),
      areaJumpRatio: Number(b.areaRatio.toFixed(2)),
      inertiaJumpRatio: Number(b.inertiaRatio.toFixed(2)),
      severity: sev,
    };
  });
  return { bands: out, slices: zs.length, stepMm: Number(step.toFixed(3)) };
}

// ------------------------------------------------------------------ arm grouping
function isBladeFeed(b) { return b.kind === "blade_feed" || b.bladeId !== undefined; }

function groupArms(branches, tipMap) {
  const groups = new Map();
  branches.forEach((b, idx) => {
    if (isBladeFeed(b) || !tipMap.has(b.tipId)) return;
    const key = b.tipId + "/" + b.trunkId;
    let g = groups.get(key);
    if (!g) { g = { key, tipId: b.tipId, trunkId: b.trunkId, segs: [] }; groups.set(key, g); }
    g.segs.push({ b, idx });
  });
  const arms = [];
  for (const g of groups.values()) {
    // Order segments from trunk attachment upward.
    g.segs.sort((p, q) => p.b.z0 - q.b.z0);
    const first = g.segs[0].b, last = g.segs[g.segs.length - 1].b;
    const pts = [[first.x0, first.y0, first.z0]];
    for (const s of g.segs) pts.push([s.b.x1, s.b.y1, s.b.z1]);
    arms.push({ ...g, start: pts[0], neck: pts[pts.length - 1], origPts: pts, r0: first.r0, r1: last.r1 });
  }
  return arms;
}

function polylineLength(pts) {
  let L = 0;
  for (let i = 1; i < pts.length; i++) L += vdist(pts[i - 1], pts[i]);
  return L;
}

// ------------------------------------------------------------------ Hermite sweep
function hermite(p0, m0, p1, m1, t) {
  const t2 = t * t, t3 = t2 * t;
  const h00 = 2 * t3 - 3 * t2 + 1, h10 = t3 - 2 * t2 + t, h01 = -2 * t3 + 3 * t2, h11 = t3 - t2;
  return [0, 1, 2].map((k) => h00 * p0[k] + h10 * m0[k] + h01 * p1[k] + h11 * m1[k]);
}

function buildSweep(p0, t0dir, p1, t1dir, a, b, n) {
  const L = vdist(p0, p1);
  const m0 = t0dir.map((v) => v * a * L);
  const m1 = t1dir.map((v) => v * b * L);
  const pts = [];
  for (let i = 0; i <= n; i++) pts.push(hermite(p0, m0, p1, m1, i / n));
  return pts;
}

function minElevation(pts) {
  let m = 90;
  for (let i = 1; i < pts.length; i++) m = Math.min(m, elevationDeg(pts[i - 1], pts[i]));
  return m;
}

// Max direction change (deg) at interior knots and at the two junctions with the
// vertical pillar below and the tip neck axis above.
function maxKneeTurn(pts, startDir, endDir) {
  let m = 0;
  m = Math.max(m, angleBetweenDeg(startDir, vsub(pts[1], pts[0])));
  for (let i = 1; i < pts.length - 1; i++) m = Math.max(m, angleBetweenDeg(vsub(pts[i], pts[i - 1]), vsub(pts[i + 1], pts[i])));
  m = Math.max(m, angleBetweenDeg(vsub(pts[pts.length - 1], pts[pts.length - 2]), endDir));
  return m;
}

// ------------------------------------------------------------------ clearance helpers
function segSegDist(p1, q1, p2, q2) {
  const d1 = vsub(q1, p1), d2 = vsub(q2, p2), r = vsub(p1, p2);
  const a = d1[0] * d1[0] + d1[1] * d1[1] + d1[2] * d1[2];
  const e = d2[0] * d2[0] + d2[1] * d2[1] + d2[2] * d2[2];
  const f = d2[0] * r[0] + d2[1] * r[1] + d2[2] * r[2];
  let s, t;
  const c = d1[0] * r[0] + d1[1] * r[1] + d1[2] * r[2];
  const b = d1[0] * d2[0] + d1[1] * d2[1] + d1[2] * d2[2];
  const den = a * e - b * b;
  if (den > 1e-12) s = Math.max(0, Math.min(1, (b * f - c * e) / den)); else s = 0;
  t = (b * s + f) / (e || 1e-12);
  if (t < 0) { t = 0; s = Math.max(0, Math.min(1, -c / (a || 1e-12))); }
  else if (t > 1) { t = 1; s = Math.max(0, Math.min(1, (b - c) / (a || 1e-12))); }
  const c1 = [p1[0] + d1[0] * s, p1[1] + d1[1] * s, p1[2] + d1[2] * s];
  const c2 = [p2[0] + d2[0] * t, p2[1] + d2[1] * t, p2[2] + d2[2] * t];
  return vdist(c1, c2);
}

// ------------------------------------------------------------------ radius profile
// Arc-length profile from scaffold junction (s=0) to contact (s=Ltot).
function makeProfile({ rFlare, rApproach, rNeckEnd, rContact, sNeck, Ltot, flareLen, taperLen, taperNeck }) {
  const sTaper = Math.max(flareLen, sNeck + (Ltot - sNeck) - taperLen);
  return function rAt(s) {
    if (s <= flareLen && flareLen > 1e-6) {
      return rApproach + (rFlare - rApproach) * (1 - smoothstep(s / flareLen));
    }
    if (!taperNeck) {
      // dimple tips: keep the original neck radius target at the neck, leave plug alone
      if (s < sNeck) {
        const tStart = Math.max(flareLen, sNeck - taperLen);
        if (s <= tStart) return rApproach;
        return rApproach + (rNeckEnd - rApproach) * smoothstep((s - tStart) / Math.max(1e-6, sNeck - tStart));
      }
      return rNeckEnd;
    }
    if (s <= sTaper) return rApproach;
    return rApproach + (rContact - rApproach) * smoothstep((s - sTaper) / Math.max(1e-6, Ltot - sTaper));
  };
}

function profileMetrics(rAt, s0, s1, n = 48) {
  let maxDr = 0, maxKt = 1, prevR = rAt(s0);
  const ds = (s1 - s0) / n;
  for (let i = 1; i <= n; i++) {
    const r = rAt(s0 + ds * i);
    const drds = Math.abs(r - prevR) / Math.max(ds, 1e-9);
    if (drds > maxDr) maxDr = drds;
    // Fillet-shoulder proxy: Kt grows with local taper slope and with curvature of r(s).
    const kt = 1 + 0.6 * Math.pow(Math.max(0, 2 * drds), 0.7) * Math.sqrt(Math.max(r, prevR) / Math.max(0.05, Math.min(r, prevR))) / 2;
    if (kt > maxKt) maxKt = kt;
    prevR = r;
  }
  return { maxDrDs: maxDr, maxKt };
}

// ------------------------------------------------------------------ main entry
/**
 * Refine scaffold-to-tip arms of a finalized gross support structure.
 * Mutates nothing outside the returned copies.
 */
export function refineSupportStiffness(gross, grid, options = {}, helpers = {}) {
  const t0 = now();
  const o = { ...STIFFNESS_REFINE_DEFAULTS, ...options };
  const { pointMinDistToGrid, segmentClearanceCheck } = helpers;
  const tips = gross.tips || [];
  const trunks = gross.trunks || [];
  const branches = gross.branches || [];
  const tipMap = new Map(tips.map((t) => [t.id, t]));
  const trunkMap = new Map(trunks.map((t) => [t.id, t]));

  // ---------------- Pass 1: part discontinuities (read-only on the part)
  const disc = detectPartStiffnessDiscontinuities(grid.positions, o);
  const bands = disc.bands;
  const nearBand = (z) => bands.some((b) => z >= b.zLoMm - 1.5 && z <= b.zHiMm + 1.5);

  const arms = groupArms(branches, tipMap);
  const neckR = (options.neckDiameterMm ?? 0.78) * 0.5;

  // Neighbor support segments (other arms, trunks, braces, blade feeds) for clearance.
  const obstacles = [];
  for (const b of branches) obstacles.push({ a: [b.x0, b.y0, b.z0], c: [b.x1, b.y1, b.z1], r: Math.max(b.r0, b.r1), tipId: isBladeFeed(b) ? -1 : b.tipId, trunkId: b.trunkId, arm: true });
  for (const tr of trunks) for (const s of tr.segments || []) obstacles.push({ a: [s.x0, s.y0, s.z0], c: [s.x1, s.y1, s.z1], r: tr.diameterMm * 0.5, trunkId: tr.id, trunk: true });
  for (const br of gross.braces || []) obstacles.push({ a: [br.x0, br.y0, br.z0], c: [br.x1, br.y1, br.z1], r: (br.diameterMm || 0.7) * 0.5 });
  for (const ob of obstacles) {
    ob.bb = [Math.min(ob.a[0], ob.c[0]), Math.min(ob.a[1], ob.c[1]), Math.min(ob.a[2], ob.c[2]),
      Math.max(ob.a[0], ob.c[0]), Math.max(ob.a[1], ob.c[1]), Math.max(ob.a[2], ob.c[2])];
  }
  const NB_RANGE = 4.0; // obstacles farther than this cannot decide the gap test
  const nearObstacles = (pts) => {
    const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
    for (const p of pts) for (let k = 0; k < 3; k++) { if (p[k] < lo[k]) lo[k] = p[k]; if (p[k] > hi[k]) hi[k] = p[k]; }
    return obstacles.filter((ob) => ob.bb[0] - NB_RANGE <= hi[0] && ob.bb[3] + NB_RANGE >= lo[0] &&
      ob.bb[1] - NB_RANGE <= hi[1] && ob.bb[4] + NB_RANGE >= lo[1] &&
      ob.bb[2] - NB_RANGE <= hi[2] && ob.bb[5] + NB_RANGE >= lo[2]);
  };

  const pcCache = new Map();
  const partClear = (pts, radii, skipEndMm) => {
    let ck = skipEndMm + "|";
    for (let i = 0; i < pts.length; i++) ck += Math.round(pts[i][0] * 1e4) + "," + Math.round(pts[i][1] * 1e4) + "," + Math.round(pts[i][2] * 1e4) + "," + Math.round(radii[i] * 1e4) + ";";
    if (pcCache.has(ck)) return pcCache.get(ck);
    const val = partClearRaw(pts, radii, skipEndMm);
    pcCache.set(ck, val);
    return val;
  };
  const partClearRaw = (pts, radii, skipEndMm) => {
    let worst = Infinity;
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1], c = pts[i];
      const len = vdist(a, c);
      const n = Math.max(1, Math.ceil(len / 0.6));
      for (let k = 0; k <= n; k++) {
        const u = k / n;
        const p = [a[0] + (c[0] - a[0]) * u, a[1] + (c[1] - a[1]) * u, a[2] + (c[2] - a[2]) * u];
        if (skipEndMm > 0 && vdist(p, pts[pts.length - 1]) < skipEndMm) continue;
        const r = radii[i - 1] + (radii[i] - radii[i - 1]) * u;
        const d = pointMinDistToGrid(grid, p[0], p[1], p[2], r + 2.0, -1) - r;
        if (d < worst) worst = d;
      }
    }
    return worst;
  };

  const neighborGap = (arm, pts, radii) => {
    let worst = Infinity;
    const obs = arm._near || (arm._near = nearObstacles(arm.origPts.concat([arm.neck])));
    for (const ob of obs) {
      if (ob.arm && ob.tipId === arm.tipId) continue; // same tip: arms intentionally meet at the neck
      if (ob.trunk && ob.trunkId === arm.trunkId) continue; // own pillar
      for (let i = 1; i < pts.length; i++) {
        const a = pts[i - 1], c = pts[i];
        // ignore portions close to own trunk attachment
        if (vdist(a, arm.start) < 0.8 && vdist(c, arm.start) < 0.8) continue;
        // Sibling arms leaving the same pillar near the same height share the junction solid.
        if (ob.trunkId === arm.trunkId && Math.min(vdist(ob.a, arm.start), vdist(ob.c, arm.start)) < 1.6 &&
            Math.min(vdist(a, arm.start), vdist(c, arm.start)) < 1.6) continue;
        const d = segSegDist(a, c, ob.a, ob.c) - Math.max(radii[i - 1], radii[i]) - ob.r;
        if (d < worst) { worst = d; if (arm.debug) arm.worstOb = { ob, i, d }; }
      }
    }
    return worst;
  };

  const results = [];
  const tipApproach = new Map(); // tipId -> approach radius arriving at neck

  for (const arm of arms) {
    const tp = tipMap.get(arm.tipId);
    const tr = trunkMap.get(arm.trunkId);
    const contact = [tp.contactX ?? tp.x, tp.contactY ?? tp.y, tp.contactZ ?? tp.z];
    const neck = [tp.neckX, tp.neckY, tp.neckZ];
    const startDir = [0, 0, 1];
    let endDir = vnorm(vsub(contact, neck));
    if (endDir[2] < 0.2) endDir = vnorm([endDir[0], endDir[1], 0.2]);
    const armLen = polylineLength(arm.origPts);
    const chord = vdist(arm.start, neck);
    const lateral = Math.hypot(neck[0] - arm.start[0], neck[1] - arm.start[1]);
    const kneeBefore = maxKneeTurn(arm.origPts, startDir, endDir);
    const nearDisc = nearBand(contact[2]);

    const rec = {
      key: arm.key, tipId: arm.tipId, trunkId: arm.trunkId, armLenMm: armLen, swept: false,
      sweepReason: "", kneeBeforeDeg: kneeBefore, kneeAfterDeg: kneeBefore, nearPartDiscontinuity: nearDisc,
      pts: arm.origPts, minElevDeg: minElevation(arm.origPts),
    };

    // ---------------- Pass 2: gated sweep
    if (!o.stiffnessSweep) rec.sweepReason = "disabled";
    else if (arm.segs.length > 1) rec.sweepReason = "elbow_bypass_kept";
    else if (chord < o.stiffnessSweepMinArmMm) rec.sweepReason = "short_arm";
    else if (lateral < 0.6) rec.sweepReason = "near_vertical";
    else if (kneeBefore < o.stiffnessSweepMinKneeDeg) rec.sweepReason = "knee_already_smooth";
    else {
      const n = Math.max(4, o.stiffnessSweepSegments | 0);
      let best = null;
      const scales = [0.5, 0.42, 0.35, 0.28, 0.22, 0.17, 0.13, 0.1, 0.07, 0.05];
      for (const a of scales) {
        for (const b of scales) {
          const pts = buildSweep(arm.start, startDir, neck, endDir, a, b, n);
          const me = minElevation(pts);
          if (me < o.stiffnessMinAngleDeg) continue;
          const knee = maxKneeTurn(pts, startDir, endDir);
          if (knee > kneeBefore - 6) continue;
          // prefer smoother: lower max knee turn, then longer handle (gentler curvature)
          const score = knee;
          if (!best || score < best.score - 1e-9) best = { pts, me, knee, a, b, score };
        }
        if (best && best.knee < 8) break;
      }
      if (!best) rec.sweepReason = "angle_or_knee_gate";
      else {
        rec.candidate = best;
      }
    }
    results.push(rec);
  }

  // ---------------- Pass 3: thickness profiles (computed per arm, using sweep decision later)
  const tipDia = (tp) => (tp.tipDiameterMm ?? options.tipDiameterMm ?? 0.45);

  const armProfiles = new Map();
  for (let i = 0; i < arms.length; i++) {
    const arm = arms[i];
    const rec = results[i];
    const tp = tipMap.get(arm.tipId);
    const tr = trunkMap.get(arm.trunkId);
    const trunkR = tr ? tr.diameterMm * 0.5 : 0.7;
    const baseApproach = Math.max(arm.r0, arm.r1);
    let approach = baseApproach * o.stiffnessApproachScale;
    if (rec.nearPartDiscontinuity) approach *= 1.06; // cater: stiffer approach near flagged part bands
    approach = Math.min(approach, trunkR * 0.85, baseApproach * 1.12);
    approach = Math.max(approach, baseApproach);
    let flare = Math.min(approach * o.stiffnessFlareScale, trunkR * 0.92);
    {
      const armLen0 = polylineLength(arm.origPts);
      const flareLenMax = Math.max(0.35, 0.45 * armLen0);
      const maxDrop = (o.stiffnessMaxDrDs * flareLenMax) / 1.5;
      flare = Math.min(flare, approach + maxDrop);
    }
    flare = Math.max(flare, approach);
    armProfiles.set(arm.key, { approach, flare, baseApproach, trunkR });
    const prev = tipApproach.get(arm.tipId);
    tipApproach.set(arm.tipId, prev === undefined ? approach : Math.max(prev, approach));
  }

  // Tip late-taper profiles (neck -> contact), shared by all arms of the tip.
  const tipTapers = new Map();
  for (const tp of tips) {
    if (!tp.trunkIds || !tp.trunkIds.length) continue;
    if (!tipApproach.has(tp.id)) continue;
    const neck = [tp.neckX, tp.neckY, tp.neckZ];
    const contact = [tp.contactX ?? tp.x, tp.contactY ?? tp.y, tp.contactZ ?? tp.z];
    const neckLen = vdist(neck, contact);
    const approach = tipApproach.get(tp.id);
    const rContact = tipDia(tp) * 0.5;
    tipTapers.set(tp.id, { neck, contact, neckLen, approach, rContact, dimple: Boolean(tp.dimple) });
  }

  // Evaluate clearance for a candidate arm path with its profile radii.
  const evalArm = (arm, rec, pts, prof) => {
    const tp = tipMap.get(arm.tipId);
    const tt = tipTapers.get(arm.tipId);
    const armL = polylineLength(pts);
    const neckLen = tt ? tt.neckLen : 0;
    const Ltot = armL + neckLen;
    // Flare length sized so the collar slope stays bounded (smoothstep peak slope 1.5x avg).
    const flareDrop = Math.max(0, prof.flare - prof.approach);
    const flareLenNeed = (1.5 * flareDrop) / o.stiffnessMaxDrDs;
    const flareLen = Math.min(Math.max(0.35, flareLenNeed), Math.max(0.35, 0.45 * armL));
    // Late taper over the last 1.2-2.2 mm before the contact; when the neck is short the taper
    // starts in the upper arm so the slope stays bounded.
    let taperLen = Math.min(o.stiffnessLateTaperMaxMm, Math.max(o.stiffnessLateTaperMinMm, neckLen));
    if (rec.nearPartDiscontinuity) taperLen = Math.min(o.stiffnessLateTaperMaxMm, Math.max(taperLen, o.stiffnessLateTaperMaxMm));
    const drop = Math.abs(prof.approach - (tt ? tt.rContact : arm.r1));
    const needLen = (drop * 1.5) / o.stiffnessMaxDrDs; // smoothstep peak slope = 1.5 * avg
    taperLen = Math.max(taperLen, Math.min(needLen, o.stiffnessLateTaperMaxMm));
    taperLen = Math.min(taperLen, Math.max(neckLen, Ltot - flareLen - 0.2));
    const rAt = makeProfile({
      rFlare: prof.flare, rApproach: prof.approach, rNeckEnd: arm.r1, rContact: tt ? tt.rContact : arm.r1,
      sNeck: armL, Ltot, flareLen, taperLen, taperNeck: !(tt && tt.dimple),
    });
    const cum = [0];
    for (let i = 1; i < pts.length; i++) cum.push(cum[i - 1] + vdist(pts[i - 1], pts[i]));
    const radii = cum.map((s) => rAt(s));
    return { rAt, cum, radii, armL, Ltot, taperLen, flareLen };
  };

  // Baseline (unrefined) metrics for comparison.
  const baseline = { maxDrDs: 0, maxKt: 1, minApproachR: Infinity, stepDrDs: 0 };
  for (let i = 0; i < arms.length; i++) {
    const arm = arms[i];
    const tp = tipMap.get(arm.tipId);
    const tt = tipTapers.get(arm.tipId);
    const trunkR = armProfiles.get(arm.key).trunkR;
    // junction step trunk -> arm
    const stepRatio = trunkR / Math.max(0.05, arm.r0);
    baseline.maxKt = Math.max(baseline.maxKt, 1 + 0.9 * (stepRatio - 1) + 0.9 * (results[i].kneeBeforeDeg / 45));
    const armL = polylineLength(arm.origPts);
    const drArm = Math.abs(arm.r0 - arm.r1) / Math.max(armL, 1e-6);
    baseline.maxDrDs = Math.max(baseline.maxDrDs, drArm);
    // Abrupt trunk -> arm radius step: equivalent gradient of the step over one layer (0.05 mm).
    baseline.maxDrDs = Math.max(baseline.maxDrDs, Math.max(0, trunkR - arm.r0) / 0.05);
    baseline.stepDrDs = Math.max(baseline.stepDrDs || 0, Math.max(0, trunkR - arm.r0) / 0.05);
    if (tt && !tt.dimple && tt.neckLen > 1e-6) {
      const drTip = Math.abs(neckR - tt.rContact) / tt.neckLen;
      baseline.maxDrDs = Math.max(baseline.maxDrDs, drTip);
      baseline.maxKt = Math.max(baseline.maxKt, 1 + 0.6 * Math.pow(2 * drTip, 0.7) * Math.sqrt(neckR / Math.max(0.05, tt.rContact)) / 2 + 0.9 * (results[i].kneeBeforeDeg / 45) * 0.5);
    }
    baseline.minApproachR = Math.min(baseline.minApproachR, arm.r1);
  }

  // ---------------- Pass 2b: clearance gating of sweep candidates (with refined radii)
  const clearNeed = o.stiffnessPartClearMm;
  for (let i = 0; i < arms.length; i++) {
    const arm = arms[i];
    const rec = results[i];
    const prof = armProfiles.get(arm.key);
    const straight = evalArm(arm, rec, arm.origPts, prof);
    rec.straightEval = straight;
    if (!rec.candidate) continue;
    const sw = evalArm(arm, rec, rec.candidate.pts, prof);
    const basePart = partClear(arm.origPts, straight.radii.map(() => Math.max(arm.r0, arm.r1)), 1.8);
    const swPart = partClear(rec.candidate.pts, sw.radii, 1.8);
    const stPart = partClear(arm.origPts, straight.radii, 1.8);
    const baseNb = neighborGap(arm, arm.origPts, straight.radii.map(() => Math.max(arm.r0, arm.r1)));
    const swNb = neighborGap(arm, rec.candidate.pts, sw.radii);
    rec.sweepClear = { part: swPart, basePart, neighbor: swNb, baseNeighbor: baseNb };
    const partOk = swPart >= Math.min(clearNeed, basePart - 0.02) && swPart >= Math.min(stPart - 0.02, clearNeed);
    const nbOk = !(swNb < -0.02 && swNb < baseNb - 0.02);
    if (partOk && nbOk) {
      rec.swept = true;
      rec.pts = rec.candidate.pts;
      rec.eval = sw;
      rec.kneeAfterDeg = rec.candidate.knee;
      rec.minElevDeg = rec.candidate.me;
      rec.sweepReason = "swept";
    } else {
      rec.sweepReason = partOk ? "neighbor_clearance" : "part_clearance";
    }
  }

  // Straight arms: apply profile if clearance allows, else keep original radii.
  for (let i = 0; i < arms.length; i++) {
    const arm = arms[i];
    const rec = results[i];
    if (rec.swept) continue;
    rec.pts = arm.origPts;
    rec.eval = rec.straightEval;
    rec.profiled = true;
  }

  // ---------------- Pass 4: final verification with per-arm fallback
  let fallbackCount = 0;
  for (let i = 0; i < arms.length; i++) {
    const arm = arms[i];
    const rec = results[i];
    let ev = rec.eval;
    let ok = true;
    const why = [];
    if (minElevation(rec.pts) < 45.0) { ok = false; why.push("angle"); }
    const basePart = partClear(arm.origPts, arm.origPts.map(() => Math.max(arm.r0, arm.r1)), 1.8);
    const newPart = partClear(rec.pts, ev.radii, 1.8);
    if (newPart < Math.min(clearNeed, basePart - 0.02)) { ok = false; why.push("part " + newPart.toFixed(2) + "/" + basePart.toFixed(2)); }
    const baseNb = neighborGap(arm, arm.origPts, arm.origPts.map(() => Math.max(arm.r0, arm.r1)));
    const newNb = neighborGap(arm, rec.pts, ev.radii);
    if (newNb < -0.02 && baseNb >= -0.02) { ok = false; why.push("nb " + newNb.toFixed(2) + "/" + baseNb.toFixed(2)); }
    for (const r of ev.radii) if (!Number.isFinite(r) || r <= 0.02) ok = false;
    rec.why = why;
    rec.minPartClearMm = newPart;
    rec.minNeighborGapMm = newNb;
    if (!ok) {
      fallbackCount++;
      rec.swept = false;
      rec.fallback = true;
      rec.pts = arm.origPts;
      rec.eval = null;
      rec.kneeAfterDeg = rec.kneeBeforeDeg;
      rec.minElevDeg = minElevation(arm.origPts);
    }
  }

  // Tips whose every arm fell back keep original tip cone.
  const tipHasRefined = new Map();
  for (const rec of results) {
    const cur = tipHasRefined.get(rec.tipId);
    tipHasRefined.set(rec.tipId, (cur === undefined ? true : cur) && !rec.fallback);
  }

  // ---------------- Build refined branch list
  const armBySegIdx = new Map();
  arms.forEach((arm, i) => arm.segs.forEach((s) => armBySegIdx.set(s.idx, i)));
  const emitted = new Set();
  const newBranches = [];
  const refinedJoints = [];
  branches.forEach((b, idx) => {
    const ai = armBySegIdx.get(idx);
    if (ai === undefined) { newBranches.push(b); return; }
    if (emitted.has(ai)) return;
    emitted.add(ai);
    const arm = arms[ai];
    const rec = results[ai];
    if (rec.fallback) { arm.segs.forEach((s) => newBranches.push(s.b)); return; }
    const ev = rec.eval;
    const pts = rec.pts;
    for (let k = 1; k < pts.length; k++) {
      newBranches.push({
        ...arm.segs[0].b,
        id: newBranches.length,
        x0: pts[k - 1][0], y0: pts[k - 1][1], z0: pts[k - 1][2],
        x1: pts[k][0], y1: pts[k][1], z1: pts[k][2],
        r0: ev.radii[k - 1], r1: ev.radii[k],
        refined: true,
        armKey: arm.key,
      });
      if (k < pts.length - 1 && rec.swept) refinedJoints.push({ p: pts[k], r: ev.radii[k] * 1.01 });
    }
  });
  newBranches.forEach((b, i) => { b.id = i; });

  // Tip taper data
  const tipTaperOut = new Map();
  for (const [tipId, tt] of tipTapers) {
    if (tt.dimple) continue;
    if (tipHasRefined.get(tipId) === false) continue;
    const tp = tipMap.get(tipId);
    const near = nearBand((tp.contactZ ?? tp.z));
    let taperLen = Math.min(o.stiffnessLateTaperMaxMm, Math.max(o.stiffnessLateTaperMinMm, tt.neckLen));
    if (near) taperLen = o.stiffnessLateTaperMaxMm;
    const dropT = Math.abs(tt.approach - tt.rContact);
    taperLen = Math.max(taperLen, Math.min((dropT * 1.5) / o.stiffnessMaxDrDs, o.stiffnessLateTaperMaxMm));
    tt.taperLenChosen = taperLen;
    // If neck is shorter than taper, start taper in the arm (handled by arm profile only if !taperNeck)
    const n = 6;
    const samples = [];
    for (let k = 0; k <= n; k++) {
      const u = k / n;
      // taper over the last taperLen of the neck length; before that hold approach
      const s = u * tt.neckLen;
      // distance from contact measured back along the taper
      const dFromContact = tt.neckLen - s;
      const r = dFromContact >= taperLen ? tt.approach : tt.approach + (tt.rContact - tt.approach) * smoothstep(1 - dFromContact / Math.max(1e-6, taperLen));
      samples.push({ u, r });
    }
    samples[n].r = tt.rContact; // exact contact radius, no inflation
    tipTaperOut.set(tipId, { samples, taperLenMm: taperLen, approachR: tt.approach, contactR: tt.rContact, neckLenMm: tt.neckLen, nearPartDiscontinuity: near });
  }

  // ---------------- Metrics
  const refined = { maxDrDs: 0, maxKt: 1, minApproachR: Infinity };
  let swept = 0, straight = 0, fallbacks = 0;
  const reasons = {};
  let kneeBeforeMax = 0, kneeAfterMax = 0, kneeBeforeSum = 0, kneeAfterSum = 0;
  let minElev = 90;
  for (let i = 0; i < arms.length; i++) {
    const arm = arms[i];
    const rec = results[i];
    const prof = armProfiles.get(arm.key);
    if (rec.swept) swept++; else straight++;
    if (rec.fallback) fallbacks++;
    reasons[rec.sweepReason || (rec.fallback ? "fallback" : "")] = (reasons[rec.sweepReason || ""] || 0) + 1;
    kneeBeforeMax = Math.max(kneeBeforeMax, rec.kneeBeforeDeg);
    kneeAfterMax = Math.max(kneeAfterMax, rec.kneeAfterDeg);
    kneeBeforeSum += rec.kneeBeforeDeg;
    kneeAfterSum += rec.kneeAfterDeg;
    minElev = Math.min(minElev, rec.minElevDeg);
    if (rec.fallback) {
      refined.minApproachR = Math.min(refined.minApproachR, arm.r1);
      continue;
    }
    const ev = rec.eval;
    const tt = tipTaperOut.get(arm.tipId);
    const m = profileMetrics(ev.rAt, 0, ev.armL);
    refined.maxDrDs = Math.max(refined.maxDrDs, m.maxDrDs);
    let kt = 1 + 0.6 * Math.pow(2 * m.maxDrDs, 0.7) / 2 + 0.9 * (rec.kneeAfterDeg / 45);
    // residual junction step from trunk to flare
    kt += 0.9 * Math.max(0, prof.trunkR / Math.max(0.05, prof.flare) - 1) * 0.5;
    if (tt) {
      let prev = tt.samples[0].r;
      for (let k = 1; k < tt.samples.length; k++) {
        const ds = tt.neckLenMm / (tt.samples.length - 1);
        const d = Math.abs(tt.samples[k].r - prev) / ds;
        refined.maxDrDs = Math.max(refined.maxDrDs, d);
        kt = Math.max(kt, 1 + 0.6 * Math.pow(2 * d, 0.7) * Math.sqrt(Math.max(prev, tt.samples[k].r) / Math.max(0.05, Math.min(prev, tt.samples[k].r))) / 2);
        prev = tt.samples[k].r;
      }
    }
    refined.maxKt = Math.max(refined.maxKt, kt);
    refined.minApproachR = Math.min(refined.minApproachR, prof.approach);
  }

  const flaggedTips = tips.filter((tp) => tp.trunkIds && tp.trunkIds.length && nearBand(tp.contactZ ?? tp.z));
  const bandsOut = bands.map((b) => ({
    ...b,
    nearbyTipCount: tips.filter((tp) => { const z = tp.contactZ ?? tp.z; return z >= b.zLoMm - 1.5 && z <= b.zHiMm + 1.5; }).length,
  }));

  const armsOut = results.map((rec) => ({
    tipId: rec.tipId, trunkId: rec.trunkId, swept: rec.swept, fallback: Boolean(rec.fallback), why: rec.why,
    reason: rec.sweepReason, armLenMm: Number(rec.armLenMm.toFixed(2)),
    kneeBeforeDeg: Number(rec.kneeBeforeDeg.toFixed(1)), kneeAfterDeg: Number(rec.kneeAfterDeg.toFixed(1)),
    minElevDeg: Number(rec.minElevDeg.toFixed(2)), nearPartDiscontinuity: rec.nearPartDiscontinuity,
  }));

  const n = arms.length || 1;
  return {
    branches: newBranches,
    refinedJoints,
    tipTapers: tipTaperOut,
    report: {
      enabled: true,
      passes: 4,
      armCount: arms.length,
      sweptArmCount: swept,
      straightArmCount: straight,
      fallbackArmCount: fallbacks,
      sweepReasons: reasons,
      maxKneeBeforeDeg: Number(kneeBeforeMax.toFixed(1)),
      maxKneeAfterDeg: Number(kneeAfterMax.toFixed(1)),
      meanKneeBeforeDeg: Number((kneeBeforeSum / n).toFixed(1)),
      meanKneeAfterDeg: Number((kneeAfterSum / n).toFixed(1)),
      minArmElevationDeg: Number(minElev.toFixed(2)),
      baseline: {
        maxDrDs: Number(baseline.maxDrDs.toFixed(3)),
        maxKt: Number(baseline.maxKt.toFixed(3)),
        minApproachRadiusMm: Number((Number.isFinite(baseline.minApproachR) ? baseline.minApproachR : 0).toFixed(3)),
      },
      refined: {
        maxDrDs: Number(refined.maxDrDs.toFixed(3)),
        maxKt: Number(refined.maxKt.toFixed(3)),
        minApproachRadiusMm: Number((Number.isFinite(refined.minApproachR) ? refined.minApproachR : 0).toFixed(3)),
      },
      partDiscontinuities: bandsOut,
      partDiscontinuitySliceCount: disc.slices,
      tipsNearPartDiscontinuity: flaggedTips.length,
      contactDiametersUnchanged: true,
      arms: armsOut,
      runtimeMs: Number((now() - t0).toFixed(1)),
    },
  };
}
