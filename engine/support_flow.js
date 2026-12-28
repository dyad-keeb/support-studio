// support_flow.js - Lightweight 1D beam-route flow meshing for the upper support structure.
//
// Treat supports as 1D beam-element routes with true corner radii and
// sweeping section properties r(s). Each pillar -> arm -> neck -> contact path becomes one
// tangent-continuous (G1) route: the vertical pillar shaft, a circular corner fillet into the
// arm, the arm, a circular corner fillet into the tip-neck axis, and the late-tapered neck to
// the exact contact. The route is swept once with parallel-transport frames, so there is no
// flat pillar-top cap, no hub sphere and no kink. Where 2+ routes merge into one neck, the arms
// arrive tangent to the shared neck axis and a small analytic crotch-arch fillet bridges the
// underside V between them.
//
// Pure JS, O(N) analytic math, no voxels.

const DEG = Math.PI / 180;
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const len = (a) => Math.hypot(a[0], a[1], a[2]);
const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
const unit = (a) => { const l = len(a) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
const lerp = (a, b, t) => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
const smoothstep = (u) => { u = Math.max(0, Math.min(1, u)); return u * u * (3 - 2 * u); };
const isBladeFeed = (b) => b.kind === "blade_feed" || b.bladeId !== undefined;

export const FLOW_DEFAULTS = Object.freeze({
  flowBendRadiusMm: 4.2,
  flowNeckBendRadiusMm: 3.6,
  flowMinBendRadiusMm: 0.45,
  flowOverlapMm: 1.0,
  flowSides: 16,
});

function elevationOf(d) {
  return Math.atan2(d[2], Math.hypot(d[0], d[1])) / DEG;
}

// Circular corner fillet at vertex C between incoming direction d1 and outgoing d2.
// Returns tangent points T1 (on incoming leg), T2 (on outgoing leg), sampled arc, radius used.
function cornerFillet(C, d1, d2, R, maxT1, maxT2, arcStepMm = 0.28) {
  const c = Math.max(-1, Math.min(1, dot(d1, d2)));
  const theta = Math.acos(c);
  if (theta < 1.5 * DEG || theta > 150 * DEG) return null;
  const tanHalf = Math.tan(theta / 2);
  let T = R * tanHalf;
  if (T > maxT1) T = maxT1;
  if (T > maxT2) T = maxT2;
  if (T < 0.05) return null;
  const Ru = T / tanHalf;
  const T1 = sub(C, mul(d1, T));
  const T2 = add(C, mul(d2, T));
  // Rotation axis and angle
  const axis = unit(cross(d1, d2));
  const n = Math.max(3, Math.ceil((Ru * theta) / arcStepMm));
  const pts = [];
  // center = T1 + R * normal, normal = axis x d1 (points toward center)
  const nrm = unit(cross(axis, d1));
  const ctr = add(T1, mul(nrm, Ru));
  const r0 = sub(T1, ctr);
  const rot = (v, a) => {
    const cs = Math.cos(a), sn = Math.sin(a);
    const cr = cross(axis, v);
    const dr = dot(axis, v);
    return [v[0] * cs + cr[0] * sn + axis[0] * dr * (1 - cs), v[1] * cs + cr[1] * sn + axis[1] * dr * (1 - cs), v[2] * cs + cr[2] * sn + axis[2] * dr * (1 - cs)];
  };
  const sgn = dist(add(ctr, rot(r0, theta)), T2) <= dist(add(ctr, rot(r0, -theta)), T2) ? 1 : -1;
  for (let i = 0; i <= n; i++) {
    const a = (sgn * theta * i) / n;
    // Rodrigues rotation of r0 about axis by a
    const cs = Math.cos(a), sn = Math.sin(a);
    const cr = cross(axis, r0);
    const dr = dot(axis, r0);
    const rr = [
      r0[0] * cs + cr[0] * sn + axis[0] * dr * (1 - cs),
      r0[1] * cs + cr[1] * sn + axis[1] * dr * (1 - cs),
      r0[2] * cs + cr[2] * sn + axis[2] * dr * (1 - cs),
    ];
    pts.push(add(ctr, rr));
  }
  pts[pts.length - 1] = T2;
  return { T1, T2, pts, R: Ru, thetaDeg: theta / DEG, T };
}

function polyLen(pts, i0 = 0, i1 = pts.length - 1) {
  let L = 0;
  for (let i = i0 + 1; i <= i1; i++) L += dist(pts[i - 1], pts[i]);
  return L;
}

// Point and tangent at arc distance s along polyline (clamped).
function pointAtS(pts, cum, s) {
  if (s <= 0) return { p: pts[0], d: unit(sub(pts[1], pts[0])) };
  const L = cum[cum.length - 1];
  if (s >= L) return { p: pts[pts.length - 1], d: unit(sub(pts[pts.length - 1], pts[pts.length - 2])) };
  let i = 1;
  while (i < cum.length - 1 && cum[i] < s) i++;
  const t = (s - cum[i - 1]) / Math.max(1e-12, cum[i] - cum[i - 1]);
  return { p: lerp(pts[i - 1], pts[i], t), d: unit(sub(pts[i], pts[i - 1])) };
}

function cumLen(pts) {
  const c = [0];
  for (let i = 1; i < pts.length; i++) c.push(c[i - 1] + dist(pts[i - 1], pts[i]));
  return c;
}

// Resample a polyline at roughly uniform spacing, keeping endpoints.
function resample(pts, step) {
  const cum = cumLen(pts);
  const L = cum[cum.length - 1];
  const n = Math.max(1, Math.ceil(L / step));
  const out = [];
  for (let i = 0; i <= n; i++) out.push(pointAtS(pts, cum, (L * i) / n).p);
  return out;
}

function dedupe(pts, radii) {
  const P = [], R = [];
  for (let i = 0; i < pts.length; i++) {
    if (P.length && dist(P[P.length - 1], pts[i]) < 1e-4) { R[R.length - 1] = radii[i]; continue; }
    P.push(pts[i]); R.push(radii[i]);
  }
  return { pts: P, radii: R };
}

/**
 * Build flow routes for the refined upper structure.
 * gross: { tips, trunks, branches, braces }
 * tipTapers: Map tipId -> { samples, ... } from the stiffness refiner (may be null)
 */
export function buildFlowRoutes(gross, tipTapers, options = {}) {
  const o = { ...FLOW_DEFAULTS, ...options };
  const tips = gross.tips || [], trunks = gross.trunks || [], branches = gross.branches || [], braces = gross.braces || [];
  const tipMap = new Map(tips.map((t) => [t.id, t]));
  const trunkMap = new Map(trunks.map((t) => [t.id, t]));

  // Group tip-arm branch segments by armKey (refined) or tip/trunk pair.
  const groups = new Map();
  branches.forEach((b, idx) => {
    if (isBladeFeed(b) || !tipMap.has(b.tipId) || b.trunkId === undefined || b.trunkId < 0) return;
    const key = b.armKey ?? (b.tipId + "/" + b.trunkId);
    if (!groups.has(key)) groups.set(key, []);
    groups.get(key).push(b);
  });

  const trunkRadiusAt = (tr, z) => {
    const segs = tr.segments || [];
    if (!segs.length) return tr.diameterMm * 0.5;
    const zB = segs[0].z0, zT = segs[segs.length - 1].z1;
    const rB = tr.diameterMm * 0.55, rT = tr.diameterMm * 0.45;
    const u = Math.max(0, Math.min(1, (z - zB) / Math.max(1e-6, zT - zB)));
    return rB + (rT - rB) * u;
  };

  // Highest obstruction on each trunk strictly below a given z (braces, side arms, blade feeds).
  const obstBelow = (tr, z) => {
    let hi = -Infinity;
    const on = (x, y) => Math.hypot(x - tr.hubX, y - tr.hubY) < 0.3;
    for (const br of braces) {
      if (on(br.x0, br.y0) && br.z0 < z - 0.05) hi = Math.max(hi, br.z0);
      if (on(br.x1, br.y1) && br.z1 < z - 0.05) hi = Math.max(hi, br.z1);
    }
    for (const b of branches) {
      if (b.trunkId !== tr.id) continue;
      if (b.z0 < z - 0.05 && on(b.x0, b.y0)) hi = Math.max(hi, b.z0);
    }
    for (const s of tr.segments || []) {
      // multi-segment trunks: keep bends within the top segment (joint spheres at segment starts)
      if (s !== tr.segments[tr.segments.length - 1] && s.z1 < z - 0.05) hi = Math.max(hi, s.z1);
    }
    return hi;
  };

  const routes = [];
  const consumedBranchIdx = new Set();
  const trunkTrim = new Map(); // trunkId -> z where the meshed shaft ends (top arms absorbed)
  const tipRouted = new Map(); // tipId -> count routed arms
  const tipArmTotal = new Map();

  // index branches for consumption
  const idxByBranch = new Map();
  branches.forEach((b, i) => idxByBranch.set(b, i));

  for (const [key, segs] of groups) {
    segs.sort((a, b) => a.z0 - b.z0 || a.z1 - b.z1);
    const first = segs[0], last = segs[segs.length - 1];
    const tp = tipMap.get(first.tipId);
    const tr = trunkMap.get(first.trunkId);
    if (!tp || !tr || !tp.trunkIds || !tp.trunkIds.length) continue;
    if (tp.dimple) continue;
    tipArmTotal.set(tp.id, (tipArmTotal.get(tp.id) || 0) + 1);
    const A = [first.x0, first.y0, first.z0];
    const N = [tp.neckX, tp.neckY, tp.neckZ];
    const K = [tp.contactX ?? tp.x, tp.contactY ?? tp.y, tp.contactZ ?? tp.z];
    // Arm polyline A ... N (use the refined samples)
    const arm = [A];
    for (const s of segs) arm.push([s.x1, s.y1, s.z1]);
    // ensure ends at neck
    if (dist(arm[arm.length - 1], N) > 1e-3) arm.push(N); else arm[arm.length - 1] = N;
    const armClean = dedupe(arm, arm.map(() => 1)).pts;
    if (armClean.length < 2) continue;
    const armL = polyLen(armClean);
    let elbowTurn = 0;
    for (let i = 1; i < armClean.length - 1; i++) {
      const u = unit(sub(armClean[i], armClean[i - 1])), v = unit(sub(armClean[i + 1], armClean[i]));
      elbowTurn = Math.max(elbowTurn, Math.acos(Math.max(-1, Math.min(1, dot(u, v)))) / DEG);
    }
    const useChord = elbowTurn < 14;
    const neckLen = dist(N, K);
    if (neckLen < 1e-3) continue;
    let neckDir = unit(sub(K, N));
    const hub = tr.hubZ;
    const isTop = Math.abs(A[2] - hub) < 0.08 && Math.hypot(A[0] - tr.hubX, A[1] - tr.hubY) < 0.3;

    // ---------- lower corner: pillar -> arm
    const dArm0 = useChord ? unit(sub(N, A)) : unit(sub(armClean[1], armClean[0]));
    const up = [0, 0, 1];
    let lower = null;
    let zStart;
    const route = [];
    if (isTop) {
      const hi = obstBelow(tr, A[2]);
      const zLow = Math.max(Number.isFinite(hi) ? hi + 0.45 : -Infinity, 1.5, (tr.segments?.[0]?.z0 ?? 0) + 0.5);
      const avail = Math.max(0, A[2] - zLow);
      const maxT1 = avail;
      const maxT2 = 0.5 * armL;
      lower = cornerFillet(A, up, dArm0, o.flowBendRadiusMm, maxT1, maxT2);
      if (lower) {
        zStart = lower.T1[2];
        const zExt = Math.max(zStart - o.flowOverlapMm, (tr.segments?.[0]?.z0 ?? 0));
        route.push({ p: [tr.hubX, tr.hubY, zExt], kind: "ext" });
        if (zStart - zExt > 0.3) route.push({ p: [tr.hubX, tr.hubY, (zStart + zExt) / 2], kind: "ext" });
        for (const p of lower.pts) route.push({ p, kind: "bend" });
      } else {
        zStart = A[2];
        route.push({ p: [tr.hubX, tr.hubY, Math.max(A[2] - o.flowOverlapMm, (tr.segments?.[0]?.z0 ?? 0.55))], kind: "ext" });
        route.push({ p: A, kind: "bend" });
      }
    } else {
      // Side branch off a continuing pillar: rise inside the pillar, then bend out into the arm.
      const rTrunk = trunkRadiusAt(tr, A[2]);
      const zTopSeg = tr.segments[tr.segments.length - 1].z1;
      const rise = Math.min(1.6, Math.max(0.4, (zTopSeg - A[2]) * 0.6));
      const C = [tr.hubX, tr.hubY, A[2] + rise];
      // virtual corner where vertical line through pillar meets... use arm direction from A.
      // Build: vertical segment inside pillar from A[2]-overlap up to tangent point, fillet to arm.
      // Corner is intersection of vertical axis and backward extension of arm start direction.
      // Arm starts at A on axis; outgoing dir dArm0. Corner C' = A (arm begins on axis).
      lower = cornerFillet(A, up, dArm0, Math.min(o.flowBendRadiusMm, 3.0), rise + 0.0 + 0.0, 0.5 * armL);
      void C;
      const zExt = Math.max(A[2] - o.flowOverlapMm, tr.segments[0].z0);
      route.push({ p: [tr.hubX, tr.hubY, zExt], kind: "ext" });
      if (lower) {
        // fillet starts below A? T1 = A - up*T is below A, inside pillar. Good if within overlap.
        if (lower.T1[2] < zExt) {
          lower = cornerFillet(A, up, dArm0, Math.min(o.flowBendRadiusMm, 3.0), A[2] - zExt, 0.5 * armL);
        }
      }
      if (lower) {
        for (const p of lower.pts) route.push({ p, kind: "bend" });
      } else route.push({ p: A, kind: "bend" });
      zStart = A[2];
    }

    // ---------- middle arm samples until neck fillet
    // Determine neck fillet first to know where the arm ends.
    const dArmEnd = useChord ? unit(sub(N, A)) : unit(sub(armClean[armClean.length - 1], armClean[armClean.length - 2]));
    const armAfterLower = lower ? lower.T : 0;
    const maxNeckBack = Math.max(0.1, 0.5 * armL - (isTop ? 0 : 0));
    void armAfterLower;
    let neckF = cornerFillet(N, dArmEnd, neckDir, o.flowNeckBendRadiusMm, Math.min(maxNeckBack, 0.55 * armL), 0.6 * neckLen);
    // The incoming direction at N should be the arm's end direction; if the arm is curved near N ok.

    // Collect arm interior points between lower fillet end and neck fillet start, by arc length.
    const armCum = cumLen(armClean);
    const sLowerEnd = lower ? Math.min(lower.T, armL) : 0; // distance from A along arm to T2 (approx if arm straight near start)
    // T2 lies on the ray from A along dArm0, which matches the first segment direction; if first segment shorter than T, approximate by arc length.
    const sNeckStart = neckF ? armL - Math.min(neckF.T, armL) : armL;
    if (sNeckStart > sLowerEnd + 0.05) {
      const n = Math.max(1, Math.ceil((sNeckStart - sLowerEnd) / 0.35));
      for (let i = 0; i <= n; i++) {
        const s = sLowerEnd + ((sNeckStart - sLowerEnd) * i) / n;
        const q = pointAtS(armClean, armCum, s).p;
        route.push({ p: q, kind: "arm" });
      }
    }
    if (neckF) {
      for (const p of neckF.pts) route.push({ p, kind: "neckbend" });
    } else {
      route.push({ p: N, kind: "neckbend" });
    }
    // neck straight/taper to contact
    const sNeckFilletEnd = neckF ? Math.min(neckF.T, neckLen) : 0;
    {
      const n = Math.max(2, Math.ceil((neckLen - sNeckFilletEnd) / 0.25));
      for (let i = 1; i <= n; i++) {
        const s = sNeckFilletEnd + ((neckLen - sNeckFilletEnd) * i) / n;
        route.push({ p: lerp(N, K, s / neckLen), kind: "neck" });
      }
    }

    // ---------- radius profile
    const pts = route.map((r) => r.p);
    const cum = cumLen(pts);
    const L = cum[cum.length - 1];
    // locate s of lower fillet end, neck, etc.
    const approach = Math.max(...segs.map((s) => Math.max(s.r0, s.r1)), 0.48);
    let approachR = 0.48;
    {
      // approach radius: median of arm radii over middle
      const rs = segs.map((s) => s.r1).sort((a, b) => a - b);
      approachR = Math.max(0.46, rs[Math.floor(rs.length / 2)]);
    }
    void approach;
    const tt = tipTapers && tipTapers.get ? tipTapers.get(tp.id) : null;
    const rContact = (tp.tipDiameterMm ?? 0.45) * 0.5;
    // s of contact is L. taper over last taperLen before contact.
    let taperLen = tt && tt.taperLenMm ? tt.taperLenMm : 1.8;
    taperLen = Math.min(2.2, Math.max(1.2, taperLen));
    const radii = [];
    // trunk radius at start
    const z0 = pts[0][2];
    // transition length from trunk radius to approach: through bend plus ~1.5 mm
    let sBendEnd = 0;
    for (let i = 0; i < route.length; i++) if (route[i].kind === "bend") sBendEnd = cum[i];
    const sTransEnd = Math.min(L * 0.6, sBendEnd + 1.6);
    for (let i = 0; i < pts.length; i++) {
      const s = cum[i];
      const rTrunk = trunkRadiusAt(tr, Math.min(pts[i][2], hub)) ;
      let r;
      if (route[i].kind === "ext") r = trunkRadiusAt(tr, pts[i][2]);
      else {
        const rT0 = trunkRadiusAt(tr, isTop ? (lower ? lower.T1[2] : A[2]) : A[2]);
        const u = (s - 0) / Math.max(1e-6, sTransEnd);
        r = rT0 + (approachR - rT0) * smoothstep(Math.min(1, Math.max(0, (s) / Math.max(1e-6, sTransEnd))));
        void u; void rTrunk;
      }
      // late taper
      const dEnd = L - s;
      if (dEnd < taperLen) {
        const rt = approachR + (rContact - approachR) * smoothstep(1 - dEnd / taperLen);
        r = Math.min(r, rt);
        if (dEnd < 1e-6) r = rContact;
      }
      radii.push(r);
    }
    radii[radii.length - 1] = rContact;

    // Drop samples that stall or reverse along the route (polyline/fillet junction mismatch).
    const fp = [pts[0]], fr = [radii[0]];
    let dir = null;
    for (let i = 1; i < pts.length; i++) {
      const prev = fp[fp.length - 1];
      const v = sub(pts[i], prev);
      const l = len(v);
      if (l < 0.04 && i < pts.length - 1) continue;
      if (dir && i < pts.length - 1 && dot(v, dir) <= 0.15 * l) continue;
      fp.push(pts[i]); fr.push(radii[i]);
      if (l > 1e-6) dir = mul(v, 1 / l);
    }
    // keep exact contact
    if (dist(fp[fp.length - 1], pts[pts.length - 1]) > 1e-6) { fp.push(pts[pts.length - 1]); fr.push(radii[radii.length - 1]); }
    const dd = dedupe(fp, fr);
    // min elevation check
    let minEl = 90;
    for (let i = 1; i < dd.pts.length; i++) {
      const dz = dd.pts[i][2] - dd.pts[i - 1][2];
      const dh = Math.hypot(dd.pts[i][0] - dd.pts[i - 1][0], dd.pts[i][1] - dd.pts[i - 1][1]);
      if (dz < -1e-6) { minEl = -1; break; }
      if (dh > 1e-9 || dz > 1e-9) minEl = Math.min(minEl, Math.atan2(dz, dh) / DEG);
    }

    routes.push({
      key, tipId: tp.id, trunkId: tr.id, isTop, pts: dd.pts, radii: dd.radii,
      lowerR: lower ? lower.R : 0, neckR: neckF ? neckF.R : 0, minElevDeg: minEl,
      zTrim: isTop ? zStart : null, approachR, neck: N,
    });
    segs.forEach((s) => consumedBranchIdx.add(idxByBranch.get(s)));
    if (isTop) {
      const prev = trunkTrim.get(tr.id);
      trunkTrim.set(tr.id, prev === undefined ? zStart : Math.min(prev, zStart));
    }
    tipRouted.set(tp.id, (tipRouted.get(tp.id) || 0) + 1);
  }

  // Tips fully routed: skip old neck sphere / cone.
  const tipsRouted = new Set();
  for (const [tid, n] of tipRouted) if (n === (tipArmTotal.get(tid) || 0)) tipsRouted.add(tid);
  // Arms of partially routed tips: keep simple? If a tip has an unrouted arm, keep old tip mesh; routed arms still drawn.

  // Trunks whose top is absorbed but which still carry... top arms absorbed.
  // If a trunk has a top arm not routed (dimple), don't trim.
  for (const [key, segs] of groups) {
    const f = segs[0];
    const tr = trunkMap.get(f.trunkId);
    if (!tr) continue;
    const routed = routes.some((r) => r.key === key);
    if (!routed && Math.abs(f.z0 - tr.hubZ) < 0.08) trunkTrim.delete(tr.id);
  }

  return { routes, consumedBranchIdx, trunkTrim, tipsRouted, sides: o.flowSides };
}

// ------------------------------------------------------------------ seamless splices
// Trunk shaft radius exactly as the generator meshes it (per segment interpolation).
function meshedTrunkRadiusAt(tr, z) {
  const segs = tr.segments || [];
  const rBase = tr.diameterMm * 0.55, rTop = tr.diameterMm * 0.45, rMid = tr.diameterMm * 0.5;
  if (!segs.length) return rMid;
  let si = segs.length - 1;
  for (let i = 0; i < segs.length; i++) if (z <= segs[i].z1 || i === segs.length - 1) { si = i; break; }
  const sg = segs[si];
  const r0 = si === 0 ? rBase : rMid;
  const r1 = si === segs.length - 1 ? rTop : rMid;
  const u = Math.max(0, Math.min(1, (z - sg.z0) / Math.max(1e-9, sg.z1 - sg.z0)));
  return r0 + (r1 - r0) * u;
}

// Pillar -> route splice: the vertical trunk shaft ends at zCut. Below zCut the route's downward
// overlap is shrunk so it stays buried inside the shaft; at zCut the route ring matches the shaft
// ring exactly (same radius, same axis); above zCut the radius eases back to the route profile.
export function splicePillarRoutes(flow, trunks, options = {}) {
  const inset = options.flowSpliceInsetMm ?? 0.07;
  const blendMm = options.flowSpliceBlendMm ?? 2.4;
  const lip = options.flowSpliceLipMm ?? 0.0;
  const trunkMap = new Map(trunks.map((t) => [t.id, t]));
  flow.trunkCut = new Map();
  flow.trunkSides = new Map();
  for (const [tid, zT] of flow.trunkTrim) {
    const tr = trunkMap.get(tid);
    if (!tr) continue;
    const zCut = Math.min(zT, tr.hubZ - 0.35);
    const sg = tr.segments[tr.segments.length - 1];
    if (!(zCut < sg.z1 - 1e-6 && zCut > sg.z0 + 0.05)) continue;
    if (Math.hypot(sg.x1 - sg.x0, sg.y1 - sg.y0) > 1e-6) continue;
    flow.trunkCut.set(tid, zCut);
    flow.trunkSides.set(tid, flow.sides);
  }
  for (const rt of flow.routes) {
    if (!rt.isTop || !flow.trunkCut.has(rt.trunkId)) continue;
    const tr = trunkMap.get(rt.trunkId);
    const zCut = flow.trunkCut.get(rt.trunkId);
    const P = rt.pts, R = rt.radii;
    if (P[0][2] >= zCut - 1e-6) continue;
    let iv = 0;
    while (iv + 1 < P.length && Math.hypot(P[iv + 1][0] - tr.hubX, P[iv + 1][1] - tr.hubY) < 1e-4) iv++;
    if (P[iv][2] < zCut - 1e-6) continue;
    const rCut = meshedTrunkRadiusAt(tr, zCut);
    const np = [], nr = [];
    let inserted = false;
    for (let i = 0; i < P.length; i++) {
      if (!inserted && P[i][2] > zCut + 1e-6 && i > 0) {
        np.push([tr.hubX, tr.hubY, zCut]); nr.push(rCut + lip); inserted = true;
      }
      if (Math.abs(P[i][2] - zCut) <= 1e-6 && i <= iv) { np.push([tr.hubX, tr.hubY, zCut]); nr.push(rCut + lip); inserted = true; continue; }
      np.push(P[i]); nr.push(R[i]);
    }
    if (!inserted) continue;
    {
      const zNear = zCut - 0.12;
      const j = np.findIndex((p) => p[2] > zNear + 1e-6);
      if (j > 0 && np[j - 1][2] < zNear - 1e-6 && zNear > P[0][2] + 0.05) {
        np.splice(j, 0, [tr.hubX, tr.hubY, zNear]);
        nr.splice(j, 0, meshedTrunkRadiusAt(tr, zNear) - 0.006);
      }
    }
    const ic = np.findIndex((p) => Math.abs(p[2] - zCut) <= 1e-9 && Math.hypot(p[0] - tr.hubX, p[1] - tr.hubY) < 1e-6);
    const cum = cumLen(np);
    for (let i = 0; i < np.length; i++) {
      if (i < ic) {
        const ins = np[i][2] > zCut - 0.13 ? 0.006 : inset;
        nr[i] = Math.min(nr[i], meshedTrunkRadiusAt(tr, np[i][2]) - ins);
      } else if (i === ic) {
        nr[i] = rCut + lip;
      } else {
        const s = cum[i] - cum[ic];
        if (s < blendMm && nr[i] < rCut + lip) {
          const w = smoothstep(s / blendMm);
          nr[i] = rCut + lip + (nr[i] - rCut - lip) * w;
        }
      }
    }
    rt.pts = np; rt.radii = nr;
  }
  return flow;
}

// Shared upper neck: where 2+ routes feed one tip, every route runs up the same neck axis to the
// contact, so the overlapping tubes show a crease. Above the merge station each incoming arm is
// shrunk so it stays buried inside ONE shared neck that sweeps from below the merge (buried start
// cap) up to the exact contact with the same late-taper profile.
export function buildSharedNecks(flow, tips, options = {}) {
  const latTol = options.sharedNeckLatTolMm ?? 0.02;
  const inset = options.sharedNeckInsetMm ?? 0.06;
  const tipMap = new Map(tips.map((t) => [t.id, t]));
  const byTip = new Map();
  for (const r of flow.routes) {
    if (!byTip.has(r.tipId)) byTip.set(r.tipId, []);
    byTip.get(r.tipId).push(r);
  }
  const necks = [];
  for (const [tipId, rs] of byTip) {
    if (rs.length < 2) continue;
    const tp = tipMap.get(tipId);
    if (!tp) continue;
    const N = rs[0].neck;
    const K = [tp.contactX ?? tp.x, tp.contactY ?? tp.y, tp.contactZ ?? tp.z];
    const L = dist(N, K);
    if (L < 0.6) continue;
    const u = mul(sub(K, N), 1 / L);
    const param = (p) => dot(sub(p, N), u);
    const lat = (p) => { const v = sub(p, N); const t = dot(v, u); return len(sub(v, mul(u, t))); };
    let tMerge = -Infinity;
    let ok = true;
    for (const r of rs) {
      let idxNear = 0, bd = Infinity;
      r.pts.forEach((p, i) => { const dd = dist(p, N); if (dd < bd) { bd = dd; idxNear = i; } });
      let tm = null;
      for (let i = idxNear; i < r.pts.length; i++) {
        if (lat(r.pts[i]) < latTol && param(r.pts[i]) > -0.2) { tm = param(r.pts[i]); break; }
      }
      if (tm === null) { ok = false; break; }
      tMerge = Math.max(tMerge, tm);
    }
    if (!ok) continue;
    tMerge = Math.min(tMerge + 0.05, L - 0.3);
    // The first arm carries the continuous neck to the exact contact: it is the single shared
    // upper neck. Every other arm is pulled onto that arm's centreline and shrunk so it ends up
    // buried inside it, and the pull/shrink grows smoothly (smoothstep) so no ring step appears.
    // keep the pre-merge arm geometry for the crotch arch fillets
    for (const r of rs) { r.crotchPts = r.pts; r.crotchRadii = r.radii; }
    const keep = rs[0];
    const kc = cumLen(keep.pts);
    const keepAt = (q) => {
      // closest point on keeper polyline
      let best = null, bd = Infinity;
      for (let i = 0; i + 1 < keep.pts.length; i++) {
        const a = keep.pts[i], b = keep.pts[i + 1];
        const ab = sub(b, a);
        const L2 = dot(ab, ab);
        const w = L2 > 1e-12 ? Math.max(0, Math.min(1, dot(sub(q, a), ab) / L2)) : 0;
        const c = add(a, mul(ab, w));
        const dd = dist(c, q);
        if (dd < bd) { bd = dd; best = { c, r: keep.radii[i] + (keep.radii[i + 1] - keep.radii[i]) * w }; }
      }
      return best;
    };
    const t0 = options.sharedNeckBlendStartT ?? (tMerge - 0.9);
    const t1 = Math.min(options.sharedNeckBlendEndT ?? (tMerge + 0.9), L - 0.05);
    const minR = 0.05;
    for (let k = 1; k < rs.length; k++) {
      const r = rs[k];
      const np = r.pts.map((p) => p.slice()), nr = r.radii.slice();
      for (let i = 0; i < np.length; i++) {
        const t = param(np[i]);
        if (t <= t0) continue;
        const w = smoothstep((t - t0) / Math.max(1e-6, t1 - t0));
        const kp = keepAt(np[i]);
        if (!kp) continue;
        np[i] = lerp(np[i], kp.c, w);
        const target = Math.max(minR, kp.r - inset);
        nr[i] = nr[i] + (Math.min(nr[i], target) - nr[i]) * w;
      }
      const dd = dedupe(np, nr);
      r.pts = dd.pts; r.radii = dd.radii;
    }
  }
  flow.sharedNecks = necks;
  return necks;
}

export { resample, elevationOf };

// ------------------------------------------------------------------ Y-crotch arch fillets
// Where 2+ routes merge into one tip neck, bridge the underside V between each pair with a
// quadratic-Bezier arch whose end tangents follow each arm (tangent-matched), swept as a thin
// tube so the underside reads as a rounded crotch arch.
function frameAt(route, i) {
  const P = route.pts;
  const a = P[Math.max(0, i - 1)], b = P[Math.min(P.length - 1, i + 1)];
  return unit(sub(b, a));
}

export function buildCrotchFillets(flow, options = {}) {
  const o = { crotchReachMm: 0.7, crotchRadiusMm: 0.26, ...options };
  const byTip = new Map();
  for (const r of flow.routes) {
    if (!byTip.has(r.tipId)) byTip.set(r.tipId, []);
    byTip.get(r.tipId).push(r);
  }
  const out = [];
  for (const [tipId, rs] of byTip) {
    if (rs.length < 2) continue;
    const N = rs[0].neck;
    for (let a = 0; a < rs.length; a++) {
      for (let b = a + 1; b < rs.length; b++) {
        const A = rs[a].crotchPts ? { ...rs[a], pts: rs[a].crotchPts, radii: rs[a].crotchRadii } : rs[a];
        const B = rs[b].crotchPts ? { ...rs[b], pts: rs[b].crotchPts, radii: rs[b].crotchRadii } : rs[b];
        // stations: index on each route nearest to neck, then walk down by arc length
        const cumA = cumLen(A.pts), cumB = cumLen(B.pts);
        const idxNear = (R) => { let bi = 0, bd = Infinity; R.pts.forEach((p, i) => { const dd = dist(p, N); if (dd < bd) { bd = dd; bi = i; } }); return bi; };
        const iN_A = idxNear(A), iN_B = idxNear(B);
        // walk down until center distance exceeds rA + rB (separation), then extend by reach
        const centerDistAt = (sA, sB) => dist(pointAtS(A.pts, cumA, sA).p, pointAtS(B.pts, cumB, sB).p);
        const sNA = cumA[iN_A], sNB = cumB[iN_B];
        let back = 0;
        let sep = 0;
        for (let s = 0; s < 4; s += 0.05) {
          const pa = pointAtS(A.pts, cumA, sNA - s), pb = pointAtS(B.pts, cumB, sNB - s);
          const d = dist(pa.p, pb.p);
          const ra = radiusAtS(A, cumA, sNA - s), rb = radiusAtS(B, cumB, sNB - s);
          if (d > ra + rb) { sep = s; break; }
          sep = s;
        }
        void back; void centerDistAt;
        const s1A = Math.max(0, sNA - sep - o.crotchReachMm);
        const s1B = Math.max(0, sNB - sep - o.crotchReachMm);
        const PA = pointAtS(A.pts, cumA, s1A), PB = pointAtS(B.pts, cumB, s1B);
        const rA = radiusAtS(A, cumA, s1A), rB = radiusAtS(B, cumB, s1B);
        // inner-lower surface points
        const surf = (P, R, r, other) => {
          const t = P.d;
          let toOther = sub(other.p, P.p);
          // remove tangential component
          toOther = sub(toOther, mul(t, dot(toOther, t)));
          // bias downward
          let down = sub([0, 0, -1], mul(t, dot([0, 0, -1], t)));
          void down;
          let dir = unit(toOther);
          if (len(dir) < 1e-6) dir = down;
          dir = unit(dir);
          return add(P.p, mul(dir, r * 0.92));
        };
        const QA = surf(PA, A, rA, PB), QB = surf(PB, B, rB, PA);
        // control point: intersection of tangent lines (in the plane) -> use the crotch apex approx:
        // midpoint of closest approach, lowered a bit
        const apex = mul(add(pointAtS(A.pts, cumA, sNA - sep).p, pointAtS(B.pts, cumB, sNB - sep).p), 0.5);
        // Tangents along arm going upward: use -? Bezier from QA to QB; end tangents should follow arm directions.
        // Control point = intersection of lines QA + tA * u and QB + tB * v, u = -tangent (down along arm)
        const tA = mul(PA.d, -1), tB = mul(PB.d, -1);
        // closest points between lines QA + u*tA and QB + v*tB
        const w0 = sub(QA, QB);
        const aa = dot(tA, tA), bb = dot(tA, tB), cc = dot(tB, tB), dd = dot(tA, w0), ee = dot(tB, w0);
        const den = aa * cc - bb * bb;
        let C;
        if (Math.abs(den) > 1e-9) {
          const u = (bb * ee - cc * dd) / den;
          const v = (aa * ee - bb * dd) / den;
          const p1 = add(QA, mul(tA, u)), p2 = add(QB, mul(tB, v));
          C = mul(add(p1, p2), 0.5);
        } else C = apex;
        // Place the control so the Bezier midpoint lands on the crotch apex (just under the merge).
        {
          const apexLow = [apex[0], apex[1], apex[2] - 0.05];
          const midEnds = mul(add(QA, QB), 0.5);
          C = sub(mul(apexLow, 2), midEnds);
        }
        // clamp control point not too far
        if (dist(C, apex) > 3.0 || C[2] > N[2]) C = apex;
        const pts = [], radii = [];
        const n = 14;
        for (let i = 0; i <= n; i++) {
          const t = i / n;
          const p = add(add(mul(QA, (1 - t) * (1 - t)), mul(C, 2 * (1 - t) * t)), mul(QB, t * t));
          pts.push(p);
          // thicker in the middle to fill, thinner at ends to bury into arms
          const w = Math.sin(Math.PI * t);
          radii.push(o.crotchRadiusMm * (0.55 + 0.45 * w));
        }
        // Sphere blend centred on the crotch apex (midway between the arm axes where they separate).
        const rAp = 0.5 * (radiusAtS(A, cumA, sNA - sep) + radiusAtS(B, cumB, sNB - sep));
        // bury the arch ends inside the arms: extend tangentially backward along each arm
        {
          const ext = (o.crotchExtendMm ?? 0.9);
          const eA = mul(PA.d, -ext), eB = mul(PB.d, -ext);
          // pull the buried ends toward each arm axis so the end caps stay inside the arm solid
          const inA = mul(sub(PA.p, QA), 0.6), inB = mul(sub(PB.p, QB), 0.6);
          const pA2 = add(add(QA, eA), inA), pB2 = add(add(QB, eB), inB);
          pts.unshift(lerp(pA2, QA, 0.5)); pts.unshift(pA2);
          pts.push(lerp(QB, pB2, 0.5)); pts.push(pB2);
          radii.unshift(radii[0]); radii.unshift(radii[0]);
          radii.push(radii[radii.length - 1]); radii.push(radii[radii.length - 1]);
        }
        out.push({ tipId, pts, radii, QA, QB, C, sep, sphere: { p: apex, r: rAp * (o.crotchSphereScale ?? 1.0) } });
      }
    }
  }
  return out;
}

function radiusAtS(route, cum, s) {
  const pts = route.pts, R = route.radii;
  if (s <= 0) return R[0];
  if (s >= cum[cum.length - 1]) return R[R.length - 1];
  let i = 1;
  while (i < cum.length - 1 && cum[i] < s) i++;
  const t = (s - cum[i - 1]) / Math.max(1e-12, cum[i] - cum[i - 1]);
  return R[i - 1] + (R[i] - R[i - 1]) * t;
}

// ------------------------------------------------------------------ elliptical arm sections
// Equal-resin vertical-plane elliptical cross sections on the arm span of each flow route.
// alpha(s) = a/b morphs from 1.0 (circular) at the pillar splice bend up to the target aspect
// over ~2.5 mm, holds, and returns to 1.0 before the neck / shared Y-neck merge. Equal area:
// a = r*sqrt(alpha) along the vertical-plane normal, b = r/sqrt(alpha) along the lateral axis.
export const ARM_SECTION_DEFAULTS = Object.freeze({
  armSectionAspect: 1.4,
  armSectionMorphMm: 2.5,
  armSectionFullMorphArmMm: 5.0,
  armSectionSpliceGuardMm: 0.6,
  armSectionNeckGuardMm: 0.4,
});

const easeC2 = (u) => { u = Math.max(0, Math.min(1, u)); return u * u * u * (u * (6 * u - 15) + 10); };

function stationTangent(P, i) {
  const a = P[Math.max(0, i - 1)], b = P[Math.min(P.length - 1, i + 1)];
  return unit(sub(b, a));
}

function pointSegDist3(p, a, b) {
  const ab = sub(b, a);
  const L2 = dot(ab, ab);
  const t = L2 > 1e-12 ? Math.max(0, Math.min(1, dot(sub(p, a), ab) / L2)) : 0;
  return dist(p, add(a, mul(ab, t)));
}

export function applyEllipticalArmSections(flow, options = {}) {
  const o = { ...ARM_SECTION_DEFAULTS, ...options };
  const target = Math.max(1.0, Number(o.armSectionAspect ?? 1.4));
  const Lm = Math.max(0.5, Number(o.armSectionMorphMm ?? 2.5));
  const routes = flow.routes || [];
  const byTip = new Map();
  for (const r of routes) {
    if (!byTip.has(r.tipId)) byTip.set(r.tipId, []);
    byTip.get(r.tipId).push(r);
  }
  const summary = {
    armSectionAspect: target,
    armSectionMorphMm: Lm,
    ellipticalArmCount: 0,
    peakAspectMax: 1,
    arms: [],
  };
  for (const rt of routes) {
    const P = rt.pts, R = rt.radii, n = P.length;
    const aspect = new Array(n).fill(1);
    rt.aspect = aspect;
    rt.armSection = null;
    if (n < 3 || target <= 1.0001) continue;
    const cum = cumLen(P);
    const T = P.map((_, i) => stationTangent(P, i));
    const elev = T.map((t) => Math.atan2(t[2], Math.hypot(t[0], t[1])) / DEG);
    let iA = 0;
    while (iA < n - 1 && elev[iA] >= 80) iA++;
    const N = rt.neck;
    let iN = n - 1;
    for (let i = Math.max(iA, Math.floor(n * 0.25)); i < n; i++) {
      if (dist(P[i], N) < 0.15) { iN = i; break; }
    }
    const sibs = (byTip.get(rt.tipId) || []).filter((q) => q !== rt);
    let sMerge = Infinity;
    if (sibs.length) {
      for (let i = iA; i <= iN; i++) {
        for (const q of sibs) {
          const QP = q.crotchPts || q.pts;
          let dm = Infinity;
          for (let k = 1; k < QP.length; k++) dm = Math.min(dm, pointSegDist3(P[i], QP[k - 1], QP[k]));
          if (dm < R[i] + 0.12) { sMerge = cum[i]; break; }
        }
        if (Number.isFinite(sMerge)) break;
      }
    }
    const s0 = cum[iA] + o.armSectionSpliceGuardMm;
    let s1 = cum[iN] - o.armSectionNeckGuardMm;
    if (Number.isFinite(sMerge)) s1 = Math.min(s1, sMerge - 0.3);
    const armLen = s1 - s0;
    if (armLen < 0.8) continue;
    const shortScale = Math.min(1, armLen / o.armSectionFullMorphArmMm);
    const peak = 1 + (target - 1) * shortScale;
    const LmEff = Math.min(Lm, Math.max(0.4, 0.5 * armLen));
    let peakUsed = 1;
    for (let i = 0; i < n; i++) {
      const s = cum[i];
      let w = Math.min(easeC2((s - s0) / LmEff), easeC2((s1 - s) / LmEff));
      const h = Math.hypot(T[i][0], T[i][1]);
      w *= easeC2((h - 0.12) / 0.23);
      aspect[i] = 1 + (peak - 1) * Math.max(0, w);
      peakUsed = Math.max(peakUsed, aspect[i]);
    }
    // Sharp plan-view turns (for example where a route hooks back into a shared Y-neck) flip the
    // lateral axis between stations, so an elliptical ring there can twist and leave a shallow
    // underside facet. Keep the section circular through any turn above 40 deg in plan, with a
    // short smooth recovery on both sides.
    if (peakUsed > 1.001) {
      const turn = new Array(n).fill(0);
      for (let i = 1; i < n - 1; i++) {
        const ax = P[i][0] - P[i - 1][0], ay = P[i][1] - P[i - 1][1];
        const bx = P[i + 1][0] - P[i][0], by = P[i + 1][1] - P[i][1];
        const la = Math.hypot(ax, ay), lb = Math.hypot(bx, by);
        if (la < 1e-4 || lb < 1e-4) continue;
        turn[i] = Math.acos(Math.max(-1, Math.min(1, (ax * bx + ay * by) / (la * lb)))) / DEG;
      }
      const rec = 0.8;
      for (let j = 1; j < n - 1; j++) {
        if (turn[j] <= 40) continue;
        for (let i = 0; i < n; i++) {
          const d = Math.abs(cum[i] - cum[j]);
          const keep = easeC2((d - 0.15) / rec);
          aspect[i] = 1 + (aspect[i] - 1) * keep;
        }
      }
      peakUsed = 1;
      for (let i = 0; i < n; i++) peakUsed = Math.max(peakUsed, aspect[i]);
    }
    // Underside-overhang guard: track the exact lowest point of each section ring and require the
    // underside ridge between consecutive stations to climb at >= 45 deg wherever the circular
    // section did. Where the elliptical ridge climbs shallower, pull alpha down at the station
    // whose taller section lowers the ridge, then limit the alpha slope so the profile stays smooth.
    if (o.armSectionOverhangGuard !== false && peakUsed > 1.001) {
      const botPt = (i, al) => {
        const t = T[i];
        let lat = cross(t, [0, 0, 1]);
        const hl = len(lat);
        if (hl < 1e-6 || !(al > 1.0001)) {
          const zp = [-t[0] * t[2], -t[1] * t[2], 1 - t[2] * t[2]];
          const l = len(zp);
          if (l < 1e-9) return [P[i][0], P[i][1], P[i][2] - R[i]];
          return [P[i][0] - (R[i] * zp[0]) / l, P[i][1] - (R[i] * zp[1]) / l, P[i][2] - (R[i] * zp[2]) / l];
        }
        lat = mul(lat, 1 / hl);
        const m = cross(lat, t);
        const aa = R[i] * Math.sqrt(al);
        const sg = m[2] >= 0 ? -1 : 1;
        return [P[i][0] + sg * aa * m[0], P[i][1] + sg * aa * m[1], P[i][2] + sg * aa * m[2]];
      };
      const ridgeSlope = (B0, B1) => {
        const dh = Math.hypot(B1[0] - B0[0], B1[1] - B0[1]);
        if (dh < 1e-6) return 90;
        return Math.atan2(B1[2] - B0[2], dh) / DEG;
      };
      const circB = P.map((_, i) => botPt(i, 1));
      const segOk = (i0, i1, a0, a1) => {
        // segment from station i0 to i1 (route runs upward from pillar toward tip)
        if (Math.abs(T[i0][2]) >= 0.985 && Math.abs(T[i1][2]) >= 0.985) return true;
        const cb = ridgeSlope(circB[i0], circB[i1]);
        const eb = ridgeSlope(botPt(i0, a0), botPt(i1, a1));
        const limit = Math.min(45.0, cb) - 0.05;
        return eb >= limit || cb < -45; // descending circular ridge: not an upward arm underside
      };
      for (let pass = 0; pass < 8; pass++) {
        let changed = false;
        for (let i = 1; i < n; i++) {
          if (aspect[i] <= 1.0001 && aspect[i - 1] <= 1.0001) continue;
          if (segOk(i - 1, i, aspect[i - 1], aspect[i])) continue;
          // lower whichever end is taller; try the later station first when it is rising
          const order = aspect[i] >= aspect[i - 1] ? [i, i - 1] : [i - 1, i];
          for (const j of order) {
            if (aspect[j] <= 1.0001) continue;
            const other = j === i ? i - 1 : i;
            const trial = (aj) => (j === i ? segOk(i - 1, i, aspect[i - 1], aj) : segOk(i - 1, i, aj, aspect[i]));
            if (!trial(1)) { if (aspect[j] > 1) { aspect[j] = 1; changed = true; } if (segOk(i - 1, i, aspect[i - 1], aspect[i])) break; continue; }
            let lo = 1, hi = aspect[j];
            for (let k = 0; k < 20; k++) {
              const mid = 0.5 * (lo + hi);
              if (trial(mid)) lo = mid; else hi = mid;
            }
            if (lo < aspect[j] - 1e-5) { aspect[j] = lo; changed = true; }
            break;
          }
          void 0;
        }
        if (!changed) break;
      }
      // Smooth alpha so local clamping cannot leave kinks: limit rises of alpha along s using the
      // slope of the original smooth morph (plus a small allowance).
      const maxRise = 0.55; // alpha per mm
      for (let q = 0; q < 3; q++) {
        for (let i = 1; i < n; i++) {
          const ds = Math.max(1e-6, cum[i] - cum[i - 1]);
          if (aspect[i] > aspect[i - 1] + maxRise * ds) aspect[i] = aspect[i - 1] + maxRise * ds;
        }
        for (let i = n - 2; i >= 0; i--) {
          const ds = Math.max(1e-6, cum[i + 1] - cum[i]);
          if (aspect[i] > aspect[i + 1] + maxRise * ds) aspect[i] = aspect[i + 1] + maxRise * ds;
        }
      }
      peakUsed = 1;
      for (let i = 0; i < n; i++) peakUsed = Math.max(peakUsed, aspect[i]);
    }
    if (peakUsed <= 1.001) { rt.armSection = null; continue; }
    if (rt.armSection) rt.armSection.peakAspect = peakUsed;
    if (peakUsed <= 1.001) continue;
    rt.armSection = { s0, s1, armLenMm: armLen, peakAspect: peakUsed, iA, iN, merged: Number.isFinite(sMerge) };
    summary.ellipticalArmCount++;
    summary.peakAspectMax = Math.max(summary.peakAspectMax, peakUsed);
  }
  flow.armSections = summary;
  return summary;
}

// Directional 1D beam sweep of one route: tip compliance and peak arm-body stress for unit
// vertical (-Z) and lateral loads, circular vs. the route's elliptical sections.
export function analyzeRouteSections(rt, E = 650) {
  const P = rt.pts, R = rt.radii, n = P.length;
  const asp = rt.aspect || new Array(n).fill(1);
  const cum = cumLen(P);
  const L = cum[n - 1];
  const T = P.map((_, i) => stationTangent(P, i));
  let lx = 0, ly = 0;
  for (let i = 0; i < n; i++) { lx += -T[i][1]; ly += T[i][0]; }
  const ll = Math.hypot(lx, ly) || 1; lx /= ll; ly /= ll;
  const tip = P[n - 1];
  const loads = { v: [0, 0, -1], l: [lx, ly, 0], c: [0.12 * lx, 0.12 * ly, -1] };
  const res = { circ: {}, ell: {} };
  for (const mode of ["circ", "ell"]) {
    for (const [nm, F] of Object.entries(loads)) {
      let dfl = 0, pk = 0;
      for (let i = 0; i < n; i++) {
        const t = T[i];
        const ds = 0.5 * ((i > 0 ? cum[i] - cum[i - 1] : 0) + (i < n - 1 ? cum[i + 1] - cum[i] : 0));
        const d = sub(tip, P[i]);
        const M = cross(d, F);
        const Nax = dot(F, t);
        let lat = cross(t, [0, 0, 1]);
        const hl = len(lat);
        lat = hl > 1e-6 ? mul(lat, 1 / hl) : [1, 0, 0];
        const vAx = cross(lat, t);
        const al = mode === "ell" ? asp[i] : 1;
        const r = R[i];
        const Ic = (Math.PI * Math.pow(r, 4)) / 4;
        const Iv = Ic * al, Il = Ic / al;
        const Sc = Ic / r;
        const Sv = Sc * Math.sqrt(al), Sl = Sc / Math.sqrt(al);
        const A = Math.PI * r * r;
        const Mlat = dot(M, lat);
        const Mv = dot(M, vAx);
        dfl += ds * ((Mlat * Mlat) / (E * Iv) + (Mv * Mv) / (E * Il) + (Nax * Nax) / (E * A));
        if (L - cum[i] > 2.2 && cum[i] > 0.5) {
          const sg = Math.abs(Mlat) / Sv + Math.abs(Mv) / Sl + Math.abs(Nax) / A;
          pk = Math.max(pk, sg);
        }
      }
      res[mode][nm] = { dfl, pk };
    }
  }
  let minW = Infinity, maxA = 1;
  for (let i = 0; i < n; i++) {
    if (asp[i] > 1.02) minW = Math.min(minW, (2 * R[i]) / Math.sqrt(asp[i]));
    maxA = Math.max(maxA, asp[i]);
  }
  // Section properties at the station with the peak aspect on the arm body, plus a transition
  // stress-concentration proxy from the steepest change of the vertical semi-axis a(s) = r*sqrt(alpha)
  // through the morph zones (same fillet-shoulder proxy used by the stiffness refiner).
  let iPk = 0;
  for (let i = 0; i < n; i++) if (asp[i] > asp[iPk]) iPk = i;
  const rPk = R[iPk], aPk = Math.max(1, asp[iPk]);
  const IcPk = (Math.PI * Math.pow(rPk, 4)) / 4, ScPk = IcPk / rPk;
  const ktProxy = (semi) => {
    let kt = 1;
    for (let i = 1; i < n; i++) {
      if (L - cum[i] < 1.2) continue;
      const ds = Math.max(1e-9, cum[i] - cum[i - 1]);
      const d = Math.abs(semi(i) - semi(i - 1)) / ds;
      const k = 1 + 0.6 * Math.pow(Math.max(0, 2 * d), 0.7) * Math.sqrt(Math.max(semi(i), semi(i - 1)) / Math.max(0.05, Math.min(semi(i), semi(i - 1)))) / 2;
      kt = Math.max(kt, k);
    }
    return kt;
  };
  const ktCirc = ktProxy((i) => R[i]);
  const ktEll = ktProxy((i) => R[i] * Math.sqrt(Math.max(1, asp[i])));
  const section = {
    radiusMm: rPk,
    aspect: aPk,
    IvMm4: IcPk * aPk,
    IlMm4: IcPk / aPk,
    SvMm3: ScPk * Math.sqrt(aPk),
    SlMm3: ScPk / Math.sqrt(aPk),
    IcMm4: IcPk,
    ScMm3: ScPk,
    transitionKt: ktEll,
    circularTransitionKt: ktCirc,
    transitionKtRatio: ktEll / Math.max(1e-9, ktCirc),
  };
  const safeRatio = (a, b) => (a <= 1e-12 && b <= 1e-12 ? 1 : a / Math.max(1e-12, b));
  return {
    vertStiffRatio: safeRatio(res.circ.v.dfl, res.ell.v.dfl),
    latDeflRatio: safeRatio(res.ell.l.dfl, res.circ.l.dfl),
    vertDeflRatio: safeRatio(res.ell.v.dfl, res.circ.v.dfl),
    stressMarginRatio: safeRatio(res.circ.c.pk, res.ell.c.pk),
    latStressRatio: safeRatio(res.ell.l.pk, res.circ.l.pk),
    minWidthMm: minW,
    peakAspect: maxA,
    section,
  };
}
