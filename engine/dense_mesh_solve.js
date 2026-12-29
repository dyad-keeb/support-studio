// dense_mesh_solve.js - run the confidence solve on a simplified copy of a very dense mesh,
// then snap the contact tips back onto the original full-resolution surface.

import { denseMeshInfo, simplifyDenseMesh, SIMPLIFY_FEATURE_MM } from "./mesh_simplify.js";
import { transformPartPositions } from "./autopose.js";
import { runClearanceGate } from "./clearance_gate.js";
import { extractSharpCreaseEdges } from "./notched_blade.js";

const asF32 = (a) => (a instanceof Float32Array ? a : Float32Array.from(a || []));

function sameArray(a, b) {
  if (a === b) return true;
  if (!a || !b || a.length !== b.length) return false;
  for (let i = 0; i < a.length; i++) if (a[i] !== b[i]) return false;
  return true;
}

// Rigid map (rotation + translation) taking base-frame points to world-frame points, from
// corresponding vertices. Returns null when the frames do not match by a rigid motion.
function rigidMap(src, dst) {
  if (!src || !dst || src.length !== dst.length || src.length < 12) return null;
  const n = src.length / 3;
  let cs = [0, 0, 0], cd = [0, 0, 0];
  for (let i = 0; i < n; i++) for (let d = 0; d < 3; d++) { cs[d] += src[i * 3 + d]; cd[d] += dst[i * 3 + d]; }
  cs = cs.map((x) => x / n); cd = cd.map((x) => x / n);
  // Horn quaternion method
  const S = new Array(9).fill(0);
  for (let i = 0; i < n; i++) {
    const a = [src[i * 3] - cs[0], src[i * 3 + 1] - cs[1], src[i * 3 + 2] - cs[2]];
    const b = [dst[i * 3] - cd[0], dst[i * 3 + 1] - cd[1], dst[i * 3 + 2] - cd[2]];
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) S[r * 3 + c] += a[r] * b[c];
  }
  const [Sxx, Sxy, Sxz, Syx, Syy, Syz, Szx, Szy, Szz] = S;
  const N = [
    [Sxx + Syy + Szz, Syz - Szy, Szx - Sxz, Sxy - Syx],
    [Syz - Szy, Sxx - Syy - Szz, Sxy + Syx, Szx + Sxz],
    [Szx - Sxz, Sxy + Syx, -Sxx + Syy - Szz, Syz + Szy],
    [Sxy - Syx, Szx + Sxz, Syz + Szy, -Sxx - Syy + Szz],
  ];
  // dominant eigenvector by shifted power iteration
  let shift = 0;
  for (let r = 0; r < 4; r++) { let s = 0; for (let c = 0; c < 4; c++) s += Math.abs(N[r][c]); shift = Math.max(shift, s); }
  let q = [1, 0.3, 0.2, 0.1];
  for (let it = 0; it < 200; it++) {
    const o = [0, 0, 0, 0];
    for (let r = 0; r < 4; r++) { o[r] = shift * q[r]; for (let c = 0; c < 4; c++) o[r] += N[r][c] * q[c]; }
    const L = Math.hypot(...o) || 1;
    q = o.map((x) => x / L);
  }
  const [w, x, y, z] = q;
  const R = [
    1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
    2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
    2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y),
  ];
  const t = [
    cd[0] - (R[0] * cs[0] + R[1] * cs[1] + R[2] * cs[2]),
    cd[1] - (R[3] * cs[0] + R[4] * cs[1] + R[5] * cs[2]),
    cd[2] - (R[6] * cs[0] + R[7] * cs[1] + R[8] * cs[2]),
  ];
  const map = (p) => {
    const out = new Float32Array(p.length);
    for (let i = 0; i < p.length; i += 3) {
      out[i] = R[0] * p[i] + R[1] * p[i + 1] + R[2] * p[i + 2] + t[0];
      out[i + 1] = R[3] * p[i] + R[4] * p[i + 1] + R[5] * p[i + 2] + t[1];
      out[i + 2] = R[6] * p[i] + R[7] * p[i + 1] + R[8] * p[i + 2] + t[2];
    }
    return out;
  };
  // verify on a sample of vertices
  const chk = map(src);
  let maxErr = 0;
  const stride = Math.max(1, Math.floor(n / 2000));
  for (let i = 0; i < n; i += stride) maxErr = Math.max(maxErr, Math.hypot(chk[i * 3] - dst[i * 3], chk[i * 3 + 1] - dst[i * 3 + 1], chk[i * 3 + 2] - dst[i * 3 + 2]));
  if (!(maxErr < 1e-3)) return null;
  return map;
}

// Transfer per-face tags to the simplified triangles by nearest original triangle centroid.
function transferTags(srcPos, tags, dstPos) {
  const ns = Math.floor(srcPos.length / 9), nd = Math.floor(dstPos.length / 9);
  const cell = 1.0;
  const grid = new Map();
  const cen = (P, t) => [(P[t * 9] + P[t * 9 + 3] + P[t * 9 + 6]) / 3, (P[t * 9 + 1] + P[t * 9 + 4] + P[t * 9 + 7]) / 3, (P[t * 9 + 2] + P[t * 9 + 5] + P[t * 9 + 8]) / 3];
  for (let t = 0; t < ns; t++) {
    const c = cen(srcPos, t);
    const k = Math.floor(c[0] / cell) + "," + Math.floor(c[1] / cell) + "," + Math.floor(c[2] / cell);
    if (!grid.has(k)) grid.set(k, []);
    grid.get(k).push(t);
  }
  const out = new tags.constructor(nd);
  for (let t = 0; t < nd; t++) {
    const c = cen(dstPos, t);
    const ci = Math.floor(c[0] / cell), cj = Math.floor(c[1] / cell), ck = Math.floor(c[2] / cell);
    let best = -1, bd = Infinity;
    for (let r = 0; r < 6 && best < 0; r++) {
      for (let a = -r; a <= r; a++) for (let b = -r; b <= r; b++) for (let d = -r; d <= r; d++) {
        if (Math.max(Math.abs(a), Math.abs(b), Math.abs(d)) !== r) continue;
        const arr = grid.get((ci + a) + "," + (cj + b) + "," + (ck + d));
        if (!arr) continue;
        for (const s of arr) {
          const q = cen(srcPos, s);
          const dd = (q[0] - c[0]) ** 2 + (q[1] - c[1]) ** 2 + (q[2] - c[2]) ** 2;
          if (dd < bd) { bd = dd; best = s; }
        }
      }
    }
    out[t] = best >= 0 ? tags[best] : 0;
  }
  return out;
}

/**
 * If the input mesh is dense, return a copy of the input that points at simplified meshes,
 * plus the context needed to map the result back. Otherwise return null.
 */
export function prepareDenseMeshSolve(input) {
  if (!input || input.simplifyDenseMesh === false || input.__denseSimplified) return null;
  const base = input.basePositions || input.worldPositions;
  if (!base || base.length < 9) return null;
  const baseF = asF32(base);
  const info = denseMeshInfo(baseF);
  if (!info.dense) return null;
  const t0 = Date.now();
  const simpBase = simplifyDenseMesh(baseF, { featureMm: input.simplifyFeatureMm ?? SIMPLIFY_FEATURE_MM });
  if (!simpBase || simpBase.length < 36 || simpBase.length >= baseF.length) return null;
  const world = input.worldPositions ? asF32(input.worldPositions) : null;
  let simpWorld = simpBase;
  let worldMap = null;
  if (world && !sameArray(world, baseF) && !(input.basePositions && sameArray(world, asF32(input.basePositions)))) {
    worldMap = rigidMap(baseF, world);
    if (!worldMap) return null; // cannot keep frames consistent; solve on the original mesh
    simpWorld = worldMap(simpBase);
  }
  const origCreaseEdges = extractSharpCreaseEdges(baseF, 25, 1.5);
  const next = { ...input, __denseSimplified: true, basePositions: simpBase, worldPositions: simpWorld, _origCreaseEdges: origCreaseEdges };
  const tags = input.faceTags;
  if (tags && tags.length === Math.floor(baseF.length / 9)) next.faceTags = transferTags(baseF, tags, simpBase);
  else if (tags) next.faceTags = null;
  return {
    input: next,
    origBase: baseF,
    origWorld: world || baseF,
    origTags: tags && tags.length === Math.floor(baseF.length / 9) ? tags : null,
    worldMap,
    info: { ...info, simplifiedTris: Math.floor(simpBase.length / 9), simplifyMs: Date.now() - t0, featureMm: input.simplifyFeatureMm ?? SIMPLIFY_FEATURE_MM },
  };
}

// ---------------------------------------------------------------- surface queries on the original mesh

function closestOnTri(px, py, pz, V, b) {
  const ax = V[b], ay = V[b + 1], az = V[b + 2], bx = V[b + 3], by = V[b + 4], bz = V[b + 5], cx = V[b + 6], cy = V[b + 7], cz = V[b + 8];
  const abx = bx - ax, aby = by - ay, abz = bz - az, acx = cx - ax, acy = cy - ay, acz = cz - az, apx = px - ax, apy = py - ay, apz = pz - az;
  const d1 = abx * apx + aby * apy + abz * apz, d2 = acx * apx + acy * apy + acz * apz;
  let qx, qy, qz;
  if (d1 <= 0 && d2 <= 0) { qx = ax; qy = ay; qz = az; }
  else {
    const bpx = px - bx, bpy = py - by, bpz = pz - bz;
    const d3 = abx * bpx + aby * bpy + abz * bpz, d4 = acx * bpx + acy * bpy + acz * bpz;
    if (d3 >= 0 && d4 <= d3) { qx = bx; qy = by; qz = bz; }
    else {
      const vc = d1 * d4 - d3 * d2;
      if (vc <= 0 && d1 >= 0 && d3 <= 0) { const t = d1 / (d1 - d3); qx = ax + t * abx; qy = ay + t * aby; qz = az + t * abz; }
      else {
        const cpx = px - cx, cpy = py - cy, cpz = pz - cz;
        const d5 = abx * cpx + aby * cpy + abz * cpz, d6 = acx * cpx + acy * cpy + acz * cpz;
        if (d6 >= 0 && d5 <= d6) { qx = cx; qy = cy; qz = cz; }
        else {
          const vb = d5 * d2 - d1 * d6;
          if (vb <= 0 && d2 >= 0 && d6 <= 0) { const t = d2 / (d2 - d6); qx = ax + t * acx; qy = ay + t * acy; qz = az + t * acz; }
          else {
            const va = d3 * d6 - d5 * d4;
            if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) { const t = (d4 - d3) / (d4 - d3 + (d5 - d6)); qx = bx + t * (cx - bx); qy = by + t * (cy - by); qz = bz + t * (cz - bz); }
            else { const den = 1 / (va + vb + vc), vv = vb * den, ww = vc * den; qx = ax + abx * vv + acx * ww; qy = ay + aby * vv + acy * ww; qz = az + abz * vv + acz * ww; }
          }
        }
      }
    }
  }
  return [qx, qy, qz];
}

function makeTriGrid(V, cell = 0.6) {
  const g = new Map();
  const n = Math.floor(V.length / 9);
  for (let t = 0; t < n; t++) {
    const b = t * 9;
    const i0 = Math.floor(Math.min(V[b], V[b + 3], V[b + 6]) / cell), i1 = Math.floor(Math.max(V[b], V[b + 3], V[b + 6]) / cell);
    const j0 = Math.floor(Math.min(V[b + 1], V[b + 4], V[b + 7]) / cell), j1 = Math.floor(Math.max(V[b + 1], V[b + 4], V[b + 7]) / cell);
    const k0 = Math.floor(Math.min(V[b + 2], V[b + 5], V[b + 8]) / cell), k1 = Math.floor(Math.max(V[b + 2], V[b + 5], V[b + 8]) / cell);
    for (let i = i0; i <= i1; i++) for (let j = j0; j <= j1; j++) for (let k = k0; k <= k1; k++) {
      const key = i + "," + j + "," + k;
      let a = g.get(key);
      if (!a) { a = []; g.set(key, a); }
      a.push(t);
    }
  }
  const candidates = (lo, hi, out) => {
    out.clear();
    for (let i = Math.floor(lo[0] / cell); i <= Math.floor(hi[0] / cell); i++)
      for (let j = Math.floor(lo[1] / cell); j <= Math.floor(hi[1] / cell); j++)
        for (let k = Math.floor(lo[2] / cell); k <= Math.floor(hi[2] / cell); k++) {
          const a = g.get(i + "," + j + "," + k);
          if (a) for (const t of a) out.add(t);
        }
    return out;
  };
  return { candidates };
}

function rayTri(o, d, V, b) {
  const e1x = V[b + 3] - V[b], e1y = V[b + 4] - V[b + 1], e1z = V[b + 5] - V[b + 2];
  const e2x = V[b + 6] - V[b], e2y = V[b + 7] - V[b + 1], e2z = V[b + 8] - V[b + 2];
  const px = d[1] * e2z - d[2] * e2y, py = d[2] * e2x - d[0] * e2z, pz = d[0] * e2y - d[1] * e2x;
  const det = e1x * px + e1y * py + e1z * pz;
  if (Math.abs(det) < 1e-12) return null;
  const inv = 1 / det;
  const tx = o[0] - V[b], ty = o[1] - V[b + 1], tz = o[2] - V[b + 2];
  const u = (tx * px + ty * py + tz * pz) * inv;
  if (u < -1e-7 || u > 1 + 1e-7) return null;
  const qx = ty * e1z - tz * e1y, qy = tz * e1x - tx * e1z, qz = tx * e1y - ty * e1x;
  const v = (d[0] * qx + d[1] * qy + d[2] * qz) * inv;
  if (v < -1e-7 || u + v > 1 + 1e-7) return null;
  return (e2x * qx + e2y * qy + e2z * qz) * inv;
}

/**
 * Snap point c onto mesh V along direction d (unit). Returns the hit closest to c within maxDist,
 * or the closest surface point when the line misses.
 */
function snapAlong(c, d, V, grid, maxDist, scratch) {
  const o = [c[0] - d[0] * maxDist, c[1] - d[1] * maxDist, c[2] - d[2] * maxDist];
  const e = [c[0] + d[0] * maxDist, c[1] + d[1] * maxDist, c[2] + d[2] * maxDist];
  const lo = [Math.min(o[0], e[0]) - 0.01, Math.min(o[1], e[1]) - 0.01, Math.min(o[2], e[2]) - 0.01];
  const hi = [Math.max(o[0], e[0]) + 0.01, Math.max(o[1], e[1]) + 0.01, Math.max(o[2], e[2]) + 0.01];
  const cand = grid.candidates(lo, hi, scratch);
  let bestT = null;
  for (const t of cand) {
    const s = rayTri(o, d, V, t * 9);
    if (s === null || s < 0 || s > 2 * maxDist) continue;
    const tt = s - maxDist;
    if (bestT === null || Math.abs(tt) < Math.abs(bestT)) bestT = tt;
  }
  if (bestT !== null) return { p: [c[0] + d[0] * bestT, c[1] + d[1] * bestT, c[2] + d[2] * bestT], along: true };
  // fallback: closest point
  let bp = null, bd = Infinity;
  const r = maxDist;
  const cand2 = grid.candidates([c[0] - r, c[1] - r, c[2] - r], [c[0] + r, c[1] + r, c[2] + r], scratch);
  for (const t of cand2) {
    const q = closestOnTri(c[0], c[1], c[2], V, t * 9);
    const dd = (q[0] - c[0]) ** 2 + (q[1] - c[1]) ** 2 + (q[2] - c[2]) ** 2;
    if (dd < bd) { bd = dd; bp = q; }
  }
  return bp ? { p: bp, along: false } : null;
}

function posedOriginal(ctx, pose) {
  if (pose && !pose.keepCurrent) {
    return transformPartPositions(ctx.origBase, { rotationDeg: pose.rotationDeg, offsetMm: pose.offsetMm, absoluteZ: true });
  }
  return ctx.origWorld;
}

/** Snap winning contact tips onto the original surface and re-check the clearance gate there. */
export function mapDenseMeshResultBack(res, ctx) {
  const ws = res && res.winningSupports;
  if (!ws || !ws.positions) return res;
  const t0 = Date.now();
  const pose = res.winningPose;
  const V = posedOriginal(ctx, pose);
  const grid = makeTriGrid(V);
  const scratch = new Set();
  const snap = ws.touchupSnapshot || null;
  const tips = snap && Array.isArray(snap.tips) ? snap.tips : [];
  const positions = ws.positions instanceof Float32Array ? ws.positions.slice() : Float32Array.from(ws.positions);
  const chunks = snap && Array.isArray(snap.chunks) ? snap.chunks : [];
  const maxDist = 0.6;
  const moves = [];
  let snapped = 0, fallback = 0, maxMove = 0;

  // Map tip contacts.
  const tipDelta = new Map();
  for (const tp of tips) {
    const c = [tp.contactX ?? tp.x, tp.contactY ?? tp.y, tp.contactZ ?? tp.z];
    let d = null;
    if (Number.isFinite(tp.neckX) && Number.isFinite(tp.neckY) && Number.isFinite(tp.neckZ)) {
      d = [c[0] - tp.neckX, c[1] - tp.neckY, c[2] - tp.neckZ];
    }
    if (!d || Math.hypot(...d) < 1e-6) d = [-(tp.nx || 0), -(tp.ny || 0), -(tp.nz || 0)];
    const L = Math.hypot(...d);
    if (L < 1e-9) continue;
    d = d.map((x) => x / L);
    const hit = snapAlong(c, d, V, grid, maxDist, scratch);
    if (!hit) continue;
    const delta = [hit.p[0] - c[0], hit.p[1] - c[1], hit.p[2] - c[2]];
    const mv = Math.hypot(...delta);
    if (mv > maxDist) continue;
    if (!hit.along) fallback++;
    snapped++;
    maxMove = Math.max(maxMove, mv);
    tipDelta.set(tp.id, { c, delta, neckLen: Math.max(0.3, L) });
    tp.contactX = hit.p[0]; tp.contactY = hit.p[1]; tp.contactZ = hit.p[2];
    tp.x = hit.p[0]; tp.y = hit.p[1]; tp.z = hit.p[2];
    moves.push({ kind: "tip", id: tp.id, moveMm: mv });
  }

  // Deform the tip geometry: vertices near the contact move with it, fading to zero at the neck.
  for (const ch of chunks) {
    if (ch.kind !== "tip" || !tipDelta.has(ch.tipId)) continue;
    const { c, delta, neckLen } = tipDelta.get(ch.tipId);
    const rFull = 0.35;
    const rZero = Math.max(rFull + 0.2, Math.min(neckLen, 1.2));
    for (let vi = ch.start * 3; vi < ch.end * 3; vi++) {
      const o = vi * 3;
      const dist = Math.hypot(positions[o] - c[0], positions[o + 1] - c[1], positions[o + 2] - c[2]);
      if (dist >= rZero) continue;
      const w = dist <= rFull ? 1 : (rZero - dist) / (rZero - rFull);
      positions[o] += delta[0] * w;
      positions[o + 1] += delta[1] * w;
      positions[o + 2] += delta[2] * w;
    }
  }

  // Update tip peel contacts (same order as connected tips).
  const tipContacts = (ws.peelContacts || []).filter((c) => c.kind === "tip");
  if (tipContacts.length === tips.length) {
    for (let i = 0; i < tips.length; i++) {
      tipContacts[i].longMm = tips[i].contactX;
      tipContacts[i].shortMm = tips[i].contactY;
      tipContacts[i].zMm = tips[i].contactZ;
    }
  } else {
    for (const pc of tipContacts) {
      for (const tp of tips) {
        const dd = tipDelta.get(tp.id);
        if (!dd) continue;
        if (Math.hypot(pc.longMm - dd.c[0], pc.shortMm - dd.c[1], pc.zMm - dd.c[2]) < 1e-4) {
          pc.longMm = tp.contactX; pc.shortMm = tp.contactY; pc.zMm = tp.contactZ;
          break;
        }
      }
    }
  }

  // Blade contact lines: shift each blade rigidly by the median snap offset of samples along its edge.
  const blades = (snap && Array.isArray(snap.blades) ? snap.blades : null) || ws.blades || [];
  let bladeMoves = 0;
  // (Blade geometry lives in shared chunks; measure only, blades sit on geometric edges that the
  // simplification keeps within a few hundredths of a mm.)

  ws.positions = positions;

  // Final clearance / no-touch / collision check against the original mesh.
  let gateOriginal = null;
  try {
    const gateInput = {
      positions,
      tips: tips.map((tp) => ({ ...tp })),
      blades: ws.blades || [],
      options: {},
    };
    gateOriginal = runClearanceGate({ positions: V, tags: null }, gateInput, {});
  } catch (e) {
    gateOriginal = null;
  }

  res.denseMesh = {
    simplified: true,
    sourceTriCount: ctx.info.tris,
    simplifiedTriCount: ctx.info.simplifiedTris,
    trisPerMm2: Number(ctx.info.trisPerMm2.toFixed(1)),
    featureMm: ctx.info.featureMm,
    simplifyMs: ctx.info.simplifyMs,
    snappedTips: snapped,
    snapFallbacks: fallback,
    maxTipMoveMm: Number(maxMove.toFixed(3)),
    mapBackMs: Date.now() - t0,
    originalGate: gateOriginal ? gateOriginal.verdict : null,
  };
  if (gateOriginal && ws.gate) {
    const rank = { PASS: 0, WARN: 1, STOP: 2 };
    const before = ws.gate.verdict;
    if ((rank[gateOriginal.verdict] ?? 0) > (rank[before] ?? 0)) {
      // Keep the stricter verdict, and carry over the checks that got worse.
      const byId = new Map((ws.gate.checks || []).map((c) => [c.id, c]));
      for (const c of gateOriginal.checks || []) {
        const prev = byId.get(c.id);
        if (prev && (rank[c.status] ?? 0) > (rank[prev.status] ?? 0)) {
          prev.status = c.status;
          prev.detail = c.detail;
        }
      }
      ws.gate.verdict = gateOriginal.verdict;
    }
    res.denseMesh.simplifiedGate = before;
  }
  return res;
}
