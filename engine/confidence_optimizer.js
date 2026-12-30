// confidence_optimizer.js - Phase 5 Closed-Loop Target Confidence Optimizer.
// Multi-basin orientation search + supported Topo-Opt screening + failure-mode-targeted
// reinforcement + plateau/local-minimum escape + local orientation refinement + high-trial MC verification.
// Zero-dependency ES module: runs in Browser Web Worker and Headless Node.

import { searchAutoPose, transformPartPositions } from "./autopose.js";
import { createFaceAngleEvaluator, resolvePreferredFaceAngle } from "./face_angle.js";
import { optimizeSupports, DEFAULT_TOPO_OPTIONS } from "./topo_optimizer.js";
import { generateSupports, DEFAULT_SUPPORT_OPTIONS } from "./support_generator.js";
import { runClearanceGate } from "./clearance_gate.js";
import { sliceMesh } from "../slicer.js";
import { runMonteCarloSim, failureModeLabel } from "./monte_carlo.js";
import { runPeelJob } from "../peel_worker.js";
import { mergeCalibration, toPeelSimParams } from "./calibration_profile.js";
import { prepareDenseMeshSolve, mapDenseMeshResultBack } from "./dense_mesh_solve.js";
import { transformSharpCreaseEdges } from "./notched_blade.js";

const DEG = Math.PI / 180;
const now = () => (typeof performance !== "undefined" ? performance.now() : Date.now());

// Phones and low-memory devices (iOS Safari in particular) get smaller Monte Carlo batches.
export function isLowMemoryDevice() {
  if (typeof navigator === "undefined" || !navigator) return false;
  const ua = String(navigator.userAgent || "");
  if (/Node\.js/i.test(ua)) return false;
  const ios = /iPhone|iPad|iPod/i.test(ua) || (navigator.platform === "MacIntel" && Number(navigator.maxTouchPoints) > 1);
  const mem = Number(navigator.deviceMemory);
  const mobile = /Android|Mobile/i.test(ua) || (Number(navigator.maxTouchPoints) > 1 && /Macintosh/i.test(ua));
  return ios || mobile || (Number.isFinite(mem) && mem > 0 && mem <= 4);
}
const yieldToGc = () => new Promise((resolve) => setTimeout(resolve, 0));

// One confidence evaluator for screening, reinforcement, and final verification: the peel tab's
// 3.5 mm membrane grid and its full-height layer sampling. Scores from every stage are comparable.
export const CONFIDENCE_GRID_STEP_MM = 3.5;
// Same slice pixel as the peel timeline (0.85 mm), so the Monte Carlo layers see the
// same rasterized part and support sections as the deterministic peel check.
const CONFIDENCE_EVAL = { gridStepMm: CONFIDENCE_GRID_STEP_MM, layerSampling: "peel", pixelMm: 0.85 };

// ---------------------------------------------------------------- SO(3) orientation distance
function rotMatrixXYZ(rxDeg, ryDeg, rzDeg) {
  const ax = rxDeg * DEG, ay = ryDeg * DEG, az = rzDeg * DEG;
  const cx = Math.cos(ax), sx = Math.sin(ax);
  const cy = Math.cos(ay), sy = Math.sin(ay);
  const cz = Math.cos(az), sz = Math.sin(az);
  return [
    cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx,
    sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx,
    -sy, cy * sx, cy * cx,
  ];
}

/** True SO(3) geodesic angular distance (deg) between two XYZ rotations. */
export function orientationDistanceDeg(a, b) {
  const ra = rotMatrixXYZ(Number(a.rx) || 0, Number(a.ry) || 0, Number(a.rz) || 0);
  const rb = rotMatrixXYZ(Number(b.rx) || 0, Number(b.ry) || 0, Number(b.rz) || 0);
  // trace(Ra^T * Rb) = sum_i ra[i] * rb[i]
  let tr = 0;
  for (let i = 0; i < 9; i++) tr += ra[i] * rb[i];
  const cosAng = Math.max(-1, Math.min(1, (tr - 1) * 0.5));
  return Math.acos(cosAng) / DEG;
}

function boundsOf(pos) {
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity, minZ = Infinity, maxZ = -Infinity;
  for (let i = 0; i < pos.length; i += 3) {
    const x = pos[i], y = pos[i + 1], z = pos[i + 2];
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
    if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
  }
  return {
    minX, maxX, minY, maxY, minZ, maxZ,
    sizeX: Math.max(0, maxX - minX),
    sizeY: Math.max(0, maxY - minY),
    sizeZ: Math.max(0, maxZ - minZ),
    cx: 0.5 * (minX + maxX),
    cy: 0.5 * (minY + maxY),
  };
}

function cornerPlacementForOrientation(basePos, origBounds, rot, plateBounds, corner = "front-left", targetMinZ = 4.0) {
  const rotated = transformPartPositions(basePos, {
    rotationDeg: rot,
    offsetMm: { x: 0, y: 0, z: targetMinZ },
    absoluteZ: true,
  });
  const b = boundsOf(rotated);
  const pMinX = Number(plateBounds?.minX ?? 0);
  const pMaxX = Number(plateBounds?.maxX ?? 218.88);
  const pMinY = Number(plateBounds?.minY ?? 0);
  const pMaxY = Number(plateBounds?.maxY ?? 122.88);
  const margin = 4.0;
  const availX = pMaxX - pMinX - 2 * margin;
  const availY = pMaxY - pMinY - 2 * margin;
  if (b.sizeX > availX + 4 || b.sizeY > availY + 4) return null;

  const loX = Math.min((pMinX + pMaxX) * 0.5, pMinX + margin + b.sizeX * 0.5);
  const hiX = Math.max((pMinX + pMaxX) * 0.5, pMaxX - margin - b.sizeX * 0.5);
  const loY = Math.min((pMinY + pMaxY) * 0.5, pMinY + margin + b.sizeY * 0.5);
  const hiY = Math.max((pMinY + pMaxY) * 0.5, pMaxY - margin - b.sizeY * 0.5);

  let cx = (pMinX + pMaxX) * 0.5;
  let cy = (pMinY + pMaxY) * 0.5;
  if (corner === "front-left") { cx = loX; cy = loY; }
  else if (corner === "front-right") { cx = hiX; cy = loY; }
  else if (corner === "back-left") { cx = loX; cy = hiY; }
  else if (corner === "back-right") { cx = hiX; cy = hiY; }

  return {
    label: (rot.rx === 0 && rot.ry === 0 && rot.rz === 0 ? "Baseline" : "Tilt " + rot.rx + "/" + rot.ry + "/" + rot.rz) + " (" + corner + ")",
    posLabel: corner,
    rotationDeg: { rx: rot.rx, ry: rot.ry, rz: rot.rz },
    offsetMm: {
      x: Number((cx - b.cx).toFixed(2)),
      y: Number((cy - b.cy).toFixed(2)),
      z: Number(targetMinZ.toFixed(2)),
    },
  };
}

// ---------------------------------------------------------------- metrics & reinforcement
function summarizeMc(mc, targetConfidence) {
  const cbz = Array.isArray(mc?.confidenceByZ) ? mc.confidenceByZ : [];
  let minZProb = cbz.length ? Infinity : (mc?.successProbability ?? 0);
  let worstLayer = null;
  const weakBands = [];

  for (const e of cbz) {
    if (!worstLayer || e.successProb < worstLayer.successProb) {
      worstLayer = e;
      minZProb = e.successProb;
    }
    if (e.successProb < targetConfidence) weakBands.push(e);
  }

  const overallProb = Number(mc?.successProbability ?? 0);
  let geoMeanProb = overallProb;
  if (cbz.length) {
    let mcLogSum = 0;
    for (const e of cbz) mcLogSum += Math.log(Math.max(1e-6, Number(e.successProb) || 0));
    geoMeanProb = Math.exp(mcLogSum / cbz.length);
  }
  const worstMode =
    (worstLayer && worstLayer.dominantMode && worstLayer.dominantMode !== "none" ? worstLayer.dominantMode : null) ||
    (mc?.failureModesByZ && mc.failureModesByZ[0] ? mc.failureModesByZ[0].mode : "none");

  const worstZBand = worstLayer
    ? "z = " + Math.floor(worstLayer.zMm / 8) * 8 + "-" + (Math.floor(worstLayer.zMm / 8) * 8 + 8) + " mm"
    : (mc?.failureModesByZ && mc.failureModesByZ[0] ? mc.failureModesByZ[0].zBand : "-");

  return {
    overallProb,
    overallPct: Number((overallProb * 100).toFixed(1)),
    geoMeanProb,
    geoMeanPct: Number((geoMeanProb * 100).toFixed(1)),
    minZProb,
    minZPct: Number((minZProb * 100).toFixed(1)),
    worstMode,
    worstZBand,
    weakBands,
    minMargin: Number.isFinite(Number(mc?.nominalMinMargin)) ? Number(mc.nominalMinMargin) : (worstLayer ? Number(worstLayer.meanMargin) || 0 : 0),
    targetMet: overallProb >= targetConfidence && minZProb >= targetConfidence,
  };
}


// Bottom footprint of a posed part within the first 0.20 mm: a dead-horizontal flat edge shows up as a
// long, thin line (large major span, tiny minor span), a flat face as a large patch in both directions.
// Corner-first poses start at a small point.
function bottomFootprint(pos) {
  if (!pos || pos.length < 9) return { major: 0, minor: 0, edge: false };
  let zMin = Infinity;
  for (let i = 2; i < pos.length; i += 3) if (pos[i] < zMin) zMin = pos[i];
  const xs = [], ys = [];
  for (let i = 0; i + 2 < pos.length; i += 3) if (pos[i + 2] <= zMin + 0.20) { xs.push(pos[i]); ys.push(pos[i + 1]); }
  const n = xs.length;
  if (n < 2) return { major: 0, minor: 0, edge: false };
  let mx = 0, my = 0;
  for (let k = 0; k < n; k++) { mx += xs[k]; my += ys[k]; }
  mx /= n; my /= n;
  let vxx = 0, vyy = 0, vxy = 0;
  for (let k = 0; k < n; k++) { const dx = xs[k] - mx, dy = ys[k] - my; vxx += dx * dx; vyy += dy * dy; vxy += dx * dy; }
  vxx /= n; vyy /= n; vxy /= n;
  const tr = vxx + vyy, disc = Math.sqrt(Math.max(0, (vxx - vyy) * (vxx - vyy) + 4 * vxy * vxy));
  const major = Math.sqrt(12 * 0.5 * (tr + disc));
  const minor = Math.sqrt(12 * Math.max(0, 0.5 * (tr - disc)));
  const edge = major > 3.2 && minor < 1.6 && major / Math.max(minor, 0.3) > 3.0;
  // Flat face start: the first 0.20 mm already covers a large two-dimensional patch.
  const face = !edge && major >= 6.0 && minor >= 3.0;
  return { major, minor, edge, face, flat: edge || face };
}


// ---------------------------------------------------------------- Step 2: 0%-basin ranking and compound-tilt pose search
function matMul3(A, B) {
  const C = new Array(9);
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) C[i * 3 + j] = A[i * 3] * B[j] + A[i * 3 + 1] * B[3 + j] + A[i * 3 + 2] * B[6 + j];
  return C;
}

function eulerFromRotXYZ(R) {
  const sy = -R[6];
  let rx, ry, rz;
  if (Math.abs(sy) < 0.999999) {
    ry = Math.asin(Math.max(-1, Math.min(1, sy)));
    rx = Math.atan2(R[7], R[8]);
    rz = Math.atan2(R[3], R[0]);
  } else {
    ry = sy > 0 ? Math.PI / 2 : -Math.PI / 2;
    rz = 0;
    rx = Math.atan2(-R[5], R[4]);
  }
  const d = (a) => {
    let v = a / DEG;
    while (v > 180) v -= 360;
    while (v <= -180) v += 360;
    return Math.round(v);
  };
  return { rx: d(rx), ry: d(ry), rz: d(rz) };
}

function principalFrameMatrix(pos) {
  const n = Math.floor(pos.length / 3);
  if (n < 3) return [1, 0, 0, 0, 1, 0, 0, 0, 1];
  const c = [0, 0, 0];
  for (let i = 0; i < pos.length; i += 3) { c[0] += pos[i]; c[1] += pos[i + 1]; c[2] += pos[i + 2]; }
  c[0] /= n; c[1] /= n; c[2] /= n;
  let A = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < pos.length; i += 3) {
    const d = [pos[i] - c[0], pos[i + 1] - c[1], pos[i + 2] - c[2]];
    for (let a = 0; a < 3; a++) for (let b = 0; b < 3; b++) A[a][b] += d[a] * d[b];
  }
  let V = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  const mm = (X, Y) => X.map((row, i) => Y[0].map((_, j) => row.reduce((acc, _, k) => acc + X[i][k] * Y[k][j], 0)));
  for (let it = 0; it < 60; it++) {
    let p = 0, q = 1, mx = Math.abs(A[0][1]);
    if (Math.abs(A[0][2]) > mx) { p = 0; q = 2; mx = Math.abs(A[0][2]); }
    if (Math.abs(A[1][2]) > mx) { p = 1; q = 2; mx = Math.abs(A[1][2]); }
    if (mx < 1e-12 * (Math.abs(A[0][0]) + Math.abs(A[1][1]) + Math.abs(A[2][2]) + 1e-30)) break;
    const th = 0.5 * Math.atan2(2 * A[p][q], A[q][q] - A[p][p]);
    const cs = Math.cos(th), sn = Math.sin(th);
    const J = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    J[p][p] = cs; J[q][q] = cs; J[p][q] = sn; J[q][p] = -sn;
    const JT = J[0].map((_, i) => J.map((r) => r[i]));
    A = mm(mm(JT, A), J);
    V = mm(V, J);
  }
  const idx = [0, 1, 2].sort((a, b) => A[b][b] - A[a][a]);
  const ax = idx.map((i) => [V[0][i], V[1][i], V[2][i]]);
  let F = [...ax[0], ...ax[1], ...ax[2]];
  const det = F[0] * (F[4] * F[8] - F[5] * F[7]) - F[1] * (F[3] * F[8] - F[5] * F[6]) + F[2] * (F[3] * F[7] - F[4] * F[6]);
  if (det < 0) F = [F[0], F[1], F[2], F[3], F[4], F[5], -F[6], -F[7], -F[8]];
  return F;
}

function compoundTiltRotations(basePositions) {
  const F = principalFrameMatrix(basePositions);
  const Fflip = matMul3(rotMatrixXYZ(180, 0, 0), F);
  const out = [];
  const quads = [[45, 45], [45, -45], [-45, 45], [-45, -45]];
  for (const flip of [0, 180]) {
    const Fh = flip ? Fflip : F;
    for (const psi of [0, 30, 60, 90, 120, 150]) {
      for (const [a, b] of quads) {
        for (const yaw of [0, -20, 20]) {
          const R = matMul3(rotMatrixXYZ(0, 0, yaw), matMul3(rotMatrixXYZ(a, b, 0), matMul3(rotMatrixXYZ(0, 0, psi), Fh)));
          const e = eulerFromRotXYZ(R);
          out.push({ rotationDeg: e, flip, psi, a, b, yaw, label: "Compound tilt " + e.rx + "/" + e.ry + "/" + e.rz });
        }
      }
    }
  }
  return out;
}

// Deterministic screening summary from the full-height peel timeline. Layer "survival" is a
// smooth function of the nominal margin (0.5 at margin 1.0), so candidates that all sit at 0%
// Monte Carlo confidence can still be ordered by how close their weak layers are to passing.
const PEEL_SURVIVAL_WIDTH = 0.12;
function marginSurvival(m) {
  const x = (Number(m) - 1.0) / PEEL_SURVIVAL_WIDTH;
  if (x > 40) return 1;
  if (x < -40) return 0;
  return 1 / (1 + Math.exp(-x));
}
function summarizePeel(peel, targetConfidence) {
  const tl = Array.isArray(peel && peel.timeline) ? peel.timeline : [];
  const layers = tl.map((l) => ({
    zMm: Number(l.zMm),
    successProb: marginSurvival(l.minMargin),
    meanMargin: Number(l.minMargin) || 0,
    dominantMode: l.dominantMode || "none",
  }));
  let worstLayer = null;
  const weakBands = [];
  for (const e of layers) {
    if (!worstLayer || e.meanMargin < worstLayer.meanMargin) worstLayer = e;
    if (e.successProb < targetConfidence) weakBands.push(e);
  }
  // Overall: correlated whole-print survival bound (cannot exceed the weakest layer).
  let logSum = 0;
  for (const e of layers) logSum += Math.log(Math.max(1e-6, e.successProb));
  const minZProb = worstLayer ? worstLayer.successProb : 0;
  const geoMeanProb = layers.length ? Math.exp(logSum / layers.length) : 0;
  const minMargin = worstLayer ? Number(worstLayer.meanMargin) || 0 : 0;
  const rawCorrProb = layers.length ? Math.exp(logSum / Math.sqrt(layers.length)) : 0;
  const overallProb = layers.length ? Math.min(minZProb, rawCorrProb) : 0;
  const margins = layers.map((e) => e.meanMargin).sort((a, b) => a - b);
  const medianMargin = margins.length ? margins[Math.floor(margins.length / 2)] : 0;
  const worstMode = (worstLayer && worstLayer.dominantMode && worstLayer.dominantMode !== "none")
    ? worstLayer.dominantMode
    : ((peel && peel.dominantFailureMode) || "none");
  const worstZBand = worstLayer
    ? "z = " + Math.floor(worstLayer.zMm / 8) * 8 + "-" + (Math.floor(worstLayer.zMm / 8) * 8 + 8) + " mm"
    : "-";
  return {
    overallProb,
    overallPct: Number((overallProb * 100).toFixed(1)),
    geoMeanProb,
    geoMeanPct: Number((geoMeanProb * 100).toFixed(1)),
    minZProb,
    minZPct: Number((minZProb * 100).toFixed(1)),
    worstMode,
    worstZBand,
    weakBands,
    minMargin,
    medianMargin,
    peelMinMargin: Number(peel && peel.minMargin),
    proxy: true,
    layers,
    // Screening never declares the target met; only a Monte Carlo score can.
    targetMet: false,
  };
}

function layerProfile(mc, summary = null) {
  const cbz = summary && Array.isArray(summary.layers) ? summary.layers : (Array.isArray(mc && mc.confidenceByZ) ? mc.confidenceByZ : []);
  if (!cbz.length) return { meanLayerSurvival: 0, lowLayerSurvival: 0, lowLayerMargin: 0, worstLayerMargin: 0 };
  const surv = cbz.map((e) => Number(e.successProb) || 0).sort((a, b) => a - b);
  const mar = cbz.map((e) => Number(e.meanMargin) || 0).sort((a, b) => a - b);
  const k = Math.max(1, Math.ceil(cbz.length * 0.25));
  const mean = (arr) => arr.reduce((acc, v) => acc + v, 0) / Math.max(1, arr.length);
  let worst = null;
  for (const e of cbz) {
    if (!worst || e.successProb < worst.successProb || (e.successProb === worst.successProb && e.meanMargin < worst.meanMargin)) worst = e;
  }
  return {
    meanLayerSurvival: mean(surv),
    lowLayerSurvival: mean(surv.slice(0, k)),
    lowLayerMargin: mean(mar.slice(0, k)),
    worstLayerMargin: worst ? Number(worst.meanMargin) || 0 : 0,
  };
}

function contactSpreadMinor(contacts) {
  const pts = [];
  for (const c of contacts || []) {
    const x = Number(c.longMm), y = Number(c.shortMm);
    if (Number.isFinite(x) && Number.isFinite(y)) pts.push([x, y]);
  }
  if (pts.length < 2) return 0;
  let mx = 0, my = 0;
  for (const p of pts) { mx += p[0]; my += p[1]; }
  mx /= pts.length; my /= pts.length;
  let xx = 0, yy = 0, xy = 0;
  for (const p of pts) { const dx = p[0] - mx, dy = p[1] - my; xx += dx * dx; yy += dy * dy; xy += dx * dy; }
  xx /= pts.length; yy /= pts.length; xy /= pts.length;
  const tr = xx + yy;
  const disc = Math.sqrt(Math.max(0, (xx - yy) * (xx - yy) + 4 * xy * xy));
  return Math.sqrt(12 * Math.max(0, 0.5 * (tr - disc)));
}

function projectedMinorSpan(pos) {
  const n = Math.floor(pos.length / 3);
  if (n < 2) return 0;
  let mx = 0, my = 0;
  for (let i = 0; i < pos.length; i += 3) { mx += pos[i]; my += pos[i + 1]; }
  mx /= n; my /= n;
  let xx = 0, yy = 0, xy = 0;
  for (let i = 0; i < pos.length; i += 3) { const dx = pos[i] - mx, dy = pos[i + 1] - my; xx += dx * dx; yy += dy * dy; xy += dx * dy; }
  xx /= n; yy /= n; xy /= n;
  const ang = 0.5 * Math.atan2(2 * xy, xx - yy);
  const ux = Math.cos(ang), uy = Math.sin(ang);
  let u0 = Infinity, u1 = -Infinity, v0 = Infinity, v1 = -Infinity;
  for (let i = 0; i < pos.length; i += 3) {
    const u = pos[i] * ux + pos[i + 1] * uy;
    const v = -pos[i] * uy + pos[i + 1] * ux;
    if (u < u0) u0 = u; if (u > u1) u1 = u;
    if (v < v0) v0 = v; if (v > v1) v1 = v;
  }
  return Math.min(u1 - u0, v1 - v0);
}

function basinQuality(c) {
  const p = c.profile || {};
  const spread = Number(c.contactMinorMm) || 0;
  const span = Number(c.projectedMinorMm) || 0;
  const spreadScore = Math.max(0, Math.min(1, spread / 25));
  const spanScore = Math.max(0, Math.min(1, span / 20));
  const marginScore = Math.max(0, Math.min(1.5, Number(p.lowLayerMargin) || 0)) / 1.5;
  return (
    0.40 * (Number(p.meanLayerSurvival) || 0) +
    0.30 * (Number(p.lowLayerSurvival) || 0) +
    0.15 * marginScore +
    0.10 * spreadScore +
    0.05 * spanScore
  );
}

function proxyRankProb(s) {
  if (!s) return 0;
  if (s.proxy && Number.isFinite(Number(s.geoMeanProb))) return Number(s.geoMeanProb);
  return Number(s.overallProb) || 0;
}

function nearZero(c) {
  return !c || proxyRankProb(c.summary) < 0.02;
}

function isBetterCandidate(a, b) {
  if (!b) return true;
  if (!a) return false;
  // A flat start (flat face or horizontal edge line) may only beat a corner-first start when its
  // weakest-band confidence is clearly higher (by more than 5 percentage points).
  {
    const aFlat = Boolean(a.edgeStart || a.faceStart), bFlat = Boolean(b.edgeStart || b.faceStart);
    // While every candidate sits at about 0% weakest-band confidence, keep the plain ordering so
    // reinforcement explores basins in the same order as before; the flat-start rule is applied
    // to the final choice below.
    const anyConfidence = Math.max(a.summary.minZProb, b.summary.minZProb) > 0.02;
    if (aFlat !== bFlat && anyConfidence) {
      const flat = aFlat ? a : b, corner = aFlat ? b : a;
      const flatClearlyBetter = flat.summary.minZProb > corner.summary.minZProb + 0.05;
      if (aFlat && !flatClearlyBetter) return false;
      if (!aFlat && flatClearlyBetter) return false;
      if (!aFlat && !flatClearlyBetter) return true;
      // a is flat and clearly better: fall through to the usual comparison
    }
  }
  const bothProxy = Boolean(a.summary.proxy && b.summary.proxy);
  if (bothProxy) {
    // Primary: maximize weakest-layer survival with a fixed tight tolerance so fine local pose
    // gradients survive even when one layer sits near 0%.
    if (Math.abs(a.summary.minZProb - b.summary.minZProb) > 0.008) {
      return a.summary.minZProb > b.summary.minZProb;
    }
    // Secondary: full-height geometric-mean survival (unclamped by a single weak layer).
    const gA = proxyRankProb(a.summary);
    const gB = proxyRankProb(b.summary);
    if (Math.abs(gA - gB) > 0.008) {
      return gA > gB;
    }
    // Near-zero fallback: when both poses score ~0%, rank by underlying risk terms
    // (fewest islands, best clearance gate, best worst-layer peel margin, median margin, least resin).
    if (Math.max(a.summary.minZProb, b.summary.minZProb) < 0.01 && Math.max(gA, gB) < 0.01) {
      if (Number.isFinite(a.islands) && Number.isFinite(b.islands) && a.islands !== b.islands) {
        return a.islands < b.islands;
      }
      const ga0 = gateRank(a.gateVerdict), gb0 = gateRank(b.gateVerdict);
      if (ga0 !== gb0) return ga0 > gb0;
    }
    // Tertiary: when both poses are already saturated (>= 95% survival, 0 islands, PASS gate,
    // strong peel margin >= 1.5), prefer a grounded blade-only / fewer-tip solution for easy removal.
    const minMA = Number(a.summary.minMargin ?? a.summary.peelMinMargin ?? 0);
    const minMB = Number(b.summary.minMargin ?? b.summary.peelMinMargin ?? 0);
    const bothSaturated =
      a.summary.minZProb >= 0.95 && b.summary.minZProb >= 0.95 &&
      minMA >= 1.0 && minMB >= 1.0 &&
      (a.islands || 0) === 0 && (b.islands || 0) === 0 &&
      gateRank(a.gateVerdict) === gateRank(b.gateVerdict) && gateRank(a.gateVerdict) >= 2;
    if (bothSaturated) {
      const tipsA = Number(a.sup?.stats?.tipCount ?? Infinity);
      const tipsB = Number(b.sup?.stats?.tipCount ?? Infinity);
      const cwA = Boolean((a.sup?.blades || []).some((bl) => bl && bl.cornerWrapped && bl.undersideButtress));
      const cwB = Boolean((b.sup?.blades || []).some((bl) => bl && bl.cornerWrapped && bl.undersideButtress));
      if (cwA !== cwB && Math.min(tipsA, tipsB) <= 4) return cwA;
      if (Number.isFinite(tipsA) && Number.isFinite(tipsB) && tipsA !== tipsB && Math.min(tipsA, tipsB) <= 6) {
        return tipsA < tipsB;
      }
    }
    if (Math.abs(minMA - minMB) > 0.03) return minMA > minMB;
    const medA = Number(a.summary.medianMargin ?? 0);
    const medB = Number(b.summary.medianMargin ?? 0);
    if (Math.abs(medA - medB) > 0.03) return medA > medB;
  } else {
    // 0% overall print survival must never outrank a candidate that actually completes prints
    if ((a.summary.overallProb > 0) !== (b.summary.overallProb > 0)) {
      return a.summary.overallProb > b.summary.overallProb;
    }
    // Primary: maximize minZBandConfidence (eliminate weak Z bands), ignoring tiny 1-trial screen noise
    const minZTol = Math.max(a.summary.overallProb, b.summary.overallProb) < 0.05 ? 0.03 : 0.008;
    if (Math.abs(a.summary.minZProb - b.summary.minZProb) > minZTol) {
      return a.summary.minZProb > b.summary.minZProb;
    }
    // Secondary: maximize overall successProbability
    if (Math.abs(a.summary.overallProb - b.summary.overallProb) > 0.008) {
      return a.summary.overallProb > b.summary.overallProb;
    }
    // Near-zero fallback: when every candidate scores ~0% in real MC, rank by underlying risk terms
    // (fewest islands, best clearance gate, full-height survival, worst-layer peel margin, median margin, least resin).
    if (Math.max(a.summary.overallProb, b.summary.overallProb) < 0.01 && Math.max(a.summary.minZProb, b.summary.minZProb) < 0.02) {
      if (Number.isFinite(a.islands) && Number.isFinite(b.islands) && a.islands !== b.islands) {
        return a.islands < b.islands;
      }
      const ga0 = gateRank(a.gateVerdict), gb0 = gateRank(b.gateVerdict);
      if (ga0 !== gb0) return ga0 > gb0;
      const gA0 = Number(a.summary.geoMeanProb ?? 0), gB0 = Number(b.summary.geoMeanProb ?? 0);
      if (Math.abs(gA0 - gB0) > 0.01) return gA0 > gB0;
      const minMA0 = Number(a.summary.minMargin ?? a.mc?.nominalMinMargin ?? 0);
      const minMB0 = Number(b.summary.minMargin ?? b.mc?.nominalMinMargin ?? 0);
      if (Math.abs(minMA0 - minMB0) > 0.03) return minMA0 > minMB0;
      const p50A = Number(a.mc?.marginDistribution?.p50 ?? 0);
      const p50B = Number(b.mc?.marginDistribution?.p50 ?? 0);
      if (Math.abs(p50A - p50B) > 0.03) return p50A > p50B;
      const av0 = Number.isFinite(a.volumeMm3) && a.volumeMm3 > 0 ? a.volumeMm3 : 1e9;
      const bv0 = Number.isFinite(b.volumeMm3) && b.volumeMm3 > 0 ? b.volumeMm3 : 1e9;
      return av0 < bv0;
    }
    // Tertiary: when both poses are already saturated (>= 95% survival, 0 islands, PASS gate,
    // strong peel margin >= 1.5), prefer a grounded blade-only / fewer-tip solution for easy removal.
    const minMA = Number(a.summary.minMargin ?? a.mc?.nominalMinMargin ?? 0);
    const minMB = Number(b.summary.minMargin ?? b.mc?.nominalMinMargin ?? 0);
    const bothSaturatedMC =
      a.summary.minZProb >= 0.95 && b.summary.minZProb >= 0.95 &&
      a.summary.overallProb >= 0.95 && b.summary.overallProb >= 0.95 &&
      minMA >= 1.0 && minMB >= 1.0 &&
      (a.islands || 0) === 0 && (b.islands || 0) === 0 &&
      gateRank(a.gateVerdict) === gateRank(b.gateVerdict) && gateRank(a.gateVerdict) >= 2;
    if (bothSaturatedMC) {
      const tipsA = Number(a.sup?.stats?.tipCount ?? Infinity);
      const tipsB = Number(b.sup?.stats?.tipCount ?? Infinity);
      const cwA = Boolean((a.sup?.blades || []).some((bl) => bl && bl.cornerWrapped && bl.undersideButtress));
      const cwB = Boolean((b.sup?.blades || []).some((bl) => bl && bl.cornerWrapped && bl.undersideButtress));
      if (cwA !== cwB && Math.min(tipsA, tipsB) <= 4) return cwA;
      if (Number.isFinite(tipsA) && Number.isFinite(tipsB) && tipsA !== tipsB && Math.min(tipsA, tipsB) <= 6) {
        return tipsA < tipsB;
      }
    }
    // Higher median margin
    const mA = Number(a.mc?.marginDistribution?.p50 ?? 0);
    const mB = Number(b.mc?.marginDistribution?.p50 ?? 0);
    if (Math.abs(mA - mB) > 0.03) return mA > mB;
  }
  // Corner-first preference: when confidence is essentially tied, prefer the pose that does not
  // start on a dead-horizontal flat edge line or a flat face.
  if (Boolean(a.edgeStart) !== Boolean(b.edgeStart)) return !a.edgeStart;
  if (Boolean(a.faceStart) !== Boolean(b.faceStart)) return !a.faceStart;
  // Tie-breaker: lower support volume
  const av = Number.isFinite(a.volumeMm3) && a.volumeMm3 > 0 ? a.volumeMm3 : 1e9;
  const bv = Number.isFinite(b.volumeMm3) && b.volumeMm3 > 0 ? b.volumeMm3 : 1e9;
  return av < bv;
}

/**
 * Apply failure-mode-targeted structural reinforcement to Topo-Opt parameters.
 */
function reinforceTopoOptions(prevOpts, dominantMode, level = 1) {
  const next = { ...prevOpts };
  let action = "Reinforced supports";

  if (dominantMode === "rim_peel_snap" || dominantMode === "tip_tear" || dominantMode === "unsupported_island") {
    next.targetMargin = Math.min(5.5, Number((next.targetMargin ?? 3.0) + 0.85));
    next.tipDiameterMm = Math.min(0.72, Number(((next.tipDiameterMm ?? 0.45) + 0.08).toFixed(3)));
    next.criticalTipDiameterMm = Math.min(0.75, Number(((next.criticalTipDiameterMm ?? 0.48) + 0.08).toFixed(3)));
    next.tipSpacingMm = Math.max(3.8, Number(((next.tipSpacingMm ?? 5.8) * 0.86).toFixed(2)));
    next.maxTips = Math.min(340, Math.round((next.maxTips ?? 220) + 40));
    next.candidatePathsPerTip = Math.min(6, (next.candidatePathsPerTip ?? 4) + 1);
    next.initTrunkDiameterMm = Math.min(2.9, Number(((next.initTrunkDiameterMm ?? 2.35) + 0.15).toFixed(2)));
    next.overhangAngleDeg = Math.min(56, Number((next.overhangAngleDeg ?? 45) + 4));
    action = "Reinforced tips & redundant trunks for " + failureModeLabel(dominantMode) + " (tip " + next.tipDiameterMm.toFixed(2) + " mm, spacing " + next.tipSpacingMm.toFixed(1) + " mm)";
  } else if (dominantMode === "neck_bending" || dominantMode === "neck_buckle" || dominantMode === "hinge_rocking" || dominantMode === "hinge_rock" || dominantMode === "tip_deflection") {
    next.targetMargin = Math.min(5.5, Number((next.targetMargin ?? 3.0) + 0.75));
    next.neckDiameterMm = Math.min(1.55, Number(((next.neckDiameterMm ?? 0.90) + 0.18).toFixed(2)));
    next.minTrunkDiameterMm = Math.min(2.40, Number(((next.minTrunkDiameterMm ?? 1.55) + 0.25).toFixed(2)));
    next.initTrunkDiameterMm = Math.min(3.00, Number(((next.initTrunkDiameterMm ?? 2.35) + 0.28).toFixed(2)));
    next.maxTrunkDiameterMm = Math.min(3.40, Number(((next.maxTrunkDiameterMm ?? 2.80) + 0.30).toFixed(2)));
    next.braceDiameterMm = Math.min(1.45, Number(((next.braceDiameterMm ?? 0.95) + 0.16).toFixed(2)));
    next.slendernessBraceLimit = Math.max(5.5, Number(((next.slendernessBraceLimit ?? 8.5) * 0.85).toFixed(2)));
    next.tipSpacingMm = Math.max(3.6, Number(((next.tipSpacingMm ?? 5.8) * 0.84).toFixed(2)));
    next.enableDashedBlades = true;
    next.bladeMaxHeightMm = Math.min(22.0, Number(((next.bladeMaxHeightMm ?? 14.0) + 3.0).toFixed(1)));
    next.overhangAngleDeg = Math.min(56, Number((next.overhangAngleDeg ?? 45) + 4));
    action = "Stiffened trunks & X-bracing for " + failureModeLabel(dominantMode) + " (neck " + next.neckDiameterMm.toFixed(2) + " mm, trunk " + next.initTrunkDiameterMm.toFixed(2) + " mm)";
  } else if (dominantMode === "base_adhesion") {
    next.enableDashedBlades = true;
    next.bladeThicknessMm = Math.min(0.95, Number(((next.bladeThicknessMm ?? 0.55) + 0.14).toFixed(2)));
    next.bladeMaxHeightMm = Math.min(24.0, Number(((next.bladeMaxHeightMm ?? 14.0) + 4.0).toFixed(1)));
    next.raftThicknessMm = Math.min(2.2, Number(((next.raftThicknessMm ?? 1.4) + 0.30).toFixed(2)));
    next.raftMarginMm = Math.min(5.5, Number(((next.raftMarginMm ?? 3.0) + 0.9).toFixed(1)));
    next.tipDiameterMm = Math.min(0.68, Number(((next.tipDiameterMm ?? 0.45) + 0.06).toFixed(3)));
    action = "Strengthened raft & base blades for Base adhesion (raft " + next.raftThicknessMm.toFixed(1) + " mm, blade " + next.bladeThicknessMm.toFixed(2) + " mm)";
  } else {
    next.targetMargin = Math.min(5.5, Number((next.targetMargin ?? 3.0) + 0.6 * level));
    next.tipDiameterMm = Math.min(0.68, Number(((next.tipDiameterMm ?? 0.45) + 0.06).toFixed(3)));
    next.initTrunkDiameterMm = Math.min(2.95, Number(((next.initTrunkDiameterMm ?? 2.35) + 0.18).toFixed(2)));
    action = "Global support reinforcement (target capability ratio " + next.targetMargin.toFixed(1) + "x)";
  }

  return { topoOpts: next, action };
}

/**
 * Apply failure-mode-targeted structural reinforcement to organized pillar-bay generator options.
 */
function reinforceOrganizedOptions(prevOpts, dominantMode, level = 1) {
  const next = { ...prevOpts };
  let action = "Reinforced organized bay supports";

  if (dominantMode === "rim_peel_snap" || dominantMode === "tip_tear" || dominantMode === "unsupported_island") {
    next.tipDiameterMm = Math.min(0.68, Number(((next.tipDiameterMm ?? 0.45) + 0.08).toFixed(3)));
    next.lightTipDiameterMm = Math.min(0.56, Number(((next.lightTipDiameterMm ?? 0.30) + 0.08).toFixed(3)));
    next.mediumTipDiameterMm = Math.min(0.68, Number(((next.mediumTipDiameterMm ?? 0.45) + 0.08).toFixed(3)));
    next.heavyTipDiameterMm = Math.min(0.75, Number(((next.heavyTipDiameterMm ?? 0.58) + 0.08).toFixed(3)));
    next.criticalTipDiameterMm = Math.min(0.75, Number(((next.criticalTipDiameterMm ?? 0.48) + 0.08).toFixed(3)));
    next.tipSpacingMm = Math.max(3.8, Number(((next.tipSpacingMm ?? 5.5) * 0.88).toFixed(2)));
    next.autoGradePillarDiameters = false;
    next.trunkDiameterMm = Math.min(2.40, Number(((next.trunkDiameterMm ?? 1.40) + 0.20).toFixed(2)));
    next.neckDiameterMm = Math.min(1.30, Number(((next.neckDiameterMm ?? 0.78) + 0.14).toFixed(2)));
    action = "Reinforced graded bay tips & pillars for " + failureModeLabel(dominantMode) + " (tip " + next.tipDiameterMm.toFixed(2) + " mm, spacing " + next.tipSpacingMm.toFixed(1) + " mm)";
  } else if (dominantMode === "neck_bending" || dominantMode === "neck_buckle" || dominantMode === "tip_deflection") {
    next.autoGradePillarDiameters = false;
    next.neckDiameterMm = Math.min(1.35, Number(((next.neckDiameterMm ?? 0.78) + 0.16).toFixed(2)));
    next.trunkDiameterMm = Math.min(2.40, Number(((next.trunkDiameterMm ?? 1.40) + 0.22).toFixed(2)));
    next.braceDiameterMm = Math.min(1.20, Number(((next.braceDiameterMm ?? 0.70) + 0.15).toFixed(2)));
    next.braceSpacingZMm = Math.max(5.5, Number(((next.braceSpacingZMm ?? 12.0) - 2.5).toFixed(2)));
    next.tipDiameterMm = Math.min(0.68, Number(((next.tipDiameterMm ?? 0.45) + 0.07).toFixed(3)));
    next.lightTipDiameterMm = Math.min(0.56, Number(((next.lightTipDiameterMm ?? 0.30) + 0.08).toFixed(3)));
    next.mediumTipDiameterMm = Math.min(0.68, Number(((next.mediumTipDiameterMm ?? 0.45) + 0.07).toFixed(3)));
    next.heavyTipDiameterMm = Math.min(0.75, Number(((next.heavyTipDiameterMm ?? 0.58) + 0.07).toFixed(3)));
    next.tipSpacingMm = Math.max(3.8, Number(((next.tipSpacingMm ?? 5.5) * 0.88).toFixed(2)));
    next.enableDashedBlades = true;
    next.bladeMaxHeightMm = Math.min(22.0, Number(((next.bladeMaxHeightMm ?? 14.0) + 3.0).toFixed(1)));
    next.bladeContactWidthMm = Math.min(0.44, Number(((next.bladeContactWidthMm ?? 0.22) + 0.08).toFixed(3)));
    next.bladeNeckWidthMm = Math.min(0.38, Number(((next.bladeNeckWidthMm ?? 0.16) + 0.08).toFixed(3)));
    next.bladeThicknessMm = Math.min(0.85, Number(((next.bladeThicknessMm ?? 0.55) + 0.10).toFixed(2)));
    action = "Stiffened vertical pillars, necks, blades & X-bracing for " + failureModeLabel(dominantMode) + " (neck " + next.neckDiameterMm.toFixed(2) + " mm, braceZ " + next.braceSpacingZMm.toFixed(1) + " mm, blade " + next.bladeContactWidthMm.toFixed(2) + " mm)";
  } else if (dominantMode === "hinge_rocking" || dominantMode === "hinge_rock") {
    next.autoGradePillarDiameters = false;
    next.neckDiameterMm = Math.min(1.35, Number(((next.neckDiameterMm ?? 0.78) + 0.16).toFixed(2)));
    next.trunkDiameterMm = Math.min(2.40, Number(((next.trunkDiameterMm ?? 1.40) + 0.22).toFixed(2)));
    next.braceDiameterMm = Math.min(1.20, Number(((next.braceDiameterMm ?? 0.70) + 0.15).toFixed(2)));
    next.tipDiameterMm = Math.min(0.68, Number(((next.tipDiameterMm ?? 0.45) + 0.07).toFixed(3)));
    next.tipSpacingMm = Math.max(3.8, Number(((next.tipSpacingMm ?? 5.5) * 0.88).toFixed(2)));
    next.enableDashedBlades = true;
    next.bladeMaxHeightMm = Math.min(22.0, Number(((next.bladeMaxHeightMm ?? 14.0) + 3.0).toFixed(1)));
    action = "Stiffened vertical pillars, necks & X-bracing for " + failureModeLabel(dominantMode) + " (neck " + next.neckDiameterMm.toFixed(2) + " mm, trunk " + next.trunkDiameterMm.toFixed(2) + " mm)";
  } else if (dominantMode === "base_adhesion") {
    next.enableDashedBlades = true;
    next.bladeThicknessMm = Math.min(0.95, Number(((next.bladeThicknessMm ?? 0.55) + 0.14).toFixed(2)));
    next.bladeMaxHeightMm = Math.min(24.0, Number(((next.bladeMaxHeightMm ?? 14.0) + 4.0).toFixed(1)));
    next.raftThicknessMm = Math.min(2.0, Number(((next.raftThicknessMm ?? 0.8) + 0.30).toFixed(2)));
    next.raftMarginMm = Math.min(5.5, Number(((next.raftMarginMm ?? 3.0) + 0.8).toFixed(1)));
    next.tipDiameterMm = Math.min(0.68, Number(((next.tipDiameterMm ?? 0.45) + 0.06).toFixed(3)));
    action = "Strengthened raft & base blades for Base adhesion (raft " + next.raftThicknessMm.toFixed(1) + " mm, blade " + next.bladeThicknessMm.toFixed(2) + " mm)";
  } else {
    next.tipDiameterMm = Math.min(0.68, Number(((next.tipDiameterMm ?? 0.45) + 0.06 * level).toFixed(3)));
    next.autoGradePillarDiameters = false;
    next.trunkDiameterMm = Math.min(2.40, Number(((next.trunkDiameterMm ?? 1.40) + 0.18).toFixed(2)));
    action = "Global organized bay reinforcement (trunk " + next.trunkDiameterMm.toFixed(2) + " mm)";
  }

  return { topoOpts: next, action };
}

function diagnoseBottleneck(best, targetConfidence, cal) {
  if (!best || best.summary.targetMet) return null;
  const targetPct = Math.round(targetConfidence * 100);
  const achievedPct = best.summary.overallPct;
  const minZPct = best.summary.minZPct;
  const mode = best.summary.worstMode;
  const zBand = best.summary.worstZBand;
  const topDriver = best.mc?.sensitivityDrivers?.[0];

  const parts = [];
  parts.push("Best achievable print confidence is " + achievedPct.toFixed(1) + "% (worst Z band " + zBand + " at " + minZPct.toFixed(1) + "%, target " + targetPct + "%).");

  if (mode === "rim_peel_snap") {
    if (cal.T_short < 0.46 || cal.alpha > 1.0) {
      parts.push("Aged vat film tension (T_short " + cal.T_short.toFixed(2) + " N/mm, alpha " + cal.alpha.toFixed(2) + ") drives rim peel snap at " + zBand + "; retensioning or replacing the film or reducing peel adhesion is needed to reach " + targetPct + "%.");
    } else {
      parts.push("Top-layer rim peel snap at " + zBand + " is limited by part wall thickness and green resin strength" + (topDriver ? " (top driver: " + topDriver.label + ")" : "") + ".");
    }
  } else if (mode === "base_adhesion") {
    parts.push("Early-layer base adhesion at " + zBand + " is limited by build-plate leveling scatter; tightening plate leveling or increasing bottom exposure improves capability ratio.");
  } else {
    parts.push("Dominant limit is " + failureModeLabel(mode) + " at " + zBand + (topDriver ? " (top driver: " + topDriver.label + ")" : "") + ".");
  }

  return parts.join(" ");
}

// ---------------------------------------------------------------- main optimizer
/**
 * Closed-loop multi-basin optimizer targeting >= targetConfidence across all Z bands.
 *
 * @param {object} input
 * @param {Float32Array} input.basePositions    Part triangles in base/loaded frame (when allowOrientationChange=true)
 * @param {Float32Array} [input.worldPositions] Part triangles in current world frame (used when allowOrientationChange=false)
 * @param {Uint8Array|null} [input.faceTags]
 * @param {object} [input.calibration]
 * @param {object} [input.vat]
 * @param {object} [input.plateBounds]          { minX, maxX, minY, maxY } usable LCD bounds
 * @param {number} [input.targetConfidence=0.90]
 * @param {number} [input.maxIterations=5]
 * @param {boolean} [input.allowOrientationChange=true]
 * @param {string} [input.preset="typical"]
 * @param {number} [input.screenTrials=48]
 * @param {number} [input.finalTrials=160]
 * @param {number} [input.seed=20261221]
 * @param {Function} [input.onProgress]
 */
async function optimizeSingleDensity(input = {}) {
  const t0 = now();
  const cal = mergeCalibration(undefined, input.calibration || {});
  const simParams = toPeelSimParams(cal);
  const vat = input.vat ? { ...simParams.vat, ...input.vat } : simParams.vat;
  const plateBounds = input.plateBounds || { minX: 0, maxX: cal.lcdLongMm || 218.88, minY: 0, maxY: cal.lcdShortMm || 122.88 };
  const targetConfidence = Math.max(0.5, Math.min(0.99, Number(input.targetConfidence ?? 0.90)));
  const maxIterations = Math.max(2, Math.min(20, Math.round(Number(input.maxIterations ?? 5))));
  const allowOrientationChange = input.allowOrientationChange !== false;
  const preset = input.preset || "typical";
  const lowMem = input.lowMemory !== undefined ? Boolean(input.lowMemory) : isLowMemoryDevice();
  const screenTrials = Math.max(24, Math.min(80, Math.round(Number(input.screenTrials ?? (lowMem ? 32 : 48)))));
  const finalTrials = Math.max(80, Math.min(300, Math.round(Number(input.finalTrials ?? (lowMem ? 96 : 160)))));
  const seed = Number(input.seed ?? 20261221);
  const onProgress = typeof input.onProgress === "function" ? input.onProgress : null;

  const basePositions = input.basePositions instanceof Float32Array
    ? input.basePositions
    : Float32Array.from(input.basePositions || input.worldPositions || []);
  const currentWorldPositions = input.worldPositions instanceof Float32Array
    ? input.worldPositions
    : (input.worldPositions ? Float32Array.from(input.worldPositions) : basePositions);
  if (basePositions.length < 9) throw new Error("optimizeToTargetConfidence requires a non-empty part mesh.");

  const faceTags = input.faceTags || null;
  const origBounds = boundsOf(basePositions);
  const report = (pct, detail, extra) => { if (onProgress) onProgress(extra ? { pct, detail, ...extra } : { pct, detail }); };

  const supportEngine = input.supportEngine === "topo" ? "topo" : "organized";
  // UI support density (Light / Balanced / Heavy) arrives as tipSpacingMm. Balanced leaves it blank.
  const requestedTipSpacing = Number(input.tipSpacingMm ?? (input.supportOptions && input.supportOptions.tipSpacingMm));
  const densityOpts = Number.isFinite(requestedTipSpacing) && requestedTipSpacing > 0 ? { tipSpacingMm: requestedTipSpacing } : {};
  const pbCopy = { minX: plateBounds.minX, maxX: plateBounds.maxX, minY: plateBounds.minY, maxY: plateBounds.maxY };
  const baseTopoOpts = supportEngine === "organized"
    ? {
        ...DEFAULT_SUPPORT_OPTIONS,
        autoGradePillarDiameters: true,
        plateBounds: pbCopy,
        calibration: cal,
        ...densityOpts,
        overhangAngleDeg: Number(input.overhangAngleDeg ?? 45),
        cylinderSides: 8,
        enableSplitRafts: true,
        enableCrossBracing: true,
        enableWindowTies: true,
        enableOrganizedBays: true,
        bladeMode: input.bladeMode ?? DEFAULT_SUPPORT_OPTIONS.bladeMode ?? "auto",
        partType: input.partType ?? DEFAULT_SUPPORT_OPTIONS.partType ?? "rigid",
        enableDashedBlades: input.enableDashedBlades ?? DEFAULT_SUPPORT_OPTIONS.enableDashedBlades,
        enableDimples: input.enableDimples ?? DEFAULT_SUPPORT_OPTIONS.enableDimples,
      }
    : {
        ...DEFAULT_TOPO_OPTIONS,
        plateBounds: pbCopy,
        calibration: cal,
        ...densityOpts,
        overhangAngleDeg: Number(input.overhangAngleDeg ?? 45),
        cylinderSides: 6,
        maxIterations: 4,
        bladeMode: input.bladeMode ?? DEFAULT_TOPO_OPTIONS.bladeMode ?? "auto",
        partType: input.partType ?? DEFAULT_TOPO_OPTIONS.partType ?? "rigid",
        enableDashedBlades: input.enableDashedBlades ?? DEFAULT_TOPO_OPTIONS.enableDashedBlades,
        enableDimples: input.enableDimples ?? DEFAULT_TOPO_OPTIONS.enableDimples,
      };

  const sharedPoseCache = input.__sharedPoseCache || { meta: new Map(), grids: new Map() };
  const maxGrids = lowMem ? 1 : 6;
  const maxMeta = 32;
  const poseCacheKey = (pose, topoOpts) => {
    const r = pose ? pose.rotationDeg : { rx: 0, ry: 0, rz: 0 };
    const o = pose ? pose.offsetMm : { x: 0, y: 0, z: 0 };
    const kp = pose ? (r.rx + "," + r.ry + "," + r.rz + "|" + o.x + "," + o.y + "," + o.z) : "current";
    const bk = (topoOpts.bladeMode ?? "auto") + "," + (topoOpts.partType ?? "rigid") + "," + (topoOpts.supportStyle ?? "") + "," + (topoOpts.bladeEdgeCreaseDeg ?? 25) + "," + (topoOpts.bladeMaxEdgeSlopeDeg ?? 62) + "," + (topoOpts.bladeMinRunLengthMm ?? 4) + "," + (topoOpts.bladeMaxRunLengthMm ?? 48) + "," + (topoOpts.bladeStraightRunMaxLengthMm ?? 140) + "," + (topoOpts.bladeMaxGeometricRuns ?? 40) + "," + (topoOpts.bladeEdgeBandMm ?? 3.5) + "," + (topoOpts.bladeMaxHeightMm ?? "") + "," + (topoOpts.overhangAngleDeg ?? 45) + "," + (topoOpts.noTouchClearanceMm ?? 1.2) + "," + (topoOpts.enableDashedBlades ?? true) + "," + (topoOpts.bladeSelfSupportFilter ?? true) + "," + (topoOpts.bladeSelfSupportEdgeSlopeDeg ?? 56) + "," + (topoOpts.bladeSelfSupportFaceNz ?? 0.707);
    return { kp, bk };
  };
  const getPoseCacheEntry = (pose, topoOpts) => {
    const { kp, bk } = poseCacheKey(pose, topoOpts);
    let meta = sharedPoseCache.meta.get(kp);
    if (!meta || meta.bladeKey !== bk) {
      if (sharedPoseCache.meta.size >= maxMeta) {
        const oldest = sharedPoseCache.meta.keys().next().value;
        sharedPoseCache.meta.delete(oldest);
      }
      meta = { bladeKey: bk, bladeRuns: null, localMinima: { key: null, data: null }, sliceRes: { key: null, data: null } };
      sharedPoseCache.meta.set(kp, meta);
    }
    let gridEntry = sharedPoseCache.grids.get(kp);
    if (!gridEntry) {
      if (sharedPoseCache.grids.size >= maxGrids) {
        const oldest = sharedPoseCache.grids.keys().next().value;
        sharedPoseCache.grids.delete(oldest);
      }
      gridEntry = { posedPositions: null, grid: null };
      sharedPoseCache.grids.set(kp, gridEntry);
    }
    return { meta, gridEntry };
  };

  const peelEvalCache = new Map();
  const evaluatePoseWithSupports = (pose, topoOpts, trials, trialSeed, fullQuality = false, scoreMode = "mc") => {
    const peelCacheKey = (!fullQuality && scoreMode === "peel")
      ? (poseCacheKey(pose, topoOpts || {}).kp + "|" + JSON.stringify(topoOpts || {}))
      : null;
    if (peelCacheKey && peelEvalCache.has(peelCacheKey)) {
      const hit = { ...peelEvalCache.get(peelCacheKey) };
      evaluatedCandidates.push(hit);
      return hit;
    }
    const { meta, gridEntry } = getPoseCacheEntry(pose, topoOpts);
    let posedPositions = gridEntry.posedPositions;
    if (!posedPositions) {
      posedPositions = pose
        ? transformPartPositions(basePositions, {
            rotationDeg: pose.rotationDeg,
            offsetMm: pose.offsetMm,
            absoluteZ: true,
          })
        : currentWorldPositions;
      gridEntry.posedPositions = posedPositions;
    }

    // Same support generation for screening and final verification, so the same candidate
    // gets the same geometry and the same score in every stage.
    let sup;
    if (supportEngine === "organized") {
      // Residual-island closure only on full-quality (final) builds; screening and local
      // search stay on the fast path.
      const poseCache = {
        bladeKey: meta.bladeKey,
        grid: gridEntry.grid,
        bladeRuns: meta.bladeRuns,
        localMinima: meta.localMinima,
        sliceRes: meta.sliceRes,
      };
      let poseCreaseEdges = gridEntry.poseCreaseEdges;
      if (poseCreaseEdges === undefined && Array.isArray(input._origCreaseEdges) && input._origCreaseEdges.length) {
        poseCreaseEdges = pose
          ? transformSharpCreaseEdges(input._origCreaseEdges, basePositions, posedPositions, pose.rotationDeg)
          : input._origCreaseEdges;
        gridEntry.poseCreaseEdges = poseCreaseEdges;
      }
      const runOrg = {
        ...topoOpts,
        bladeNearHorizontalOverrun: topoOpts.bladeNearHorizontalOverrun,
        cylinderSides: 10,
        closeResidualIslands: Boolean(fullQuality),
        _poseCache: poseCache,
        ...(poseCreaseEdges ? { _poseCreaseEdges: poseCreaseEdges } : {}),
      };
      sup = generateSupports({ positions: posedPositions, tags: faceTags }, runOrg);
      gridEntry.grid = poseCache.grid;
      if (poseCache.bladeRuns && !meta.bladeRuns) meta.bladeRuns = poseCache.bladeRuns;
      if (poseCache.sliceRes && poseCache.sliceRes.data && (!meta.sliceRes || !meta.sliceRes.data)) meta.sliceRes = poseCache.sliceRes;
      sup.gate = runClearanceGate({ positions: posedPositions, tags: faceTags }, sup, { plateBounds: pbCopy, _grid: gridEntry.grid });
    } else {
      const runTopo = {
        ...topoOpts,
        cylinderSides: 10,
        maxIterations: 6,
      };
      sup = optimizeSupports({ positions: posedPositions, faceTags }, runTopo);
    }
    let mc;
    let summary;
    if (scoreMode === "peel") {
      // Screening score: deterministic full-height peel check on the same 3.5 mm grid and
      // layer set as the Monte Carlo evaluator, with no trial loop. The Monte Carlo
      // confidence is computed later only for the finalists.
      const peel = runPeelJob({
        part: posedPositions,
        supports: sup.positions,
        contacts: sup.peelContacts,
        vat: vat || {},
        resin: {},
        options: { includeFields: false },
      });
      summary = summarizePeel(peel, targetConfidence);
      mc = { marginDistribution: { p50: summary.medianMargin }, sensitivityDrivers: [], peelTimeline: peel.timeline };
    } else {
      mc = runMonteCarloSim({
        partPositions: posedPositions,
        supportPositions: sup.positions,
        contacts: sup.peelContacts,
        printability: sup.printability,
        supportGate: sup.gate,
        calibration: cal,
        vat,
        trialCount: trials,
        preset,
        seed: trialSeed,
        ...CONFIDENCE_EVAL,
        workerCount: 1,
      });
      summary = summarizeMc(mc, targetConfidence);
    }
    const rawVol = Number(sup.stats?.volumeMm3 ?? sup.optimization?.finalVolumeMm3 ?? 0);
    const volumeMm3 = rawVol > 0 ? rawVol : supportMeshVolumeMm3(sup.positions);
    const tipCount = Number(sup?.stats?.tipCount ?? 0);
    const hasGroundedBlade = Boolean(Array.isArray(sup?.blades) && sup.blades.some((bl) => bl && (bl.feedMode === "raft" || bl.undersideButtress)));
    const gateVerdict = sup && sup.gate && sup.gate.verdict ? String(sup.gate.verdict) : "PASS";
    const floatingIslands = sup?.islandClosureReport?.finalFloatingIslands;
    const islands = Array.isArray(floatingIslands) ? floatingIslands.length : undefined;
    const fp = bottomFootprint(posedPositions);
    const profile = layerProfile(mc, summary);
    const contactMinorMm = contactSpreadMinor(sup.peelContacts);
    const projectedMinorMm = projectedMinorSpan(posedPositions);
    // Screening passes only need the summary, the median margin, and the options later.
    // Drop the support mesh and full Monte Carlo result right away so non-winning basins
    // do not pile up in memory (mobile Safari Jetsam). Stage 4 re-runs the winner at full quality.
    let keptMc = mc;
    if (!fullQuality) {
      keptMc = mc ? {
        marginDistribution: mc.marginDistribution ? { p50: mc.marginDistribution.p50 } : undefined,
        sensitivityDrivers: Array.isArray(mc.sensitivityDrivers) ? mc.sensitivityDrivers.slice(0, 1) : [],
      } : mc;
      sup = null;
    }
    const out = { pose, topoOpts, sup, mc: keptMc, summary, volumeMm3, tipCount, hasGroundedBlade, gateVerdict, islands, edgeStart: fp.edge, faceStart: fp.face, bottomFootprint: fp, fullQuality, trials, trialSeed, profile, contactMinorMm, projectedMinorMm };
    if (peelCacheKey) peelEvalCache.set(peelCacheKey, out);
    evaluatedCandidates.push(out);
    return out;
  };

  const iterations = [];
  let bestOverall = null;
  const evaluatedCandidates = [];
  const distinctBasins = [];
  let baseBasinCount = 0;
  let extraBasinCount = 0;
  let distant = [];

  // ---------------------------------------------------------------- Stage 1: Diverse Orientation Basin Discovery
  const seedOnlyEarly = input.seedOnly === true && Array.isArray(input.seedPoses) && input.seedPoses.length > 0;
  if (allowOrientationChange && !seedOnlyEarly) {
    report(8, "Stage 1: discovering diverse orientation basins...");
    let ap = sharedPoseCache.autoPose;
    if (!ap) {
      ap = searchAutoPose(
        { positions: basePositions, faceTags },
        {
          calibration: cal,
          topK: 6,
          mcTrials: 0,
          allowOffCenter: true,
          allowYawSearch: true,
          plateBounds,
        }
      );
      sharedPoseCache.autoPose = ap;
    }

    const pool = [];
    // Compare Auto-Pose top candidate directly against the unrotated low-peel front-left baseline,
    // then fill remaining diverse basins from Auto-Pose and canonical orientation families.
    const apRecs = ap.recommendations || [];
    if (apRecs.length > 0) {
      const r0 = apRecs[0];
      pool.push({
        label: r0.label,
        posLabel: r0.posLabel || "off-center",
        rotationDeg: { rx: r0.rotationDeg.rx, ry: r0.rotationDeg.ry, rz: r0.rotationDeg.rz },
        offsetMm: { x: r0.offsetMm.x, y: r0.offsetMm.y, z: r0.offsetMm.z },
      });
    }
    const baselineCorner = cornerPlacementForOrientation(basePositions, origBounds, { rx: 0, ry: 0, rz: 0 }, plateBounds, "front-left", 4.0);
    if (baselineCorner) {
      baselineCorner.label = "Baseline (front-left)";
      pool.push(baselineCorner);
    }
    for (let ri = 1; ri < apRecs.length; ri++) {
      const r = apRecs[ri];
      pool.push({
        label: r.label,
        posLabel: r.posLabel || "off-center",
        rotationDeg: { rx: r.rotationDeg.rx, ry: r.rotationDeg.ry, rz: r.rotationDeg.rz },
        offsetMm: { x: r.offsetMm.x, y: r.offsetMm.y, z: r.offsetMm.z },
      });
    }
    // Seed canonical diverse orientation families so we never get trapped in one bare-part local minimum
    const seedFamilies = [
      { rx: 0, ry: 0, rz: 0, corner: "front-left" },
      { rx: -30, ry: 30, rz: 0, corner: "front-left" },
      { rx: 0, ry: 45, rz: 90, corner: "front-left" },
      { rx: 30, ry: 30, rz: 45, corner: "front-right" },
      { rx: -45, ry: 45, rz: 0, corner: "front-left" },
      { rx: 0, ry: 0, rz: 90, corner: "front-right" },
      { rx: 35, ry: -30, rz: 90, corner: "back-left" },
      { rx: 45, ry: 0, rz: 45, corner: "front-left" },
    ];
    for (const f of seedFamilies) {
      const p = cornerPlacementForOrientation(basePositions, origBounds, { rx: f.rx, ry: f.ry, rz: f.rz }, plateBounds, f.corner, 4.0);
      if (p) pool.push(p);
    }
    // Greedily pick distinct basins separated by >= 25 deg in SO(3) orientation space, in the
    // original pool order (same as before the corner-first change).
    for (const cand of pool) {
      const farEnough = distinctBasins.every((b) => orientationDistanceDeg(b.rotationDeg, cand.rotationDeg) >= 25.0);
      if (farEnough) distinctBasins.push(cand);
      if (distinctBasins.length >= 6) break;
    }
    baseBasinCount = distinctBasins.length;
    // Corner-first compound tilts: add small secondary-axis tilts (+-3 and +-5 deg) next to the
    // leading Auto-Pose candidates as extra basins, screened after the original basins so they
    // never displace them. Only non-flat starts are added, at most 2.
    const extras = [];
    // Prior ordering: Stage 3 poses ranked by their score before the corner-first line penalty,
    // deduplicated the same way Auto-Pose deduplicates recommendations. These extras restore the
    // basins the earlier version screened when corner-first poses fill the recommendation list.
    const priorRanked = (ap.evaluatedOrientations || []).filter((c) => !/^Corner /.test(String(c.label || ""))).slice().sort((x, y) => y.scoreBeforeCornerFirst - x.scoreBeforeCornerFirst);
    const priorRecs = [];
    for (const c of priorRanked) {
      if (priorRecs.length >= 8) break;
      const dup = priorRecs.some((r) =>
        Math.abs(r.rotationDeg.rx - c.rotationDeg.rx) < 5 &&
        Math.abs(r.rotationDeg.ry - c.rotationDeg.ry) < 5 &&
        Math.abs(r.rotationDeg.rz - c.rotationDeg.rz) < 5 &&
        Math.hypot(r.offsetMm.x - c.offsetMm.x, r.offsetMm.y - c.offsetMm.y) < 10);
      if (!dup) priorRecs.push(c);
    }
    for (const r of priorRecs) {
      extras.push({
        label: r.label,
        posLabel: r.posLabel || "off-center",
        rotationDeg: { ...r.rotationDeg },
        offsetMm: { ...r.offsetMm },
      });
    }
    // Corner-first compound tilts: add small secondary-axis tilts (+-3 and +-5 deg) next to the
    // leading Auto-Pose candidates as extra basins. Only non-flat starts are added.
    for (const r of apRecs.slice(0, 2)) {
      for (const d of [3, -3, 5, -5]) {
        for (const axis of ["rx", "ry"]) {
          const rot = { rx: r.rotationDeg.rx, ry: r.rotationDeg.ry, rz: r.rotationDeg.rz };
          rot[axis] += d;
          const p = cornerPlacementForOrientation(basePositions, origBounds, rot, plateBounds, r.posLabel || "front-left", 4.0);
          if (!p) continue;
          const fp = bottomFootprint(transformPartPositions(basePositions, { rotationDeg: p.rotationDeg, offsetMm: p.offsetMm, absoluteZ: true }));
          if (fp.flat) continue;
          p.label = "Corner tilt " + rot.rx + "/" + rot.ry + "/" + rot.rz;
          extras.push(p);
        }
      }
    }
    // Distant orientation families from the Auto-Pose evaluation that the recommendation list
    // (often filled by one corner family and its yaw copies) leaves out. They are screened in
    // place of near-duplicate corner-tilt tweaks so genuinely different orientations get tested.
    distant = [];
    // Ensure both right-side-up (|rx|~45) and inverted (|rx|~135) corner-on-plate basins from
    // Auto-Pose are screened when not already in distinctBasins (key for corner-wrapped blade starts).
    for (const targetAbsRx of [135, 45]) {
      const c45 = apRecs.find((r) =>
        r.rotationDeg &&
        Math.abs(Math.abs(r.rotationDeg.rx) - targetAbsRx) < 5 &&
        Math.abs(Math.abs(r.rotationDeg.ry) - 45) < 5
      );
      if (c45 && !distinctBasins.concat(distant).some((b) => orientationDistanceDeg(b.rotationDeg, c45.rotationDeg) < 20.0)) {
        distant.push({
          label: c45.label || ("Corner " + c45.rotationDeg.rx + "/" + c45.rotationDeg.ry),
          posLabel: c45.posLabel || "front-left",
          rotationDeg: { ...c45.rotationDeg },
          offsetMm: { ...c45.offsetMm },
          distantBasin: true,
        });
      }
    }
    const distantPool = (ap.evaluatedOrientations || []).slice().sort((x, y) => (y.scoreBeforeCornerFirst ?? y.score ?? 0) - (x.scoreBeforeCornerFirst ?? x.score ?? 0));
    for (const c of distantPool) {
      if (distant.length >= 4) break;
      if (!c.rotationDeg) continue;
      const near = distinctBasins.concat(distant).some((b) => orientationDistanceDeg(b.rotationDeg, c.rotationDeg) < 20.0);
      if (near) continue;
      distant.push({
        label: c.label || "Distant basin",
        posLabel: c.posLabel || "front-left",
        rotationDeg: { ...c.rotationDeg },
        offsetMm: { ...c.offsetMm },
        distantBasin: true,
      });
    }
    for (const cand of extras) {
      if (extraBasinCount >= 4) break;
      const dup = distinctBasins.some((b) => orientationDistanceDeg(b.rotationDeg, cand.rotationDeg) < (String(cand.label || "").startsWith("Corner tilt") ? 3.0 : 25.0));
      if (dup) continue;
      distinctBasins.push(cand);
      extraBasinCount++;
    }
    if (!distinctBasins.length && ap.baseline) {
      distinctBasins.push({
        label: "Baseline",
        posLabel: "center",
        rotationDeg: { rx: 0, ry: 0, rz: 0 },
        offsetMm: { x: 0, y: 0, z: Math.max(0.5, origBounds.minZ) },
      });
    }
  } else {
    distinctBasins.push({
      label: "Current pose",
      posLabel: "current",
      rotationDeg: { rx: 0, ry: 0, rz: 0 },
      offsetMm: { x: 0, y: 0, z: Math.max(0, origBounds.minZ) },
      keepCurrent: true,
    });
  }

  // ---------------------------------------------------------------- Stage 2: Supported Multi-Basin Screening
  // Screen the original first 4 basins, then the extra corner-tilt basins appended after them.
  const screenIdx = [];
  if (allowOrientationChange) {
    for (let bi = 0; bi < Math.min(4, baseBasinCount); bi++) screenIdx.push(bi);
    const screenedSoFar = () => screenIdx.map((i) => distinctBasins[i]);
    const distantQueue = distant.slice();
    // Distant basins appended below are already queued in screenIdx; stop at the original end
    // so they are not screened a second time.
    const extraEnd = distinctBasins.length;
    for (let bi = baseBasinCount; bi < extraEnd; bi++) {
      const cand = distinctBasins[bi];
      const nearDup = screenedSoFar().some((b) => orientationDistanceDeg(b.rotationDeg, cand.rotationDeg) < 20.0);
      if (nearDup && distantQueue.length) {
        // Swap a +/-3..5 deg tweak of an already screened family for a distant basin.
        let pick = -1;
        for (let q = 0; q < distantQueue.length; q++) {
          if (screenedSoFar().every((b) => orientationDistanceDeg(b.rotationDeg, distantQueue[q].rotationDeg) >= 20.0)) { pick = q; break; }
        }
        if (pick >= 0) {
          distinctBasins.push(distantQueue[pick]);
          distantQueue.splice(pick, 1);
          screenIdx.push(distinctBasins.length - 1);
          continue;
        }
      }
      screenIdx.push(bi);
    }
    // Reserve up to 2 more slots for distant basins that are still unscreened.
    let reserved = 0;
    while (distantQueue.length && reserved < 2) {
      const d = distantQueue.shift();
      if (screenedSoFar().every((b) => orientationDistanceDeg(b.rotationDeg, d.rotationDeg) >= 20.0)) {
        distinctBasins.push(d);
        screenIdx.push(distinctBasins.length - 1);
        reserved++;
      }
    }
  } else screenIdx.push(0);
  // Auto density fast Light check: screen only the poses handed in from the Balanced solve,
  // with no new orientation search.
  const seedOnly = input.seedOnly === true && Array.isArray(input.seedPoses) && input.seedPoses.length > 0;
  if (seedOnly) {
    screenIdx.length = 0;
    for (const sp of input.seedPoses.slice(0, 3)) {
      if (!sp) continue;
      if (sp.keepCurrent || !sp.rotationDeg) {
        distinctBasins.push({ label: "Current pose", posLabel: "current", rotationDeg: { rx: 0, ry: 0, rz: 0 }, offsetMm: { x: 0, y: 0, z: Math.max(0, origBounds.minZ) }, keepCurrent: true });
      } else {
        distinctBasins.push({
          label: sp.label ? "Seeded: " + sp.label : "Seeded pose",
          posLabel: sp.posLabel || "seed",
          rotationDeg: { rx: Number(sp.rotationDeg.rx) || 0, ry: Number(sp.rotationDeg.ry) || 0, rz: Number(sp.rotationDeg.rz) || 0 },
          offsetMm: sp.offsetMm ? { x: Number(sp.offsetMm.x) || 0, y: Number(sp.offsetMm.y) || 0, z: Number(sp.offsetMm.z) || 0 } : { x: 0, y: 0, z: Math.max(0.5, origBounds.minZ) },
          seededPose: true,
        });
      }
      screenIdx.push(distinctBasins.length - 1);
    }
  }
  // Auto density: poses that earlier density trials already found useful are screened first,
  // ahead of the usual basins, so later densities do not have to rediscover them.
  if (!seedOnly && allowOrientationChange && Array.isArray(input.seedPoses) && input.seedPoses.length) {
    const seededIdx = [];
    for (const sp of input.seedPoses.slice(0, 3)) {
      if (!sp || !sp.rotationDeg) continue;
      const rot = { rx: Number(sp.rotationDeg.rx) || 0, ry: Number(sp.rotationDeg.ry) || 0, rz: Number(sp.rotationDeg.rz) || 0 };
      let idx = distinctBasins.findIndex((b) => orientationDistanceDeg(b.rotationDeg, rot) < 2.0);
      if (idx < 0) {
        distinctBasins.push({
          label: sp.label ? "Seeded: " + sp.label : "Seeded pose",
          posLabel: sp.posLabel || "seed",
          rotationDeg: rot,
          offsetMm: sp.offsetMm ? { x: Number(sp.offsetMm.x) || 0, y: Number(sp.offsetMm.y) || 0, z: Number(sp.offsetMm.z) || 0 } : { x: 0, y: 0, z: Math.max(0.5, origBounds.minZ) },
          seededPose: true,
        });
        idx = distinctBasins.length - 1;
      }
      if (!seededIdx.includes(idx)) seededIdx.push(idx);
    }
    if (seededIdx.length) {
      const rest = screenIdx.filter((i) => !seededIdx.includes(i));
      screenIdx.length = 0;
      screenIdx.push(...seededIdx, ...rest);
    }
  }
  const screenCount = screenIdx.length;
  const screened = [];
  for (let si = 0; si < screenCount; si++) {
    const bi = screenIdx[si];
    const basin = distinctBasins[bi];
    report(18 + Math.round((si / Math.max(1, screenCount)) * 28), "Stage 2: screening orientation basin " + (si + 1) + "/" + screenCount + " (" + basin.label + ")...");
    await yieldToGc();
    const ev = evaluatePoseWithSupports(basin.keepCurrent ? null : basin, baseTopoOpts, screenTrials, seed + bi * 131, false, "peel");
    ev.basinIndex = bi;
    ev.basinLabel = basin.label;
    ev.reinforceSteps = 0;
    screened.push(ev);

    iterations.push({
      step: iterations.length + 1,
      stage: "screen",
      basinLabel: basin.label,
      rotationDeg: basin.rotationDeg,
      overallPct: ev.summary.overallPct,
      minZPct: ev.summary.minZPct,
      worstZBand: ev.summary.worstZBand,
      dominantMode: ev.summary.worstMode,
      action: "Screened supported basin #" + (bi + 1),
      supportVolumeMm3: Number(ev.volumeMm3.toFixed(0)),
    });

    if (isBetterCandidate(ev, bestOverall)) bestOverall = ev;
  }

  // Sort screened basins by actual supported print confidence (keep top 3 alive for beam search)
  screened.sort((a, b) => (isBetterCandidate(a, b) ? -1 : 1));


  // ---------------------------------------------------------------- Stage 2b: compound-tilt coverage + fine 3-axis local search
  // When screening is below target, add principal-frame compound tilts with yaw diversity, then
  // refine the best near-zero basins with a bounded pitch/roll/yaw search. The winner stays the
  // best candidate by the unified confidence score; basin quality only breaks ties near 0%.
  const poseSearch = { compoundEvaluated: 0, localEvaluated: 0, skipped: false };
  if (!seedOnly && allowOrientationChange && bestOverall && !bestOverall.summary.targetMet) {
    const stuck = nearZero(bestOverall) || screened.every((c) => nearZero(c));
    const priorSearched = Boolean(input.__priorDensitySearched);
    const compoundBudget = stuck ? (lowMem ? 8 : (priorSearched ? 2 : 12)) : (lowMem ? 4 : (priorSearched ? 2 : 8));
    const localBudget = stuck ? (lowMem ? 4 : (priorSearched ? 2 : 8)) : (lowMem ? 2 : (priorSearched ? 1 : 4));
    const knownRots = () => evaluatedCandidates.map((c) => (c.pose ? c.pose.rotationDeg : { rx: 0, ry: 0, rz: 0 }));
    const compound = compoundTiltRotations(basePositions);
    const ordered = [];
    const psiFlipPairs = [
      [60, 0], [120, 180], [60, 180], [120, 0],
      [0, 0], [0, 180],
      [30, 0], [150, 180], [30, 180], [150, 0],
      [90, 0], [90, 180],
    ];
    for (const yaw of [0, -20, 20]) {
      for (const [psi, flip] of psiFlipPairs) {
        for (const cand of compound) if (cand.yaw === yaw && cand.psi === psi && cand.flip === flip) ordered.push(cand);
      }
    }
    let added = 0;
    for (const cand of ordered) {
      if (added >= compoundBudget || bestOverall.summary.targetMet) break;
      if (knownRots().some((r) => orientationDistanceDeg(r, cand.rotationDeg) < 12)) continue;
      const p = cornerPlacementForOrientation(basePositions, origBounds, cand.rotationDeg, plateBounds, "front-left", 4.0);
      if (!p) continue;
      p.label = cand.label;
      report(46, "Stage 2b: checking compound tilt " + (added + 1) + "/" + compoundBudget + " (" + p.label + ")...", { bestPct: bestOverall?.summary?.overallPct });
      await yieldToGc();
      const ev = evaluatePoseWithSupports(p, baseTopoOpts, screenTrials, seed + 3100 + added * 19, false, "peel");
      ev.basinLabel = p.label;
      ev.reinforceSteps = 0;
      screened.push(ev);
      added++;
      poseSearch.compoundEvaluated++;
      iterations.push({
        step: iterations.length + 1,
        stage: "compound",
        basinLabel: p.label,
        rotationDeg: p.rotationDeg,
        overallPct: ev.summary.overallPct,
        minZPct: ev.summary.minZPct,
        worstZBand: ev.summary.worstZBand,
        dominantMode: ev.summary.worstMode,
        action: "Screened principal-frame compound tilt",
        supportVolumeMm3: Number(ev.volumeMm3.toFixed(0)),
      });
      if (isBetterCandidate(ev, bestOverall)) bestOverall = ev;
    }

    if (!bestOverall.summary.targetMet && localBudget > 0) {
      const ranked = screened.slice().sort((a, b) => {
        if (nearZero(a) && nearZero(b)) return basinQuality(b) - basinQuality(a);
        return isBetterCandidate(a, b) ? -1 : 1;
      });
      // Pair the best weakest-layer basin with the best distinct full-height (geoMean) basin
      // so a 1-2% single-layer noise blip at minZ ~ 0% cannot crowd out a strong overall pose.
      const byGeo = screened.slice().sort((a, b) => {
        if (nearZero(a) && nearZero(b)) return basinQuality(b) - basinQuality(a);
        return (proxyRankProb(b.summary) - proxyRankProb(a.summary)) || (b.summary.minZProb - a.summary.minZProb);
      });
      const centers = [];
      for (const c of ranked) {
        if (centers.length >= 1) break;
        if (!c.pose) continue;
        centers.push(c);
      }
      for (const c of [...byGeo, ...ranked]) {
        if (centers.length >= 2) break;
        if (!c.pose) continue;
        if (centers.some((o) => orientationDistanceDeg(o.pose.rotationDeg, c.pose.rotationDeg) < 18)) continue;
        centers.push(c);
      }
      const deltas = [
        { drx: 0, dry: 0, drz: -20 },
        { drx: 0, dry: 0, drz: 20 },
        { drx: 0, dry: 0, drz: -10 },
        { drx: 0, dry: 0, drz: 10 },
        { drx: 5, dry: 0, drz: -20 },
        { drx: -5, dry: 0, drz: 20 },
        { drx: 6, dry: 0, drz: 0 },
        { drx: -6, dry: 0, drz: 0 },
        { drx: 0, dry: 6, drz: 0 },
        { drx: 0, dry: -6, drz: 0 },
      ];
      let localDone = 0;
      let topNeg20 = null;
      let topPos20 = null;
      for (let ci = 0; ci < centers.length && localDone < localBudget; ci++) {
        const center = centers[ci];
        const baseRot = center.pose.rotationDeg;
        const corner = center.pose.posLabel || "front-left";
        const perCenter = Math.max(2, Math.ceil(localBudget / centers.length));
        let used = 0;
        for (let di = 0; di < deltas.length && localDone < localBudget && used < perCenter; di++) {
          const d = deltas[di];
          const candRot = { rx: baseRot.rx + d.drx, ry: baseRot.ry + d.dry, rz: baseRot.rz + d.drz };
          if (knownRots().some((r) => orientationDistanceDeg(r, candRot) < 4)) continue;
          const p = cornerPlacementForOrientation(basePositions, origBounds, candRot, plateBounds, corner, 4.0);
          if (!p) continue;
          p.label = "Local pose " + candRot.rx + "/" + candRot.ry + "/" + candRot.rz;
          report(47, "Stage 2b: checking local pose " + (localDone + 1) + "/" + localBudget + " (" + p.label + ")...", { bestPct: bestOverall?.summary?.overallPct });
          await yieldToGc();
          const ev = evaluatePoseWithSupports(p, center.topoOpts || baseTopoOpts, screenTrials, seed + 4200 + localDone * 23, false, "peel");
          ev.basinLabel = p.label;
          ev.reinforceSteps = 0;
          screened.push(ev);
          if (ci === 0 && d.drx === 0 && d.dry === 0 && d.drz === -20) topNeg20 = ev;
          if (ci === 0 && d.drx === 0 && d.dry === 0 && d.drz === 20) topPos20 = ev;
          localDone++;
          used++;
          poseSearch.localEvaluated++;
          iterations.push({
            step: iterations.length + 1,
            stage: "local_pose",
            basinLabel: p.label,
            rotationDeg: p.rotationDeg,
            overallPct: ev.summary.overallPct,
            minZPct: ev.summary.minZPct,
            worstZBand: ev.summary.worstZBand,
            dominantMode: ev.summary.worstMode,
            action: "Fine pitch/roll/yaw search around " + (center.basinLabel || "basin"),
            supportVolumeMm3: Number(ev.volumeMm3.toFixed(0)),
          });
          if (isBetterCandidate(ev, bestOverall)) bestOverall = ev;
          if (bestOverall.summary.targetMet) break;
        }
      }
      // When the +/-20 deg yaw probes around the top basin did not hit target and +/-10 deg
      // midpoints were skipped by the per-center budget, bisect toward the better +/-20 deg side.
      if (!bestOverall.summary.targetMet && centers.length > 0 && (topNeg20 || topPos20)) {
        const center = centers[0];
        const baseRot = center.pose.rotationDeg;
        const corner = center.pose.posLabel || "front-left";
        const midDrz = (topPos20 && (!topNeg20 || isBetterCandidate(topPos20, topNeg20))) ? 10 : -10;
        const candRot = { rx: baseRot.rx, ry: baseRot.ry, rz: baseRot.rz + midDrz };
        if (!knownRots().some((r) => orientationDistanceDeg(r, candRot) < 4)) {
          const p = cornerPlacementForOrientation(basePositions, origBounds, candRot, plateBounds, corner, 4.0);
          if (p) {
            p.label = "Local pose " + candRot.rx + "/" + candRot.ry + "/" + candRot.rz;
            report(47, "Stage 2b: checking yaw midpoint (" + p.label + ")...", { bestPct: bestOverall?.summary?.overallPct });
            await yieldToGc();
            const ev = evaluatePoseWithSupports(p, center.topoOpts || baseTopoOpts, screenTrials, seed + 4200 + localDone * 23, false, "peel");
            ev.basinLabel = p.label;
            ev.reinforceSteps = 0;
            screened.push(ev);
            localDone++;
            poseSearch.localEvaluated++;
            iterations.push({
              step: iterations.length + 1,
              stage: "local_pose",
              basinLabel: p.label,
              rotationDeg: p.rotationDeg,
              overallPct: ev.summary.overallPct,
              minZPct: ev.summary.minZPct,
              worstZBand: ev.summary.worstZBand,
              dominantMode: ev.summary.worstMode,
              action: "Yaw midpoint bisection around " + (center.basinLabel || "basin"),
              supportVolumeMm3: Number(ev.volumeMm3.toFixed(0)),
            });
            if (isBetterCandidate(ev, bestOverall)) bestOverall = ev;
          }
        }
      }
    }
    if (!bestOverall.summary.targetMet && proxyRankProb(bestOverall.summary) < 0.05) {
      const orthoRots = [
        { rx: 0, ry: 0, rz: 0 },
        { rx: 180, ry: 0, rz: 0 },
        { rx: 90, ry: 0, rz: 0 },
        { rx: -90, ry: 0, rz: 0 },
        { rx: 0, ry: 90, rz: 0 },
        { rx: 0, ry: -90, rz: 0 },
      ];
      let orthoAdded = 0;
      for (const rot of orthoRots) {
        if (bestOverall.summary.targetMet) break;
        const alreadyLifted = evaluatedCandidates.some(
          (c) => c.pose && Number(c.pose.offsetMm?.z ?? 0) >= 5.5 && orientationDistanceDeg(c.pose.rotationDeg, rot) < 4
        );
        if (alreadyLifted) continue;
        const p = cornerPlacementForOrientation(basePositions, origBounds, rot, plateBounds, "front-left", 6.0);
        if (!p) continue;
        p.label = "Lifted ortho " + rot.rx + "/" + rot.ry + "/" + rot.rz + " (front-left)";
        report(47, "Stage 2b: checking lifted orthogonal pose (" + p.label + ")...", { bestPct: bestOverall?.summary?.overallPct });
        await yieldToGc();
        const ev = evaluatePoseWithSupports(p, baseTopoOpts, screenTrials, seed + 5300 + orthoAdded * 29, false, "peel");
        ev.basinLabel = p.label;
        ev.reinforceSteps = 0;
        screened.push(ev);
        orthoAdded++;
        poseSearch.localEvaluated++;
        iterations.push({
          step: iterations.length + 1,
          stage: "ortho_fallback",
          basinLabel: p.label,
          rotationDeg: p.rotationDeg,
          overallPct: ev.summary.overallPct,
          minZPct: ev.summary.minZPct,
          worstZBand: ev.summary.worstZBand,
          dominantMode: ev.summary.worstMode,
          action: "Screened lifted orthogonal fallback pose",
          supportVolumeMm3: Number(ev.volumeMm3.toFixed(0)),
        });
        if (isBetterCandidate(ev, bestOverall)) bestOverall = ev;
      }
      if (orthoAdded > 0) {
        screened.sort((a, b) => (isBetterCandidate(a, b) ? -1 : isBetterCandidate(b, a) ? 1 : 0));
      }
    }
  } else {
    poseSearch.skipped = true;
  }

  // ---------------------------------------------------------------- Stage 3: Closed-Loop Reinforcement + Basin Switching + Local Orientation Refinement
  let activeIdx = 0;
  let active = screened[0];
  let triedLocalPerturb = !allowOrientationChange;
  let noImprovePasses = 0;
  let earlyStopped = false;
  let earlyStopReason = null;

  for (let iter = 1; iter <= maxIterations; iter++) {
    if (bestOverall && bestOverall.summary.targetMet) break;

    report(48 + Math.round((iter / maxIterations) * 34), "Pass " + iter + "/" + maxIterations + ": reinforcing " + active.basinLabel + "...");

    // Decide whether to reinforce active basin, switch basin, or try local +/- 12 deg perturbation
    const needSwitch =
      allowOrientationChange &&
      active.reinforceSteps >= 2 &&
      (activeIdx + 1 < screened.length || !triedLocalPerturb);

    if (needSwitch && activeIdx + 1 < screened.length) {
      activeIdx++;
      active = screened[activeIdx];
    } else if (needSwitch && !triedLocalPerturb) {
      triedLocalPerturb = true;
      // Local orientation refinement (1 deg steps around bestOverall) to settle the pose at 1 deg precision
      const baseRot = bestOverall.pose ? bestOverall.pose.rotationDeg : { rx: 0, ry: 0, rz: 0 };
      const corner = bestOverall.pose?.posLabel || "front-left";
      // 1 deg steps on each axis around the best pose
      const deltas = [
        { drx: 1, dry: 0, drz: 0 },
        { drx: -1, dry: 0, drz: 0 },
        { drx: 0, dry: 1, drz: 0 },
        { drx: 0, dry: -1, drz: 0 },
        { drx: 0, dry: 0, drz: 1 },
        { drx: 0, dry: 0, drz: -1 },
      ];
      let bestLocal = null;
      for (let di = 0; di < deltas.length; di++) {
        const d = deltas[di];
        const candRot = { rx: baseRot.rx + d.drx, ry: baseRot.ry + d.dry, rz: baseRot.rz + d.drz };
        const p = cornerPlacementForOrientation(basePositions, origBounds, candRot, plateBounds, corner, 4.0);
        if (!p) continue;
        await yieldToGc();
        const ev = evaluatePoseWithSupports(p, bestOverall.topoOpts, screenTrials, seed + 500 + iter * 41 + di * 17, false, "peel");
        ev.basinLabel = p.label;
        ev.reinforceSteps = 0;
        if (isBetterCandidate(ev, bestLocal)) bestLocal = ev;
      }
      if (bestLocal) {
        iterations.push({
          step: iterations.length + 1,
          stage: "refine",
          basinLabel: bestLocal.basinLabel,
          rotationDeg: bestLocal.pose.rotationDeg,
          overallPct: bestLocal.summary.overallPct,
          minZPct: bestLocal.summary.minZPct,
          worstZBand: bestLocal.summary.worstZBand,
          dominantMode: bestLocal.summary.worstMode,
          action: "Local orientation refinement (1 deg steps on rx, ry, rz around best basin)",
          supportVolumeMm3: Number(bestLocal.volumeMm3.toFixed(0)),
        });
        if (isBetterCandidate(bestLocal, bestOverall)) {
          bestOverall = bestLocal;
          active = bestLocal;
          noImprovePasses = 0;
        } else {
          noImprovePasses++;
        }
        if (activeIdx + 1 >= screened.length && triedLocalPerturb && noImprovePasses >= 3) {
          earlyStopped = true;
          earlyStopReason = "Plateau: 3 consecutive non-improving passes after all basins and local refinement.";
          iterations.push({
            step: iterations.length + 1,
            stage: "early_stop",
            basinLabel: bestOverall.basinLabel,
            rotationDeg: bestOverall.pose ? bestOverall.pose.rotationDeg : { rx: 0, ry: 0, rz: 0 },
            overallPct: bestOverall.summary.overallPct,
            minZPct: bestOverall.summary.minZPct,
            worstZBand: bestOverall.summary.worstZBand,
            dominantMode: bestOverall.summary.worstMode,
            action: earlyStopReason,
            supportVolumeMm3: Number(bestOverall.volumeMm3.toFixed(0)),
          });
          break;
        }
        continue;
      }
    }

    // Apply failure-mode-targeted structural reinforcement to active basin.
    // Reversible: passes always start from the best intermediate state of this basin (by the
    // unified score), never from a worse pass.
    if (!active.basinBest) active.basinBest = active;
    const source = active.basinBest;
    const prevMinZ = source.summary.minZProb;
    const prevOverall = source.summary.overallProb;
    const mode = source.summary.worstMode;
    const rocking = mode === "hinge_rocking" || mode === "hinge_rock";
    let nextTopo, action;
    if (rocking && supportEngine === "organized") {
      // Hinge rocking depends on the XY spread of the attached contacts, not neck/trunk thickness.
      // Widen the contact footprint across the narrow axis at the failing band instead.
      nextTopo = { ...source.topoOpts };
      const bands = Array.isArray(nextTopo.antiRockBands) ? nextTopo.antiRockBands.slice() : [];
      const m = /z = (-?[\d.]+)-(-?[\d.]+) mm/.exec(String(source.summary.worstZBand || ""));
      const zHi = m ? Number(m[2]) : null;
      if (zHi !== null && !bands.some((b) => Math.abs(b.zMaxMm - zHi) < 3)) {
        bands.push({ zMinMm: 0, zMaxMm: zHi });
      } else {
        const weak = (source.summary.weakBands || []).map((e) => Number(e.zMm)).filter((z) => Number.isFinite(z) && !bands.some((b) => Math.abs(b.zMaxMm - z) < 3));
        if (weak.length) bands.push({ zMinMm: 0, zMaxMm: Number(weak[0].toFixed(2)) });
      }
      nextTopo.antiRockBands = bands;
      action = "Widened contact footprint across the narrow axis for hinge rocking at " + source.summary.worstZBand + " (" + bands.length + " anti-rocking band" + (bands.length === 1 ? "" : "s") + ")";
    } else {
      ({ topoOpts: nextTopo, action } = supportEngine === "organized"
        ? reinforceOrganizedOptions(source.topoOpts, mode, source.reinforceSteps + 1)
        : reinforceTopoOptions(source.topoOpts, mode, source.reinforceSteps + 1));
      // Do not keep tightening tip spacing once a tighter spacing has degraded the score.
      if (source.spacingLocked && nextTopo.tipSpacingMm !== undefined && source.topoOpts.tipSpacingMm !== undefined &&
          Number(nextTopo.tipSpacingMm) < Number(source.topoOpts.tipSpacingMm)) {
        nextTopo.tipSpacingMm = source.topoOpts.tipSpacingMm;
        action += "; kept tip spacing " + Number(source.topoOpts.tipSpacingMm).toFixed(1) + " mm (tighter spacing degraded confidence earlier)";
      }
    }
    await yieldToGc();
    let nextEv = evaluatePoseWithSupports(
      source.pose,
      nextTopo,
      Math.min(64, screenTrials + 8),
      seed + 900 + iter * 73,
      false,
      "peel"
    );
    nextEv.basinLabel = source.basinLabel;
    nextEv.reinforceSteps = source.reinforceSteps + 1;
    nextEv.spacingLocked = Boolean(source.spacingLocked);

    // Hinge rocking: widening the footprint is tried first, but if it does not beat the best
    // state of this basin, also try the ordinary stiffening pass and keep whichever scores better.
    let rockFallbackNote = "";
    if (rocking && supportEngine === "organized" && !isBetterCandidate(nextEv, source)) {
      const fb = reinforceOrganizedOptions(source.topoOpts, mode, source.reinforceSteps + 1);
      const fbTopo = { ...fb.topoOpts };
      if (source.spacingLocked && fbTopo.tipSpacingMm !== undefined && source.topoOpts.tipSpacingMm !== undefined &&
          Number(fbTopo.tipSpacingMm) < Number(source.topoOpts.tipSpacingMm)) fbTopo.tipSpacingMm = source.topoOpts.tipSpacingMm;
      if (Array.isArray(source.topoOpts.antiRockBands)) fbTopo.antiRockBands = source.topoOpts.antiRockBands;
      await yieldToGc();
      const fbEv = evaluatePoseWithSupports(source.pose, fbTopo, Math.min(64, screenTrials + 8), seed + 900 + iter * 73, false, "peel");
      fbEv.basinLabel = source.basinLabel;
      fbEv.reinforceSteps = source.reinforceSteps + 1;
      fbEv.spacingLocked = Boolean(source.spacingLocked);
      if (isBetterCandidate(fbEv, nextEv)) {
        nextEv = fbEv;
        nextTopo = fbTopo;
        rockFallbackNote = "; footprint widening did not help, used stiffening instead (" + fb.action + ")";
      } else {
        rockFallbackNote = "; also tried stiffening (" + fbEv.summary.overallPct + "%), kept widening result";
      }
    }

    iterations.push({
      step: iterations.length + 1,
      stage: "reinforce",
      basinLabel: source.basinLabel,
      rotationDeg: source.pose ? source.pose.rotationDeg : { rx: 0, ry: 0, rz: 0 },
      overallPct: nextEv.summary.overallPct,
      minZPct: nextEv.summary.minZPct,
      worstZBand: nextEv.summary.worstZBand,
      dominantMode: nextEv.summary.worstMode,
      action: action + rockFallbackNote,
      supportVolumeMm3: Number(nextEv.volumeMm3.toFixed(0)),
    });

    if (isBetterCandidate(nextEv, bestOverall)) {
      bestOverall = nextEv;
      noImprovePasses = 0;
    } else {
      noImprovePasses++;
    }
    if (isBetterCandidate(nextEv, source)) {
      nextEv.basinBest = nextEv;
      active = nextEv;
    } else {
      const srcSpacing = Number(source.topoOpts.tipSpacingMm);
      const tightened = Number.isFinite(srcSpacing) && Number(nextTopo.tipSpacingMm) < srcSpacing - 1e-6;
      if (tightened) source.spacingLocked = true;
      source.basinBest = source;
      active = source;
      iterations[iterations.length - 1].action += "; reverted to best earlier state of this basin";
    }

    // Early convergence stop once every screened basin and local refinement have been tried
    const allExplored = activeIdx + 1 >= screened.length && triedLocalPerturb;
    if (!nextEv.summary.targetMet && allExplored && noImprovePasses >= 3) {
      earlyStopped = true;
      earlyStopReason = "Plateau: 3 consecutive non-improving passes after all basins and local refinement.";
      iterations.push({
        step: iterations.length + 1,
        stage: "early_stop",
        basinLabel: bestOverall.basinLabel,
        rotationDeg: bestOverall.pose ? bestOverall.pose.rotationDeg : { rx: 0, ry: 0, rz: 0 },
        overallPct: bestOverall.summary.overallPct,
        minZPct: bestOverall.summary.minZPct,
        worstZBand: bestOverall.summary.worstZBand,
        dominantMode: bestOverall.summary.worstMode,
        action: earlyStopReason,
        supportVolumeMm3: Number(bestOverall.volumeMm3.toFixed(0)),
      });
      break;
    }

    // Plateau escape: if confidence gain < 2% and target not met, switch to next diverse basin on next pass
    const gain = Math.max(nextEv.summary.minZProb - prevMinZ, nextEv.summary.overallProb - prevOverall);
    if (!nextEv.summary.targetMet && gain < 0.02 && allowOrientationChange && activeIdx + 1 < screened.length) {
      activeIdx++;
      active = screened[activeIdx];
    }
  }

  // Final flat-start rule: a flat face or horizontal edge start only stays the winner when its
  // weakest-band confidence beats every corner-first candidate by more than 5 points.
  if (bestOverall && (bestOverall.edgeStart || bestOverall.faceStart)) {
    let bestCorner = null;
    for (const c of evaluatedCandidates) {
      if (c.edgeStart || c.faceStart) continue;
      if (!bestCorner || isBetterCandidate(c, bestCorner)) bestCorner = c;
    }
    if (bestCorner && !(bestOverall.summary.minZProb > bestCorner.summary.minZProb + 0.05)) bestOverall = bestCorner;
  }


  // If the best candidate is still near 0% overall confidence, prefer the near-zero candidate
  // whose weak layers and contact footprint are least bad. Any candidate with real survival
  // still wins on the unified score.
  if (bestOverall && nearZero(bestOverall)) {
    let bestBasin = bestOverall;
    for (const c of evaluatedCandidates) {
      if (!nearZero(c)) continue;
      const worse = c.summary.minZProb < bestOverall.summary.minZProb - 0.005 ||
        (Math.abs(c.summary.minZProb - bestOverall.summary.minZProb) <= 0.005 && c.summary.overallProb < bestOverall.summary.overallProb - 0.005);
      if (worse) continue;
      if (basinQuality(c) > basinQuality(bestBasin) + 1e-6) bestBasin = c;
    }
    if (bestBasin !== bestOverall) bestOverall = bestBasin;
  }

  // ---------------------------------------------------------------- Stage 3b: reinforce the chosen winner itself
  // Compound tilts and local refinements are appended after the Stage 2 sort, so the basin the
  // reinforcement loop starts from is not always the candidate that ends up winning. Give the
  // winner up to 3 reversible, failure-mode-targeted reinforcement steps of its own. A step is
  // kept only when it beats the winner on the unified score.
  if (supportEngine === "organized" && bestOverall && !bestOverall.summary.targetMet) {
    for (let w = 0; w < 3 && !bestOverall.summary.targetMet; w++) {
      const source = bestOverall;
      const mode = source.summary.worstMode;
      const rocking = mode === "hinge_rocking" || mode === "hinge_rock";
      let nextTopo, action;
      if (rocking) {
        nextTopo = { ...source.topoOpts };
        const bands = Array.isArray(nextTopo.antiRockBands) ? nextTopo.antiRockBands.slice() : [];
        const m = /z = (-?[\d.]+)-(-?[\d.]+) mm/.exec(String(source.summary.worstZBand || ""));
        const zHi = m ? Number(m[2]) : null;
        if (zHi !== null && !bands.some((b) => Math.abs(b.zMaxMm - zHi) < 3)) bands.push({ zMinMm: 0, zMaxMm: zHi });
        else {
          const weak = (source.summary.weakBands || []).map((e) => Number(e.zMm)).filter((z) => Number.isFinite(z) && !bands.some((b) => Math.abs(b.zMaxMm - z) < 3));
          if (weak.length) bands.push({ zMinMm: 0, zMaxMm: Number(weak[0].toFixed(2)) });
        }
        nextTopo.antiRockBands = bands;
        action = "Winner pass: widened contact footprint across the narrow axis for hinge rocking at " + source.summary.worstZBand;
      } else {
        ({ topoOpts: nextTopo, action } = reinforceOrganizedOptions(source.topoOpts, mode, (source.reinforceSteps || 0) + 1));
        action = "Winner pass: " + action;
      }
      if (source.spacingLocked && nextTopo.tipSpacingMm !== undefined && source.topoOpts.tipSpacingMm !== undefined &&
          Number(nextTopo.tipSpacingMm) < Number(source.topoOpts.tipSpacingMm)) nextTopo.tipSpacingMm = source.topoOpts.tipSpacingMm;
      report(80, "Stage 3b: reinforcing best pose (" + (w + 1) + "/3)...", { bestPct: bestOverall?.summary?.overallPct });
      await yieldToGc();
      let ev = evaluatePoseWithSupports(source.pose, nextTopo, Math.min(64, screenTrials + 8), seed + 900 + (w + 1) * 73, false, "peel");
      ev.basinLabel = source.basinLabel;
      ev.reinforceSteps = (source.reinforceSteps || 0) + 1;
      ev.spacingLocked = Boolean(source.spacingLocked);
      if (rocking && !isBetterCandidate(ev, source)) {
        const fb = reinforceOrganizedOptions(source.topoOpts, mode, (source.reinforceSteps || 0) + 1);
        const fbTopo = { ...fb.topoOpts };
        if (source.spacingLocked && fbTopo.tipSpacingMm !== undefined && source.topoOpts.tipSpacingMm !== undefined &&
            Number(fbTopo.tipSpacingMm) < Number(source.topoOpts.tipSpacingMm)) fbTopo.tipSpacingMm = source.topoOpts.tipSpacingMm;
        if (Array.isArray(source.topoOpts.antiRockBands)) fbTopo.antiRockBands = source.topoOpts.antiRockBands;
        await yieldToGc();
        const fbEv = evaluatePoseWithSupports(source.pose, fbTopo, Math.min(64, screenTrials + 8), seed + 900 + (w + 1) * 73, false, "peel");
        fbEv.basinLabel = source.basinLabel;
        fbEv.reinforceSteps = (source.reinforceSteps || 0) + 1;
        fbEv.spacingLocked = Boolean(source.spacingLocked);
        if (isBetterCandidate(fbEv, ev)) { ev = fbEv; action += "; used stiffening instead"; }
      }
      const kept = isBetterCandidate(ev, source);
      iterations.push({
        step: iterations.length + 1,
        stage: "winner_reinforce",
        basinLabel: source.basinLabel,
        rotationDeg: source.pose ? source.pose.rotationDeg : { rx: 0, ry: 0, rz: 0 },
        overallPct: ev.summary.overallPct,
        minZPct: ev.summary.minZPct,
        worstZBand: ev.summary.worstZBand,
        dominantMode: ev.summary.worstMode,
        action: action + (kept ? "" : "; reverted to winner"),
        supportVolumeMm3: Number(ev.volumeMm3.toFixed(0)),
      });
      if (kept) bestOverall = ev;
      else break;
    }
  }

  // Pose follow-up: a pose that screens poorly before reinforcement can become the best one once
  // its necks and pillars are stiffened (reinforcement gains differ a lot between poses). When the
  // winner is still well short of the target, give the unreinforced pose with the highest overall
  // screening score the same reversible reinforcement steps, and switch only if it beats the winner.
  if (supportEngine === "organized" && bestOverall && bestOverall.summary.overallProb < 0.6) {
    const key = (p) => p ? [p.rotationDeg.rx, p.rotationDeg.ry, p.rotationDeg.rz].map((v) => Number(v).toFixed(1)).join("/") : "current";
    const altPool = [];
    for (const c of evaluatedCandidates) {
      if (c.fullQuality || (c.reinforceSteps || 0) !== 0) continue;
      if (key(c.pose) === key(bestOverall.pose)) continue;
      const dup = altPool.findIndex((a) => key(a.pose) === key(c.pose));
      if (dup >= 0) { if (proxyRankProb(c.summary) > proxyRankProb(altPool[dup].summary)) altPool[dup] = c; continue; }
      altPool.push(c);
    }
    altPool.sort((a, b) => proxyRankProb(b.summary) - proxyRankProb(a.summary));
    // Reinforcement gains differ a lot between poses, so try the three best unreinforced poses.
    const altList = altPool.slice(0, 3);
    for (let ai = 0; ai < altList.length; ai++) {
      const alt = altList[ai];
      let cur = alt;
      for (let w = 0; w < 3; w++) {
        report(81, "Stage 3b: checking alternate pose " + (ai + 1) + "/" + altList.length + " (step " + (w + 1) + "/3)...", { bestPct: bestOverall?.summary?.overallPct });
        const mode = cur.summary.worstMode;
        const rocking = mode === "hinge_rocking" || mode === "hinge_rock";
        let nextTopo, action;
        if (rocking) {
          nextTopo = { ...cur.topoOpts };
          const bands = Array.isArray(nextTopo.antiRockBands) ? nextTopo.antiRockBands.slice() : [];
          const m = /z = (-?[\d.]+)-(-?[\d.]+) mm/.exec(String(cur.summary.worstZBand || ""));
          const zHi = m ? Number(m[2]) : null;
          if (zHi !== null && !bands.some((b) => Math.abs(b.zMaxMm - zHi) < 3)) bands.push({ zMinMm: 0, zMaxMm: zHi });
          nextTopo.antiRockBands = bands;
          action = "Pose follow-up: widened contact footprint for hinge rocking at " + cur.summary.worstZBand;
        } else {
          ({ topoOpts: nextTopo, action } = reinforceOrganizedOptions(cur.topoOpts, mode, (cur.reinforceSteps || 0) + 1));
          action = "Pose follow-up: " + action;
        }
        if (cur.spacingLocked && nextTopo.tipSpacingMm !== undefined && cur.topoOpts.tipSpacingMm !== undefined &&
            Number(nextTopo.tipSpacingMm) < Number(cur.topoOpts.tipSpacingMm)) nextTopo.tipSpacingMm = cur.topoOpts.tipSpacingMm;
        await yieldToGc();
        let ev = evaluatePoseWithSupports(cur.pose, nextTopo, Math.min(64, screenTrials + 8), seed + 900 + (w + 1) * 73, false, "peel");
        ev.basinLabel = cur.basinLabel;
        ev.reinforceSteps = (cur.reinforceSteps || 0) + 1;
        ev.spacingLocked = Boolean(cur.spacingLocked);
        if (rocking && !isBetterCandidate(ev, cur)) {
          const fb = reinforceOrganizedOptions(cur.topoOpts, mode, (cur.reinforceSteps || 0) + 1);
          const fbTopo = { ...fb.topoOpts };
          if (Array.isArray(cur.topoOpts.antiRockBands)) fbTopo.antiRockBands = cur.topoOpts.antiRockBands;
          await yieldToGc();
          const fbEv = evaluatePoseWithSupports(cur.pose, fbTopo, Math.min(64, screenTrials + 8), seed + 900 + (w + 1) * 73, false, "peel");
          fbEv.basinLabel = cur.basinLabel;
          fbEv.reinforceSteps = (cur.reinforceSteps || 0) + 1;
          fbEv.spacingLocked = Boolean(cur.spacingLocked);
          if (isBetterCandidate(fbEv, ev)) { ev = fbEv; action += "; used stiffening instead"; }
        }
        const kept = isBetterCandidate(ev, cur);
        iterations.push({
          step: iterations.length + 1,
          stage: "pose_followup",
          basinLabel: cur.basinLabel,
          rotationDeg: cur.pose ? cur.pose.rotationDeg : { rx: 0, ry: 0, rz: 0 },
          overallPct: ev.summary.overallPct,
          minZPct: ev.summary.minZPct,
          worstZBand: ev.summary.worstZBand,
          dominantMode: ev.summary.worstMode,
          action: action + (kept ? "" : "; reverted"),
          supportVolumeMm3: Number(ev.volumeMm3.toFixed(0)),
        });
        if (!kept) break;
        cur = ev;
      }
      if (cur !== alt && isBetterCandidate(cur, bestOverall)) bestOverall = cur;
    }
  }

  // Blade fracture necks: once the tip necks and pillars have been stiffened, a remaining
  // neck-bending limit is often a notched blade whose thin fracture neck (0.16 mm) bends under
  // the peel load. Try a moderately wider blade fracture neck (still well under the web
  // thickness, so the V-notched teeth stay the break-off point) and keep it only if the winner
  // scores better on the unified score.
  if (supportEngine === "organized" && bestOverall && !bestOverall.summary.targetMet) {
    const source = bestOverall;
    const curNeck = Number(source.topoOpts.bladeNeckWidthMm ?? 0.16);
    const trialNeck = Math.min(0.26, Number((curNeck + 0.08).toFixed(2)));
    if (trialNeck > curNeck + 1e-6) {
      report(82, "Stage 3b: checking wider blade fracture neck (" + trialNeck.toFixed(2) + " mm)...", { bestPct: bestOverall?.summary?.overallPct });
      await yieldToGc();
      const ev = evaluatePoseWithSupports(source.pose, { ...source.topoOpts, bladeNeckWidthMm: trialNeck }, Math.min(64, screenTrials + 8), seed + 900 + 3 * 73, false, "peel");
      ev.basinLabel = source.basinLabel;
      ev.reinforceSteps = source.reinforceSteps || 0;
      ev.spacingLocked = Boolean(source.spacingLocked);
      const kept = isBetterCandidate(ev, source);
      iterations.push({
        step: iterations.length + 1,
        stage: "blade_neck",
        basinLabel: source.basinLabel,
        rotationDeg: source.pose ? source.pose.rotationDeg : { rx: 0, ry: 0, rz: 0 },
        overallPct: ev.summary.overallPct,
        minZPct: ev.summary.minZPct,
        worstZBand: ev.summary.worstZBand,
        dominantMode: ev.summary.worstMode,
        action: "Tried wider blade fracture neck " + trialNeck.toFixed(2) + " mm for Neck buckle" + (kept ? "" : "; reverted to winner"),
        supportVolumeMm3: Number(ev.volumeMm3.toFixed(0)),
      });
      if (kept) bestOverall = ev;
    }
  }

  // Optional Auto Light check: once a real-MC result shows Light clearly far below the Balanced
  // result that already passed, Light cannot be chosen, so stop spending time on it.
  const lightCheckRefPct = Number(input.__lightCheckReferencePct);
  const lightCheckClearlyLosing = (summary) => Number.isFinite(lightCheckRefPct) && summary && !summary.proxy &&
    (Number(summary.overallPct) < 50 || Number(summary.overallPct) < lightCheckRefPct - 20);

  // ---------------------------------------------------------------- Stage 3c: Fast Real-MC Finalist Re-ranking
  // Re-rank the top diverse finalists using real Monte Carlo (not the peel stand-in), stopping
  // immediately if the #1 finalist already hits target confidence.
  if (supportEngine === "organized" && bestOverall && bestOverall.summary && bestOverall.summary.proxy) {
    const mcCheckTrials = isLowMemoryDevice() ? 20 : 24;
    const pool = [bestOverall, ...screened.filter((c) => c && c !== bestOverall)];
    const byMinZ = screened.slice().sort((a, b) => (b.summary.minZProb - a.summary.minZProb) || (proxyRankProb(b.summary) - proxyRankProb(a.summary)));
    const byGeoMean = screened.slice().sort((a, b) => (proxyRankProb(b.summary) - proxyRankProb(a.summary)) || (b.summary.minZProb - a.summary.minZProb));
    const byQual = screened.slice().sort((a, b) => basinQuality(b) - basinQuality(a));
    const pickOrder = [bestOverall, byMinZ[0], byGeoMean[0], byQual[0], ...pool].filter(Boolean);
    const finalists = [];
    for (const cand of pickOrder) {
      if (finalists.length >= 2) break;
      const rot = cand.pose ? cand.pose.rotationDeg : { rx: 0, ry: 0, rz: 0 };
      const dup = finalists.some((f) => {
        const fr = f.pose ? f.pose.rotationDeg : { rx: 0, ry: 0, rz: 0 };
        return orientationDistanceDeg(fr, rot) < 10.0;
      });
      if (!dup) finalists.push(cand);
    }
    // When the #1 finalist already has a non-STOP gate and a strong peel proxy (>= 0.65) with no
    // viable distinct-orientation challenger (>= 0.15), go straight to Stage 4's full-trial MC
    // verification instead of regenerating the same support mesh twice.
    const hasViableAlt = finalists.length > 1 && finalists[1].summary.overallProb >= 0.15;
    const topIsStop = finalists.length > 0 && String(finalists[0].gateVerdict || "").toUpperCase() === "STOP";
    const skipStage3c = finalists.length > 0 && !hasViableAlt && !topIsStop && finalists[0].summary.overallProb >= 0.65;
    let bestMc = null;
    for (let fi = 0; !skipStage3c && fi < finalists.length; fi++) {
      const f = finalists[fi];
      if (bestMc && ((bestMc.summary.overallProb >= 0.50 && f.summary.overallProb < 0.15) || (bestMc.summary.overallProb >= 0.10 && f.summary.overallProb < 0.05))) continue;
      report(82 + Math.round((fi / Math.max(1, finalists.length)) * 5), "Stage 3c: real MC check on finalist " + (fi + 1) + "/" + finalists.length + " (" + (f.basinLabel || "pose") + ")...");
      await yieldToGc();
      const ev = evaluatePoseWithSupports(f.pose, f.topoOpts, mcCheckTrials, seed + 6100 + fi * 197, false, "mc");
      ev.basinLabel = f.basinLabel;
      ev.reinforceSteps = f.reinforceSteps || 0;
      ev.spacingLocked = Boolean(f.spacingLocked);
      iterations.push({
        step: iterations.length + 1,
        stage: "mc_finalist",
        basinLabel: ev.basinLabel,
        rotationDeg: ev.pose ? ev.pose.rotationDeg : { rx: 0, ry: 0, rz: 0 },
        overallPct: ev.summary.overallPct,
        minZPct: ev.summary.minZPct,
        worstZBand: ev.summary.worstZBand,
        dominantMode: ev.summary.worstMode,
        action: "Real MC finalist check (" + mcCheckTrials + " trials; peel proxy was " + f.summary.overallPct + "%)",
        supportVolumeMm3: Number(ev.volumeMm3.toFixed(0)),
      });
      if (!bestMc) {
        bestMc = ev;
      } else {
        const bestStop = String(bestMc.gateVerdict || "").toUpperCase() === "STOP";
        const evStop = String(ev.gateVerdict || "").toUpperCase() === "STOP";
        if (bestStop && !evStop && ev.summary.overallProb >= Math.max(0.50, bestMc.summary.overallProb - 0.05)) {
          bestMc = ev;
        } else if (!bestStop && evStop && bestMc.summary.overallProb >= Math.max(0.50, ev.summary.overallProb - 0.05)) {
          // Keep the non-STOP finalist when confidence is close.
        } else if (isBetterCandidate(ev, bestMc)) {
          bestMc = ev;
        }
      }
      // Fast exit: if the #1 finalist already meets target cleanly (without a STOP gate), skip extra checks.
      const bestGateStop = String(bestMc.gateVerdict || "").toUpperCase() === "STOP";
      if (fi === 0 && bestMc.summary.targetMet && !bestGateStop) break;
    }
    // If real MC winner still misses target, allow up to 2 reversible steps driven by real MC worstMode.
    // Skip redundant raft-only churn when already within 4 pts of target on base_adhesion (Stage 4
    // resolves 40-trial sampling noise at full trial count).
    const skipBaseNoiseReinforce = bestMc &&
      String(bestMc.gateVerdict || "").toUpperCase() !== "STOP" &&
      bestMc.summary.worstMode === "base_adhesion" &&
      bestMc.summary.overallProb >= targetConfidence - 0.04;
    const lightCheckLostAtFinalists = Boolean(bestMc && lightCheckClearlyLosing(bestMc.summary));
    if (bestMc && !bestMc.summary.targetMet && !skipBaseNoiseReinforce && !lightCheckLostAtFinalists) {
      for (let mr = 0; mr < 1 && !bestMc.summary.targetMet; mr++) {
        const mode = bestMc.summary.worstMode;
        if (!mode || mode === "none") break;
        const { topoOpts: nextTopo, action } = reinforceOrganizedOptions(bestMc.topoOpts, mode, (bestMc.reinforceSteps || 0) + 1);
        if (bestMc.spacingLocked && nextTopo.tipSpacingMm !== undefined && bestMc.topoOpts.tipSpacingMm !== undefined &&
            Number(nextTopo.tipSpacingMm) < Number(bestMc.topoOpts.tipSpacingMm)) {
          nextTopo.tipSpacingMm = bestMc.topoOpts.tipSpacingMm;
        }
        await yieldToGc();
        const ev = evaluatePoseWithSupports(bestMc.pose, nextTopo, mcCheckTrials, seed + 6700 + mr * 89, false, "mc");
        ev.basinLabel = bestMc.basinLabel;
        ev.reinforceSteps = (bestMc.reinforceSteps || 0) + 1;
        ev.spacingLocked = Boolean(bestMc.spacingLocked);
        const kept = isBetterCandidate(ev, bestMc);
        iterations.push({
          step: iterations.length + 1,
          stage: "mc_reinforce",
          basinLabel: ev.basinLabel,
          rotationDeg: ev.pose ? ev.pose.rotationDeg : { rx: 0, ry: 0, rz: 0 },
          overallPct: ev.summary.overallPct,
          minZPct: ev.summary.minZPct,
          worstZBand: ev.summary.worstZBand,
          dominantMode: ev.summary.worstMode,
          action: "MC-driven reinforce: " + action + (kept ? "" : "; reverted"),
          supportVolumeMm3: Number(ev.volumeMm3.toFixed(0)),
        });
        if (!kept) break;
        bestMc = ev;
      }
    }
    if (bestMc) bestOverall = bestMc;
  }

  // ---------------------------------------------------------------- Stage 4: Final High-Trial Verification + Slice Island Closure
  // During Auto density's initial Balanced probe, if the candidate is clearly below target
  // (< target - 0.15), run a fast 48-trial verification since Auto will escalate to Heavy.
  // If Balanced still ends up winning (or unexpectedly clears target), optimizeToTargetConfidence
  // re-runs full finalTrials MC on the winning mesh before returning.
  const skipLightCheckStage4 = Boolean(
    bestOverall && bestOverall.summary && !bestOverall.summary.proxy &&
    lightCheckClearlyLosing(bestOverall.summary)
  );
  const stage4FastProbe = Boolean(
    input.__allowFastStage4Probe &&
    bestOverall &&
    bestOverall.summary &&
    bestOverall.summary.overallProb < targetConfidence - 0.15
  );
  let stage4Trials = 0;
  let verified;
  let verifiedTopoOpts;
  let screeningWinnerSummary;
  let antiRock = null;
  if (skipLightCheckStage4) {
    // Light already lost on the real-MC finalist check; keep that real-MC result and skip the
    // full verification, island closure and anti-rocking passes.
    verified = bestOverall;
    if (!verified.sup) {
      // Screening and finalist checks drop the support mesh to save memory; rebuild the
      // full-quality mesh once (no Monte Carlo) so the losing Light result stays complete.
      const posedPositions = bestOverall.pose
        ? transformPartPositions(basePositions, {
            rotationDeg: bestOverall.pose.rotationDeg,
            offsetMm: bestOverall.pose.offsetMm,
            absoluteZ: true,
          })
        : currentWorldPositions;
      let sup;
      if (supportEngine === "organized") {
        sup = generateSupports({ positions: posedPositions, tags: faceTags }, { ...bestOverall.topoOpts, cylinderSides: 10, closeResidualIslands: true });
        sup.gate = runClearanceGate({ positions: posedPositions, tags: faceTags }, sup, { plateBounds: pbCopy });
      } else {
        sup = optimizeSupports({ positions: posedPositions, faceTags }, { ...bestOverall.topoOpts, cylinderSides: 10, maxIterations: 6 });
      }
      verified = { ...bestOverall, sup };
    }
    verifiedTopoOpts = { ...bestOverall.topoOpts };
    screeningWinnerSummary = bestOverall.summary;
    verified.basinLabel = verified.basinLabel || bestOverall.basinLabel;
  } else {
    stage4Trials = stage4FastProbe ? Math.min(finalTrials, 48) : finalTrials;
    report(88, "Stage 4: running " + stage4Trials + "-trial verification on winning solution...");
    verifiedTopoOpts = { ...bestOverall.topoOpts };
    await yieldToGc();
    verified = evaluatePoseWithSupports(
      bestOverall.pose,
      verifiedTopoOpts,
      stage4Trials,
      seed + 7777,
      true
    );
    screeningWinnerSummary = bestOverall.summary;
    // Keep the best-scored candidate through the final-check passes: island seeding and later
    // passes must not replace a better verified candidate with a worse one.
    const scoreKey = (c) => c.summary;
    const isWorseScore = (cand, ref) => {
      const a = scoreKey(cand), b = scoreKey(ref);
      if (a.minZProb < b.minZProb - 0.005) return true;
      if (a.minZProb > b.minZProb + 0.005) return false;
      return a.overallProb < b.overallProb - 0.005;
    };
    let bestVerified = verified;
    const keepIfNotWorse = (cand) => {
      if (isWorseScore(cand, bestVerified)) return false;
      bestVerified = cand;
      return true;
    };
    // Catch any residual above-plate slice islands (including tiny 0.02 mm2 overhangs) and seed support tips for them
    const verifiedPartPos = bestOverall.pose
      ? transformPartPositions(basePositions, {
          rotationDeg: bestOverall.pose.rotationDeg,
          offsetMm: bestOverall.pose.offsetMm,
          absoluteZ: true,
        })
      : currentWorldPositions;
    const accumSeeds = Array.isArray(verifiedTopoOpts.seedIslands) ? verifiedTopoOpts.seedIslands.slice() : [];
    for (let fixPass = 0; fixPass < 2; fixPass++) {
      const supPos = verified.sup?.positions;
      if (!supPos || !supPos.length) break;
      let floating = verified.sup?.islandClosureReport?.finalFloatingIslands;
      if (!Array.isArray(floating)) {
        const combined = new Float32Array(verifiedPartPos.length + supPos.length);
        combined.set(verifiedPartPos, 0);
        combined.set(supPos, verifiedPartPos.length);
        const sl = sliceMesh(combined, 0.05);
        floating = (sl.islandList || []).filter((isl) => !isl.on_plate && isl.z >= 1.2);
      }
      if (!floating.length) break;
      let added = 0;
      for (let i = 0; i < floating.length; i++) {
        const f = floating[i];
        if (accumSeeds.every((sd) => Math.hypot(sd.x - f.x, sd.y - f.y, sd.z - f.z) > 0.55)) {
          accumSeeds.push({ x: f.x, y: f.y, z: f.z });
          added++;
        }
      }
      if (!added) break;
      verifiedTopoOpts = { ...verifiedTopoOpts, seedIslands: accumSeeds.slice() };
      await yieldToGc();
      verified = evaluatePoseWithSupports(
        bestOverall.pose,
        verifiedTopoOpts,
        stage4Trials,
        seed + 7777,
        true
      );
      verified.basinLabel = bestOverall.basinLabel;
      if (!keepIfNotWorse(verified)) {
        verified = bestVerified;
        verifiedTopoOpts = { ...bestVerified.topoOpts };
      }
    }
    verified.basinLabel = bestOverall.basinLabel;
    // Anti-rocking pass: when the verified winner is limited by hinge rocking, neck thickening does
    // not help (rocking depends on the XY spread and load eccentricity of the attached contacts).
    // Add stabilizer outrigger tips at or below each rocking band and keep the result only if the
    // weakest-band confidence or the peel margin improves.
    const lightCheckLostAtStage4 = Boolean(stage4FastProbe && lightCheckClearlyLosing(verified.summary));
    if (supportEngine === "organized" && verified.summary && !verified.summary.targetMet && !lightCheckLostAtStage4) {
      try {
        const peelOf = (sup) => runPeelJob({
          part: verifiedPartPos,
          supports: sup.positions,
          contacts: sup.peelContacts,
          vat: vat || {},
          resin: {},
          options: { includeFields: false },
        });
        const peel0 = peelOf(verified.sup);
        const rockLayers = (peel0.timeline || []).filter((l) => l.dominantMode === "hinge_rocking" || l.dominantMode === "hinge_rock" || (Number(l.rockingMargin) < 1.5 && Number(l.rockingMargin) <= Number(l.minMargin) + 0.05));
        const worstIsRock = verified.summary.worstMode === "hinge_rocking" || verified.summary.worstMode === "hinge_rock";
        if (rockLayers.length && worstIsRock) {
          rockLayers.sort((a, b) => Number(a.rockingMargin) - Number(b.rockingMargin));
          const bands = [];
          for (const l of rockLayers) {
            if (bands.length >= 3) break;
            if (bands.some((b) => Math.abs(b.zMaxMm - l.zMm) < 6)) continue;
            bands.push({ zMinMm: 0, zMaxMm: Number(l.zMm.toFixed(2)) });
          }
          await yieldToGc();
          const ev = evaluatePoseWithSupports(
            bestOverall.pose,
            { ...verifiedTopoOpts, antiRockBands: bands },
            stage4Trials,
            seed + 7777,
            true
          );
          const peel1 = peelOf(ev.sup);
          const added = ev.sup?.stats?.antiRockOutriggers?.addedTips || 0;
          const better = added > 0 && (
            ev.summary.minZProb > verified.summary.minZProb + 0.005 ||
            (ev.summary.minZProb >= verified.summary.minZProb - 0.005 && ev.summary.overallProb > verified.summary.overallProb + 0.005) ||
            (ev.summary.minZProb >= verified.summary.minZProb - 0.005 && ev.summary.overallProb >= verified.summary.overallProb - 0.005 && Number(peel1.minMargin) > Number(peel0.minMargin) + 0.02)
          );
          antiRock = {
            bands,
            addedTips: added,
            kept: better,
            before: { minZPct: verified.summary.minZPct, overallPct: verified.summary.overallPct, minMargin: Number(Number(peel0.minMargin).toFixed(3)) },
            after: { minZPct: ev.summary.minZPct, overallPct: ev.summary.overallPct, minMargin: Number(Number(peel1.minMargin).toFixed(3)) },
          };
          iterations.push({
            step: iterations.length + 1,
            stage: "anti_rock",
            basinLabel: verified.basinLabel,
            rotationDeg: bestOverall.pose ? bestOverall.pose.rotationDeg : { rx: 0, ry: 0, rz: 0 },
            overallPct: ev.summary.overallPct,
            minZPct: ev.summary.minZPct,
            worstZBand: ev.summary.worstZBand,
            dominantMode: ev.summary.worstMode,
            action: (better ? "Kept" : "Tried") + " anti-rocking outriggers (" + added + " stabilizer tips)",
            supportVolumeMm3: Number(ev.volumeMm3.toFixed(0)),
          });
          if (better && !isWorseScore(ev, bestVerified)) {
            ev.basinLabel = verified.basinLabel;
            verified = ev;
            bestVerified = ev;
            verifiedTopoOpts = { ...verifiedTopoOpts, antiRockBands: bands };
          } else if (better) {
            antiRock.kept = false;
            antiRock.rejectedForScore = true;
          }
        }
      } catch (e) {
        antiRock = { error: String(e && e.message || e) };
      }
    }

    if (isWorseScore(verified, bestVerified)) verified = bestVerified;
    verified.basinLabel = verified.basinLabel || bestOverall.basinLabel;

    // Blade-only lean pass: when the verified winner already meets target confidence with a PASS
    // clearance gate, test suppressing secondary Pass 2 overhang tips (keeping Pass 1a/1b true
    // islands and slice island closure) on the winning pose AND (when orientation changes are
    // allowed) up to 3 promising distinct corner-first poses from screening. Prefer the leanest
    // passing pose (fewest tips, lowest support resin, PASS gate, 0 floating islands).
    const hasGroundedBlade = Boolean(
      supportEngine === "organized" &&
      Array.isArray(verified.sup?.blades) &&
      verified.sup.blades.some((bl) => bl && (bl.feedMode === "raft" || bl.undersideButtress))
    );
    const curTips = Number(verified.sup?.stats?.tipCount || 0);
    const curVol = verified.volumeMm3 > 0 ? verified.volumeMm3 : supportMeshVolumeMm3(verified.sup?.positions);
    if (
      supportEngine === "organized" &&
      curTips > 0 &&
      verified.summary?.targetMet &&
      String(verified.gateVerdict || verified.sup?.gate?.verdict || "").toUpperCase() === "PASS" &&
      !verifiedTopoOpts.bladeOnly
    ) {
      try {
        const leanCandidates = [];
        if (hasGroundedBlade) {
          leanCandidates.push({ pose: bestOverall.pose, basinLabel: verified.basinLabel, topoOpts: verifiedTopoOpts });
        }
        if (allowOrientationChange !== false && Array.isArray(screened) && screened.length) {
          const cornerPool = screened
            .filter((c) => c && c.pose && !c.edgeStart && !c.faceStart &&
              String(c.gateVerdict || "").toUpperCase() !== "STOP" &&
              (c.summary?.overallProb ?? 0) >= Math.max(0.50, targetConfidence - 0.12))
            .slice()
            .sort((a, b) => (a.volumeMm3 - b.volumeMm3) || ((b.summary?.overallProb ?? 0) - (a.summary?.overallProb ?? 0)));
          for (const c of cornerPool) {
            if (leanCandidates.length >= 6) break;
            const rot = c.pose.rotationDeg || { rx: 0, ry: 0, rz: 0 };
            const dup = leanCandidates.some((k) => {
              const kr = k.pose?.rotationDeg || { rx: 0, ry: 0, rz: 0 };
              return orientationDistanceDeg(kr, rot) < 12.0;
            });
            if (!dup) leanCandidates.push({ pose: c.pose, basinLabel: c.basinLabel || "corner-lean", topoOpts: c.topoOpts || verifiedTopoOpts });
          }
        }
        // Fast peel-proxy screen across the small candidate set, then run ONE full Stage 4 MC
        // verification on the leanest passing grounded-blade candidate.
        let bestLeanProxy = null;
        for (let li = 0; li < leanCandidates.length; li++) {
          const lc = leanCandidates[li];
          const evP = evaluatePoseWithSupports(
            lc.pose,
            { ...lc.topoOpts, bladeOnly: true },
            24,
            seed + 7700 + li * 37,
            false,
            "peel"
          );
          const pGrounded = Boolean(evP.hasGroundedBlade || (Array.isArray(evP.sup?.blades) && evP.sup.blades.some((bl) => bl && (bl.feedMode === "raft" || bl.undersideButtress))));
          if (!pGrounded) continue;
          const pGate = String(evP.gateVerdict || evP.sup?.gate?.verdict || "").toUpperCase();
          if (pGate === "STOP") continue;
          if ((evP.summary?.overallProb ?? 0) < targetConfidence - 0.05) continue;
          const pTips = Number.isFinite(evP.tipCount) ? evP.tipCount : Number(evP.sup?.stats?.tipCount ?? 999);
          const pVol = evP.volumeMm3 > 0 ? evP.volumeMm3 : supportMeshVolumeMm3(evP.sup?.positions);
          const cand = { lc, pTips, pVol, pGate, pProb: evP.summary?.overallProb ?? 0 };
          if (!bestLeanProxy ||
              (cand.pGate === "PASS" && bestLeanProxy.pGate !== "PASS") ||
              (cand.pGate === bestLeanProxy.pGate && (cand.pTips < bestLeanProxy.pTips || (cand.pTips === bestLeanProxy.pTips && cand.pVol < bestLeanProxy.pVol)))) {
            bestLeanProxy = cand;
          }
        }
        if (bestLeanProxy) {
          const pick = bestLeanProxy.lc;
          await yieldToGc();
          const evLean = evaluatePoseWithSupports(
            pick.pose,
            { ...pick.topoOpts, bladeOnly: true },
            stage4Trials,
            seed + 7777,
            true
          );
          const leanPartPos = pick.pose
            ? transformPartPositions(basePositions, { rotationDeg: pick.pose.rotationDeg, offsetMm: pick.pose.offsetMm, absoluteZ: true })
            : verifiedPartPos;
          const leanSupPos = evLean.sup?.positions;
          let leanFloating = evLean.sup?.islandClosureReport?.finalFloatingIslands;
          if (!Array.isArray(leanFloating) && leanSupPos && leanSupPos.length) {
            const combined = new Float32Array(leanPartPos.length + leanSupPos.length);
            combined.set(leanPartPos, 0);
            combined.set(leanSupPos, leanPartPos.length);
            const sl = sliceMesh(combined, 0.05);
            leanFloating = (sl.islandList || []).filter((isl) => !isl.on_plate && isl.z >= 1.2);
          }
          const leanIslands = Array.isArray(leanFloating) ? leanFloating.length : 999;
          const leanTips = Number(evLean.sup?.stats?.tipCount || 0);
          const leanVol = evLean.volumeMm3 > 0 ? evLean.volumeMm3 : supportMeshVolumeMm3(evLean.sup?.positions);
          const leanOk = Boolean(
            evLean.summary?.targetMet &&
            String(evLean.gateVerdict || evLean.sup?.gate?.verdict || "").toUpperCase() === "PASS" &&
            leanIslands === 0 &&
            leanTips <= curTips &&
            leanVol < curVol * 0.95 &&
            (leanTips < curTips || leanVol < curVol * 0.88) &&
            evLean.summary.overallProb >= Math.max(targetConfidence, verified.summary.overallProb - 0.06)
          );
          iterations.push({
            step: iterations.length + 1,
            stage: "blade_only_lean",
            basinLabel: pick.basinLabel || verified.basinLabel,
            rotationDeg: pick.pose ? pick.pose.rotationDeg : { rx: 0, ry: 0, rz: 0 },
            overallPct: evLean.summary.overallPct,
            minZPct: evLean.summary.minZPct,
            worstZBand: evLean.summary.worstZBand,
            dominantMode: evLean.summary.worstMode,
            action: (leanOk ? "Kept" : "Tried") + " blade-only lean pass (" + curTips + "->" + leanTips + " tips, " + Math.round(curVol) + "->" + Math.round(leanVol) + " mm3, screened " + leanCandidates.length + " poses)",
            supportVolumeMm3: Number(leanVol.toFixed(0)),
          });
          if (leanOk) {
            evLean.basinLabel = pick.basinLabel || verified.basinLabel;
            verified = evLean;
            bestVerified = evLean;
            verifiedTopoOpts = { ...pick.topoOpts, bladeOnly: true };
          }
        }
      } catch (_) {}
    }

  }

  // ---------------------------------------------------------------- Face-angle report and deferred pass
  // Record how the winning pose sits against the printer's preferred face angle. The pass that may
  // swap in a pose with less shallow large-face area runs once per solve, after automatic density
  // selection has picked the winner (see applyFaceAnglePass), so it never repeats per density.
  let faceAngle = null;
  let faceAnglePass = null;
  const preferredFaceAngle = resolvePreferredFaceAngle(input);
  if (preferredFaceAngle !== null && verified && verified.pose) {
    try {
      const faEval = createFaceAngleEvaluator(basePositions, preferredFaceAngle);
      const rotOf = (c) => (c && c.pose && !c.pose.keepCurrent ? c.pose.rotationDeg : { rx: 0, ry: 0, rz: 0 });
      const reportOf = (fa, extra) => ({
        preferredDeg: Number(preferredFaceAngle.toFixed(1)),
        minLargeFaceAngleDeg: Number(fa.minLargeFaceAngleDeg.toFixed(1)),
        shallowFraction: Number(fa.shallowFraction.toFixed(3)),
        changed: false,
        ...(extra || {}),
      });
      faceAngle = reportOf(faEval.evaluate(rotOf(verified)));
      faceAnglePass = async () => {
        const winFa = faEval.evaluate(rotOf(verified));
        const rotBefore = rotOf(verified);
        faceAngle = reportOf(winFa);
        if (!allowOrientationChange || !(winFa.cost > 0.005) || supportEngine !== "organized") return { verified, verifiedTopoOpts, faceAngle };
        const winCornerFirst = !(verified.edgeStart || verified.faceStart);
        const winOverall = Number(verified.summary?.overallProb ?? 0);
        const winGate = gateRank(verified.gateVerdict || verified.sup?.gate?.verdict);
        // Replacement guards. A pose with less shallow face area is only taken when it keeps the
        // existing confidence, gate, island and corner-first checks and does not give up much
        // support strength: the capability ratio must not leave the healthy band (3.0x and up),
        // and below that band it may drop only a little; support resin must not grow much; and a
        // clean blade-supported pose (grounded blade, at most 2 tips) must not turn into a
        // tip-supported or cluttered one.
        const CAP_HEALTHY = 3.0;
        const CAP_MAX_DROP_ABS = 0.15;
        const CAP_MAX_DROP_FRAC = 0.10;
        const RESIN_MAX_GROWTH = 0.15;
        const CLEAN_BLADE_MAX_TIPS = 2;
        const SMALL_GAIN_DEG = 8;
        const capOf = (c) => {
          const v = Number(c?.summary?.minMargin);
          return Number.isFinite(v) ? v : null;
        };
        const volOf = (c) => {
          const v = Number(c?.volumeMm3);
          if (Number.isFinite(v) && v > 0) return v;
          return c?.sup?.positions ? supportMeshVolumeMm3(c.sup.positions) : null;
        };
        const winCap = capOf(verified);
        const winVol = volOf(verified);
        const winTips = Number(verified.tipCount ?? verified.sup?.stats?.tipCount ?? 0);
        const winBlades = Array.isArray(verified.sup?.blades) ? verified.sup.blades.length : 0;
        const winCleanBlade = Boolean(verified.hasGroundedBlade) && winTips <= CLEAN_BLADE_MAX_TIPS;
        const strengthIssue = (c) => {
          const cap = capOf(c);
          if (winCap !== null && cap !== null) {
            if (winCap >= CAP_HEALTHY && cap < CAP_HEALTHY) return "capability ratio would drop out of the healthy band";
            if (cap < CAP_HEALTHY && (cap < winCap - CAP_MAX_DROP_ABS || cap < winCap * (1 - CAP_MAX_DROP_FRAC))) return "capability ratio would drop";
          }
          const vol = volOf(c);
          if (winVol && vol && vol > winVol * (1 + RESIN_MAX_GROWTH)) return "support resin would grow too much";
          const tips = Number(c.tipCount ?? 0);
          if (winCleanBlade && (!c.hasGroundedBlade || tips > CLEAN_BLADE_MAX_TIPS)) return "clean blade-supported pose would be given up";
          if (Array.isArray(c.sup?.blades) && winBlades > 0 && c.sup.blades.length === 0 && tips > winTips) return "blade support would be given up for tips";
          if (tips > winTips + Math.max(3, Math.ceil(0.25 * winTips))) return "supports would get more cluttered";
          return null;
        };
        const screenOk = (c) => {
          if (!c || c === verified || !c.summary) return false;
          const fa = faEval.evaluate(rotOf(c));
          if (!(fa.cost < winFa.cost - 0.01)) return false;
          if (winCornerFirst && (c.edgeStart || c.faceStart)) return false;
          // Screening confidence is a coarse proxy, so only skip candidates that are clearly weak here;
          // the full-quality re-check below decides.
          if (Number(c.summary.overallProb ?? 0) < Math.min(winOverall, targetConfidence) - 0.10) return false;
          if (gateRank(c.gateVerdict) < winGate) return false;
          if (Number.isFinite(c.islands) && Number.isFinite(verified.islands) && c.islands > verified.islands) return false;
          return true;
        };
        const rejected = [];
        const fullChecked = new Set();
        let fullChecks = 0;
        const MAX_FULL_CHECKS = 4;
        // Small rotations may use at most this many full checks, so the wider search keeps some.
        const MAX_SMALL_FULL_CHECKS = 2;
        const accepted = [];
        // Full-quality re-check of candidates in order; records every acceptable candidate.
        const tryFull = async (list, stageLabel, limit = MAX_FULL_CHECKS) => {
          for (const cand of list) {
            if (fullChecks >= Math.min(MAX_FULL_CHECKS, limit)) break;
            if (fullChecked.has(cand)) continue;
            fullChecked.add(cand);
            const issue = strengthIssue(cand);
            if (issue) { rejected.push(issue); continue; }
            fullChecks++;
            await yieldToGc();
            const evFa = evaluatePoseWithSupports(cand.pose, { ...(cand.topoOpts || verifiedTopoOpts || {}) }, Math.max(48, stage4Trials || finalTrials), seed + 8881, true);
            const evOverall = Number(evFa?.summary?.overallProb ?? 0);
            const evGate = gateRank(evFa?.gateVerdict || evFa?.sup?.gate?.verdict);
            const evIslands = evFa?.islands;
            let why = null;
            if (!(evFa && evFa.sup && evFa.sup.positions)) why = "no supports";
            else if (!(evOverall >= winOverall - 0.03 && (winOverall < targetConfidence || evOverall >= targetConfidence))) why = "confidence target";
            else if (!(evGate >= winGate)) why = "gate";
            else if (Number.isFinite(evIslands) && Number.isFinite(verified.islands) && evIslands > verified.islands) why = "islands";
            else why = strengthIssue(evFa);
            const candFa = faEval.evaluate(rotOf(cand));
            iterations.push({
              step: iterations.length + 1,
              stage: "face_angle",
              basinLabel: cand.basinLabel || cand.pose.label,
              rotationDeg: rotOf(cand),
              overallPct: evFa?.summary?.overallPct,
              minZPct: evFa?.summary?.minZPct,
              worstZBand: evFa?.summary?.worstZBand,
              dominantMode: evFa?.summary?.worstMode,
              action: (why ? "Tried" : "Kept") + " " + stageLabel + " (preferred " + preferredFaceAngle.toFixed(1) + " deg, lowest large face " +
                winFa.minLargeFaceAngleDeg.toFixed(1) + " -> " + candFa.minLargeFaceAngleDeg.toFixed(1) + " deg)" + (why ? "; not kept: " + why : ""),
              supportVolumeMm3: Number((evFa?.volumeMm3 || 0).toFixed(0)),
            });
            if (!why) accepted.push({ evFa, cand, candFa, kind: stageLabel.startsWith("small") ? "small_rotation" : "wide_search" });
            else rejected.push(why);
          }
          return null;
        };
        const accept = (hit, kind) => {
          hit.evFa.basinLabel = hit.cand.basinLabel || hit.cand.pose.label;
          faceAngle = reportOf(faEval.evaluate(rotOf(hit.evFa)), { changed: true, previousRotationDeg: { ...rotBefore }, replacement: kind });
          return { verified: hit.evFa, verifiedTopoOpts: { ...(hit.cand.topoOpts || verifiedTopoOpts || {}) }, faceAngle };
        };

        // Place new face-angle candidates the way the winning pose is placed on the plate.
        // Auto-Pose corner placements and the corner placement used here can sit a few mm apart
        // on the plate, and the peel result depends on where the part sits, so a candidate placed
        // differently from the winner is not compared fairly. Shift each new candidate so its
        // footprint meets the same plate corner (or plate center) as the winner's footprint.
        const winPoseForPlace = verified.pose && !verified.pose.keepCurrent ? verified.pose : null;
        const winPosLabel = String((winPoseForPlace && winPoseForPlace.posLabel) || "");
        const placeCorner = /^(front|back)-(left|right)$/.test(winPosLabel) ? winPosLabel : "front-left";
        const winPlaceZ = Number(winPoseForPlace && winPoseForPlace.offsetMm ? winPoseForPlace.offsetMm.z : NaN);
        const placedBoundsOf = (pose) => boundsOf(transformPartPositions(basePositions, {
          rotationDeg: pose.rotationDeg, offsetMm: pose.offsetMm, absoluteZ: true,
        }));
        const winPlacedBounds = winPoseForPlace ? placedBoundsOf(winPoseForPlace) : null;
        const placeFaceAngleCandidate = (rot) => {
          const p = cornerPlacementForOrientation(basePositions, origBounds, rot, plateBounds, placeCorner, Number.isFinite(winPlaceZ) ? winPlaceZ : 6.0);
          if (!p || !winPlacedBounds) return p;
          const cb = placedBoundsOf(p);
          let dx = 0, dy = 0;
          if (winPosLabel === "center" || winPosLabel === "current" || !winPosLabel) {
            dx = winPlacedBounds.cx - cb.cx;
            dy = winPlacedBounds.cy - cb.cy;
          } else {
            dx = placeCorner.endsWith("left") ? winPlacedBounds.minX - cb.minX : winPlacedBounds.maxX - cb.maxX;
            if (placeCorner.startsWith("front")) dy = winPlacedBounds.minY - cb.minY;
            else if (placeCorner.startsWith("back")) dy = winPlacedBounds.maxY - cb.maxY;
            else dy = winPlacedBounds.cy - cb.cy;
            if (winPosLabel.endsWith("edge")) dx = winPlacedBounds.cx - cb.cx;
          }
          if (Math.abs(dx) < 0.005 && Math.abs(dy) < 0.005) return p;
          return { ...p, offsetMm: { ...p.offsetMm, x: Number((p.offsetMm.x + dx).toFixed(2)), y: Number((p.offsetMm.y + dy).toFixed(2)) } };
        };

        // Step 1: small rotations of the winning pose (tilt only, up to 30 deg from it, 5 deg steps).
        // These keep the character of the chosen pose while lifting a shallow face.
        const winRz = Number(rotBefore.rz) || 0;
        const small = [];
        for (let dx = -30; dx <= 30; dx += 5) {
          for (let dy = -30; dy <= 30; dy += 5) {
            if (dx === 0 && dy === 0) continue;
            const rot = { rx: (Number(rotBefore.rx) || 0) + dx, ry: (Number(rotBefore.ry) || 0) + dy, rz: winRz };
            const fa = faEval.evaluate(rot);
            if (!(fa.cost < winFa.cost - 0.01)) continue;
            small.push({ rot, cost: fa.cost, dist: Math.hypot(dx, dy) });
          }
        }
        // Spread the screened candidates across tilt sizes so gentle tilts are tried too, not only
        // the lowest-penalty ones (which tend to be the largest tilts). Each tilt band (up to 10 deg,
        // 10 to 20 deg, 20 to 30 deg) offers its lowest-penalty candidate, and the candidate with the
        // best penalty reduction per degree of tilt is added as well.
        const bandOf = (d) => (d <= 10 + 1e-6 ? 0 : d <= 20 + 1e-6 ? 1 : 2);
        const byCost = (a, b) => (Math.abs(a.cost - b.cost) <= 0.005 ? a.dist - b.dist : a.cost - b.cost);
        const order = [];
        for (const band of [0, 1, 2]) {
          const inBand = small.filter((q) => bandOf(q.dist) === band).sort(byCost);
          if (inBand.length) order.push(inBand[0]);
        }
        const gainPerDeg = (q) => (winFa.cost - q.cost) / Math.max(5, q.dist);
        const efficient = small.slice().sort((a, b) => gainPerDeg(b) - gainPerDeg(a) || a.dist - b.dist)[0];
        if (efficient && !order.includes(efficient)) order.push(efficient);
        for (const q of small.slice().sort(byCost)) if (!order.includes(q)) order.push(q);
        const smallPicked = [];
        for (const pr of order) {
          if (smallPicked.length >= 4) break;
          if (smallPicked.some((q) => orientationDistanceDeg(q.rot, pr.rot) < 8)) continue;
          const pose = placeFaceAngleCandidate(pr.rot);
          if (!pose) continue;
          const posed = transformPartPositions(basePositions, { rotationDeg: pose.rotationDeg, offsetMm: pose.offsetMm, absoluteZ: true });
          const fp = bottomFootprint(posed);
          if (winCornerFirst && (fp.edge || fp.face)) continue;
          await yieldToGc();
          const ev = evaluatePoseWithSupports(pose, { ...baseTopoOpts }, screenTrials, seed + 8900 + smallPicked.length * 17, false, "peel");
          ev.basinLabel = "Face angle small rotation " + pr.rot.rx + "/" + pr.rot.ry + "/" + pr.rot.rz;
          ev.smallRotation = true;
          smallPicked.push({ ...pr, ev });
        }
        const smallList = smallPicked.map((q) => q.ev).filter(screenOk);
        // Keep the spread order (one candidate per tilt band, then the most efficient tilt).
        await tryFull(smallList, "small rotation for face angle", MAX_SMALL_FULL_CHECKS);

        // Step 2: the wider search (poses already evaluated during the solve plus a coarse tilt sweep).
        const pool = [];
        for (const c of evaluatedCandidates.concat(screened || [])) {
          if (!c || !c.pose || !c.summary) continue;
          if (pool.includes(c)) continue;
          pool.push(c);
        }
        // Coarse sweep over tilt only (rx, ry). Yaw (rz) turns the part about the vertical axis and
        // does not change any face angle, so each proposal keeps the winner's yaw.
        const proposals = [];
        const step = 10;
        for (let rx = -180; rx < 180; rx += step) {
          for (let ry = -90; ry <= 90; ry += step) {
            const rot = { rx, ry, rz: winRz };
            const fa = faEval.evaluate(rot);
            if (!(fa.cost < winFa.cost - 0.01)) continue;
            proposals.push({ rot, cost: fa.cost });
          }
        }
        proposals.sort((a, b) => a.cost - b.cost);
        const picked = [];
        for (const pr of proposals) {
          if (picked.length >= 3) break;
          if (pool.some((c) => c.pose && orientationDistanceDeg(rotOf(c), pr.rot) < 8)) continue;
          if (smallPicked.some((q) => orientationDistanceDeg(q.rot, pr.rot) < 8)) continue;
          if (picked.some((q) => orientationDistanceDeg(q, pr.rot) < 20)) continue;
          const pose = placeFaceAngleCandidate(pr.rot);
          if (!pose) continue;
          const posed = transformPartPositions(basePositions, { rotationDeg: pose.rotationDeg, offsetMm: pose.offsetMm, absoluteZ: true });
          const fp = bottomFootprint(posed);
          // A corner-first winner (keycaps, corner-down cases) is only replaced by another corner-first pose.
          if (winCornerFirst && (fp.edge || fp.face)) continue;
          picked.push(pr.rot);
          await yieldToGc();
          const ev = evaluatePoseWithSupports(pose, { ...baseTopoOpts }, screenTrials, seed + 8800 + picked.length * 17, false, "peel");
          ev.basinLabel = "Face angle " + pr.rot.rx + "/" + pr.rot.ry + "/" + pr.rot.rz;
          pool.push(ev);
        }
        const wideList = pool.filter((c) => !c.smallRotation && screenOk(c));
        wideList.sort((a, b) => {
          const ca = faEval.evaluate(rotOf(a)).cost, cb = faEval.evaluate(rotOf(b)).cost;
          if (Math.abs(ca - cb) > 1e-6) return ca - cb;
          return isBetterCandidate(a, b) ? -1 : 1;
        });
        await tryFull(wideList, "face-angle pose");
        if (accepted.length) {
          // Choose the best acceptable candidate instead of the first one that passes: lowest
          // shallow-face penalty first; near ties prefer the stronger, then the lighter, then the
          // one with fewer tips. A blade-only pose does not gain tips for a small angle gain.
          const tipsOf = (h) => Number(h.evFa.tipCount ?? h.evFa.sup?.stats?.tipCount ?? 0);
          const winBladeOnly = winBlades > 0 && winTips === 0;
          const pool2 = accepted.filter((h) => !(winBladeOnly && tipsOf(h) > 0 &&
            h.candFa.minLargeFaceAngleDeg < winFa.minLargeFaceAngleDeg + SMALL_GAIN_DEG &&
            accepted.some((g) => tipsOf(g) <= winTips)));
          const ranked = (pool2.length ? pool2 : accepted).slice().sort((a, b) => {
            const ca = a.candFa.cost, cb = b.candFa.cost;
            if (Math.abs(ca - cb) > 0.005) return ca - cb;
            const pa = capOf(a.evFa) ?? -Infinity, pb = capOf(b.evFa) ?? -Infinity;
            if (Math.abs(pa - pb) > 1e-6) return pb - pa;
            const va = volOf(a.evFa) ?? Infinity, vb = volOf(b.evFa) ?? Infinity;
            if (Math.abs(va - vb) > 1e-6) return va - vb;
            return tipsOf(a) - tipsOf(b);
          });
          const best = ranked[0];
          return accept(best, best.kind);
        }
        const triedAny = smallPicked.length > 0 || picked.length > 0 || rejected.length > 0 || fullChecked.size > 0;
        faceAngle = reportOf(winFa, {
          note: rejected.length
            ? "A pose with less shallow face area was tried but not kept (" + Array.from(new Set(rejected)).join("; ") + ")."
            : (triedAny ? "No other pose lowered the shallow-face penalty while keeping the existing checks." : "No other pose lowered the shallow-face penalty."),
        });
        return { verified, verifiedTopoOpts, faceAngle };
      };
    } catch (e) {
      faceAngle = { preferredDeg: Number(preferredFaceAngle.toFixed(1)), changed: false, error: String((e && e.message) || e) };
      faceAnglePass = null;
    }
  }

  const targetAchieved = verified.summary.targetMet;
  const bottleneck = targetAchieved ? null : diagnoseBottleneck(verified, targetConfidence, cal);
  const elapsedMs = Number((now() - t0).toFixed(1));
  report(100, targetAchieved ? "Target confidence achieved." : "Optimization complete.");

  return {
    targetAchieved,
    targetConfidence,
    targetPct: Math.round(targetConfidence * 100),
    allowOrientationChange,
    faceAngle,
    __faceAnglePass: faceAnglePass,
    winningPose: verified.pose || {
      label: "Current pose",
      posLabel: "current",
      rotationDeg: { rx: 0, ry: 0, rz: 0 },
      offsetMm: { x: 0, y: 0, z: Math.max(0, origBounds.minZ) },
      keepCurrent: true,
    },
    winningSupports: {
      positions: verified.sup.positions,
      triCount: verified.sup.triCount,
      stats: verified.sup.stats,
      optimization: verified.sup.optimization,
      gate: verified.sup.gate,
      printability: verified.sup.printability,
      peelContacts: verified.sup.peelContacts,
      dimples: verified.sup.dimples,
      skippedDimples: verified.sup.skippedDimples || [],
      bays: verified.sup.bays || [],
      bayAudit: verified.sup.bayAudit || null,
      bladeLinkage: verified.sup.bladeLinkage || null,
      blades: verified.sup.blades || [],
      bladeAudit: verified.sup.bladeAudit || null,
      dimpleAudit: verified.sup.dimpleAudit || null,
      touchupSnapshot: verified.sup.touchupSnapshot || null,
      mode: supportEngine,
    },
    monteCarlo: {
      ...verified.mc,
      source: input.source || "local-workers",
    },
    summary: verified.summary,
    screeningSummary: screeningWinnerSummary,
    evaluation: { gridStepMm: CONFIDENCE_GRID_STEP_MM, layerSampling: "peel" },
    tipSpacingMm: Number(verified.topoOpts?.tipSpacingMm ?? densityOpts.tipSpacingMm ?? null),
    antiRock,
    poseSearch,
    // Poses worth trying first at another support density: the winner, then the best screened poses.
    screenedPoses: [bestOverall, ...screened]
      .filter((c) => c && c.pose && !c.pose.keepCurrent)
      .map((c) => ({ label: c.basinLabel || c.pose.label, posLabel: c.pose.posLabel, rotationDeg: { ...c.pose.rotationDeg }, offsetMm: { ...c.pose.offsetMm } }))
      .filter((p, i, arr) => arr.findIndex((q) => orientationDistanceDeg(q.rotationDeg, p.rotationDeg) < 2.0) === i)
      .slice(0, 3),
    basinsExplored: screenCount,
    exploredOrientations: screened.map((s) => ({
      label: s.basinLabel,
      rotationDeg: s.pose ? s.pose.rotationDeg : { rx: 0, ry: 0, rz: 0 },
      overallPct: s.summary.overallPct,
      minZPct: s.summary.minZPct,
    })),
    iterations,
    earlyStopped,
    earlyStopReason,
    maxIterations,
    bottleneck,
    elapsedMs,
    stage4FastProbe,
    stage4TrialsUsed: stage4Trials,
    finalTrialsRequested: finalTrials,
    __reverifySeed: seed + 7777,
  };
}

// ---------------------------------------------------------------- Z-band support self-healing
/** Support mesh volume in mm^3 (signed tetrahedron sum). */
export function supportMeshVolumeMm3(positions) {
  if (!positions || positions.length < 9) return 0;
  let v = 0;
  for (let i = 0; i < positions.length; i += 9) {
    const ax = positions[i], ay = positions[i + 1], az = positions[i + 2];
    const bx = positions[i + 3], by = positions[i + 4], bz = positions[i + 5];
    const cx = positions[i + 6], cy = positions[i + 7], cz = positions[i + 8];
    v += ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
  }
  return Math.abs(v) / 6;
}

function bandKey(z0, z1) {
  return z0.toFixed(2) + "/" + z1.toFixed(2);
}

/**
 * Find failing or low-margin Z-bands from a unified Peel result timeline.
 * Layers under targetMargin are grouped into contiguous bands (each sampled layer +/- half step),
 * then expanded to cover contacts that are active at those layers.
 */
export function findWeakZBands(peel, targetMargin = 1.0, opts = {}) {
  const tl = Array.isArray(peel?.timeline) ? peel.timeline.slice().sort((a, b) => a.zMm - b.zMm) : [];
  if (!tl.length) return [];
  const step = tl.length > 1 ? Math.max(0.5, tl[1].zMm - tl[0].zMm) : 4;
  // Local bands: each weak sampled layer covers contacts born within about one and a half
  // sample steps below it (contacts stay active above their birth height). Overlapping windows
  // merge only when they are close, so reinforcement stays local to the failing band.
  const weak = tl.filter((l) => Number(l.minMargin) < targetMargin).sort((a, b) => a.minMargin - b.minMargin);
  const bands = [];
  for (const l of weak) {
    const z0 = Math.max(0, l.zMm - 1.5 * step);
    const z1 = l.zMm + 0.5 * step;
    const hit = bands.find((b) => z0 <= b.zMaxMm + 1e-6 && z1 >= b.zMinMm - 1e-6 && (Math.max(b.zMaxMm, z1) - Math.min(b.zMinMm, z0)) <= 2.5 * step);
    if (hit) {
      hit.zMinMm = Math.min(hit.zMinMm, z0);
      hit.zMaxMm = Math.max(hit.zMaxMm, z1);
    } else if (!bands.some((b) => z0 <= b.zMaxMm && z1 >= b.zMinMm)) {
      bands.push({ zMinMm: z0, zMaxMm: z1, minMargin: Number(l.minMargin), dominantMode: l.dominantMode });
    }
  }
  // Worst bands first, capped.
  bands.sort((a, b) => a.minMargin - b.minMargin);
  return bands.slice(0, Math.max(1, Number(opts.maxBands ?? 3)));
}

/**
 * Closed-loop Z-band support self-healing.
 * Generate -> unified Peel (plan contacts) + Monte Carlo -> find weak Z-bands -> reinforce only those
 * bands (tip grade upgrade + local redundant tip density) -> re-verify. Stops on pass, plateau, or
 * maxPasses. Keeps the best candidate (never returns a worse margin than the baseline).
 *
 * input: { positions, tags, options, vat, resin, targetMargin = 1.0, maxPasses = 4, trialCount = 40,
 *          seed, preset, passRateTarget = null, onProgress }
 */
export function selfHealZBands(input = {}) {
  const t0 = now();
  const positions = input.positions instanceof Float32Array ? input.positions : Float32Array.from(input.positions || []);
  if (positions.length < 9) throw new Error("selfHealZBands requires a non-empty part mesh.");
  const tags = input.tags || null;
  const targetMargin = Math.max(0.1, Number(input.targetMargin ?? 1.0));
  const maxPasses = Math.max(1, Math.min(4, Math.round(Number(input.maxPasses ?? 4))));
  const trialCount = Math.max(10, Math.min(200, Math.round(Number(input.trialCount ?? 40))));
  const seed = Number(input.seed ?? 20261221);
  const preset = input.preset || "typical";
  const baseOptions = { ...(input.options || {}) };
  const onProgress = typeof input.onProgress === "function" ? input.onProgress : null;

  const evaluate = (sup) => {
    const peel = runPeelJob({
      part: positions,
      supports: sup.positions,
      contacts: sup.peelContacts,
      vat: input.vat || {},
      resin: input.resin || {},
      options: { includeFields: false },
    });
    const mc = runMonteCarloSim({
      partPositions: positions,
      supportPositions: sup.positions,
      contacts: sup.peelContacts,
      vat: input.vat || undefined,
      resin: input.resin || undefined,
      trialCount,
      seed,
      preset,
    });
    return {
      sup,
      peel,
      mc,
      minMargin: Number(peel.minMargin),
      worstZMm: peel.worstLayerZMm,
      verdict: peel.verdict,
      passRate: Number(mc.successProbability ?? 0),
      volumeMm3: supportMeshVolumeMm3(sup.positions),
    };
  };

  const bands = [];
  let bestBands = [];
  const tried = new Set();
  let current = evaluate(generateSupports({ positions, tags }, baseOptions));
  const baseline = current;
  let best = current;
  const passes = [];
  let stopReason = "max passes reached";
  let noImprove = 0;

  const snapshot = (ev, pass, action, bandList) => ({
    pass,
    action,
    minMargin: Number(ev.minMargin.toFixed(3)),
    worstZMm: ev.worstZMm,
    verdict: ev.verdict,
    passRate: Number(ev.passRate.toFixed(4)),
    mcNominalMinMargin: ev.mc.nominalMinMargin ?? null,
    supportVolumeMm3: Number(ev.volumeMm3.toFixed(1)),
    tipCount: ev.sup.stats?.tipCount ?? null,
    bands: (bandList || []).map((b) => ({ ...b, zMinMm: Number(b.zMinMm.toFixed(2)), zMaxMm: Number(b.zMaxMm.toFixed(2)) })),
    reinforcement: ev.sup.stats?.zBandReinforcement || null,
  });
  passes.push(snapshot(current, 0, "Baseline supports", []));

  const meets = (ev) => ev.minMargin >= targetMargin && (input.passRateTarget == null || ev.passRate >= Number(input.passRateTarget));

  for (let pass = 1; pass <= maxPasses; pass++) {
    if (meets(best)) { stopReason = "target capability ratio reached"; break; }
    const weak = findWeakZBands(best.peel, targetMargin, { maxBands: 2 });
    if (!weak.length) { stopReason = "no weak Z-band"; break; }
    // Escalate reinforcement on bands already tried; add new weak bands.
    for (const w of weak) {
      const zMinMm = Number(Math.max(0, w.zMinMm).toFixed(2));
      const zMaxMm = Number(w.zMaxMm.toFixed(2));
      const existing = bands.find((b) => Math.abs(b.zMinMm - zMinMm) < 0.01 && Math.abs(b.zMaxMm - zMaxMm) < 0.01);
      if (existing) {
        existing.densityScale = Math.min(2.5, Number((existing.densityScale + 0.4).toFixed(2)));
        existing.gradeBoost = Math.min(2, existing.gradeBoost + 1);
      } else {
        bands.push({ zMinMm, zMaxMm, gradeBoost: 1, densityScale: 1.8 });
      }
    }
    const key = JSON.stringify(bands);
    if (tried.has(key)) { stopReason = "reinforcement plateau (no new band action)"; break; }
    tried.add(key);
    if (onProgress) onProgress({ pass, detail: "Z-band self-heal pass " + pass + "/" + maxPasses });
    const cand = evaluate(generateSupports({ positions, tags }, { ...baseOptions, reinforceZBands: bands.map((b) => ({ ...b })) }));
    const improved = cand.minMargin > best.minMargin + 0.005 || (Math.abs(cand.minMargin - best.minMargin) <= 0.005 && cand.passRate > best.passRate + 0.01);
    passes.push(snapshot(cand, pass, improved ? "Reinforced weak Z-band(s)" : "Reinforced weak Z-band(s), no gain", bands));
    current = cand;
    if (improved) {
      best = cand;
      bestBands = bands.map((b) => ({ ...b }));
      noImprove = 0;
    } else {
      noImprove++;
      if (noImprove >= 2) { stopReason = "plateau: 2 passes without capability ratio gain"; break; }
    }
  }
  if (meets(best) && stopReason === "max passes reached") stopReason = "target capability ratio reached";

  return {
    baseline: {
      minMargin: Number(baseline.minMargin.toFixed(3)),
      worstZMm: baseline.worstZMm,
      verdict: baseline.verdict,
      passRate: Number(baseline.passRate.toFixed(4)),
      supportVolumeMm3: Number(baseline.volumeMm3.toFixed(1)),
    },
    healed: {
      minMargin: Number(best.minMargin.toFixed(3)),
      worstZMm: best.worstZMm,
      verdict: best.verdict,
      passRate: Number(best.passRate.toFixed(4)),
      supportVolumeMm3: Number(best.volumeMm3.toFixed(1)),
    },
    marginGain: Number((best.minMargin - baseline.minMargin).toFixed(3)),
    resinDeltaPct: Number((baseline.volumeMm3 > 0 ? ((best.volumeMm3 - baseline.volumeMm3) / baseline.volumeMm3) * 100 : 0).toFixed(2)),
    healingPasses: passes.length - 1,
    improved: best !== baseline,
    targetMargin,
    targetMet: meets(best),
    stopReason,
    passes,
    reinforceZBands: best === baseline ? [] : bestBands,
    supports: best.sup,
    peel: best.peel,
    monteCarlo: best.mc,
    elapsedMs: Number((now() - t0).toFixed(1)),
  };
}

// ---------------------------------------------------------------- Auto support density
/** Tip spacing used by each named support density. Balanced uses the engine default (blank). */
export const DENSITY_TIP_SPACING_MM = Object.freeze({ light: 7.5, balanced: null, heavy: 4.0 });
const DENSITY_ORDER = ["light", "balanced", "heavy"];
const DENSITY_RANK = { light: 0, balanced: 1, heavy: 2, custom: 1 };

function requestedSpacingOf(input) {
  const v = Number(input.tipSpacingMm ?? (input.supportOptions && input.supportOptions.tipSpacingMm));
  return Number.isFinite(v) && v > 0 ? v : null;
}

/**
 * Resolve the density mode. An explicit densityMode wins; otherwise an explicit tip spacing
 * means a manual spacing (custom, or the matching Light/Heavy preset) and a blank spacing
 * means Auto.
 */
export function resolveDensityMode(input = {}) {
  const mode = String(input.densityMode || "").toLowerCase();
  const sp = requestedSpacingOf(input);
  if (mode === "light" || mode === "balanced" || mode === "heavy") {
    // A tip spacing that does not match the chosen preset is an explicit override.
    const preset = DENSITY_TIP_SPACING_MM[mode];
    if (sp !== null && (preset === null || Math.abs(sp - preset) > 0.05)) return "custom";
    return mode;
  }
  if (mode === "custom") return "custom";
  if (sp !== null) {
    if (Math.abs(sp - 7.5) < 0.05) return "light";
    if (Math.abs(sp - 4.0) < 0.05) return "heavy";
    return "custom";
  }
  return "auto";
}

function gateRank(v) {
  const s = String(v || "PASS").toUpperCase();
  if (s === "PASS") return 3;
  if (s === "WARN") return 2;
  if (s === "FAIL") return 1;
  return 0; // STOP or unknown
}

function countFloatingIslands(res, input) {
  try {
    const base = input.basePositions instanceof Float32Array ? input.basePositions : Float32Array.from(input.basePositions || input.worldPositions || []);
    const cur = input.worldPositions ? (input.worldPositions instanceof Float32Array ? input.worldPositions : Float32Array.from(input.worldPositions)) : base;
    const pose = res.winningPose;
    const posed = pose && !pose.keepCurrent
      ? transformPartPositions(base, { rotationDeg: pose.rotationDeg, offsetMm: pose.offsetMm, absoluteZ: true })
      : cur;
    const sup = res.winningSupports && res.winningSupports.positions;
    if (!sup || !sup.length) return 0;
    const combined = new Float32Array(posed.length + sup.length);
    combined.set(posed, 0);
    combined.set(sup, posed.length);
    const sl = sliceMesh(combined, 0.05);
    return (sl.islandList || []).filter((i) => !i.on_plate && i.z >= 1.2).length;
  } catch (e) {
    return 0;
  }
}

function trialMetrics(density, res, input, secs) {
  const gate = res.winningSupports && res.winningSupports.gate ? res.winningSupports.gate.verdict : "PASS";
  const vol = Number(res.winningSupports && res.winningSupports.stats && res.winningSupports.stats.volumeMm3);
  return {
    density,
    tipSpacingMm: DENSITY_TIP_SPACING_MM[density] ?? null,
    overallPct: Number(res.summary.overallPct),
    geoMeanPct: Number(res.summary.geoMeanPct ?? res.summary.overallPct),
    weakestLayerPct: Number(res.summary.minZPct),
    peelMinMargin: Number((Number(res.monteCarlo?.nominalMinMargin ?? res.summary?.minMargin ?? 0) || 0).toFixed(3)),
    islands: countFloatingIslands(res, input),
    gate: String(gate || "PASS"),
    supportVolumeMm3: Number.isFinite(vol) ? Math.round(vol) : Math.round(supportMeshVolumeMm3(res.winningSupports && res.winningSupports.positions)),
    pose: res.winningPose ? res.winningPose.rotationDeg : null,
    secs: Number(secs.toFixed(1)),
  };
}

/**
 * Strict ranking: verified MC overall, weakest layer, fewer islands, better gate, lighter density,
 * lower volume. When overall confidence is tied at 0%, the clearance gate is ranked ahead of the
 * weakest layer so a STOP gate never beats a PASS gate.
 */
export function compareDensityTrials(a, b) {
  if (a.overallPct !== b.overallPct) return b.overallPct - a.overallPct;
  if (a.overallPct === 0 && a.weakestLayerPct === 0 && b.weakestLayerPct === 0) {
    // Near-zero fallback: rank by fewest islands, best clearance gate, full-height survival,
    // best worst-layer peel margin, least resin, then lighter density.
    if (a.islands !== b.islands) return a.islands - b.islands;
    const g0a = gateRank(a.gate), g0b = gateRank(b.gate);
    if (g0a !== g0b) return g0b - g0a;
    const geoA = Number(a.geoMeanPct ?? 0), geoB = Number(b.geoMeanPct ?? 0);
    if (Math.abs(geoA - geoB) > 1.0) return geoB - geoA;
    const pmA = Number(a.peelMinMargin ?? 0), pmB = Number(b.peelMinMargin ?? 0);
    if (Math.abs(pmA - pmB) > 0.03) return pmB - pmA;
    const volA = Number(a.supportVolumeMm3 || 0), volB = Number(b.supportVolumeMm3 || 0);
    if (volA !== volB) return volA - volB;
    const ra0 = DENSITY_RANK[a.density] ?? 1, rb0 = DENSITY_RANK[b.density] ?? 1;
    return ra0 - rb0;
  }
  if (a.overallPct === 0) {
    const g0a = gateRank(a.gate), g0b = gateRank(b.gate);
    if (g0a !== g0b) return g0b - g0a;
  }
  if (a.weakestLayerPct !== b.weakestLayerPct) return b.weakestLayerPct - a.weakestLayerPct;
  if (a.islands !== b.islands) return a.islands - b.islands;
  const ga = gateRank(a.gate), gb = gateRank(b.gate);
  if (ga !== gb) return gb - ga;
  const ra = DENSITY_RANK[a.density] ?? 1, rb = DENSITY_RANK[b.density] ?? 1;
  if (ra !== rb) return ra - rb;
  return (a.supportVolumeMm3 || 0) - (b.supportVolumeMm3 || 0);
}

function trialIsHighConfidence(m, highPct) {
  const g = String(m.gate).toUpperCase();
  return m.overallPct >= highPct && m.islands === 0 && g !== "FAIL" && g !== "STOP";
}

function seedsFromResult(res) {
  const seeds = [];
  if (res.winningPose && !res.winningPose.keepCurrent) seeds.push(res.winningPose);
  for (const s of res.screenedPoses || []) seeds.push(s);
  return seeds.slice(0, 3);
}

function densityTrialInput(input, density) {
  const trialInput = { ...input, __densityTrial: true, densityMode: density };
  delete trialInput.tipSpacingMm;
  if (trialInput.supportOptions) {
    trialInput.supportOptions = { ...trialInput.supportOptions };
    delete trialInput.supportOptions.tipSpacingMm;
  }
  if (DENSITY_TIP_SPACING_MM[density] !== null) trialInput.tipSpacingMm = DENSITY_TIP_SPACING_MM[density];
  return trialInput;
}

/**
 * Confidence optimizer with automatic support density selection.
 *
 * densityMode "auto" (default when no density or tip spacing is given) solves from lighter to
 * heavier density (Light, Balanced, Heavy), ranks the trials by the final verified Monte Carlo
 * confidence, and stops early once a lighter density already reaches high confidence with no
 * islands and no failed clearance gate. Later densities screen the best poses from earlier
 * densities first. Manual modes ("light", "balanced", "heavy") and an explicit tip spacing run
 * the single solve exactly as before.
 */
async function optimizeToTargetConfidenceCore(input = {}) {
  const mode = resolveDensityMode(input);
  if (mode !== "auto" || input.__densityTrial) {
    let single = input;
    if (!input.__densityTrial && (mode === "light" || mode === "heavy" || mode === "balanced")) {
      single = { ...input };
      delete single.tipSpacingMm;
      if (single.supportOptions) {
        single.supportOptions = { ...single.supportOptions };
        delete single.supportOptions.tipSpacingMm;
      }
      if (DENSITY_TIP_SPACING_MM[mode] !== null) single.tipSpacingMm = DENSITY_TIP_SPACING_MM[mode];
    }
    let res = await optimizeSingleDensity(single);
    if (!input.__densityTrial) {
      res = await applyFaceAnglePass(res, single);
      res.chosenDensity = mode;
      res.autoDensity = false;
    }
    return res;
  }
  const t0 = now();
  const target = Math.max(0.5, Math.min(0.99, Number(input.targetConfidence ?? 0.90)));
  const highPct = Math.max(90, Math.round(target * 100));
  const onProgress = typeof input.onProgress === "function" ? input.onProgress : null;
  const sharedPoseCache = { meta: new Map(), grids: new Map(), autoPose: null };
  const trials = [];
  const results = [];
  const reverifyFullTrials = (slot) => {
    const res = results[slot];
    if (!res || !res.stage4FastProbe || !res.winningSupports || !res.winningSupports.positions) return;
    const fullTrials = Number(res.finalTrialsRequested) || Math.max(80, Math.min(300, Math.round(Number(input.finalTrials ?? (isLowMemoryDevice() ? 96 : 160)))));
    if (onProgress) onProgress({ pct: 97, detail: "Auto density: running full " + fullTrials + "-trial verification on " + (trials[slot]?.density || "winning") + " solution..." });
    const base = input.basePositions instanceof Float32Array ? input.basePositions : Float32Array.from(input.basePositions || input.worldPositions || []);
    const cur = input.worldPositions ? (input.worldPositions instanceof Float32Array ? input.worldPositions : Float32Array.from(input.worldPositions)) : base;
    const pose = res.winningPose;
    const posedPositions = pose && !pose.keepCurrent
      ? transformPartPositions(base, { rotationDeg: pose.rotationDeg, offsetMm: pose.offsetMm, absoluteZ: true })
      : cur;
    const cal = mergeCalibration(undefined, input.calibration || {});
    const simParams = toPeelSimParams(cal);
    const preset = input.preset || "typical";
    const vat = input.vat ? { ...simParams.vat, ...input.vat } : simParams.vat;
    const mc = runMonteCarloSim({
      partPositions: posedPositions,
      supportPositions: res.winningSupports.positions,
      contacts: res.winningSupports.peelContacts,
      printability: res.winningSupports.printability,
      supportGate: res.winningSupports.gate,
      calibration: cal,
      vat,
      trialCount: fullTrials,
      preset,
      seed: Number(res.__reverifySeed) || (Number(input.seed ?? 20261221) + 7777),
      ...CONFIDENCE_EVAL,
      workerCount: 1,
    });
    const summary = summarizeMc(mc, target);
    const targetAchieved = summary.targetMet;
    res.monteCarlo = { ...mc, source: input.source || "local-workers" };
    res.summary = summary;
    res.targetAchieved = targetAchieved;
    res.bottleneck = targetAchieved ? null : diagnoseBottleneck({ summary, mc, pose, sup: res.winningSupports }, target, cal);
    res.stage4FastProbe = false;
    res.stage4TrialsUsed = fullTrials;
    if (trials[slot]) {
      trials[slot].overallPct = Number(summary.overallPct);
      trials[slot].geoMeanPct = Number(summary.geoMeanPct ?? summary.overallPct);
      trials[slot].weakestLayerPct = Number(summary.minZPct);
    }
  };
  let lightCheckReferencePct = null;
  const runTrial = async (density, verb, seeds, seedOnly, allowFastStage4Probe = false) => {
    const label = density[0].toUpperCase() + density.slice(1);
    const trialInput = densityTrialInput(input, density);
    trialInput.__sharedPoseCache = sharedPoseCache;
    if (seeds && seeds.length) trialInput.seedPoses = seeds;
    if (seedOnly) trialInput.seedOnly = true;
    if (allowFastStage4Probe) trialInput.__allowFastStage4Probe = true;
    if (lightCheckReferencePct !== null) trialInput.__lightCheckReferencePct = lightCheckReferencePct;
    const slot = trials.length;
    trialInput.onProgress = onProgress
      ? (info) => onProgress({ pct: Math.min(99, Math.round((slot + (Number(info && info.pct) || 0) / 100) / 2 * 100)), detail: "Auto density: " + verb + " " + label + ". " + ((info && info.detail) || "") })
      : null;
    const ts = now();
    const res = await optimizeSingleDensity(trialInput);
    const m = trialMetrics(density, res, input, (now() - ts) / 1000);
    trials.push(m);
    results.push(res);
    return m;
  };
  let stopReason;
  // Step 1: Balanced first (fast Stage 4 probe when clearly below target).
  const balanced = await runTrial("balanced", "trying", null, false, true);
  if (trialIsHighConfidence(balanced, highPct) && results[0].stage4FastProbe) {
    reverifyFullTrials(0);
  }
  if (trialIsHighConfidence(trials[0], highPct)) {
    // Step 2a: Balanced already passes. Check Light only at the Balanced winning pose(s).
    const seeds = seedsFromResult(results[0]);
    if (!seeds.length && results[0].winningPose) seeds.push({ ...results[0].winningPose, keepCurrent: true });
    lightCheckReferencePct = Number(trials[0].overallPct);
    const light = await runTrial("light", "checking", seeds, true, true);
    lightCheckReferencePct = null;
    const lightOk = trialIsHighConfidence(light, highPct) && light.overallPct >= balanced.overallPct - 3;
    stopReason = lightOk
      ? "Balanced reached " + balanced.overallPct + "% and Light reached " + light.overallPct + "% at the Balanced pose"
      : "Balanced reached " + balanced.overallPct + "%; Light check reached " + light.overallPct + "%, kept Balanced and skipped Heavy";
  } else {
    // Step 2b: Balanced fell short. Skip Light and try Heavy. Only drop seeds when Balanced
    // had both weak-layer survival < 10% and full-height geoMean survival < 25%.
    const heavySeeds = (balanced.weakestLayerPct >= 10 || (balanced.geoMeanPct ?? 0) >= 25) ? seedsFromResult(results[0]) : null;
    const heavy = await runTrial("heavy", "trying", heavySeeds, false, false, Boolean(heavySeeds && heavySeeds.length));
    stopReason = "Balanced reached " + balanced.overallPct + "%, below target; skipped Light and tried Heavy (" + heavy.overallPct + "%)";
  }
  let best = 0;
  for (let i = 1; i < trials.length; i++) if (compareDensityTrials(trials[i], trials[best]) < 0) best = i;
  // Light check: prefer Light when it meets the target and is within 3 points of Balanced.
  const li = trials.findIndex((t) => t.density === "light");
  const bi = trials.findIndex((t) => t.density === "balanced");
  if (li >= 0 && bi >= 0 && trialIsHighConfidence(trials[bi], highPct) && trialIsHighConfidence(trials[li], highPct) &&
      trials[li].overallPct >= trials[bi].overallPct - 3 &&
      // Never downgrade to Light when it gives up confidence or gate quality versus Balanced.
      trials[li].overallPct >= trials[bi].overallPct &&
      gateRank(trials[li].gate) >= gateRank(trials[bi].gate)) best = li;
  if (results[best] && results[best].stage4FastProbe) {
    reverifyFullTrials(best);
  }
  let winner = results[best];
  winner = await applyFaceAnglePass(winner, input);
  winner.chosenDensity = trials[best].density;
  winner.autoDensity = true;
  winner.densityTrials = trials;
  winner.densityStopReason = stopReason;
  sharedPoseCache.meta.clear();
  sharedPoseCache.grids.clear();
  sharedPoseCache.autoPose = null;
  winner.elapsedMs = Number((now() - t0).toFixed(1));
  if (onProgress) onProgress({ pct: 100, detail: "Auto density chose " + winner.chosenDensity + "." });
  return winner;
}

// ---------------------------------------------------------------- Face-angle pass (once per solve)
// Runs on the final winner after density selection. A replacement pose is rebuilt into the result
// the same way optimizeSingleDensity reports its winner.
async function applyFaceAnglePass(res, input) {
  if (!res || typeof res.__faceAnglePass !== "function") { if (res) delete res.__faceAnglePass; return res; }
  const pass = res.__faceAnglePass;
  delete res.__faceAnglePass;
  const t0 = now();
  try {
    const out = await pass();
    res.faceAngle = out.faceAngle;
    const v = out.verified;
    if (out.faceAngle && out.faceAngle.changed && v && v.sup && v.sup.positions) {
      const base = input.basePositions instanceof Float32Array ? input.basePositions : Float32Array.from(input.basePositions || input.worldPositions || []);
      const origBounds = boundsOf(base);
      res.winningPose = v.pose || {
        label: "Current pose",
        posLabel: "current",
        rotationDeg: { rx: 0, ry: 0, rz: 0 },
        offsetMm: { x: 0, y: 0, z: Math.max(0, origBounds.minZ) },
        keepCurrent: true,
      };
      res.winningSupports = {
        ...res.winningSupports,
        positions: v.sup.positions,
        triCount: v.sup.triCount,
        stats: v.sup.stats,
        optimization: v.sup.optimization,
        gate: v.sup.gate,
        printability: v.sup.printability,
        peelContacts: v.sup.peelContacts,
        dimples: v.sup.dimples,
        skippedDimples: v.sup.skippedDimples || [],
        bays: v.sup.bays || [],
        bayAudit: v.sup.bayAudit || null,
        bladeLinkage: v.sup.bladeLinkage || null,
        blades: v.sup.blades || [],
        bladeAudit: v.sup.bladeAudit || null,
        dimpleAudit: v.sup.dimpleAudit || null,
        touchupSnapshot: v.sup.touchupSnapshot || null,
      };
      res.monteCarlo = { ...v.mc, source: input.source || "local-workers" };
      res.summary = v.summary;
      res.targetAchieved = v.summary.targetMet;
      if (Number.isFinite(Number(v.topoOpts?.tipSpacingMm))) res.tipSpacingMm = Number(v.topoOpts.tipSpacingMm);
    }
  } catch (e) {
    res.faceAngle = { ...(res.faceAngle || {}), changed: false, error: String((e && e.message) || e) };
  }
  res.faceAngleMs = Number((now() - t0).toFixed(1));
  return res;
}

/**
 * Confidence solve. Very dense (micro-textured) meshes are solved on a simplified working copy;
 * the contact tips are then snapped back onto the original surface.
 */
export async function optimizeToTargetConfidence(input = {}) {
  const dense = prepareDenseMeshSolve(input);
  if (!dense) return optimizeToTargetConfidenceCore(input);
  const res = await optimizeToTargetConfidenceCore(dense.input);
  return mapDenseMeshResultBack(res, dense);
}
