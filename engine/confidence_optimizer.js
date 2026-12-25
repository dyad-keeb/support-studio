// confidence_optimizer.js - Phase 5 Closed-Loop Target Confidence Optimizer.
// Multi-basin orientation search + supported Topo-Opt screening + failure-mode-targeted
// reinforcement + plateau/local-minimum escape + local orientation refinement + high-trial MC verification.
// Zero-dependency ES module: runs in Browser Web Worker and Headless Node.

import { searchAutoPose, transformPartPositions } from "./autopose.js";
import { optimizeSupports, DEFAULT_TOPO_OPTIONS } from "./topo_optimizer.js";
import { generateSupports, DEFAULT_SUPPORT_OPTIONS } from "./support_generator.js";
import { runClearanceGate } from "./clearance_gate.js";
import { sliceMesh } from "../slicer.js";
import { runMonteCarloSim, failureModeLabel } from "./monte_carlo.js";
import { runPeelJob } from "../peel_worker.js";
import { mergeCalibration, toPeelSimParams } from "./calibration_profile.js";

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
      x: Number((cx - origBounds.cx).toFixed(2)),
      y: Number((cy - origBounds.cy).toFixed(2)),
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
  const worstMode =
    (worstLayer && worstLayer.dominantMode && worstLayer.dominantMode !== "none" ? worstLayer.dominantMode : null) ||
    (mc?.failureModesByZ && mc.failureModesByZ[0] ? mc.failureModesByZ[0].mode : "none");

  const worstZBand = worstLayer
    ? "z = " + Math.floor(worstLayer.zMm / 8) * 8 + "-" + (Math.floor(worstLayer.zMm / 8) * 8 + 8) + " mm"
    : (mc?.failureModesByZ && mc.failureModesByZ[0] ? mc.failureModesByZ[0].zBand : "-");

  return {
    overallProb,
    overallPct: Number((overallProb * 100).toFixed(1)),
    minZProb,
    minZPct: Number((minZProb * 100).toFixed(1)),
    worstMode,
    worstZBand,
    weakBands,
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
  // Tertiary: higher median margin
  const mA = Number(a.mc?.marginDistribution?.p50 ?? 0);
  const mB = Number(b.mc?.marginDistribution?.p50 ?? 0);
  if (Math.abs(mA - mB) > 0.03) return mA > mB;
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
    action = "Global support reinforcement (target margin " + next.targetMargin.toFixed(1) + "x)";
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
    next.mediumTipDiameterMm = Math.min(0.68, Number(((next.mediumTipDiameterMm ?? 0.45) + 0.08).toFixed(3)));
    next.heavyTipDiameterMm = Math.min(0.75, Number(((next.heavyTipDiameterMm ?? 0.58) + 0.08).toFixed(3)));
    next.criticalTipDiameterMm = Math.min(0.75, Number(((next.criticalTipDiameterMm ?? 0.48) + 0.08).toFixed(3)));
    next.tipSpacingMm = Math.max(3.8, Number(((next.tipSpacingMm ?? 5.5) * 0.88).toFixed(2)));
    next.autoGradePillarDiameters = false;
    next.trunkDiameterMm = Math.min(2.40, Number(((next.trunkDiameterMm ?? 1.40) + 0.20).toFixed(2)));
    next.neckDiameterMm = Math.min(1.30, Number(((next.neckDiameterMm ?? 0.78) + 0.14).toFixed(2)));
    action = "Reinforced graded bay tips & pillars for " + failureModeLabel(dominantMode) + " (tip " + next.tipDiameterMm.toFixed(2) + " mm, spacing " + next.tipSpacingMm.toFixed(1) + " mm)";
  } else if (dominantMode === "neck_bending" || dominantMode === "neck_buckle" || dominantMode === "hinge_rocking" || dominantMode === "hinge_rock" || dominantMode === "tip_deflection") {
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
    parts.push("Early-layer base adhesion at " + zBand + " is limited by build-plate leveling scatter; tightening plate leveling or increasing bottom exposure improves margin.");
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
export async function optimizeToTargetConfidence(input = {}) {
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
  const report = (pct, detail) => { if (onProgress) onProgress({ pct, detail }); };

  const supportEngine = input.supportEngine === "topo" ? "topo" : "organized";
  const pbCopy = { minX: plateBounds.minX, maxX: plateBounds.maxX, minY: plateBounds.minY, maxY: plateBounds.maxY };
  const baseTopoOpts = supportEngine === "organized"
    ? {
        ...DEFAULT_SUPPORT_OPTIONS,
        autoGradePillarDiameters: true,
        plateBounds: pbCopy,
        calibration: cal,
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
        overhangAngleDeg: Number(input.overhangAngleDeg ?? 45),
        cylinderSides: 6,
        maxIterations: 4,
        bladeMode: input.bladeMode ?? DEFAULT_TOPO_OPTIONS.bladeMode ?? "auto",
        partType: input.partType ?? DEFAULT_TOPO_OPTIONS.partType ?? "rigid",
        enableDashedBlades: input.enableDashedBlades ?? DEFAULT_TOPO_OPTIONS.enableDashedBlades,
        enableDimples: input.enableDimples ?? DEFAULT_TOPO_OPTIONS.enableDimples,
      };

  const evaluatePoseWithSupports = (pose, topoOpts, trials, trialSeed, fullQuality = false) => {
    const posedPositions = pose
      ? transformPartPositions(basePositions, {
          rotationDeg: pose.rotationDeg,
          offsetMm: pose.offsetMm,
          absoluteZ: true,
        })
      : currentWorldPositions;

    let sup;
    if (supportEngine === "organized") {
      const runOrg = {
        ...topoOpts,
        cylinderSides: fullQuality ? 10 : 8,
      };
      sup = generateSupports({ positions: posedPositions, tags: faceTags }, runOrg);
      sup.gate = runClearanceGate({ positions: posedPositions, tags: faceTags }, sup, { plateBounds: pbCopy });
    } else {
      const runTopo = {
        ...topoOpts,
        cylinderSides: fullQuality ? 10 : 6,
        maxIterations: fullQuality ? 6 : 4,
      };
      sup = optimizeSupports({ positions: posedPositions, faceTags }, runTopo);
    }
    const mc = runMonteCarloSim({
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
      maxLayers: fullQuality ? 10 : 8,
      gridStepMm: fullQuality ? 4.5 : 5.5,
      workerCount: 1,
    });
    const summary = summarizeMc(mc, targetConfidence);
    const volumeMm3 = Number(sup.stats?.volumeMm3 ?? sup.optimization?.finalVolumeMm3 ?? 0);
    const fp = bottomFootprint(posedPositions);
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
    const out = { pose, topoOpts, sup, mc: keptMc, summary, volumeMm3, edgeStart: fp.edge, faceStart: fp.face, bottomFootprint: fp };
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
  if (allowOrientationChange) {
    report(8, "Stage 1: discovering diverse orientation basins...");
    const ap = searchAutoPose(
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
    for (let bi = baseBasinCount; bi < distinctBasins.length; bi++) {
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
  const screenCount = screenIdx.length;
  const screened = [];
  for (let si = 0; si < screenCount; si++) {
    const bi = screenIdx[si];
    const basin = distinctBasins[bi];
    report(18 + Math.round((si / Math.max(1, screenCount)) * 28), "Stage 2: screening orientation basin " + (si + 1) + "/" + screenCount + " (" + basin.label + ")...");
    await yieldToGc();
    const ev = evaluatePoseWithSupports(basin.keepCurrent ? null : basin, baseTopoOpts, screenTrials, seed + bi * 131, false);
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
        const ev = evaluatePoseWithSupports(p, bestOverall.topoOpts, screenTrials, seed + 500 + iter * 41 + di * 17, false);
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

    // Apply failure-mode-targeted structural reinforcement to active basin
    const prevMinZ = active.summary.minZProb;
    const prevOverall = active.summary.overallProb;
    const { topoOpts: nextTopo, action } = supportEngine === "organized"
      ? reinforceOrganizedOptions(active.topoOpts, active.summary.worstMode, active.reinforceSteps + 1)
      : reinforceTopoOptions(active.topoOpts, active.summary.worstMode, active.reinforceSteps + 1);
    await yieldToGc();
    const nextEv = evaluatePoseWithSupports(
      active.pose,
      nextTopo,
      Math.min(64, screenTrials + 8),
      seed + 900 + iter * 73,
      false
    );
    nextEv.basinLabel = active.basinLabel;
    nextEv.reinforceSteps = active.reinforceSteps + 1;

    iterations.push({
      step: iterations.length + 1,
      stage: "reinforce",
      basinLabel: active.basinLabel,
      rotationDeg: active.pose ? active.pose.rotationDeg : { rx: 0, ry: 0, rz: 0 },
      overallPct: nextEv.summary.overallPct,
      minZPct: nextEv.summary.minZPct,
      worstZBand: nextEv.summary.worstZBand,
      dominantMode: nextEv.summary.worstMode,
      action,
      supportVolumeMm3: Number(nextEv.volumeMm3.toFixed(0)),
    });

    if (isBetterCandidate(nextEv, bestOverall)) {
      bestOverall = nextEv;
      noImprovePasses = 0;
    } else {
      noImprovePasses++;
    }
    active = nextEv;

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

  // ---------------------------------------------------------------- Stage 4: Final High-Trial Verification + Slice Island Closure
  report(88, "Stage 4: running " + finalTrials + "-trial verification on winning solution...");
  let verifiedTopoOpts = { ...bestOverall.topoOpts };
  await yieldToGc();
  let verified = evaluatePoseWithSupports(
    bestOverall.pose,
    verifiedTopoOpts,
    finalTrials,
    seed + 7777,
    true
  );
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
    const combined = new Float32Array(verifiedPartPos.length + supPos.length);
    combined.set(verifiedPartPos, 0);
    combined.set(supPos, verifiedPartPos.length);
    const sl = sliceMesh(combined, 0.05);
    const floating = (sl.islandList || []).filter((isl) => !isl.on_plate && isl.z >= 1.2);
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
      finalTrials,
      seed + 7777,
      true
    );
  }
  verified.basinLabel = bestOverall.basinLabel;
  // Anti-rocking pass: when the verified winner is limited by hinge rocking, neck thickening does
  // not help (rocking depends on the XY spread and load eccentricity of the attached contacts).
  // Add stabilizer outrigger tips at or below each rocking band and keep the result only if the
  // weakest-band confidence or the peel margin improves.
  let antiRock = null;
  if (supportEngine === "organized" && verified.summary && !verified.summary.targetMet) {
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
          finalTrials,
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
        if (better) {
          ev.basinLabel = verified.basinLabel;
          verified = ev;
          verifiedTopoOpts = { ...verifiedTopoOpts, antiRockBands: bands };
        }
      }
    } catch (e) {
      antiRock = { error: String(e && e.message || e) };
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
    antiRock,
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
    if (meets(best)) { stopReason = "target margin reached"; break; }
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
      if (noImprove >= 2) { stopReason = "plateau: 2 passes without margin gain"; break; }
    }
  }
  if (meets(best) && stopReason === "max passes reached") stopReason = "target margin reached";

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
