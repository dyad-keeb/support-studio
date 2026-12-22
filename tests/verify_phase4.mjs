// verify_phase4.mjs - Headless Node verification for Phase 4a:
//   Suite A: Shared Overridable Calibration Profile (calibration_profile.js)
//   Suite B: Coarse-to-Fine Auto-Pose Search on 449,624-tri D45 case (autopose.js)
//   Suite C: Topology Optimization Support Engine on Synthetic Tagged Box & Real D45 (topo_optimizer.js)

import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  DEFAULT_CALIBRATION_PROFILE,
  CALIBRATION_PRESETS,
  mergeCalibration,
  validateCalibration,
  toPeelSimParams,
  serializeCalibrationJSON,
  parseCalibrationJSON,
} from "../engine/calibration_profile.js";
import {
  transformPartPositions,
  searchAutoPose,
} from "../engine/autopose.js";
import {
  optimizeSupports,
} from "../engine/topo_optimizer.js";
import {
  CLASS_SUPPORT_OK,
  CLASS_NO_TOUCH,
  CLASS_AESTHETIC,
  CLASS_DIMPLE_ALLOWED,
  CLASS_CRITICAL_EDGE,
  encodeBinarySTL,
} from "../engine/support_generator.js";
import {
  parseBinarySTL,
  sliceMeshAtZ,
  runPeelSim,
} from "../engine/index.js";
import { SelectionMesh } from "../selection_engine.js";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const WEB_DIR = path.resolve(__dirname, "..");

let passed = 0;
let failed = 0;
const logLines = [];

function log(msg) {
  console.log(msg);
  logLines.push(msg);
}

function check(cond, label, detail = "") {
  if (cond) {
    passed++;
    log("  [PASS] " + label + (detail ? " -- " + detail : ""));
  } else {
    failed++;
    log("  [FAIL] " + label + (detail ? " -- " + detail : ""));
  }
}

function makeTiltedTaggedBox({
  sx = 48, sy = 36, sz = 16,
  tiltDeg = 22,
  cx = 115, cy = 70, zOffset = 10,
  subdiv = 8,
} = {}) {
  const rad = (tiltDeg * Math.PI) / 180;
  const c = Math.cos(rad), s = Math.sin(rad);
  const xform = (lx, ly, lz) => {
    const rx = lx;
    const ry = ly * c - lz * s;
    const rz = ly * s + lz * c;
    return [rx + cx, ry + cy, rz + zOffset];
  };

  const tris = [];
  const faceKinds = [];
  function addGridFace(origin, uVec, vVec, kind) {
    for (let iu = 0; iu < subdiv; iu++) {
      for (let iv = 0; iv < subdiv; iv++) {
        const u0 = iu / subdiv, u1 = (iu + 1) / subdiv;
        const v0 = iv / subdiv, v1 = (iv + 1) / subdiv;
        const pt = (u, v) => xform(
          origin[0] + u * uVec[0] + v * vVec[0],
          origin[1] + u * uVec[1] + v * vVec[1],
          origin[2] + u * uVec[2] + v * vVec[2]
        );
        const p00 = pt(u0, v0), p10 = pt(u1, v0), p11 = pt(u1, v1), p01 = pt(u0, v1);
        tris.push(...p00, ...p10, ...p11);
        faceKinds.push({ kind, u: 0.5 * (u0 + u1), v: 0.5 * (v0 + v1) });
        tris.push(...p00, ...p11, ...p01);
        faceKinds.push({ kind, u: 0.5 * (u0 + u1), v: 0.5 * (v0 + v1) });
      }
    }
  }

  const hx = sx / 2, hy = sy / 2, hz = sz / 2;
  addGridFace([-hx, -hy, -hz], [0, sy, 0], [sx, 0, 0], "bottom");
  addGridFace([-hx, -hy, hz], [sx, 0, 0], [0, sy, 0], "top");
  addGridFace([-hx, -hy, -hz], [sx, 0, 0], [0, 0, sz], "front");
  addGridFace([-hx, hy, -hz], [0, 0, sz], [sx, 0, 0], "back");
  addGridFace([-hx, -hy, -hz], [0, 0, sz], [0, sy, 0], "left");
  addGridFace([hx, -hy, -hz], [0, sy, 0], [0, 0, sz], "right");

  const positions = new Float32Array(tris);
  let minZ = Infinity;
  for (let i = 2; i < positions.length; i += 3) if (positions[i] < minZ) minZ = positions[i];
  const shiftZ = zOffset - minZ;
  for (let i = 2; i < positions.length; i += 3) positions[i] += shiftZ;

  const tags = new Uint8Array(faceKinds.length);
  for (let t = 0; t < faceKinds.length; t++) {
    const f = faceKinds[t];
    if (f.kind === "bottom") {
      if (f.v < 0.25) tags[t] = CLASS_NO_TOUCH;
      else if (f.v < 0.50) tags[t] = CLASS_AESTHETIC;
      else if (f.v < 0.75) tags[t] = CLASS_DIMPLE_ALLOWED;
      else tags[t] = CLASS_SUPPORT_OK;
      if (f.u < 0.14 && f.v >= 0.25) tags[t] = CLASS_CRITICAL_EDGE;
    } else if (f.kind === "front") {
      if (f.u < 0.25) tags[t] = CLASS_NO_TOUCH;
      else if (f.v < 0.25) tags[t] = CLASS_CRITICAL_EDGE;
    }
  }
  return { positions, tags };
}

// ========================================================================= SUITE A
log("=== Suite A: Shared Calibration Profile ===");
check(DEFAULT_CALIBRATION_PROFILE.status === "assumed", "Default calibration profile is clearly labeled 'assumed'");
check(
  DEFAULT_CALIBRATION_PROFILE.greenModulusMPa === 650 &&
  DEFAULT_CALIBRATION_PROFILE.tipTearStrengthMPa === 14 &&
  DEFAULT_CALIBRATION_PROFILE.T_short === 0.4215 &&
  DEFAULT_CALIBRATION_PROFILE.L_long === 233 &&
  DEFAULT_CALIBRATION_PROFILE.L_short === 142,
  "Default calibration baseline values match assumed spec"
);
check(Boolean(CALIBRATION_PRESETS.aged_113k && CALIBRATION_PRESETS.nominal), "Calibration presets include aged_113k and nominal");

const merged = mergeCalibration(DEFAULT_CALIBRATION_PROFILE, {
  status: "calibrated",
  greenModulusMPa: 900,
  tipTearStrengthMPa: 18.5,
  T_short_N_per_mm: 0.58,
  alpha: 0.80,
});
check(
  merged.status === "calibrated" &&
  merged.greenModulusMPa === 900 &&
  merged.tipTearStrengthMPa === 18.5 &&
  Math.abs(merged.T_short - 0.58) < 1e-6 &&
  Math.abs(merged.T_long - 0.58 * 0.80) < 1e-4,
  "mergeCalibration applies partial overrides and keeps T_long consistent with T_short * alpha",
  "T_long=" + merged.T_long
);

const jsonText = serializeCalibrationJSON(merged);
const roundTripped = parseCalibrationJSON(jsonText);
check(
  roundTripped.greenModulusMPa === 900 &&
  roundTripped.tipTearStrengthMPa === 18.5 &&
  Math.abs(roundTripped.T_short - 0.58) < 1e-6 &&
  roundTripped.status === "calibrated",
  "serializeCalibrationJSON / parseCalibrationJSON round-trip cleanly"
);

const fttJson = parseCalibrationJSON(JSON.stringify({
  vat_window_L_long_mm: 233,
  vat_window_L_short_mm: 142,
  T_short_N_per_mm: 0.55,
  alpha: 0.72,
  vat_type: "tilting",
}));
check(
  Math.abs(fttJson.T_short - 0.55) < 1e-6 && Math.abs(fttJson.alpha - 0.72) < 1e-6,
  "parseCalibrationJSON accepts Film Tension Tuner JSON keys directly"
);

const vOk = validateCalibration(merged);
const vBad = validateCalibration({ ...merged, greenModulusMPa: -10, T_short: 0, peelSpeedMode: "turbo" });
check(vOk.valid && vOk.errors.length === 0, "validateCalibration accepts valid profile");
check(!vBad.valid && vBad.errors.length >= 3, "validateCalibration catches invalid values", "errors=" + vBad.errors.length);

// Verify calibration overrides measurably change Phase 2 / Phase 4 outputs
const boxA = makeTiltedTaggedBox();
const optBase = optimizeSupports(boxA, { calibration: DEFAULT_CALIBRATION_PROFILE });
const optStrong = optimizeSupports(boxA, {
  calibration: mergeCalibration(DEFAULT_CALIBRATION_PROFILE, {
    greenModulusMPa: 1100,
    tipTearStrengthMPa: 22.0,
    T_short: 0.62,
    alpha: 0.75,
  }),
});
check(
  optStrong.optimization.worstPeelMargin > optBase.optimization.worstPeelMargin,
  "Overriding greenModulusMPa / tipTearStrengthMPa / T_short measurably changes Phase 4 peel margin",
  "base=" + optBase.optimization.worstPeelMargin + "x -> strong=" + optStrong.optimization.worstPeelMargin + "x"
);

// ========================================================================= SUITE B
log("\n=== Suite B: Coarse-to-Fine Auto-Pose on 449,624-Triangle D45 Ripple Case ===");
const d45Path = path.join(WEB_DIR, "samples/ripple_case_right_D45_part.stl");
const d45Buf = fs.readFileSync(d45Path);
const d45Mesh = parseBinarySTL(d45Buf);

const sel = new SelectionMesh(d45Mesh.verts);
const matingRegions = sel.detectMatingFaces(50, 50);
const d45Tags = new Uint8Array(d45Mesh.triCount);
for (const reg of matingRegions) {
  for (let i = 0; i < reg.triangles.length; i++) d45Tags[reg.triangles[i]] = CLASS_DIMPLE_ALLOWED;
}
let noTouchTriCount = 0;
for (let t = 0; t < d45Mesh.triCount; t++) {
  if (d45Tags[t] !== CLASS_SUPPORT_OK) continue;
  const o = t * 9;
  const mx = (d45Mesh.verts[o] + d45Mesh.verts[o + 3] + d45Mesh.verts[o + 6]) / 3;
  const mz = (d45Mesh.verts[o + 2] + d45Mesh.verts[o + 5] + d45Mesh.verts[o + 8]) / 3;
  if (mx < 85 && mz > 50) {
    d45Tags[t] = CLASS_NO_TOUCH;
    noTouchTriCount++;
  }
}
log("  Loaded D45: " + d45Mesh.triCount + " tris, " + matingRegions.length + " mating regions, " + noTouchTriCount + " No-Touch tris");

const autoRes = searchAutoPose(
  { positions: d45Mesh.verts, faceTags: d45Tags },
  {
    calibration: DEFAULT_CALIBRATION_PROFILE,
    topK: 3,
    allowYawSearch: true,
    allowOffCenter: true,
    targetClearanceMm: 6.0,
  }
);

log("  Auto-Pose runtime: " + autoRes.runtimeMs + " ms (stage1=" + autoRes.candidatesEvaluated.stage1Orientations + ", stage2=" + autoRes.candidatesEvaluated.stage2Placements + ", stage3=" + autoRes.candidatesEvaluated.stage3Verified + ")");
log("  Baseline (dead-center D45): margin=" + autoRes.baseline.peelMargin + "x (" + autoRes.baseline.verdict + ", " + autoRes.baseline.dominantFailureMode + " at z=" + autoRes.baseline.worstZMm + " mm), noTouchOverhang=" + autoRes.baseline.noTouchOverhangMm2 + " mm2");
for (const rec of autoRes.recommendations) {
  log(
    "    #" + rec.rank + " " + rec.label +
    ": rot=(" + rec.rotationDeg.rx + "," + rec.rotationDeg.ry + "," + rec.rotationDeg.rz + ")" +
    " off=(" + rec.offsetMm.x + "," + rec.offsetMm.y + "," + rec.offsetMm.z + ")" +
    " margin=" + rec.peelMargin + "x (" + rec.verdict + ")" +
    " peakArea=" + rec.peakAreaMm2 + " mm2, H=" + rec.heightMm + " mm" +
    " noTouch=" + rec.noTouchOverhangMm2 + " mm2, score=" + rec.score
  );
}

check(autoRes.recommendations.length === 3, "Auto-Pose returns Top 3 recommended poses", "count=" + autoRes.recommendations.length);
check(autoRes.runtimeMs < 5000, "Auto-Pose on 449,624-tri D45 finishes in < 5 seconds", autoRes.runtimeMs + " ms");

const bestRec = autoRes.recommendations[0];
const maxRecMargin = Math.max(...autoRes.recommendations.map(r => r.peelMargin));
check(
  maxRecMargin > autoRes.baseline.peelMargin && maxRecMargin > 0.885,
  "Top Auto-Pose candidate achieves strictly higher peel margin than dead-center D45 (0.885x)",
  "baseline=" + autoRes.baseline.peelMargin + "x -> best=" + maxRecMargin + "x"
);

// Verify transformPartPositions round-trip and clearance placement
const transformedTop = transformPartPositions(d45Mesh.verts, {
  rotationDeg: bestRec.rotationDeg,
  offsetMm: bestRec.offsetMm,
});
let tMinZ = Infinity;
for (let i = 2; i < transformedTop.length; i += 3) if (transformedTop[i] < tMinZ) tMinZ = transformedTop[i];
check(
  transformedTop.length === d45Mesh.verts.length && Math.abs(tMinZ - bestRec.offsetMm.z) < 0.05,
  "transformPartPositions places part cleanly at target Z clearance",
  "minZ=" + tMinZ.toFixed(2) + " mm (target " + bestRec.offsetMm.z + " mm)"
);

// Verify No-Touch penalty works on a synthetic box whose bottom is tagged No-Touch
const noTouchBottomBox = makeTiltedTaggedBox({ tiltDeg: 0 });
for (let t = 0; t < noTouchBottomBox.tags.length; t++) {
  const o = t * 9;
  const az = noTouchBottomBox.positions[o + 2];
  const bz = noTouchBottomBox.positions[o + 5];
  const cz = noTouchBottomBox.positions[o + 8];
  if (az < 10.5 && bz < 10.5 && cz < 10.5) noTouchBottomBox.tags[t] = CLASS_NO_TOUCH;
}
const autoNT = searchAutoPose(
  { positions: noTouchBottomBox.positions, faceTags: noTouchBottomBox.tags },
  { calibration: DEFAULT_CALIBRATION_PROFILE, topK: 3, stage3MaxCandidates: 5 }
);
check(
  autoNT.recommendations[0].noTouchOverhangMm2 < autoNT.baseline.noTouchOverhangMm2,
  "Auto-Pose No-Touch penalty rotates away from No-Touch bottom overhang",
  "baseline=" + autoNT.baseline.noTouchOverhangMm2 + " mm2 -> top=" + autoNT.recommendations[0].noTouchOverhangMm2 + " mm2"
);

// ========================================================================= SUITE C
log("\n=== Suite C: Topology Optimization on Synthetic Tagged Box & Real D45 ===");

// C1: Synthetic Tagged Box + Removability Weight Response
const boxOptLowRem = optimizeSupports(boxA, { calibration: DEFAULT_CALIBRATION_PROFILE, removabilityWeight: 0.0 });
const boxOptHighRem = optimizeSupports(boxA, { calibration: DEFAULT_CALIBRATION_PROFILE, removabilityWeight: 1.5 });
log(
  "  Synthetic Box Topo-Opt (remWeight=1.5): " + boxOptHighRem.optimization.runtimeMs + " ms, " +
  "struts " + boxOptHighRem.optimization.initialStruts + " -> " + boxOptHighRem.optimization.finalStruts + ", " +
  "vol " + boxOptHighRem.optimization.initialVolumeMm3 + " -> " + boxOptHighRem.optimization.finalVolumeMm3 + " mm3 (" +
  boxOptHighRem.optimization.volumeReductionPct + "% reduction), N-1=" + boxOptHighRem.optimization.n1SurvivalPct + "%, " +
  "remScore=" + boxOptHighRem.optimization.removabilityScore + " (vs " + boxOptLowRem.optimization.removabilityScore + " at w=0), " +
  "gate=" + boxOptHighRem.gate.verdict
);

check(boxOptHighRem.optimization.volumeReductionPct > 0, "Synthetic box achieves positive resin volume reduction", boxOptHighRem.optimization.volumeReductionPct + "%");
check(boxOptHighRem.gate.metrics.noTouchViolations === 0, "Synthetic box Topo-Opt has 0 No-Touch violations");
check(boxOptHighRem.optimization.n1SurvivalPct === 100, "Synthetic box achieves 100% N-1 trunk-loss survival", boxOptHighRem.optimization.n1SurvivalPct + "%");
check(
  boxOptHighRem.optimization.removabilityScore >= boxOptLowRem.optimization.removabilityScore,
  "Removability score responds positively to removabilityWeight",
  "w=0: " + boxOptLowRem.optimization.removabilityScore + ", w=1.5: " + boxOptHighRem.optimization.removabilityScore
);
check(
  boxOptHighRem.gate.verdict === "PASS" &&
  boxOptHighRem.gate.metrics.watertight &&
  boxOptHighRem.gate.metrics.openBoundaryEdges === 0 &&
  boxOptHighRem.gate.metrics.clearanceCollisions === 0,
  "Synthetic box Topo-Opt passes clearance gate (watertight, 0 collisions, 0 open edges)",
  "verdict=" + boxOptHighRem.gate.verdict + ", openEdges=" + boxOptHighRem.gate.metrics.openBoundaryEdges
);
check(
  boxOptHighRem.normals instanceof Float32Array && boxOptHighRem.normals.length === boxOptHighRem.positions.length,
  "Topo-Opt returns flat normals Float32Array matching positions length"
);

// C2: Real 449,624-Triangle D45 Case
const d45Opt = optimizeSupports(
  { positions: d45Mesh.verts, faceTags: d45Tags },
  {
    calibration: DEFAULT_CALIBRATION_PROFILE,
    maxIterations: 8,
    removabilityWeight: 0.45,
    redundancyRequired: true,
    minClearanceMm: 0.60,
  }
);
log("  D45 Topo-Opt runtime: " + d45Opt.optimization.runtimeMs + " ms (gate=" + d45Opt.gate.runtimeMs + " ms)");
log(
  "    Struts: " + d45Opt.optimization.initialStruts + " -> " + d45Opt.optimization.finalStruts +
  ", Volume: " + d45Opt.optimization.initialVolumeMm3 + " -> " + d45Opt.optimization.finalVolumeMm3 +
  " mm3 (" + d45Opt.optimization.volumeReductionPct + "% reduction)"
);
log(
  "    Stats: " + d45Opt.stats.triCount + " tris, " + d45Opt.stats.rootCount + " roots, " +
  d45Opt.stats.trunkCount + " trunks, " + d45Opt.stats.branchCount + " branches, " +
  d45Opt.stats.tipCount + " tips (" + d45Opt.stats.redundantTipCount + " redundant), " +
  d45Opt.stats.bladeCount + " blades, " + d45Opt.stats.braceCount + " braces, " +
  d45Opt.stats.raftCount + " rafts, " + d45Opt.stats.dimpleCount + " dimples"
);
log(
  "    N-1 survival: " + d45Opt.optimization.n1SurvivalPct + "%, Removability: " + d45Opt.optimization.removabilityScore +
  ", Gate verdict: " + d45Opt.gate.verdict
);
for (const c of d45Opt.gate.checks) {
  log("      - [" + c.status + "] " + c.label + ": " + c.detail);
}

check(d45Opt.optimization.runtimeMs < 5000, "D45 Topo-Opt finishes in < 5 seconds", d45Opt.optimization.runtimeMs + " ms");
check(d45Opt.optimization.volumeReductionPct > 0, "D45 Topo-Opt achieves positive resin volume reduction", d45Opt.optimization.volumeReductionPct + "%");
check(d45Opt.optimization.finalStruts < d45Opt.optimization.initialStruts, "D45 Topo-Opt prunes redundant ground-structure struts", d45Opt.optimization.initialStruts + " -> " + d45Opt.optimization.finalStruts);
check(d45Opt.gate.metrics.noTouchViolations === 0, "D45 Topo-Opt has 0 No-Touch violations");
check(d45Opt.optimization.n1SurvivalPct === 100, "D45 Topo-Opt achieves 100% N-1 trunk-loss survival", d45Opt.optimization.n1SurvivalPct + "%");
check(d45Opt.gate.metrics.clearanceCollisions === 0, "D45 Topo-Opt has 0 trunk/branch collisions");
check(d45Opt.gate.metrics.watertight && d45Opt.gate.metrics.openBoundaryEdges === 0, "D45 Topo-Opt mesh is strictly watertight (0 open edges)");
check(d45Opt.gate.verdict === "PASS", "D45 Topo-Opt passes full clearance gate", "verdict=" + d45Opt.gate.verdict);

// Binary STL round-trip
const stlBuf = encodeBinarySTL(d45Opt.positions, "Support Studio Phase 4 Topo-Opt Supports");
const stlParsed = parseBinarySTL(stlBuf);
check(
  stlBuf.byteLength === 84 + d45Opt.triCount * 50 && stlParsed.triCount === d45Opt.triCount,
  "D45 Topo-Opt binary STL round-trips cleanly via parseBinarySTL",
  (stlBuf.byteLength / (1024 * 1024)).toFixed(2) + " MB, " + stlParsed.triCount + " tris"
);

// Phase 2 runPeelSim evaluation on D45 + Topo-Opt supports
const tPeel0 = performance.now();
const simParams = toPeelSimParams(DEFAULT_CALIBRATION_PROFILE);
const layers = [];
for (let z = 8; z <= 82; z += 4) {
  const ps = sliceMeshAtZ(d45Mesh, z, 0.85);
  if (ps.empty) continue;
  const ss = sliceMeshAtZ(stlParsed, z, 0.85);
  layers.push({
    zMm: z,
    partSlice: ps,
    supportSlice: ss.empty ? undefined : ss,
    partAreaMm2: ps.areaMm2,
    partPerimeterMm: ps.perimeterMm,
    minWallMm: ps.minWallMm,
  });
}
const peelRes = runPeelSim({
  vat: simParams.vat,
  resin: simParams.resin,
  layers,
  contacts: d45Opt.peelContacts,
  isLcdOrigin: true,
  gridStepMm: 3.5,
  includeFields: false,
});
const peelTotalMs = Number((performance.now() - tPeel0).toFixed(1));
log(
  "  Phase 2 peel sim on D45 Topo-Opt supports: " + peelTotalMs + " ms (solver " + peelRes.runtimeMs + " ms), " +
  "verdict=" + peelRes.verdict + ", minMargin=" + peelRes.minMargin + "x at z=" + peelRes.worstLayerZMm +
  " mm, mode=" + peelRes.dominantFailureMode
);
check(
  Boolean(peelRes && peelRes.verdict && Number.isFinite(peelRes.minMargin) && peelRes.timeline.length > 0),
  "Phase 2 runPeelSim evaluates D45 Topo-Opt supports cleanly end-to-end",
  "verdict=" + peelRes.verdict + ", minMargin=" + peelRes.minMargin + "x"
);

log("\n=== Phase 4a Verification Summary: " + passed + "/" + (passed + failed) + " passed, " + failed + " failed ===");
fs.writeFileSync(path.join(__dirname, "phase4_results.txt"), logLines.join("\n") + "\n", "utf8");
if (failed > 0) process.exit(1);
