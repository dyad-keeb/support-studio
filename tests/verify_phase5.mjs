// verify_phase5.mjs - Node engine tests for Phase 5:
// 1. Multi-part plate proximity & load balancing (2 overlapping D45 parts -> >= 6 mm gap, inside 233x142 vat, improved margin)
// 2. Monte Carlo print confidence (seeded reproducibility, nominal vs aged 113k D45 STOP, N-1 redundant vs single-stem defect impact, Wilson CI, Z-height failure modes, sensitivity drivers)
// 3. Auto-Pose fast Monte Carlo successProbability integration
// 4. Remote worker HTTP server smoke test (GET /health, POST /jobs for monte_carlo & plate_layout)

import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

import { parseBinarySTL } from "../engine/stl_slice.js";
import { CALIBRATION_PRESETS } from "../engine/calibration_profile.js";
import { evaluatePlateLayout, optimizePlateLayout } from "../engine/plate_layout.js";
import { runMonteCarloSim, prepareMonteCarloModel, runMonteCarloBatch, aggregateMonteCarloTrials } from "../engine/monte_carlo.js";
import { searchAutoPose } from "../engine/autopose.js";
import { optimizeToTargetConfidence, orientationDistanceDeg } from "../engine/confidence_optimizer.js";
import { createRemoteWorkerServer } from "../remote_worker/server.mjs";

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, "..");

let pass = 0, fail = 0;
function check(name, ok, detail = "") {
  if (ok) pass++; else fail++;
  console.log((ok ? "PASS " : "FAIL ") + name + (detail ? " - " + detail : ""));
}

function loadPositions(relPath) {
  const buf = readFileSync(path.join(webRoot, relPath));
  const ab = buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength);
  const mesh = parseBinarySTL(ab);
  return mesh.verts;
}

function translatePositions(pos, dx, dy, dz = 0) {
  const out = new Float32Array(pos.length);
  for (let i = 0; i < pos.length; i += 3) {
    out[i] = pos[i] + dx;
    out[i + 1] = pos[i + 1] + dy;
    out[i + 2] = pos[i + 2] + dz;
  }
  return out;
}

const d45Part = loadPositions("samples/ripple_case_right_D45_part.stl");
const d45Sup = loadPositions("samples/ripple_case_right_D45_supports.stl");

// ---------------------------------------------------------------- 1. Multi-Part Plate Layout
console.log("\n=== 1. Multi-Part Plate Proximity & Load Balancing ===");
const vat233 = { L_long_mm: 233, L_short_mm: 142, lcdLongMm: 218.88, lcdShortMm: 122.88 };
const partA = { id: 1, name: "D45_A", positions: d45Part };
// Overlap Part B intentionally on top of Part A (shifted only 8 mm)
const partB = { id: 2, name: "D45_B", positions: translatePositions(d45Part, 8, 4, 0) };

const beforeEval = evaluatePlateLayout([partA, partB], vat233, CALIBRATION_PRESETS.aged_113k);
check("plate_overlap_detected", beforeEval.overlapCount > 0 && beforeEval.status === "STOP",
  "overlaps=" + beforeEval.overlapCount + " status=" + beforeEval.status);

const optRes = optimizePlateLayout([partA, partB], vat233, CALIBRATION_PRESETS.aged_113k, { minGapMm: 6.0, wallMarginMm: 4.0 });
check("plate_opt_fast", optRes.runtimeMs < 3500, "runtimeMs=" + optRes.runtimeMs);
check("plate_opt_separated_6mm", optRes.minInterPartGapAfterMm >= 6.0,
  "gap before=" + optRes.minInterPartGapBeforeMm + " mm -> after=" + optRes.minInterPartGapAfterMm + " mm");
check("plate_opt_in_bounds", optRes.after.minWallClearanceMm >= 0,
  "minWallClearanceMm=" + optRes.after.minWallClearanceMm);
check("plate_opt_margin_improved", optRes.worstPartPeelMarginAfter >= optRes.worstPartPeelMarginBefore,
  "margin before=" + optRes.worstPartPeelMarginBefore + "x -> after=" + optRes.worstPartPeelMarginAfter + "x");
check("plate_opt_load_balance_valid", optRes.loadBalanceScoreAfter >= 50 && optRes.loadBalanceScoreAfter <= 100,
  "balance before=" + optRes.loadBalanceScoreBefore + "% -> after=" + optRes.loadBalanceScoreAfter + "%");
check("plate_opt_offsets_returned", optRes.offsets.length === 2 && (Math.abs(optRes.offsets[0].dx) + Math.abs(optRes.offsets[1].dx) > 1),
  "offsets=" + JSON.stringify(optRes.offsets));

// ---------------------------------------------------------------- 2. Monte Carlo Print Confidence
console.log("\n=== 2. Monte Carlo Print Confidence Engine ===");
const mcStrong1 = runMonteCarloSim({
  partPositions: d45Part,
  supportPositions: d45Sup,
  calibration: { ...CALIBRATION_PRESETS.nominal, tipTearStrengthMPa: 24, partRimStrengthMPa: 24, adhesionStressMPa: 0.22 },
  trialCount: 80,
  seed: 4242,
  preset: "typical",
  workerCount: 2,
});
const mcStrong2 = runMonteCarloSim({
  partPositions: d45Part,
  supportPositions: d45Sup,
  calibration: { ...CALIBRATION_PRESETS.nominal, tipTearStrengthMPa: 24, partRimStrengthMPa: 24, adhesionStressMPa: 0.22 },
  trialCount: 80,
  seed: 4242,
  preset: "typical",
  workerCount: 2,
});
check("mc_seeded_reproducible",
  mcStrong1.successProbability === mcStrong2.successProbability &&
  mcStrong1.marginDistribution.p50 === mcStrong2.marginDistribution.p50,
  "p=" + mcStrong1.successProbability + " p50=" + mcStrong1.marginDistribution.p50);

const mcAged = runMonteCarloSim({
  partPositions: d45Part,
  supportPositions: d45Sup,
  calibration: CALIBRATION_PRESETS.aged_113k,
  trialCount: 120,
  seed: 4242,
  preset: "aged_film",
  workerCount: 4,
});
check("mc_strong_gt_aged",
  mcStrong1.successProbability > mcAged.successProbability,
  "strong=" + mcStrong1.successPct + "% vs aged113k=" + mcAged.successPct + "%");
check("mc_wilson_ci_valid",
  mcAged.ciLow >= 0 && mcAged.ciLow <= mcAged.successProbability &&
  mcAged.successProbability <= mcAged.ciHigh && mcAged.ciHigh <= 1,
  "CI=[" + mcAged.ciLowPct + "%, " + mcAged.ciHighPct + "%]");
check("mc_failure_modes_by_z",
  mcAged.failedCount > 0 ? mcAged.failureModesByZ.length > 0 && /^z = \d+-\d+ mm$/.test(mcAged.failureModesByZ[0].zBand) : true,
  "topMode=" + JSON.stringify(mcAged.failureModesByZ[0] || null));

const driverSum = mcAged.sensitivityDrivers.reduce((s, d) => s + d.impactPct, 0);
check("mc_sensitivity_drivers_valid",
  mcAged.sensitivityDrivers.length === 5 &&
  Math.abs(driverSum - 100) < 1.5 &&
  mcAged.sensitivityDrivers[0].impactPct >= mcAged.sensitivityDrivers[4].impactPct,
  "top=" + mcAged.sensitivityDrivers[0].label + " (" + mcAged.sensitivityDrivers[0].impactPct + "%), sum=" + driverSum.toFixed(1) + "%");

// Test N-1 redundant vs single-stem single-tip defect sensitivity
const baseModel = prepareMonteCarloModel({
  partPositions: d45Part,
  supportPositions: d45Sup,
  calibration: { ...CALIBRATION_PRESETS.nominal, partRimStrengthMPa: 60, tipTearStrengthMPa: 10, greenModulusMPa: 500 },
});
const redundantModel = {
  ...baseModel,
  contacts: baseModel.contacts.map((c) => ({ ...c, trunkCount: 2, braceSpacingMm: 12 })),
};
const singleStemModel = {
  ...baseModel,
  contacts: baseModel.contacts.map((c) => ({ ...c, trunkCount: 1, braceSpacingMm: 999 })),
};
const mcRedundant = runMonteCarloSim({ model: redundantModel, trialCount: 80, seed: 9001, preset: "aged_film" });
const mcSingle = runMonteCarloSim({ model: singleStemModel, trialCount: 80, seed: 9001, preset: "aged_film" });
check("mc_redundancy_beats_single_stem",
  mcRedundant.marginDistribution.p50 >= mcSingle.marginDistribution.p50 &&
  mcRedundant.successProbability >= mcSingle.successProbability,
  "redundant p50=" + mcRedundant.marginDistribution.p50 + "x (" + mcRedundant.successPct + "%) vs single p50=" + mcSingle.marginDistribution.p50 + "x (" + mcSingle.successPct + "%)");

// ---------------------------------------------------------------- 2b. Confidence by Z profile
console.log("\n=== 2b. Confidence by Z ===");
const cbz = mcAged.confidenceByZ || [];
check("mc_confidence_by_z_present", cbz.length >= 4 && cbz.every((e) => e.successProb >= 0 && e.successProb <= 1 && e.trialCount === mcAged.trialCount && e.passCount <= e.trialCount),
  "layers=" + cbz.length);
check("mc_confidence_by_z_sorted", cbz.every((e, i) => i === 0 || e.zMm > cbz[i - 1].zMm), cbz.map((e) => e.zMm).join(","));
const minLayer = cbz.reduce((a, e) => (e.successProb < a.successProb ? e : a), cbz[0] || { successProb: 1 });
check("mc_confidence_by_z_low_band", minLayer && minLayer.successProb <= mcAged.successProbability + 0.05 && minLayer.zMm >= 55,
  "lowest z=" + minLayer?.zMm + " mm success=" + minLayer?.successPct + "% mode=" + minLayer?.dominantMode);
const minLayerProb = cbz.length ? Math.min(...cbz.map((e) => e.successProb)) : 0;
check("mc_confidence_by_z_matches_overall", Math.abs(minLayerProb - mcAged.successProbability) < 0.08,
  "min layer=" + minLayerProb + " overall=" + mcAged.successProbability);
const mergeModel = prepareMonteCarloModel({ partPositions: d45Part, supportPositions: d45Sup, calibration: CALIBRATION_PRESETS.aged_113k });
const mergeZ = mergeModel.layers.map((l) => Number(l.zMm));
const batches = [0, 1, 2, 3].map((w) => runMonteCarloBatch({ model: mergeModel, trialCount: 30, seed: 4242, preset: "aged_film", workerIndex: w }));
const merged = aggregateMonteCarloTrials(batches.flat(), { workerCount: 4, layerZMm: mergeZ });
const manual = mergeZ.map((z, li) => batches.flat().filter((t) => t.layerMargin[li] >= 1.0).length);
check("mc_confidence_by_z_worker_merge", merged.confidenceByZ.length === mergeZ.length && merged.confidenceByZ.every((e, i) => e.passCount === manual[i] && e.trialCount === 120),
  "merged passCounts=" + merged.confidenceByZ.map((e) => e.passCount).join(","));
check("mc_confidence_by_contact", Array.isArray(mcAged.confidenceByContact) && mcAged.confidenceByContact.length > 0 && mcAged.confidenceByContact.every((c) => c.successProb >= 0 && c.successProb <= 1),
  "contacts=" + (mcAged.confidenceByContact || []).length);
console.log("confidenceByZ: " + cbz.map((e) => "z=" + e.zMm + " " + e.successPct + "% (" + e.dominantModeLabel + ")").join(" | "));

// ---------------------------------------------------------------- 3. Auto-Pose fast MC integration
console.log("\n=== 3. Auto-Pose Predicted Success % ===");
const apRes = searchAutoPose({ positions: d45Part }, { calibration: CALIBRATION_PRESETS.aged_113k, topK: 3 });
check("autopose_has_success_pct",
  apRes.recommendations.length === 3 &&
  apRes.recommendations.every((r) => Number.isFinite(r.successPct) && r.successProbability >= 0 && r.successProbability <= 1),
  "top3=" + apRes.recommendations.map((r) => r.peelMargin + "x/" + r.successPct + "%").join(", ") + " runtime=" + apRes.runtimeMs + "ms");

// ---------------------------------------------------------------- 3b. Closed-Loop Target Confidence Optimizer
console.log("\n=== 3b. Closed-Loop Target Confidence Optimizer ===");
const nomOptCal = { ...CALIBRATION_PRESETS.nominal, tipTearStrengthMPa: 24, partRimStrengthMPa: 24, adhesionStressMPa: 0.22 };
const optNom = await optimizeToTargetConfidence({
  basePositions: d45Part,
  calibration: nomOptCal,
  targetConfidence: 0.90,
  maxIterations: 4,
  screenTrials: 36,
  finalTrials: 120,
  seed: 20261221,
});
// Check multi-basin diversity (>= 3 distinct basins separated by >= 25 deg)
let minPairDeg = Infinity;
const exO = optNom.exploredOrientations || [];
for (let i = 0; i < exO.length; i++) {
  for (let j = i + 1; j < exO.length; j++) {
    const d = orientationDistanceDeg(exO[i].rotationDeg, exO[j].rotationDeg);
    if (d < minPairDeg) minPairDeg = d;
  }
}
check("opt_multi_basin_diversity",
  optNom.basinsExplored >= 3 && minPairDeg >= 25.0,
  "basins=" + optNom.basinsExplored + " minPairDeg=" + minPairDeg.toFixed(1));
check("opt_nominal_hits_target",
  optNom.targetAchieved === true && optNom.summary.overallPct >= 90 && optNom.summary.minZPct >= 90,
  "overall=" + optNom.summary.overallPct + "% minZ=" + optNom.summary.minZPct + "% worstZ=" + optNom.summary.worstZBand + " elapsed=" + optNom.elapsedMs + "ms");

// Aged 113k D45: verify it escapes the 0% bare centered baseline via multi-basin search
const optAged = await optimizeToTargetConfidence({
  basePositions: d45Part,
  calibration: CALIBRATION_PRESETS.aged_113k,
  targetConfidence: 0.90,
  maxIterations: 4,
  screenTrials: 36,
  finalTrials: 120,
  seed: 20261221,
});
check("opt_aged_beats_baseline",
  optAged.basinsExplored >= 3 && optAged.summary.overallPct > mcAged.successPct,
  "aged baseline=" + mcAged.successPct + "% -> opt=" + optAged.summary.overallPct + "% minZ=" + optAged.summary.minZPct + "% basins=" + optAged.basinsExplored + " elapsed=" + optAged.elapsedMs + "ms");

// Fixed-orientation aged 113k D45: verify bottleneck diagnosis when target cannot be reached
const optFixedPose = await optimizeToTargetConfidence({
  basePositions: d45Part,
  worldPositions: d45Part,
  calibration: CALIBRATION_PRESETS.aged_113k,
  targetConfidence: 0.90,
  allowOrientationChange: false,
  maxIterations: 2,
  screenTrials: 24,
  finalTrials: 80,
  seed: 20261221,
});
check("opt_bottleneck_reported_when_unachievable",
  optFixedPose.targetAchieved === false && typeof optFixedPose.bottleneck === "string" && optFixedPose.bottleneck.length > 20,
  "fixedPose=" + optFixedPose.summary.overallPct + "% bottleneck=" + String(optFixedPose.bottleneck).slice(0, 90));

// ---------------------------------------------------------------- 4. Remote Worker Server Smoke Test
console.log("\n=== 4. Remote Worker Server Smoke Test ===");
const server = createRemoteWorkerServer({ token: "test-secret-token" });
await new Promise((resolve) => server.listen(0, "127.0.0.1", resolve));
const addr = server.address();
const baseUrl = "http://127.0.0.1:" + addr.port;
try {
  const unauth = await fetch(baseUrl + "/health");
  check("remote_auth_enforced", unauth.status === 401, "status=" + unauth.status);

  const healthRes = await fetch(baseUrl + "/health", { headers: { Authorization: "Bearer test-secret-token" } });
  const healthJson = await healthRes.json();
  check("remote_health_ok", healthRes.status === 200 && healthJson.ok === true, JSON.stringify(healthJson));

  const mcJobRes = await fetch(baseUrl + "/jobs", {
    method: "POST",
    headers: { "Content-Type": "application/json", Authorization: "Bearer test-secret-token" },
    body: JSON.stringify({
      jobType: "monte_carlo",
      payload: {
        partPositions: { __f32b64: Buffer.from(d45Part.buffer, d45Part.byteOffset, d45Part.byteLength).toString("base64") },
        supportPositions: { __f32b64: Buffer.from(d45Sup.buffer, d45Sup.byteOffset, d45Sup.byteLength).toString("base64") },
        calibration: CALIBRATION_PRESETS.aged_113k,
        trialCount: 30,
        seed: 777,
        preset: "typical",
      },
    }),
  });
  const mcJobJson = await mcJobRes.json();
  check("remote_mc_job_ok",
    mcJobRes.status === 200 && mcJobJson.ok === true && mcJobJson.result.trialCount === 30 && mcJobJson.result.source === "remote-worker",
    "success=" + mcJobJson.result?.successPct + "% elapsed=" + mcJobJson.result?.elapsedMs + "ms");

  const plateJobRes = await fetch(baseUrl + "/jobs", {
    method: "POST",
    headers: { "Content-Type": "application/json", Authorization: "Bearer test-secret-token" },
    body: JSON.stringify({
      jobType: "plate_layout",
      payload: {
        parts: [
          { id: 1, name: "A", positions: { __f32b64: Buffer.from(d45Part.buffer, d45Part.byteOffset, d45Part.byteLength).toString("base64") } },
          { id: 2, name: "B", positions: (() => { const t = translatePositions(d45Part, 8, 4, 0); return { __f32b64: Buffer.from(t.buffer, t.byteOffset, t.byteLength).toString("base64") }; })() },
        ],
        vatConfig: vat233,
        calibration: CALIBRATION_PRESETS.aged_113k,
        options: { minGapMm: 6.0 },
      },
    }),
  });
  const plateJobJson = await plateJobRes.json();
  check("remote_plate_job_ok",
    plateJobRes.status === 200 && plateJobJson.ok === true && plateJobJson.result.minInterPartGapAfterMm >= 6.0,
    "gap=" + plateJobJson.result?.minInterPartGapAfterMm + "mm");
} finally {
  await new Promise((resolve) => server.close(resolve));
}

console.log("\nPhase 5 engine summary: " + pass + "/" + (pass + fail) + " passed, " + fail + " failed.");
process.exit(fail === 0 ? 0 : 1);
