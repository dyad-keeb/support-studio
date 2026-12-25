// verify_workflow_stage1.mjs - Stage 1 workflow balance: unified Peel / Monte Carlo physics,
// brittle-resin Weibull transition-fracture sensitivity, and Z-band support self-healing.
// Pure-JS Node test suite (no browser required). Target runtime well under 30 s.

import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import path from "node:path";

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, "..");

const { generateSupports } = await import(path.join(webRoot, "engine/support_generator.js"));
const { runPeelJob, resolvePlanContacts } = await import(path.join(webRoot, "peel_worker.js"));
const { runMonteCarloSim, prepareMonteCarloModel } = await import(path.join(webRoot, "engine/monte_carlo.js"));
const { selfHealZBands } = await import(path.join(webRoot, "engine/confidence_optimizer.js"));
const mech = await import(path.join(webRoot, "engine/support_mechanics.js"));

let pass = 0;
let fail = 0;
const check = (name, ok, detail = "") => {
  ok ? pass++ : fail++;
  console.log((ok ? "PASS " : "FAIL ") + name + (detail ? " - " + detail : ""));
};

function parseSTL(buf) {
  const dv = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
  const n = dv.getUint32(80, true);
  const out = new Float32Array(n * 9);
  let o = 84;
  for (let t = 0; t < n; t++) {
    o += 12;
    for (let k = 0; k < 9; k++) { out[t * 9 + k] = dv.getFloat32(o, true); o += 4; }
    o += 2;
  }
  return out;
}

const G = "/workspace/pose_research/tournament/gauntlet_v2/posed/";
const parts = {
  d45: parseSTL(readFileSync(path.join(webRoot, "samples/ripple_case_right_D45_part.stl"))),
  horse: parseSTL(readFileSync(G + "r1_horse_posed.stl")),
  xy: parseSTL(readFileSync(G + "r2_xy_joint_posed.stl")),
  latch: parseSTL(readFileSync(G + "r3_latch_posed.stl")),
};
const t0 = Date.now();

// ------------------------------------------------------------ 1. Unified plan contacts
const summary = {};
for (const k of ["d45", "horse"]) {
  const p = parts[k];
  const sup = generateSupports({ positions: p }, {});
  const peelPlan = runPeelJob({ part: p, supports: sup.positions, plan: sup });
  const peelMesh = runPeelJob({ part: p, supports: sup.positions });
  // Same vat / resin for both engines (the Peel tab defaults and the MC calibration differ otherwise).
  const model = prepareMonteCarloModel({ partPositions: p, supportPositions: sup.positions, plan: sup });
  const peelSame = runPeelJob({ part: p, supports: sup.positions, plan: sup, vat: model.baseVat, resin: model.baseResin });
  const mc = runMonteCarloSim({ partPositions: p, supportPositions: sup.positions, plan: sup, trialCount: 24 });
  const mcContacts = runMonteCarloSim({ partPositions: p, supportPositions: sup.positions, contacts: sup.peelContacts, trialCount: 24 });

  const dirPlan = sup.peelContacts.filter((c) => c.armSectionDirectional).length;
  check("plan_contacts_used_by_peel_" + k, peelPlan.contactSource === "plan" && peelPlan.input.contactsExtracted === sup.peelContacts.length,
    "source=" + peelPlan.contactSource + " contacts=" + peelPlan.input.contactsExtracted + "/" + sup.peelContacts.length);
  check("directional_metadata_preserved_" + k, dirPlan > 0 && peelPlan.directionalContactCount === dirPlan && model.contacts.filter((c) => c.armSectionDirectional).length === dirPlan,
    "directional contacts plan=" + dirPlan + " peel=" + peelPlan.directionalContactCount);
  const ktOk = sup.peelContacts.filter((c) => c.armSectionDirectional).every((c) => Number.isFinite(c.armSectionDirectional.transitionKt) &&
    Number.isFinite(c.armSectionDirectional.IvMm4) && Number.isFinite(c.armSectionDirectional.SvMm3));
  check("directional_Iv_Il_Sv_Sl_Kt_present_" + k, ktOk && model.contacts.some((c) => c.armSectionDirectional && c.armSectionDirectional.IlMm4 > 0 && c.armSectionDirectional.SlMm3 > 0));
  check("mesh_fallback_without_plan_" + k, peelMesh.contactSource === "mesh", "mesh min margin " + peelMesh.minMargin + "x at z " + peelMesh.worstLayerZMm);
  check("peel_mc_agree_min_margin_" + k, Math.abs(peelSame.minMargin - mc.nominalMinMargin) < 1e-9,
    "peel " + peelSame.minMargin + "x vs MC nominal " + mc.nominalMinMargin + "x");
  check("peel_mc_agree_worst_z_band_" + k, peelSame.worstLayerZMm === mc.nominalWorstZMm && peelSame.worstZBand === mc.worstZBand,
    "peel z " + peelSame.worstLayerZMm + " (" + peelSame.worstZBand + ") vs MC z " + mc.nominalWorstZMm + " (" + mc.worstZBand + ")");
  check("mc_plan_and_contacts_inputs_equivalent_" + k, mc.nominalMinMargin === mcContacts.nominalMinMargin && mc.contactSource === "plan");
  check("transition_fracture_reported_" + k, peelPlan.transitionFracture && peelPlan.transitionFracture.effectiveKt > 1 && mc.weibullTransition && Number.isFinite(mc.weibullTransitionRisk),
    "peel Kt " + peelPlan.transitionFracture?.effectiveKt + " MC Kt " + mc.effectiveKt);
  summary[k] = {
    peelPlan: peelSame.minMargin, mcNominal: mc.nominalMinMargin, z: peelSame.worstLayerZMm,
    peelMesh: peelMesh.minMargin, meshZ: peelMesh.worstLayerZMm, peelDefaultVat: peelPlan.minMargin,
  };
}
{
  // Raw imported D45 supports (no plan): mesh extraction path unchanged.
  const raw = runPeelJob({
    part: parts.d45,
    supports: readFileSync(path.join(webRoot, "samples/ripple_case_right_D45_supports.stl")),
  });
  check("raw_support_stl_falls_back_to_mesh_contacts", raw.contactSource === "mesh" && resolvePlanContacts({}) === null && raw.input.contactsExtracted > 0,
    "raw min margin " + raw.minMargin + "x");
  // Pose transform of plan contacts (translate by offset) moves contact coordinates.
  const sup = generateSupports({ positions: parts.horse }, {});
  const moved = runPeelJob({ part: parts.horse, supports: sup.positions, contacts: sup.peelContacts, contactsInPlanFrame: true, pose: { rotDeg: [0, 0, 0], offsetMm: [3, 0, 0] } });
  const base = runPeelJob({ part: parts.horse, supports: sup.positions, contacts: sup.peelContacts });
  check("plan_contacts_pose_transform_applied", Math.abs((moved.contacts.longMm[0] - base.contacts.longMm[0]) - 3) < 1e-3,
    "dx=" + (moved.contacts.longMm[0] - base.contacts.longMm[0]).toFixed(3));
}

// ------------------------------------------------------------ 2. Weibull K_t sensitivity
{
  const p = parts.latch;
  const sup = generateSupports({ positions: p }, {});
  const variant = (kind) => sup.peelContacts.map((c) => {
    if (c.kind === "blade") return { ...c };
    const { armSectionDirectional, ...rest } = c;
    if (kind === "sharp") return { ...rest, transitionKt: mech.SHARP_STEP_TRANSITION_KT };
    if (kind === "flow") return { ...rest, armSectionDirectional: { ...(armSectionDirectional || {}), transitionKt: mech.FLOW_ROUTE_TRANSITION_KT, stressMarginRatio: 1, transitionKtRatio: 1 } };
    // 1.4:1 elliptical arm: flow-route transition with the vertical section modulus gain.
    return { ...rest, armSectionDirectional: { ...(armSectionDirectional || {}), transitionKt: mech.FLOW_ROUTE_TRANSITION_KT, stressMarginRatio: Math.sqrt(1.4), transitionKtRatio: 1 } };
  });
  // Marginal stressed load: scale adhesion so the nominal margin sits near the failure threshold.
  const stressedResin = { adhesionToughnessNPerMm: mech.DEFAULT_RESIN_PARAMS.adhesionToughnessNPerMm * 1.0 };
  const out = {};
  for (const kind of ["sharp", "flow", "elliptical"]) {
    const contacts = variant(kind);
    const a = runMonteCarloSim({ partPositions: p, supportPositions: sup.positions, contacts, trialCount: 60, seed: 4242, resin: stressedResin });
    const b = runMonteCarloSim({ partPositions: p, supportPositions: sup.positions, contacts, trialCount: 60, seed: 4242, resin: stressedResin });
    const peel = runPeelJob({ part: p, supports: sup.positions, contacts });
    out[kind] = {
      kt: a.effectiveKt,
      risk: a.weibullTransition.meanTransitionRisk,
      worstRisk: a.weibullTransitionRisk,
      rate: a.weibullTransition.trialTransitionFailureRate,
      deterministic: JSON.stringify(a.weibullTransition) === JSON.stringify(b.weibullTransition) && JSON.stringify(a.marginDistribution) === JSON.stringify(b.marginDistribution),
      peelRisk: peel.transitionFracture.weibullTransitionRisk,
      p50: a.marginDistribution.p50,
      nominal: a.nominalMinMargin,
    };
  }
  console.log("WEIBULL " + JSON.stringify(out));
  check("weibull_effective_kt_orders_sharp_flow_elliptical", out.sharp.kt > out.flow.kt && out.flow.kt > out.elliptical.kt,
    "Kt sharp=" + out.sharp.kt + " flow=" + out.flow.kt + " elliptical=" + out.elliptical.kt);
  check("weibull_transition_risk_differentiates_variants", out.sharp.risk > out.flow.risk && out.flow.risk > out.elliptical.risk,
    "risk sharp=" + out.sharp.risk + " flow=" + out.flow.risk + " elliptical=" + out.elliptical.risk);
  check("weibull_deterministic_same_seed", out.sharp.deterministic && out.flow.deterministic && out.elliptical.deterministic);
  check("weibull_modulus_default_8", mech.DEFAULT_WEIBULL_MODULUS === 8);
  // Healthy nominal case: high margin keeps transition risk negligible.
  const healthy = mech.summarizeTransitionFracture([{ kind: "tip", transitionKt: 2.65 }], [6.0]);
  check("weibull_healthy_nominal_low_risk", healthy.weibullTransitionRisk < 0.01, "risk=" + healthy.weibullTransitionRisk);
  summary.weibull = out;
}

// ------------------------------------------------------------ 3. Z-band self-healing
{
  const p = parts.xy;
  const heal = selfHealZBands({ positions: p, targetMargin: 1.0, maxPasses: 3, trialCount: 30 });
  console.log("HEAL " + JSON.stringify({ baseline: heal.baseline, healed: heal.healed, gain: heal.marginGain, resinDeltaPct: heal.resinDeltaPct, passes: heal.healingPasses, stop: heal.stopReason, ms: heal.elapsedMs }));
  check("zband_heal_raises_min_margin", heal.healed.minMargin > heal.baseline.minMargin + 0.02,
    "min margin " + heal.baseline.minMargin + "x -> " + heal.healed.minMargin + "x");
  check("zband_heal_modest_resin_overhead", heal.resinDeltaPct < 15, "resin delta " + heal.resinDeltaPct + "%");
  check("zband_heal_pass_count_capped", heal.healingPasses >= 1 && heal.healingPasses <= 3, "passes=" + heal.healingPasses + " stop=" + heal.stopReason);
  check("zband_heal_never_worse_than_baseline", heal.healed.minMargin >= heal.baseline.minMargin);
  const local = heal.reinforceZBands.length > 0 && heal.reinforceZBands.every((b) => b.zMaxMm - b.zMinMm <= 12.01);
  check("zband_heal_bands_are_local", local, JSON.stringify(heal.reinforceZBands));
  const plain = generateSupports({ positions: p }, {});
  const same = generateSupports({ positions: p }, { reinforceZBands: [] });
  check("reinforce_zbands_empty_is_noop", plain.positions.length === same.positions.length && plain.stats.tipCount === same.stats.tipCount);
  summary.heal = { baseline: heal.baseline, healed: heal.healed, resinDeltaPct: heal.resinDeltaPct, passes: heal.healingPasses, stop: heal.stopReason };
}

console.log("SUMMARY_JSON " + JSON.stringify(summary));
console.log("RUNTIME_MS " + (Date.now() - t0));
console.log("SUMMARY: " + pass + " PASS, " + fail + " FAIL");
process.exit(fail ? 1 : 0);
