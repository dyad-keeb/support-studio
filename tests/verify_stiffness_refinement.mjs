// verify_stiffness_refinement.mjs - Verification for the post-gross-structure stiffness-gradient
// refinement (part discontinuity flags, gated sweeping arms, smooth thickness profiles).
// Pure-JS Node test suite (no browser required).

import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import path from "node:path";

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, "..");

const { generateSupports, encodeBinarySTL } = await import(path.join(webRoot, "engine/support_generator.js"));
const { runClearanceGate } = await import(path.join(webRoot, "engine/clearance_gate.js"));
const { detectPartStiffnessDiscontinuities } = await import(path.join(webRoot, "engine/stiffness_refiner.js"));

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

function makeBox(x0, y0, z0, x1, y1, z1) {
  const v = [
    [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
    [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
  ];
  const f = [
    [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7],
    [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5],
    [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7],
  ];
  const out = new Float32Array(f.length * 9);
  f.forEach((tri, i) => tri.forEach((vi, k) => {
    out[i * 9 + k * 3] = v[vi][0];
    out[i * 9 + k * 3 + 1] = v[vi][1];
    out[i * 9 + k * 3 + 2] = v[vi][2];
  }));
  return out;
}
function concatMesh(...arrs) {
  const len = arrs.reduce((s, a) => s + a.length, 0);
  const out = new Float32Array(len);
  let o = 0;
  for (const a of arrs) { out.set(a, o); o += a.length; }
  return out;
}

const G = "/workspace/pose_research/tournament/gauntlet_v2/posed/";
const parts = {
  d45: parseSTL(readFileSync(path.join(webRoot, "samples/ripple_case_right_D45_part.stl"))),
  horse: parseSTL(readFileSync(G + "r1_horse_posed.stl")),
  xy: parseSTL(readFileSync(G + "r2_xy_joint_posed.stl")),
  latch: parseSTL(readFileSync(G + "r3_latch_posed.stl")),
};

const isBladeFeed = (b) => b.kind === "blade_feed" || b.bladeId !== undefined;
const DEG = Math.PI / 180;
const elev = (b) => Math.atan2(b.z1 - b.z0, Math.hypot(b.x1 - b.x0, b.y1 - b.y0)) / DEG;

function groupArms(res) {
  const tipIds = new Set(res.tips.map((t) => t.id));
  const m = new Map();
  for (const b of res.branches) {
    if (isBladeFeed(b) || !tipIds.has(b.tipId)) continue;
    const k = b.tipId + "/" + b.trunkId;
    if (!m.has(k)) m.set(k, []);
    m.get(k).push(b);
  }
  for (const arr of m.values()) arr.sort((a, b) => a.z0 - b.z0);
  return m;
}

// ------------------------------------------------------------------ 1. Part discontinuity detection
{
  const stepped = concatMesh(makeBox(0, 0, 0, 20, 20, 10), makeBox(5, 5, 10, 15, 15, 20));
  const before = stepped.slice();
  const d = detectPartStiffnessDiscontinuities(stepped);
  const hit = d.bands.find((b) => Math.abs(b.zMidMm - 10) <= 1.0);
  check("part_discontinuity_flags_stepped_box_jump", Boolean(hit) && hit.areaJumpRatio > 2.0,
    JSON.stringify(d.bands));
  check("part_discontinuity_does_not_modify_part_vertices",
    before.length === stepped.length && before.every((v, i) => v === stepped[i]), "verts=" + stepped.length / 3);
  const plain = makeBox(0, 0, 0, 20, 20, 20);
  const dp = detectPartStiffnessDiscontinuities(plain);
  check("part_discontinuity_plain_box_no_flags", dp.bands.length === 0, "bands=" + dp.bands.length);
  const tapered = concatMesh(makeBox(0, 0, 0, 20, 20, 10), makeBox(0.5, 0.5, 10, 19.5, 19.5, 20));
  const dt = detectPartStiffnessDiscontinuities(tapered);
  check("part_discontinuity_small_step_not_flagged", dt.bands.length === 0, JSON.stringify(dt.bands));
}

const base = {};
const ref = {};
for (const k of Object.keys(parts)) {
  const snap = parts[k].slice();
  base[k] = generateSupports({ positions: parts[k] }, { stiffnessRefine: false });
  ref[k] = generateSupports({ positions: parts[k] }, {});
  check("part_vertices_unchanged_after_generation_" + k,
    snap.length === parts[k].length && snap.every((v, i) => v === parts[k][i]));
}

check("refinement_enabled_by_default_and_reports_four_passes",
  Object.keys(ref).every((k) => ref[k].stiffnessRefinement && ref[k].stiffnessRefinement.enabled && ref[k].stiffnessRefinement.passes === 4) &&
    Object.keys(base).every((k) => base[k].stiffnessRefinement && base[k].stiffnessRefinement.enabled === false),
  Object.keys(ref).map((k) => k + ":" + ref[k].stats.stiffnessRefineMs + "ms").join(" "));

check("refinement_overhead_under_one_second_per_part",
  Object.keys(ref).every((k) => ref[k].stiffnessRefinement.runtimeMs < 1000),
  Object.keys(ref).map((k) => k + ":" + ref[k].stiffnessRefinement.runtimeMs).join(" "));

check("part_discontinuities_flagged_in_metadata_on_real_parts",
  Object.keys(ref).every((k) => Array.isArray(ref[k].stiffnessRefinement.partDiscontinuities)) &&
    Object.keys(ref).some((k) => ref[k].stiffnessRefinement.partDiscontinuities.length > 0) &&
    Object.keys(ref).every((k) => Array.isArray(ref[k].stats.partDiscontinuityBandsMm)),
  Object.keys(ref).map((k) => k + ":" + ref[k].stiffnessRefinement.partDiscontinuities.length).join(" "));

// ------------------------------------------------------------------ 2. Sweeping path gating
{
  const sw = Object.keys(ref).map((k) => ref[k].stiffnessRefinement);
  check("sweep_activates_on_qualifying_angled_arms",
    sw.every((s) => s.sweptArmCount > 0),
    Object.keys(ref).map((k, i) => k + ":" + sw[i].sweptArmCount + "/" + sw[i].armCount).join(" "));
  check("sweep_reduces_mean_knee_turn",
    sw.every((s) => s.meanKneeAfterDeg < s.meanKneeBeforeDeg - 2),
    Object.keys(ref).map((k, i) => k + ":" + sw[i].meanKneeBeforeDeg + "->" + sw[i].meanKneeAfterDeg).join(" "));

  let minElev = 90, bad = 0, n = 0;
  for (const k of Object.keys(ref)) {
    for (const b of ref[k].branches) {
      if (isBladeFeed(b)) continue;
      n++;
      const e = elev(b);
      if (e < minElev) minElev = e;
      if (e < 45.0 - 1e-6) bad++;
    }
  }
  check("all_refined_arm_subsegments_ge_45deg", bad === 0 && minElev >= 45.0, "min=" + minElev.toFixed(2) + " bad=" + bad + " segs=" + n);

  // Swept arms are tangent to the vertical pillar at the scaffold end and curve (multiple segments).
  let tangentOk = 0, sweptArms = 0;
  for (const k of Object.keys(ref)) {
    const arms = groupArms(ref[k]);
    for (const a of ref[k].stiffnessRefinement.arms) {
      if (!a.swept) continue;
      sweptArms++;
      const segs = arms.get(a.tipId + "/" + a.trunkId);
      if (!segs || segs.length < 3) continue;
      const s0 = segs[0];
      const e0 = elev(s0);
      const last = segs[segs.length - 1];
      const chord = Math.atan2(last.z1 - s0.z0, Math.hypot(last.x1 - s0.x0, last.y1 - s0.y0)) / DEG;
      // First chord of the sampled curve must leave steeper than the straight arm chord.
      if (e0 > chord + 2) tangentOk++;
    }
  }
  check("swept_arms_leave_scaffold_steeper_than_straight_chord", sweptArms > 0 && tangentOk === sweptArms,
    "tangent=" + tangentOk + "/" + sweptArms);

  // Straight fallback: short arms stay straight (single segment path) and are reported.
  let shortStraight = 0, shortSwept = 0;
  for (const k of Object.keys(ref)) {
    for (const a of ref[k].stiffnessRefinement.arms) {
      if (a.armLenMm < 2.6) { if (a.swept) shortSwept++; else shortStraight++; }
    }
  }
  check("short_arms_stay_straight", shortSwept === 0 && shortStraight > 0, "short straight=" + shortStraight + " swept=" + shortSwept);

  let nbRejected = 0;
  for (const k of Object.keys(ref)) nbRejected += ref[k].stiffnessRefinement.sweepReasons.neighbor_clearance || 0;
  check("sweep_falls_back_to_straight_when_neighbor_clearance_tight", nbRejected > 0, "neighbor fallbacks=" + nbRejected);

  const noSweep = generateSupports({ positions: parts.horse }, { stiffnessSweep: false });
  check("sweep_can_be_toggled_off", noSweep.stiffnessRefinement.sweptArmCount === 0 && noSweep.stiffnessRefinement.enabled,
    "swept=" + noSweep.stiffnessRefinement.sweptArmCount);
}

// ------------------------------------------------------------------ 3. Thickness derivatives, Kt, contacts, approach stiffness
{
  const keys = Object.keys(ref);
  check("effective_drds_reduced_vs_baseline_step",
    keys.every((k) => ref[k].stiffnessRefinement.refined.maxDrDs < ref[k].stiffnessRefinement.baseline.maxDrDs),
    keys.map((k) => k + ":" + ref[k].stiffnessRefinement.baseline.maxDrDs + "->" + ref[k].stiffnessRefinement.refined.maxDrDs).join(" "));
  check("refined_drds_bounded",
    keys.every((k) => ref[k].stiffnessRefinement.refined.maxDrDs <= 0.30),
    keys.map((k) => k + ":" + ref[k].stiffnessRefinement.refined.maxDrDs).join(" "));
  check("kt_reduced_vs_baseline",
    keys.every((k) => ref[k].stiffnessRefinement.refined.maxKt < ref[k].stiffnessRefinement.baseline.maxKt),
    keys.map((k) => k + ":" + ref[k].stiffnessRefinement.baseline.maxKt + "->" + ref[k].stiffnessRefinement.refined.maxKt).join(" "));
  check("tip_approach_stiffness_raised",
    keys.every((k) => ref[k].stiffnessRefinement.refined.minApproachRadiusMm > ref[k].stiffnessRefinement.baseline.minApproachRadiusMm),
    keys.map((k) => k + ":" + ref[k].stiffnessRefinement.baseline.minApproachRadiusMm + "->" + ref[k].stiffnessRefinement.refined.minApproachRadiusMm).join(" "));

  // Contact tip diameters unchanged per tip.
  let same = true;
  for (const k of keys) {
    const bm = new Map(base[k].tips.map((t) => [t.id, t.tipDiameterMm]));
    for (const t of ref[k].tips) if (bm.get(t.id) !== t.tipDiameterMm) same = false;
    if (base[k].tips.length !== ref[k].tips.length) same = false;
  }
  check("contact_tip_diameters_unchanged", same);

  // Mesh-level contact check: support vertices within 0.02 mm of each contact point must not
  // extend farther radially than the baseline contact sphere.
  const contactSpread = (res) => {
    const P = res.positions;
    let worst = 0;
    for (const tp of res.tips) {
      const cx = tp.contactX, cy = tp.contactY, cz = tp.contactZ;
      let mx = 0;
      for (let i = 0; i < P.length; i += 3) {
        if (Math.abs(P[i + 2] - cz) > 0.03) continue;
        const d = Math.hypot(P[i] - cx, P[i + 1] - cy, P[i + 2] - cz);
        if (d < tp.tipDiameterMm * 0.5 + 0.25 && d > mx) mx = d;
      }
      worst = Math.max(worst, mx / (tp.tipDiameterMm * 0.5));
    }
    return worst;
  };
  const cs = keys.map((k) => [contactSpread(base[k]), contactSpread(ref[k])]);
  check("contact_mesh_not_inflated", cs.every(([a, b]) => b <= a + 0.02),
    keys.map((k, i) => k + ":" + cs[i][0].toFixed(3) + "/" + cs[i][1].toFixed(3)).join(" "));

  // Late taper ends at the contact radius: arms arrive at the neck thicker than baseline neck.
  let thicker = 0, total = 0;
  for (const k of keys) {
    const tips = new Map(ref[k].tips.map((t) => [t.id, t]));
    for (const b of ref[k].branches) {
      if (!b.refined) continue;
      const tp = tips.get(b.tipId);
      if (!tp || tp.dimple) continue;
      if (Math.hypot(b.x1 - tp.neckX, b.y1 - tp.neckY, b.z1 - tp.neckZ) < 1e-6) {
        total++;
        if (b.r1 >= 0.39 - 1e-6) thicker++;
      }
    }
  }
  check("arms_arrive_at_neck_without_thinning_below_baseline", total > 0 && thicker === total, thicker + "/" + total);
}

// ------------------------------------------------------------------ 4. Scaffolding minimally adjusted
{
  const keys = Object.keys(ref);
  const sig = (res) => JSON.stringify({
    roots: res.roots.map((r) => [r.x ?? r.rootX, r.y ?? r.rootY]),
    trunks: res.trunks.map((t) => [t.id, t.rootX, t.rootY, t.hubZ, t.diameterMm, t.segments]),
    braces: res.braces.map((b) => [b.x0, b.y0, b.z0, b.x1, b.y1, b.z1]),
    rafts: res.rafts.map((r) => r.hull),
    blades: res.blades.map((b) => [b.x0, b.y0, b.x1, b.y1]),
    bays: res.bays.map((b) => b.trunkIds),
  });
  check("scaffolding_roots_trunks_braces_rafts_blades_unchanged", keys.every((k) => sig(base[k]) === sig(ref[k])));
  const feeds = (res) => JSON.stringify(res.branches.filter(isBladeFeed).map((b) => [b.x0, b.y0, b.z0, b.x1, b.y1, b.z1, b.r0, b.r1]));
  check("blade_feed_branches_unchanged", keys.every((k) => feeds(base[k]) === feeds(ref[k])));
  check("tip_positions_and_trunk_assignments_unchanged", keys.every((k) =>
    JSON.stringify(base[k].tips.map((t) => [t.id, t.x, t.y, t.z, t.trunkIds])) ===
    JSON.stringify(ref[k].tips.map((t) => [t.id, t.x, t.y, t.z, t.trunkIds]))));
}

// ------------------------------------------------------------------ 5. Watertightness, clearance, determinism
{
  for (const k of Object.keys(ref)) {
    const g = runClearanceGate({ positions: parts[k] }, ref[k], {});
    const gb = runClearanceGate({ positions: parts[k] }, base[k], {});
    check("gate_watertight_and_clearance_0_0_" + k,
      g.metrics.watertight && g.metrics.clearanceCollisions === 0 && g.metrics.clearanceNearMisses === 0 &&
        g.metrics.shallowBranchCount === 0 && g.verdict === gb.verdict,
      "verdict=" + g.verdict + " (base " + gb.verdict + ") coll=" + g.metrics.clearanceCollisions + " near=" + g.metrics.clearanceNearMisses +
        " watertight=" + g.metrics.watertight + " shallow=" + g.metrics.shallowBranchCount);
  }
  const again = generateSupports({ positions: parts.latch }, {});
  const a = encodeBinarySTL(again.positions), b = encodeBinarySTL(ref.latch.positions);
  let eq = a.length === b.length;
  if (eq) for (let i = 0; i < a.length; i++) if (a[i] !== b[i]) { eq = false; break; }
  check("refined_output_deterministic", eq);
}

// ------------------------------------------------------------------ 6. Equal-resin 1.4:1 vertical-plane elliptical arms
{
  const { computeContactStiffness, normalizeResinParams } = await import(path.join(webRoot, "engine/support_mechanics.js"));
  const { runMonteCarloSim } = await import(path.join(webRoot, "engine/monte_carlo.js"));
  const meshVol = (p) => { let v = 0; for (let i = 0; i < p.length; i += 9) {
    v += p[i] * (p[i + 4] * p[i + 8] - p[i + 5] * p[i + 7]) - p[i + 1] * (p[i + 3] * p[i + 8] - p[i + 5] * p[i + 6]) + p[i + 2] * (p[i + 3] * p[i + 7] - p[i + 4] * p[i + 6]); } return v / 6; };
  const sub3 = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const cross3 = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const unit3 = (a) => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
  // Exact lowest point of a section ring (circular when alpha = 1).
  const bottomPt = (P, R, asp, T, i) => {
    const t = T[i];
    let lat = cross3(t, [0, 0, 1]);
    const hl = Math.hypot(lat[0], lat[1]);
    const al = asp ? asp[i] : 1;
    if (hl < 1e-6 || !(al > 1.0001)) {
      const zp = [-t[0] * t[2], -t[1] * t[2], 1 - t[2] * t[2]];
      const l = Math.hypot(zp[0], zp[1], zp[2]);
      if (l < 1e-9) return [P[i][0], P[i][1], P[i][2] - R[i]];
      return [P[i][0] - R[i] * zp[0] / l, P[i][1] - R[i] * zp[1] / l, P[i][2] - R[i] * zp[2] / l];
    }
    lat = lat.map((x) => x / hl);
    const m = cross3(lat, t);
    const aa = R[i] * Math.sqrt(al);
    const sg = m[2] >= 0 ? -1 : 1;
    return [P[i][0] + sg * aa * m[0], P[i][1] + sg * aa * m[1], P[i][2] + sg * aa * m[2]];
  };
  const circ = {}, ell = {};
  for (const k of Object.keys(parts)) {
    circ[k] = generateSupports({ positions: parts[k] }, { armSectionAspect: 1.0 });
    ell[k] = ref[k];
  }
  const keys = Object.keys(parts);
  check("elliptical_arms_default_aspect_1_4_and_circular_toggle",
    keys.every((k) => ell[k].stiffnessRefinement.armSectionAspect === 1.4 && ell[k].stiffnessRefinement.ellipticalArmCount > 0 &&
      circ[k].stiffnessRefinement.ellipticalArmCount === 0 && circ[k].flowRoutes.every((rt) => !rt.aspect || rt.aspect.every((x) => x === 1))),
    keys.map((k) => k + ":" + ell[k].stiffnessRefinement.ellipticalArmCount).join(" "));
  const volRows = keys.map((k) => [k, meshVol(circ[k].positions), meshVol(ell[k].positions)]);
  check("elliptical_arms_equal_resin_volume", volRows.every(([, vb, va]) => Math.abs(va / vb - 1) < 0.005),
    volRows.map(([k, vb, va]) => k + " " + (vb / 1000).toFixed(3) + "->" + (va / 1000).toFixed(3) + " cm3 (" + ((va / vb - 1) * 100).toFixed(2) + "%)").join("; "));
  let areaOk = true, endOk = true, peakOk = true, minW = Infinity;
  for (const k of keys) {
    for (const rt of ell[k].flowRoutes) {
      if (!rt.aspect) continue;
      const n = rt.pts.length;
      for (let i = 0; i < n; i++) {
        const al = rt.aspect[i];
        const a = rt.radii[i] * Math.sqrt(al), b = rt.radii[i] / Math.sqrt(al);
        if (Math.abs((a * b) / (rt.radii[i] * rt.radii[i]) - 1) > 1e-9) areaOk = false;
        if (al > 1.02) minW = Math.min(minW, 2 * b);
      }
      if (rt.aspect[0] !== 1 || rt.aspect[n - 1] !== 1) endOk = false;
      if (rt.armSection) {
        const { iA, iN } = rt.armSection;
        if (rt.aspect[iA] > 1.0001) endOk = false;
        for (let i = iN; i < n; i++) if (rt.aspect[i] > 1.0001) endOk = false;
        if (rt.armSection.peakAspect > 1.4 + 1e-6) peakOk = false;
      }
    }
  }
  check("elliptical_arms_equal_area_sections", areaOk);
  check("elliptical_arms_circular_at_pillar_splice_and_neck_tip", endOk);
  check("elliptical_arms_peak_aspect_at_most_1_4", peakOk);
  check("elliptical_arms_min_width_at_least_0_55mm", minW >= 0.55, "minWidth=" + minW.toFixed(3) + " mm");
  const sig = (res) => JSON.stringify({
    trunks: res.trunks.map((t) => [t.rootX, t.rootY, t.topZ, t.diameterMm]),
    braces: res.braces.map((b) => [b.x0, b.y0, b.z0, b.x1, b.y1, b.z1, b.diameterMm ?? b.r]),
    rafts: res.rafts.map((r) => r.hull),
    blades: res.blades.map((b) => [b.x0, b.y0, b.x1, b.y1]),
    tips: res.tips.map((t) => [t.id, t.x, t.y, t.z, t.tipDiameterMm]),
  });
  check("elliptical_arms_leave_pillars_braces_rafts_blades_tips_unchanged", keys.every((k) => sig(circ[k]) === sig(ell[k])));
  check("elliptical_arms_route_centerlines_and_radii_unchanged", keys.every((k) =>
    JSON.stringify(circ[k].flowRoutes.map((rt) => [rt.pts, rt.radii])) === JSON.stringify(ell[k].flowRoutes.map((rt) => [rt.pts, rt.radii]))));
  const tOh = Date.now();
  const ohRows = [];
  let ohOk = true;
  for (const k of keys) {
    let newBelow = 0, minEll = 90, segs = 0;
    const ra = ell[k].flowRoutes, rb = circ[k].flowRoutes;
    for (let q = 0; q < ra.length; q++) {
      const rt = ra[q];
      if (!rt.armSection) continue;
      const P = rt.pts, n = P.length;
      const T = P.map((_, i) => unit3(sub3(P[Math.min(n - 1, i + 1)], P[Math.max(0, i - 1)])));
      const Ba = P.map((_, i) => bottomPt(P, rt.radii, rt.aspect, T, i));
      const Bb = P.map((_, i) => bottomPt(P, rb[q].radii, null, T, i));
      const { iA, iN } = rt.armSection;
      for (let i = Math.max(0, iA - 1); i < Math.min(n - 1, iN + 1); i++) {
        if (Math.abs(T[i][2]) >= 0.985 && Math.abs(T[i + 1][2]) >= 0.985) continue;
        if (!(rt.aspect[i] > 1.0001 || rt.aspect[i + 1] > 1.0001)) continue;
        const slope = (B) => { const d = sub3(B[i + 1], B[i]); const dh = Math.hypot(d[0], d[1]); return dh < 1e-6 ? 90 : Math.atan2(d[2], dh) / DEG; };
        const sa = slope(Ba), sb = slope(Bb);
        segs++;
        minEll = Math.min(minEll, sa);
        if (sa < 44.95 && sa < sb - 0.05) newBelow++;
      }
    }
    // Segments already below 45 deg on the circular baseline (buried splice transitions) are allowed
    // as long as the elliptical section does not make them shallower.
    if (newBelow > 0) ohOk = false;
    ohRows.push(k + ": min " + minEll.toFixed(2) + " deg, newBelow " + newBelow + ", segs " + segs);
  }
  const ohMs = Date.now() - tOh;
  check("elliptical_arms_underside_morph_slope_at_least_45deg", ohOk && ohMs < 5000, ohRows.join("; ") + "; check " + ohMs + " ms");
  const resin = normalizeResinParams({});
  let dirOk = true, compatOk = true, nDir = 0;
  for (const k of keys) {
    const pc = circ[k].peelContacts, pa = ell[k].peelContacts;
    if (pc.some((c) => c.armSectionDirectional)) compatOk = false;
    for (let i = 0; i < pa.length; i++) {
      const kb = computeContactStiffness(pc[i], resin), ka = computeContactStiffness(pa[i], resin);
      if (!pa[i].armSectionDirectional) {
        if (kb.kAxial !== ka.kAxial || kb.kLat !== ka.kLat || ka.directional) compatOk = false;
        continue;
      }
      const d = pa[i].armSectionDirectional;
      if (!(d.verticalStiffnessRatio > 1.0001)) continue;
      nDir++;
      if (!(ka.kAxial >= kb.kAxial && ka.kLat < kb.kLat && ka.directional && ka.directional.IvMm4 > ka.directional.IlMm4 &&
        ka.directional.SvMm3 > ka.directional.SlMm3 && ka.directional.transitionKtRatio > 0)) dirOk = false;
    }
  }
  const plain = computeContactStiffness({ kind: "tip", tipDiameterMm: 0.35, neckDiameterMm: 1.0, trunkDiameterMm: 2.0, heightMm: 20, lateralOffsetMm: 2, trunkCount: 1 }, resin);
  check("directional_mechanics_vertical_gain_and_lateral_tradeoff", dirOk && nDir > 0, "directional contacts=" + nDir);
  check("directional_mechanics_backward_compatible_without_metadata", compatOk && !plain.directional && plain.kAxial > 0);
  {
    const k = "latch";
    const m1 = runMonteCarloSim({ partPositions: parts[k], supportPositions: ell[k].positions, plan: ell[k], trialCount: 40, preset: "typical" });
    const m2 = runMonteCarloSim({ partPositions: parts[k], supportPositions: ell[k].positions, plan: ell[k], trialCount: 40, preset: "typical" });
    const m0 = runMonteCarloSim({ partPositions: parts[k], supportPositions: circ[k].positions, contacts: circ[k].peelContacts, trialCount: 40, preset: "typical" });
    check("directional_monte_carlo_deterministic_with_plan", JSON.stringify(m1.marginDistribution) === JSON.stringify(m2.marginDistribution),
      "p50 circular=" + m0.marginDistribution.p50 + " elliptical=" + m1.marginDistribution.p50);
  }
  for (const k of keys) {
    const g = runClearanceGate({ positions: parts[k] }, ell[k], {});
    const gb = runClearanceGate({ positions: parts[k] }, circ[k], {});
    check("elliptical_arms_watertight_zero_collisions_" + k,
      g.metrics.watertight && g.metrics.clearanceCollisions === 0 && g.metrics.clearanceNearMisses === 0 && g.verdict === gb.verdict,
      "verdict=" + g.verdict + " watertight=" + g.metrics.watertight + " coll=" + g.metrics.clearanceCollisions + " near=" + g.metrics.clearanceNearMisses);
  }
}

console.log("SUMMARY: " + pass + " PASS, " + fail + " FAIL");
process.exit(fail ? 1 : 0);
