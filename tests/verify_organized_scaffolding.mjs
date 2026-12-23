// verify_organized_scaffolding.mjs - Verification for Milestone 2 (Steps 6-10)
// Pure-JS Node test suite (no browser required).

import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import path from "node:path";

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, "..");

const { generateSupports, DEFAULT_SUPPORT_OPTIONS } = await import(path.join(webRoot, "engine/support_generator.js"));
const { runClearanceGate } = await import(path.join(webRoot, "engine/clearance_gate.js"));
const { baysAreNonOverlapping, pointInBay, isTrunkVertical } = await import(path.join(webRoot, "engine/pillar_bays.js"));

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

// Fixtures
const flatBox = makeBox(80, 50, 10, 120, 80, 22);
const overhangMesh = concatMesh(
  makeBox(80, 60, 0, 92, 72, 24),
  makeBox(80, 60, 18, 122, 72, 24),
  makeBox(112, 62, 10, 120, 70, 18)
);
const d45 = parseSTL(readFileSync(path.join(webRoot, "samples/ripple_case_right_D45_part.stl")));
const catPath = process.env.CAT_STL || "/workspace/cat_sculpture/grooming_cat_v2_90mm_solid.stl";
function centerOnPlate(pos, px = 116.5, py = 71, liftZ = 0) {
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity, minZ = Infinity;
  for (let i = 0; i < pos.length; i += 3) {
    if (pos[i] < minX) minX = pos[i];
    if (pos[i] > maxX) maxX = pos[i];
    if (pos[i + 1] < minY) minY = pos[i + 1];
    if (pos[i + 1] > maxY) maxY = pos[i + 1];
    if (pos[i + 2] < minZ) minZ = pos[i + 2];
  }
  const dx = px - 0.5 * (minX + maxX);
  const dy = py - 0.5 * (minY + maxY);
  const dz = liftZ - minZ;
  const out = pos.slice();
  for (let i = 0; i < out.length; i += 3) { out[i] += dx; out[i + 1] += dy; out[i + 2] += dz; }
  return out;
}
const cat = centerOnPlate(parseSTL(readFileSync(catPath)), 116.5, 71, 0);

// Run generation
const fbRes = generateSupports({ positions: flatBox }, { bladeMode: "off" });
const ovRes = generateSupports({ positions: overhangMesh }, { bladeMode: "off" });
const d45Res = generateSupports({ positions: d45 }, {});
const d45Res2 = generateSupports({ positions: d45 }, {});
const catRes = generateSupports({ positions: cat }, {});

// ================================================================= Step 6: Slice-based tip detection
check(
  "step6_slice_meta_exposed",
  Boolean(d45Res.sliceTips && d45Res.sliceTips.method === "z-slice" && d45Res.sliceTips.sliceCount > 0),
  JSON.stringify(d45Res.sliceTips)
);
check(
  "step6_flat_box_slice_islands_full_coverage",
  fbRes.tips.length >= 16 && fbRes.tips.every((t) => t.source === "slice_island" && Math.abs(t.z - 10) < 0.2),
  "tips=" + fbRes.tips.length + " sources=" + new Set(fbRes.tips.map((t) => t.source)).size
);
check(
  "step6_overhang_prong_catches_island_and_cantilever",
  ovRes.tips.some((t) => t.source === "slice_island" && t.z < 11) &&
    ovRes.tips.some((t) => t.source === "slice_overhang" && Math.abs(t.z - 18) < 0.6),
  "islands=" + ovRes.tips.filter((t) => t.source === "slice_island").length +
    " overhangs=" + ovRes.tips.filter((t) => t.source === "slice_overhang").length
);
check(
  "step6_d45_uses_slice_tips_and_fast",
  d45Res.stats.sliceIslandTipCount + d45Res.stats.sliceOverhangTipCount >= 10 && d45Res.stats.runtimeMs < 10000,
  "tips=" + d45Res.stats.tipCount +
    " sliceIslands=" + d45Res.stats.sliceIslandTipCount +
    " sliceOverhangs=" + d45Res.stats.sliceOverhangTipCount +
    " ms=" + d45Res.stats.runtimeMs
);
check(
  "step6_d45_deterministic_tips",
  d45Res.tips.length === d45Res2.tips.length &&
    d45Res.tips.every((t, i) =>
      Math.abs(t.x - d45Res2.tips[i].x) < 1e-4 &&
      Math.abs(t.y - d45Res2.tips[i].y) < 1e-4 &&
      Math.abs(t.z - d45Res2.tips[i].z) < 1e-4
    ),
  "tips=" + d45Res.tips.length
);
check(
  "step6_cat_slice_tips_fast",
  catRes.tips.length >= 4 && catRes.stats.runtimeMs < 5000,
  "tips=" + catRes.stats.tipCount +
    " sliceOverhangs=" + catRes.stats.sliceOverhangTipCount +
    " ms=" + catRes.stats.runtimeMs
);
check(
  "step6_d45_printability_pass",
  d45Res.printability.printable === true &&
    runClearanceGate({ positions: d45, tags: null }, d45Res, {}).checks.find((c) => c.id === "printability")?.status === "PASS",
  "printable=" + d45Res.printability.printable
);

// ================================================================= Step 7: Graded tips in even rows & local pillar bays
check(
  "step7_all_tips_assigned_valid_bay",
  [fbRes, ovRes, d45Res, catRes].every((r) =>
    Array.isArray(r.bays) &&
    r.bays.length > 0 &&
    r.tips.every((t) =>
      Number.isInteger(t.bayId) &&
      t.bayId >= 0 &&
      t.bayId < r.bays.length &&
      pointInBay(t.x, t.y, r.bays[t.bayId], 1e-3)
    )
  ),
  "bays(fb/ov/d45/cat)=" + [fbRes, ovRes, d45Res, catRes].map((r) => r.bays.length).join("/")
);
check(
  "step7_bays_non_overlapping",
  [fbRes, ovRes, d45Res, catRes].every((r) => baysAreNonOverlapping(r.bays)),
  "all non-overlapping"
);
check(
  "step7_graded_tip_classes_present",
  d45Res.tips.every((t) => t.tipGrade === "heavy" || t.tipGrade === "medium" || t.tipGrade === "light") &&
    d45Res.stats.tipGrades.heavy > 0 &&
    d45Res.stats.tipGrades.medium + d45Res.stats.tipGrades.light > 0 &&
    fbRes.tips.every((t) => t.tipGrade === "heavy" && t.tipDiameterMm >= 0.55) &&
    ovRes.tips.some((t) => t.tipGrade === "heavy") &&
    ovRes.tips.some((t) => t.tipGrade === "medium" || t.tipGrade === "light"),
  "d45Grades=" + JSON.stringify(d45Res.stats.tipGrades) + " ovGrades=" + JSON.stringify(ovRes.stats.tipGrades)
);
check(
  "step7_even_row_indices_on_flat_box",
  (() => {
    const rows = new Set(fbRes.tips.map((t) => t.rowIndex));
    const cols = new Set(fbRes.tips.map((t) => t.colIndex));
    return rows.size >= 3 && cols.size >= 4;
  })(),
  "fbRows=" + new Set(fbRes.tips.map((t) => t.rowIndex)).size +
    " fbCols=" + new Set(fbRes.tips.map((t) => t.colIndex)).size
);
check(
  "step7_bay_ids_deterministic",
  d45Res.bays.length === d45Res2.bays.length &&
    d45Res.tips.every((t, i) => t.bayId === d45Res2.tips[i].bayId && t.tipGrade === d45Res2.tips[i].tipGrade),
  "bays=" + d45Res.bays.length
);

// ================================================================= Step 8: Straight vertical backbone pillars in organized rows/bays
check(
  "step8_all_trunks_strictly_vertical",
  [fbRes, ovRes, d45Res, catRes].every((r) => r.trunks.every((tr) => isTrunkVertical(tr, 1.0))),
  "trunks(fb/ov/d45/cat)=" + [fbRes, ovRes, d45Res, catRes].map((r) => r.trunks.length).join("/")
);
check(
  "step8_no_index_angle_jitter_in_generator",
  !readFileSync(path.join(webRoot, "engine/support_generator.js"), "utf8").includes("c * 0.41") &&
    !readFileSync(path.join(webRoot, "engine/support_generator.js"), "utf8").includes("tp.id * 0.53"),
  "removed c*0.41 and tp.id*0.53"
);
check(
  "step8_pillar_coordinates_deterministic",
  d45Res.trunks.length === d45Res2.trunks.length &&
    d45Res.trunks.every((tr, i) =>
      Math.abs(tr.rootX - d45Res2.trunks[i].rootX) < 1e-4 &&
      Math.abs(tr.rootY - d45Res2.trunks[i].rootY) < 1e-4 &&
      tr.bayId === d45Res2.trunks[i].bayId
    ),
  "trunks=" + d45Res.trunks.length
);
check(
  "step8_active_bays_have_ge_2_pillars",
  (() => {
    const active = fbRes.bays.filter((b) => b.trunkIds.length > 0);
    const d45Active = d45Res.bays.filter((b) => b.trunkIds.length > 0);
    const d45Multi = d45Active.filter((b) => b.trunkIds.length >= 2).length;
    return active.length > 0 && active.every((b) => b.trunkIds.length >= 2) &&
      d45Active.length > 0 && d45Multi === d45Active.length;
  })(),
  "fbActive=" + fbRes.bays.filter((b) => b.trunkIds.length > 0).length +
    " d45Active=" + d45Res.bays.filter((b) => b.trunkIds.length > 0).length +
    " d45WithGe2=" + d45Res.bays.filter((b) => b.trunkIds.length >= 2).length +
    " catActive=" + catRes.bays.filter((b) => b.trunkIds.length > 0).length +
    " catWithGe2=" + catRes.bays.filter((b) => b.trunkIds.length >= 2).length
);

// ================================================================= Step 9: Short steep intra-bay Y-merge branches without crossings
check(
  "step9_zero_cross_bay_branch_links",
  [fbRes, ovRes, d45Res, catRes].every((r) => r.bayAudit.crossBayBranchLinks === 0),
  "crossBayLinks(fb/ov/d45/cat)=" + [fbRes, ovRes, d45Res, catRes].map((r) => r.bayAudit.crossBayBranchLinks).join("/")
);
check(
  "step9_zero_cross_bay_xy_intersections",
  [fbRes, ovRes, d45Res, catRes].every((r) => r.bayAudit.crossBayXYIntersections === 0),
  "crossBayXY(fb/ov/d45/cat)=" + [fbRes, ovRes, d45Res, catRes].map((r) => r.bayAudit.crossBayXYIntersections).join("/") +
    " intraBayXY=" + [fbRes, ovRes, d45Res, catRes].map((r) => r.bayAudit.intraBayXYIntersections).join("/")
);
check(
  "step9_all_branches_steep_ge_45",
  [fbRes, ovRes, d45Res, catRes].every((r) => r.bayAudit.minBranchAngleDeg >= 45.0 && r.printability.shallowBranchCount === 0),
  "minAng(fb/ov/d45/cat)=" + [fbRes, ovRes, d45Res, catRes].map((r) => r.bayAudit.minBranchAngleDeg).join("/") +
    " maxLen=" + [fbRes, ovRes, d45Res, catRes].map((r) => r.bayAudit.maxBranchLenMm).join("/")
);
check(
  "step9_high_n1_redundancy_per_tip_and_bay",
  fbRes.bayAudit.redundantTipPct === 100 &&
    d45Res.bayAudit.redundantTipPct >= 98 &&
    d45Res.bayAudit.redundantBayCount === d45Res.bayAudit.activeBayCount,
  "redundantPct(fb/ov/d45/cat)=" + [fbRes, ovRes, d45Res, catRes].map((r) => r.bayAudit.redundantTipPct + "%").join("/") +
    " d45RedundantBays=" + d45Res.bayAudit.redundantBayCount + "/" + d45Res.bayAudit.activeBayCount
);

// ================================================================= Step 10: Height-based intra-bay X-bracing with break-away gaps
check(
  "step10_zero_cross_bay_braces",
  [fbRes, ovRes, d45Res, catRes].every((r) => {
    const tMap = new Map(r.trunks.map((t) => [t.id, t]));
    const bad = r.braces.filter((br) => tMap.get(br.trunkA)?.bayId !== tMap.get(br.trunkB)?.bayId);
    return bad.length === 0 && (r.printability.crossBayBraceCount || 0) === 0;
  }),
  "braces(fb/ov/d45/cat)=" + [fbRes, ovRes, d45Res, catRes].map((r) => r.braces.length).join("/") +
    " crossBay=" + [fbRes, ovRes, d45Res, catRes].map((r) => r.printability.crossBayBraceCount || 0).join("/")
);
check(
  "step10_tall_bays_get_height_x_braces",
  d45Res.braces.length >= 20 &&
    d45Res.braces.every((br) => br.kind === "x_brace") &&
    catRes.braces.length >= 20 &&
    catRes.braces.every((br) => br.kind === "x_brace"),
  "d45Braces=" + d45Res.braces.length + " catBraces=" + catRes.braces.length
);
check(
  "step10_all_braces_printable_ge_45",
  [fbRes, ovRes, d45Res, catRes].every((r) => r.printability.minBraceAngleDeg >= 45.0 && r.printability.horizontalBraceCount === 0),
  "minBraceDeg(fb/ov/d45/cat)=" + [fbRes, ovRes, d45Res, catRes].map((r) => r.printability.minBraceAngleDeg).join("/")
);
check(
  "step10_breakaway_gap_between_tip_bays",
  (() => {
    const active = d45Res.bays.filter((b) => b.trunkIds.length > 0);
    const tMap = new Map(d45Res.trunks.map((t) => [t.id, t]));
    let minGap = Infinity;
    for (let i = 0; i < active.length; i++) {
      for (let j = i + 1; j < active.length; j++) {
        for (const tidA of active[i].trunkIds) {
          const a = tMap.get(tidA);
          for (const tidB of active[j].trunkIds) {
            const b = tMap.get(tidB);
            const d = Math.hypot(a.rootX - b.rootX, a.rootY - b.rootY);
            if (d < minGap) minGap = d;
          }
        }
      }
    }
    return active.length >= 2 && minGap >= 1.9;
  })(),
  (() => {
    const active = d45Res.bays.filter((b) => b.trunkIds.length > 0);
    const tMap = new Map(d45Res.trunks.map((t) => [t.id, t]));
    let minGap = Infinity;
    for (let i = 0; i < active.length; i++) {
      for (let j = i + 1; j < active.length; j++) {
        for (const tidA of active[i].trunkIds) {
          const a = tMap.get(tidA);
          for (const tidB of active[j].trunkIds) {
            const b = tMap.get(tidB);
            const d = Math.hypot(a.rootX - b.rootX, a.rootY - b.rootY);
            if (d < minGap) minGap = d;
          }
        }
      }
    }
    return "minCrossBayPillarGap=" + minGap.toFixed(2) + " mm";
  })()
);
check(
  "step10_watertight_d45_and_cat_supports",
  (() => {
    const gD45 = runClearanceGate({ positions: d45, tags: null }, d45Res, {});
    const gCat = runClearanceGate({ positions: cat, tags: null }, catRes, {});
    return gD45.metrics.watertight && gD45.metrics.openBoundaryEdges === 0 &&
      gCat.metrics.watertight && gCat.metrics.openBoundaryEdges === 0 &&
      gD45.checks.find((c) => c.id === "printability")?.status === "PASS" &&
      gCat.checks.find((c) => c.id === "printability")?.status === "PASS";
  })(),
  "d45 & cat watertight + printability PASS"
);

// ================================================================= Slim mechanics sizing & <= 10 mm span cap
check(
  "slim_height_graded_pillar_diameters",
  (() => {
    const dShort = d45Res.trunks.filter((t) => t.heightMm < 25).map((t) => t.diameterMm);
    const dMid = d45Res.trunks.filter((t) => t.heightMm >= 25 && t.heightMm < 60).map((t) => t.diameterMm);
    const dTall = d45Res.trunks.filter((t) => t.heightMm >= 60).map((t) => t.diameterMm);
    const okS = dShort.length > 0 && dShort.every((d) => d >= 1.18 && d <= 1.52);
    const okM = dMid.length > 0 && dMid.every((d) => d >= 1.38 && d <= 1.72);
    const okT = dTall.length > 0 && dTall.every((d) => d >= 1.58 && d <= 2.00);
    return okS && okM && okT;
  })(),
  "range=" + JSON.stringify(d45Res.stats.pillarDiameterRangeMm)
);
check(
  "slim_explicit_trunk_diameter_override",
  (() => {
    const ov = generateSupports({ positions: flatBox }, { bladeMode: "off", trunkDiameterMm: 1.95 });
    return ov.trunks.length > 0 && ov.trunks.every((t) => Math.abs(t.diameterMm - 1.95) < 1e-4);
  })(),
  "explicit trunkDiameterMm=1.95 honored"
);
check(
  "slim_cross_tie_diameter_0p70",
  [ovRes, d45Res, catRes].every((r) =>
    Math.abs(r.stats.braceDiameterMm - 0.7) < 1e-4 &&
    r.braces.length > 0 &&
    r.braces.every((b) => Math.abs(b.diameterMm - 0.7) < 1e-4)
  ),
  "braceDiam=" + [ovRes, d45Res, catRes].map((r) => r.stats.braceDiameterMm).join("/") + " mm"
);
check(
  "slim_tip_branch_span_le_10mm",
  [fbRes, ovRes, d45Res, catRes].every((r) => {
    const tipBrs = r.branches.filter((b) => b.kind !== "blade_feed" && b.bladeId === undefined);
    const maxLen = tipBrs.reduce((m, b) => Math.max(m, Math.hypot(b.x1 - b.x0, b.y1 - b.y0, b.z1 - b.z0)), 0);
    return maxLen <= 10.05 && r.stats.maxTipBranchLenMm <= 10.05;
  }),
  "maxTipBranch(fb/ov/d45/cat)=" + [fbRes, ovRes, d45Res, catRes].map((r) => r.stats.maxTipBranchLenMm).join("/") + " mm"
);

// ================================================================= Regular global XY lattice & 0.55 mm clearance
check(
  "lattice_regularity_100pct_on_grid",
  [fbRes, ovRes, d45Res, catRes].every((r) =>
    r.latticeAudit &&
    r.latticeAudit.offGridCount === 0 &&
    r.latticeAudit.onLatticePct === 100 &&
    r.latticeAudit.maxDeviationMm <= 0.02 &&
    r.latticeAudit.latticePitchMm === 5.0
  ) && d45Res.latticeAudit.fullPitchPct >= 90.0,
  "fullPitch%(fb/ov/d45/cat)=" +
    [fbRes, ovRes, d45Res, catRes].map((r) => r.latticeAudit.fullPitchPct + "%").join("/") +
    " offGrid=" + [fbRes, ovRes, d45Res, catRes].map((r) => r.latticeAudit.offGridCount).join("/") +
    " maxDev=" + [fbRes, ovRes, d45Res, catRes].map((r) => r.latticeAudit.maxDeviationMm).join("/") + " mm"
);
check(
  "clearance_0p55_passes_gate_zero_issues",
  (() => {
    const gFb = runClearanceGate({ positions: flatBox, tags: null }, fbRes, {});
    const gD45 = runClearanceGate({ positions: d45, tags: null }, d45Res, {});
    const gCat = runClearanceGate({ positions: cat, tags: null }, catRes, {});
    return DEFAULT_SUPPORT_OPTIONS.minClearanceMm === 0.55 &&
      gFb.metrics.clearanceCollisions === 0 && gFb.metrics.clearanceNearMisses === 0 &&
      gD45.metrics.clearanceCollisions === 0 && gD45.metrics.clearanceNearMisses === 0 &&
      gCat.metrics.clearanceCollisions === 0 && gCat.metrics.clearanceNearMisses === 0;
  })(),
  "defaultMinClearance=" + DEFAULT_SUPPORT_OPTIONS.minClearanceMm + " mm, gate=0.50 mm, 0 collisions & 0 near-misses"
);

console.log("\nSUMMARY: " + pass + " PASS, " + fail + " FAIL");
process.exit(fail > 0 ? 1 : 0);
