// verify_milestone3.mjs - Verification for Milestone 3 (Steps 11-12)
// Pure-JS Node test suite (no browser required).

import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import path from "node:path";

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, "..");

const { generateSupports } = await import(path.join(webRoot, "engine/support_generator.js"));
const { runClearanceGate } = await import(path.join(webRoot, "engine/clearance_gate.js"));
const { segmentsCross2D, isTrunkVertical } = await import(path.join(webRoot, "engine/pillar_bays.js"));
const { transformPartPositions, searchAutoPose } = await import(path.join(webRoot, "engine/autopose.js"));
const { optimizeToTargetConfidence } = await import(path.join(webRoot, "engine/confidence_optimizer.js"));
const { CALIBRATION_PRESETS } = await import(path.join(webRoot, "engine/calibration_profile.js"));
const { runMonteCarloSim } = await import(path.join(webRoot, "engine/monte_carlo.js"));
const { emitNotchedBladeMesh } = await import(path.join(webRoot, "engine/notched_blade.js"));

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

function makeTiltedBox(cx, cy, zBot, sx, sy, sz, tiltDegX = 28, tiltDegY = 14) {
  const rx = tiltDegX * Math.PI / 180;
  const ry = tiltDegY * Math.PI / 180;
  const cxr = Math.cos(rx), sxr = Math.sin(rx);
  const cyr = Math.cos(ry), syr = Math.sin(ry);
  const raw = [
    [-sx / 2, -sy / 2, -sz / 2], [sx / 2, -sy / 2, -sz / 2],
    [sx / 2, sy / 2, -sz / 2], [-sx / 2, sy / 2, -sz / 2],
    [-sx / 2, -sy / 2, sz / 2], [sx / 2, -sy / 2, sz / 2],
    [sx / 2, sy / 2, sz / 2], [-sx / 2, sy / 2, sz / 2],
  ].map(([x, y, z]) => {
    const y1 = y * cxr - z * sxr;
    const z1 = y * sxr + z * cxr;
    const x2 = x * cyr + z1 * syr;
    const z2 = -x * syr + z1 * cyr;
    return [x2 + cx, y1 + cy, z2];
  });
  const minZ = Math.min(...raw.map((p) => p[2]));
  const v = raw.map(([x, y, z]) => [x, y, z - minZ + zBot]);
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

function countBladeCrossBayXY(res) {
  const bf = res.branches.filter((b) => b.kind === "blade_feed" || b.bladeId !== undefined);
  const tb = res.branches.filter((b) => b.kind !== "blade_feed" && b.bladeId === undefined);
  let hits = 0;
  for (const a of bf) {
    for (const b of tb) {
      if (a.bayId === b.bayId || !segmentsCross2D(a, b)) continue;
      // Ignore vertical separation when the blade feed or anchor sits inside the tip bay bounds far apart in Z (e.g., 36+ mm)
      const bBay = res.bays && res.bays[b.bayId];
      const anchorInBayBounds = bBay &&
        a.x1 >= bBay.bounds.minX - 0.05 && a.x1 <= bBay.bounds.maxX + 0.05 &&
        a.y1 >= bBay.bounds.minY - 0.05 && a.y1 <= bBay.bounds.maxY + 0.05;
      const aLo = Math.min(a.z0, a.z1), aHi = Math.max(a.z0, a.z1);
      const bLo = Math.min(b.z0, b.z1), bHi = Math.max(b.z0, b.z1);
      const zGap = Math.max(aLo - bHi, bLo - aHi);
      const widelySeparatedZ = anchorInBayBounds && zGap >= 10.0;
      if (!widelySeparatedZ) hits++;
    }
  }
  return hits;
}

function edgeManifoldStats(pos) {
  const counts = new Map();
  const q = (v) => Math.round(v * 2000);
  const vKey = (x, y, z) => q(x) + "," + q(y) + "," + q(z);
  const tris = pos.length / 9;
  for (let t = 0; t < tris; t++) {
    const o = t * 9;
    const ks = [
      vKey(pos[o], pos[o + 1], pos[o + 2]),
      vKey(pos[o + 3], pos[o + 4], pos[o + 5]),
      vKey(pos[o + 6], pos[o + 7], pos[o + 8]),
    ];
    for (let e = 0; e < 3; e++) {
      const a = ks[e], b = ks[(e + 1) % 3];
      if (a === b) continue;
      const k = a < b ? a + "|" + b : b + "|" + a;
      counts.set(k, (counts.get(k) || 0) + 1);
    }
  }
  let open = 0, nonManifold = 0;
  for (const c of counts.values()) {
    if (c === 1) open++;
    else if (c > 2) nonManifold++;
  }
  return { open, nonManifold };
}

// ================================================================= Step 11: Continuous notched blades tied into organized backbone pillars
const d45 = parseSTL(readFileSync(path.join(webRoot, "samples/ripple_case_right_D45_part.stl")));
const d45Posed = transformPartPositions(d45, {
  rotationDeg: { rx: 45, ry: 30, rz: 90 },
  offsetMm: { x: -89.04, y: -13.48, z: 6 },
  absoluteZ: true,
});
const tiltedBox = makeTiltedBox(116.5, 71, 8.0, 48, 28, 10, 28, 14);

const d45Res = generateSupports({ positions: d45 }, { bladeMode: "auto" });
const d45PosedRes = generateSupports({ positions: d45Posed }, { bladeMode: "auto" });
const boxRes = generateSupports({ positions: tiltedBox }, { bladeMode: "auto" });

const cases = [
  ["d45", d45, d45Res],
  ["d45_posed_45_30_90", d45Posed, d45PosedRes],
  ["tilted_box", tiltedBox, boxRes],
];

for (const [label, part, res] of cases) {
  const bl = res.bladeLinkage;
  const gate = runClearanceGate({ positions: part, tags: null }, res, {});
  const topo = edgeManifoldStats(res.positions);
  const feedBranches = res.branches.filter((b) => b.kind === "blade_feed" || b.bladeId !== undefined);
  const angles = feedBranches.map((b) => {
    const dxy = Math.hypot(b.x1 - b.x0, b.y1 - b.y0);
    return Math.atan2(b.z1 - b.z0, dxy) * (180 / Math.PI);
  });
  const minAng = angles.length ? Math.min(...angles) : 90;
  const maxAng = angles.length ? Math.max(...angles) : 0;
  const bladeCrossXY = countBladeCrossBayXY(res);
  const bladeTrunks = res.trunks.filter((t) => t.bladeId !== undefined);

  check(
    "step11_" + label + "_blades_linked_no_orphans",
    bl && bl.bladeCount > 0 && bl.anchorsTotal > 0 && bl.unlinkedAnchors === 0 && bl.linkedAnchors === bl.anchorsTotal,
    "blades=" + bl.bladeCount + " anchors=" + bl.linkedAnchors + "/" + bl.anchorsTotal +
      " unlinked=" + bl.unlinkedAnchors + " backboneReused=" + bl.backboneReusedAnchors +
      " dedicated=" + bl.dedicatedOnlyAnchors + " extended=" + bl.extendedPillars +
      " bladeBays=" + bl.bladeBayCount
  );
  check(
    "step11_" + label + "_reuses_organized_backbone_pillars",
    bl.backboneReusedAnchors > 0 && bl.backboneFeedBranches > 0,
    "backboneAnchors=" + bl.backboneReusedAnchors + "/" + bl.anchorsTotal +
      " (" + ((100 * bl.backboneReusedAnchors) / Math.max(1, bl.anchorsTotal)).toFixed(1) + "%)"
  );
  check(
    "step11_" + label + "_blade_pillars_strictly_vertical",
    bladeTrunks.every((t) => t.isVertical && isTrunkVertical(t, 1.0)),
    "bladeTrunks=" + bladeTrunks.length
  );
  check(
    "step11_" + label + "_feed_angles_printable_45_to_80",
    angles.length > 0 && minAng >= 45.0 && maxAng <= 80.5 &&
      res.blades.every((b) => (b.verticalColumnCount || 0) === 0 && (b.shallowFeedCount || 0) === 0),
    "range=[" + minAng.toFixed(1) + ", " + maxAng.toFixed(1) + "] deg"
  );
  check(
    "step11_" + label + "_zero_cross_bay_braces_and_crossings",
    (res.printability.crossBayBraceCount || 0) === 0 &&
      res.bayAudit.crossBayBranchLinks === 0 &&
      res.bayAudit.crossBayXYIntersections === 0 &&
      bladeCrossXY === 0,
    "crossBayBraces=" + (res.printability.crossBayBraceCount || 0) +
      " crossBayTipLinks=" + res.bayAudit.crossBayBranchLinks +
      " crossBayXY=" + res.bayAudit.crossBayXYIntersections +
      " bladeCrossBayXY=" + bladeCrossXY
  );
  let bladeOpen = 0, bladeNonManifold = 0;
  for (const blObj of res.blades) {
    const arr = [];
    const mb = { addTri(ax, ay, az, bx, by, bz, cx, cy, cz) { arr.push(ax, ay, az, bx, by, bz, cx, cy, cz); } };
    emitNotchedBladeMesh(mb, blObj);
    const bt = edgeManifoldStats(new Float32Array(arr));
    bladeOpen += bt.open;
    bladeNonManifold += bt.nonManifold;
  }
  check(
    "step11_" + label + "_watertight_and_printable",
    res.printability.printable === true &&
      gate.metrics.watertight === true &&
      gate.metrics.openBoundaryEdges === 0 &&
      topo.open === 0 &&
      bladeOpen === 0 &&
      bladeNonManifold === 0,
    "printable=" + res.printability.printable +
      " combinedOpen=" + topo.open +
      " bladesOpen=" + bladeOpen +
      " bladesNonManifold=" + bladeNonManifold
  );
}


// ================================================================= Step 12: Closed-loop confidence optimizer + end-to-end verification
const nomOptCal = { ...CALIBRATION_PRESETS.nominal, tipTearStrengthMPa: 24, partRimStrengthMPa: 24, adhesionStressMPa: 0.22 };
const optD45 = await optimizeToTargetConfidence({
  basePositions: d45,
  calibration: nomOptCal,
  targetConfidence: 0.90,
  maxIterations: 4,
  screenTrials: 36,
  finalTrials: 120,
  seed: 20261221,
});

check(
  "step12_conf_opt_uses_organized_bays_and_blades",
  optD45.winningSupports.mode === "organized" &&
    optD45.winningSupports.printability.printable === true &&
    (optD45.winningSupports.printability.crossBayBraceCount || 0) === 0 &&
    optD45.winningSupports.bayAudit &&
    optD45.winningSupports.bayAudit.crossBayBranchLinks === 0 &&
    optD45.winningSupports.bladeLinkage &&
    optD45.winningSupports.bladeLinkage.unlinkedAnchors === 0 &&
    optD45.winningSupports.bladeLinkage.backboneReusedAnchors > 0,
  "mode=" + optD45.winningSupports.mode +
    " printable=" + optD45.winningSupports.printability.printable +
    " crossBayBraces=" + (optD45.winningSupports.printability.crossBayBraceCount || 0) +
    " backboneReused=" + (optD45.winningSupports.bladeLinkage?.backboneReusedAnchors || 0) +
    "/" + (optD45.winningSupports.bladeLinkage?.anchorsTotal || 0)
);
check(
  "step12_d45_nominal_confidence_ge_58_and_positive_margin",
  optD45.summary.overallPct >= 58 &&
    optD45.monteCarlo.marginDistribution.p50 > 0.5 &&
    optD45.targetAchieved === true,
  "overall=" + optD45.summary.overallPct + "% minZ=" + optD45.summary.minZPct +
    "% p50=" + optD45.monteCarlo.marginDistribution.p50 + "x pose=" + optD45.winningPose.label
);

// End-to-end: autopose -> organized bays -> blades -> clearance gate -> MC on D45
const apD45 = searchAutoPose({ positions: d45 }, { calibration: CALIBRATION_PRESETS.nominal, topK: 1, mcTrials: 0 });
const d45Best = apD45.recommendations[0];
const d45AutoPos = transformPartPositions(d45, {
  rotationDeg: d45Best.rotationDeg,
  offsetMm: d45Best.offsetMm,
  absoluteZ: true,
});
const d45AutoSup = generateSupports({ positions: d45AutoPos }, { bladeMode: "auto" });
const d45AutoGate = runClearanceGate({ positions: d45AutoPos, tags: null }, d45AutoSup, {});
const d45AutoMc = runMonteCarloSim({
  partPositions: d45AutoPos,
  supportPositions: d45AutoSup.positions,
  contacts: d45AutoSup.peelContacts,
  printability: d45AutoSup.printability,
  supportGate: d45AutoGate,
  calibration: CALIBRATION_PRESETS.nominal,
  trialCount: 60,
  seed: 20261221,
});
check(
  "step12_e2e_d45_autopose_to_mc",
  d45AutoSup.printability.printable === true &&
    d45AutoGate.metrics.watertight === true &&
    (d45AutoSup.printability.crossBayBraceCount || 0) === 0 &&
    d45AutoSup.bladeLinkage.unlinkedAnchors === 0 &&
    d45AutoMc.marginDistribution.p50 > 0,
  "pose=" + d45Best.label + " printable=" + d45AutoSup.printability.printable +
    " blades=" + d45AutoSup.bladeLinkage.bladeCount +
    " unlinked=" + d45AutoSup.bladeLinkage.unlinkedAnchors +
    " p50=" + d45AutoMc.marginDistribution.p50 + "x mc=" + d45AutoMc.successPct + "%"
);

// End-to-end: centered upright grooming cat (0/0/90) -> organized bays -> gate -> MC
const catPath = process.env.CAT_STL || "/workspace/cat_sculpture/grooming_cat_v2_90mm_solid.stl";
const catRaw = parseSTL(readFileSync(catPath));
const catRot = transformPartPositions(catRaw, { rotationDeg: { rx: 0, ry: 0, rz: 90 }, offsetMm: { x: 0, y: 0, z: 0 }, absoluteZ: false });
let cMinX = Infinity, cMaxX = -Infinity, cMinY = Infinity, cMaxY = -Infinity, cMinZ = Infinity;
for (let i = 0; i < catRot.length; i += 3) {
  if (catRot[i] < cMinX) cMinX = catRot[i];
  if (catRot[i] > cMaxX) cMaxX = catRot[i];
  if (catRot[i + 1] < cMinY) cMinY = catRot[i + 1];
  if (catRot[i + 1] > cMaxY) cMaxY = catRot[i + 1];
  if (catRot[i + 2] < cMinZ) cMinZ = catRot[i + 2];
}
const cat0090 = catRot.slice();
for (let i = 0; i < cat0090.length; i += 3) {
  cat0090[i] += 116.5 - 0.5 * (cMinX + cMaxX);
  cat0090[i + 1] += 71 - 0.5 * (cMinY + cMaxY);
  cat0090[i + 2] -= cMinZ;
}
const catSup = generateSupports({ positions: cat0090 }, { bladeMode: "auto" });
const catGate = runClearanceGate({ positions: cat0090, tags: null }, catSup, {});
const catMc = runMonteCarloSim({
  partPositions: cat0090,
  supportPositions: catSup.positions,
  contacts: catSup.peelContacts,
  printability: catSup.printability,
  supportGate: catGate,
  calibration: CALIBRATION_PRESETS.nominal,
  trialCount: 60,
  seed: 20261221,
});
check(
  "step12_e2e_cat_0_0_90_to_mc",
  catSup.printability.printable === true &&
    catGate.metrics.watertight === true &&
    catGate.metrics.openBoundaryEdges === 0 &&
    (catSup.printability.crossBayBraceCount || 0) === 0 &&
    catSup.bayAudit.crossBayBranchLinks === 0 &&
    catSup.bayAudit.redundantTipPct >= 80 &&
    Number.isFinite(catMc.marginDistribution.p50) &&
    Array.isArray(catMc.confidenceByZ) &&
    catMc.confidenceByZ.length >= 4,
  "tips=" + catSup.tips.length + " redundant=" + catSup.bayAudit.redundantTipPct +
    "% braces=" + catSup.braces.length + " crossBay=" + (catSup.printability.crossBayBraceCount || 0) +
    " p50=" + catMc.marginDistribution.p50 + "x mc=" + catMc.successPct +
    "% zLayers=" + catMc.confidenceByZ.length
);

// ================================================================= Slim mechanics sizing & <= 10 mm blade-feed span cap
check(
  "slim_blade_feed_span_le_10mm",
  [d45Res, d45PosedRes, boxRes].every((r) => {
    const feeds = r.branches.filter((b) => b.kind === "blade_feed" || b.bladeId !== undefined);
    const maxLen = feeds.reduce((m, b) => Math.max(m, Math.hypot(b.x1 - b.x0, b.y1 - b.y0, b.z1 - b.z0)), 0);
    return feeds.length > 0 && maxLen <= 10.05 && r.stats.maxBladeFeedLenMm <= 10.05;
  }),
  "maxFeed(d45/posed/box)=" + [d45Res, d45PosedRes, boxRes].map((r) => r.stats.maxBladeFeedLenMm).join("/") + " mm"
);
check(
  "slim_cat_0_0_90_branch_span_le_10mm",
  (() => {
    const tipBrs = catSup.branches.filter((b) => b.kind !== "blade_feed" && b.bladeId === undefined);
    const maxLen = tipBrs.reduce((m, b) => Math.max(m, Math.hypot(b.x1 - b.x0, b.y1 - b.y0, b.z1 - b.z0)), 0);
    return maxLen <= 10.05 && Math.abs(catSup.stats.braceDiameterMm - 0.7) < 1e-4 && catSup.stats.pillarDiameterRangeMm[1] <= 2.0;
  })(),
  "maxTipBranch=" + catSup.stats.maxTipBranchLenMm + " mm braceD=" + catSup.stats.braceDiameterMm +
    " mm pillars=" + JSON.stringify(catSup.stats.pillarDiameterRangeMm)
);

// ================================================================= Regular global XY lattice & 0.55 mm clearance
check(
  "lattice_blade_and_tip_pillars_on_global_grid",
  [d45Res, d45PosedRes, boxRes, catSup].every((r) =>
    r.latticeAudit &&
    r.latticeAudit.offGridCount === 0 &&
    r.latticeAudit.onLatticePct === 100 &&
    r.latticeAudit.maxDeviationMm <= 0.02
  ),
  "fullPitch%(d45/posed/box/cat)=" +
    [d45Res, d45PosedRes, boxRes, catSup].map((r) => r.latticeAudit.fullPitchPct + "%").join("/") +
    " offGrid=" + [d45Res, d45PosedRes, boxRes, catSup].map((r) => r.latticeAudit.offGridCount).join("/")
);
check(
  "lattice_zero_clearance_collisions_and_near_misses",
  (() => {
    const gD = runClearanceGate({ positions: d45, tags: null }, d45Res, {});
    const gP = runClearanceGate({ positions: d45Posed, tags: null }, d45PosedRes, {});
    const gB = runClearanceGate({ positions: tiltedBox, tags: null }, boxRes, {});
    const gC = runClearanceGate({ positions: cat0090, tags: null }, catSup, {});
    return [gD, gP, gB, gC].every((g) => g.metrics.clearanceCollisions === 0 && g.metrics.clearanceNearMisses === 0);
  })(),
  "d45/posed/box/cat all 0 collisions & 0 near-misses at 0.50 mm gate"
);

console.log("\nSUMMARY: " + pass + " PASS, " + fail + " FAIL");
process.exit(fail > 0 ? 1 : 0);
