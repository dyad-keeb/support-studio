// verify_notched_blade_and_subflush.mjs -- End-to-end verification of notched blade supports
// (teeth, V-notches, lower spine, >= 45 deg tree feeds, low-Z R0.20 crack-stop through-hole,
// high-Z 18 deg crack-starter wedge end cut, flexible-part guard), subflush recessed dimples
// (strict mating-tag guard, subflush fracture neck, radial clearance, watertight carved STL export),
// and optimizer maxIterations raise (up to 20 with plateau early-stop).
//
// Captures:
//   tests/notched_blade_closeup.png
//   tests/subflush_dimple_closeup.png
//   tests/support_v3_overview.png

import { spawn, execFileSync } from "node:child_process";
import { readFileSync, writeFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import path from "node:path";

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, "..");
const pw = await import("/tmp/pw/node_modules/playwright-core/index.js");
const chromium = pw.chromium || pw.default.chromium;
const port = 8837;
const base = "http://127.0.0.1:" + port + "/";
const server = spawn(process.execPath, [path.join(webRoot, "serve.mjs"), String(port)], { stdio: "ignore" });
await new Promise((r) => setTimeout(r, 800));

let pass = 0, fail = 0;
const results = [];
const check = (name, ok, detail = "") => {
  ok ? pass++ : fail++;
  const line = (ok ? "PASS " : "FAIL ") + name + (detail ? " - " + detail : "");
  results.push(line);
  console.log(line);
};

const {
  generateSupports,
  applyRecessedDimples,
  CLASS_SUPPORT_OK,
  CLASS_NO_TOUCH,
  CLASS_AESTHETIC,
  CLASS_DIMPLE_ALLOWED,
} = await import(path.join(webRoot, "engine/support_generator.js"));
const { optimizeSupports } = await import(path.join(webRoot, "engine/topo_optimizer.js"));
const { runClearanceGate } = await import(path.join(webRoot, "engine/clearance_gate.js"));
const { runMonteCarloSim } = await import(path.join(webRoot, "engine/monte_carlo.js"));
const { computeContactStiffness } = await import(path.join(webRoot, "engine/support_mechanics.js"));
const { optimizeToTargetConfidence } = await import(path.join(webRoot, "engine/confidence_optimizer.js"));
const {
  planNotchedBladeRun,
  emitNotchedBladeMesh,
  auditNotchedBlades,
} = await import(path.join(webRoot, "engine/notched_blade.js"));
const { carveSubflushDimples, auditSubflushDimples } = await import(path.join(webRoot, "engine/subflush_dimple.js"));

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
  const faces = [
    [0, 2, 1], [0, 3, 2], // bottom (-Z) [0,1]
    [4, 5, 6], [4, 6, 7], // top (+Z)    [2,3]
    [0, 1, 5], [0, 5, 4], // front (-Y)  [4,5]
    [2, 3, 7], [2, 7, 6], // back (+Y)   [6,7]
    [0, 4, 7], [0, 7, 3], // left (-X)   [8,9]
    [1, 2, 6], [1, 6, 5], // right (+X)  [10,11]
  ];
  const pos = new Float32Array(faces.length * 9);
  faces.forEach(([a, b, c], i) => {
    pos.set(v[a], i * 9); pos.set(v[b], i * 9 + 3); pos.set(v[c], i * 9 + 6);
  });
  return pos;
}

function makeTiltedBox(cx, cy, zBase, sx, sy, sz, tiltYDeg) {
  const raw = makeBox(-sx / 2, -sy / 2, 0, sx / 2, sy / 2, sz);
  const rad = (tiltYDeg * Math.PI) / 180;
  const ca = Math.cos(rad), sa = Math.sin(rad);
  let minZ = Infinity;
  const out = new Float32Array(raw.length);
  for (let i = 0; i < raw.length; i += 3) {
    const x = raw[i], y = raw[i + 1], z = raw[i + 2];
    const rx = x * ca + z * sa + cx;
    const ry = y + cy;
    const rz = -x * sa + z * ca;
    out[i] = rx; out[i + 1] = ry; out[i + 2] = rz;
    if (rz < minZ) minZ = rz;
  }
  for (let i = 0; i < out.length; i += 3) out[i + 2] += (zBase - minZ);
  return out;
}

function countOpenEdges(pos) {
  const m = new Map();
  const vk = (x, y, z) => Math.round(x * 1e4) + "," + Math.round(y * 1e4) + "," + Math.round(z * 1e4);
  for (let i = 0; i < pos.length; i += 9) {
    const ks = [
      vk(pos[i], pos[i + 1], pos[i + 2]),
      vk(pos[i + 3], pos[i + 4], pos[i + 5]),
      vk(pos[i + 6], pos[i + 7], pos[i + 8]),
    ];
    for (let k = 0; k < 3; k++) {
      const a = ks[k], b = ks[(k + 1) % 3];
      const rev = b + "|" + a, fwd = a + "|" + b;
      if (m.has(rev)) {
        const c = m.get(rev) - 1;
        if (c === 0) m.delete(rev); else m.set(rev, c);
      } else m.set(fwd, (m.get(fwd) || 0) + 1);
    }
  }
  return m.size;
}

function toArray(f32) {
  const out = [];
  for (let i = 0; i < f32.length; i++) out.push(f32[i]);
  return out;
}

function makeSimpleBuilder() {
  const d = [];
  return {
    addTri(ax, ay, az, bx, by, bz, cx, cy, cz) {
      d.push(ax, ay, az, bx, by, bz, cx, cy, cz);
    },
    toFloat32Array() { return new Float32Array(d); },
  };
}

function countEdgeUse(pos) {
  const m = new Map();
  const vk = (x, y, z) => Math.round(x * 1e4) + "," + Math.round(y * 1e4) + "," + Math.round(z * 1e4);
  for (let i = 0; i < pos.length; i += 9) {
    const ks = [vk(pos[i], pos[i + 1], pos[i + 2]), vk(pos[i + 3], pos[i + 4], pos[i + 5]), vk(pos[i + 6], pos[i + 7], pos[i + 8])];
    for (let k = 0; k < 3; k++) {
      const a = ks[k], b = ks[(k + 1) % 3];
      if (a === b) continue;
      const key = a < b ? a + "|" + b : b + "|" + a;
      m.set(key, (m.get(key) || 0) + 1);
    }
  }
  let openEdges = 0, nonManifoldEdges = 0;
  for (const c of m.values()) { if (c === 1) openEdges++; else if (c > 2) nonManifoldEdges++; }
  return { openEdges, nonManifoldEdges };
}

function subdivideMesh(pos, times) {
  let p = pos;
  for (let k = 0; k < times; k++) {
    const out = new Float32Array(p.length * 4);
    let w = 0;
    for (let t = 0; t < p.length; t += 9) {
      const a = [p[t], p[t + 1], p[t + 2]], b = [p[t + 3], p[t + 4], p[t + 5]], c = [p[t + 6], p[t + 7], p[t + 8]];
      const ab = a.map((x, i) => (x + b[i]) / 2), bc = b.map((x, i) => (x + c[i]) / 2), ca = c.map((x, i) => (x + a[i]) / 2);
      for (const tri of [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]]) for (const q of tri) { out[w++] = q[0]; out[w++] = q[1]; out[w++] = q[2]; }
    }
    p = out;
  }
  return p;
}

function makeTiltedBoxAxis(cx, cy, zBase, sx, sy, sz, deg, axis) {
  const raw = makeBox(-sx / 2, -sy / 2, 0, sx / 2, sy / 2, sz);
  const rad = (deg * Math.PI) / 180, ca = Math.cos(rad), sa = Math.sin(rad);
  let minZ = Infinity;
  const out = new Float32Array(raw.length);
  for (let i = 0; i < raw.length; i += 3) {
    let x = raw[i], y = raw[i + 1], z = raw[i + 2];
    if (axis === "y") { const rx = x * ca + z * sa; z = -x * sa + z * ca; x = rx; }
    else { const ry = y * ca - z * sa; z = y * sa + z * ca; y = ry; }
    out[i] = x + cx; out[i + 1] = y + cy; out[i + 2] = z;
    if (z < minZ) minZ = z;
  }
  for (let i = 0; i < out.length; i += 3) out[i + 2] += (zBase - minZ);
  return out;
}

function bladeFeedAngles(res) {
  const out = [];
  for (const br of res.branches || []) {
    if (!(br.kind === "blade_feed" || br.bladeId !== undefined)) continue;
    const lat = Math.hypot(br.x1 - br.x0, br.y1 - br.y0);
    out.push(Math.atan2(Math.abs(br.z1 - br.z0), lat) * 180 / Math.PI);
  }
  return out;
}

// Blade-local profile edges (s along run, z) on the outward side, for measuring emitted slopes.
function bladeProfileEdges(blade, mesh) {
  const tx = blade.teeth[0].tx, ty = blade.teeth[0].ty;
  const nx = blade.teeth[0].nx, ny = blade.teeth[0].ny;
  const ox = blade.x0, oy = blade.y0;
  const side = (x, y) => (x - ox) * nx + (y - oy) * ny;
  const E = new Set();
  const horiz = Math.abs(tx) >= Math.abs(ty);
  const proj = (i) => (horiz ? mesh[i] : mesh[i + 1]).toFixed(3) + " " + mesh[i + 2].toFixed(3);
  for (let i = 0; i < mesh.length; i += 9) {
    if (!(Math.abs(side(mesh[i], mesh[i + 1])) > 0.02 && Math.abs(side(mesh[i + 3], mesh[i + 4])) > 0.02 && Math.abs(side(mesh[i + 6], mesh[i + 7])) > 0.02)) continue;
    for (let k = 0; k < 3; k++) {
      const a = proj(i + k * 3), b = proj(i + ((k + 1) % 3) * 3);
      if (a !== b) E.add([a, b].sort().join("|"));
    }
  }
  return [...E].map((e) => e.split("|").map((q) => q.split(" ").map(Number)));
}

let browser = null;
try {
  // ================================================================ 1. NOTCHED BLADE UNIT & INTEGRATION TESTS
  const box = makeBox(80, 50, 10, 120, 74, 18);
  const boxTags = new Uint8Array(12);
  boxTags[0] = CLASS_DIMPLE_ALLOWED;
  boxTags[1] = CLASS_DIMPLE_ALLOWED;

  const sStd = generateSupports({ positions: box, tags: boxTags }, { bladeMode: "auto", partType: "rigid", enableDimples: true });
  const gStd = runClearanceGate({ positions: box, tags: boxTags }, sStd);

  check("blade_std_box_generated", sStd.blades.length >= 4 && sStd.bladeAudit.totalTeeth >= 20,
    "blades=" + sStd.blades.length + " teeth=" + sStd.bladeAudit.totalTeeth);
  check("blade_std_box_notch_geometry",
    sStd.blades.every((b) => b.isNotched && b.notchDepthMm >= 0.8 && b.thicknessMm >= 0.35 && b.neckWidthMm >= 0.10 && b.dutyCycle > 0 && b.dutyCycle < 0.9),
    "minDepth=" + sStd.bladeAudit.minNotchDepthMm + " minNeck=" + sStd.bladeAudit.minNeckWidthMm + " minWeb=" + sStd.bladeAudit.minBladeThicknessMm);
  check("blade_std_box_tree_fed_no_fence",
    sStd.blades.every((b) => (b.feedMode === "raft" || Boolean(b.undersideButtress)) || (b.feedMode === "tree" && b.trunkIds.length >= 1)) && sStd.bladeAudit.unbracedVerticalFenceCount === 0,
    "feedModes=" + [...new Set(sStd.blades.map((b) => b.undersideButtress ? "buttress" : b.feedMode))].join(",") + " trunks=" + sStd.blades.map((b) => b.trunkIds.length).join(",") + " vertCols=" + sStd.blades.map((b) => b.verticalColumnCount).join(","));
  check("blade_std_box_watertight_supports", countOpenEdges(sStd.positions) === 0, "openEdges=" + countOpenEdges(sStd.positions));
  check("blade_std_box_printability_and_gate_pass", sStd.printability.printable && gStd.verdict === "PASS",
    "gate=" + gStd.verdict + " reasons=" + sStd.printability.reasons.join(";"));

  // Directional low-Z crack-stop hole + high-Z 18 deg crack-starter wedge end cut (explicit tilted run!)
  const tiltedRun = [
    { x: 90, y: 60, z: 10.0 },
    { x: 98, y: 60, z: 11.4 },
    { x: 106, y: 60, z: 12.8 },
    { x: 114, y: 60, z: 14.2 },
  ];
  const tb = planNotchedBladeRun(tiltedRun, { bladeToothWidthMm: 1.2, bladeToothPitchMm: 2.4, bladeNotchDepthMm: 1.2 }, 0, 0.8);
  const tbMb = makeSimpleBuilder();
  emitNotchedBladeMesh(tbMb, tb);
  const tbMesh = tbMb.toFloat32Array();
  const tbOpen = countOpenEdges(tbMesh);

  check("blade_directional_low_high_detected", tb.lowEndIndex === 0 && tb.highEndIndex === 1 && tb.lowEndPos[2] < tb.highEndPos[2],
    "lowEnd=" + tb.lowEndIndex + "(z=" + tb.lowEndPos[2] + ") highEnd=" + tb.highEndIndex + "(z=" + tb.highEndPos[2] + ")");
  check("blade_low_side_crack_stop_hole", tb.crackStopHole.count === 1 && tb.crackStopHole.endIndex === tb.lowEndIndex && Math.abs(tb.crackStopHole.radiusMm - 0.20) < 0.01 && tb.crackStopHole.offsetFromEndMm >= 0.8 && tb.crackStopHole.offsetFromEndMm <= 1.2,
    "r=" + tb.crackStopHole.radiusMm + " off=" + tb.crackStopHole.offsetFromEndMm + " pos=" + JSON.stringify(tb.crackStopHole.position));
  check("blade_high_side_crack_starter_wedge", tb.crackStarterEndCut.count === 1 && tb.crackStarterEndCut.endIndex === tb.highEndIndex && Math.abs(tb.crackStarterEndCut.angleDeg - 18.0) < 0.5 && tb.crackStarterEndCut.dropMm > 0.2,
    "angle=" + tb.crackStarterEndCut.angleDeg + " len=" + tb.crackStarterEndCut.lengthMm + " drop=" + tb.crackStarterEndCut.dropMm);
  check("blade_crack_stop_mesh_watertight", tbOpen === 0, "openEdges=" + tbOpen + " tris=" + Math.floor(tbMesh.length / 9));

  // Verify low-Z crack-stop hole sits directly below the fracture neck (blades_b5.py: zn - 0.05 - 0.20 = zn - 0.25)
  const lowT = tb.teeth[tb.lowEndIndex === 0 ? 0 : tb.teeth.length - 1];
  const neckToHole = lowT.zNeck - tb.crackStopHole.position[2];
  check("blade_low_z_hole_under_fracture_neck",
    neckToHole >= 0.20 && neckToHole <= 0.35 && lowT.hasCrackStopHole === true,
    "zNeck=" + lowT.zNeck.toFixed(3) + " holeZ=" + tb.crackStopHole.position[2].toFixed(3) + " offset=" + neckToHole.toFixed(3) + " mm");

  // Full straight-edge coverage: 60 mm long box stays ONE continuous notched blade (not split at 28 mm)
  const longBox = makeBox(60, 50, 10, 120, 74, 18);
  const sLong = generateSupports({ positions: longBox }, { bladeMode: "auto", partType: "rigid", enableDimples: false });
  const maxBladeLen = Math.max(0, ...sLong.blades.map((b) => b.lengthMm));
  const longBladeOpen = countOpenEdges(sLong.positions);
  check("blade_full_straight_edge_coverage",
    maxBladeLen >= 55.0 && sLong.blades.some((b) => b.lengthMm >= 55.0 && b.toothCount >= 18) && longBladeOpen === 0,
    "blades=" + sLong.blades.length + " maxLen=" + maxBladeLen.toFixed(2) + " teeth=" + sLong.bladeAudit.totalTeeth + " openEdges=" + longBladeOpen);

  // Curve / corner transition crack-stop holes (45 deg bend run)
  const curvedRun = [
    { x: 70, y: 50, z: 10.0 },
    { x: 80, y: 50, z: 10.6 },
    { x: 90, y: 50, z: 11.2 },
    { x: 97, y: 57, z: 11.8 },
    { x: 104, y: 64, z: 12.4 },
  ];
  const cb = planNotchedBladeRun(curvedRun, { bladeToothWidthMm: 1.2, bladeToothPitchMm: 2.4, bladeNotchDepthMm: 1.2 }, 2, 0.8);
  const cbMb = makeSimpleBuilder();
  emitNotchedBladeMesh(cbMb, cb);
  const cbMesh = cbMb.toFloat32Array();
  const cbOpen = countOpenEdges(cbMesh);
  check("blade_curve_corner_crack_stop_holes",
    cb.curveCrackStopHoles.length >= 1 && cb.crackStopHole.count === 1 + cb.curveCrackStopHoles.length && cbOpen === 0,
    "curveHoles=" + cb.curveCrackStopHoles.length + " totalHoles=" + cb.crackStopHole.count + " turns=" + cb.curveCrackStopHoles.map((h) => h.turnAngleDeg).join(",") + " openEdges=" + cbOpen);

  // Verify opposite-direction tilted run flips ends cleanly
  const revRun = tiltedRun.slice().reverse();
  const tbRev = planNotchedBladeRun(revRun, {}, 1, 0.8);
  check("blade_reversed_run_flips_ends", tbRev.lowEndIndex === 1 && tbRev.highEndIndex === 0 && tbRev.crackStopHole.endIndex === 1 && tbRev.crackStarterEndCut.endIndex === 0,
    "lowEnd=" + tbRev.lowEndIndex + " highEnd=" + tbRev.highEndIndex);

  // Audit catches missing crack-stop hole & crack-starter end cut + bad blade thickness + picket fence
  const badBladeNoHole = { ...tb, crackStopHole: null, trunkIds: [0] };
  const badAuditHole = auditNotchedBlades([badBladeNoHole]);
  check("blade_audit_catches_missing_crack_stop", badAuditHole.invalidBladeCount === 1 && badAuditHole.missingFractureFeatureCount >= 1,
    badAuditHole.reasons.join("; "));

  const badBladeNoStarter = { ...tb, crackStarterEndCut: null, trunkIds: [0] };
  const badAuditStarter = auditNotchedBlades([badBladeNoStarter]);
  check("blade_audit_catches_missing_crack_starter", badAuditStarter.invalidBladeCount === 1 && badAuditStarter.missingFractureFeatureCount >= 1,
    badAuditStarter.reasons.join("; "));

  const badBladeSameEnd = { ...tb, crackStarterEndCut: { ...tb.crackStarterEndCut, endIndex: tb.crackStopHole.endIndex }, trunkIds: [0] };
  const badAuditSame = auditNotchedBlades([badBladeSameEnd]);
  check("blade_audit_catches_same_end_fracture_features", badAuditSame.invalidBladeCount === 1 && badAuditSame.missingFractureFeatureCount >= 1,
    badAuditSame.reasons.join("; "));

  // Invalid blade rejected by clearance gate AND forces MC 0%
  const badThinSup = generateSupports({ positions: box, tags: boxTags }, { bladeMode: "auto", partType: "rigid", bladeThicknessMm: 0.22, bladeNeckWidthMm: 0.08 });
  const badThinGate = runClearanceGate({ positions: box, tags: boxTags }, badThinSup);
  const badThinMC = runMonteCarloSim({
    partPositions: box,
    supportPositions: badThinSup.positions,
    contacts: badThinSup.peelContacts,
    printability: badThinSup.printability,
    supportGate: badThinGate,
    trialCount: 40,
    seed: 20261221,
  });
  check("blade_undersized_triggers_stop_and_mc_zero",
    !badThinSup.printability.printable && badThinGate.verdict === "STOP" && badThinMC.successPct === 0,
    "gate=" + badThinGate.verdict + " mc=" + badThinMC.successPct + "%");

  // Continuous-contact blades keep an unbroken fracture neck along the full edge, so their peel
  // contact uses the full neck length (duty 1). Discrete-tooth blades keep the tooth duty cycle.
  const bContacts = sStd.peelContacts.filter((c) => c.kind === "blade" && !c.rockingOnly);
  const sampleBC = bContacts[0];
  const stNotched = computeContactStiffness(sampleBC, { greenModulusMpa: 650 });
  const stDiscrete = computeContactStiffness({ ...sampleBC, isNotched: true, continuousContact: false, dutyCycle: 0.5 }, { greenModulusMpa: 650 });
  const stSolid = computeContactStiffness({ ...sampleBC, isNotched: false, dutyCycle: 1.0, toothCount: 0, toothWidthMm: 0 }, { greenModulusMpa: 650 });
  check("blade_peel_contacts_notched_area_smaller_than_solid",
    bContacts.length === sStd.blades.length &&
    stDiscrete.areaNeck < stSolid.areaNeck * 0.85 &&
    (sStd.blades.every((b) => b.continuousContact)
      ? stNotched.areaNeck >= stSolid.areaNeck * 0.99 && sampleBC.dutyCycle === 1
      : stNotched.areaNeck < stSolid.areaNeck * 0.85),
    "contArea=" + stNotched.areaNeck.toFixed(3) + " discArea=" + stDiscrete.areaNeck.toFixed(3) + " solidArea=" + stSolid.areaNeck.toFixed(3) + " duty=" + sampleBC.dutyCycle);

  // Flexible part guard keeps notched blades OFF (tree-only)
  const sFlex = generateSupports({ positions: box, tags: boxTags }, { bladeMode: "auto", partType: "flexible" });
  check("blade_flexible_part_guard_tree_only", sFlex.blades.length === 0 && sFlex.tips.length > 0 && sFlex.printability.printable,
    "blades=" + sFlex.blades.length + " tips=" + sFlex.tips.length);

  // D45 real sample verification in topo mode
  const d45 = parseSTL(readFileSync(path.join(webRoot, "samples/ripple_case_right_D45_part.stl")));
  const sD45 = optimizeSupports({ positions: d45 }, { bladeMode: "auto", partType: "rigid", maxIterations: 4, cylinderSides: 6 });
  check("blade_d45_sample_notched_with_fracture_features",
    sD45.blades.length >= 1 &&
    sD45.bladeAudit.totalTeeth >= 2 &&
    sD45.bladeAudit.totalCrackStopHoles >= sD45.blades.length &&
    sD45.blades.every((b) => (b.crackStopHole?.anchorCount ?? 1) === (b.bothEndsHigh ? 2 : 1)) &&
    sD45.bladeAudit.totalCrackStarters === sD45.blades.reduce((n, b) => n + (b.bothEndsHigh ? 2 : 1), 0) &&
    countOpenEdges(sD45.positions) === 0 &&
    sD45.printability.printable &&
    sD45.gate.verdict === "PASS",
    "blades=" + sD45.blades.length + " teeth=" + sD45.bladeAudit.totalTeeth + " csh=" + sD45.bladeAudit.totalCrackStopHoles + " cst=" + sD45.bladeAudit.totalCrackStarters + " openEdges=" + countOpenEdges(sD45.positions) + " gate=" + sD45.gate.verdict);

  // ================================================================ 2. SUBFLUSH DIMPLE TESTS
  // Strict cosmetic/visible tag guard: ZERO dimples on aesthetic (2), general (0), or no-touch (1) faces!
  const visTags = new Uint8Array(12);
  visTags[0] = CLASS_AESTHETIC;
  visTags[1] = CLASS_AESTHETIC;
  const sVis = generateSupports({ positions: box, tags: visTags }, { enableDimples: true, bladeMode: "off" });
  check("dimple_zero_on_cosmetic_visible_faces", sVis.dimples.length === 0, "dimples=" + sVis.dimples.length);

  const okTags = new Uint8Array(12);
  okTags.fill(CLASS_SUPPORT_OK);
  const sOk = generateSupports({ positions: box, tags: okTags }, { enableDimples: true, bladeMode: "off" });
  check("dimple_zero_on_general_untagged_faces", sOk.dimples.length === 0, "dimples=" + sOk.dimples.length);

  // Tagged hidden/mating faces get real subflush dimples with positive radial clearance & subflush fracture neck
  check("dimple_created_on_mating_face", sStd.dimples.length >= 1, "dimples=" + sStd.dimples.length);
  const d0 = sStd.dimples[0];
  check("dimple_neck_strictly_subflush",
    sStd.dimples.every((d) => d.neckSubflushMm > 0.05 && d.neckSubflushMm < d.depthMm && d.tipEnd[2] > d.z + d.depthMm),
    "depth=" + d0.depthMm + " neckSubflush=" + d0.neckSubflushMm + " tipEndZ=" + d0.tipEnd[2].toFixed(3) + " faceZ=" + d0.z.toFixed(3));
  check("dimple_positive_radial_clearance",
    sStd.dimples.every((d) => d.radialClearanceFloorMm > 0.01 && d.radialClearanceMouthMm > 0.02),
    "clearFloor=" + d0.radialClearanceFloorMm + " clearMouth=" + d0.radialClearanceMouthMm);

  // Real watertight carving on exported part STL
  const carvedBox = carveSubflushDimples(box, sStd.dimples, boxTags);
  const carvedOpen = countOpenEdges(carvedBox.positions);
  check("dimple_carved_part_watertight",
    carvedBox.carvedCount === sStd.dimples.length && carvedBox.outputTriCount > carvedBox.originalTriCount && carvedOpen === 0,
    "carved=" + carvedBox.carvedCount + " tris=" + carvedBox.originalTriCount + "->" + carvedBox.outputTriCount + " openEdges=" + carvedOpen + " ms=" + carvedBox.runtimeMs);

  // Audit rejects non-mating / non-subflush / colliding dimples
  const badDimAudit = auditSubflushDimples([
    { ...d0, tag: CLASS_AESTHETIC, neckSubflushMm: 0, radialClearanceFloorMm: -0.02 },
  ]);
  check("dimple_audit_catches_violations",
    badDimAudit.nonMatingViolations === 1 && badDimAudit.nonSubflushViolations === 1 && badDimAudit.clearanceViolations === 1,
    badDimAudit.reasons.join("; "));

  // Thin-wall guard skips dimples on 0.7 mm thin sheet (< 1.0 mm)
  const thinBox = makeBox(80, 50, 10, 120, 74, 10.7);
  const sThin = generateSupports({ positions: thinBox, tags: boxTags }, { enableDimples: true, bladeMode: "off" });
  check("dimple_skips_thin_wall_under_1mm", sThin.dimples.length === 0 && sThin.skippedDimples.length >= 1,
    "dimples=" + sThin.dimples.length + " skipped=" + sThin.skippedDimples.length + " reason=" + (sThin.skippedDimples[0]?.reason || "none"));

  // applyRecessedDimples wrapper returns carved mesh cleanly
  const applied = applyRecessedDimples({ positions: box, tags: boxTags }, sStd.dimples, boxTags);
  check("dimple_apply_wrapper_matches_carve", applied.carvedCount === carvedBox.carvedCount && countOpenEdges(applied.previewPositions) === 0,
    "carved=" + applied.carvedCount + " openEdges=" + countOpenEdges(applied.previewPositions));

  // ================================================================ 3. OPTIMIZER MAX PASSES (> 8 UP TO 20 + EARLY STOP)
  const opt16 = await optimizeToTargetConfidence({
    basePositions: box,
    worldPositions: box,
    faceTags: boxTags,
    targetConfidence: 0.99,
    maxIterations: 16,
    screenTrials: 24,
    finalTrials: 80,
    allowOrientationChange: false,
  });
  check("optimizer_accepts_max_iterations_gt_8", opt16.maxIterations === 16, "accepted=" + opt16.maxIterations);
  check("optimizer_early_stops_on_plateau",
    opt16.earlyStopped === true && opt16.iterations.some((x) => x.stage === "early_stop") && opt16.iterations.filter((x) => x.stage === "reinforce").length < 16,
    "reinforcePasses=" + opt16.iterations.filter((x) => x.stage === "reinforce").length + " reason=" + opt16.earlyStopReason);

  const optClamp25 = await optimizeToTargetConfidence({
    basePositions: box,
    worldPositions: box,
    faceTags: boxTags,
    targetConfidence: 0.99,
    maxIterations: 25,
    screenTrials: 24,
    finalTrials: 80,
    allowOrientationChange: false,
  });
  check("optimizer_clamps_max_iterations_at_20", optClamp25.maxIterations === 20, "accepted=" + optClamp25.maxIterations);


  // ================================================================ 5. REGRESSION TESTS FOR PRE-PUSH REVIEW FINDINGS
  // --- Finding 1: thin-wall dimple guard must run on meshes > 60k triangles
  for (const h of [0.7, 0.25]) {
    const sheet = subdivideMesh(makeBox(80, 50, 10, 120, 74, 10 + h), 7);
    const nT = sheet.length / 9;
    const shTags = new Uint8Array(nT);
    shTags.fill(CLASS_DIMPLE_ALLOWED, 0, nT / 6);
    const t0 = performance.now();
    const sSheet = generateSupports({ positions: sheet, tags: shTags }, { enableDimples: true, bladeMode: "off" });
    const ms = performance.now() - t0;
    const carvedSheet = carveSubflushDimples(sheet, sSheet.dimples, shTags);
    const plunged = sSheet.tips.filter((t) => t.contactZ > t.z + 0.01 || t.contactZ < t.z - 0.01).length;
    check("reg1_thin_sheet_" + h.toFixed(2) + "mm_over_100k_tris_zero_dimples",
      nT > 100000 && sSheet.dimples.length === 0 && carvedSheet.carvedCount === 0 && plunged === 0 &&
        sSheet.skippedDimples.length >= 1 && sSheet.skippedDimples.every((x) => x.reason === "thin_wall"),
      "tris=" + nT + " dimples=" + sSheet.dimples.length + " carved=" + carvedSheet.carvedCount + " plungedTips=" + plunged +
        " skipped=" + sSheet.skippedDimples.length + " reason=" + (sSheet.skippedDimples[0]?.reason || "none") + " ms=" + ms.toFixed(0));
  }
  {
    const thick = subdivideMesh(box, 7);
    const nT = thick.length / 9;
    const tkTags = new Uint8Array(nT);
    tkTags.fill(CLASS_DIMPLE_ALLOWED, 0, nT / 6);
    const sThick = generateSupports({ positions: thick, tags: tkTags }, { enableDimples: true, bladeMode: "off" });
    check("reg1_thick_box_over_100k_tris_still_gets_dimples", nT > 100000 && sThick.dimples.length >= 1,
      "tris=" + nT + " dimples=" + sThick.dimples.length);
  }

  // --- Finding 2: blade feeds are angled 47-80 deg tree branches, never vertical posts
  const sStdTree = generateSupports({ positions: box, tags: boxTags }, { bladeMode: "auto", partType: "rigid", enableDimples: true, bladeUndersideButtress: false });
  const feedCases = [["test_box", sStdTree], ["d45", sD45]];
  for (const [nm, res] of feedCases) {
    const angs = bladeFeedAngles(res);
    const vert = angs.filter((a) => a >= 82).length;
    const inRange = angs.filter((a) => a >= 47 && a <= 80).length;
    check("reg2_" + nm + "_blade_feeds_angled_no_vertical_posts",
      angs.length >= 1 && vert === 0 && inRange === angs.length && res.blades.every((b) => b.feedMode !== "tree" || (b.verticalColumnCount === 0 && b.unlinkedAnchorCount === 0)),
      "feeds=" + angs.length + " vertical=" + vert + " inRange=" + inRange + " min=" + (angs.length ? Math.min(...angs).toFixed(1) : "-") +
        " max=" + (angs.length ? Math.max(...angs).toFixed(1) : "-") + " angles=" + angs.map((a) => a.toFixed(1)).join(","));
  }
  {
    // Audit must flag a vertical direct post under a blade anchor.
    const fakeBlade = { ...tb, feedMode: "tree", trunkIds: [0], verticalColumnCount: 1, verticalFeedCount: 1 };
    const au = auditNotchedBlades([fakeBlade]);
    check("reg2_audit_flags_vertical_blade_post", au.invalidBladeCount === 1 && au.unbracedVerticalFenceCount === 1,
      "invalid=" + au.invalidBladeCount + " fence=" + au.unbracedVerticalFenceCount + " reasons=" + au.reasons.join("; "));
    check("reg2_audit_passes_real_angled_feeds", sStd.bladeAudit.invalidBladeCount === 0 && sStd.bladeAudit.unbracedVerticalFenceCount === 0,
      "invalid=" + sStd.bladeAudit.invalidBladeCount);
  }

  // --- Finding 3: optimizer respects Notched blades / Part type / Subflush dimples settings
  {
    const optBase = { basePositions: box, worldPositions: box, faceTags: boxTags, targetConfidence: 0.99, maxIterations: 3, screenTrials: 24, finalTrials: 60, allowOrientationChange: false };
    const oDef = await optimizeToTargetConfidence({ ...optBase, bladeMode: "auto", partType: "rigid" });
    const oOff = await optimizeToTargetConfidence({ ...optBase, bladeMode: "off", partType: "rigid" });
    const oFlex = await optimizeToTargetConfidence({ ...optBase, bladeMode: "auto", partType: "flexible" });
    const oNoDim = await optimizeToTargetConfidence({ ...optBase, bladeMode: "auto", partType: "rigid", enableDimples: false });
    const nb = (r) => (r.winningSupports?.blades || []).length;
    const nd = (r) => (r.winningSupports?.dimples || []).length;
    check("reg3_optimizer_rigid_auto_produces_blades", nb(oDef) >= 1, "blades=" + nb(oDef));
    check("reg3_optimizer_blade_mode_off_zero_blades", nb(oOff) === 0, "blades=" + nb(oOff));
    check("reg3_optimizer_flexible_part_zero_blades", nb(oFlex) === 0, "blades=" + nb(oFlex));
    check("reg3_optimizer_dimples_off_zero_dimples", nd(oDef) >= 1 && nd(oNoDim) === 0, "default=" + nd(oDef) + " off=" + nd(oNoDim));
    const appSrc = readFileSync(path.join(webRoot, "app.js"), "utf8");
    const gi = appSrc.indexOf("getOptimizeInput: () =>");
    const giBlock = gi >= 0 ? appSrc.slice(gi, appSrc.indexOf("onOptimized:", gi)) : "";
    check("reg3_ui_passes_support_options_to_optimizer_and_autorun", /supportUI\.readOptions\(\)/.test(giBlock),
      "getOptimizeInput forwards Supports panel options=" + /supportUI\.readOptions\(\)/.test(giBlock));
  }

  // --- Finding 4: base compliance V-notch flanks ~45 deg from vertical (continuous-contact B5 blade)
  {
    // Continuous B5 blades keep an unbroken top crest; the V notches are bottom-open compliance
    // slots in the lower web, recorded in blade.complianceNotches.
    const prof = bladeProfileEdges(tb, tbMesh);
    const notches = tb.complianceNotches || [];
    const horizT = Math.abs(tb.teeth[0].tx) >= Math.abs(tb.teeth[0].ty);
    const sp0 = tb.spineSamples[0], sp1 = tb.spineSamples[tb.spineSamples.length - 1];
    const h0 = horizT ? sp0.x : sp0.y, h1 = horizT ? sp1.x : sp1.y;
    const hOfS = (sv) => h0 + (h1 - h0) * (sv / Math.max(1e-9, sp1.s || 1));
    const zBotMin = Math.min(...tb.spineSamples.map((q) => q.zBot));
    const flankAngles = [];
    const Lb = sp1.s;
    const sortedN = notches.slice().sort((m, n) => m.s - n.s);
    // Local spine bottom at horizontal coordinate h.
    const zBotAt = (h) => {
      const sv = (h - h0) / ((h1 - h0) || 1) * Lb;
      let i = 0;
      while (i < tb.spineSamples.length - 2 && tb.spineSamples[i + 1].s < sv) i++;
      const A = tb.spineSamples[i], B = tb.spineSamples[i + 1];
      const t = Math.max(0, Math.min(1, (sv - A.s) / Math.max(1e-9, B.s - A.s)));
      return A.zBot + (B.zBot - A.zBot) * t;
    };
    let endLimited = 0;
    for (let ni = 0; ni < sortedN.length; ni++) {
      const n = sortedN[ni];
      for (const sideSel of ["L", "R"]) {
        const hM = hOfS(sideSel === "L" ? n.s - n.widthMm / 2 : n.s + n.widthMm / 2);
        const cands = [];
        for (const [p, q] of prof) {
          const lo = p[1] <= q[1] ? p : q, hi = p[1] <= q[1] ? q : p;
          if (hi[1] - lo[1] < 0.8) continue;
          if (Math.abs(lo[0] - hM) > 0.05) continue;
          if (Math.abs(lo[1] - zBotAt(lo[0])) > 0.06) continue;
          if (sideSel === "L" && hi[0] > lo[0] - 0.05) continue;
          if (sideSel === "R" && hi[0] < lo[0] + 0.05) continue;
          cands.push({ lo, hi, ds: Math.abs(hi[0] - lo[0]), dz: hi[1] - lo[1] });
        }
        if (!cands.length) continue;
        // Pad beyond this mouth: to the previous notch / blade start (L) or next notch / blade end (R).
        const padLen = sideSel === "L"
          ? (n.s - n.widthMm / 2) - (ni > 0 ? sortedN[ni - 1].s + sortedN[ni - 1].widthMm / 2 : 0)
          : (ni < sortedN.length - 1 ? sortedN[ni + 1].s - sortedN[ni + 1].widthMm / 2 : Lb) - (n.s + n.widthMm / 2);
        const rise = Math.max(...cands.map((c) => c.dz));
        if (padLen * 0.45 < rise - 0.05) { endLimited++; continue; }
        // The flank top corner is the candidate nearest the 45 deg shift; farther ones are diagonals.
        cands.sort((u, v) => Math.abs(u.ds - u.dz) - Math.abs(v.ds - v.dz));
        flankAngles.push(Math.atan2(cands[0].ds, cands[0].dz) * 180 / Math.PI);
      }
    }
    void endLimited;
    check("reg4_v_notch_flanks_45deg_from_vertical",
      tb.continuousContact === true && notches.length >= 3 && flankAngles.length >= 4 && flankAngles.every((x) => x >= 40 && x <= 50),
      "continuous=" + tb.continuousContact + " notches=" + notches.length + " flanks=" + flankAngles.length + " angles=" + flankAngles.map((x) => x.toFixed(1)).join(","));
  }

  // --- Finding 5: high-Z crack-starter wedge is a real 18 deg cut on the continuous crest
  for (const [nm, run] of [["tilted", tiltedRun], ["flat", [{ x: 90, y: 60, z: 10 }, { x: 114, y: 60, z: 10 }]], ["reversed", tiltedRun.slice().reverse()]]) {
    const wb = planNotchedBladeRun(run, { bladeToothWidthMm: 1.2, bladeToothPitchMm: 2.4, bladeNotchDepthMm: 1.2 }, 5, 0.8);
    const wmb = makeSimpleBuilder();
    emitNotchedBladeMesh(wmb, wb);
    const wm = wmb.toFloat32Array();
    const prof = bladeProfileEdges(wb, wm);
    const wedge = wb.crackStarterEndCut;
    const horizW = Math.abs(wb.teeth[0].tx) >= Math.abs(wb.teeth[0].ty);
    const sp0 = wb.spineSamples[0], sp1 = wb.spineSamples[wb.spineSamples.length - 1];
    const h0 = horizW ? sp0.x : sp0.y, h1 = horizW ? sp1.x : sp1.y;
    const hOfS = (sv) => h0 + (h1 - h0) * (sv / Math.max(1e-9, sp1.s || 1));
    const hA = hOfS(wedge.sStart), hB = hOfS(wedge.sEnd);
    const sIn = Math.min(hA, hB), sOut = Math.max(hA, hB);
    // Crest top edge across the wedge span: the candidate whose ends are highest.
    let best = null;
    for (const [p, q] of prof) {
      const ss = [p[0], q[0]].sort((m, n) => m - n);
      if (Math.abs(ss[0] - sIn) < 0.03 && Math.abs(ss[1] - sOut) < 0.03) {
        if (!best || (p[1] + q[1]) > (best[0][1] + best[1][1])) best = [p, q];
      }
    }
    let ang = NaN;
    if (best) {
      const [p, q] = best;
      const topAng = Math.atan2(q[1] - p[1], q[0] - p[0]);
      const edgeAng = Math.abs(h1 - h0) > 1e-6 ? Math.atan2(sp1.zEdge - sp0.zEdge, h1 - h0) : 0;
      let d = Math.abs(topAng - edgeAng) * 180 / Math.PI;
      if (d > 90) d = 180 - d;
      ang = d;
    }
    check("reg5_crack_starter_wedge_18deg_" + nm,
      ang >= 16 && ang <= 20 && Math.abs(wedge.angleDeg - 18) < 0.5,
      "measured=" + (Number.isFinite(ang) ? ang.toFixed(2) : "n/a") + " deg metadata=" + wedge.angleDeg + " span=" + sIn.toFixed(2) + ".." + sOut.toFixed(2));
  }

  // --- Finding 6: uncarved dimple tips stay on the nominal surface
  {
    const narrow = makeBox(80, 50, 10, 120, 51.0, 18);
    const nTags = new Uint8Array(12); nTags[0] = CLASS_DIMPLE_ALLOWED; nTags[1] = CLASS_DIMPLE_ALLOWED;
    const sNar = generateSupports({ positions: narrow, tags: nTags }, { enableDimples: true, bladeMode: "off" });
    const carveFail = sNar.skippedDimples.filter((x) => String(x.reason).startsWith("carve_") || x.reason === "near_non_mating").length;
    const plunged = sNar.tips.filter((t) => Math.abs(t.contactZ - t.z) > 0.005).length;
    check("reg6_uncarved_dimple_tips_restored_to_surface",
      carveFail >= 1 && sNar.dimples.length === 0 && plunged === 0 && sNar.tips.every((t) => !t.dimple),
      "carveSkipped=" + carveFail + " dimples=" + sNar.dimples.length + " plungedTips=" + plunged +
        " tips=" + sNar.tips.map((t) => t.z.toFixed(2) + "/" + t.contactZ.toFixed(2)).join(","));
    const sNarTopo = optimizeSupports({ positions: narrow, faceTags: nTags }, { enableDimples: true, bladeMode: "off", maxIterations: 2 });
    const plungedTopo = sNarTopo.tips.filter((t) => Math.abs(t.contactZ - t.z) > 0.005).length;
    check("reg6_uncarved_dimple_tips_restored_topo", (sNarTopo.dimples || []).length === 0 && plungedTopo === 0,
      "dimples=" + (sNarTopo.dimples || []).length + " plungedTips=" + plungedTopo);
    const carvedOk = sStd.tips.filter((t) => t.dimple).length;
    check("reg6_carved_dimple_tips_still_subflush", carvedOk >= 1 && sStd.tips.filter((t) => t.dimple).every((t) => t.contactZ > t.z + 0.3),
      "dimpleTips=" + carvedOk);
  }

  // --- Finding 9: crack-stop teeth / web seams are 2-manifold
  {
    const cases = [["tilted", tbMesh], ["curved", cbMesh]];
    for (const bl of sStd.blades) { const m = makeSimpleBuilder(); emitNotchedBladeMesh(m, bl); cases.push(["box_blade_" + bl.id, m.toFloat32Array()]); }
    for (const bl of sD45.blades) { const m = makeSimpleBuilder(); emitNotchedBladeMesh(m, bl); cases.push(["d45_blade_" + bl.id, m.toFloat32Array()]); }
    const bad = [];
    let worstNm = 0, worstOpen = 0;
    for (const [nm, mesh] of cases) {
      const e = countEdgeUse(mesh);
      worstNm = Math.max(worstNm, e.nonManifoldEdges); worstOpen = Math.max(worstOpen, e.openEdges);
      if (e.nonManifoldEdges || e.openEdges) bad.push(nm + ":open=" + e.openEdges + ",nm=" + e.nonManifoldEdges);
    }
    check("reg9_blade_mesh_manifold_no_open_or_nonmanifold_edges", bad.length === 0,
      "blades=" + cases.length + " maxOpen=" + worstOpen + " maxNonManifold=" + worstNm + (bad.length ? " bad=" + bad.join(" ") : ""));
  }

  // ================================================================ 4. BROWSER UI & STUDIO VISUAL RENDERS
  browser = await chromium.launch({ executablePath: "/opt/google/chrome/chrome", headless: true, args: ["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist"] });
  const ctx = await browser.newContext({ viewport: { width: 1400, height: 900 } });
  const page = await ctx.newPage();
  const pageErrors = [];
  page.on("pageerror", (e) => pageErrors.push(e.message));
  page.on("console", (m) => { if (m.type() === "error") { const loc = m.location()?.url || ""; if (!loc.endsWith("/favicon.ico")) pageErrors.push(m.text() + (loc ? " (" + loc + ")" : "")); } });

  await page.goto(base, { waitUntil: "domcontentloaded" });
  await page.waitForFunction(() => Boolean(window.SupportStudio && window.SupportStudio.state), null, { timeout: 15000 });

  // Verify Max passes options include 20 in UI
  const passOpts = await page.evaluate(() => {
    const sel = document.querySelector('[data-el="optPasses"]');
    return sel ? { val: sel.value, opts: Array.from(sel.options).map((o) => o.value) } : null;
  });
  check("ui_max_passes_up_to_20",
    passOpts && passOpts.val === "5" && passOpts.opts.includes("12") && passOpts.opts.includes("20"),
    JSON.stringify(passOpts));

  // Render helper: crisp studio 3D screenshot in D45 style (white part, warm orange supports, soft grey background)
  async function renderStudioShot(outFile, partArr, supArr, camPos, targetPos, fovDeg = 32, extraSetup = "") {
    await page.evaluate(async ({ pArr, sArr, cPos, tPos, fov, setup }) => {
      const THREE = await import("/vendor/three/three.module.js");
      let canvas = document.getElementById("shotCanvas");
      if (!canvas) {
        canvas = document.createElement("canvas");
        canvas.id = "shotCanvas";
        canvas.width = 1280;
        canvas.height = 820;
        canvas.style.cssText = "position:fixed;inset:0;width:1280px;height:820px;z-index:99999;background:#e8eaee;";
        document.body.appendChild(canvas);
      }
      const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true });
      renderer.setSize(1280, 820, false);
      renderer.setClearColor(0xe6e8ec, 1);
      renderer.toneMapping = THREE.ACESFilmicToneMapping;
      renderer.toneMappingExposure = 1.05;

      const scene = new THREE.Scene();
      const cam = new THREE.PerspectiveCamera(fov, 1280 / 820, 0.1, 1000);
      cam.position.set(cPos[0], cPos[1], cPos[2]);
      cam.up.set(0, 0, 1);
      cam.lookAt(tPos[0], tPos[1], tPos[2]);

      const hemi = new THREE.HemisphereLight(0xffffff, 0xb8bec8, 1.05);
      scene.add(hemi);
      const key = new THREE.DirectionalLight(0xfffaf2, 1.55);
      key.position.set(cPos[0] + 10, cPos[1] - 18, cPos[2] + 16);
      scene.add(key);
      const fill = new THREE.DirectionalLight(0xdce6f5, 0.65);
      fill.position.set(cPos[0] - 40, cPos[1] + 40, cPos[2] + 15);
      scene.add(fill);

      // Subtle build plate plane at Z=0
      const plate = new THREE.Mesh(
        new THREE.PlaneGeometry(240, 160),
        new THREE.MeshStandardMaterial({ color: 0xd5d8de, roughness: 0.92, metalness: 0.0 })
      );
      plate.position.set(tPos[0], tPos[1], -0.02);
      scene.add(plate);

      if (pArr && pArr.length) {
        const pg = new THREE.BufferGeometry();
        pg.setAttribute("position", new THREE.BufferAttribute(new Float32Array(pArr), 3));
        pg.computeVertexNormals();
        const pMat = new THREE.MeshStandardMaterial({ color: 0xf4f5f7, roughness: 0.42, metalness: 0.05 });
        scene.add(new THREE.Mesh(pg, pMat));
      }
      if (sArr && sArr.length) {
        const sg = new THREE.BufferGeometry();
        sg.setAttribute("position", new THREE.BufferAttribute(new Float32Array(sArr), 3));
        sg.computeVertexNormals();
        const sMat = new THREE.MeshStandardMaterial({ color: 0xe67e22, roughness: 0.48, metalness: 0.04 });
        scene.add(new THREE.Mesh(sg, sMat));
      }

      if (setup) {
        const fn = new Function("THREE", "scene", "cam", setup);
        fn(THREE, scene, cam);
      }

      renderer.render(scene, cam);
      await new Promise((r) => setTimeout(r, 80));
      window.__shotRenderer = renderer;
    }, { pArr: partArr, sArr: supArr, cPos: camPos, tPos: targetPos, fov: fovDeg, setup: extraSetup });

    await page.locator("#shotCanvas").screenshot({ path: outFile });
    await page.evaluate(() => {
      try { if (window.__shotRenderer) window.__shotRenderer.dispose(); } catch {}
      const c = document.getElementById("shotCanvas");
      if (c) c.remove();
    });
  }

  // Shot 1: Notched blade closeup rendered strictly from real generateSupports(...) output on the
  // tilted test part (white part, warm orange supports, soft grey studio background). No hand-built geometry.
  const bladePart = makeTiltedBoxAxis(102, 60, 10.0, 26, 8, 6, 10, "x");
  const bladeGen = generateSupports({ positions: bladePart }, { bladeMode: "on", partType: "rigid", bladeToothPitchMm: 2.4, bladeToothWidthMm: 1.2, bladeNotchDepthMm: 1.25 });
  const closeupAngles = bladeFeedAngles(bladeGen);
  const closeupGrounded = bladeGen.blades.filter((b) => b.feedMode === "raft" || Boolean(b.undersideButtress)).length;
  check("closeup_real_generator_output_has_blades_and_angled_feeds",
    bladeGen.blades.length >= 1 && (closeupGrounded === bladeGen.blades.length || (closeupAngles.length >= 1 && closeupAngles.every((x) => x >= 47 && x <= 80))),
    "blades=" + bladeGen.blades.length + " feeds=" + closeupAngles.length + " angles=" + closeupAngles.map((x) => x.toFixed(1)).join(","));
  // Look at the sloped side edge blade (runs along Y) from the front-left, slightly below.
  const sideBlade = bladeGen.blades.slice().sort((u, v) => Math.abs(u.x1 - u.x0) - Math.abs(v.x1 - v.x0))[0];
  const sbx = 0.5 * (sideBlade.x0 + sideBlade.x1), sby = 0.5 * (sideBlade.y0 + sideBlade.y1), sbz = 0.5 * (sideBlade.z0 + sideBlade.z1);
  const outward = sideBlade.x0 < 102 ? -1 : 1;
  await renderStudioShot(
    path.join(here, "notched_blade_closeup.png"),
    toArray(bladePart),
    toArray(bladeGen.positions),
    [sbx + outward * 17, sby - 15, sbz + 3.5],
    [sbx, sby, sbz - 1.0],
    30,
    ""
  );
  check("render_notched_blade_closeup", true, "saved tests/notched_blade_closeup.png from generateSupports output (support tris=" + Math.floor(bladeGen.positions.length / 9) + ")");

  // Shot 2: Subflush dimple closeup showing carved watertight countersunk dimples on bottom mating face
  // with tip plug & subflush fracture neck seated inside the dimple (positive radial clearance!)
  const dm = sStd.dimples[0];
  await renderStudioShot(
    path.join(here, "subflush_dimple_closeup.png"),
    toArray(carvedBox.positions),
    toArray(sStd.positions),
    [dm.x + 1.4, dm.y - 2.1, dm.z - 1.8],
    [dm.x, dm.y, dm.z - 0.08],
    38,
    ""
  );
  check("render_subflush_dimple_closeup", true, "saved tests/subflush_dimple_closeup.png");

  // Shot 3: Full Support Studio UI overview showing notched blade controls, collapsible settings,
  // subflush dimples summary + export note, and Max passes up to 20.
  await page.evaluate(() => {
    const autoChk = document.getElementById("autoRunDropChk");
    if (autoChk) autoChk.checked = false;
  });
  await page.evaluate(async () => { localStorage.clear(); await window.SupportStudio.clearSession(); });
  await page.reload({ waitUntil: "domcontentloaded" });
  await page.waitForFunction(() => Boolean(window.SupportStudio && window.SupportStudio.state), null, { timeout: 15000 });
  // Auto-run on drop is on by default: the full workflow orients, supports, and optimizes D45.
  await page.setInputFiles("#fileIn", path.join(webRoot, "samples/ripple_case_right_D45_part.stl"));
  await page.waitForFunction(() => window.SupportStudio.state.objects.length >= 1, null, { timeout: 15000 });
  await page.waitForFunction(() => window.SupportStudio.autoRun.lastSummary && window.SupportStudio.autoRun.lastSummary.completed, null, { timeout: 300000 });
  await page.click('[data-tab="supports"]');
  const nbControls = await page.evaluate(() => {
    const chk = [...document.querySelectorAll('.supfeat label.chk')].filter((el) => /Notched blades/i.test(el.textContent || '')).length;
    const sel = document.querySelectorAll('select[data-el="bladeMode"]').length;
    return { chk, sel };
  });
  check("ui_single_notched_blades_control", nbControls.chk === 0 && nbControls.sel === 1, JSON.stringify(nbControls));
  await page.waitForSelector(".supadv", { timeout: 5000 });
  await page.evaluate(() => {
    const adv = document.querySelector(".supadv");
    if (adv) adv.open = true;
  });
  await page.waitForFunction(() => window.SupportStudio.state.objects.some((o) => o.role === "support"), null, { timeout: 30000 });
  // Wait for the slice panel to finish so the overview shows real slice metrics and the island count.
  await page.waitForFunction(() => {
    const st = window.SupportStudio.state;
    const status = document.getElementById("sliceStatus");
    return Boolean(st.slice && st.slice.nLayers > 0) && !(status && /Slicing/.test(status.textContent || ""));
  }, null, { timeout: 120000 });
  await page.waitForTimeout(600);
  const sliceInfo = await page.evaluate(() => ({
    nLayers: window.SupportStudio.state.slice?.nLayers || 0,
    islandsAbove: window.SupportStudio.state.slice?.summary ? window.SupportStudio.state.slice.summary.islandsAbovePlate : null,
    status: document.getElementById("sliceStatus")?.textContent || "",
  }));
  await page.screenshot({ path: path.join(here, "support_v3_overview.png") });
  check("render_support_v3_overview", sliceInfo.nLayers > 0 && Number(sliceInfo.islandsAbove) === 0,
    "saved tests/support_v3_overview.png layers=" + sliceInfo.nLayers + " islandsAbovePlate=" + sliceInfo.islandsAbove + " status=" + sliceInfo.status);

  // Verify flexible guard works via UI too
  await page.selectOption('[data-el="partType"]', "flexible");
  const flexHintVisible = await page.evaluate(() => !document.querySelector('[data-el="flexHint"]').hidden);
  check("ui_flexible_hint_shown", flexHintVisible);

  // Verify zero console/page errors
  check("browser_zero_errors", pageErrors.length === 0, pageErrors.join(" | "));

  // Guardrails: HEAD unchanged at 25f2218, README untouched
  const head = execFileSync("git", ["rev-parse", "--short", "HEAD"], { cwd: webRoot }).toString().trim();
  const readmeMd5 = execFileSync("md5sum", ["README.md"], { cwd: webRoot }).toString().trim().split(/\s+/)[0];
  check("git_head_25f2218", head === "25f2218", head);
  check("readme_untouched", readmeMd5 === "28a3433f36d2cd7d6207d8c30f74426c", readmeMd5);
} finally {
  if (browser) await browser.close();
  server.kill();
}

results.push("SUMMARY: " + pass + " passed, " + fail + " failed");
writeFileSync(path.join(here, "notched_blade_subflush_results.txt"), results.join("\n") + "\n");
console.log("SUMMARY: " + pass + " passed, " + fail + " failed");
process.exit(fail === 0 ? 0 : 1);
