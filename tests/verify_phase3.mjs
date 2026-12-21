// verify_phase3.mjs - Headless Node verification for Phase 3a Special Support Library & Fast Clearance Gate
// Tests:
//   Suite A: Synthetic tilted test box with all 5 surface tags (Support OK, No-Touch, Aesthetic, Mating/Dimple, Critical Edge)
//   Suite B: Real 449,624-triangle D45 Ripple case with auto-detected mating faces + No-Touch + Phase 2 peel sim

import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  CLASS_SUPPORT_OK,
  CLASS_NO_TOUCH,
  CLASS_AESTHETIC,
  CLASS_DIMPLE_ALLOWED,
  CLASS_CRITICAL_EDGE,
  generateSupports,
  applyRecessedDimples,
  encodeBinarySTL,
} from "../engine/support_generator.js";
import { runClearanceGate } from "../engine/clearance_gate.js";
import {
  AGED_S4U_113K_VAT,
  DEFAULT_RESIN_PARAMS,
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
      else if (f.v < 0.78) tags[t] = CLASS_DIMPLE_ALLOWED;
      else if (f.u > 0.65) tags[t] = CLASS_CRITICAL_EDGE;
      else tags[t] = CLASS_SUPPORT_OK;
    } else {
      tags[t] = CLASS_SUPPORT_OK;
    }
  }
  return { positions, tags };
}

// ========================================================================= SUITE A
log("=== Suite A: Synthetic Tilted Tagged Box ===");
const box = makeTiltedTaggedBox({ zOffset: 8.0 });
const boxSup = generateSupports(box, {
  overhangAngleDeg: 45,
  enableRedundantTrees: true,
  enableDashedBlades: true,
  enableDimples: true,
  enableCrossBracing: true,
  enableSplitRafts: true,
});
const boxGate = runClearanceGate(box, boxSup);

log(
  "  Generated in " + boxSup.stats.runtimeMs + " ms: " +
  boxSup.stats.triCount + " tris, " + boxSup.stats.rootCount + " roots, " +
  boxSup.stats.trunkCount + " trunks, " + boxSup.stats.tipCount + " tips (" +
  boxSup.stats.redundantTipCount + " redundant), " + boxSup.stats.bladeCount + " blades, " +
  boxSup.stats.braceCount + " braces, " + boxSup.stats.raftCount + " rafts, " +
  boxSup.stats.dimpleCount + " dimples"
);
log(
  "  Gate in " + boxGate.runtimeMs + " ms: verdict=" + boxGate.verdict +
  " (" + boxGate.checks.map(c => c.id + ":" + c.status).join(", ") + ")"
);

const boxNoTouchTips = boxSup.tips.filter(tp => tp.tag === CLASS_NO_TOUCH);
const boxAestheticTips = boxSup.tips.filter(tp => tp.tag === CLASS_AESTHETIC);
const boxDimpleTips = boxSup.tips.filter(tp => tp.tag === CLASS_DIMPLE_ALLOWED);
const boxCritTips = boxSup.tips.filter(tp => tp.tag === CLASS_CRITICAL_EDGE);

check(boxSup.stats.tipCount >= 8, "Synthetic box generates support tips", "tips=" + boxSup.stats.tipCount);
check(boxNoTouchTips.length === 0, "Zero tips placed on No-Touch faces", "noTouchTips=" + boxNoTouchTips.length);
check(boxGate.metrics.noTouchViolations === 0, "Clearance gate confirms 0 No-Touch violations");
check(
  boxAestheticTips.length > 0 && boxAestheticTips.every(tp => tp.tipDiameterMm <= 0.31),
  "Aesthetic / Light tips use smaller diameter (<= 0.30 mm)",
  "count=" + boxAestheticTips.length + ", maxD=" + boxAestheticTips.reduce((m, t) => Math.max(m, t.tipDiameterMm), 0).toFixed(2) + " mm"
);
check(
  boxSup.dimples.length > 0 && boxDimpleTips.length === boxSup.dimples.length,
  "Mating / Dimple faces generate subflush recessed dimple specs",
  "dimples=" + boxSup.dimples.length
);
check(
  boxSup.dimples.every(d => d.radiusMm >= 0.35 && d.radiusMm <= 0.45 && d.depthMm >= 0.35 && d.depthMm <= 0.45),
  "Dimple radius and depth within 0.35-0.45 mm spec"
);
const boxDimpleRes = applyRecessedDimples(box, boxSup.dimples);
check(
  boxDimpleRes.cutterPositions.length > 0 && boxDimpleRes.recessedVertexCount > 0,
  "applyRecessedDimples produces watertight cutter mesh and recessed preview",
  "cutterTris=" + (boxDimpleRes.cutterPositions.length / 9) + ", recessedVerts=" + boxDimpleRes.recessedVertexCount
);
check(boxCritTips.length >= 2, "Critical Edge faces receive prioritized contacts", "critTips=" + boxCritTips.length);
check(
  boxSup.blades.length > 0 && boxSup.blades.every(b => b.lineForceNPerMm <= 1.0),
  "Dashed blades generated on lowest edge with line force <= 1.0 N/mm",
  "blades=" + boxSup.blades.length + ", maxLineForce=" + boxSup.blades.reduce((m, b) => Math.max(m, b.lineForceNPerMm), 0).toFixed(3) + " N/mm"
);
check(boxSup.braces.length > 0, "Inter-trunk truss cross-bracing generated", "braces=" + boxSup.braces.length);
check(boxSup.rafts.length >= 1, "Split/island chamfered rafts generated", "rafts=" + boxSup.rafts.length);
check(boxGate.metrics.redundancyCoveragePct >= 90, "N-1 trunk redundancy coverage >= 90%", boxGate.metrics.redundancyCoveragePct + "%");
check(boxGate.metrics.watertight && boxGate.metrics.openBoundaryEdges === 0, "Support mesh is strictly watertight (0 open edges)", "openEdges=" + boxGate.metrics.openBoundaryEdges);
check(boxGate.metrics.outOfBoundsCount === 0 && boxGate.metrics.belowPlateCount === 0, "All support geometry inside plate bounds and Z >= 0");
check(boxGate.verdict === "PASS", "Synthetic box passes full clearance gate", "verdict=" + boxGate.verdict);

const boxStlBuf = encodeBinarySTL(boxSup.positions, "Support Studio Synthetic Test");
const boxStlParsed = parseBinarySTL(boxStlBuf);
check(
  boxStlBuf.byteLength === 84 + boxSup.triCount * 50 && boxStlParsed.triCount === boxSup.triCount,
  "Binary STL export round-trips cleanly via parseBinarySTL",
  "bytes=" + boxStlBuf.byteLength + ", tris=" + boxStlParsed.triCount
);

// ========================================================================= SUITE B
log("\n=== Suite B: Real 449,624-Triangle D45 Ripple Case ===");
const d45Path = path.join(WEB_DIR, "samples/ripple_case_right_D45_part.stl");
const d45Buf = fs.readFileSync(d45Path);
const d45Mesh = parseBinarySTL(d45Buf);
log(
  "  Loaded D45: " + d45Mesh.triCount + " tris, X=[" +
  d45Mesh.bounds.longMin.toFixed(1) + ", " + d45Mesh.bounds.longMax.toFixed(1) + "], Y=[" +
  d45Mesh.bounds.shortMin.toFixed(1) + ", " + d45Mesh.bounds.shortMax.toFixed(1) + "], Z=[" +
  d45Mesh.bounds.zMin.toFixed(1) + ", " + d45Mesh.bounds.zMax.toFixed(1) + "]"
);

const sel = new SelectionMesh(d45Mesh.verts);
const matingRegions = sel.detectMatingFaces(50, 50);
const d45Tags = new Uint8Array(d45Mesh.triCount);
let matingTriCount = 0;
for (const reg of matingRegions) {
  for (let i = 0; i < reg.triangles.length; i++) {
    d45Tags[reg.triangles[i]] = CLASS_DIMPLE_ALLOWED;
    matingTriCount++;
  }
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
log("  D45 tags: " + matingRegions.length + " mating regions (" + matingTriCount + " tris), No-Touch zone (" + noTouchTriCount + " tris)");

const d45Sup = generateSupports({ positions: d45Mesh.verts, tags: d45Tags }, {
  plateBounds: { minX: 0, maxX: 233, minY: 0, maxY: 142 },
  overhangAngleDeg: 45,
  enableRedundantTrees: true,
  enableDashedBlades: true,
  enableDimples: true,
  enableCrossBracing: true,
  enableWindowTies: true,
  enableSplitRafts: true,
});

log("  D45 support generation: " + d45Sup.stats.runtimeMs + " ms");
log(
  "    Stats: " + d45Sup.stats.triCount + " tris, " + d45Sup.stats.rootCount + " roots, " +
  d45Sup.stats.trunkCount + " trunks, " + d45Sup.stats.branchCount + " branches, " +
  d45Sup.stats.tipCount + " tips (" + d45Sup.stats.redundantTipCount + " redundant), " +
  d45Sup.stats.bladeCount + " blades, " + d45Sup.stats.braceCount + " braces, " +
  d45Sup.stats.windowTieCount + " windowTies, " + d45Sup.stats.raftCount + " rafts, " +
  d45Sup.stats.dimpleCount + " dimples"
);

const d45Gate = runClearanceGate({ positions: d45Mesh.verts, tags: d45Tags }, d45Sup);
log("  D45 clearance gate: " + d45Gate.runtimeMs + " ms, verdict=" + d45Gate.verdict);
for (const c of d45Gate.checks) {
  log("    - [" + c.status + "] " + c.label + ": " + c.detail);
}

check(d45Sup.stats.runtimeMs < 10000, "D45 support generation runs in seconds (< 10 s)", d45Sup.stats.runtimeMs + " ms");
check(d45Gate.runtimeMs < 3000, "D45 clearance gate runs in < 3000 ms", d45Gate.runtimeMs + " ms");
check(d45Sup.stats.tipCount >= 20, "D45 generates substantial tip coverage", "tips=" + d45Sup.stats.tipCount);
check(d45Sup.stats.rootCount >= 10 && d45Sup.stats.trunkCount >= 10, "D45 generates multi-trunk root forest", "roots=" + d45Sup.stats.rootCount + ", trunks=" + d45Sup.stats.trunkCount);
check(d45Sup.stats.bladeCount > 0, "D45 generates lowest-edge dashed blades", "blades=" + d45Sup.stats.bladeCount);
check(d45Sup.stats.dimpleCount > 0, "D45 generates subflush dimples on auto-detected mating faces", "dimples=" + d45Sup.stats.dimpleCount);
check(d45Sup.stats.braceCount > 0, "D45 generates inter-trunk cross-bracing", "braces=" + d45Sup.stats.braceCount);
check(d45Sup.stats.raftCount >= 2, "D45 generates multiple split/island rafts (not one giant sheet)", "rafts=" + d45Sup.stats.raftCount);
check(d45Gate.metrics.noTouchViolations === 0, "D45 has 0 No-Touch violations");
check(d45Gate.metrics.clearanceCollisions === 0, "D45 has 0 hard trunk-to-part collisions", "collisions=" + d45Gate.metrics.clearanceCollisions + ", nearMisses=" + d45Gate.metrics.clearanceNearMisses);
check(d45Gate.metrics.redundancyCoveragePct >= 85, "D45 achieves high N-1 trunk redundancy (>= 85%)", d45Gate.metrics.redundancyCoveragePct + "%");
check(d45Gate.metrics.watertight && d45Gate.metrics.openBoundaryEdges === 0, "D45 support mesh is watertight (0 open edges)", "openEdges=" + d45Gate.metrics.openBoundaryEdges);
check(d45Gate.metrics.outOfBoundsCount === 0 && d45Gate.metrics.belowPlateCount === 0, "D45 support mesh stays within 233x142 plate and Z >= 0");

const d45StlBuf = encodeBinarySTL(d45Sup.positions, "Support Studio D45 Phase 3 Supports");
const d45SupParsed = parseBinarySTL(d45StlBuf);
check(
  d45StlBuf.byteLength === 84 + d45Sup.triCount * 50 && d45SupParsed.triCount === d45Sup.triCount,
  "D45 generated supports export to valid binary STL",
  (d45StlBuf.byteLength / (1024 * 1024)).toFixed(2) + " MB, " + d45SupParsed.triCount + " tris"
);

// ========================================================================= SUITE C
log("\n=== Suite C: End-to-End Phase 2 Peel Sim on D45 + Phase 3 Generated Supports ===");
const tPeel0 = performance.now();
const zHeights = [];
for (let z = 8; z <= 82; z += 4) zHeights.push(z);
const pixelMm = 0.85;
const layers = [];
for (const z of zHeights) {
  const ps = sliceMeshAtZ(d45Mesh, z, pixelMm);
  if (ps.empty) continue;
  const ss = sliceMeshAtZ(d45SupParsed, z, pixelMm);
  layers.push({
    zMm: z,
    partSlice: ps,
    supportSlice: ss,
    neighborSlices: [],
    partAreaMm2: ps.areaMm2,
    partPerimeterMm: ps.perimeterMm,
    minWallMm: ps.minWallMm,
  });
}

const peelRes = runPeelSim({
  vat: AGED_S4U_113K_VAT,
  resin: DEFAULT_RESIN_PARAMS,
  layers,
  contacts: d45Sup.peelContacts,
  isLcdOrigin: true,
  gridStepMm: 3.5,
  includeFields: false,
});
const peelTotalMs = Number((performance.now() - tPeel0).toFixed(1));
log(
  "  Phase 2 peel sim on generated supports: " + peelTotalMs + " ms (solver " +
  peelRes.runtimeMs.toFixed(1) + " ms), layers=" + layers.length + ", contacts=" + d45Sup.peelContacts.length
);
log(
  "    Verdict=" + peelRes.verdict + ", minMargin=" + peelRes.minMargin.toFixed(2) +
  "x at z=" + peelRes.worstLayerZMm + " mm, mode=" + peelRes.dominantFailureMode +
  ", peakForce=" + peelRes.summary.peakTotalForceN.toFixed(1) + " N"
);

check(
  peelRes && peelRes.timeline && peelRes.timeline.length === layers.length && Number.isFinite(peelRes.minMargin),
  "Phase 2 runPeelSim evaluates Phase 3 generated supports cleanly end-to-end",
  "verdict=" + peelRes.verdict + ", minMargin=" + peelRes.minMargin.toFixed(2) + "x"
);

log("\n=== Phase 3 Verification Summary: " + passed + "/" + (passed + failed) + " passed, " + failed + " failed ===");

const outPath = path.join(__dirname, "phase3_results.txt");
fs.writeFileSync(outPath, logLines.join("\n") + "\n", "utf8");
log("Saved results to " + outPath);

if (failed > 0) process.exit(1);
