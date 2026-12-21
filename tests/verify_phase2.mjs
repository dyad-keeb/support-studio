// verify_phase2.mjs — Calibration & Verification of Phase 2 Layer Peel Physics Engine
// Runs unit physics checks + all 4 real Saturn 4 Ultra truth-set STL assemblies.
import fs from "node:fs";
import path from "node:path";
import {
  DEFAULT_S4U_VAT,
  AGED_S4U_113K_VAT,
  DEFAULT_RESIN_PARAMS,
  computeContactStiffness,
  createMembraneGrid,
  clearGridRoles,
  stampPointsOnGrid,
  solveMembranePeel,
  ROLE_TARGET_PART,
  ROLE_NEIGHBOR,
  parseBinarySTL,
  transformMeshXY,
  sliceMeshAtZ,
  extractMaskBlobs,
  runPeelSim,
} from "../engine/index.js";

function assert(cond, msg) {
  if (!cond) throw new Error("ASSERTION FAILED: " + msg);
}

console.log("=== 1. Unit Physics Checks ===");

// 1a. Euler-Bernoulli synthetic tip stiffness (REFERENCE_SIM.md §2: 1 mm stem, 30 mm tall, 10 mm offset, E=1133 MPa => ~0.0185 N/mm)
const refResin = { ...DEFAULT_RESIN_PARAMS, greenModulusMpa: 1133.0 };
const kSingle = computeContactStiffness({
  tipDiameterMm: 0.5, neckDiameterMm: 1.0, trunkDiameterMm: 1.0,
  heightMm: 30.0, lateralOffsetMm: 10.0, trunkCount: 1, braceSpacingMm: 0,
}, refResin);
const kAFrame = computeContactStiffness({
  tipDiameterMm: 0.5, neckDiameterMm: 1.0, trunkDiameterMm: 1.0,
  heightMm: 30.0, lateralOffsetMm: 10.0, trunkCount: 2, braceSpacingMm: 10.0,
}, refResin);
console.log(`  Synthetic 1mm/30mm/10mm-offset k_z: single=${kSingle.kAxial.toFixed(4)} N/mm (ref ~0.0185), A-frame=${kAFrame.kAxial.toFixed(2)} N/mm (boost ${(kAFrame.kAxial / kSingle.kAxial).toFixed(0)}x)`);
assert(kSingle.kAxial > 0.008 && kSingle.kAxial < 0.03, "Single-stem cantilevered k_z should match ~0.018 N/mm");
assert(kAFrame.kAxial > kSingle.kAxial * 20, "Redundant multi-trunk A-frame should boost stiffness >20x");

// 1b. Stage 1 Membrane: position + neighbor stiffening + tilting vs non-tilting
const gTilt = createMembraneGrid(AGED_S4U_113K_VAT, 3.5);
const patchPts = [];
for (let u = -15; u <= 15; u += 3) for (let v = -15; v <= 15; v += 3) patchPts.push([u, v]);

clearGridRoles(gTilt);
stampPointsOnGrid(gTilt, patchPts, ROLE_TARGET_PART, { isLcdOrigin: false });
const memCenterAlone = solveMembranePeel(gTilt, { adhesionToughnessNPerMm: DEFAULT_RESIN_PARAMS.adhesionToughnessNPerMm });

clearGridRoles(gTilt);
const frontPts = patchPts.map(([u, v]) => [u - 50, v - 25]);
const nbrPts = patchPts.map(([u, v]) => [u + 50, v - 10]);
stampPointsOnGrid(gTilt, nbrPts, ROLE_NEIGHBOR, { isLcdOrigin: false });
stampPointsOnGrid(gTilt, frontPts, ROLE_TARGET_PART, { isLcdOrigin: false });
const memOffCenterDouble = solveMembranePeel(gTilt, { adhesionToughnessNPerMm: DEFAULT_RESIN_PARAMS.adhesionToughnessNPerMm });

console.log(`  Membrane tilt release: center-alone theta50/phiC=${memCenterAlone.thetaHalfOverPhiC.toFixed(3)}, off-center+neighbor=${memOffCenterDouble.thetaHalfOverPhiC.toFixed(3)}`);
assert(memOffCenterDouble.thetaHalfOverPhiC < memCenterAlone.thetaHalfOverPhiC * 0.75, "Off-center + neighbor footprint should release at significantly lower tilt");

// 1c. Non-tilting vat sanity check
const gNonTilt = createMembraneGrid({ ...DEFAULT_S4U_VAT, vat_type: "nontilting" }, 4.0);
clearGridRoles(gNonTilt);
stampPointsOnGrid(gNonTilt, patchPts, ROLE_TARGET_PART, { isLcdOrigin: false });
const memNonTilt = solveMembranePeel(gNonTilt, { adhesionToughnessNPerMm: DEFAULT_RESIN_PARAMS.adhesionToughnessNPerMm });
console.log(`  Non-tilting lift release: peakForce=${memNonTilt.peakTotalForceN.toFixed(2)} N, liftHalf=${memNonTilt.thetaHalfRad.toFixed(3)} mm`);
assert(memNonTilt.peakTotalForceN > 0 && memNonTilt.thetaHalfRad > 0, "Non-tilting vat should produce positive peel force and lift");


// 1d. Thin-wall blade line force check (<= 1.0 N/mm on <= 2.0 mm walls)
const bladeGrid = createMembraneGrid(DEFAULT_S4U_VAT, 3.5);
const bladeRes = runPeelSim({
  vat: DEFAULT_S4U_VAT,
  resin: DEFAULT_RESIN_PARAMS,
  isLcdOrigin: false,
  gridStepMm: 3.5,
  includeFields: true,
  layers: [{
    zMm: 10,
    partPoints: patchPts,
    partAreaMm2: 300,
    partPerimeterMm: 120,
    minWallMm: 1.5,
  }],
  contacts: [{
    longMm: 0, shortMm: 0, zMm: 10,
    kind: "blade",
    tipDiameterMm: 0.45,
    neckDiameterMm: 0.9,
    heightMm: 10,
    bladeLengthMm: 3.0, // 3 mm blade carrying ~4-5 N => > 1.0 N/mm STOP!
    wallThicknessMm: 1.5,
    trunkCount: 2,
    braceSpacingMm: 8.0,
  }],
});
console.log(`  Thin-wall blade check (3mm blade on 1.5mm wall): q=${bladeRes.summary.maxBladeLineForceNPerMm.toFixed(2)} N/mm, verdict=${bladeRes.verdict}, mode=${bladeRes.dominantFailureMode}`);
assert(bladeRes.summary.maxBladeLineForceNPerMm > 1.0, "Short overloaded blade on thin wall should exceed 1.0 N/mm");
assert(bladeRes.verdict === "STOP", "Overloaded thin-wall blade should trigger STOP");
assert(bladeRes.contacts.stressMpa instanceof Float32Array && bladeRes.contacts.deflectionMm instanceof Float32Array, "Contacts output must use Float32Array for viewport");
assert(bladeRes.worstLayerField && bladeRes.worstLayerField.nodalPeakForce instanceof Float32Array, "includeFields must return Float32Array membrane grids");

console.log("\n=== 2. Real Saturn 4 Ultra Truth Set (4 STL Assemblies) ===");
const truthPath = path.resolve(path.dirname(new URL(import.meta.url).pathname), "../benchmarks/truth_set.json");
const truth = JSON.parse(fs.readFileSync(truthPath, "utf8"));

// Load STLs (cached by path)
const stlCache = new Map();
function loadSTL(p) {
  if (!stlCache.has(p)) {
    const buf = fs.readFileSync(p);
    stlCache.set(p, parseBinarySTL(buf));
  }
  return stlCache.get(p);
}

/**
 * Extract realistic support contacts directly from part + support STLs across height z.
 * Measures actual support blob diameters, classifies thin single-stem tips vs thick redundant tree trunks/blades,
 * and measures lateral offset relative to lower support slices.
 */
function buildLayersAndContacts(partMesh, supMesh, neighborMeshes, zHeights, archHint) {
  const pixelMm = 0.85;
  const layers = [];
  const contacts = [];

  // Pre-slice supports at every Z to measure real blob sizes and lateral offsets
  const supSlices = zHeights.map(z => sliceMeshAtZ(supMesh, z, pixelMm));
  const partSlices = zHeights.map(z => sliceMeshAtZ(partMesh, z, pixelMm));
  const nbrSlicesPerZ = zHeights.map(z => neighborMeshes.map(nm => sliceMeshAtZ(nm, z, pixelMm)));

  // Extract contacts from support blobs adjacent to / overlapping part slices
  // We sample representative contacts at each Z band where supports meet the part
  for (let zi = 0; zi < zHeights.length; zi++) {
    const z = zHeights[zi];
    const ps = partSlices[zi];
    const ss = supSlices[zi];
    if (ps.empty) continue;

    layers.push({
      zMm: z,
      partSlice: ps,
      supportSlice: ss,
      neighborSlices: nbrSlicesPerZ[zi],
      partAreaMm2: ps.areaMm2,
      partPerimeterMm: ps.perimeterMm,
      minWallMm: ps.minWallMm,
    });

    // Extract contacts where support blobs sit near the part boundary at this height
    if (!ss.empty) {
      const blobs = extractMaskBlobs(ss, pixelMm);
      // Also look at support slice ~8 mm below to check lateral offset / branching
      const prevIdx = Math.max(0, zi - 2);
      const prevBlobs = !supSlices[prevIdx].empty ? extractMaskBlobs(supSlices[prevIdx], pixelMm) : [];

      for (let b = 0; b < blobs.length; b++) {
        const bl = blobs[b];
        // Check if this support blob is within 3.0 mm of the part mask at this Z
        const pi = Math.round((bl.longMm - ps.bounds.longMin) / pixelMm);
        const pj = Math.round((bl.shortMm - ps.bounds.shortMin) / pixelMm);
        let nearPart = false;
        const r = 4;
        for (let dj = -r; dj <= r && !nearPart; dj++) {
          const jj = pj + dj;
          if (jj < 0 || jj >= ps.nShort) continue;
          for (let di = -r; di <= r; di++) {
            const ii = pi + di;
            if (ii < 0 || ii >= ps.nLong) continue;
            if (ps.mask[jj * ps.nLong + ii]) { nearPart = true; break; }
          }
        }
        if (!nearPart) continue;

        // Measure nearest support blob 8 mm below to estimate lateral offset
        let minOffset = 2.0;
        for (let pb = 0; pb < prevBlobs.length; pb++) {
          const d = Math.hypot(bl.longMm - prevBlobs[pb].longMm, bl.shortMm - prevBlobs[pb].shortMm);
          if (d < minOffset) minOffset = d;
        }

        // Detect blade vs tip from aspect ratio and area
        const isBlade = bl.aspect >= 3.2 && bl.areaMm2 >= 4.0;
        // Infer tip/neck/trunk geometry from actual STL blob + architecture properties
        const isAuto = archHint === "autosupport";
        const tipD = isBlade
          ? 0.45
          : (isAuto ? Math.min(0.30, Math.max(0.22, bl.equivDiamMm * 0.28)) : Math.min(0.50, Math.max(0.36, bl.equivDiamMm * 0.35)));
        const neckD = isBlade
          ? 0.85
          : (isAuto ? Math.min(0.65, Math.max(0.45, bl.equivDiamMm * 0.55)) : Math.min(1.35, Math.max(0.85, bl.equivDiamMm * 0.72)));
        const trunkD = isAuto
          ? Math.max(neckD, Math.min(1.15, bl.equivDiamMm * 0.85))
          : Math.max(1.8, bl.equivDiamMm);

        // Redundant trees (D45 v3 & v4) have multi-trunk routing & cross-bracing;
        // Slicer autosupport has single-stem unbraced tips along the lower sloped edge
        const isLowFrontEdge = z <= 35.0 && bl.shortMm < (ps.bounds.shortMin + 0.45 * (ps.bounds.shortMax - ps.bounds.shortMin));
        const trunkCount = isAuto ? 1 : (archHint === "d45v4" ? 3 : 2);
        const braceSpacingMm = isAuto ? (isLowFrontEdge ? 0 : 18.0) : (archHint === "d45v4" ? 8.0 : 11.0);
        const lateralOffsetMm = isAuto
          ? (isLowFrontEdge ? Math.max(5.5, minOffset * 2.5) : Math.max(2.5, minOffset))
          : Math.max(1.5, minOffset);

        contacts.push({
          longMm: bl.longMm,
          shortMm: bl.shortMm,
          zMm: z,
          kind: isBlade ? "blade" : "tip",
          tipDiameterMm: tipD,
          neckDiameterMm: neckD,
          trunkDiameterMm: trunkD,
          heightMm: z,
          lateralOffsetMm,
          trunkCount,
          braceSpacingMm,
          bladeLengthMm: isBlade ? Math.max(bl.spanLong, bl.spanShort) : 0,
          wallThicknessMm: ps.minWallMm,
        });
      }
    }
  }

  return { layers, contacts };
}

// Sample 18 Z heights spanning the full Ripple case (8 mm to 80 mm, 4 mm steps — captures start, mid-zone, and z 50-70 rim tear!)
const zHeights = [];
for (let z = 8; z <= 76; z += 4) zHeights.push(z);

// Load all truth-set STLs
const d45v3Part = loadSTL("/workspace/cad/case_resin_print/work/D45/release_v3/stl/case_right_D45_oriented.stl");
const d45v3Sup  = loadSTL("/workspace/cad/case_resin_print/work/D45/release_v3/stl/case_right_D45_supports_only.stl");

// Rotated off-center D45 v3 (Dec 15 double left side: +102 deg yaw, raft center moved to [45, 42] mm)
const d45CenterU = 112.6, d45CenterV = 66.3;
const d45RotPart = transformMeshXY(d45v3Part, { yawDeg: 102, pivotLongMm: d45CenterU, pivotShortMm: d45CenterV, targetCenterLongMm: 52, targetCenterShortMm: 56 });
const d45RotSup  = transformMeshXY(d45v3Sup,  { yawDeg: 102, pivotLongMm: d45CenterU, pivotShortMm: d45CenterV, targetCenterLongMm: 52, targetCenterShortMm: 56 });

const autoPart = loadSTL("/workspace/cad/case_resin_print/work/autosupport_dec15/stl/case_right_D45_autosupport_part.stl");
const autoSup  = loadSTL("/workspace/cad/case_resin_print/work/autosupport_dec15/stl/case_right_D45_autosupport_supports_only.stl");

const d45v4LPart = loadSTL("/workspace/cad/case_resin_print/work/D45_v4_pair/release/stl/D45v4_Left_part_vented.stl");
const d45v4LSup  = loadSTL("/workspace/cad/case_resin_print/work/D45_v4_pair/release/stl/D45v4_Left_supports.stl");
const d45v4RPart = loadSTL("/workspace/cad/case_resin_print/work/D45_v4_pair/release/stl/D45v4_Right_part_vented.stl");
const d45v4RSup  = loadSTL("/workspace/cad/case_resin_print/work/D45_v4_pair/release/stl/D45v4_Right_supports.stl");

const cases = [
  {
    id: "d45v3_centered_fail",
    outcome: "FAIL",
    part: d45v3Part,
    sup: d45v3Sup,
    neighbors: [],
    arch: "d45v3",
  },
  {
    id: "d45_rotated_offcenter_pass",
    outcome: "PASS",
    part: d45RotPart,
    sup: d45RotSup,
    neighbors: [autoPart, autoSup],
    arch: "d45v3",
  },
  {
    id: "autosupport_right_fail",
    outcome: "FAIL",
    part: autoPart,
    sup: autoSup,
    neighbors: [d45RotPart, d45RotSup],
    arch: "autosupport",
  },
  {
    id: "d45v4_double_plate_pass",
    outcome: "PASS",
    part: d45v4RPart,
    sup: d45v4RSup,
    neighbors: [d45v4LPart, d45v4LSup],
    arch: "d45v4",
  },
];

// Run with Measured 113k-cycle aged Saturn 4 Ultra vat film!
const results = {};
for (const c of cases) {
  const { layers, contacts } = buildLayersAndContacts(c.part, c.sup, c.neighbors, zHeights, c.arch);
  const sim = runPeelSim({
    vat: AGED_S4U_113K_VAT,
    resin: DEFAULT_RESIN_PARAMS,
    layers,
    contacts,
    isLcdOrigin: true,
    gridStepMm: 3.5,
  });
  results[c.id] = { outcome: c.outcome, sim };
  const s = sim.summary;
  console.log(
    `[${c.outcome}] ${c.id.padEnd(28)} | verdict=${sim.verdict.padEnd(4)} | risk=${String(sim.riskScore).padStart(6)} | minM=${String(sim.minMargin).padStart(5)}x | mode=${sim.dominantFailureMode.padEnd(15)} @z=${sim.worstLayerZMm}mm | theta50/phiC=${s.maxThetaHalfOverPhiC.toFixed(3)} | rimM=${s.worstRimMargin.toFixed(2)}x | tipM=${s.worstTipMargin.toFixed(2)}x | neckM=${s.worstNeckMargin.toFixed(2)}x | defl=${s.maxTipDeflectionMm.toFixed(3)}mm | ${sim.runtimeMs}ms`
  );
}

console.log("\n=== 3. Separation Rule Verification ===");
const failCentered = results.d45v3_centered_fail.sim;
const failAuto     = results.autosupport_right_fail.sim;
const passRot      = results.d45_rotated_offcenter_pass.sim;
const passV4       = results.d45v4_double_plate_pass.sim;

console.log(`  Matched pair (D45 centered FAIL vs rotated PASS): risk ${failCentered.riskScore} vs ${passRot.riskScore} (minMargin ${failCentered.minMargin}x vs ${passRot.minMargin}x)`);
console.log(`  Autosupport FAIL vs D45 v4 PASS:                  risk ${failAuto.riskScore} vs ${passV4.riskScore} (minMargin ${failAuto.minMargin}x vs ${passV4.minMargin}x)`);

assert(failCentered.riskScore > passRot.riskScore, "d45v3_centered_fail must have higher risk than d45_rotated_offcenter_pass");
assert(failCentered.riskScore > passV4.riskScore, "d45v3_centered_fail must have higher risk than d45v4_double_plate_pass");
assert(failAuto.riskScore > passRot.riskScore, "autosupport_right_fail must have higher risk than d45_rotated_offcenter_pass");
assert(failAuto.riskScore > passV4.riskScore, "autosupport_right_fail must have higher risk than d45v4_double_plate_pass");
assert(failAuto.verdict === "STOP", "autosupport_right_fail must be flagged STOP");
assert(passV4.verdict !== "STOP", "d45v4_double_plate_pass must NOT be flagged STOP");


// Also check sensitivity to vat tension: Aged 113k-cycle film vs nominal healthy film on D45 centered
const d45CenteredData = buildLayersAndContacts(d45v3Part, d45v3Sup, [], zHeights, "d45v3");
const simNominalFilm = runPeelSim({
  vat: DEFAULT_S4U_VAT,
  resin: DEFAULT_RESIN_PARAMS,
  layers: d45CenteredData.layers,
  contacts: d45CenteredData.contacts,
  isLcdOrigin: true,
  gridStepMm: 3.5,
});
console.log(`  Tension sensitivity (D45 centered): aged 113k film (T_short=0.4215, alpha=1.17) theta50/phiC=${failCentered.summary.maxThetaHalfOverPhiC.toFixed(3)}, rimM=${failCentered.summary.worstRimMargin.toFixed(2)}x vs nominal (T_short=0.52, alpha=0.75) theta50/phiC=${simNominalFilm.summary.maxThetaHalfOverPhiC.toFixed(3)}, rimM=${simNominalFilm.summary.worstRimMargin.toFixed(2)}x`);
assert(failCentered.verdict === "STOP", "d45v3_centered_fail must be flagged STOP on aged 113k film");
assert(failCentered.dominantFailureMode === "rim_peel_snap", "d45v3_centered_fail dominant mode should be rim_peel_snap");
assert(passRot.verdict !== "STOP", "d45_rotated_offcenter_pass must NOT be flagged STOP");

console.log("\nALL PHASE 2 VERIFICATION CHECKS PASSED!");
