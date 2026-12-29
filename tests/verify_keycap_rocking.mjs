// verify_keycap_rocking.mjs - Portable regression checks for physically grounded hinge_rocking
// capability ratio and reference corner-wrapped blade contacts.
import assert from "node:assert/strict";
import { evaluateLayerMechanics, computeContactStiffness, normalizeResinParams } from "../engine/support_mechanics.js";
import { bladePeelContacts } from "../engine/notched_blade.js";

const resin = normalizeResinParams({});
function evalCase(contacts, Fz, partCx, partCy, z = 16) {
  const stiffs = contacts.map((c) => computeContactStiffness(c, resin));
  const membrane = {
    peakPartForceN: Fz, suctionForceN: 0, peakLateralForceN: Fz * 0.12,
    centroidLongMm: partCx, centroidShortMm: partCy,
    peakMomentLongNmm: 0, peakMomentShortNmm: 0,
    thetaHalfOverPhiC: 0.05, snapDropFraction: 0.2, partShare: 1.0,
  };
  const layer = { zMm: z, partAreaMm2: 35, partPerimeterMm: 30, minWallMm: 2.0, partCentroidLongMm: partCx, partCentroidShortMm: partCy };
  return evaluateLayerMechanics(layer, membrane, null, contacts, stiffs, resin);
}

// 1. Tall cantilevered case on 3 thin corner tips must FAIL hinge_rocking (< 1.0x)
const cornerTips = [
  { longMm: 0, shortMm: 0, zMm: 5, kind: "tip", tipDiameterMm: 0.35, neckDiameterMm: 0.45, trunkDiameterMm: 1.2, heightMm: 30, lateralOffsetMm: 2, trunkCount: 1, braceSpacingMm: 0 },
  { longMm: 2, shortMm: 0, zMm: 5, kind: "tip", tipDiameterMm: 0.35, neckDiameterMm: 0.45, trunkDiameterMm: 1.2, heightMm: 30, lateralOffsetMm: 2, trunkCount: 1, braceSpacingMm: 0 },
  { longMm: 0, shortMm: 2, zMm: 5, kind: "tip", tipDiameterMm: 0.35, neckDiameterMm: 0.45, trunkDiameterMm: 1.2, heightMm: 30, lateralOffsetMm: 2, trunkCount: 1, braceSpacingMm: 0 },
];
const rThin = evalCase(cornerTips, 8.0, 35, 20, 45);
assert.ok(rThin.rockingMargin < 1.0, "Tall cantilevered case on 3 thin tips must fail rocking: got " + rThin.rockingMargin);
console.log("PASS adversarial_cantilevered_thin_tips - rocking=" + rThin.rockingMargin.toFixed(3) + "x");

// 2. Weak 1D collinear blade must FAIL hinge_rocking (< 1.0x)
const weakBlade = bladePeelContacts([{
  x0: -5, y0: 7, z0: 5, x1: 5, y1: 7, z1: 9, lengthMm: 10,
  contactWidthMm: 0.12, neckWidthMm: 0.12, thicknessMm: 0.35,
  isNotched: true, continuousContact: false, dutyCycle: 0.5, effectiveNeckAreaMm2: 0.6,
  feedMode: "tree", cornerWrapped: false,
}], { braceSpacingZMm: 11 });
const r1D = evalCase(weakBlade, 1.3, 0, -0.5, 16);
assert.ok(r1D.rockingMargin < 1.0, "Weak 1D collinear blade must fail rocking: got " + r1D.rockingMargin);
console.log("PASS adversarial_weak_1d_blade - rocking=" + r1D.rockingMargin.toFixed(3) + "x");

// 3. Portable fixture for reference corner-wrapped keycap blade (25.8 mm gross, 21.0 mm net,
//    WC=0.20 mm, WALL=1.0 mm, 6 gussets; 0 pins; no private mesh data).
//    Verifies identical arc-length bladePeelContacts sampling (1 strength + 5 rocking = 6 contacts),
//    PASS under keycap load (1.3 N, dEcc~7.5 mm), and FAIL under heavy cantilever load (8 N).
const refSpine = [
  { s: 0.0,   x: -9.2, y:  3.8, zEdge: 11.4, zTop: 11.4, zBot: 0.6, nx: 0, ny: 1 },
  { s: 4.3,   x: -6.2, y:  6.1, zEdge:  9.1, zTop:  9.1, zBot: 0.6, nx: 0, ny: 1 },
  { s: 8.6,   x: -3.2, y:  8.4, zEdge:  6.8, zTop:  6.8, zBot: 0.6, nx: 0, ny: 1 },
  { s: 12.9,  x:  0.0, y:  9.9, zEdge:  4.9, zTop:  4.9, zBot: 0.6, nx: 0, ny: 1 },
  { s: 17.2,  x:  3.5, y:  8.1, zEdge:  7.1, zTop:  7.1, zBot: 0.6, nx: 0, ny: 1 },
  { s: 21.5,  x:  6.9, y:  6.0, zEdge:  9.3, zTop:  9.3, zBot: 0.6, nx: 0, ny: 1 },
  { s: 25.8,  x:  9.6, y:  3.6, zEdge: 11.2, zTop: 11.2, zBot: 0.6, nx: 0, ny: 1 },
];
const refBladeContacts = bladePeelContacts([{
  x0: refSpine[0].x, y0: refSpine[0].y, z0: refSpine[0].zEdge,
  x1: refSpine[refSpine.length - 1].x, y1: refSpine[refSpine.length - 1].y, z1: refSpine[refSpine.length - 1].zEdge,
  lengthMm: 25.8, contactWidthMm: 0.20, neckWidthMm: 0.20, thicknessMm: 1.0,
  isNotched: false, continuousContact: true, dutyCycle: 0.815, effectiveNeckAreaMm2: 4.202,
  feedMode: "raft", cornerWrapped: true, spineSamples: refSpine,
}], { braceSpacingZMm: 3.5 });
const nStr = refBladeContacts.filter((c) => !c.rockingOnly).length;
const nRock = refBladeContacts.filter((c) => c.rockingOnly).length;
assert.equal(nStr, 1, "Reference blade must emit 1 strength contact");
assert.ok(nRock >= 5, "Reference blade arc-length sampling must emit >=5 rocking contacts, got " + nRock);
const rRefPass = evalCase(refBladeContacts, 1.3, 0, -0.5, 16);
assert.ok(rRefPass.rockingMargin > 2.0, "Reference corner-wrapped blade under keycap load must pass rocking (>2.0x), got " + rRefPass.rockingMargin);
const rRefFail = evalCase(refBladeContacts, 8.0, 0, -11, 16);
assert.ok(rRefFail.rockingMargin < 1.0, "Reference blade under heavy 8N cantilever must fail rocking (<1.0x), got " + rRefFail.rockingMargin);
console.log("PASS portable_ref_blade_fixture - contacts=" + refBladeContacts.length + " (" + nStr + "+" + nRock + ") keycap=" + rRefPass.rockingMargin.toFixed(3) + "x heavy=" + rRefFail.rockingMargin.toFixed(3) + "x");

console.log("ALL KEYCAP ROCKING REGRESSION CHECKS PASSED!");
