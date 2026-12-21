// index.js — Phase 2 Layer Peel Physics Engine Entry Point
// Zero-dependency ES module (runs in Browser Web Worker & Headless Node; WASM-ready).
//
// Exports:
// - runPeelSim(input): full Stage 1 (anisotropic membrane peel) + Stage 2 (support & part mechanics)
// - Re-exports from peel_membrane.js, support_mechanics.js, and stl_slice.js

import {
  DEFAULT_S4U_VAT,
  AGED_S4U_113K_VAT,
  ROLE_TARGET_PART,
  ROLE_TARGET_SUPPORT,
  ROLE_NEIGHBOR,
  normalizeVatConfig,
  createMembraneGrid,
  clearGridRoles,
  stampMaskOnGrid,
  stampPointsOnGrid,
  lcdToVatCoords,
  solveMembranePeel,
} from "./peel_membrane.js";

import {
  DEFAULT_RESIN_PARAMS,
  normalizeResinParams,
  computeContactStiffness,
  evaluateLayerMechanics,
} from "./support_mechanics.js";

import {
  parseBinarySTL,
  transformMeshXY,
  sliceMeshAtZ,
  extractMaskBlobs,
} from "./stl_slice.js";

export {
  DEFAULT_S4U_VAT,
  AGED_S4U_113K_VAT,
  ROLE_TARGET_PART,
  ROLE_TARGET_SUPPORT,
  ROLE_NEIGHBOR,
  normalizeVatConfig,
  createMembraneGrid,
  clearGridRoles,
  stampMaskOnGrid,
  stampPointsOnGrid,
  lcdToVatCoords,
  solveMembranePeel,
  DEFAULT_RESIN_PARAMS,
  normalizeResinParams,
  computeContactStiffness,
  evaluateLayerMechanics,
  parseBinarySTL,
  transformMeshXY,
  sliceMeshAtZ,
  extractMaskBlobs,
};

/**
 * Run the two-stage Layer Peel Physics Simulation across a sequence of layers.
 *
 * @param {object} input
 * @param {object} [input.vat]          Film Tension Tuner / presets.js vat config (L_long_mm, L_short_mm, T_short_N_per_mm, T_long_N_per_mm, alpha, vat_type)
 * @param {object} [input.resin]        Exposure-calibrated resin parameters (greenModulusMpa, tipTearStrengthMpa, adhesionToughnessNPerMm, ...)
 * @param {Array}  input.layers         Array of layer descriptors:
 *   {
 *     zMm: number,
 *     partSlice?: { mask, nLong, nShort, bounds, areaMm2, perimeterMm, minWallMm },
 *     supportSlice?: { mask, nLong, nShort, bounds },
 *     neighborSlices?: Array<{ mask, nLong, nShort, bounds }>,
 *     partPoints?: Array<[u, v]> | Float32Array,
 *     supportPoints?: Array<[u, v]> | Float32Array,
 *     neighborPoints?: Array<[u, v]> | Float32Array,
 *     partAreaMm2?: number,
 *     partPerimeterMm?: number,
 *     minWallMm?: number,
 *   }
 * @param {Array}  input.contacts       Array of support contacts:
 *   {
 *     longMm: number, shortMm: number, zMm: number,
 *     kind?: "tip" | "blade",
 *     tipDiameterMm?: number, neckDiameterMm?: number, trunkDiameterMm?: number,
 *     heightMm?: number, lateralOffsetMm?: number, trunkCount?: number,
 *     braceSpacingMm?: number, bladeLengthMm?: number, wallThicknessMm?: number
 *   }
 * @param {boolean} [input.isLcdOrigin=true]  Whether slice & contact coordinates are in LCD front-left origin (mm) or vat-centered (mm)
 * @param {number}  [input.gridStepMm=3.5]    Membrane grid spacing in mm (3.0-4.0 mm for interactive speed, 2.0 mm for fine inspection)
 * @param {boolean} [input.includeFields=false] Include last/worst layer membrane deflection & force grids for 3D heatmap
 */
export function runPeelSim(input) {
  const t0 = typeof performance !== "undefined" ? performance.now() : Date.now();

  const vat = normalizeVatConfig(input.vat);
  const resin = normalizeResinParams(input.resin);
  const isLcdOrigin = input.isLcdOrigin !== undefined ? Boolean(input.isLcdOrigin) : true;
  const gridStepMm = Number(input.gridStepMm ?? 3.5);
  const includeFields = Boolean(input.includeFields);

  const grid = createMembraneGrid(vat, gridStepMm);

  // Normalize contacts into vat-centered (longMm, shortMm) and precompute linear stiffness
  const rawContacts = input.contacts || [];
  const nContacts = rawContacts.length;
  const contacts = new Array(nContacts);
  const contactStiffnesses = new Array(nContacts);

  for (let i = 0; i < nContacts; i++) {
    const rc = rawContacts[i];
    let longMm = Number(rc.longMm ?? rc.u ?? 0);
    let shortMm = Number(rc.shortMm ?? rc.v ?? 0);
    if (isLcdOrigin) {
      const [u, v] = lcdToVatCoords(vat, longMm, shortMm);
      longMm = u;
      shortMm = v;
    }
    const norm = { ...rc, longMm, shortMm, zMm: Number(rc.zMm ?? rc.z ?? 0) };
    contacts[i] = norm;
    contactStiffnesses[i] = computeContactStiffness(norm, resin);
  }

  // Per-contact envelope typed arrays across all layers (ready for Phase 0 3D viewport heatmaps)
  const envStressMpa = new Float32Array(nContacts);
  const envDeflectionMm = new Float32Array(nContacts);
  const envPeakForceN = new Float32Array(nContacts);
  const envMargin = new Float32Array(nContacts);
  const envWorstZMm = new Float32Array(nContacts);
  envMargin.fill(99.0);

  const layers = input.layers || [];
  const timeline = new Array(layers.length);

  let worstRiskScore = 0.0;
  let worstMinMargin = 99.0;
  let worstLayerZMm = 0.0;
  let dominantFailureMode = "none";
  let worstLayerField = null;

  let peakTotalForceN = 0.0;
  let peakPartForceN = 0.0;
  let maxThetaHalfOverPhiC = 0.0;
  let maxSnapDropFraction = 0.0;
  let worstTipMarginGlobal = 99.0;
  let worstNeckMarginGlobal = 99.0;
  let maxTipDeflectionMmGlobal = 0.0;
  let worstRimMarginGlobal = 99.0;
  let worstRockingMarginGlobal = 99.0;
  let maxBladeLineForceGlobal = 0.0;

  for (let li = 0; li < layers.length; li++) {
    const layer = layers[li];
    clearGridRoles(grid);

    // Stamp neighbor footprints first (full-plate neighbor footprint stiffens the film!)
    if (layer.neighborSlices) {
      for (let ns = 0; ns < layer.neighborSlices.length; ns++) {
        const s = layer.neighborSlices[ns];
        if (s && !s.empty && s.nLong > 0) {
          stampMaskOnGrid(grid, s.mask, s.nLong, s.nShort, s.bounds, ROLE_NEIGHBOR, isLcdOrigin);
        }
      }
    }
    if (layer.neighborPoints && layer.neighborPoints.length > 0) {
      stampPointsOnGrid(grid, layer.neighborPoints, ROLE_NEIGHBOR, { isLcdOrigin, radiusMm: 1.5 });
    }

    // Stamp target supports
    if (layer.supportSlice && !layer.supportSlice.empty && layer.supportSlice.nLong > 0) {
      const s = layer.supportSlice;
      stampMaskOnGrid(grid, s.mask, s.nLong, s.nShort, s.bounds, ROLE_TARGET_SUPPORT, isLcdOrigin);
    }
    if (layer.supportPoints && layer.supportPoints.length > 0) {
      stampPointsOnGrid(grid, layer.supportPoints, ROLE_TARGET_SUPPORT, { isLcdOrigin, radiusMm: 1.0 });
    }

    // Stamp target part (highest role priority)
    if (layer.partSlice && !layer.partSlice.empty && layer.partSlice.nLong > 0) {
      const s = layer.partSlice;
      stampMaskOnGrid(grid, s.mask, s.nLong, s.nShort, s.bounds, ROLE_TARGET_PART, isLcdOrigin);
    }
    if (layer.partPoints && layer.partPoints.length > 0) {
      stampPointsOnGrid(grid, layer.partPoints, ROLE_TARGET_PART, { isLcdOrigin, radiusMm: 1.0 });
    }

    const partAreaMm2 = Number(layer.partAreaMm2 ?? layer.partSlice?.areaMm2 ?? 0);
    const partPerimeterMm = Number(layer.partPerimeterMm ?? layer.partSlice?.perimeterMm ?? 0);
    const minWallMm = Number(layer.minWallMm ?? layer.partSlice?.minWallMm ?? 1.8);

    // Stage 1: Anisotropic membrane peel solve
    const mem = solveMembranePeel(grid, {
      adhesionToughnessNPerMm: resin.adhesionToughnessNPerMm,
      partAreaMm2,
      partPerimeterMm,
    });

    // Stage 2: Support & part structural mechanics
    const mech = evaluateLayerMechanics(
      { zMm: layer.zMm, partAreaMm2, partPerimeterMm, minWallMm },
      mem,
      grid,
      contacts,
      contactStiffnesses,
      resin
    );

    // Update per-contact envelopes
    for (let a = 0; a < mech.activeIndices.length; a++) {
      const ci = mech.activeIndices[a];
      const f = mech.contactForceN[a];
      const st = mech.contactStressMpa[a];
      const df = mech.contactDeflectionMm[a];
      const mg = mech.contactMargin[a];
      if (f > envPeakForceN[ci]) envPeakForceN[ci] = f;
      if (st > envStressMpa[ci]) envStressMpa[ci] = st;
      if (df > envDeflectionMm[ci]) envDeflectionMm[ci] = df;
      if (mg < envMargin[ci]) {
        envMargin[ci] = mg;
        envWorstZMm[ci] = layer.zMm;
      }
    }

    // Track global peaks
    if (mem.peakTotalForceN > peakTotalForceN) peakTotalForceN = mem.peakTotalForceN;
    if (mem.peakPartForceN > peakPartForceN) peakPartForceN = mem.peakPartForceN;
    if (mem.thetaHalfOverPhiC > maxThetaHalfOverPhiC) maxThetaHalfOverPhiC = mem.thetaHalfOverPhiC;
    if (mem.snapDropFraction > maxSnapDropFraction) maxSnapDropFraction = mem.snapDropFraction;
    if (mech.worstTipMargin < worstTipMarginGlobal) worstTipMarginGlobal = mech.worstTipMargin;
    if (mech.worstNeckMargin < worstNeckMarginGlobal) worstNeckMarginGlobal = mech.worstNeckMargin;
    if (mech.maxTipDeflectionMm > maxTipDeflectionMmGlobal) maxTipDeflectionMmGlobal = mech.maxTipDeflectionMm;
    if (mech.rimMargin < worstRimMarginGlobal) worstRimMarginGlobal = mech.rimMargin;
    if (mech.rockingMargin < worstRockingMarginGlobal) worstRockingMarginGlobal = mech.rockingMargin;
    if (mech.maxBladeLineForceNPerMm > maxBladeLineForceGlobal) maxBladeLineForceGlobal = mech.maxBladeLineForceNPerMm;

    if (mech.riskScore > worstRiskScore) {
      worstRiskScore = mech.riskScore;
      worstMinMargin = mech.minMargin;
      worstLayerZMm = layer.zMm;
      dominantFailureMode = mech.dominantMode;
      if (includeFields) {
        worstLayerField = {
          zMm: layer.zMm,
          nLong: grid.nLong,
          nShort: grid.nShort,
          coordLong: new Float32Array(grid.coordLong),
          coordShort: new Float32Array(grid.coordShort),
          nodalPeakForce: new Float32Array(grid.nodalPeakForce),
          nodalDeflectionAtPeak: new Float32Array(grid.nodalDeflectionAtPeak),
          nodalReleaseDrive: new Float32Array(grid.nodalReleaseDrive),
        };
      }
    }

    timeline[li] = {
      zMm: layer.zMm,
      partAreaMm2,
      riskScore: Number(mech.riskScore.toFixed(2)),
      minMargin: Number(mech.minMargin.toFixed(3)),
      dominantMode: mech.dominantMode,
      peakTotalForceN: Number(mem.peakTotalForceN.toFixed(3)),
      peakPartForceN: Number(mem.peakPartForceN.toFixed(3)),
      partShare: Number(mem.partShareAtPeak.toFixed(3)),
      thetaHalfOverPhiC: Number(mem.thetaHalfOverPhiC.toFixed(4)),
      snapDropFraction: Number(mem.snapDropFraction.toFixed(3)),
      suctionPressureMpa: Number(mem.suctionPressureMpa.toFixed(4)),
      worstTipMargin: Number(mech.worstTipMargin.toFixed(3)),
      worstNeckMargin: Number(mech.worstNeckMargin.toFixed(3)),
      maxTipDeflectionMm: Number(mech.maxTipDeflectionMm.toFixed(4)),
      rimMargin: Number(mech.rimMargin.toFixed(3)),
      rockingMargin: Number(mech.rockingMargin.toFixed(3)),
      maxBladeLineForceNPerMm: Number(mech.maxBladeLineForceNPerMm.toFixed(3)),
    };
  }

  // Overall verdict per the resin peel-margin rule:
  // < 1.0x => STOP, 1.0-3.0x => WARN, >= 3.0x => PASS
  let verdict = "PASS";
  if (worstMinMargin < resin.peelMarginStop) verdict = "STOP";
  else if (worstMinMargin < resin.peelMarginWarn) verdict = "WARN";

  const t1 = typeof performance !== "undefined" ? performance.now() : Date.now();

  return {
    verdict,
    riskScore: Number(worstRiskScore.toFixed(2)),
    minMargin: Number(worstMinMargin.toFixed(3)),
    dominantFailureMode,
    worstLayerZMm,
    runtimeMs: Number((t1 - t0).toFixed(2)),
    vat,
    resin,
    summary: {
      layersEvaluated: layers.length,
      contactsCount: nContacts,
      peakTotalForceN: Number(peakTotalForceN.toFixed(3)),
      peakPartForceN: Number(peakPartForceN.toFixed(3)),
      maxThetaHalfOverPhiC: Number(maxThetaHalfOverPhiC.toFixed(4)),
      maxSnapDropFraction: Number(maxSnapDropFraction.toFixed(3)),
      worstTipMargin: Number(worstTipMarginGlobal.toFixed(3)),
      worstNeckMargin: Number(worstNeckMarginGlobal.toFixed(3)),
      maxTipDeflectionMm: Number(maxTipDeflectionMmGlobal.toFixed(4)),
      worstRimMargin: Number(worstRimMarginGlobal.toFixed(3)),
      worstRockingMargin: Number(worstRockingMarginGlobal.toFixed(3)),
      maxBladeLineForceNPerMm: Number(maxBladeLineForceGlobal.toFixed(3)),
    },
    timeline,
    contacts: {
      count: nContacts,
      stressMpa: envStressMpa,
      deflectionMm: envDeflectionMm,
      peakForceN: envPeakForceN,
      margin: envMargin,
      worstZMm: envWorstZMm,
    },
    worstLayerField,
  };
}
