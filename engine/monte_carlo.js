// monte_carlo.js - Phase 5 Parallel Monte Carlo Print Confidence Engine.
// Deterministic seeded PRNG, real Phase 2 anisotropic membrane + support mechanics per trial,
// Wilson 95% confidence interval, failure modes grouped by Z-height band, and sensitivity drivers.
// Zero-dependency ES module: runs in Browser Web Workers, main thread, and Node.

import {
  normalizeVatConfig,
  createMembraneGrid,
  clearGridRoles,
  stampMaskOnGrid,
  stampPointsOnGrid,
  lcdToVatCoords,
  solveMembranePeel,
} from "./peel_membrane.js";

import {
  normalizeResinParams,
  computeContactStiffness,
  evaluateLayerMechanics,
} from "./support_mechanics.js";

import {
  mergeCalibration,
  toPeelSimParams,
} from "./calibration_profile.js";

import {
  summarizeTransitionFracture,
  effectiveTransitionKt,
  weibullStrengthFactor,
  DEFAULT_WEIBULL_MODULUS,
  REFERENCE_TRANSITION_KT,
} from "./support_mechanics.js";

import { runPeelJob, zBandLabel, sampleHeights } from "../peel_worker.js";

import {
  sliceMeshAtZ,
  extractMaskBlobs,
} from "./stl_slice.js";

const now = () => (typeof performance !== "undefined" ? performance.now() : Date.now());

// ---------------------------------------------------------------- presets
export const MC_PRESETS = Object.freeze({
  tight: Object.freeze({
    id: "tight",
    label: "Tight",
    adhesionSigmaFrac: 0.06,
    tensionSigmaFrac: 0.035,
    alphaSigmaFrac: 0.03,
    levelingSigmaMm: 0.03,
    resinSigmaFrac: 0.055,
    defectProb: 0.02,
  }),
  typical: Object.freeze({
    id: "typical",
    label: "Typical",
    adhesionSigmaFrac: 0.12,
    tensionSigmaFrac: 0.07,
    alphaSigmaFrac: 0.06,
    levelingSigmaMm: 0.06,
    resinSigmaFrac: 0.11,
    defectProb: 0.06,
  }),
  aged_film: Object.freeze({
    id: "aged_film",
    label: "Aged film",
    adhesionSigmaFrac: 0.18,
    tensionSigmaFrac: 0.12,
    alphaSigmaFrac: 0.11,
    levelingSigmaMm: 0.09,
    resinSigmaFrac: 0.14,
    defectProb: 0.10,
  }),
});

export const FAILURE_MODE_LABELS = Object.freeze({
  rim_peel_snap: "Rim peel snap",
  tip_tear: "Tip tear",
  neck_bending: "Neck buckle",
  neck_buckle: "Neck buckle",
  tip_deflection: "Tip deflection",
  hinge_rocking: "Hinge rock",
  hinge_rock: "Hinge rock",
  blade_line_force: "Blade line force",
  base_adhesion: "Base adhesion",
  unsupported_island: "Unsupported island",
  none: "None",
});

export function failureModeLabel(mode) {
  if (FAILURE_MODE_LABELS[mode]) return FAILURE_MODE_LABELS[mode];
  const s = String(mode || "none").replace(/_/g, " ");
  return s.charAt(0).toUpperCase() + s.slice(1);
}

// ---------------------------------------------------------------- deterministic PRNG
export function createRng(seed = 20261221) {
  let a = (Number(seed) >>> 0) || 1;
  return function next() {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export function nextGaussian(rng) {
  let u1 = rng();
  let u2 = rng();
  if (u1 < 1e-12) u1 = 1e-12;
  return Math.sqrt(-2.0 * Math.log(u1)) * Math.cos(2.0 * Math.PI * u2);
}

export function wilsonInterval(successes, total, z = 1.959963984540054) {
  if (total <= 0) return { low: 0, high: 0 };
  const p = Math.max(0, Math.min(1, successes / total));
  const z2 = z * z;
  const denom = 1 + z2 / total;
  const center = (p + z2 / (2 * total)) / denom;
  const half = (z * Math.sqrt((p * (1 - p) + z2 / (4 * total)) / total)) / denom;
  return {
    low: Math.max(0, center - half),
    high: Math.min(1, center + half),
  };
}

// ---------------------------------------------------------------- mesh slicing helper
function meshFromPositions(pos) {
  const verts = pos instanceof Float32Array ? pos : Float32Array.from(pos);
  const triCount = Math.floor(verts.length / 9);
  const triZMin = new Float32Array(triCount);
  const triZMax = new Float32Array(triCount);
  let minU = Infinity, maxU = -Infinity, minV = Infinity, maxV = -Infinity, minZ = Infinity, maxZ = -Infinity;
  for (let t = 0; t < triCount; t++) {
    const b = t * 9;
    let lo = Infinity, hi = -Infinity;
    for (let k = 0; k < 3; k++) {
      const u = verts[b + k * 3], v = verts[b + k * 3 + 1], z = verts[b + k * 3 + 2];
      if (u < minU) minU = u; if (u > maxU) maxU = u;
      if (v < minV) minV = v; if (v > maxV) maxV = v;
      if (z < lo) lo = z; if (z > hi) hi = z;
    }
    triZMin[t] = lo; triZMax[t] = hi;
    if (lo < minZ) minZ = lo; if (hi > maxZ) maxZ = hi;
  }
  return {
    triCount,
    verts,
    triZMin,
    triZMax,
    bounds: { longMin: minU, longMax: maxU, shortMin: minV, shortMax: maxV, zMin: minZ, zMax: maxZ },
  };
}

function selectRepresentativeLayers(layers, maxLayers = 10) {
  if (!layers || layers.length <= maxLayers) return layers || [];
  const chosen = new Set();
  chosen.add(0);
  chosen.add(layers.length - 1);
  // Always include top-area layers
  const byArea = layers
    .map((l, idx) => ({ idx, area: Number(l.partAreaMm2 ?? l.partSlice?.areaMm2 ?? 0) }))
    .sort((a, b) => b.area - a.area);
  for (let i = 0; i < Math.min(3, byArea.length); i++) chosen.add(byArea[i].idx);
  // Evenly space the rest
  const step = (layers.length - 1) / Math.max(1, maxLayers - 1);
  for (let k = 0; k < maxLayers; k++) {
    const idx = Math.round(k * step);
    if (idx >= 0 && idx < layers.length) chosen.add(idx);
    if (chosen.size >= maxLayers) break;
  }
  return Array.from(chosen).sort((a, b) => a - b).map((i) => layers[i]);
}

function synthesizeBaselineContacts(layers, architecture = "trees") {
  const contacts = [];
  const trunkCount = architecture === "single_stem" ? 1 : 2;
  const braceSpacingMm = architecture === "single_stem" ? 999 : 14.0;
  for (let li = 0; li < layers.length; li++) {
    const l = layers[li];
    const ps = l.partSlice;
    if (!ps || ps.empty) continue;
    if (li > 0 && li % 2 !== 0 && li !== layers.length - 1) continue;
    const b = ps.bounds;
    const uSpan = Math.max(1, b.longMax - b.longMin);
    const vSpan = Math.max(1, b.shortMax - b.shortMin);
    const nU = Math.max(2, Math.min(5, Math.round(uSpan / 22)));
    const nV = Math.max(2, Math.min(4, Math.round(vSpan / 22)));
    for (let iu = 0; iu < nU; iu++) {
      for (let iv = 0; iv < nV; iv++) {
        const u = b.longMin + ((iu + 0.5) / nU) * uSpan;
        const v = b.shortMin + ((iv + 0.5) / nV) * vSpan;
        contacts.push({
          longMm: u,
          shortMm: v,
          zMm: Math.max(0.5, l.zMm - 0.5),
          kind: "tip",
          tipDiameterMm: 0.55,
          neckDiameterMm: 1.0,
          trunkDiameterMm: 2.0,
          heightMm: Math.max(3.0, l.zMm),
          lateralOffsetMm: 1.5,
          trunkCount,
          braceSpacingMm,
        });
      }
    }
  }
  return contacts;
}

/**
 * Prepare a serializable model for Monte Carlo trials (slices once, reuses across all workers).
 */
export function prepareMonteCarloModel(input = {}) {
  const cal = mergeCalibration(undefined, input.calibration || {});
  const simParams = toPeelSimParams(cal);
  const baseVat = normalizeVatConfig(input.vat ? { ...simParams.vat, ...input.vat } : simParams.vat);
  const baseResin = normalizeResinParams(input.resin ? { ...simParams.resin, ...input.resin } : simParams.resin);
  const isLcdOrigin = input.isLcdOrigin !== undefined ? Boolean(input.isLcdOrigin) : true;
  // "peel" layer sampling evaluates the same full-height layer set as the peel timeline.
  const peelLayers = input.layerSampling === "peel";
  const maxLayers = peelLayers
    ? Math.max(4, Math.min(64, Number(input.maxLayers ?? 64)))
    : Math.max(4, Math.min(18, Number(input.maxLayers ?? 10)));

  let layers = input.layers || null;
  let contacts = input.contacts || null;
  // Optional support plan: use its peel contacts (which carry directional arm-section
  // properties when elliptical arms are active) unless contacts were given explicitly.
  const planContacts = input.plan && Array.isArray(input.plan.peelContacts) ? input.plan.peelContacts : null;
  if (!contacts && planContacts && planContacts.length) contacts = planContacts;

  if (!layers && input.partPositions && input.partPositions.length >= 9) {
    const partMesh = meshFromPositions(input.partPositions);
    const supMesh = input.supportPositions && input.supportPositions.length >= 9
      ? meshFromPositions(input.supportPositions)
      : null;
    const nbrMeshes = (input.neighborPositions || [])
      .filter((p) => p && p.length >= 9)
      .map((p) => meshFromPositions(p));

    const zBot = partMesh.bounds.zMin;
    const zTop = partMesh.bounds.zMax;
    const span = Math.max(1.0, zTop - zBot);
    const nSlice = Math.max(6, Math.min(maxLayers, Math.round(span / 6.0) + 2));
    const pixelMm = Number(input.pixelMm ?? 1.0);
    let zHeights = [];
    if (peelLayers) zHeights = sampleHeights(partMesh, input.peelOptions || {});
    if (!zHeights.length) {
      for (let i = 0; i < nSlice; i++) {
        const frac = nSlice === 1 ? 0.5 : i / (nSlice - 1);
        const z = zBot + (0.06 + 0.88 * frac) * span;
        zHeights.push(Number(z.toFixed(3)));
      }
    }

    layers = [];
    const extractedContacts = [];
    // Extract lower-base support contacts below zHeights[0] so the lowest evaluated layer sees its base footprint
    if (!contacts && supMesh && zHeights.length > 0) {
      const zBaseProbe = Number(Math.max(zBot + 1.5, zHeights[0] - 3.5).toFixed(3));
      if (zBaseProbe < zHeights[0] - 0.5) {
        const ps0 = sliceMeshAtZ(partMesh, zBaseProbe, pixelMm);
        const ss0 = sliceMeshAtZ(supMesh, zBaseProbe, pixelMm);
        if (!ps0.empty && !ss0.empty) {
          const blobs0 = extractMaskBlobs(ss0, pixelMm);
          for (const bl of blobs0) {
            const pi = Math.round((bl.longMm - ps0.bounds.longMin) / pixelMm);
            const pj = Math.round((bl.shortMm - ps0.bounds.shortMin) / pixelMm);
            let nearPart = false;
            for (let dj = -4; dj <= 4 && !nearPart; dj++) {
              const jj = pj + dj;
              if (jj < 0 || jj >= ps0.nShort) continue;
              for (let di = -4; di <= 4; di++) {
                const ii = pi + di;
                if (ii < 0 || ii >= ps0.nLong) continue;
                if (ps0.mask[jj * ps0.nLong + ii]) { nearPart = true; break; }
              }
            }
            if (!nearPart) continue;
            const isBlade = bl.aspect >= 3.2 && bl.areaMm2 >= 4.0;
            extractedContacts.push({
              longMm: bl.longMm, shortMm: bl.shortMm, zMm: zBaseProbe,
              kind: isBlade ? "blade" : "tip",
              tipDiameterMm: 0.55, neckDiameterMm: 1.0, trunkDiameterMm: 2.0,
              heightMm: Math.max(3.0, zBaseProbe), lateralOffsetMm: 1.6,
              trunkCount: input.architecture === "single_stem" ? 1 : 2,
              braceSpacingMm: input.architecture === "single_stem" ? 999 : 14.0,
              bladeLengthMm: isBlade ? Math.max(3.0, bl.majorMm) : undefined,
              wallThicknessMm: isBlade ? Math.max(0.8, bl.minorMm) : undefined,
            });
          }
        }
      }
    }
    for (let zi = 0; zi < zHeights.length; zi++) {
      const z = zHeights[zi];
      const ps = sliceMeshAtZ(partMesh, z, pixelMm);
      if (ps.empty) continue;
      const ss = supMesh ? sliceMeshAtZ(supMesh, z, pixelMm) : { empty: true, nLong: 0, nShort: 0 };
      const ns = nbrMeshes.map((nm) => sliceMeshAtZ(nm, z, pixelMm));
      layers.push({
        zMm: z,
        partSlice: ps,
        supportSlice: ss,
        neighborSlices: ns,
        partAreaMm2: ps.areaMm2,
        partPerimeterMm: ps.perimeterMm,
        minWallMm: ps.minWallMm,
      });

      if (!contacts && !ss.empty) {
        const blobs = extractMaskBlobs(ss, pixelMm);
        for (const bl of blobs) {
          const pi = Math.round((bl.longMm - ps.bounds.longMin) / pixelMm);
          const pj = Math.round((bl.shortMm - ps.bounds.shortMin) / pixelMm);
          let nearPart = false;
          for (let dj = -4; dj <= 4 && !nearPart; dj++) {
            const jj = pj + dj;
            if (jj < 0 || jj >= ps.nShort) continue;
            for (let di = -4; di <= 4; di++) {
              const ii = pi + di;
              if (ii < 0 || ii >= ps.nLong) continue;
              if (ps.mask[jj * ps.nLong + ii]) { nearPart = true; break; }
            }
          }
          if (!nearPart) continue;
          const isBlade = bl.aspect >= 3.2 && bl.areaMm2 >= 4.0;
          extractedContacts.push({
            longMm: bl.longMm,
            shortMm: bl.shortMm,
            zMm: z,
            kind: isBlade ? "blade" : "tip",
            tipDiameterMm: 0.55,
            neckDiameterMm: 1.0,
            trunkDiameterMm: 2.0,
            heightMm: Math.max(3.0, z),
            lateralOffsetMm: 1.6,
            trunkCount: input.architecture === "single_stem" ? 1 : 2,
            braceSpacingMm: input.architecture === "single_stem" ? 999 : 14.0,
            bladeLengthMm: isBlade ? Math.max(3.0, bl.majorMm) : undefined,
            wallThicknessMm: isBlade ? Math.max(0.8, bl.minorMm) : undefined,
          });
        }
      }
    }
    if (!contacts) {
      contacts = extractedContacts.length
        ? extractedContacts
        : synthesizeBaselineContacts(layers, input.architecture || "trees");
    }
  }

  const contactSource = contacts && contacts.length ? ((input.contacts && input.contacts.length) || (planContacts && planContacts.length) ? "plan" : "mesh") : "none";
  const planContactsLcd = contacts && contacts.length && ((input.contacts && input.contacts.length) || (planContacts && planContacts.length)) ? contacts.map((c) => ({ ...c })) : null;
  const sampledLayers = selectRepresentativeLayers(layers || [], maxLayers);
  const normContacts = (contacts || []).map((rc) => {
    let longMm = Number(rc.longMm ?? rc.u ?? 0);
    let shortMm = Number(rc.shortMm ?? rc.v ?? 0);
    if (isLcdOrigin) {
      const [u, v] = lcdToVatCoords(baseVat, longMm, shortMm);
      longMm = u;
      shortMm = v;
    }
    return {
      ...rc,
      longMm,
      shortMm,
      zMm: Number(rc.zMm ?? rc.z ?? 0),
      trunkCount: Number(rc.trunkCount ?? 2),
      braceSpacingMm: Number(rc.braceSpacingMm ?? 14.0),
    };
  });

  return {
    layers: sampledLayers,
    contacts: normContacts,
    baseVat,
    baseResin,
    isLcdOrigin,
    calibration: cal,
    contactSource,
    weibullModulus: Math.max(1, Number(input.weibullModulus ?? baseResin.weibullModulus ?? DEFAULT_WEIBULL_MODULUS)),
    unifiedNominal: computeUnifiedNominal(input, planContactsLcd || contacts, contactSource, baseVat, baseResin),
  };
}

/**
 * Nominal (unscattered) evaluation on the exact Peel-tab layer sampling and the same contact
 * list, so Monte Carlo reports the same nominal min margin and worst Z-band as the Peel tab.
 */
function computeUnifiedNominal(input, contacts, contactSource, baseVat, baseResin) {
  if (input.unifiedNominal === false) return null;
  if (!input.partPositions || input.partPositions.length < 9) return null;
  try {
    const peel = runPeelJob({
      part: input.partPositions,
      supports: input.supportPositions || null,
      neighbors: input.neighborPositions || [],
      contacts: contactSource === "plan" ? contacts : undefined,
      vat: baseVat,
      resin: baseResin,
      options: { includeFields: false, ...(input.peelOptions || {}) },
    });
    const tf = peel.transitionFracture || null;
    return {
      minMargin: peel.minMargin,
      worstLayerZMm: peel.worstLayerZMm,
      worstZBand: zBandLabel(peel.worstLayerZMm),
      verdict: peel.verdict,
      dominantFailureMode: peel.dominantFailureMode,
      contactSource,
      contactCount: peel.input ? peel.input.contactsExtracted : (contacts || []).length,
      directionalContactCount: peel.directionalContactCount || 0,
      effectiveKt: tf ? tf.effectiveKt : null,
      weibullTransitionRisk: tf ? tf.weibullTransitionRisk : null,
      layerMargins: (peel.timeline || []).map((l) => ({ zMm: l.zMm, minMargin: l.minMargin })),
    };
  } catch (e) {
    return null;
  }
}

/** Brittle-resin Weibull transition-fracture statistics across trials (separate seeded stream). */
export function computeWeibullTransitionStats(model, trials, seed = 20261221, preset = "typical") {
  const contacts = model.contacts || [];
  const m = Math.max(1, Number(model.weibullModulus ?? DEFAULT_WEIBULL_MODULUS));
  const ktRef = REFERENCE_TRANSITION_KT;
  const tips = [];
  for (let i = 0; i < contacts.length; i++) {
    if (contacts[i] && contacts[i].kind !== "blade") tips.push({ i, kt: effectiveTransitionKt(contacts[i]) });
  }
  const base = summarizeTransitionFracture(contacts, null, { weibullModulus: m, fallbackMargin: 99 });
  if (!tips.length || !trials.length) {
    return { ...base, weibullTransitionRisk: 0, trialTransitionFailureRate: 0, meanStrengthFactor: 1 };
  }
  const rng = createRng(((Number(seed) >>> 0) ^ 0x5bd1e995) >>> 0);
  let failures = 0, sumPf = 0, sumS = 0, sumMeanPf = 0;
  for (const t of trials) {
    const sf = weibullStrengthFactor(rng(), m);
    sumS += sf;
    const cm = Array.isArray(t.contactMargin) ? t.contactMargin : null;
    let trialPf = 0;
    let tipPfSum = 0;
    for (const tip of tips) {
      let mg = cm && tip.i < cm.length && cm[tip.i] != null ? Number(cm[tip.i]) : Number(t.margin);
      if (!Number.isFinite(mg) || mg <= 0) mg = Number(t.margin) || 0.02;
      mg = Math.min(mg, 99);
      const u = (tip.kt / ktRef) / (Math.max(mg, 0.02) * sf);
      const pf = 1 - Math.exp(-Math.pow(u, m));
      if (pf > trialPf) trialPf = pf;
      tipPfSum += pf;
    }
    sumPf += trialPf;
    sumMeanPf += tipPfSum / tips.length;
    if (trialPf >= 0.5) failures++;
  }
  const n = trials.length;
  return {
    weibullModulus: m,
    referenceKt: ktRef,
    effectiveKt: base.effectiveKt,
    maxKt: base.maxKt,
    weibullTransitionRisk: Number((sumPf / n).toFixed(5)),
    meanTransitionRisk: Number((sumMeanPf / n).toFixed(5)),
    trialTransitionFailureRate: Number((failures / n).toFixed(4)),
    meanStrengthFactor: Number((sumS / n).toFixed(4)),
    contactsEvaluated: tips.length,
    preset,
  };
}

// ---------------------------------------------------------------- single trial runner
function runSingleTrial(model, presetCfg, rng, opts) {
  const { layers, contacts, baseVat, baseResin, isLcdOrigin } = model;
  const gridStepMm = opts.gridStepMm;
  const passMargin = opts.passMargin;

  // Draw 5 independent standard normal / Bernoulli physical perturbations
  const zAdh = nextGaussian(rng);
  const zTshort = nextGaussian(rng);
  const zAlpha = nextGaussian(rng);
  const zResin = nextGaussian(rng);
  const zLevel = nextGaussian(rng);

  const adhScale = Math.exp(Math.max(-2.6, Math.min(2.6, zAdh * presetCfg.adhesionSigmaFrac)));
  const tShortScale = Math.exp(Math.max(-2.6, Math.min(2.6, zTshort * presetCfg.tensionSigmaFrac)));
  const alphaScale = Math.exp(Math.max(-2.6, Math.min(2.6, zAlpha * presetCfg.alphaSigmaFrac)));
  const resinScale = Math.exp(Math.max(-2.6, Math.min(2.6, zResin * presetCfg.resinSigmaFrac)));
  const levelingErrorMm = zLevel * presetCfg.levelingSigmaMm;

  const trialVat = normalizeVatConfig({
    ...baseVat,
    T_short_N_per_mm: Math.max(0.08, baseVat.T_short_N_per_mm * tShortScale),
    alpha: Math.max(0.25, Math.min(2.8, baseVat.alpha * alphaScale)),
  });

  const trialResin = normalizeResinParams({
    ...baseResin,
    greenModulusMpa: Math.max(50, baseResin.greenModulusMpa * resinScale),
    tipTearStrengthMpa: Math.max(2.0, baseResin.tipTearStrengthMpa * resinScale),
    partRimStrengthMpa: Math.max(2.0, baseResin.partRimStrengthMpa * resinScale),
    adhesionToughnessNPerMm: Math.max(0.004, baseResin.adhesionToughnessNPerMm * adhScale),
    baseAdhesionForceScale: (baseResin.baseAdhesionForceScale ?? 1.0) * adhScale,
  });

  // Single-tip / single-trunk defect injection (exercises N-1 redundancy vs single-stem)
  let defectTriggered = 0;
  let trialContacts = contacts;
  if (contacts.length > 0 && rng() < presetCfg.defectProb) {
    defectTriggered = 1;
    const hitIdx = Math.floor(rng() * contacts.length);
    const hit = contacts[hitIdx];
    const isRedundant = Number(hit.trunkCount ?? 2) >= 2;
    if (isRedundant) {
      // N-1 redundant tree: losing one trunk drops redundancy on that tip but preserves the cluster
      trialContacts = contacts.map((c, idx) => {
        if (idx !== hitIdx) return c;
        return {
          ...c,
          trunkCount: Math.max(1, Number(c.trunkCount ?? 2) - 1),
          neckDiameterMm: Number(c.neckDiameterMm ?? 1.0) * 0.88,
        };
      });
    } else {
      // Non-redundant single-stem tree: losing one stem knocks out its local tip cluster (9 mm radius)
      const dropped = [];
      for (let i = 0; i < contacts.length; i++) {
        const c = contacts[i];
        const d = Math.hypot(c.longMm - hit.longMm, c.shortMm - hit.shortMm);
        if (i !== hitIdx && d > 9.0) dropped.push(c);
      }
      trialContacts = dropped;
    }
  }

  // Contact stiffnesses with leveling-error sensitivity on early-layer contact seating
  const levelStiffScale = 1.0 / (1.0 + 1.8 * Math.abs(levelingErrorMm));
  const stiffnesses = new Array(trialContacts.length);
  for (let i = 0; i < trialContacts.length; i++) {
    const c = trialContacts[i];
    const baseK = computeContactStiffness(c, trialResin);
    stiffnesses[i] = c.zMm <= 12.0 ? { ...baseK, kAxial: baseK.kAxial * levelStiffScale, kLat: baseK.kLat * levelStiffScale } : baseK;
  }

  let grid;
  if (opts.sharedGrid) {
    grid = opts.sharedGrid;
    grid.vat = trialVat;
  } else {
    grid = createMembraneGrid(trialVat, gridStepMm);
  }

  let worstMargin = 99.0;
  let dominantMode = "none";
  let worstZMm = layers.length ? layers[0].zMm : 0;

  // Base adhesion check at early layers driven by leveling error & adhesion scatter
  const absLevelMm = Math.abs(levelingErrorMm);

  const nL = layers.length;
  const layerMarginArr = new Array(nL);
  const layerModeArr = new Array(nL);
  // Per-contact worst margin across the layers where the contact is active (indexed like model.contacts)
  const contactWorst = new Float32Array(contacts.length).fill(99.0);
  const contactSeen = new Uint8Array(contacts.length);
  const sameContactSet = () => trialContacts.length === contacts.length;

  for (let li = 0; li < nL; li++) {
    const layer = layers[li];
    clearGridRoles(grid);

    if (layer.neighborSlices) {
      for (let ni = 0; ni < layer.neighborSlices.length; ni++) {
        const ns = layer.neighborSlices[ni];
        if (ns && !ns.empty) {
          stampMaskOnGrid(grid, ns.mask, ns.nLong, ns.nShort, ns.bounds, 3, isLcdOrigin);
        }
      }
    }
    if (layer.neighborPoints && layer.neighborPoints.length > 0) {
      stampPointsOnGrid(grid, layer.neighborPoints, 3, { isLcdOrigin, radiusMm: 1.5 });
    }
    if (layer.supportSlice && !layer.supportSlice.empty) {
      const ss = layer.supportSlice;
      stampMaskOnGrid(grid, ss.mask, ss.nLong, ss.nShort, ss.bounds, 2, isLcdOrigin);
    }
    if (layer.supportPoints && layer.supportPoints.length > 0) {
      stampPointsOnGrid(grid, layer.supportPoints, 2, { isLcdOrigin, radiusMm: 1.0 });
    }
    if (layer.partSlice && !layer.partSlice.empty) {
      const ps = layer.partSlice;
      stampMaskOnGrid(grid, ps.mask, ps.nLong, ps.nShort, ps.bounds, 1, isLcdOrigin);
    }

    const warmW = opts.layerWarmW ? opts.layerWarmW[li] : null;
    const hasWarm = opts.hasLayerWarmW ? opts.hasLayerWarmW[li] : 0;
    const membrane = solveMembranePeel(grid, {
      adhesionToughnessNPerMm: trialResin.adhesionToughnessNPerMm,
      suctionViscosityScale: trialResin.suctionViscosityScale,
      partAreaMm2: layer.partAreaMm2 ?? layer.partSlice?.areaMm2,
      partPerimeterMm: layer.partPerimeterMm ?? layer.partSlice?.perimeterMm,
      includeFields: false,
      warmStartW: hasWarm ? warmW : null,
      saveStep0W: (!hasWarm && warmW) ? warmW : null,
    });
    if (!hasWarm && warmW && opts.hasLayerWarmW) opts.hasLayerWarmW[li] = 1;

    const mech = evaluateLayerMechanics(layer, membrane, grid, trialContacts, stiffnesses, trialResin);
    let layerMargin = mech.minMargin;
    let layerMode = mech.dominantMode;

    // Early-layer build-plate leveling / base adhesion sensitivity (z <= 12 mm)
    if (layer.zMm <= 12.0 && absLevelMm > 0.01) {
      const levelPenalty = Math.exp(absLevelMm / 0.11);
      const baseAdhMargin = (3.4 * resinScale) / (adhScale * levelPenalty);
      if (baseAdhMargin < layerMargin) {
        layerMargin = baseAdhMargin;
        layerMode = "base_adhesion";
      }
    }

    layerMarginArr[li] = Number(layerMargin.toFixed(4));
    layerModeArr[li] = layerMode || "none";

    if (sameContactSet() && mech.contactMargin && mech.activeIndices) {
      for (let a = 0; a < mech.activeIndices.length; a++) {
        const ci = mech.activeIndices[a];
        if (ci < 0 || ci >= contacts.length) continue;
        contactSeen[ci] = 1;
        const cm = Number(mech.contactMargin[a]);
        if (Number.isFinite(cm) && cm < contactWorst[ci]) contactWorst[ci] = cm;
      }
    }

    if (layerMargin < worstMargin) {
      worstMargin = layerMargin;
      dominantMode = layerMode;
      worstZMm = layer.zMm;
    }
  }

  // Combined film tension factor (T_short + 0.5 * alpha) for sensitivity correlation
  const zFilm = (zTshort + 0.5 * zAlpha) / Math.sqrt(1.25);

  return {
    margin: Number(worstMargin.toFixed(4)),
    passed: worstMargin >= passMargin,
    dominantMode,
    worstZMm: Number(worstZMm.toFixed(2)),
    factors: [
      Number(zFilm.toFixed(4)),
      Number(zResin.toFixed(4)),
      Number(zAdh.toFixed(4)),
      Number(Math.abs(zLevel).toFixed(4)),
      defectTriggered,
    ],
    layerMargin: layerMarginArr,
    layerMode: layerModeArr,
    contactMargin: Array.from(contactWorst, (v, i) => (contactSeen[i] ? Number(Math.min(v, 99).toFixed(3)) : null)),
    defectDropped: defectTriggered && !sameContactSet() ? 1 : 0,
  };
}

/**
 * Run a deterministic batch of Monte Carlo trials (used inside each parallel Web Worker).
 */
export function runMonteCarloBatch({
  model,
  trialCount = 50,
  seed = 20261221,
  preset = "typical",
  passMargin = 1.0,
  gridStepMm = 4.5,
  workerIndex = 0,
}) {
  const presetCfg = MC_PRESETS[preset] || MC_PRESETS.typical;
  const subSeed = ((Number(seed) >>> 0) + Math.imul(workerIndex + 1, 0x9e3779b9)) >>> 0;
  const rng = createRng(subSeed);
  const n = Math.max(1, Math.round(Number(trialCount) || 50));
  const trials = new Array(n);
  const gStep = Number(gridStepMm) || 4.5;
  const sharedGrid = createMembraneGrid(model.baseVat, gStep);
  const layerWarmW = model.layers.map(() => new Float64Array(sharedGrid.N));
  const hasLayerWarmW = new Uint8Array(model.layers.length);
  const opts = { gridStepMm: gStep, passMargin: Number(passMargin) || 1.0, sharedGrid, layerWarmW, hasLayerWarmW };

  for (let i = 0; i < n; i++) {
    trials[i] = runSingleTrial(model, presetCfg, rng, opts);
  }
  return trials;
}


function passMarginOf(meta) {
  const v = Number(meta && meta.passMargin);
  return Number.isFinite(v) && v > 0 ? v : 1.0;
}

/**
 * Merge per-layer and per-contact survival counts from trial outputs (any number of workers,
 * since every trial carries its own per-layer record) into confidence profiles.
 * A layer "survives" a trial when that layer's margin is at or above the pass margin.
 */
function buildConfidenceProfile(trials, meta, passMargin) {
  const n = trials.length;
  const withLayers = trials.filter((t) => Array.isArray(t.layerMargin) && t.layerMargin.length);
  if (!n || !withLayers.length) return { confidenceByZ: [], confidenceByContact: [] };
  const nL = withLayers[0].layerMargin.length;
  const layerZ = Array.isArray(meta.layerZMm) && meta.layerZMm.length === nL
    ? meta.layerZMm.map(Number)
    : withLayers[0].layerZMm && withLayers[0].layerZMm.length === nL ? withLayers[0].layerZMm : null;

  const acc = [];
  for (let li = 0; li < nL; li++) acc.push({ passCount: 0, trialCount: 0, sum: 0, modes: new Map() });
  for (const t of withLayers) {
    if (t.layerMargin.length !== nL) continue;
    for (let li = 0; li < nL; li++) {
      const a = acc[li];
      const m = Number(t.layerMargin[li]);
      a.trialCount++;
      a.sum += Number.isFinite(m) ? m : 0;
      if (m >= passMargin) a.passCount++;
      else {
        const mode = (t.layerMode && t.layerMode[li]) || "none";
        a.modes.set(mode, (a.modes.get(mode) || 0) + 1);
      }
    }
  }
  const confidenceByZ = acc.map((a, li) => {
    let dom = "none", best = 0;
    for (const [mode, c] of a.modes) if (c > best) { best = c; dom = mode; }
    const p = a.trialCount ? a.passCount / a.trialCount : 0;
    return {
      zMm: Number((layerZ ? layerZ[li] : li).toFixed(2)),
      passCount: a.passCount,
      trialCount: a.trialCount,
      successProb: Number(p.toFixed(4)),
      successPct: Number((p * 100).toFixed(1)),
      meanMargin: Number((a.trialCount ? a.sum / a.trialCount : 0).toFixed(2)),
      dominantMode: dom,
      dominantModeLabel: failureModeLabel(dom),
    };
  }).sort((a, b) => a.zMm - b.zMm);

  // Per-contact confidence (tip survival across trials)
  const nC = withLayers[0].contactMargin ? withLayers[0].contactMargin.length : 0;
  const confidenceByContact = [];
  const coords = Array.isArray(meta.contactCoords) ? meta.contactCoords : null;
  for (let ci = 0; ci < nC; ci++) {
    let pass = 0, seen = 0, sum = 0;
    for (const t of withLayers) {
      const v = t.contactMargin ? t.contactMargin[ci] : null;
      if (v === null || v === undefined) continue;
      seen++;
      sum += Number(v);
      if (Number(v) >= passMargin) pass++;
    }
    const p = seen ? pass / seen : 0;
    const c = coords && coords[ci] ? coords[ci] : null;
    confidenceByContact.push({
      index: ci,
      longMm: c ? Number(Number(c.longMm).toFixed(2)) : undefined,
      shortMm: c ? Number(Number(c.shortMm).toFixed(2)) : undefined,
      zMm: c ? Number(Number(c.zMm).toFixed(2)) : undefined,
      passCount: pass,
      trialCount: seen,
      successProb: Number(p.toFixed(4)),
      successPct: Number((p * 100).toFixed(1)),
      meanMargin: Number((seen ? sum / seen : 0).toFixed(2)),
    });
  }
  return { confidenceByZ, confidenceByContact };
}

/** Linear interpolation of per-Z success probability (0..1) at height zMm, clamped at the ends. */
export function confidenceAtZ(confidenceByZ, zMm) {
  const arr = confidenceByZ || [];
  if (!arr.length) return null;
  const z = Number(zMm);
  if (z <= arr[0].zMm) return arr[0].successProb;
  const last = arr[arr.length - 1];
  if (z >= last.zMm) return last.successProb;
  for (let i = 1; i < arr.length; i++) {
    if (z <= arr[i].zMm) {
      const a = arr[i - 1], b = arr[i];
      const t = b.zMm > a.zMm ? (z - a.zMm) / (b.zMm - a.zMm) : 0;
      return a.successProb + (b.successProb - a.successProb) * t;
    }
  }
  return last.successProb;
}

// ---------------------------------------------------------------- aggregation & sensitivity
function quantile(sorted, q) {
  if (!sorted.length) return 0;
  const pos = (sorted.length - 1) * q;
  const lo = Math.floor(pos);
  const hi = Math.ceil(pos);
  if (lo === hi) return sorted[lo];
  return sorted[lo] + (sorted[hi] - sorted[lo]) * (pos - lo);
}

function pearsonR(xs, ys) {
  const n = xs.length;
  if (n < 3) return 0;
  let mx = 0, my = 0;
  for (let i = 0; i < n; i++) { mx += xs[i]; my += ys[i]; }
  mx /= n; my /= n;
  let num = 0, vx = 0, vy = 0;
  for (let i = 0; i < n; i++) {
    const dx = xs[i] - mx;
    const dy = ys[i] - my;
    num += dx * dy;
    vx += dx * dx;
    vy += dy * dy;
  }
  const denom = Math.sqrt(vx * vy);
  return denom > 1e-12 ? num / denom : 0;
}

const DRIVER_META = [
  { id: "film_tension", label: "Film tension" },
  { id: "green_resin", label: "Green resin strength" },
  { id: "adhesion_scatter", label: "Adhesion scatter" },
  { id: "plate_leveling", label: "Plate leveling" },
  { id: "single_tip_defect", label: "Single-tip defect" },
];

/**
 * Combine trial outputs from 1 or more workers into final Monte Carlo confidence report.
 */
export function aggregateMonteCarloTrials(trials, meta = {}) {
  const n = trials.length;
  if (n === 0) {
    return {
      successProbability: 0,
      successPct: 0,
      ciLow: 0,
      ciHigh: 0,
      passRate3x: 0,
      marginDistribution: { p05: 0, p50: 0, p95: 0, mean: 0, min: 0, max: 0 },
      failureModesByZ: [],
      confidenceByZ: [],
      confidenceByContact: [],
      sensitivityDrivers: DRIVER_META.map((d) => ({ ...d, impactPct: 20, correlation: 0 })),
      trialCount: 0,
      passedCount: 0,
      failedCount: 0,
      workerCount: meta.workerCount || 1,
      elapsedMs: Number((meta.elapsedMs || 0).toFixed(1)),
      seed: meta.seed ?? 20261221,
      preset: meta.preset || "typical",
      source: meta.source || "local-workers",
      ...unifiedFields(meta, trials, n),
    };
  }

  let passedCount = 0;
  let pass3xCount = 0;
  let sumMargin = 0;
  const margins = new Array(n);
  const logMargins = new Array(n);
  const bandStep = Number(meta.zBandStepMm ?? 8);
  const failureMap = new Map();

  for (let i = 0; i < n; i++) {
    const t = trials[i];
    const m = Number(t.margin) || 0;
    margins[i] = m;
    logMargins[i] = Math.log(Math.max(0.05, m));
    sumMargin += m;
    if (t.passed) passedCount++;
    if (m >= 3.0) pass3xCount++;

    if (!t.passed) {
      const zMin = Math.floor(Math.max(0, t.worstZMm) / bandStep) * bandStep;
      const zMax = zMin + bandStep;
      const mode = t.dominantMode || "rim_peel_snap";
      const key = zMin + "|" + mode;
      let entry = failureMap.get(key);
      if (!entry) {
        entry = { zMinMm: zMin, zMaxMm: zMax, mode, count: 0, sumMargin: 0 };
        failureMap.set(key, entry);
      }
      entry.count++;
      entry.sumMargin += m;
    }
  }

  const failedCount = n - passedCount;
  const successProbability = passedCount / n;
  const ci = wilsonInterval(passedCount, n);

  const sorted = margins.slice().sort((a, b) => a - b);
  const marginDistribution = {
    p05: Number(quantile(sorted, 0.05).toFixed(2)),
    p50: Number(quantile(sorted, 0.50).toFixed(2)),
    p95: Number(quantile(sorted, 0.95).toFixed(2)),
    mean: Number((sumMargin / n).toFixed(2)),
    min: Number(sorted[0].toFixed(2)),
    max: Number(sorted[sorted.length - 1].toFixed(2)),
  };

  const failureModesByZ = Array.from(failureMap.values())
    .sort((a, b) => b.count - a.count)
    .slice(0, 6)
    .map((e) => ({
      zBand: "z = " + e.zMinMm + "-" + e.zMaxMm + " mm",
      zMinMm: e.zMinMm,
      zMaxMm: e.zMaxMm,
      mode: e.mode,
      modeLabel: failureModeLabel(e.mode),
      failureCount: e.count,
      failureSharePct: Number(((e.count / Math.max(1, failedCount)) * 100).toFixed(1)),
      trialSharePct: Number(((e.count / n) * 100).toFixed(1)),
      meanMargin: Number((e.sumMargin / e.count).toFixed(2)),
    }));

  // Sensitivity drivers: squared Pearson correlation with log(margin), normalized to 100%
  const rawDrivers = DRIVER_META.map((d, fi) => {
    const xs = new Array(n);
    for (let i = 0; i < n; i++) xs[i] = trials[i].factors ? Number(trials[i].factors[fi] || 0) : 0;
    const r = pearsonR(xs, logMargins);
    return { ...d, correlation: Number(r.toFixed(3)), r2: r * r };
  });

  const sumR2 = rawDrivers.reduce((acc, d) => acc + d.r2, 0);
  const sensitivityDrivers = rawDrivers
    .map((d) => ({
      id: d.id,
      label: d.label,
      correlation: d.correlation,
      impactPct: sumR2 > 1e-6 ? Number(((d.r2 / sumR2) * 100).toFixed(1)) : Number((100 / rawDrivers.length).toFixed(1)),
    }))
    .sort((a, b) => b.impactPct - a.impactPct);

  const profile = buildConfidenceProfile(trials, meta, passMarginOf(meta));

  // Hard printability gate: unprintable support geometry (horizontal braces, < 45 deg branches, or orphan struts)
  // MUST fail Monte Carlo confidence (never passing as high confidence).
  const pAudit = meta.printability || meta.supportGate?.metrics || null;
  const printabilityBlocked = Boolean(
    pAudit && (
      Number(pAudit.horizontalBraceCount || 0) > 0 ||
      Number(pAudit.shallowBranchCount || 0) > 0 ||
      Number(pAudit.orphanStrutCount || 0) > 0 ||
      Number(pAudit.maxBranchFanout || 0) > 4 ||
      Number(pAudit.invalidBladeCount || 0) > 0 ||
      Number(pAudit.unbracedVerticalFenceCount || 0) > 0 ||
      Number(pAudit.dimpleViolationCount || 0) > 0
    )
  );
  if (printabilityBlocked) {
    const reasons = Array.isArray(pAudit.reasons) && pAudit.reasons.length
      ? pAudit.reasons.join("; ")
      : "Unprintable support geometry (braces/branches < 45 deg or orphan struts)";
    const blockedModes = [{
      zBand: "All Z",
      zMinMm: 0,
      zMaxMm: 0,
      mode: "unprintable_support",
      modeLabel: "Unprintable support geometry: " + reasons,
      failureCount: n,
      failureSharePct: 100.0,
      trialSharePct: 100.0,
      meanMargin: 0,
    }, ...failureModesByZ];
    return {
      successProbability: 0,
      confidenceByZ: profile.confidenceByZ.map((b) => ({ ...b, confidence: 0, confidencePct: 0 })),
      confidenceByContact: profile.confidenceByContact.map((c) => ({ ...c, confidence: 0, confidencePct: 0 })),
      successPct: 0,
      ciLow: 0,
      ciHigh: 0,
      ciLowPct: 0,
      ciHighPct: 0,
      passRate3x: 0,
      marginDistribution: { ...marginDistribution, p05: 0, min: 0 },
      failureModesByZ: blockedModes,
      sensitivityDrivers,
      trialCount: n,
      passedCount: 0,
      failedCount: n,
      printabilityBlocked: true,
      printabilityReasons: reasons,
      workerCount: meta.workerCount || 1,
      elapsedMs: Number((meta.elapsedMs || 0).toFixed(1)),
      seed: meta.seed ?? 20261221,
      preset: meta.preset || "typical",
      source: meta.source || "local-workers",
      ...unifiedFields(meta, trials, n),
    };
  }

  return {
    successProbability: Number(successProbability.toFixed(4)),
    confidenceByZ: profile.confidenceByZ,
    confidenceByContact: profile.confidenceByContact,
    successPct: Number((successProbability * 100).toFixed(1)),
    ciLow: Number(ci.low.toFixed(4)),
    ciHigh: Number(ci.high.toFixed(4)),
    ciLowPct: Number((ci.low * 100).toFixed(1)),
    ciHighPct: Number((ci.high * 100).toFixed(1)),
    passRate3x: Number((pass3xCount / n).toFixed(4)),
    marginDistribution,
    failureModesByZ,
    sensitivityDrivers,
    trialCount: n,
    passedCount,
    failedCount,
    workerCount: meta.workerCount || 1,
    elapsedMs: Number((meta.elapsedMs || 0).toFixed(1)),
    seed: meta.seed ?? 20261221,
    preset: meta.preset || "typical",
    source: meta.source || "local-workers",
    ...unifiedFields(meta, trials, n),
  };
}

function unifiedFields(meta, trials, n) {
  const u = meta.unifiedNominal || null;
  const w = meta.weibullTransition || null;
  const out = {};
  if (u) {
    out.nominalMinMargin = u.minMargin;
    out.nominalWorstZMm = u.worstLayerZMm;
    out.worstZBand = u.worstZBand;
    out.nominalVerdict = u.verdict;
    out.contactSource = u.contactSource;
    out.unifiedNominal = u;
  }
  if (w) {
    out.effectiveKt = w.effectiveKt;
    out.weibullTransitionRisk = w.weibullTransitionRisk;
    out.weibullTransition = w;
  }
  return out;
}

/**
 * Single-call Monte Carlo simulation (runs synchronously in Node, main thread, or remote worker).
 */
export function runMonteCarloSim(input = {}) {
  const t0 = now();
  const trialCount = Math.max(10, Math.min(2000, Math.round(Number(input.trialCount ?? 200))));
  const seed = input.seed !== undefined ? Number(input.seed) : 20261221;
  const preset = input.preset && MC_PRESETS[input.preset] ? input.preset : "typical";
  const passMargin = Number(input.passMargin ?? 1.0);
  const gridStepMm = Number(input.gridStepMm ?? 4.5);
  const workerCount = Math.max(1, Math.round(Number(input.workerCount ?? 1)));

  const model = input.model || prepareMonteCarloModel(input);
  const trials = [];
  const basePer = Math.floor(trialCount / workerCount);
  const rem = trialCount % workerCount;

  for (let w = 0; w < workerCount; w++) {
    const count = basePer + (w < rem ? 1 : 0);
    if (count <= 0) continue;
    const batch = runMonteCarloBatch({
      model,
      trialCount: count,
      seed,
      preset,
      passMargin,
      gridStepMm,
      workerIndex: w,
    });
    for (let i = 0; i < batch.length; i++) trials.push(batch[i]);
  }

  return aggregateMonteCarloTrials(trials, {
    unifiedNominal: model.unifiedNominal || null,
    weibullTransition: computeWeibullTransitionStats(model, trials, seed, preset),
    workerCount,
    elapsedMs: now() - t0,
    seed,
    preset,
    passMargin,
    layerZMm: (model.layers || []).map((l) => Number(l.zMm)),
    contactCoords: (model.contacts || []).map((c) => ({ longMm: c.longMm, shortMm: c.shortMm, zMm: c.zMm })),
    printability: input.printability || null,
    supportGate: input.supportGate || null,
    source: input.source || "local-workers",
  });
}
