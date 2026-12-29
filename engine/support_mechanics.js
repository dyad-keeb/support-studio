// support_mechanics.js - Stage 2: Linear Frame/Truss Structural Response
// Evaluates growing part + support paths under Stage 1 peel reaction loads & moments.
// Zero-dependency ES module using typed arrays (Web Worker + Node + WASM-ready).

/**
 * Configurable resin & exposure parameters (Siraya Tech Blu Tough, 0.05 mm layers, 3.7 s normal).
 * These are the exact knobs sharpened by exposure calibration prints.
 */
export const DEFAULT_RESIN_PARAMS = Object.freeze({
  resinName: "Siraya Tech Blu Tough (Lava Black)",
  layerHeightMm: 0.05,
  normalExposureS: 3.7,
  greenModulusMpa: 650.0,            // E_green (300-1133 MPa; scales tip & neck stiffness)
  tipTearStrengthMpa: 14.0,          // sigma_tear at green tip neck (12-20 MPa)
  partRimStrengthMpa: 11.0,          // green-state thin-wall / top-layer rim strength
  adhesionToughnessNPerMm: 0.0028,   // Gamma (N/mm); q = sqrt(2*Gamma*T_eff) ~ 0.05 N/mm
  adhesionStressMpa: 0.20,           // calibrated local peel pressure p (MPa) for tributary check
  bladeLineForceLimitNPerMm: 1.0,    // Hard limit on thin walls (<= 2.0 mm)
  thinWallThresholdMm: 2.0,
  maxTipDeflectionMm: 0.25,          // ~5 layers at 0.05 mm; above causes progressive tear
  lateralLoadRatio: 0.12,            // in-plane lateral tenting ratio during peel
  peelMarginWarn: 3.0,               // Resin peel-margin rule: >= 3.0x PASS, 1-3x WARN, < 1.0x STOP
  peelMarginStop: 1.0,
});

export function normalizeResinParams(raw = {}) {
  return { ...DEFAULT_RESIN_PARAMS, ...raw };
}

/**
 * Compute linear axial and lateral stiffness + section properties for a single support contact path.
 * Matches REFERENCE_SIM.md synthetic Euler-Bernoulli benchmarks:
 * - Single 1 mm stem, 30 mm tall, 10 mm lateral offset, E=1133 MPa => k_z ~ 0.0185 N/mm
 * - 2-root A-frame / redundant multi-trunk => truss action boosts k_z by 50x-3000x
 * - Cross-braced stem => unbraced length drops to braceSpacingMm
 */
export function computeContactStiffness(contact, resin) {
  const E = resin.greenModulusMpa; // N/mm^2
  const kind = contact.kind === "blade" ? "blade" : "tip";

  const dTip = Math.max(0.15, Number(contact.tipDiameterMm ?? 0.35));
  const dNeck = Math.max(dTip, Number(contact.neckDiameterMm ?? dTip * 1.45));
  const dTrunk = Math.max(dNeck, Number(contact.trunkDiameterMm ?? Math.max(1.2, dNeck * 2.0)));
  const H = Math.max(1.0, Number(contact.heightMm ?? contact.zMm ?? 15.0));
  const eRaw = Math.max(0.0, Number(contact.lateralOffsetMm ?? 0.0));
  const trunkCount = Math.max(1, Math.round(Number(contact.trunkCount ?? 1)));
  const braceSpacing = Math.max(0.0, Number(contact.braceSpacingMm ?? 0.0));
  const bladeLen = kind === "blade" ? Math.max(1.0, Number(contact.bladeLengthMm ?? 5.0)) : 0.0;
  const wallMm = Number(contact.wallThicknessMm ?? 2.0);

  if (kind === "blade") {
    // Notched blades carry peel load strictly through their discrete tooth necks (dutyCycle < 1).
    const duty = contact.isNotched
      ? Math.max(0.05, Math.min(1.0, Number(contact.dutyCycle ?? 0.5)))
      : Math.max(0.05, Math.min(1.0, Number(contact.dutyCycle ?? 1.0)));
    const effLen = contact.toothCount > 0 && contact.toothWidthMm > 0
      ? Math.min(bladeLen, Number(contact.toothCount) * Number(contact.toothWidthMm))
      : (bladeLen * duty);
    const areaTip = dTip * effLen;
    const areaNeck = dNeck * effLen;
    // Blade is a continuous plate strip; very stiff axially, modest lateral stiffness
    const kAxial = (E * areaNeck) / H;
    const lUnbraced = braceSpacing > 0 ? Math.min(H, braceSpacing) : H;
    const iBlade = (effLen * Math.pow(dNeck, 3)) / 12.0;
    const kLat = (3.0 * E * iBlade) / Math.pow(lUnbraced, 3);
    const sNeck = (effLen * dNeck * dNeck) / 6.0;
    return {
      kind,
      areaTip,
      areaNeck,
      sNeck,
      kAxial,
      kLat,
      eEff: eRaw * (trunkCount >= 2 ? 0.15 : 0.5),
      lUnbraced,
      bladeLen,
      wallMm,
      trunkCount,
    };
  }

  // Circular tip + neck + trunk Euler-Bernoulli / truss model
  const areaTip = 0.25 * Math.PI * dTip * dTip;
  const areaNeck = 0.25 * Math.PI * dNeck * dNeck;
  const areaTrunk = 0.25 * Math.PI * dTrunk * dTrunk;
  const iNeck = (Math.PI * Math.pow(dNeck, 4)) / 64.0;
  const iTrunk = (Math.PI * Math.pow(dTrunk, 4)) / 64.0;
  const sNeck = (Math.PI * Math.pow(dNeck, 3)) / 32.0;

  // Unbraced column height (cross-bracing subdivides cantilever length)
  const lUnbraced = braceSpacing > 0 ? Math.min(H, braceSpacing) : H;

  // Axial compliance of tip cone (~2 mm) + neck (~4 mm) + trunk(s)
  const lTip = Math.min(2.0, 0.2 * H);
  const lNeck = Math.min(5.0, 0.3 * H);
  const lTrunk = Math.max(0.5, H - lTip - lNeck);
  const cAxial = (lTip / (E * areaTip)) + (lNeck / (E * areaNeck)) + (lTrunk / (E * areaTrunk * trunkCount));

  // Off-axis bending compliance:
  // - Single unbraced stem with lateral offset e: cantilever compliance = e^2 * L / (E*I_trunk) + e^3 / (3*E*I_neck)
  // - Braced single stem: effective cantilever length drops to lUnbraced
  // - Redundant multi-trunk (A-frame / tripod, trunkCount >= 2): lateral offset is triangulated in truss action,
  //   eliminating global cantilever bending and leaving only local branch-tip offset (~15% of e).
  let cBend = 0.0;
  let eEff = eRaw;
  if (trunkCount >= 2) {
    // Redundant triangulated tree: truss spread carries offset axially
    const spreadFactor = trunkCount >= 3 ? 0.08 : 0.14;
    eEff = eRaw * spreadFactor;
    cBend = (eEff * eEff * lNeck) / (E * iNeck);
  } else if (eRaw > 0.05) {
    // Single-stem cantilevered branch
    const bendSpan = braceSpacing > 0 ? lUnbraced : H;
    eEff = braceSpacing > 0 ? eRaw * (lUnbraced / H) : eRaw;
    cBend = (eRaw * eRaw * bendSpan) / (E * iTrunk) + (Math.pow(eRaw, 3)) / (3.0 * E * iNeck);
  }

  const kAxial = 1.0 / Math.max(cAxial + cBend, 1e-9);
  const kLat = (3.0 * E * iTrunk * trunkCount) / Math.pow(lUnbraced, 3);

  const out = {
    kind,
    areaTip,
    areaNeck,
    sNeck,
    kAxial,
    kLat,
    eEff,
    lUnbraced,
    bladeLen: 0,
    wallMm,
    trunkCount,
  };

  // Optional directional arm-section properties (vertical-plane elliptical arms). Plans without
  // this metadata take exactly the circular path above.
  const dir = contact.armSectionDirectional || contact.directionalArmSection || null;
  if (dir && typeof dir === "object") {
    const vRatio = Math.max(0.05, Number(dir.verticalStiffnessRatio ?? 1));
    const lDefl = Math.max(0.05, Number(dir.lateralDeflectionRatio ?? 1));
    const sRatio = Math.max(0.05, Number(dir.stressMarginRatio ?? 1));
    const lStress = Math.max(0.05, Number(dir.lateralStressRatio ?? 1));
    const ktRatio = Math.max(0.2, Number(dir.transitionKtRatio ?? 1));
    // Vertical-plane cantilever bending compliance scales with 1 / I_v: rescale the bending part.
    const cBendV = cBend / vRatio;
    out.kAxial = 1.0 / Math.max(cAxial + cBendV, 1e-9);
    // Lateral-plane compliance uses I_l (sideways trade-off of a vertical-plane ellipse).
    out.kLat = kLat / lDefl;
    out.directional = {
      IvMm4: Number(dir.IvMm4 ?? iNeck * vRatio),
      IlMm4: Number(dir.IlMm4 ?? iNeck / lDefl),
      SvMm3: Number(dir.SvMm3 ?? sNeck * sRatio),
      SlMm3: Number(dir.SlMm3 ?? sNeck / lStress),
      verticalStiffnessRatio: vRatio,
      lateralStiffnessRatio: 1 / lDefl,
      sNeckVertical: sNeck * sRatio,
      sNeckLateral: sNeck / lStress,
      transitionKtRatio: ktRatio,
      azimuthRad: Number(dir.azimuthRad ?? 0),
    };
  }
  return out;
}

/**
 * Evaluate Stage 2 structural mechanics for one slice layer z.
 *
 * Inputs:
 * - layer: { zMm, partAreaMm2, partPerimeterMm, minWallMm, partCentroidLongMm, partCentroidShortMm }
 * - membrane: output of solveMembranePeel()
 * - grid: membrane grid (holds nodalPeakForce for peel-front load mapping)
 * - contacts: full array of support contacts (with precomputed stiffness)
 * - contactStiffnesses: array matching contacts
 * - resin: normalized resin params
 */
export function evaluateLayerMechanics(layer, membrane, grid, contacts, contactStiffnesses, resin) {
  const z = layer.zMm;

  // Gather active contacts that have reached or support height z
  // A contact at zContact supports the growing part for all layers z >= zContact - 0.15 mm
  const activeIdx = [];
  let nStrengthActive = 0;
  for (let i = 0; i < contacts.length; i++) {
    if (contacts[i].zMm <= z + 0.15) {
      activeIdx.push(i);
      if (!contacts[i].rockingOnly) nStrengthActive++;
    }
  }
  const nActive = activeIdx.length;

  // Total peel load on the PART that its active support contacts must carry at this layer
  // (Unattached lower support columns pull straight into their own raft footings, not through part tips.)
  const totalVerticalForceN = membrane.peakPartForceN + membrane.suctionForceN;
  const totalLateralForceN = Math.max(
    membrane.peakLateralForceN,
    totalVerticalForceN * resin.lateralLoadRatio
  );

  // --- Mode 4b: Top-layer Part Rim Peel & Snap-Release Hazard ---
  // Driven directly by Stage 1 part-surface peel pull, release delay (theta_50 / phi_c),
  // snap-release energy, and thin-wall geometry.
  // Physical meaning: when a single centered part on an aged/compliant film holds on until high tilt
  // (high thetaHalfOverPhiC) and snaps with a large part-surface pull, the freshly cured top-layer rim
  // tears even if every support tip underneath is strong (exact Dec 15 D45 centered failure!).
  const minWall = Math.max(0.6, Number(layer.minWallMm ?? 1.8));
  const rimWidthMm = Math.max(6.0, Math.min(30.0, (layer.partPerimeterMm || 60.0) * 0.08));
  const rimSectionMm2 = rimWidthMm * minWall;
  // Delayed-release elastic energy scales as (theta_50 / phi_c)^2 in a linear membrane (U = 1/2 k theta^2).
  // When a centered single part stays bonded until theta_50/phi_c ~ 0.25-0.32 and carries high partShare (>0.50),
  // the peel-front snap energy concentrates into the freshly cured top-layer rim.
  const delayEnergyFactor = Math.pow(Math.max(0.5, membrane.thetaHalfOverPhiC / 0.14), 1.85);
  const shareAmplifier = 0.65 + 1.15 * membrane.partShareAtPeak;
  const snapAmp = delayEnergyFactor * shareAmplifier * (1.0 + 2.5 * membrane.snapDropFraction);
  // Peel-front stress concentration (~20x over nominal band section, matching REFERENCE_SIM.md rim p99/q)
  const rimPeakForceN = (membrane.peakPartForceN + 0.35 * membrane.suctionForceN) * snapAmp;
  const rimStressMpa = (rimPeakForceN * 20.0) / Math.max(rimSectionMm2, 1.0);
  const rimMargin = rimStressMpa > 1e-9 ? (resin.partRimStrengthMpa / rimStressMpa) : 99.0;

  if (nActive === 0 || nStrengthActive === 0) {
    // Unsupported island or part layer before any support contact!
    return {
      zMm: z,
      nActiveContacts: 0,
      totalVerticalForceN,
      worstTipMargin: 0.0,
      worstNeckMargin: 0.0,
      maxTipDeflectionMm: 99.0,
      deflectionMargin: 0.0,
      rockingMargin: 0.0,
      maxBladeLineForceNPerMm: 0.0,
      bladeMargin: 99.0,
      rimStressMpa,
      rimMargin,
      minMargin: 0.0,
      dominantMode: "unsupported_island",
      riskScore: 100.0,
      activeIndices: new Int32Array(0),
      contactForceN: new Float32Array(0),
      contactStressMpa: new Float32Array(0),
      contactDeflectionMm: new Float32Array(0),
      contactMargin: new Float32Array(0),
    };
  }

  // --- Stiffness-weighted 3-DOF Vertical + Rocking Equilibrium ---
  // Compute stiffness-weighted centroid (uc, vc) and rotational stiffnesses (Kuu, Kvv, Kuv)
  let sumK = 0.0;
  let sumKu = 0.0;
  let sumKv = 0.0;
  for (let a = 0; a < nActive; a++) {
    const idx = activeIdx[a];
    const c = contacts[idx];
    if (contacts[idx].rockingExclude) continue;
    const k = contactStiffnesses[idx].kAxial;
    sumK += k;
    sumKu += k * c.longMm;
    sumKv += k * c.shortMm;
  }
  const uc = sumKu / Math.max(sumK, 1e-9);
  const vc = sumKv / Math.max(sumK, 1e-9);

  let Kuu = 0.0; // sum k * dv^2 (resists moment about long axis)
  let Kvv = 0.0; // sum k * du^2 (resists moment about short axis)
  let Kuv = 0.0;
  let sumSpreadSq = 0.0;
  for (let a = 0; a < nActive; a++) {
    const idx = activeIdx[a];
    const c = contacts[idx];
    if (c.rockingExclude) continue;
    const k = contactStiffnesses[idx].kAxial;
    const du = c.longMm - uc;
    const dv = c.shortMm - vc;
    Kuu += k * dv * dv;
    Kvv += k * du * du;
    Kuv += k * du * dv;
    sumSpreadSq += du * du + dv * dv;
  }

  // Moments about stiffness centroid from Stage 1 peel centroid offset + Stage 1 peel moment
  const dCentroidU = membrane.centroidLongMm - uc;
  const dCentroidV = membrane.centroidShortMm - vc;
  const M_long = membrane.peakMomentLongNmm + totalVerticalForceN * dCentroidV;
  const M_short = membrane.peakMomentShortNmm + totalVerticalForceN * dCentroidU;

  // Solve 2x2 rocking rotation [Kuu, -Kuv; -Kuv, Kvv] [phiU; phiV] = [M_long; M_short]
  // Include part's own rotational resistance for small footprints
  const reg = Math.max(1.0, sumK * 4.0);
  const a11 = Kuu + reg;
  const a22 = Kvv + reg;
  const a12 = -Kuv;
  const det = Math.max(1e-9, a11 * a22 - a12 * a12);
  const phiU = (a22 * M_long - a12 * M_short) / det;
  const phiV = (-a12 * M_long + a11 * M_short) / det;
  const delta0 = totalVerticalForceN / Math.max(sumK, 1e-9);

  // --- Mode 3: Base Hinge Rocking Capability Ratio (Moment Equilibrium + Rotational Stiffness) ---
  // Compare the actual peel overturning moment M_req about the support stiffness centroid (uc, vc)
  // against:
  //   (a) Strength: elastic restoring moment capacity of the active contacts' green-resin tensile
  //       sections (after subtracting each contact's share of vertical peel tension), plus each
  //       contact's own local neck bending resistance M_local = sigma_tear * S_neck;
  //   (b) Stiffness: rocking tilt angle phi = M_req / K_rot producing vertical lift w_rock = phi * dEcc
  //       at the peel centroid, compared against resin.maxTipDeflectionMm.
  const M_req = Math.hypot(M_long, M_short);
  const dEcc = Math.hypot(
    dCentroidU + membrane.peakMomentShortNmm / Math.max(totalVerticalForceN, 0.2),
    dCentroidV + membrane.peakMomentLongNmm / Math.max(totalVerticalForceN, 0.2)
  );
  let rockingMargin = 99.0;
  if (M_req > 1e-6 && sumK > 1e-9) {
    const eu = M_short / M_req;
    const ev = M_long / M_req;
    let K_rot = 0.0;
    let K_rot_local = 0.0;
    let M_local_cap = 0.0;
    for (let a = 0; a < nActive; a++) {
      const idx = activeIdx[a];
      const c = contacts[idx];
      if (c.rockingExclude) continue;
      const st = contactStiffnesses[idx];
      const d = (c.longMm - uc) * eu + (c.shortMm - vc) * ev;
      K_rot += st.kAxial * d * d;
      const dNeckLocal = Math.max(0.15, Number(c.neckDiameterMm ?? c.tipDiameterMm ?? 0.35));
      const iLocal = st.sNeck * 0.5 * dNeckLocal;
      K_rot_local += (resin.greenModulusMpa * iLocal) / Math.max(1.0, st.lUnbraced);
      M_local_cap += resin.tipTearStrengthMpa * st.sNeck;
    }
    const K_rot_tot = K_rot + K_rot_local;

    // (a) Strength limit: elastic group restoring moment capacity (first tension-side contact tear),
    //     bounded above by couple equilibrium capacity.
    let maxDemandRatio = 0.0;
    let hasTensionContact = false;
    let coupleCapNmm = M_local_cap;
    for (let a = 0; a < nActive; a++) {
      const idx = activeIdx[a];
      const c = contacts[idx];
      if (c.rockingExclude) continue;
      const st = contactStiffnesses[idx];
      const d = (c.longMm - uc) * eu + (c.shortMm - vc) * ev;
      const areaEff = Math.min(st.areaTip, st.areaNeck);
      const fCap = resin.tipTearStrengthMpa * areaEff;
      const fVert = totalVerticalForceN * (st.kAxial / sumK);
      const fAvail = Math.max(0.0, fCap - fVert);
      coupleCapNmm += 0.5 * fAvail * Math.abs(d);
      if (d > 1e-4) {
        hasTensionContact = true;
        const fRock = K_rot_tot > 1e-9 ? (M_req * st.kAxial * d) / K_rot_tot : Infinity;
        const ratio = fAvail > 1e-9 ? (fRock / fAvail) : 999.0;
        if (ratio > maxDemandRatio) maxDemandRatio = ratio;
      }
    }
    const marginElastic = hasTensionContact && maxDemandRatio > 1e-9
      ? (1.0 / maxDemandRatio)
      : (M_local_cap / M_req);
    const marginCouple = coupleCapNmm / M_req;
    const marginRockStrength = Math.min(marginElastic, marginCouple);

    // (b) Stiffness limit: rocking lift at peel load eccentricity vs maxTipDeflectionMm
    const phiRock = K_rot_tot > 1e-9 ? (M_req / K_rot_tot) : 999.0;
    const wRockMm = phiRock * Math.max(dEcc, 1.0);
    const marginRockStiff = wRockMm > 1e-9 ? (resin.maxTipDeflectionMm / wRockMm) : 99.0;

    rockingMargin = Math.min(99.0, Math.max(0.0, Math.min(marginRockStrength, marginRockStiff)));
  }

  // --- Map local peel-front nodal concentration with stiffness-weighted Gaussian sharing ---
  // Each contact receives a blend of:
  //   (1) global 3-DOF stiffness-weighted equilibrium force, AND
  //   (2) local peel-front force shared across nearby sibling contacts within the cured-resin
  //       flexural correlation radius (sigma = 3.5 mm, cutoff = 9.0 mm) in proportion to kAxial.
  //       Isolated tips (> 9 mm from neighbors) still carry 100% of their local front.
  const localFrontForce = new Float64Array(nActive);
  let sumLocalFront = 0.0;
  if (grid && grid.nodalPeakForce) {
    const { nLong, nShort, coordLong, coordShort, nodalPeakForce } = grid;
    const sigma = 3.5;
    const cutoff = 9.0;
    const cutoff2 = cutoff * cutoff;
    const invTwoSigma2 = 1.0 / (2.0 * sigma * sigma);

    const activeU = new Float64Array(nActive);
    const activeV = new Float64Array(nActive);
    const activeK = new Float64Array(nActive);
    const activeElig = new Int32Array(nActive);
    let nElig = 0;
    for (let a = 0; a < nActive; a++) {
      const idx = activeIdx[a];
      const c = contacts[idx];
      if (c.rockingOnly) continue;
      activeElig[nElig] = a;
      activeU[nElig] = c.longMm;
      activeV[nElig] = c.shortMm;
      activeK[nElig] = Math.max(contactStiffnesses[idx].kAxial || 0.0, 1e-9);
      nElig++;
    }
    const wIdx = new Int32Array(nElig);
    const wVal = new Float64Array(nElig);

    for (let j = 1; j < nShort - 1; j++) {
      const v = coordShort[j];
      const row = j * nLong;
      for (let i = 1; i < nLong - 1; i++) {
        const fn = nodalPeakForce[row + i];
        if (fn <= 0) continue;
        const u = coordLong[i];
        let bestA = -1;
        let bestD2 = Infinity;
        let wCount = 0;
        let wSum = 0.0;
        for (let e = 0; e < nElig; e++) {
          const du = activeU[e] - u;
          const dv = activeV[e] - v;
          const d2 = du * du + dv * dv;
          if (d2 < bestD2) {
            bestD2 = d2;
            bestA = activeElig[e];
          }
          if (d2 <= cutoff2) {
            const w = activeK[e] * Math.exp(-d2 * invTwoSigma2);
            wIdx[wCount] = activeElig[e];
            wVal[wCount] = w;
            wCount++;
            wSum += w;
          }
        }
        if (wSum > 0.0) {
          const invWSum = fn / wSum;
          for (let q = 0; q < wCount; q++) {
            localFrontForce[wIdx[q]] += wVal[q] * invWSum;
          }
          sumLocalFront += fn;
        } else if (bestA >= 0) {
          localFrontForce[bestA] += fn;
          sumLocalFront += fn;
        }
      }
    }
  }

  // Per-contact stress, deflection, and margins
  const activeIndices = new Int32Array(nActive);
  const contactForceN = new Float32Array(nActive);
  const contactStressMpa = new Float32Array(nActive);
  const contactDeflectionMm = new Float32Array(nActive);
  const contactMargin = new Float32Array(nActive);

  let worstTipMargin = 99.0;
  let worstNeckMargin = 99.0;
  let maxTipDeflectionMm = 0.0;
  let maxBladeLineForceNPerMm = 0.0;
  let worstBladeMargin = 99.0;

  // Calibration factor for local peel-front concentration on leading-edge tips:
  // When the peel front crosses a row of tips, those tips carry ~1.6x-2.0x their time-averaged share
  // plus local suction/tributary load (scaled by adhesionStressMpa / 0.20).
  const adhesionScale = resin.adhesionStressMpa / 0.20;
  const localScale = sumLocalFront > 1e-6 ? (totalVerticalForceN / sumLocalFront) : 1.0;

  for (let a = 0; a < nActive; a++) {
    const idx = activeIdx[a];
    activeIndices[a] = idx;
    const c = contacts[idx];
    const st = contactStiffnesses[idx];

    const du = c.longMm - uc;
    const dv = c.shortMm - vc;

    // Global equilibrium force (tension-only: supports resist peel pull, not push)
    const fGlobal = Math.max(0.0, st.kAxial * (delta0 + phiU * dv + phiV * du));

    // Newly born / leading-edge contacts near the active peel layer carry higher direct local pull;
    // established interior contacts stay closer to equilibrium instead of inflating every cell at 1.35x.
    const isFreshZone = (z - c.zMm) <= 12.0;
    const peelConc = isFreshZone ? 1.30 : 1.12;
    const fLocal = localFrontForce[a] * localScale * peelConc;
    const fz = (isFreshZone ? Math.max(fLocal, 0.5 * fGlobal + 0.5 * fLocal) : Math.max(0.65 * fGlobal + 0.35 * fLocal, 0.8 * fLocal)) * adhesionScale;

    // Lateral share proportional to vertical share
    const fLat = totalLateralForceN * (fz / Math.max(totalVerticalForceN * adhesionScale, 1e-6));

    // Mode 1: Axial tip tension
    const sigmaTip = fz / Math.max(st.areaTip, 1e-6);
    const tipM = sigmaTip > 1e-9 ? (resin.tipTearStrengthMpa / sigmaTip) : 99.0;

    // Mode 2a: Tall / off-axis neck bending + combined stress
    const mNeckVert = fz * st.eEff;
    const mNeckLat = fLat * Math.min(st.lUnbraced, 12.0) * (st.trunkCount >= 2 ? 0.25 : 1.0);
    const mNeck = mNeckVert + mNeckLat;
    let sigmaNeck = (fz / Math.max(st.areaNeck, 1e-6)) + (mNeck / Math.max(st.sNeck, 1e-6));
    if (st.directional) {
      // Vertical-plane bending uses S_v with the morph transition K_t on the peak stress;
      // lateral bending uses S_l.
      const d = st.directional;
      sigmaNeck = (fz / Math.max(st.areaNeck, 1e-6)) +
        (d.transitionKtRatio * mNeckVert) / Math.max(d.sNeckVertical, 1e-6) +
        mNeckLat / Math.max(d.sNeckLateral, 1e-6);
    }
    const neckM = sigmaNeck > 1e-9 ? (resin.tipTearStrengthMpa / sigmaNeck) : 99.0;

    // Mode 2b: Tip axial deflection under peel load (delta = Fz / k_z)
    const deflMm = fz / Math.max(st.kAxial, 1e-6);
    const deflM = deflMm > 1e-9 ? (resin.maxTipDeflectionMm / deflMm) : 99.0;

    // Mode 4a: Thin-wall blade line force <= 1.0 N/mm on <= 2.0 mm walls
    let bladeM = 99.0;
    if (st.kind === "blade" && !c.rockingOnly) {
      const qBlade = fz / Math.max(st.bladeLen, 0.5);
      if (qBlade > maxBladeLineForceNPerMm) maxBladeLineForceNPerMm = qBlade;
      const limit = st.wallMm <= resin.thinWallThresholdMm
        ? resin.bladeLineForceLimitNPerMm
        : resin.bladeLineForceLimitNPerMm * 1.5;
      bladeM = qBlade > 1e-9 ? (limit / qBlade) : 99.0;
      if (bladeM < worstBladeMargin) worstBladeMargin = bladeM;
    }

    let cMargin = Math.min(tipM, neckM, deflM, bladeM);
    // Distributed blade samples shape the rocking footprint only; blade strength is checked on
    // the blade's own full-section strength contact, so samples never become the worst contact.
    if (c.rockingOnly) cMargin = 99.0;
    const cStress = Math.max(sigmaTip, sigmaNeck);

    contactForceN[a] = fz;
    contactStressMpa[a] = cStress;
    contactDeflectionMm[a] = deflMm;
    contactMargin[a] = cMargin;

    if (!c.rockingOnly) {
      if (tipM < worstTipMargin) worstTipMargin = tipM;
      if (neckM < worstNeckMargin) worstNeckMargin = neckM;
      if (deflMm > maxTipDeflectionMm) maxTipDeflectionMm = deflMm;
    }
  }

  const deflectionMargin = maxTipDeflectionMm > 1e-9
    ? (resin.maxTipDeflectionMm / maxTipDeflectionMm)
    : 99.0;

  // Identify worst margin and dominant failure mode for this layer
  const modeMargins = [
    ["tip_tear", worstTipMargin],
    ["neck_bending", worstNeckMargin],
    ["tip_deflection", deflectionMargin],
    ["hinge_rocking", rockingMargin],
    ["blade_line_force", worstBladeMargin],
    ["rim_peel_snap", rimMargin],
  ];

  let minMargin = 99.0;
  let dominantMode = "none";
  for (let m = 0; m < modeMargins.length; m++) {
    if (modeMargins[m][1] < minMargin) {
      minMargin = modeMargins[m][1];
      dominantMode = modeMargins[m][0];
    }
  }

  // Smooth risk score 0..100+ mapped to the margin rule:
  // margin >= 3.0 -> risk <= 33 (PASS)
  // margin == 1.0 -> risk == 70 (STOP threshold)
  // margin <  1.0 -> risk 70..100+
  let riskScore;
  if (minMargin >= 3.0) {
    riskScore = Math.max(0.0, 33.0 * (3.0 / minMargin));
  } else if (minMargin >= 1.0) {
    riskScore = 33.0 + 37.0 * ((3.0 - minMargin) / 2.0);
  } else {
    riskScore = Math.min(120.0, 70.0 + 30.0 * (1.0 / Math.max(minMargin, 0.15) - 1.0) * 0.5);
  }

  return {
    zMm: z,
    nActiveContacts: nActive,
    totalVerticalForceN,
    worstTipMargin,
    worstNeckMargin,
    maxTipDeflectionMm,
    deflectionMargin,
    rockingMargin,
    maxBladeLineForceNPerMm,
    bladeMargin: worstBladeMargin,
    rimStressMpa,
    rimMargin,
    minMargin,
    dominantMode: minMargin < resin.peelMarginWarn ? dominantMode : "none",
    riskScore,
    activeIndices,
    contactForceN,
    contactStressMpa,
    contactDeflectionMm,
    contactMargin,
  };
}


// ---------------------------------------------------------------- brittle-resin Weibull transition fracture
// Cured photopolymer fails as a brittle solid: the probability that a transition survives a peak
// stress sigma follows a Weibull distribution P_s = exp(-(sigma / sigma_0)^m), with modulus
// m ~ 6-10 for cured resin. The peak stress at a pillar/arm/neck transition is K_t times the
// nominal section stress, so sharper transitions (higher K_t) lose survival odds as K_t^m.
export const DEFAULT_WEIBULL_MODULUS = 8;
/** Reference transition K_t: smooth seam-free flow-route circular arm (refined, ~2.3). */
export const REFERENCE_TRANSITION_KT = 2.3;
/** Sharp stepped circular pillar-to-arm transition baseline (~2.5-2.8). */
export const SHARP_STEP_TRANSITION_KT = 2.65;
/** Smooth flow-route circular arm transition (~2.2-2.4). */
export const FLOW_ROUTE_TRANSITION_KT = 2.3;

/**
 * Effective transition stress concentration for one contact.
 * - Explicit absolute K_t (contact.transitionKt or armSectionDirectional.transitionKt) is used
 *   when it is on the absolute scale (>= 1.8).
 * - Generated flow-route contacts carry a morph-slope proxy (~1.1-1.3); those map onto the
 *   flow-route reference, scaled by the elliptical vertical section gain (S_v ratio) and the
 *   morph K_t ratio.
 * - Contacts without any transition metadata (mesh-extracted or sharp stepped) use the sharp-step baseline.
 */
export function effectiveTransitionKt(contact) {
  if (!contact) return SHARP_STEP_TRANSITION_KT;
  const dir = contact.armSectionDirectional || contact.directionalArmSection || null;
  const explicit = Number(contact.transitionKt ?? (dir ? dir.transitionKt : NaN));
  if (Number.isFinite(explicit) && explicit >= 1.8) {
    // An absolute transition K_t still sees the vertical section-modulus gain of an elliptical arm.
    const svAbs = dir ? Math.max(0.5, Number(dir.stressMarginRatio ?? 1)) : 1;
    return explicit / svAbs;
  }
  if (dir && typeof dir === "object") {
    const ratio = Math.max(0.5, Number(dir.transitionKtRatio ?? 1));
    const sv = Math.max(0.5, Number(dir.stressMarginRatio ?? 1));
    return (FLOW_ROUTE_TRANSITION_KT * ratio) / sv;
  }
  if (contact.flowRouteRefined) return FLOW_ROUTE_TRANSITION_KT;
  return SHARP_STEP_TRANSITION_KT;
}

/** Weibull survival probability at utilization u = sigma_peak / strength. */
export function weibullSurvival(u, m = DEFAULT_WEIBULL_MODULUS) {
  if (!(u > 0)) return 1;
  return Math.exp(-Math.pow(u, m));
}

/** Median-normalized Weibull strength scatter factor (median 1) from a uniform draw u in (0, 1). */
export function weibullStrengthFactor(u, m = DEFAULT_WEIBULL_MODULUS) {
  const uu = Math.min(1 - 1e-12, Math.max(1e-12, Number(u)));
  return Math.pow(-Math.log(1 - uu), 1 / m) / Math.pow(Math.LN2, 1 / m);
}

/**
 * Summarize brittle transition-fracture risk for a contact list.
 * margins: optional per-contact nominal margin (strength / nominal stress); falls back to fallbackMargin.
 * Returns effectiveKt (load-weighted by inverse margin), weibullTransitionRisk (worst contact failure
 * probability), and meanTransitionRisk.
 */
export function summarizeTransitionFracture(contacts, margins = null, opts = {}) {
  const m = Math.max(1, Number(opts.weibullModulus ?? DEFAULT_WEIBULL_MODULUS));
  const ktRef = Math.max(0.5, Number(opts.referenceKt ?? REFERENCE_TRANSITION_KT));
  const fallback = Number(opts.fallbackMargin ?? 1);
  let worstRisk = 0, sumRisk = 0, n = 0, wSum = 0, ktW = 0, ktMax = 0;
  const list = contacts || [];
  for (let i = 0; i < list.length; i++) {
    const c = list[i];
    if (!c || c.kind === "blade") continue;
    const kt = effectiveTransitionKt(c);
    let mg = margins && margins[i] != null ? Number(margins[i]) : fallback;
    if (!Number.isFinite(mg) || mg <= 0) mg = fallback;
    mg = Math.min(mg, 99);
    const u = (kt / ktRef) / Math.max(mg, 0.02);
    const pf = 1 - weibullSurvival(u, m);
    worstRisk = Math.max(worstRisk, pf);
    sumRisk += pf;
    n++;
    const w = 1 / Math.max(mg, 0.02);
    wSum += w;
    ktW += w * kt;
    ktMax = Math.max(ktMax, kt);
  }
  return {
    weibullModulus: m,
    referenceKt: ktRef,
    effectiveKt: Number((wSum > 0 ? ktW / wSum : ktRef).toFixed(3)),
    maxKt: Number(ktMax.toFixed(3)),
    weibullTransitionRisk: Number(worstRisk.toFixed(5)),
    meanTransitionRisk: Number((n ? sumRisk / n : 0).toFixed(5)),
    contactsEvaluated: n,
  };
}
