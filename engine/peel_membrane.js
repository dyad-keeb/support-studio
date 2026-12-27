// peel_membrane.js — Stage 1: 2D Anisotropic Membrane Peel Solver
// Zero-dependency ES module using typed arrays (Web Worker + Node + WASM-ready layout).
// Always uses L_long, L_short, T_long, T_short, alpha = T_long / T_short (never x/y).

/**
 * Default Elegoo Saturn 4 Ultra 12K vat configuration (measured Dec 18, 2026 PT).
 * Nominal healthy tilting film: T_short = 0.40-0.65 N/mm (nom 0.52), alpha = 0.55-1.00 (nom 0.75).
 */
export const DEFAULT_S4U_VAT = Object.freeze({
  printer_id: "s4u",
  printer_name: "Elegoo Saturn 4 Ultra 12K",
  vat_type: "tilting", // "tilting" | "nontilting"
  L_long_mm: 233.0,
  L_short_mm: 142.0,
  lcd_long_mm: 218.88,
  lcd_short_mm: 122.88,
  wall_mm: 45.0,
  film_material: "PFA",
  film_thickness_mm: 0.127,
  T_short_N_per_mm: 0.52,
  alpha: 0.75, // T_long / T_short
  T_long_N_per_mm: 0.39,
  hinge_offset_mm: 4.0, // hinge axis behind +L_short/2 clamp
});

/**
 * Measured aged 113k-cycle Saturn 4 Ultra 12K film reading
 * from Film Tension Tuner community_dataset.json (s4u-factory-20261221-071548).
 */
export const AGED_S4U_113K_VAT = Object.freeze({
  ...DEFAULT_S4U_VAT,
  T_short_N_per_mm: 0.4215,
  T_long_N_per_mm: 0.4937,
  alpha: 1.1712,
  film_cycles: 113000,
});

/**
 * Normalize a vat/tension config from either Film Tension Tuner format or presets.js.
 */
export function normalizeVatConfig(raw = {}) {
  const L_long_mm = Number(raw.L_long_mm ?? raw.vat_window_L_long_mm ?? DEFAULT_S4U_VAT.L_long_mm);
  const L_short_mm = Number(raw.L_short_mm ?? raw.vat_window_L_short_mm ?? DEFAULT_S4U_VAT.L_short_mm);
  const lcd_long_mm = Number(raw.lcd_long_mm ?? Math.min(L_long_mm - 14.0, DEFAULT_S4U_VAT.lcd_long_mm));
  const lcd_short_mm = Number(raw.lcd_short_mm ?? Math.min(L_short_mm - 19.0, DEFAULT_S4U_VAT.lcd_short_mm));

  let T_short = Number(raw.T_short_N_per_mm ?? raw.T_short ?? DEFAULT_S4U_VAT.T_short_N_per_mm);
  let alpha = raw.alpha !== undefined ? Number(raw.alpha) : undefined;
  let T_long = raw.T_long_N_per_mm !== undefined
    ? Number(raw.T_long_N_per_mm)
    : (raw.T_long !== undefined ? Number(raw.T_long) : undefined);

  if (T_long === undefined && alpha !== undefined) {
    T_long = T_short * alpha;
  } else if (alpha === undefined && T_long !== undefined) {
    alpha = T_long / Math.max(T_short, 1e-6);
  } else if (T_long === undefined && alpha === undefined) {
    alpha = DEFAULT_S4U_VAT.alpha;
    T_long = T_short * alpha;
  }

  const kindRaw = String(raw.vat_type ?? raw.kind ?? DEFAULT_S4U_VAT.vat_type).toLowerCase();
  const vat_type = kindRaw.includes("non") ? "nontilting" : "tilting";

  return {
    printer_id: raw.printer_id ?? raw.id ?? DEFAULT_S4U_VAT.printer_id,
    printer_name: raw.printer_name ?? raw.name ?? DEFAULT_S4U_VAT.printer_name,
    vat_type,
    L_long_mm,
    L_short_mm,
    lcd_long_mm,
    lcd_short_mm,
    wall_mm: Number(raw.wall_mm ?? DEFAULT_S4U_VAT.wall_mm),
    film_material: raw.film_material ?? raw.film ?? DEFAULT_S4U_VAT.film_material,
    film_thickness_mm: Number(raw.film_thickness_mm ?? DEFAULT_S4U_VAT.film_thickness_mm),
    T_short_N_per_mm: T_short,
    T_long_N_per_mm: T_long,
    alpha,
    T_eff_N_per_mm: Math.sqrt(T_short * T_long),
    hinge_offset_mm: Number(raw.hinge_offset_mm ?? DEFAULT_S4U_VAT.hinge_offset_mm),
  };
}

// Node role flags in the membrane grid
export const ROLE_FREE = 0;
export const ROLE_TARGET_PART = 1;
export const ROLE_TARGET_SUPPORT = 2;
export const ROLE_NEIGHBOR = 3;

/**
 * Preallocate a reusable 2D anisotropic membrane grid on [-L_long/2, +L_long/2] x [-L_short/2, +L_short/2].
 * +short points toward the back of the vat (hinge side).
 */
export function createMembraneGrid(vatInput, gridStepMm = 3.0) {
  const vat = normalizeVatConfig(vatInput);
  const nLong = Math.max(19, Math.round(vat.L_long_mm / gridStepMm) + 1);
  const nShort = Math.max(13, Math.round(vat.L_short_mm / gridStepMm) + 1);
  const dLong = vat.L_long_mm / (nLong - 1);
  const dShort = vat.L_short_mm / (nShort - 1);
  const N = nLong * nShort;

  const coordLong = new Float32Array(nLong);
  for (let i = 0; i < nLong; i++) coordLong[i] = -0.5 * vat.L_long_mm + i * dLong;

  const coordShort = new Float32Array(nShort);
  for (let j = 0; j < nShort; j++) coordShort[j] = -0.5 * vat.L_short_mm + j * dShort;

  // Unit boundary drive w_bc(i, j):
  // - tilting: theta = 1 rad => w_bc = (v_hinge - v) in mm
  // - nontilting: lift = 1 mm => w_bc = 1.0
  const vHinge = 0.5 * vat.L_short_mm + vat.hinge_offset_mm;
  const wBoundary = new Float64Array(N);
  const isClamp = new Uint8Array(N);

  for (let j = 0; j < nShort; j++) {
    const v = coordShort[j];
    const wUnit = vat.vat_type === "tilting" ? (vHinge - v) : 1.0;
    for (let i = 0; i < nLong; i++) {
      const idx = j * nLong + i;
      wBoundary[idx] = wUnit;
      if (i === 0 || i === nLong - 1 || j === 0 || j === nShort - 1) {
        isClamp[idx] = 1;
      }
    }
  }

  return {
    vat,
    nLong,
    nShort,
    dLong,
    dShort,
    cellAreaMm2: dLong * dShort,
    N,
    coordLong,
    coordShort,
    vHinge,
    wBoundary,
    isClamp,
    // Reusable working buffers (zero allocation per layer)
    role: new Uint8Array(N),
    bonded: new Uint8Array(N),
    rowBonded: new Uint8Array(nShort),
    w: new Float64Array(N),
    G1: new Float64Array(N),
    nodalPeakForce: new Float32Array(N),
    nodalReleaseDrive: new Float32Array(N),
    nodalDeflectionAtPeak: new Float32Array(N),
    frontIdx: new Int32Array(N),
    frontDrive: new Float64Array(N),
  };
}

/**
 * Convert LCD front-left origin coordinates (lcdLong, lcdShort) to vat-centered (u, v).
 */
export function lcdToVatCoords(vat, lcdLong, lcdShort) {
  return [
    lcdLong - 0.5 * vat.lcd_long_mm,
    lcdShort - 0.5 * vat.lcd_short_mm,
  ];
}

/**
 * Reset grid roles before stamping a new layer.
 */
export function clearGridRoles(grid) {
  grid.role.fill(ROLE_FREE);
}

/**
 * Stamp a list of 2D points [{longMm, shortMm}] or flat Float32Array [u0, v0, u1, v1, ...]
 * onto the membrane grid with a given role (higher priority does not overwrite target part).
 */
export function stampPointsOnGrid(grid, coords, role, options = {}) {
  const { isLcdOrigin = false, radiusMm = 0.0 } = options;
  const { nLong, nShort, dLong, dShort, vat } = grid;
  const halfL = 0.5 * vat.L_long_mm;
  const halfS = 0.5 * vat.L_short_mm;
  const offL = isLcdOrigin ? 0.5 * vat.lcd_long_mm : 0.0;
  const offS = isLcdOrigin ? 0.5 * vat.lcd_short_mm : 0.0;
  const rLong = Math.ceil(radiusMm / dLong);
  const rShort = Math.ceil(radiusMm / dShort);
  const r2 = radiusMm * radiusMm;

  const isFlat = ArrayBuffer.isView(coords);
  const count = isFlat ? (coords.length >> 1) : coords.length;

  for (let k = 0; k < count; k++) {
    const u = (isFlat ? coords[2 * k] : coords[k][0]) - offL;
    const v = (isFlat ? coords[2 * k + 1] : coords[k][1]) - offS;
    const ic = Math.round((u + halfL) / dLong);
    const jc = Math.round((v + halfS) / dShort);

    if (rLong === 0 && rShort === 0) {
      if (ic > 0 && ic < nLong - 1 && jc > 0 && jc < nShort - 1) {
        const idx = jc * nLong + ic;
        if (role === ROLE_TARGET_PART || grid.role[idx] === ROLE_FREE) {
          grid.role[idx] = role;
        }
      }
    } else {
      const i0 = Math.max(1, ic - rLong);
      const i1 = Math.min(nLong - 2, ic + rLong);
      const j0 = Math.max(1, jc - rShort);
      const j1 = Math.min(nShort - 2, jc + rShort);
      for (let j = j0; j <= j1; j++) {
        const dv = grid.coordShort[j] - v;
        for (let i = i0; i <= i1; i++) {
          const du = grid.coordLong[i] - u;
          if (du * du + dv * dv <= r2 + 1e-6) {
            const idx = j * nLong + i;
            if (role === ROLE_TARGET_PART || grid.role[idx] === ROLE_FREE) {
              grid.role[idx] = role;
            }
          }
        }
      }
    }
  }
}

/**
 * Stamp a raster mask (Uint8Array of size maskLong x maskShort) covering an arbitrary
 * bounding box in vat or LCD coordinates onto the membrane grid.
 */
export function stampMaskOnGrid(grid, mask, maskNLong, maskNShort, bounds, role, isLcdOrigin = false) {
  const { nLong, nShort, dLong, dShort, vat } = grid;
  const offL = isLcdOrigin ? 0.5 * vat.lcd_long_mm : 0.0;
  const offS = isLcdOrigin ? 0.5 * vat.lcd_short_mm : 0.0;
  const uMin = bounds.longMin - offL;
  const uMax = bounds.longMax - offL;
  const vMin = bounds.shortMin - offS;
  const vMax = bounds.shortMax - offS;
  const halfL = 0.5 * vat.L_long_mm;
  const halfS = 0.5 * vat.L_short_mm;

  const duMask = (uMax - uMin) / Math.max(1, maskNLong);
  const dvMask = (vMax - vMin) / Math.max(1, maskNShort);

  for (let mj = 0; mj < maskNShort; mj++) {
    const v = vMin + (mj + 0.5) * dvMask;
    const j = Math.round((v + halfS) / dShort);
    if (j <= 0 || j >= nShort - 1) continue;
    const rowOff = mj * maskNLong;
    for (let mi = 0; mi < maskNLong; mi++) {
      if (!mask[rowOff + mi]) continue;
      const u = uMin + (mi + 0.5) * duMask;
      const i = Math.round((u + halfL) / dLong);
      if (i <= 0 || i >= nLong - 1) continue;
      const idx = j * nLong + i;
      if (role === ROLE_TARGET_PART || grid.role[idx] === ROLE_FREE) {
        grid.role[idx] = role;
      }
    }
  }
}

/**
 * Red-Black SOR solver for the linear anisotropic membrane PDE:
 *   T_long * d2w/du2 + T_short * d2w/dv2 = 0  on free interior nodes
 *   w = wBoundary on clamped edges, w = 0 on bonded nodes.
 */
function solveAnisotropicMembraneUnit(grid, maxIter, tol, omega, skipInit = false) {
  const { nLong, nShort, dLong, dShort, vat, bonded, isClamp, w, wBoundary } = grid;
  const cLong = vat.T_long_N_per_mm / (dLong * dLong);
  const cShort = vat.T_short_N_per_mm / (dShort * dShort);
  const invDiag = 1.0 / (2.0 * (cLong + cShort));
  const aL = omega * cLong * invDiag;
  const aS = omega * cShort * invDiag;
  const oneMinusOmega = 1.0 - omega;
  const jEnd = nShort - 1;
  const iEnd = nLong - 1;
  const rowBonded = grid.rowBonded || (grid.rowBonded = new Uint8Array(nShort));

  if (!skipInit) {
    // Enforce Dirichlet boundary & bonded conditions, and flag rows containing bonded nodes
    for (let j = 0; j < nShort; j++) {
      const row = j * nLong;
      let hasB = 0;
      for (let i = 0; i < nLong; i++) {
        const idx = row + i;
        if (isClamp[idx]) w[idx] = wBoundary[idx];
        else if (bonded[idx]) { w[idx] = 0.0; if (i > 0 && i < iEnd) hasB = 1; }
      }
      rowBonded[j] = hasB;
    }
  }

  let iter = 0;
  for (; iter < maxIter; iter++) {
    let maxDiff = 0.0;
    for (let color = 0; color < 2; color++) {
      for (let j = 1; j < jEnd; j++) {
        const row = j * nLong;
        let idx = row + 1 + ((j + color) & 1);
        const end = row + iEnd;
        if (!rowBonded[j]) {
          for (; idx < end; idx += 2) {
            const cur = w[idx];
            const next = oneMinusOmega * cur + aL * (w[idx - 1] + w[idx + 1]) + aS * (w[idx - nLong] + w[idx + nLong]);
            const d = next - cur;
            if (d > maxDiff) maxDiff = d;
            else if (-d > maxDiff) maxDiff = -d;
            w[idx] = next;
          }
        } else {
          for (; idx < end; idx += 2) {
            if (bonded[idx]) continue;
            const cur = w[idx];
            const next = oneMinusOmega * cur + aL * (w[idx - 1] + w[idx + 1]) + aS * (w[idx - nLong] + w[idx + nLong]);
            const d = next - cur;
            if (d > maxDiff) maxDiff = d;
            else if (-d > maxDiff) maxDiff = -d;
            w[idx] = next;
          }
        }
      }
    }
    if (maxDiff < tol) break;
  }
  return iter + 1;
}

/**
 * Run Stage 1: progressive quasi-static Kendall debond on the current stamped grid.
 *
 * Options:
 * - adhesionToughnessNPerMm (Gamma, N/mm): default 0.0028 -> q = sqrt(2*Gamma*T_eff) ~ 0.05 N/mm
 * - partAreaMm2, partPerimeterMm: exact slice area/perimeter for Stefan suction calculation
 * - maxSteps: maximum debond event steps (default 28)
 * - releaseBand: relative drive band for simultaneous front release (default 1.06 = 6%)
 */
export function solveMembranePeel(grid, options = {}) {
  const {
    adhesionToughnessNPerMm = 0.0028,
    partAreaMm2 = 0,
    partPerimeterMm = 0,
    viscosityPaS = 0.35, // Siraya Tech Blu Tough ~350 cP at room temp
    peelSpeedMmPerS = 2.0,
    residualGapMm = 0.05,
    cavitationCapMpa = 0.10,
    maxSteps = 28,
    releaseBand = 1.06,
  } = options;

  const {
    vat, nLong, nShort, dLong, dShort, cellAreaMm2, N,
    coordLong, coordShort, role, bonded, w, wBoundary,
    nodalPeakForce, nodalReleaseDrive, nodalDeflectionAtPeak,
    frontIdx, frontDrive,
  } = grid;

  const T_long = vat.T_long_N_per_mm;
  const T_short = vat.T_short_N_per_mm;
  const T_eff = vat.T_eff_N_per_mm;
  const phiC = Math.sqrt((2.0 * adhesionToughnessNPerMm) / Math.max(T_eff, 1e-6));
  const qChar = Math.sqrt(2.0 * adhesionToughnessNPerMm * T_eff); // N/mm

  const invDLong2 = 1.0 / (dLong * dLong);
  const invDShort2 = 1.0 / (dShort * dShort);
  const cLong = T_long * invDLong2;
  const cShort = T_short * invDShort2;

  // Optimal SOR relaxation factor for 2D elliptic grid
  const rhoJacobi = (
    cLong * Math.cos(Math.PI / (nLong - 1)) +
    cShort * Math.cos(Math.PI / (nShort - 1))
  ) / (cLong + cShort);
  const omega = Math.min(1.88, 2.0 / (1.0 + Math.sqrt(Math.max(1e-6, 1.0 - rhoJacobi * rhoJacobi))));

  // Initialize bonded mask, counts, and centroid of target part
  let totalTargetPart = 0;
  let totalTargetSupport = 0;
  let totalTarget = 0;
  let totalBonded = 0;
  let sumU = 0.0;
  let sumV = 0.0;

  nodalPeakForce.fill(0);
  nodalReleaseDrive.fill(0);
  nodalDeflectionAtPeak.fill(0);

  for (let j = 0; j < nShort; j++) {
    const v = coordShort[j];
    const row = j * nLong;
    for (let i = 0; i < nLong; i++) {
      const idx = row + i;
      const r = role[idx];
      if (r !== ROLE_FREE && !grid.isClamp[idx]) {
        bonded[idx] = 1;
        totalBonded++;
        if (r === ROLE_TARGET_PART) {
          totalTargetPart++;
          totalTarget++;
          sumU += coordLong[i];
          sumV += v;
        } else if (r === ROLE_TARGET_SUPPORT) {
          totalTargetSupport++;
          totalTarget++;
        }
        w[idx] = 0.0;
      } else {
        bonded[idx] = 0;
        // Linear warm start from boundary (or caller-provided previous converged step-0 field)
        w[idx] = options.warmStartW ? options.warmStartW[idx] : (wBoundary[idx] * 0.5);
      }
    }
  }

  if (totalTarget === 0) {
    return {
      empty: true,
      peakTotalForceN: 0,
      peakPartForceN: 0,
      peakSupportForceN: 0,
      partShareAtPeak: 0,
      thetaOnsetRad: 0,
      thetaHalfRad: 0,
      thetaCompleteRad: 0,
      thetaPeakRad: 0,
      thetaHalfOverPhiC: 0,
      snapDropFraction: 0,
      snapEnergyFactor: 0,
      peakMomentLongNmm: 0,
      peakMomentShortNmm: 0,
      peakLateralForceN: 0,
      suctionForceN: 0,
      suctionPressureMpa: 0,
      phiC,
      qChar,
      centroidLongMm: 0,
      centroidShortMm: 0,
      stepsRun: 0,
    };
  }

  const centroidDenom = totalTargetPart > 0 ? totalTargetPart : totalTarget;
  const centroidLongMm = sumU / centroidDenom;
  const centroidShortMm = sumV / centroidDenom;

  // Tracking metrics across progressive debond
  let peakTotalForceN = 0.0;
  let peakPartForceN = 0.0;
  let peakSupportForceN = 0.0;
  let partShareAtPeak = 0.0;
  let thetaPeakRad = 0.0;
  let peakMomentLongNmm = 0.0;
  let peakMomentShortNmm = 0.0;
  let peakLateralForceN = 0.0;

  let thetaOnsetRad = -1.0;
  let thetaHalfRad = -1.0;
  let thetaCompleteRad = 0.0;
  let snapDropFraction = 0.0;
  let targetRemaining = totalTarget;
  let partRemaining = totalTargetPart;
  let stepsRun = 0;

  // Compact list of interior bonded nodes (shrunk as nodes debond) so front/force passes stay O(bonded)
  const bondedList = grid._bondedList || (grid._bondedList = new Int32Array(N));
  const bondedRowCount = grid._bondedRowCount || (grid._bondedRowCount = new Int32Array(nShort));
  bondedRowCount.fill(0);
  let nBondedInterior = 0;
  for (let j = 1; j < nShort - 1; j++) {
    const row = j * nLong;
    let cnt = 0;
    for (let i = 1; i < nLong - 1; i++) {
      const idx = row + i;
      if (bonded[idx]) {
        bondedList[nBondedInterior++] = idx;
        cnt++;
      }
    }
    bondedRowCount[j] = cnt;
  }
  const invDLong = 1.0 / dLong;
  const invDShort = 1.0 / dShort;

  // Quasi-static progressive release loop
  for (let step = 0; step < maxSteps && totalBonded > 0 && targetRemaining > 0; step++) {
    stepsRun++;
    const maxIt = step === 0 ? 120 : 28;
    const tol = step === 0 ? 1e-4 : 3e-4;
    solveAnisotropicMembraneUnit(grid, maxIt, tol, omega, step > 0);
    if (step === 0 && options.saveStep0W) {
      options.saveStep0W.set(w);
    }

    // Find peel-front nodes (bonded nodes with at least one free neighbor)
    // and compute their unit-drive energy release rate G1 = 0.5 * (T_long*(dw/du)^2 + T_short*(dw/dv)^2).
    let nFront = 0;
    let minDrive = Infinity;

    for (let b = 0; b < nBondedInterior; b++) {
      const idx = bondedList[b];
      if (!bonded[idx]) continue;

      if (bonded[idx - 1] && bonded[idx + 1] && bonded[idx - nLong] && bonded[idx + nLong]) continue;

      const wL = w[idx - 1];
      const wR = w[idx + 1];
      const wD = w[idx - nLong];
      const wU = w[idx + nLong];

      // One-sided maximum slopes on the free sides give true peel-front slope
      const su = (Math.abs(wL) > Math.abs(wR) ? Math.abs(wL) : Math.abs(wR)) * invDLong;
      const sv = (Math.abs(wD) > Math.abs(wU) ? Math.abs(wD) : Math.abs(wU)) * invDShort;
      const g1 = 0.5 * (T_long * su * su + T_short * sv * sv);
      if (g1 > 1e-14) {
        const drive = Math.sqrt(adhesionToughnessNPerMm / g1);
        frontIdx[nFront] = idx;
        frontDrive[nFront] = drive;
        nFront++;
        if (drive < minDrive) minDrive = drive;
      }
    }

    if (nFront === 0 || !Number.isFinite(minDrive)) break;

    const currentDrive = minDrive;
    if (thetaOnsetRad < 0) thetaOnsetRad = currentDrive;

    // Compute reaction forces on all currently bonded target nodes at currentDrive
    let stepTargetPartF = 0.0;
    let stepTargetSupF = 0.0;
    let stepMomentLong = 0.0;  // about long axis: sum(Fz * (v - vc))
    let stepMomentShort = 0.0; // about short axis: sum(Fz * (u - uc))
    let stepLatF = 0.0;

    for (let b = 0; b < nBondedInterior; b++) {
      const idx = bondedList[b];
      if (!bonded[idx]) continue;
      const r = role[idx];
      if (r !== ROLE_TARGET_PART && r !== ROLE_TARGET_SUPPORT) continue;

      const wL = w[idx - 1];
      const wR = w[idx + 1];
      const wD = w[idx - nLong];
      const wU = w[idx + nLong];
      const lap = cLong * (wL + wR) + cShort * (wD + wU);
      if (lap <= 0) continue;
      const fz = cellAreaMm2 * currentDrive * lap;

      if (r === ROLE_TARGET_PART) {
        if (fz > nodalPeakForce[idx]) nodalPeakForce[idx] = fz;
        stepTargetPartF += fz;
        const j = (idx / nLong) | 0;
        const i = idx - j * nLong;
        stepMomentLong += fz * (coordShort[j] - centroidShortMm);
        stepMomentShort += fz * (coordLong[i] - centroidLongMm);
      } else {
        stepTargetSupF += fz;
      }

      // In-plane lateral tenting force ~ 0.5 * T_eff * phi^2 * ds ~ Fz * 0.5 * phi
      const su = (Math.abs(wL) > Math.abs(wR) ? Math.abs(wL) : Math.abs(wR)) * invDLong;
      const sv = (Math.abs(wD) > Math.abs(wU) ? Math.abs(wD) : Math.abs(wU)) * invDShort;
      const phi = currentDrive * Math.hypot(su, sv);
      stepLatF += fz * Math.min(0.35, 0.5 * phi);
    }

    const stepTotalF = stepTargetPartF + stepTargetSupF;
    if (stepTargetPartF > peakPartForceN) peakPartForceN = stepTargetPartF;
    if (stepTargetSupF > peakSupportForceN) peakSupportForceN = stepTargetSupF;

    if (stepTotalF > peakTotalForceN) {
      peakTotalForceN = stepTotalF;
      partShareAtPeak = stepTotalF > 1e-9 ? (stepTargetPartF / stepTotalF) : 0.0;
      thetaPeakRad = currentDrive;
      peakMomentLongNmm = stepMomentLong;
      peakMomentShortNmm = stepMomentShort;
      peakLateralForceN = stepLatF;
      if (options.includeFields !== false) {
        for (let k = 0; k < N; k++) {
          nodalDeflectionAtPeak[k] = w[k] * currentDrive;
        }
      }
    }

    // Release front nodes within releaseBand * minDrive (captures snap-release avalanches)
    const threshold = currentDrive * releaseBand;
    let releasedTargetThisStep = 0;
    for (let k = 0; k < nFront; k++) {
      if (frontDrive[k] <= threshold) {
        const idx = frontIdx[k];
        if (bonded[idx]) {
          bonded[idx] = 0;
          totalBonded--;
          const rj = (idx / nLong) | 0;
          if (--bondedRowCount[rj] <= 0 && grid.rowBonded) grid.rowBonded[rj] = 0;
          nodalReleaseDrive[idx] = currentDrive;
          const r = role[idx];
          if (r === ROLE_TARGET_PART) {
            partRemaining--;
            targetRemaining--;
            releasedTargetThisStep++;
          } else if (r === ROLE_TARGET_SUPPORT) {
            targetRemaining--;
            releasedTargetThisStep++;
          }
        }
      }
    }

    const dropFrac = releasedTargetThisStep / Math.max(1, totalTarget);
    if (dropFrac > snapDropFraction) snapDropFraction = dropFrac;

    if (thetaHalfRad < 0 && (totalTargetPart > 0 ? partRemaining <= 0.5 * totalTargetPart : targetRemaining <= 0.5 * totalTarget)) {
      thetaHalfRad = currentDrive;
    }
    thetaCompleteRad = currentDrive;
  }

  if (thetaOnsetRad < 0) thetaOnsetRad = 0;
  if (thetaHalfRad < 0) thetaHalfRad = thetaCompleteRad;

  // Bounded Stefan hydraulic wedge / suction contribution
  // Hydraulic radius Rh = 2 * A / P (small for thin walls, large for solid flat pancakes)
  const effectiveArea = partAreaMm2 > 0 ? partAreaMm2 : totalTargetPart * cellAreaMm2;
  const effectivePerim = partPerimeterMm > 0 ? partPerimeterMm : Math.max(4.0 * Math.sqrt(Math.max(effectiveArea, 1)), 1.0);
  const hydraulicRadiusMm = Math.min(25.0, (2.0 * effectiveArea) / Math.max(effectivePerim, 1.0));
  // Stefan pressure p = 3 * eta * v * Rh^2 / (2 * h^3), capped at cavitation (~0.10 MPa)
  // Convert Pa*s * mm/s * mm^2 / mm^3 = Pa -> * 1e-6 for MPa
  const rawStefanMpa = (1.5 * viscosityPaS * peelSpeedMmPerS * hydraulicRadiusMm * hydraulicRadiusMm) /
    Math.pow(Math.max(residualGapMm, 0.02), 3) * 1e-6;
  // Tilting vat peels progressively so only the active peel-wedge fraction feels suction
  const tiltWedgeFactor = vat.vat_type === "tilting" ? 0.12 : 0.45;
  const suctionPressureMpa = Math.min(cavitationCapMpa, rawStefanMpa * tiltWedgeFactor);
  const suctionForceN = suctionPressureMpa * effectiveArea;

  // Dimensionless release delay & snap severity
  // For tilting: thetaHalf / phiC (reference_sim showed ~0.19-0.22 for D45 centered FAIL vs ~0.08-0.10 for rotated off-center PASS)
  // For nontilting: normalize lift by phiC * (L_short / 2)
  const driveNorm = vat.vat_type === "tilting"
    ? Math.max(phiC, 1e-6)
    : Math.max(phiC * 0.5 * vat.L_short_mm, 1e-6);
  const thetaHalfOverPhiC = thetaHalfRad / driveNorm;
  const thetaCompleteOverPhiC = thetaCompleteRad / driveNorm;

  // Snap energy factor: combines delayed release tilt (stored elastic energy scales ~ theta^2)
  // with snap-release drop fraction and part-surface force concentration
  const snapEnergyFactor = thetaHalfOverPhiC * (1.0 + 1.5 * snapDropFraction);

  return {
    empty: false,
    peakTotalForceN,
    peakPartForceN,
    peakSupportForceN,
    partShareAtPeak,
    thetaOnsetRad,
    thetaHalfRad,
    thetaCompleteRad,
    thetaPeakRad,
    thetaHalfOverPhiC,
    thetaCompleteOverPhiC,
    snapDropFraction,
    snapEnergyFactor,
    peakMomentLongNmm,
    peakMomentShortNmm,
    peakLateralForceN,
    suctionForceN,
    suctionPressureMpa,
    hydraulicRadiusMm,
    phiC,
    qChar,
    centroidLongMm,
    centroidShortMm,
    bondedTargetPartNodes: totalTargetPart,
    bondedTargetSupportNodes: totalTargetSupport,
    stepsRun,
  };
}
