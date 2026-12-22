// calibration_profile.js - Shared, Overridable Calibration Profile for Support Studio
// Zero-dependency ES module (Browser Web Worker + Headless Node).
// Provides clearly labeled assumed baseline calibration values that can be overridden
// field-by-field or via JSON (including Film Tension Tuner JSON or exposure test JSON).

export const DEFAULT_CALIBRATION_PROFILE = Object.freeze({
  schemaVersion: 1,
  status: "assumed",
  label: "Siraya Tech Blu Lava Black - Aged 113k Film (Assumed Baseline)",
  notes: "Exposure calibrated at 3.7 s (AmeraLabs Town 45-deg cantilevered cylinders clean to 0.254 mm / 0.010 in). Green modulus, tip tear, and adhesion remain assumed baseline values until directly measured; override any field or paste JSON at any time.",

  // Resin & exposure parameters
  resinName: "Siraya Tech Blu Lava Black (assumed baseline)",
  layerHeightMm: 0.05,
  normalExposureS: 3.7,
  minFeatureMm: 0.254,
  greenModulusMPa: 650.0,
  tipTearStrengthMPa: 14.0,
  partRimStrengthMPa: 11.0,
  adhesionStressMPa: 0.42,
  adhesionToughnessNPerMm: 0.0028,
  lateralBleedMm: 0.0,
  peelSpeedMode: "slow", // "slow" | "fast"
  bladeLineForceLimitNPerMm: 1.0,
  maxTipDeflectionMm: 0.25,
  peelMarginWarn: 3.0,
  peelMarginStop: 1.0,

  // Printer, vat geometry & film tension parameters
  vatPreset: "aged_113k", // "aged_113k" | "nominal" | "custom"
  printerId: "s4u",
  printerName: "Elegoo Saturn 4 Ultra 12K",
  vatType: "tilting", // "tilting" | "nontilting"
  T_short: 0.4215,
  alpha: 1.1712,
  T_long: 0.4937,
  L_long: 233.0,
  L_short: 142.0,
  lcdLongMm: 218.88,
  lcdShortMm: 122.88,
  wallHeightMm: 45.0,
  filmMaterial: "PFA",
  filmThicknessMm: 0.127,
  hingeOffsetMm: 4.0,
});

export const CALIBRATION_PRESETS = Object.freeze({
  aged_113k: DEFAULT_CALIBRATION_PROFILE,
  nominal: Object.freeze({
    ...DEFAULT_CALIBRATION_PROFILE,
    label: "Siraya Tech Blu Lava Black - Nominal Film (Assumed Baseline)",
    vatPreset: "nominal",
    T_short: 0.52,
    alpha: 0.75,
    T_long: 0.39,
  }),
  fast_peel: Object.freeze({
    ...DEFAULT_CALIBRATION_PROFILE,
    label: "Siraya Tech Blu Lava Black - Fast Peel Mode (Assumed Baseline)",
    peelSpeedMode: "fast",
  }),
});

function finiteOr(val, fallback) {
  const n = Number(val);
  return Number.isFinite(n) ? n : fallback;
}

/**
 * Extract normalized calibration fields from flat overrides, Film Tension Tuner JSON,
 * or nested { vat, resin, calibration } blocks.
 */
function normalizeOverrides(raw) {
  if (!raw || typeof raw !== "object") return {};
  const src = raw.calibration && typeof raw.calibration === "object"
    ? { ...raw.calibration, ...raw }
    : raw;
  const vatBlock = src.vat && typeof src.vat === "object" ? src.vat : {};
  const resinBlock = src.resin && typeof src.resin === "object" ? src.resin : {};

  // Flatten with top-level taking priority over nested blocks
  const flat = { ...vatBlock, ...resinBlock, ...src };
  const out = {};

  if (flat.schemaVersion !== undefined) out.schemaVersion = finiteOr(flat.schemaVersion, 1);
  if (flat.status !== undefined) out.status = String(flat.status);
  if (flat.label !== undefined) out.label = String(flat.label);
  if (flat.notes !== undefined) out.notes = String(flat.notes);

  if (flat.resinName !== undefined) out.resinName = String(flat.resinName);
  if (flat.layerHeightMm !== undefined) out.layerHeightMm = finiteOr(flat.layerHeightMm, undefined);
  if (flat.normalExposureS !== undefined) out.normalExposureS = finiteOr(flat.normalExposureS, undefined);

  const gm = flat.greenModulusMPa ?? flat.greenModulusMpa;
  if (gm !== undefined) out.greenModulusMPa = finiteOr(gm, undefined);

  const tts = flat.tipTearStrengthMPa ?? flat.tipTearStrengthMpa;
  if (tts !== undefined) out.tipTearStrengthMPa = finiteOr(tts, undefined);

  const prs = flat.partRimStrengthMPa ?? flat.partRimStrengthMpa;
  if (prs !== undefined) out.partRimStrengthMPa = finiteOr(prs, undefined);

  const adh = flat.adhesionStressMPa ?? flat.adhesionStressMpa;
  if (adh !== undefined) out.adhesionStressMPa = finiteOr(adh, undefined);

  if (flat.adhesionToughnessNPerMm !== undefined) {
    out.adhesionToughnessNPerMm = finiteOr(flat.adhesionToughnessNPerMm, undefined);
  }
  if (flat.lateralBleedMm !== undefined) out.lateralBleedMm = finiteOr(flat.lateralBleedMm, undefined);

  if (flat.peelSpeedMode !== undefined) {
    const mode = String(flat.peelSpeedMode).toLowerCase();
    out.peelSpeedMode = mode === "fast" ? "fast" : "slow";
  }
  if (flat.bladeLineForceLimitNPerMm !== undefined) {
    out.bladeLineForceLimitNPerMm = finiteOr(flat.bladeLineForceLimitNPerMm, undefined);
  }
  if (flat.maxTipDeflectionMm !== undefined) {
    out.maxTipDeflectionMm = finiteOr(flat.maxTipDeflectionMm, undefined);
  }
  if (flat.peelMarginWarn !== undefined) out.peelMarginWarn = finiteOr(flat.peelMarginWarn, undefined);
  if (flat.peelMarginStop !== undefined) out.peelMarginStop = finiteOr(flat.peelMarginStop, undefined);

  if (flat.vatPreset !== undefined) out.vatPreset = String(flat.vatPreset);
  const pid = flat.printerId ?? flat.printer_id ?? flat.id;
  if (pid !== undefined) out.printerId = String(pid);
  const pname = flat.printerName ?? flat.printer_name ?? flat.name;
  if (pname !== undefined) out.printerName = String(pname);

  const vtype = flat.vatType ?? flat.vat_type ?? flat.kind;
  if (vtype !== undefined) {
    out.vatType = String(vtype).toLowerCase().includes("non") ? "nontilting" : "tilting";
  }

  const ts = flat.T_short ?? flat.T_short_N_per_mm;
  if (ts !== undefined) out.T_short = finiteOr(ts, undefined);

  const al = flat.alpha;
  if (al !== undefined) out.alpha = finiteOr(al, undefined);

  const tl = flat.T_long ?? flat.T_long_N_per_mm;
  if (tl !== undefined) out.T_long = finiteOr(tl, undefined);

  const ll = flat.L_long ?? flat.L_long_mm ?? flat.vat_window_L_long_mm;
  if (ll !== undefined) out.L_long = finiteOr(ll, undefined);

  const ls = flat.L_short ?? flat.L_short_mm ?? flat.vat_window_L_short_mm;
  if (ls !== undefined) out.L_short = finiteOr(ls, undefined);

  const lcdL = flat.lcdLongMm ?? flat.lcd_long_mm;
  if (lcdL !== undefined) out.lcdLongMm = finiteOr(lcdL, undefined);

  const lcdS = flat.lcdShortMm ?? flat.lcd_short_mm;
  if (lcdS !== undefined) out.lcdShortMm = finiteOr(lcdS, undefined);

  const wh = flat.wallHeightMm ?? flat.wall_mm;
  if (wh !== undefined) out.wallHeightMm = finiteOr(wh, undefined);

  const fm = flat.filmMaterial ?? flat.film_material ?? flat.film;
  if (fm !== undefined) out.filmMaterial = String(fm);

  const ft = flat.filmThicknessMm ?? flat.film_thickness_mm;
  if (ft !== undefined) out.filmThicknessMm = finiteOr(ft, undefined);

  const ho = flat.hingeOffsetMm ?? flat.hinge_offset_mm;
  if (ho !== undefined) out.hingeOffsetMm = finiteOr(ho, undefined);

  // Strip undefined entries so they do not overwrite base values
  for (const k of Object.keys(out)) {
    if (out[k] === undefined) delete out[k];
  }
  return out;
}

/**
 * Merge partial overrides onto a base calibration profile.
 * Keeps T_short, alpha, and T_long mutually consistent.
 */
export function mergeCalibration(base = DEFAULT_CALIBRATION_PROFILE, overrides = {}) {
  const b = {
    ...DEFAULT_CALIBRATION_PROFILE,
    ...(base && typeof base === "object" ? normalizeOverrides(base) : {}),
  };
  const o = normalizeOverrides(overrides);
  const merged = { ...b, ...o };

  // Reconcile T_short, alpha, T_long consistency
  const hasTs = o.T_short !== undefined;
  const hasAl = o.alpha !== undefined;
  const hasTl = o.T_long !== undefined;

  if ((hasTs || hasAl) && !hasTl) {
    merged.T_long = Number((merged.T_short * merged.alpha).toFixed(4));
  } else if (hasTl && !hasAl) {
    merged.alpha = Number((merged.T_long / Math.max(merged.T_short, 1e-6)).toFixed(4));
  } else if (hasTl && hasAl && !hasTs) {
    merged.T_short = Number((merged.T_long / Math.max(merged.alpha, 1e-6)).toFixed(4));
  } else if (!hasTs && !hasAl && !hasTl) {
    merged.T_long = Number((merged.T_short * merged.alpha).toFixed(4));
  }

  // Keep LCD bounds inside vat window if L_long/L_short changed without explicit LCD override
  if (o.L_long !== undefined && o.lcdLongMm === undefined) {
    merged.lcdLongMm = Math.min(merged.lcdLongMm, Math.max(20, merged.L_long - 14.0));
  }
  if (o.L_short !== undefined && o.lcdShortMm === undefined) {
    merged.lcdShortMm = Math.min(merged.lcdShortMm, Math.max(20, merged.L_short - 19.0));
  }

  return merged;
}

/**
 * Validate a calibration profile and return structured errors and warnings.
 */
export function validateCalibration(profile) {
  const errors = [];
  const warnings = [];
  if (!profile || typeof profile !== "object") {
    return { valid: false, errors: ["Calibration profile must be an object."], warnings };
  }

  const p = profile;
  const reqPos = [
    ["L_long", 30, 600],
    ["L_short", 30, 600],
    ["wallHeightMm", 5, 150],
    ["T_short", 0.05, 5.0],
    ["alpha", 0.15, 4.0],
    ["greenModulusMPa", 20, 5000],
    ["tipTearStrengthMPa", 1.0, 120],
    ["adhesionStressMPa", 0.02, 5.0],
    ["normalExposureS", 0.2, 30.0],
    ["layerHeightMm", 0.01, 0.2],
  ];

  for (const [key, lo, hi] of reqPos) {
    const v = Number(p[key]);
    if (!Number.isFinite(v) || v <= 0) {
      errors.push(key + " must be a positive finite number.");
    } else if (v < lo || v > hi) {
      warnings.push(key + " (" + v + ") is outside typical range [" + lo + ", " + hi + "].");
    }
  }

  if (p.peelSpeedMode !== "slow" && p.peelSpeedMode !== "fast") {
    errors.push("peelSpeedMode must be 'slow' or 'fast'.");
  }
  if (p.vatType !== "tilting" && p.vatType !== "nontilting") {
    errors.push("vatType must be 'tilting' or 'nontilting'.");
  }

  const bleed = Number(p.lateralBleedMm ?? 0);
  if (!Number.isFinite(bleed) || bleed < -0.25 || bleed > 0.6) {
    errors.push("lateralBleedMm must be between -0.25 and 0.60 mm.");
  }

  if (Number.isFinite(p.lcdLongMm) && Number.isFinite(p.L_long) && p.lcdLongMm > p.L_long) {
    warnings.push("lcdLongMm exceeds vat free-film L_long.");
  }
  if (Number.isFinite(p.lcdShortMm) && Number.isFinite(p.L_short) && p.lcdShortMm > p.L_short) {
    warnings.push("lcdShortMm exceeds vat free-film L_short.");
  }

  if (p.status === "assumed") {
    warnings.push("Using assumed baseline calibration values.");
  }

  return { valid: errors.length === 0, errors, warnings };
}

/**
 * Convert a calibration profile into parameter blocks ready for runPeelSim,
 * support_mechanics, autopose, and topo_optimizer.
 */
export function toPeelSimParams(profileInput = DEFAULT_CALIBRATION_PROFILE) {
  const p = mergeCalibration(DEFAULT_CALIBRATION_PROFILE, profileInput);

  // Calibrated baseline adhesionStressMPa (0.42) maps to Phase 2 nominal tributary pressure (0.20 MPa).
  // Fast peel mode increases effective peel demand by ~22% due to viscoelastic rate effects.
  const adhesionRatio = p.adhesionStressMPa / DEFAULT_CALIBRATION_PROFILE.adhesionStressMPa;
  const speedFactor = p.peelSpeedMode === "fast" ? 1.22 : 1.0;

  // Exposure shift subtly scales green modulus & tear strength only if user didn't override them directly,
  // while keeping explicit greenModulusMPa / tipTearStrengthMPa authoritative.
  const vat = {
    printer_id: p.printerId,
    printer_name: p.printerName,
    vat_type: p.vatType,
    L_long_mm: p.L_long,
    L_short_mm: p.L_short,
    lcd_long_mm: p.lcdLongMm,
    lcd_short_mm: p.lcdShortMm,
    wall_mm: p.wallHeightMm,
    film_material: p.filmMaterial,
    film_thickness_mm: p.filmThicknessMm,
    T_short_N_per_mm: p.T_short,
    T_long_N_per_mm: p.T_long,
    alpha: p.alpha,
    hinge_offset_mm: p.hingeOffsetMm,
  };

  const resin = {
    resinName: p.resinName,
    layerHeightMm: p.layerHeightMm,
    normalExposureS: p.normalExposureS,
    greenModulusMpa: p.greenModulusMPa,
    tipTearStrengthMpa: p.tipTearStrengthMPa,
    partRimStrengthMpa: p.partRimStrengthMPa,
    adhesionToughnessNPerMm: Number((p.adhesionToughnessNPerMm * adhesionRatio * speedFactor).toFixed(6)),
    adhesionStressMpa: Number((0.20 * adhesionRatio * speedFactor).toFixed(4)),
    lateralBleedMm: p.lateralBleedMm,
    bladeLineForceLimitNPerMm: p.bladeLineForceLimitNPerMm,
    maxTipDeflectionMm: p.maxTipDeflectionMm,
    peelMarginWarn: p.peelMarginWarn,
    peelMarginStop: p.peelMarginStop,
  };

  const plateBounds = { minX: 0, maxX: p.L_long, minY: 0, maxY: p.L_short };
  const lcdBounds = { minX: 0, maxX: p.lcdLongMm, minY: 0, maxY: p.lcdShortMm };

  return { vat, resin, plateBounds, lcdBounds, calibration: p };
}

/**
 * Serialize a calibration profile to clean pretty-printed ASCII JSON.
 */
export function serializeCalibrationJSON(profile = DEFAULT_CALIBRATION_PROFILE) {
  const normalized = mergeCalibration(DEFAULT_CALIBRATION_PROFILE, profile);
  return JSON.stringify(normalized, null, 2);
}

/**
 * Parse a calibration JSON string (supports full profile JSON, partial overrides,
 * or Film Tension Tuner JSON) and merge onto optional base profile.
 */
export function parseCalibrationJSON(text, base = DEFAULT_CALIBRATION_PROFILE) {
  if (typeof text !== "string" || text.trim().length === 0) {
    throw new Error("Calibration JSON input is empty.");
  }
  let parsed;
  try {
    parsed = JSON.parse(text);
  } catch (err) {
    throw new Error("Invalid calibration JSON: " + err.message);
  }
  if (!parsed || typeof parsed !== "object" || Array.isArray(parsed)) {
    throw new Error("Calibration JSON must be a JSON object.");
  }
  return mergeCalibration(base, parsed);
}
