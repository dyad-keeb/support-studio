// calibration_store.js - Phase 4 shared, editable calibration profile for the whole app.
// Single source of truth for the Peel sim, Auto-Pose and Topo-Opt. Starts from
// DEFAULT_CALIBRATION_PROFILE (status "assumed"). Any override is kept in localStorage so it
// survives a refresh, and can be reset to the assumed baseline at any time.

import {
  DEFAULT_CALIBRATION_PROFILE,
  CALIBRATION_PRESETS,
  mergeCalibration,
  parseCalibrationJSON,
  serializeCalibrationJSON,
  validateCalibration,
  toPeelSimParams,
} from "./engine/calibration_profile.js";

export const CALIBRATION_STORAGE_KEY = "support_studio.calibration.v1";

// Fields compared to decide "Assumed baseline" vs "Custom override".
const COMPARE_KEYS = [
  "normalExposureS", "greenModulusMPa", "tipTearStrengthMPa", "partRimStrengthMPa",
  "adhesionStressMPa", "adhesionToughnessNPerMm", "lateralBleedMm", "peelSpeedMode",
  "T_short", "alpha", "L_long", "L_short", "layerHeightMm", "bladeLineForceLimitNPerMm", "maxTipDeflectionMm",
];

function sameValues(a, b) {
  return COMPARE_KEYS.every((k) => {
    if (typeof a[k] === "string" || typeof b[k] === "string") return String(a[k]) === String(b[k]);
    return Math.abs(Number(a[k] ?? 0) - Number(b[k] ?? 0)) < 1e-6;
  });
}

/** "assumed" when the profile matches one of the built-in assumed presets, otherwise "custom". */
export function calibrationStateOf(profile) {
  for (const p of Object.values(CALIBRATION_PRESETS)) {
    if (sameValues(profile, mergeCalibration(DEFAULT_CALIBRATION_PROFILE, p))) return "assumed";
  }
  return "custom";
}

/** Which built-in preset the tension + peel speed matches, or null. */
export function calibrationPresetOf(profile) {
  for (const [id, p] of Object.entries(CALIBRATION_PRESETS)) {
    if (Math.abs(profile.T_short - p.T_short) < 5e-4 && Math.abs(profile.alpha - p.alpha) < 5e-3 && profile.peelSpeedMode === p.peelSpeedMode) return id;
  }
  return null;
}

function storage() {
  try { return typeof localStorage !== "undefined" ? localStorage : null; } catch { return null; }
}

export function createCalibrationStore() {
  let profile = mergeCalibration(DEFAULT_CALIBRATION_PROFILE, {});
  let source = "default"; // "default" | "edit" | "preset" | "import" | "stored"
  const listeners = new Set();

  const ls = storage();
  if (ls) {
    try {
      const raw = ls.getItem(CALIBRATION_STORAGE_KEY);
      if (raw) { profile = parseCalibrationJSON(raw, DEFAULT_CALIBRATION_PROFILE); source = "stored"; }
    } catch { /* ignore unreadable stored profile */ }
  }

  function persist() {
    const s = storage();
    if (!s) return;
    try {
      if (calibrationStateOf(profile) === "assumed" && sameValues(profile, DEFAULT_CALIBRATION_PROFILE)) s.removeItem(CALIBRATION_STORAGE_KEY);
      else s.setItem(CALIBRATION_STORAGE_KEY, serializeCalibrationJSON(profile));
    } catch { /* storage full or blocked */ }
  }

  function emit(reason) {
    profile.status = calibrationStateOf(profile);
    for (const fn of listeners) { try { fn(profile, reason); } catch (e) { console.error(e); } }
  }

  function commit(next, reason) {
    profile = next;
    source = reason;
    persist();
    emit(reason);
    return profile;
  }

  const api = {
    get() { return profile; },
    get source() { return source; },
    get state() { return calibrationStateOf(profile); },
    get preset() { return calibrationPresetOf(profile); },
    label() { return calibrationStateOf(profile) === "assumed" ? "Assumed baseline" : "Custom override"; },
    /** Peel-sim ready blocks: { vat, resin, plateBounds, lcdBounds, calibration }. */
    peelParams() { return toPeelSimParams(profile); },
    validate() { return validateCalibration(profile); },
    update(partial, reason = "edit") {
      return commit(mergeCalibration(profile, partial || {}), reason);
    },
    applyPreset(id) {
      const p = CALIBRATION_PRESETS[id];
      if (!p) return profile;
      // Presets change film tension and peel speed; other edited resin fields stay as they are.
      return commit(mergeCalibration(profile, { T_short: p.T_short, alpha: p.alpha, T_long: p.T_long, peelSpeedMode: p.peelSpeedMode, vatPreset: p.vatPreset }), "preset");
    },
    /** Accepts a full calibration JSON, partial overrides, or Film Tension Tuner JSON. Merges onto the live profile. */
    importJSON(text) {
      const next = parseCalibrationJSON(text, profile);
      const v = validateCalibration(next);
      if (!v.valid) throw new Error(v.errors.join(" "));
      return commit(next, "import");
    },
    exportJSON() { return serializeCalibrationJSON(profile); },
    reset() { return commit(mergeCalibration(DEFAULT_CALIBRATION_PROFILE, {}), "default"); },
    subscribe(fn) { listeners.add(fn); return () => listeners.delete(fn); },
    toJSON() { return { ...profile }; },
  };
  profile.status = calibrationStateOf(profile);
  return api;
}

export const calibrationStore = createCalibrationStore();
