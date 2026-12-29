// peel_ui.js - Phase 2 peel physics panel, risk timeline, and 3D margin heatmap for Support Studio.
// Standalone ES module. It does not touch app.js; the host wires it in with createPeelUI().
//
//   const peel = createPeelUI({ containerEl, timelineEl, scene, getState, onSelectZ, hooks });
//   peel.run();  peel.setActiveZ(zMm);  peel.updateHeatmapOverlay(result, show);  peel.dispose();
//
// getState() should return the shape of app.js hooks.getScene():
//   { printer, plate, layerHeight, objects: [{ id, name, role: 'part'|'support', positions (world, LCD frame) }], slice }
// hooks (optional) is app.js hooks: setPeelRisk(risk01 per slice layer) and heatmap.set(objectId, rgbPerVertex) / clear().
//
// Coordinates: printer frame, long axis along L_long, short axis along L_short, Z up. Units mm.

import * as THREE from "./vendor/three/three.module.js";
import { runPeelJob } from "./peel_worker.js";
import { toPeelSimParams } from "./engine/calibration_profile.js";
import { subsampleForAnalysis } from "./engine/mesh_subsample.js";

// ---------------------------------------------------------------- constants
export const TENSION_PRESETS = Object.freeze({
  nominal: Object.freeze({ id: "nominal", label: "Nominal 0.52 / 0.75", T_short_N_per_mm: 0.52, alpha: 0.75 }),
  aged113k: Object.freeze({ id: "aged113k", label: "Aged 113k 0.42 / 1.17", T_short_N_per_mm: 0.4215, alpha: 1.1712 }),
});

export const DEFAULT_RESIN_INPUTS = Object.freeze({
  normalExposureS: 3.7,
  greenModulusMpa: 650,
  tipTearStrengthMpa: 14,
  lateralBleedMm: 0,
});

export const MARGIN_COLORS = Object.freeze({
  pass: "#34a853",   // >= 3.0x
  warn: "#f0a020",   // 1.0x to 3.0x
  stop: "#d9483b",   // < 1.0x
  none: "#b8b8bd",
});

export const MODE_LABELS = Object.freeze({
  none: "None",
  tip_tear: "Tip tear",
  neck_bending: "Neck bending",
  tip_deflection: "Tip deflection",
  hinge_rocking: "Hinge rocking",
  blade_line_force: "Blade line force",
  rim_peel_snap: "Rim peel snap",
  unsupported_island: "Unsupported island",
});

export function modeLabel(mode) {
  if (MODE_LABELS[mode]) return MODE_LABELS[mode];
  const s = String(mode || "none").replace(/_/g, " ");
  return s.charAt(0).toUpperCase() + s.slice(1);
}

/** Margin band per the resin peel-margin rule: >= 3.0x pass, 1.0x to 3.0x warn, < 1.0x stop. */
export function marginBand(margin) {
  const m = Number(margin);
  if (!Number.isFinite(m)) return "none";
  if (m >= 3.0) return "pass";
  if (m >= 1.0) return "warn";
  return "stop";
}

/** Hex color for a margin. */
export function marginColor(margin) {
  return MARGIN_COLORS[marginBand(margin)];
}

function hexToRgb01(hex) {
  const n = parseInt(hex.slice(1), 16);
  return [((n >> 16) & 255) / 255, ((n >> 8) & 255) / 255, (n & 255) / 255];
}

// ---------------------------------------------------------------- Film Tension Tuner JSON
function num(v) {
  if (v === undefined || v === null || v === "") return undefined;
  const n = Number(v);
  return Number.isFinite(n) ? n : undefined;
}

function tensionFromEntry(e) {
  if (!e || typeof e !== "object") return null;
  let T_short = num(e.T_short_N_per_mm ?? e.T_short);
  const T_long = num(e.T_long_N_per_mm ?? e.T_long);
  let alpha = num(e.alpha);
  // Film Tension Tuner internal axis keys: Lx is the long side unless Ly is longer.
  if (T_short === undefined && (e.Tx_N_per_mm !== undefined || e.Ty_N_per_mm !== undefined)) {
    const Lx = num(e.Lx_mm), Ly = num(e.Ly_mm);
    const xLong = !(Ly > Lx);
    T_short = num(xLong ? e.Ty_N_per_mm : e.Tx_N_per_mm);
    const Tl = num(xLong ? e.Tx_N_per_mm : e.Ty_N_per_mm);
    if (alpha === undefined && T_short > 0 && Tl !== undefined) alpha = Tl / T_short;
  }
  if (T_short === undefined && T_long !== undefined && alpha > 0) T_short = T_long / alpha;
  if (alpha === undefined && T_short > 0 && T_long !== undefined) alpha = T_long / T_short;
  if (!(T_short > 0) || !(alpha > 0)) return null;
  const out = {
    T_short_N_per_mm: T_short,
    alpha,
    T_long_N_per_mm: T_short * alpha,
  };
  for (const k of ["L_long_mm", "L_short_mm", "vat_type", "printer_id", "printer_name", "film_cycles", "id"]) {
    if (e[k] !== undefined) out[k] = e[k];
  }
  return out;
}

/**
 * Parse Film Tension Tuner JSON (Copy data entry, a bare { T_short, alpha } object, or a
 * community dataset with an entries array). Returns { T_short_N_per_mm, alpha, T_long_N_per_mm, ... }.
 * Throws an Error with a short plain message when no tension values are found.
 */
export function parseFilmTensionTunerJSON(text) {
  let data = text;
  if (typeof text === "string") {
    const s = text.trim();
    if (!s) throw new Error("Paste the Film Tension Tuner JSON first.");
    try { data = JSON.parse(s); } catch { throw new Error("That is not valid JSON."); }
  }
  if (Array.isArray(data)) data = { entries: data };
  if (!data || typeof data !== "object") throw new Error("No tension values found in that JSON.");

  const direct = tensionFromEntry(data);
  if (direct) return direct;

  for (const key of ["measurement", "result", "tension", "entry", "latest"]) {
    const nested = tensionFromEntry(data[key]);
    if (nested) return nested;
  }

  if (Array.isArray(data.entries)) {
    const usable = data.entries.filter((e) => tensionFromEntry(e) && e.status !== "excluded");
    if (usable.length) {
      // Prefer the most recent entry by submitted_at, keeping file order for ties.
      let best = usable[0];
      for (const e of usable) if (String(e.submitted_at || "") >= String(best.submitted_at || "")) best = e;
      return tensionFromEntry(best);
    }
  }
  throw new Error("No T_short and alpha found in that JSON.");
}

// ---------------------------------------------------------------- timeline data
/**
 * Turn a peel result timeline into plot series.
 * Returns { z: number[], risk: number[], margin: number[], band: string[], riskMax, marginMax, zMin, zMax, worstIndex }.
 * Margin is capped for plotting (unsupported or unloaded layers report 99).
 */
export function buildTimelineData(result, opts = {}) {
  const marginCap = Number(opts.marginCap ?? 6);
  const tl = (result && result.timeline) || [];
  const z = [], risk = [], margin = [], band = [];
  let worstIndex = -1, worst = Infinity;
  for (let i = 0; i < tl.length; i++) {
    const t = tl[i];
    z.push(Number(t.zMm));
    risk.push(Math.max(0, Math.min(100, Number(t.riskScore) || 0)));
    const m = Number(t.minMargin);
    margin.push(Number.isFinite(m) ? Math.min(Math.max(m, 0), marginCap) : marginCap);
    band.push(marginBand(m));
    if (Number.isFinite(m) && m < worst) { worst = m; worstIndex = i; }
  }
  const riskMax = 100;
  const marginMax = marginCap;
  return {
    z, risk, margin, band, riskMax, marginMax,
    zMin: z.length ? Math.min(...z) : 0,
    zMax: z.length ? Math.max(...z) : 1,
    worstIndex,
  };
}

/** Nearest timeline sample index for a Z height. */
export function nearestTimelineIndex(series, zMm) {
  if (!series.z.length) return -1;
  let best = 0, bd = Infinity;
  for (let i = 0; i < series.z.length; i++) {
    const d = Math.abs(series.z[i] - zMm);
    if (d < bd) { bd = d; best = i; }
  }
  return best;
}

/** Map peel risk per timeline Z onto the slicer's per-layer array (0..1), for hooks.setPeelRisk. */
export function riskPerSliceLayer(result, slice) {
  if (!result || !slice || !slice.nLayers) return null;
  const series = buildTimelineData(result);
  const out = new Float32Array(slice.nLayers);
  const zBase = Number(slice.zBase ?? 0), lh = Number(slice.layerHeight ?? 0.05);
  for (let i = 0; i < slice.nLayers; i++) {
    const z = zBase + (i + 0.5) * lh;
    // linear interpolation between sampled heights
    const zs = series.z;
    if (!zs.length) continue;
    let v;
    if (z <= zs[0]) v = series.risk[0];
    else if (z >= zs[zs.length - 1]) v = series.risk[zs.length - 1];
    else {
      let k = 0;
      while (k < zs.length - 2 && zs[k + 1] < z) k++;
      const f = (z - zs[k]) / Math.max(1e-9, zs[k + 1] - zs[k]);
      v = series.risk[k] + f * (series.risk[k + 1] - series.risk[k]);
    }
    out[i] = v / 100;
  }
  return out;
}

// ---------------------------------------------------------------- heatmap helpers
/**
 * Per-vertex RGB colors for one support object: each vertex takes the margin color of the
 * nearest contact (in the long/short plane, preferring contacts at or below the vertex),
 * blended toward the base support color away from contacts.
 * positions: world-space flat triangle vertices. contacts: result.contacts.
 */
export function supportHeatmapColors(positions, contacts, opts = {}) {
  const base = hexToRgb01(opts.baseColor || "#e8863a");
  const reach = Number(opts.reachMm ?? 6);
  const n = positions.length / 3;
  const out = new Float32Array(n * 3);
  const count = contacts && contacts.count ? contacts.count : 0;
  const pal = { pass: hexToRgb01(MARGIN_COLORS.pass), warn: hexToRgb01(MARGIN_COLORS.warn), stop: hexToRgb01(MARGIN_COLORS.stop), none: hexToRgb01(MARGIN_COLORS.none) };
  for (let v = 0; v < n; v++) {
    const u = positions[v * 3], s = positions[v * 3 + 1], z = positions[v * 3 + 2];
    let best = -1, bd = Infinity;
    for (let c = 0; c < count; c++) {
      const dz = z - contacts.zMm[c];
      // supports below a contact carry it; penalize contacts far above the vertex
      const zp = dz < -1.0 ? -dz * 0.6 : Math.max(0, dz) * 1.5;
      const d = Math.hypot(u - contacts.longMm[c], s - contacts.shortMm[c]) + zp;
      if (d < bd) { bd = d; best = c; }
    }
    let col = base;
    if (best >= 0) {
      const target = pal[marginBand(contacts.margin[best])];
      const w = Math.max(0, 1 - bd / reach) * 0.85;
      col = [base[0] + (target[0] - base[0]) * w, base[1] + (target[1] - base[1]) * w, base[2] + (target[2] - base[2]) * w];
    }
    out[v * 3] = col[0]; out[v * 3 + 1] = col[1]; out[v * 3 + 2] = col[2];
  }
  return out;
}

/**
 * Build the Three.js overlay group: contact markers colored by margin, and a translucent
 * band at the worst peel layer Z. Coordinates are LCD frame (same as result.contacts).
 */
export function buildHeatmapOverlay(result, opts = {}) {
  const group = new THREE.Group();
  group.name = "peelHeatmapOverlay";
  const c = result && result.contacts;
  const markerR = Number(opts.markerRadiusMm ?? 0.9);
  if (c && c.count && c.longMm) {
    const geo = new THREE.SphereGeometry(markerR, 12, 8);
    const byBand = { pass: [], warn: [], stop: [], none: [] };
    for (let i = 0; i < c.count; i++) byBand[marginBand(c.margin[i])].push(i);
    for (const band of Object.keys(byBand)) {
      const idx = byBand[band];
      if (!idx.length) continue;
      const mat = new THREE.MeshBasicMaterial({ color: MARGIN_COLORS[band], transparent: true, opacity: 0.92, depthTest: true });
      const im = new THREE.InstancedMesh(geo, mat, idx.length);
      const m = new THREE.Matrix4();
      idx.forEach((ci, k) => { m.makeTranslation(c.longMm[ci], c.shortMm[ci], c.zMm[ci]); im.setMatrixAt(k, m); });
      im.instanceMatrix.needsUpdate = true;
      im.name = "peelContacts_" + band;
      im.userData.contactIndices = idx;
      group.add(im);
    }
  }
  if (result && Number.isFinite(result.worstLayerZMm)) {
    const b = (result.input && result.input.partBounds) || opts.partBounds;
    const pad = 4;
    const lMin = b ? b.longMin - pad : 0, lMax = b ? b.longMax + pad : 218.88;
    const sMin = b ? b.shortMin - pad : 0, sMax = b ? b.shortMax + pad : 122.88;
    const band = marginBand(result.minMargin);
    const h = Number(opts.bandHeightMm ?? 1.2);
    const g = new THREE.BoxGeometry(lMax - lMin, sMax - sMin, h);
    const mat = new THREE.MeshBasicMaterial({ color: MARGIN_COLORS[band], transparent: true, opacity: 0.16, depthWrite: false, side: THREE.DoubleSide });
    const box = new THREE.Mesh(g, mat);
    box.position.set(0.5 * (lMin + lMax), 0.5 * (sMin + sMax), result.worstLayerZMm);
    box.name = "peelWorstLayerBand";
    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(g), new THREE.LineBasicMaterial({ color: MARGIN_COLORS[band], transparent: true, opacity: 0.7 }));
    box.add(edges);
    group.add(box);
  }
  return group;
}

export function disposeObject3D(obj) {
  if (!obj) return;
  obj.traverse((o) => {
    if (o.geometry) o.geometry.dispose();
    if (o.material) (Array.isArray(o.material) ? o.material : [o.material]).forEach((m) => m.dispose());
  });
  if (obj.parent) obj.parent.remove(obj);
}

// ---------------------------------------------------------------- runner (worker with main-thread fallback)
export function createPeelRunner(workerUrl = new URL("./peel_worker.js", import.meta.url)) {
  let worker = null, seq = 0;
  const pending = new Map();
  const canWorker = typeof Worker !== "undefined";
  function ensureWorker() {
   if (worker || !canWorker) return;
   try {
      worker = new Worker(workerUrl, { type: "module" });
      worker.onmessage = (ev) => {
        const { id, ok, result, error } = ev.data || {};
        const p = pending.get(id);
        if (!p) return;
        pending.delete(id);
        ok ? p.resolve(result) : p.reject(new Error(error));
      };
      worker.onerror = (e) => {
        for (const p of pending.values()) p.reject(new Error(e.message || "Peel worker failed."));
        pending.clear();
        worker = null;
      };
   } catch { worker = null; }
  }
  ensureWorker();
  return {
    get threaded() { return Boolean(worker); },
    run(request) {
      ensureWorker();
      if (!worker) {
        return new Promise((resolve, reject) => setTimeout(() => { try { resolve(runPeelJob(request)); } catch (e) { reject(e); } }, 0));
      }
      const id = ++seq;
      return new Promise((resolve, reject) => { pending.set(id, { resolve, reject }); worker.postMessage({ ...request, id }); });
    },
    cancel() {
      if (worker) { try { worker.terminate(); } catch {} }
      worker = null;
      const err = new Error("Cancelled");
      for (const p of pending.values()) p.reject(err);
      pending.clear();
    },
    dispose() { if (worker) worker.terminate(); worker = null; pending.clear(); },
  };
}

// ---------------------------------------------------------------- panel markup + style
const STYLE_ID = "peelUiStyle";
const CSS = [
  ".peelui{display:grid;gap:10px;font-variant-numeric:tabular-nums}",
  ".peelui .seg{display:grid;grid-template-columns:1fr 1fr;gap:2px;background:#ececef;border-radius:9px;padding:2px}",
  ".peelui .seg.seg3{grid-template-columns:repeat(3,1fr)}",
  ".peelui .calhead{display:flex;align-items:center;justify-content:space-between;gap:8px}",
  ".peelui .calsec{display:grid;gap:10px;padding-bottom:4px}",
  ".peelui select{appearance:none;-webkit-appearance:none;background:#fff;border:1px solid #d2d2d7;border-radius:8px;padding:5px 10px;min-height:30px;font-size:13px;width:100%;color:#1d1d1f;font-family:inherit}",
  ".peelui .row2{display:grid;grid-template-columns:1fr 1fr;gap:6px}",
  ".peelui .seg button{border:0;background:transparent;border-radius:7px;min-height:28px;font-size:12px;cursor:pointer;color:#6e6e73;padding:3px 4px;white-space:nowrap}",
  ".peelui .seg button[aria-pressed=true]{background:#fff;color:#1d1d1f;box-shadow:0 1px 3px rgba(0,0,0,.12)}",
  ".peelui .g2{display:grid;grid-template-columns:1fr 1fr;gap:8px}",
  ".peelui label{font-size:12px;color:#6e6e73;display:flex;flex-direction:column;gap:3px}",
  ".peelui input[type=number],.peelui textarea{appearance:none;-webkit-appearance:none;background:#fff;border:1px solid #d2d2d7;border-radius:8px;padding:5px 10px;min-height:30px;font-size:13px;width:100%;color:#1d1d1f;font-family:inherit}",
  ".peelui input:focus,.peelui textarea:focus{outline:none;border-color:#0071e3;box-shadow:0 0 0 3px rgba(0,113,227,.18)}",
  ".peelui textarea{min-height:54px;resize:vertical;font-size:12px}",
  ".peelui .sub{font-size:12px;font-weight:600;color:#6e6e73;margin-top:2px}",
  ".peelui .btn{display:inline-flex;align-items:center;justify-content:center;min-height:32px;border-radius:9px;cursor:pointer;font-weight:500;font-size:13px;padding:5px 12px;border:0;white-space:nowrap}",
  ".peelui .btn.secondary{background:#ececef;color:#1d1d1f}.peelui .btn.primary{background:#0071e3;color:#fff}",
  ".peelui .btn:disabled{opacity:.45;cursor:default}",
  ".peelui .pastebox{display:grid;gap:6px}",
  ".peelui .note{font-size:12px;color:#6e6e73;margin:0}.peelui .note.err{color:#c92a2a}",
  ".peelui .verdict{display:flex;align-items:baseline;gap:10px}",
  ".peelui .badge{font-size:13px;font-weight:600;padding:2px 9px;border-radius:7px;color:#fff;background:#b8b8bd}",
  ".peelui .badge.pass{background:#34a853}.peelui .badge.warn{background:#f0a020}.peelui .badge.stop{background:#d9483b}",
  ".peelui dl{margin:0;display:grid;gap:4px;font-size:12px}.peelui dl div{display:flex;justify-content:space-between;gap:8px}",
  ".peelui dt{color:#6e6e73}.peelui dd{margin:0;text-align:right}",
  ".peelui .chk{flex-direction:row;align-items:center;gap:6px;font-size:13px;color:#1d1d1f}",
  ".peelui .chk input{accent-color:#0071e3;margin:0}",
  ".peeltimeline{position:relative}",
  ".peeltimeline canvas{display:block;width:100%;height:170px;background:#fafafa;border-radius:10px;touch-action:none;cursor:crosshair}",
  ".peeltimeline .tlhead{display:flex;justify-content:space-between;gap:8px;font-size:12px;color:#6e6e73;margin-bottom:4px}",
  ".peeltimeline .legend{display:flex;gap:12px;font-size:11px;color:#6e6e73;margin-top:4px;flex-wrap:wrap}",
  ".peeltimeline .legend i{display:inline-block;width:14px;height:2px;vertical-align:middle;margin-right:4px;border-radius:1px}",
  "@media (max-width:340px){.peelui .seg button{font-size:11px}}",
  "@media (max-width:860px){.peelui .btn{min-height:40px}.peelui input[type=number]{min-height:40px;font-size:16px}.peelui .seg button{min-height:36px}.peeltimeline canvas{height:190px}}",
].join("\n");

function ensureStyle(doc) {
  if (doc.getElementById(STYLE_ID)) return;
  const s = doc.createElement("style");
  s.id = STYLE_ID;
  s.textContent = CSS;
  doc.head.appendChild(s);
}

function el(doc, tag, cls, text) {
  const e = doc.createElement(tag);
  if (cls) e.className = cls;
  if (text !== undefined) e.textContent = text;
  return e;
}

function field(doc, labelText, attrs) {
  const l = el(doc, "label", null, labelText);
  const i = doc.createElement("input");
  i.type = "number";
  Object.assign(i, attrs || {});
  l.appendChild(i);
  return { label: l, input: i };
}

const fmt = (v, d = 2) => (Number.isFinite(Number(v)) ? Number(v).toFixed(d) : "-");

// ---------------------------------------------------------------- controller
/**
 * Create the peel physics UI.
 * @param {object} o
 * @param {HTMLElement} o.containerEl  sidebar section body that receives the controls and verdict
 * @param {HTMLElement} [o.timelineEl] element that receives the timeline chart (defaults to containerEl)
 * @param {THREE.Scene} [o.scene]      scene that receives the heatmap overlay
 * @param {Function}    [o.getState]   returns current objects in world (LCD) coordinates
 * @param {Function}    [o.onSelectZ]  called with zMm when the timeline is clicked or dragged
 * @param {object}      [o.hooks]      optional app.js hooks (setPeelRisk, heatmap)
 * @param {Function}    [o.onResult]   optional callback with each result
 * @param {Function}    [o.requestRender] optional callback after overlay changes
 */
export function createPeelUI({ containerEl, timelineEl, scene, getState, onSelectZ, hooks, onResult, requestRender, calibration, getPlanContacts } = {}) {
  if (!containerEl) throw new Error("createPeelUI needs containerEl.");
  const doc = containerEl.ownerDocument;
  ensureStyle(doc);

  const runner = createPeelRunner();
  let result = null;
  let running = false;
  let activeZ = null;
  let overlay = null;
  let showHeatmap = true;
  let presetId = "aged113k";
  let disposed = false;

  // ---- controls
  const root = el(doc, "div", "peelui");
  // ---- Phase 4 shared calibration profile (only when the host passes the store)
  const cal = calibration || null;
  let calSyncing = false;
  let calPill = null, fAdh = null, fSpeed = null, calNote = null, importBox = null, importArea = null;
  if (cal) {
    const csec = el(doc, "div", "calsec");
    csec.id = "calibrationSection";
    const head = el(doc, "div", "calhead");
    head.appendChild(el(doc, "div", "sub", "Calibration"));
    calPill = el(doc, "span", "calpill", "Assumed baseline");
    calPill.dataset.el = "calPill";
    head.appendChild(calPill);
    csec.appendChild(head);
    root.appendChild(csec);
  }
  root.appendChild(el(doc, "div", "sub", "Vat tension"));
  const seg = el(doc, "div", "seg");
  const presetBtns = {};
  const presetList = Object.values(TENSION_PRESETS).map((p) => ({ ...p }));
  if (cal) { presetList.push({ id: "fast_peel", label: "Fast peel" }); seg.classList.add("seg3"); }
  for (const p of presetList) {
    const b = el(doc, "button", null, p.label);
    b.type = "button";
    b.dataset.preset = p.id;
    b.onclick = () => {
      pasteNote.textContent = "";
      if (cal && p.id === "fast_peel") { cal.applyPreset("fast_peel"); return; }
      if (cal) { cal.applyPreset(p.id === "nominal" ? "nominal" : "aged_113k"); return; }
      applyTension(p.T_short_N_per_mm, p.alpha, p.id);
    };
    presetBtns[p.id] = b;
    seg.appendChild(b);
  }
  root.appendChild(seg);

  const gT = el(doc, "div", "g2");
  const fTs = field(doc, "T_short (N/mm)", { step: "0.001", min: "0.01" });
  const fAl = field(doc, "alpha (T_long / T_short)", { step: "0.01", min: "0.05" });
  gT.append(fTs.label, fAl.label);
  root.appendChild(gT);
  const tLongNote = el(doc, "p", "note");
  root.appendChild(tLongNote);

  const pasteBtn = el(doc, "button", "btn secondary", "Paste Film Tension Tuner JSON");
  pasteBtn.type = "button";
  const pasteBox = el(doc, "div", "pastebox");
  const pasteArea = doc.createElement("textarea");
  pasteArea.placeholder = "Paste Film Tension Tuner JSON";
  pasteArea.setAttribute("aria-label", "Film Tension Tuner JSON");
  const pasteApply = el(doc, "button", "btn secondary", "Apply");
  pasteApply.type = "button";
  pasteBox.append(pasteArea, pasteApply);
  pasteBox.hidden = true;
  const pasteNote = el(doc, "p", "note");
  root.append(pasteBtn, pasteBox, pasteNote);

  root.appendChild(el(doc, "div", "sub", "Resin and exposure"));
  const gR = el(doc, "div", "g2");
  const fExp = field(doc, "Normal exposure (s)", { step: "0.1", min: "0.1", value: String(DEFAULT_RESIN_INPUTS.normalExposureS) });
  const fMod = field(doc, "Green modulus (MPa)", { step: "10", min: "10", value: String(DEFAULT_RESIN_INPUTS.greenModulusMpa) });
  const fTear = field(doc, "Tip tear strength (MPa)", { step: "0.5", min: "0.5", value: String(DEFAULT_RESIN_INPUTS.tipTearStrengthMpa) });
  const fBleed = field(doc, "Lateral bleed (mm)", { step: "0.01", min: "0", value: String(DEFAULT_RESIN_INPUTS.lateralBleedMm) });
  gR.append(fExp.label, fMod.label, fTear.label, fBleed.label);
  if (cal) {
    fAdh = field(doc, "Adhesion stress (MPa)", { step: "0.01", min: "0.02" });
    gR.appendChild(fAdh.label);
    const sp = el(doc, "label", null, "Peel speed");
    fSpeed = doc.createElement("select");
    fSpeed.dataset.el = "peelSpeed";
    for (const [v, t] of [["slow", "Slow"], ["fast", "Fast"]]) { const o = doc.createElement("option"); o.value = v; o.textContent = t; fSpeed.appendChild(o); }
    sp.appendChild(fSpeed);
    gR.appendChild(sp);
  }
  root.appendChild(gR);
  if (cal) {
    const acts = el(doc, "div", "row2");
    const impBtn = el(doc, "button", "btn secondary", "Import calibration JSON");
    const expBtn = el(doc, "button", "btn secondary", "Export calibration JSON");
    const resetBtn = el(doc, "button", "btn secondary", "Reset to assumed");
    for (const b of [impBtn, expBtn, resetBtn]) b.type = "button";
    impBtn.dataset.act = "importCal"; expBtn.dataset.act = "exportCal"; resetBtn.dataset.act = "resetCal";
    acts.append(impBtn, expBtn, resetBtn);
    root.appendChild(acts);
    importBox = el(doc, "div", "pastebox");
    importArea = doc.createElement("textarea");
    importArea.placeholder = "Paste calibration JSON or Film Tension Tuner JSON";
    importArea.setAttribute("aria-label", "Calibration JSON");
    importArea.dataset.el = "importArea";
    const importApply = el(doc, "button", "btn secondary", "Apply");
    importApply.type = "button";
    importApply.dataset.act = "applyImport";
    importBox.append(importArea, importApply);
    importBox.hidden = true;
    root.appendChild(importBox);
    calNote = el(doc, "p", "note");
    calNote.dataset.el = "calNote";
    root.appendChild(calNote);

    const setNote = (msg, err = false) => { calNote.textContent = msg || ""; calNote.classList.toggle("err", err); };
    impBtn.onclick = async () => {
      let text = "";
      try { if (navigator.clipboard && navigator.clipboard.readText) text = await navigator.clipboard.readText(); } catch { text = ""; }
      if (text && importCalibrationText(text)) return;
      importBox.hidden = false;
      importArea.focus();
    };
    importApply.onclick = () => importCalibrationText(importArea.value);
    expBtn.onclick = () => exportCalibration();
    resetBtn.onclick = () => { cal.reset(); setNote("Reset to the assumed baseline."); };
  }

  // Support type: redundant trees (default) or single-stem autosupport. Passed as options.architecture.
  root.appendChild(el(doc, "div", "sub", "Support type"));
  const archSeg = el(doc, "div", "seg");
  archSeg.setAttribute("role", "group");
  archSeg.setAttribute("aria-label", "Support type");
  let architecture = "trees";
  const archBtns = {};
  for (const [id, label] of [["trees", "Redundant trees"], ["single_stem", "Single-stem autosupport"]]) {
    const b = el(doc, "button", null, label);
    b.type = "button";
    b.dataset.arch = id;
    b.onclick = () => { architecture = id; syncArchButtons(); };
    archBtns[id] = b;
    archSeg.appendChild(b);
  }
  function syncArchButtons() { for (const [id, b] of Object.entries(archBtns)) b.setAttribute("aria-pressed", String(id === architecture)); }
  syncArchButtons();
  root.appendChild(archSeg);

  const runBtn = el(doc, "button", "btn primary", "Run peel sim");
  runBtn.type = "button";
  root.appendChild(runBtn);

  const vRow = el(doc, "div", "verdict");
  const badge = el(doc, "span", "badge", "Not run");
  vRow.appendChild(badge);
  root.appendChild(vRow);
  const dl = el(doc, "dl");
  const rows = {};
  for (const [k, label] of [["minMargin", "Min capability ratio"], ["mode", "Dominant failure mode"], ["worstZ", "Worst Z height"], ["risk", "Risk score"], ["runtime", "Runtime"]]) {
    const d = el(doc, "div");
    d.append(el(doc, "dt", null, label), (rows[k] = el(doc, "dd", null, "-")));
    dl.appendChild(d);
  }
  root.appendChild(dl);

  const heatLbl = el(doc, "label", "chk");
  const heatChk = doc.createElement("input");
  heatChk.type = "checkbox";
  heatChk.checked = true;
  heatLbl.append(heatChk, doc.createTextNode("Show stress heatmap"));
  root.appendChild(heatLbl);
  const status = el(doc, "p", "note", "");
  root.appendChild(status);
  containerEl.appendChild(root);

  // ---- timeline
  const tlHost = timelineEl || containerEl;
  const tlWrap = el(doc, "div", "peeltimeline");
  const tlHead = el(doc, "div", "tlhead");
  const tlTitle = el(doc, "span", null, "Capability ratio by height");
  const tlRead = el(doc, "span", null, "");
  tlHead.append(tlTitle, tlRead);
  const canvas = doc.createElement("canvas");
  const legend = el(doc, "div", "legend");
  legend.innerHTML = '<span><i style="background:#1d1d1f"></i>Capability ratio</span><span><i style="background:#34a853"></i>3.0x</span><span><i style="background:#d9483b"></i>1.0x</span>';
  tlWrap.append(tlHead, canvas, legend);
  tlHost.appendChild(tlWrap);

  function syncPresetButtons() {
    for (const [id, b] of Object.entries(presetBtns)) b.setAttribute("aria-pressed", String(id === presetId));
  }
  function updateTLong() {
    const ts = Number(fTs.input.value), a = Number(fAl.input.value);
    tLongNote.textContent = ts > 0 && a > 0 ? "T_long = " + fmt(ts * a, 3) + " N/mm" : "";
  }
  function matchPreset() {
    const ts = Number(fTs.input.value), a = Number(fAl.input.value);
    presetId = null;
    for (const p of Object.values(TENSION_PRESETS)) {
      if (Math.abs(ts - p.T_short_N_per_mm) < 5e-4 && Math.abs(a - p.alpha) < 5e-3) presetId = p.id;
    }
    syncPresetButtons();
    updateTLong();
  }
  function syncFromCalibration() {
    if (!cal) return;
    const p = cal.get();
    calSyncing = true;
    fTs.input.value = String(Number(p.T_short.toFixed(4)));
    fAl.input.value = String(Number(p.alpha.toFixed(4)));
    fExp.input.value = String(p.normalExposureS);
    fMod.input.value = String(p.greenModulusMPa);
    fTear.input.value = String(p.tipTearStrengthMPa);
    fBleed.input.value = String(p.lateralBleedMm);
    fAdh.input.value = String(p.adhesionStressMPa);
    fSpeed.value = p.peelSpeedMode === "fast" ? "fast" : "slow";
    const pr = cal.preset;
    presetId = pr === "nominal" ? "nominal" : pr === "aged_113k" ? "aged113k" : pr === "fast_peel" ? "fast_peel" : null;
    syncPresetButtons();
    updateTLong();
    const st = cal.state;
    calPill.textContent = st === "assumed" ? "Assumed baseline" : "Custom override";
    calPill.classList.toggle("custom", st === "custom");
    calSyncing = false;
  }
  function importCalibrationText(text) {
    try {
      cal.importJSON(text);
      importBox.hidden = true;
      setCalNoteSafe("Imported calibration JSON.");
      return true;
    } catch (e) {
      importBox.hidden = false;
      setCalNoteSafe(e.message, true);
      return false;
    }
  }
  function setCalNoteSafe(msg, err = false) { if (calNote) { calNote.textContent = msg || ""; calNote.classList.toggle("err", err); } }
  function exportCalibration() {
    if (!cal) return null;
    const text = cal.exportJSON();
    const blob = new Blob([text], { type: "application/json" });
    const a = doc.createElement("a");
    a.href = URL.createObjectURL(blob);
    a.download = "support_studio_calibration.json";
    doc.body.appendChild(a); a.click(); a.remove();
    setTimeout(() => URL.revokeObjectURL(a.href), 2000);
    setCalNoteSafe("Exported calibration JSON.");
    return text;
  }
  function applyTension(ts, alpha, id) {
    fTs.input.value = String(Number(ts.toFixed(4)));
    fAl.input.value = String(Number(alpha.toFixed(3)));
    presetId = id !== undefined ? id : null;
    if (id === undefined) matchPreset(); else { syncPresetButtons(); updateTLong(); }
  }
  applyTension(TENSION_PRESETS.aged113k.T_short_N_per_mm, TENSION_PRESETS.aged113k.alpha, "aged113k");
  if (cal) {
    const push = (partial) => { if (!calSyncing) cal.update(partial, "edit"); };
    const numOr = (inp) => (inp.value === "" || !Number.isFinite(Number(inp.value)) ? undefined : Number(inp.value));
    fTs.input.oninput = () => { matchPreset(); const v = numOr(fTs.input); if (v > 0) push({ T_short: v }); };
    fAl.input.oninput = () => { matchPreset(); const v = numOr(fAl.input); if (v > 0) push({ alpha: v }); };
    fExp.input.oninput = () => { const v = numOr(fExp.input); if (v > 0) push({ normalExposureS: v }); };
    fMod.input.oninput = () => { const v = numOr(fMod.input); if (v > 0) push({ greenModulusMPa: v }); };
    fTear.input.oninput = () => { const v = numOr(fTear.input); if (v > 0) push({ tipTearStrengthMPa: v }); };
    fBleed.input.oninput = () => { const v = numOr(fBleed.input); if (v !== undefined) push({ lateralBleedMm: v }); };
    fAdh.input.oninput = () => { const v = numOr(fAdh.input); if (v > 0) push({ adhesionStressMPa: v }); };
    fSpeed.onchange = () => push({ peelSpeedMode: fSpeed.value });
    cal.subscribe(() => syncFromCalibration());
    syncFromCalibration();
  } else {
    fTs.input.oninput = matchPreset;
    fAl.input.oninput = matchPreset;
  }

  function applyTunerText(text) {
    try {
      const t = parseFilmTensionTunerJSON(text);
      applyTension(t.T_short_N_per_mm, t.alpha);
      if (cal) cal.update({ T_short: t.T_short_N_per_mm, alpha: t.alpha }, "import");
      pasteNote.classList.remove("err");
      pasteNote.textContent = "Loaded T_short " + fmt(t.T_short_N_per_mm, 3) + " N/mm, alpha " + fmt(t.alpha, 2) + (t.film_cycles ? ", " + Number(t.film_cycles).toLocaleString("en-US") + " cycles" : "") + ".";
      pasteBox.hidden = true;
      return t;
    } catch (e) {
      pasteNote.classList.add("err");
      pasteNote.textContent = e.message;
      return null;
    }
  }

  pasteBtn.onclick = async () => {
    let text = "";
    try { if (navigator.clipboard && navigator.clipboard.readText) text = await navigator.clipboard.readText(); } catch { text = ""; }
    if (text && applyTunerText(text)) return;
    pasteBox.hidden = false;
    pasteArea.focus();
  };
  pasteApply.onclick = () => applyTunerText(pasteArea.value);
  pasteArea.onpaste = () => setTimeout(() => applyTunerText(pasteArea.value), 0);

  // ---- inputs
  function readVat() {
    if (cal) {
      const cp = toPeelSimParams(cal.get());
      const stc = getState ? getState() : null;
      const vat = { ...cp.vat };
      // Keep the selected printer's plate size when it differs from the calibration profile.
      if (stc && stc.plate && stc.printer && stc.printer.id !== cp.calibration.printerId) {
        vat.L_long_mm = stc.plate.winLong; vat.L_short_mm = stc.plate.winShort;
        vat.lcd_long_mm = stc.plate.lcdLong; vat.lcd_short_mm = stc.plate.lcdShort;
      }
      return vat;
    }
    const st = getState ? getState() : null;
    const p = (st && st.printer) || {};
    const vat = {
      T_short_N_per_mm: Number(fTs.input.value) || TENSION_PRESETS.aged113k.T_short_N_per_mm,
      alpha: Number(fAl.input.value) || TENSION_PRESETS.aged113k.alpha,
    };
    if (p.L_long_mm) vat.L_long_mm = p.L_long_mm;
    if (p.L_short_mm) vat.L_short_mm = p.L_short_mm;
    if (st && st.plate) { if (st.plate.lcdLong) vat.lcd_long_mm = st.plate.lcdLong; if (st.plate.lcdShort) vat.lcd_short_mm = st.plate.lcdShort; }
    const kind = p.vat_type ?? p.kind;
    if (kind) vat.vat_type = kind;
    if (p.wall_mm) vat.wall_mm = p.wall_mm;
    return vat;
  }
  function readResin() {
    if (cal) {
      const r = { ...toPeelSimParams(cal.get()).resin };
      r.lateralBleedMm = Math.max(0, Number(r.lateralBleedMm) || 0);
      return r;
    }
    const n = (inp, d) => (inp.value === "" || !Number.isFinite(Number(inp.value)) ? d : Number(inp.value));
    return {
      normalExposureS: n(fExp.input, DEFAULT_RESIN_INPUTS.normalExposureS),
      greenModulusMpa: n(fMod.input, DEFAULT_RESIN_INPUTS.greenModulusMpa),
      tipTearStrengthMpa: n(fTear.input, DEFAULT_RESIN_INPUTS.tipTearStrengthMpa),
      lateralBleedMm: Math.max(0, n(fBleed.input, DEFAULT_RESIN_INPUTS.lateralBleedMm)),
    };
  }

  /** Gather part, supports, and neighbors from getState(). Largest part is the target; other parts are neighbors. */
  function gatherMeshes() {
    const st = getState ? getState() : null;
    const objs = (st && st.objects) || [];
    const parts = objs.filter((o) => o.role !== "support" && o.positions && o.positions.length);
    const sups = objs.filter((o) => o.role === "support" && o.positions && o.positions.length);
    if (!parts.length) throw new Error("Load a part before running the peel sim.");
    // Very large meshes (micro-textured parts) go to the peel sim as a uniform-stride subsample.
    return {
      part: parts.map((o) => subsampleForAnalysis(o.positions).positions),
      supports: sups.map((o) => subsampleForAnalysis(o.positions).positions),
      neighbors: [],
      state: st,
    };
  }

  function setStatus(msg, err = false) { status.textContent = msg; status.classList.toggle("err", err); }

  async function run(overrides = {}) {
    const signal = overrides && overrides.signal;
    if (running || disposed) return result;
    let meshes;
    try { meshes = gatherMeshes(); } catch (e) { setStatus(e.message, true); return null; }
    running = true;
    runBtn.disabled = true;
    setStatus("Running peel sim...");
    try {
      const res = await runner.run({
        part: overrides.part || meshes.part,
        supports: overrides.supports || meshes.supports,
        neighbors: overrides.neighbors || meshes.neighbors,
        contacts: overrides.contacts || (typeof getPlanContacts === "function" ? (getPlanContacts() || undefined) : undefined),
        plan: overrides.plan,
        pose: overrides.pose,
        vat: { ...readVat(), ...(overrides.vat || {}) },
        resin: { ...readResin(), ...(overrides.resin || {}) },
        options: { includeFields: true, architecture, ...(overrides.options || {}) },
      });
      if (signal && signal.aborted) { setStatus("Peel sim cancelled."); return null; }
      result = res;
      showResult(res, meshes.state);
      setStatus(runner.threaded ? "" : "Ran on the main thread.");
      if (onResult) onResult(res);
      return res;
    } catch (e) {
      if (signal && signal.aborted) setStatus("Peel sim cancelled.");
      else setStatus(String(e.message || e), true);
      return null;
    } finally {
      running = false;
      runBtn.disabled = false;
    }
  }
  runBtn.onclick = () => run();

  function showResult(res, st) {
    badge.textContent = res.verdict;
    badge.className = "badge " + (res.verdict === "PASS" ? "pass" : res.verdict === "WARN" ? "warn" : "stop");
    rows.minMargin.textContent = fmt(res.minMargin, 2) + "x";
    rows.mode.textContent = modeLabel(res.dominantFailureMode);
    rows.worstZ.textContent = fmt(res.worstLayerZMm, 1) + " mm";
    rows.risk.textContent = fmt(res.riskScore, 1);
    rows.runtime.textContent = Math.round(res.totalMs ?? res.runtimeMs) + " ms";
    drawTimeline();
    updateHeatmapOverlay(res, showHeatmap);
    if (hooks && hooks.setPeelRisk && st && st.slice) hooks.setPeelRisk(riskPerSliceLayer(res, st.slice));
  }

  // ---- timeline drawing
  const PAD = { l: 36, r: 12, t: 10, b: 22 };
  function fitCanvas() {
    const dpr = Math.min((typeof window !== "undefined" && window.devicePixelRatio) || 1, 2);
    const w = canvas.clientWidth || 300, h = canvas.clientHeight || 170;
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) { canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr); }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx, w, h };
  }

  function drawTimeline() {
    const { ctx, w, h } = fitCanvas();
    ctx.clearRect(0, 0, w, h);
    const pw = w - PAD.l - PAD.r, ph = h - PAD.t - PAD.b;
    ctx.font = "11px -apple-system, system-ui, sans-serif";
    if (!result) {
      ctx.fillStyle = "#6e6e73";
      ctx.textAlign = "center";
      ctx.fillText("Run the peel sim to see capability ratio by height.", w / 2, h / 2);
      return;
    }
    const s = buildTimelineData(result);
    const zLo = 0, zHi = Math.max(s.zMax + 4, 10);
    const X = (z) => PAD.l + ((z - zLo) / (zHi - zLo)) * pw;
    const YM = (m) => PAD.t + ph - (m / s.marginMax) * ph;

    // margin band shading
    ctx.fillStyle = "rgba(52,168,83,0.07)"; ctx.fillRect(PAD.l, YM(s.marginMax), pw, YM(3) - YM(s.marginMax));
    ctx.fillStyle = "rgba(240,160,32,0.08)"; ctx.fillRect(PAD.l, YM(3), pw, YM(1) - YM(3));
    ctx.fillStyle = "rgba(217,72,59,0.08)"; ctx.fillRect(PAD.l, YM(1), pw, YM(0) - YM(1));

    ctx.strokeStyle = "rgba(0,0,0,0.08)";
    ctx.lineWidth = 1;
    ctx.fillStyle = "#6e6e73";
    // single Y axis: min margin, 0x to 6x
    for (const m of [0, 1, 2, 3, 4, 5, 6]) {
      const y = Math.round(YM(m)) + 0.5;
      ctx.beginPath(); ctx.moveTo(PAD.l, y); ctx.lineTo(PAD.l + pw, y); ctx.stroke();
      ctx.textAlign = "right"; ctx.fillText(m.toFixed(0) + "x", PAD.l - 5, y + 3.5);
    }
    // threshold lines: 3.0x pass (green) and 1.0x stop (red)
    ctx.lineWidth = 1;
    ctx.strokeStyle = "rgba(52,168,83,0.75)";
    let yt = Math.round(YM(3)) + 0.5;
    ctx.beginPath(); ctx.moveTo(PAD.l, yt); ctx.lineTo(PAD.l + pw, yt); ctx.stroke();
    ctx.strokeStyle = "rgba(217,72,59,0.75)";
    yt = Math.round(YM(1)) + 0.5;
    ctx.beginPath(); ctx.moveTo(PAD.l, yt); ctx.lineTo(PAD.l + pw, yt); ctx.stroke();
    ctx.textAlign = "center";
    const step = zHi > 120 ? 40 : 20;
    for (let z = 0; z <= zHi; z += step) ctx.fillText(String(z), X(z), h - 6);

    // margin line + colored points
    ctx.strokeStyle = "#1d1d1f"; ctx.lineWidth = 1.2;
    ctx.beginPath();
    s.z.forEach((z, i) => (i ? ctx.lineTo(X(z), YM(s.margin[i])) : ctx.moveTo(X(z), YM(s.margin[i]))));
    ctx.stroke();
    s.z.forEach((z, i) => {
      ctx.fillStyle = MARGIN_COLORS[s.band[i]];
      ctx.beginPath(); ctx.arc(X(z), YM(s.margin[i]), i === s.worstIndex ? 4 : 2.6, 0, Math.PI * 2); ctx.fill();
    });

    // worst layer marker
    if (s.worstIndex >= 0) {
      const x = Math.round(X(s.z[s.worstIndex])) + 0.5;
      ctx.strokeStyle = "rgba(217,72,59,0.55)"; ctx.setLineDash([3, 3]);
      ctx.beginPath(); ctx.moveTo(x, PAD.t); ctx.lineTo(x, PAD.t + ph); ctx.stroke();
      ctx.setLineDash([]);
    }
    // active Z cursor
    if (activeZ !== null && Number.isFinite(activeZ)) {
      const x = Math.round(X(activeZ)) + 0.5;
      ctx.strokeStyle = "#0071e3"; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(x, PAD.t); ctx.lineTo(x, PAD.t + ph); ctx.stroke();
      const i = nearestTimelineIndex(s, activeZ);
      if (i >= 0) tlRead.textContent = "Z " + fmt(activeZ, 2) + " mm, capability ratio " + fmt(s.margin[i], 2) + "x";
    } else tlRead.textContent = "";
    canvas._geom = { X, zLo, zHi, pw };
  }

  function zFromPointer(e) {
    const g = canvas._geom;
    if (!g || !result) return null;
    const r = canvas.getBoundingClientRect();
    const x = e.clientX - r.left;
    const f = Math.max(0, Math.min(1, (x - PAD.l) / g.pw));
    const z = g.zLo + f * (g.zHi - g.zLo);
    const s = buildTimelineData(result);
    const i = nearestTimelineIndex(s, z);
    return i >= 0 ? s.z[i] : z;
  }
  let dragging = false;
  function scrub(e) {
    const z = zFromPointer(e);
    if (z === null) return;
    activeZ = z;
    drawTimeline();
    if (onSelectZ) onSelectZ(z);
  }
  canvas.addEventListener("pointerdown", (e) => { dragging = true; canvas.setPointerCapture && canvas.setPointerCapture(e.pointerId); scrub(e); });
  canvas.addEventListener("pointermove", (e) => { if (dragging) scrub(e); });
  canvas.addEventListener("pointerup", () => { dragging = false; });
  canvas.addEventListener("pointercancel", () => { dragging = false; });

  const onResize = () => drawTimeline();
  if (typeof window !== "undefined") window.addEventListener("resize", onResize);

  // ---- heatmap overlay
  function clearOverlay() {
    if (overlay) { disposeObject3D(overlay); overlay = null; }
    if (hooks && hooks.heatmap) hooks.heatmap.clear();
  }

  function updateHeatmapOverlay(res = result, show = showHeatmap) {
    showHeatmap = Boolean(show);
    heatChk.checked = showHeatmap;
    clearOverlay();
    if (!res || !showHeatmap) { if (requestRender) requestRender(); return null; }
    if (scene) {
      overlay = buildHeatmapOverlay(res);
      scene.add(overlay);
    }
    if (hooks && hooks.heatmap && getState) {
      const st = getState();
      for (const o of (st && st.objects) || []) {
        if (o.role === "support" && o.positions && !hooks.heatmap.skipSupportColors) hooks.heatmap.set(o.id, supportHeatmapColors(o.positions, res.contacts));
      }
    }
    if (requestRender) requestRender();
    return overlay;
  }
  heatChk.onchange = () => updateHeatmapOverlay(result, heatChk.checked);

  function setActiveZ(zMm) {
    activeZ = zMm === null || zMm === undefined ? null : Number(zMm);
    drawTimeline();
  }

  drawTimeline();

  return {
    run,
    cancelRun() { runner.cancel(); },
    get result() { return result; },
    get inputs() { return { vat: readVat(), resin: readResin(), architecture }; },
    get architecture() { return architecture; },
    setArchitecture(id) { if (id === "trees" || id === "single_stem") { architecture = id; syncArchButtons(); } return architecture; },
    setTension: (ts, alpha) => applyTension(Number(ts), Number(alpha)),
    applyFilmTensionTunerJSON: applyTunerText,
    importCalibrationJSON: (text) => (cal ? importCalibrationText(text) : null),
    exportCalibrationJSON: exportCalibration,
    syncCalibration: syncFromCalibration,
    setActiveZ,
    updateHeatmapOverlay,
    setHeatmapVisible: (v) => updateHeatmapOverlay(result, v),
    redraw: drawTimeline,
    elements: { root, canvas, runBtn, badge, heatChk, pasteBtn, pasteArea },
    dispose() {
      disposed = true;
      clearOverlay();
      runner.dispose();
      if (typeof window !== "undefined") window.removeEventListener("resize", onResize);
      root.remove();
      tlWrap.remove();
    },
  };
}
