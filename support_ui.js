// support_ui.js - Phase 3 Supports panel: feature toggles, sizing, generate, clearance gate, exports.
// Runs generation and the clearance gate in support_worker.js (module Web Worker), with a main-thread fallback.

import { encodeBinarySTL } from "./engine/support_generator.js";
import { build3MF, singlePartObjects } from "./engine/threemf_exporter.js";
import { getStyleLabel } from "./engine/support_style.js";
import { runSupportJob } from "./support_worker.js";
import { createPhase4Runner } from "./autopose_ui.js";

const FEATURES = [
  ["enableRedundantTrees", "Redundant trees"],
  ["enableDimples", "Subflush dimples"],
  ["enableCrossBracing", "Truss cross-bracing"],
  ["enableSplitRafts", "Split rafts with pry tabs"],
];

const SIZES = [
  ["tipDiameterMm", "Tip diameter (mm)", 0.45, 0.2, 1.0, 0.05],
  ["aestheticTipDiameterMm", "Aesthetic tip (mm)", 0.30, 0.15, 0.8, 0.05],
  ["trunkDiameterMm", "Trunk diameter (mm)", 2.20, 0.8, 5.0, 0.1],
  ["gateClearanceMm", "Min clearance (mm)", 0.60, 0.2, 3.0, 0.05],
];

const GATE_ROWS = [
  ["no_touch", "No-Touch zones"],
  ["clearance", "Trunk clearance"],
  ["redundancy", "N-1 redundancy"],
  ["plate_watertight", "Plate & watertight"],
];

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
const fmtInt = (n) => Number(n || 0).toLocaleString("en-US");

export function createSupportRunner(workerUrl = new URL("./support_worker.js", import.meta.url)) {
  let worker = null, seq = 0;
  const pending = new Map();
  // The worker starts on the first generate, so page load does not fetch the support engine.
  function ensureWorker() {
    if (worker || started || typeof Worker === "undefined") return;
    started = true;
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
        for (const p of pending.values()) p.reject(new Error(e.message || "Support worker failed."));
        pending.clear();
        worker = null;
      };
    } catch { worker = null; }
  }
  let started = false;
  return {
    get threaded() { ensureWorker(); return Boolean(worker); },
    run(request) {
      ensureWorker();
      if (!worker) return new Promise((resolve, reject) => setTimeout(() => { try { resolve(runSupportJob(request)); } catch (e) { reject(e); } }, 0));
      const id = ++seq;
      return new Promise((resolve, reject) => {
        pending.set(id, { resolve, reject });
        // Send copies so the caller's part positions and tags are never detached.
        const msg = { ...request, id };
        if (request.positions) msg.positions = request.positions.slice();
        if (request.tags) msg.tags = request.tags.slice();
        worker.postMessage(msg);
      });
    },
    cancel() {
    if (worker) { try { worker.terminate(); } catch {} }
    worker = null;
    started = false;
    const err = new Error("Cancelled");
    for (const p of pending.values()) p.reject(err);
    pending.clear();
  },
    dispose() { if (worker) worker.terminate(); worker = null; started = false; pending.clear(); },
  };
}

export function download(buf, name, type = "model/stl") {
  const blob = new Blob([buf], { type });
  const a = document.createElement("a");
  a.href = URL.createObjectURL(blob);
  a.download = name;
  document.body.appendChild(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 2000);
}

/**
 * @param {object} o
 * @param {HTMLElement} o.containerEl
 * @param {Function} o.getInput   () => { part, positions (world), tags, poseKey, plateBounds, overhangAngleDeg } | null
 * @param {Function} o.onGenerated (result, input) => void   app installs the support mesh
 * @param {Function} o.onRunPeel   () => Promise
 * @param {Function} o.getExportMeshes () => { supports: Float32Array|null, parts: Float32Array[] }
 * @param {Function} o.onDimplePreview (visible) => void
 */
export function createSupportUI({ containerEl, getInput, onGenerated, onRunPeel, getExportMeshes, onDimplePreview, onStiffnessJumpsToggle, getCalibration, getReadiness, onTouchupMode, onTouchupUndo, onTouchupReset, onSupportAllMinima } = {}) {
  const root = document.createElement("div");
  root.className = "supui";
  root.innerHTML =
    '<section class="supsec">' +
      '<div class="calhead"><h2>Supports</h2><button type="button" class="calpill" data-el="calPill" data-act="editCal">Assumed baseline</button></div>' +
      '<div class="seg supmode" role="group" aria-label="Support engine">' +
        '<button type="button" data-mode="standard" aria-pressed="true">Standard</button>' +
        '<button type="button" data-mode="topo" aria-pressed="false">Topo-Opt</button>' +
      "</div>" +
      '<p class="status suptarget" data-el="target">Load a part to generate supports.</p>' +
      '<div class="supstyle">' +
        '<label>Support style<select data-el="supportStyle">' +
          '<option value="dynamic" selected>Dynamic (Auto)</option>' +
          '<option value="bay_lattice">Bay Lattice</option>' +
          '<option value="even_branching">Even Branching</option>' +
          '<option value="slim_tree">Slim Tree</option>' +
        '</select></label>' +
        '<p class="hint supstylenote" data-el="styleNote" hidden></p>' +
      '</div>' +
      '<div class="supfeat">' +
        FEATURES.map(([k, label]) => '<label class="chk"><input type="checkbox" data-feat="' + k + '" checked> ' + label + "</label>").join("") +
      "</div>" +
      '<div class="grid2 supsizes supstd">' +
        SIZES.map(([k, label, v, mn, mx, st]) => '<label>' + label + '<input type="number" data-size="' + k + '" value="' + v.toFixed(2) + '" min="' + mn + '" max="' + mx + '" step="' + st + '"></label>').join("") +
      "</div>" +
      '<div class="supdensity">' +
        '<label>Support density<select data-el="densityMode">' +
          '<option value="auto" selected>Auto</option>' +
          '<option value="light">Light</option>' +
          '<option value="balanced">Balanced</option>' +
          '<option value="heavy">Heavy</option>' +
        '</select></label>' +
      '</div>' +
      '<div class="suptopo" data-el="topoCtl" hidden>' +
        '<label class="supslider">Removability priority <span data-el="remVal">0.75</span>' +
          '<input type="range" data-el="rem" min="0" max="1.5" step="0.05" value="0.75"></label>' +
        '<div class="grid2 supsizes">' +
          '<label>Target capability ratio (x)<input type="number" data-el="targetMargin" value="2.0" min="0.5" max="10" step="0.1"></label>' +
          '<label>Tip spacing (mm)<input type="number" data-el="tipSpacing" placeholder="Auto" min="2" max="12" step="0.1"></label>' +
        "</div>" +
        '<label class="chk"><input type="checkbox" data-el="n1" checked> Hard N-1 redundancy</label>' +
      "</div>" +
      '<div class="grid2 supsizes supblade">' +
        '<label>Notched blades<select data-el="bladeMode">' +
          '<option value="auto" selected>Auto</option>' +
          '<option value="on">On</option>' +
          '<option value="off">Off</option>' +
        '</select></label>' +
        '<label>Part type<select data-el="partType">' +
          '<option value="rigid" selected>Rigid</option>' +
          '<option value="flexible">Flexible</option>' +
        '</select></label>' +
      '</div>' +
      '<p class="hint supflexhint" data-el="flexHint" hidden>Flexible parts stay tree-only to prevent warping on release.</p>' +
      '<details class="supadv">' +
        '<summary>Blade and dimple settings</summary>' +
        '<div class="grid2 supsizes supadvbody">' +
          '<label>Tooth pitch (mm)<input type="number" data-adv="bladeToothPitchMm" value="2.40" min="1.2" max="8.0" step="0.1"></label>' +
          '<label>Tooth width (mm)<input type="number" data-adv="bladeToothWidthMm" value="1.20" min="0.4" max="4.0" step="0.1"></label>' +
          '<label>Notch depth (mm)<input type="number" data-adv="bladeNotchDepthMm" value="1.20" min="0.4" max="3.0" step="0.1"></label>' +
          '<label>Blade web (mm)<input type="number" data-adv="bladeThicknessMm" value="0.55" min="0.35" max="1.2" step="0.05"></label>' +
          '<label>Dimple depth (mm)<input type="number" data-adv="dimpleDepthMm" value="0.30" min="0.15" max="0.60" step="0.05"></label>' +
        '</div>' +
      '</details>' +
      '<button type="button" class="btn primary wide" data-act="generate" disabled>Generate supports</button>' +
      '<p class="status" data-el="status"></p>' +
      '<div class="row2 supafter" data-el="after" hidden>' +
        '<button type="button" class="btn secondary supspan" data-act="peel">Run peel check</button>' +
        '<details class="supmoreexports supspan"><summary>More export options</summary><div class="row2">' +
        '<button type="button" class="btn secondary" data-act="exportSup">Export supports STL</button>' +
        '<button type="button" class="btn secondary" data-act="exportAll">Export combined STL</button>' +
        '<button type="button" class="btn secondary supspan" data-act="export3mf">Export .3MF</button>' +
        '</div></details>' +
      "</div>" +
      '<p class="hint supready" data-el="ready" hidden></p>' +
      '<div class="suptouch" data-el="touchBar" hidden>' +
        '<div class="suptouchhead"><span>Touch-up</span><span class="suptouchcount" data-el="touchCount">+0 added, -0 deleted, 0 regraded</span></div>' +
        '<div class="seg suptouchmodes" role="group" aria-label="Touch-up mode">' +
          '<button type="button" data-touch="off" aria-pressed="true">Off</button>' +
          '<button type="button" data-touch="add" aria-pressed="false">Add</button>' +
          '<button type="button" data-touch="delete" aria-pressed="false">Delete</button>' +
          '<button type="button" data-touch="grade" aria-pressed="false">Grade</button>' +
        '</div>' +
        '<div class="supminima" data-el="minimaRow">' +
          '<button type="button" class="btn secondary" data-act="allMinima">Support All Minima</button>' +
          '<span class="supminimanote" data-el="minimaNote"></span>' +
        '</div>' +
        '<div class="suptouchacts">' +
          '<button type="button" class="btn secondary" data-act="touchUndo">Undo</button>' +
          '<button type="button" class="btn secondary" data-act="touchReset">Reset</button>' +
        '</div>' +
      '</div>' +
    "</section>" +
    '<section class="supsec" data-el="gateSec" hidden>' +
      '<div class="supgatehead"><h2>Clearance gate</h2><span class="supbadge" data-el="badge">-</span></div>' +
      '<dl class="supgate">' +
        GATE_ROWS.map(([id, label]) => '<div data-row="' + id + '"><dt>' + label + '</dt><dd><span class="supdot"></span><span data-el="detail">-</span></dd></div>').join("") +
      "</dl>" +
    "</section>" +
    '<section class="supsec" data-el="optSec" hidden>' +
      '<h2>Optimization summary</h2>' +
      '<dl class="kv supstats" data-el="opt"></dl>' +
    "</section>" +
    '<section class="supsec" data-el="statsSec" hidden>' +
      '<h2>Summary</h2>' +
      '<dl class="kv supstats" data-el="stats"></dl>' +
      '<label class="chk supdimchk" data-el="dimRow" hidden><input type="checkbox" data-el="dimChk"> Show dimple markers</label>' +
      '<p class="hint supdimnote" data-el="dimNote" hidden>Exported part STL includes recessed dimples on tagged mating faces.</p>' +
      '<label class="chk supjumpchk" data-el="jumpRow" hidden><input type="checkbox" data-el="jumpChk" checked> Show stiffness jumps</label>' +
    "</section>";
  containerEl.appendChild(root);

  const q = (sel) => root.querySelector(sel);
  const el = {};
  for (const n of root.querySelectorAll("[data-el]")) el[n.dataset.el] = n;
  const genBtn = q('[data-act="generate"]');
  const runner = createSupportRunner();
  const topoRunner = createPhase4Runner();
  let mode = "standard";
  const modeLabel = () => (mode === "topo" ? "Optimize supports" : "Generate supports");

  function setMode(m) {
    if (m !== "standard" && m !== "topo") return mode;
    mode = m;
    for (const b of root.querySelectorAll(".supmode button")) b.setAttribute("aria-pressed", String(b.dataset.mode === mode));
    el.topoCtl.hidden = mode !== "topo";
    root.querySelector(".supfeat").hidden = mode === "topo";
    root.querySelector(".supstd").hidden = mode === "topo";
    if (!busy) genBtn.textContent = modeLabel();
    if (result && result.mode !== mode) el.optSec.hidden = true;
    return mode;
  }
  root.querySelector(".supmode").addEventListener("click", (e) => { const b = e.target.closest("button[data-mode]"); if (b) setMode(b.dataset.mode); });
  el.rem.oninput = () => { el.remVal.textContent = Number(el.rem.value).toFixed(2); };
  function syncFlexHint() {
    if (el.flexHint) el.flexHint.hidden = el.partType.value !== "flexible";
  }
  el.partType.onchange = syncFlexHint;
  syncFlexHint();
  const styleControlledKeys = new Set(["tipDiameterMm", "aestheticTipDiameterMm", "trunkDiameterMm", "enableCrossBracing"]);
  const manualOverrides = new Set();
  for (const inp of root.querySelectorAll("[data-size]")) {
    if (styleControlledKeys.has(inp.dataset.size)) {
      inp.addEventListener("input", () => { manualOverrides.add(inp.dataset.size); });
      inp.addEventListener("change", () => { manualOverrides.add(inp.dataset.size); });
    }
  }
  for (const chk of root.querySelectorAll("[data-feat]")) {
    if (styleControlledKeys.has(chk.dataset.feat)) {
      chk.addEventListener("change", () => { manualOverrides.add(chk.dataset.feat); });
    }
  }
  if (el.supportStyle) {
    el.supportStyle.addEventListener("change", () => {
      manualOverrides.clear();
      if (el.styleNote) {
        const v = el.supportStyle.value;
        if (v === "dynamic") {
          el.styleNote.hidden = true;
          el.styleNote.textContent = "";
        } else {
          el.styleNote.hidden = false;
          el.styleNote.textContent = "Using " + getStyleLabel(v) + ".";
        }
      }
    });
  }

  function readSharedBladeDimpleOptions() {
    const bladeMode = el.bladeMode ? el.bladeMode.value : "auto";
    const supportStyle = el.supportStyle ? el.supportStyle.value : "dynamic";
    const o = {
      supportStyle,
      bladeMode,
      enableDashedBlades: bladeMode !== "off",
      partType: el.partType ? el.partType.value : "rigid",
    };
    for (const inp of root.querySelectorAll("[data-adv]")) {
      const v = parseFloat(inp.value);
      if (Number.isFinite(v) && v > 0) o[inp.dataset.adv] = v;
    }
    return o;
  }

  function readTopoOptions() {
    const tm = parseFloat(el.targetMargin.value);
    return {
      removabilityWeight: Math.max(0, Math.min(1.5, parseFloat(el.rem.value) || 0)),
      targetMargin: Number.isFinite(tm) && tm > 0 ? tm : 2.0,
      redundancyRequired: el.n1.checked,
      ...readSharedBladeDimpleOptions(),
    };
  }

  function showOptimization(res) {
    const o = res.optimization;
    if (!o) { el.optSec.hidden = true; return; }
    el.optSec.hidden = false;
    const rows = [
      ["Volume reduction", "-" + Number(o.volumeReductionPct).toFixed(1) + "% (" + fmtInt(Math.round(o.initialVolumeMm3)) + " -> " + fmtInt(Math.round(o.finalVolumeMm3)) + " mm3)"],
      ["Struts pruned", fmtInt(o.initialStruts) + " -> " + fmtInt(o.finalStruts)],
      ["N-1 survival", Number(o.n1SurvivalPct).toFixed(0) + "%"],
      ["Removability", Number(o.removabilityScore).toFixed(2)],
      ["Runtime", Math.round(res.wallMs ?? o.runtimeMs) + " ms"],
    ];
    el.opt.innerHTML = rows.map(([k, v]) => "<div><dt>" + esc(k) + "</dt><dd>" + esc(v) + "</dd></div>").join("");
  }

  let result = null;       // last worker result
  let generatedFor = null; // { partId, poseKey }
  let busy = false;
  let lastWallMs = 0;

  function readOptions() {
    const o = {};
    const supportStyle = el.supportStyle ? el.supportStyle.value : "dynamic";
    const allowStyleDefaults = supportStyle !== "bay_lattice";
    for (const c of root.querySelectorAll("[data-feat]")) {
      if (allowStyleDefaults && styleControlledKeys.has(c.dataset.feat) && !manualOverrides.has(c.dataset.feat)) continue;
      o[c.dataset.feat] = c.checked;
    }
    o.enableWindowTies = false;
    Object.assign(o, readSharedBladeDimpleOptions());
    for (const inp of root.querySelectorAll("[data-size]")) {
      if (allowStyleDefaults && styleControlledKeys.has(inp.dataset.size) && !manualOverrides.has(inp.dataset.size)) continue;
      const v = parseFloat(inp.value);
      if (Number.isFinite(v) && v > 0) o[inp.dataset.size] = v;
    }
    // The clearance input drives the gate threshold and the generator's routing clearance.
    // Routing clearance keeps the generator default (0.85 mm) unless the user asks for more.
    if (o.gateClearanceMm) o.minClearanceMm = Math.max(0.85, o.gateClearanceMm);
    // Optional tip spacing override (blank = engine or style default).
    const ts = el.tipSpacing ? parseFloat(el.tipSpacing.value) : NaN;
    if (Number.isFinite(ts) && ts > 0) o.tipSpacingMm = ts;
    // Support density: Auto (default) lets the confidence optimizer pick Light, Balanced, or Heavy.
    o.densityMode = el.densityMode ? String(el.densityMode.value || "auto") : "auto";
    return o;
  }

  function setStatus(msg, err = false) { el.status.textContent = msg || ""; el.status.classList.toggle("err", err); }

  function refresh() {
    const inp = getInput ? getInput() : null;
    genBtn.disabled = busy || !inp;
    if (!inp) el.target.textContent = "Load a part to generate supports.";
    else {
      const tags = inp.tags;
      const counts = [0, 0, 0, 0, 0];
      if (tags) for (const v of tags) counts[v]++;
      const tagged = counts.slice(1).reduce((a, b) => a + b, 0);
      el.target.textContent = inp.part.name + " (" + fmtInt(inp.part.triangles) + " faces), " +
        (tagged ? fmtInt(tagged) + " tagged faces" : "no surface tags yet") +
        (counts[3] ? ", " + fmtInt(counts[3]) + " Mating / Dimple" : "") + ".";
    }
    if (result && generatedFor && inp) {
      const stale = generatedFor.partId !== inp.part.id || generatedFor.poseKey !== inp.poseKey || !inp.hasGeneratedSupports;
      el.stale = stale;
      if (stale && !busy) setStatus("The part or its pose changed. Generate supports again.");
    }
    const has = Boolean(result) && Boolean(inp && inp.hasGeneratedSupports);
    el.after.hidden = !has;
    if (el.touchBar) el.touchBar.hidden = !(has && result && result.touchupSnapshot);
    updateReadiness();
  }

  function updateReadiness() {
    if (!el.ready) return;
    const sum = getReadiness ? getReadiness() : null;
    el.ready.hidden = !sum;
    el.ready.textContent = sum ? sum.line + (sum.clearanceIssues && sum.clearanceIssues.length ? " (" + sum.clearanceIssues[0] + ")" : "") : "";
    el.ready.classList.toggle("err", Boolean(sum && (!sum.fitsPlate || sum.peelVerdict === "STOP")));
  }

  function showGate(gate) {
    el.gateSec.hidden = false;
    el.badge.textContent = gate.verdict;
    el.badge.className = "supbadge " + gate.verdict.toLowerCase();
    for (const [id] of GATE_ROWS) {
      const c = (gate.checks || []).find((k) => k.id === id);
      const row = root.querySelector('[data-row="' + id + '"]');
      row.className = c ? c.status.toLowerCase() : "";
      row.querySelector('[data-el="detail"]').textContent = c ? c.detail : "-";
    }
  }

  function showStats(res, wallMs) {
    const s = res.stats;
    el.statsSec.hidden = false;
    const reqStyle = res.requestedStyle || s.requestedStyle || (res.options && res.options.requestedStyle) || "bay_lattice";
    const resStyle = res.resolvedStyle || s.resolvedStyle || (res.options && res.options.resolvedStyle) || reqStyle;
    const styleReason = res.styleReason || s.styleReason || (res.options && res.options.styleReason) || "";
    const styleLabel = getStyleLabel(resStyle) + (reqStyle === "dynamic" ? " (auto)" : "");
    if (el.styleNote) {
      el.styleNote.hidden = !styleLabel;
      el.styleNote.textContent = reqStyle === "dynamic"
        ? "Style: " + styleLabel + (styleReason ? " - " + styleReason : "")
        : "Style: " + styleLabel;
    }
    const rows = [
      ["Style", styleLabel],
      ["Roots", fmtInt(s.rootCount)],
      ["Trunks", fmtInt(s.trunkCount)],
      ["Tips", fmtInt(s.tipCount) + " (" + fmtInt(s.redundantTipCount) + " redundant)"],
      ["Notched blades", s.bladeCount > 0 ? fmtInt(s.bladeCount) + " (" + fmtInt(s.bladeToothCount || 0) + " teeth)" : "0"],
      ["Braces", fmtInt(s.braceCount)],
      ["Rafts", fmtInt(s.raftCount)],
      ["Subflush dimples", fmtInt(s.dimpleCount) + (s.dimpleSkippedCount ? " (" + fmtInt(s.dimpleSkippedCount) + " skipped)" : "")],
      ["Swept arms", s.sweptArmCount !== undefined ? fmtInt(s.sweptArmCount) + " of " + fmtInt((s.sweptArmCount || 0) + (s.straightArmCount || 0)) : "-"],
      ["Part stiffness jumps", s.partDiscontinuityCount ? fmtInt(s.partDiscontinuityCount) + " (z " + (s.partDiscontinuityBandsMm || []).slice(0, 4).map((b) => b[0] === b[1] ? String(b[0]) : b[0] + "-" + b[1]).join(", ") + " mm)" + (s.partDiscontinuityCount > 4 ? " ..." : "") : "0"],
      ["Triangles", fmtInt(s.triCount)],
      ["Runtime", Math.round(res.runtimeMs) + " ms"],
    ];
    el.stats.innerHTML = rows.map(([k, v]) => "<div><dt>" + esc(k) + "</dt><dd>" + esc(v) + "</dd></div>").join("");
    el.dimRow.hidden = !(s.dimpleCount > 0);
    if (el.jumpRow) el.jumpRow.hidden = !(s.partDiscontinuityCount > 0);
    if (el.dimNote) el.dimNote.hidden = !(s.dimpleCount > 0);
    void wallMs;
  }

  async function generate(opts = {}) {
    const signal = opts && opts.signal;
    const inp = getInput ? getInput() : null;
    if (!inp || busy) return null;
    busy = true;
    genBtn.disabled = true;
    genBtn.textContent = "Generating...";
    setStatus("Generating supports...");
    const t0 = performance.now();
    try {
      const runMode = mode;
      let res;
      if (runMode === "topo") {
        setStatus("Optimizing supports...");
        const options = readTopoOptions();
        options.plateBounds = inp.plateBounds;
        options.overhangAngleDeg = inp.overhangAngleDeg;
        options.calibration = getCalibration ? getCalibration() : null;
        res = await topoRunner.run({ op: "topo", positions: inp.positions, tags: inp.tags, options });
        res.threaded = topoRunner.threaded;
      } else {
        const options = readOptions();
        options.plateBounds = inp.plateBounds;
        options.overhangAngleDeg = inp.overhangAngleDeg;
        res = await runner.run({ op: "generate", positions: inp.positions, tags: inp.tags, options });
        res.threaded = runner.threaded;
      }
      if (signal && signal.aborted) { setStatus("Support generation cancelled."); return null; }
      const usedThreaded = res.threaded;
      lastWallMs = performance.now() - t0;
      res.wallMs = Number(lastWallMs.toFixed(1));
      res.mode = runMode;
      result = res;
      generatedFor = { partId: inp.part.id, poseKey: inp.poseKey };
      if (onGenerated) onGenerated(res, inp);
      showGate(res.gate);
      showStats(res, lastWallMs);
      showOptimization(res);
      setStatus((runMode === "topo" ? "Optimized in " : "Generated in ") + Math.round(lastWallMs) + " ms" + (usedThreaded ? "" : " on the main thread") + ".");
      return res;
    } catch (e) {
      if (signal && signal.aborted) setStatus("Support generation cancelled.");
      else setStatus(String((e && e.message) || e), true);
      return null;
    } finally {
      busy = false;
      genBtn.textContent = modeLabel();
      refresh();
    }
  }

  genBtn.onclick = () => generate();

  q('[data-act="peel"]').onclick = async () => { if (onRunPeel) await onRunPeel(); };

  q('[data-act="exportSup"]').onclick = () => {
    const m = getExportMeshes ? getExportMeshes() : null;
    if (!m || !m.supports || !m.supports.length) return null;
    const buf = encodeBinarySTL(m.supports, "Support Studio supports");
    download(buf, "support_studio_supports.stl");
    return buf;
  };

  q('[data-act="exportAll"]').onclick = () => {
    const m = getExportMeshes ? getExportMeshes() : null;
    if (!m) return null;
    const parts = (m.parts || []).filter((p) => p && p.length);
    const sup = m.supports && m.supports.length ? [m.supports] : [];
    const all = parts.concat(sup);
    if (!all.length) return null;
    const n = all.reduce((a, p) => a + p.length, 0);
    const merged = new Float32Array(n);
    let off = 0;
    for (const p of all) { merged.set(p, off); off += p.length; }
    const buf = encodeBinarySTL(merged, "Support Studio part and supports");
    download(buf, "support_studio_combined.stl");
    return buf;
  };

  q('[data-act="export3mf"]').onclick = () => {
    const m = getExportMeshes ? getExportMeshes() : null;
    if (!m) return null;
    // Part (dimpled geometry when dimples were carved) and supports stay separate named objects.
    const parts = (m.parts || []).filter((p) => p && p.length);
    const objects = [];
    parts.forEach((p, i) => objects.push(...singlePartObjects({ partPositions: p, partName: parts.length > 1 ? "Part " + (i + 1) : "Part" })));
    if (m.supports && m.supports.length) objects.push({ name: "Supports", role: "support", positions: m.supports });
    if (!objects.length) return null;
    const out = build3MF(objects, { title: "Support Studio part and supports" });
    download(out.bytes, "support_studio_part_supports.3mf", "model/3mf");
    return out;
  };

  let touchMode = "off";
  function setTouchMode(mode) {
    if (!["off", "add", "delete", "grade"].includes(mode)) return touchMode;
    touchMode = mode;
    for (const b of root.querySelectorAll("[data-touch]")) b.setAttribute("aria-pressed", String(b.dataset.touch === touchMode));
    if (onTouchupMode) onTouchupMode(touchMode);
    return touchMode;
  }
  root.addEventListener("click", (e) => {
    const b = e.target.closest("[data-touch]");
    if (b) setTouchMode(b.dataset.touch);
  });
  const undoBtn = root.querySelector('[data-act="touchUndo"]');
  const resetBtn = root.querySelector('[data-act="touchReset"]');
  if (undoBtn) undoBtn.onclick = () => { if (onTouchupUndo) onTouchupUndo(); };
  if (resetBtn) resetBtn.onclick = () => { if (onTouchupReset) onTouchupReset(); };
  const minimaBtn = root.querySelector('[data-act="allMinima"]');
  if (minimaBtn) minimaBtn.onclick = () => { if (onSupportAllMinima) onSupportAllMinima(); };

  el.dimChk.onchange = () => { if (onDimplePreview) onDimplePreview(el.dimChk.checked); };
  if (el.jumpChk) el.jumpChk.onchange = () => { if (onStiffnessJumpsToggle) onStiffnessJumpsToggle(el.jumpChk.checked); };

  return {
    root,
    runner,
    topoRunner,
    generate,
    cancel() { runner.cancel(); if (topoRunner && topoRunner.cancel) topoRunner.cancel(); },
    setMode,
    get mode() { return mode; },
    refresh,
    updateReadiness,
    readOptions,
    get result() { return result; },
    get busy() { return busy; },
    elements: { genBtn, status: el.status, badge: el.badge, dimChk: el.dimChk, jumpChk: el.jumpChk, bladeMode: el.bladeMode, partType: el.partType },
    setTouchupStatus(text) {
      if (el.touchCount) el.touchCount.textContent = text || "+0 added, -0 deleted, 0 regraded";
    },
    setTouchMode,
    get touchMode() { return touchMode; },
    clear() {
      result = null; generatedFor = null;
      setTouchMode("off");
      if (el.touchBar) el.touchBar.hidden = true;
      el.after.hidden = true; el.gateSec.hidden = true; el.statsSec.hidden = true; el.optSec.hidden = true;
      setStatus("");
      refresh();
    },
  };
}
