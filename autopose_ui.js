// autopose_ui.js - Phase 4 Auto-Pose section for the Pose tab.
// Runs searchAutoPose in phase4_worker.js (module Web Worker), with a main-thread fallback.

import { runPhase4Job } from "./phase4_worker.js";
import { saveJobResult, loadJobResult } from "./compute_offload.js";

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
const f1 = (v) => (Number.isFinite(Number(v)) ? Number(v).toFixed(1) : "-");
const f2 = (v) => (Number.isFinite(Number(v)) ? Number(v).toFixed(2) : "-");
const f0 = (v) => (Number.isFinite(Number(v)) ? Math.round(Number(v)).toLocaleString("en-US") : "-");

export function createPhase4Runner(workerUrl = new URL("./phase4_worker.js", import.meta.url)) {
  let worker = null, started = false, seq = 0;
  const pending = new Map();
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
        for (const p of pending.values()) p.reject(new Error(e.message || "Phase 4 worker failed."));
        pending.clear();
        worker = null;
      };
    } catch { worker = null; }
  }
  return {
    get threaded() { ensureWorker(); return Boolean(worker); },
    run(request) {
      ensureWorker();
      if (!worker) return new Promise((resolve, reject) => setTimeout(() => { try { resolve(runPhase4Job(request)); } catch (e) { reject(e); } }, 0));
      const id = ++seq;
      return new Promise((resolve, reject) => {
        pending.set(id, { resolve, reject });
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

/**
 * @param {object} o
 * @param {HTMLElement} o.containerEl   element that receives the Auto-Pose section
 * @param {Function} o.getInput         () => { part, positions (base frame), tags, plateBounds } | null
 * @param {Function} o.getCalibration   () => calibration profile
 * @param {Function} o.onApplyPose      (recommendation) => void
 */
export function createAutoPoseUI({ containerEl, getInput, getCalibration, onApplyPose, formatRotation } = {}) {
  const sec = document.createElement("section");
  sec.className = "apsec";
  sec.innerHTML =
    '<div class="calhead"><h2>Auto-Pose</h2><button type="button" class="calpill" data-el="calPill" data-act="editCal">Assumed baseline</button></div>' +
    '<div id="autoPoseHost" class="aphost"></div>' +
    '<label class="chk"><input type="checkbox" data-el="offCenter" checked> Allow off-center plate shift</label>' +
    '<label class="chk"><input type="checkbox" data-el="yaw" checked> Allow yaw search</label>' +
    '<button type="button" class="btn primary wide apfind" data-act="find" disabled>Find best poses</button>' +
    '<p class="status" data-el="status"></p>' +
    '<div class="apcards" data-el="cards" hidden></div>' +
    '<p class="hint" data-el="baseNote" hidden></p>';
  containerEl.appendChild(sec);

  const el = {};
  for (const n of sec.querySelectorAll("[data-el]")) el[n.dataset.el] = n;
  const findBtn = sec.querySelector('[data-act="find"]');
  const runner = createPhase4Runner();
  let result = null;
  let busy = false;
  let appliedRank = null;
  let lastWallMs = 0;

  function setStatus(msg, err = false) { el.status.textContent = msg || ""; el.status.classList.toggle("err", err); }

  function refresh() {
    const inp = getInput ? getInput() : null;
    findBtn.disabled = busy || !inp;
    if (!inp && !busy) setStatus("Load a part to search for poses.");
    else if (inp && !busy && !result && (!el.status.textContent || el.status.textContent === "Load a part to search for poses.")) setStatus("Ready to search for poses.");
  }

  function supportLine(r) {
    const s = r && r.supportability;
    if (!s) return "";
    return '<span class="apsupp">Cosmetic down ' + f0(s.cosmeticDownwardAreaMm2) + ' mm2, blade runs ' + f0(s.bladeRunLengthMm) +
      ' mm, peel proxy ' + f2(s.peelMarginProxy) + ', suction ' + f1(s.suctionCupScore) + '</span>';
  }

  function cardHtml(r) {
    const rot = r.rotationDeg, off = r.offsetMm;
    const disp = formatRotation ? formatRotation(rot) : [rot.rx, rot.ry, rot.rz];
    const drx = disp[0], dry = disp[1], drz = disp[2];
    const rawLabel = String(r.label || "Pose");
    const dispLabel = /^Tilt\s+-?\d+\/-?\d+\/-?\d+/.test(rawLabel)
      ? rawLabel.replace(/^Tilt\s+-?\d+\/-?\d+\/-?\d+/, "Tilt " + Math.round(drx) + "/" + Math.round(dry) + "/" + Math.round(drz))
      : rawLabel;
    const band = r.peelMargin >= 3 ? "pass" : r.peelMargin >= 1 ? "warn" : "stop";
    return '<button type="button" class="apcard' + (appliedRank === r.rank ? " applied" : "") + '" data-rank="' + r.rank + '">' +
      '<span class="aptop"><span class="aprank">#' + r.rank + '</span><span class="aplabel">' + esc(dispLabel) + '</span>' +
      '<span class="apmargin ' + band + '">' + f2(r.peelMargin) + 'x</span></span>' +
      '<span class="apgrid">' +
        '<span>Rotation (' + f0(drx) + ", " + f0(dry) + ", " + f0(drz) + ")</span>" +
        '<span>Offset (' + f1(off.x) + ", " + f1(off.y) + ") mm</span>" +
        '<span>Peak area ' + f0(r.peakAreaMm2) + " mm2</span>" +
        '<span>Height ' + f1(r.heightMm) + " mm</span>" +
        '<span>No-Touch overhang ' + f1(r.noTouchOverhangMm2) + " mm2</span>" +
        '<span>' + (Number.isFinite(Number(r.successPct)) ? 'Success ' + Math.round(Number(r.successPct)) + '%' : esc(r.verdict || '')) + '</span>' +
        supportLine(r) +
      "</span></button>";
  }

  function render() {
    if (!result) { el.cards.hidden = true; el.baseNote.hidden = true; return; }
    el.cards.innerHTML = result.recommendations.map(cardHtml).join("");
    el.cards.hidden = !result.recommendations.length;
    const b = result.baseline;
    el.baseNote.hidden = !b;
    if (b) el.baseNote.textContent = "Current loaded pose: " + f2(b.peelMargin) + "x" + (Number.isFinite(Number(b.successPct)) ? ", Success " + Math.round(Number(b.successPct)) + "%" : "") + " (" + b.verdict + "). Tap a card to apply it.";
  }

  async function find(opts = {}) {
    const signal = opts && opts.signal;
    const inp = getInput ? getInput() : null;
    if (!inp || busy) return null;
    busy = true;
    appliedRank = null;
    findBtn.disabled = true;
    findBtn.textContent = "Searching...";
    setStatus("Searching orientations and plate positions...");
    const t0 = performance.now();
    try {
      const res = await runner.run({
        op: "autopose",
        positions: inp.positions,
        tags: inp.tags || inp.faceTags || null,
        faceTags: inp.faceTags || inp.tags || null,
        options: {
          calibration: getCalibration ? getCalibration() : null,
          topK: 3,
          allowOffCenter: el.offCenter.checked,
          allowYawSearch: el.yaw.checked,
          plateBounds: inp.plateBounds || null,
          faceTags: inp.faceTags || inp.tags || null,
        },
      });
      if (signal && signal.aborted) { setStatus("Auto-Pose cancelled."); return null; }
      lastWallMs = performance.now() - t0;
      res.wallMs = Number(lastWallMs.toFixed(1));
      res.threaded = runner.threaded;
      result = res;
      render();
      saveJobResult("autopose", res);
      setStatus("Found " + res.recommendations.length + " poses in " + Math.round(lastWallMs) + " ms, refined to 1 deg" + (runner.threaded ? "" : " on the main thread") + ".");
      return res;
    } catch (e) {
      if (signal && signal.aborted) setStatus("Auto-Pose cancelled.");
      else setStatus(String((e && e.message) || e), true);
      return null;
    } finally {
      busy = false;
      findBtn.textContent = "Find best poses";
      refresh();
    }
  }

  findBtn.onclick = () => find();
  el.cards.addEventListener("click", (e) => {
    const c = e.target.closest(".apcard");
    if (!c || !result) return;
    const rec = result.recommendations.find((r) => r.rank === Number(c.dataset.rank));
    if (!rec) return;
    if (onApplyPose) onApplyPose(rec);
    appliedRank = rec.rank;
    render();
    setStatus("Applied pose #" + rec.rank + " (" + f2(rec.peelMargin) + "x).");
  });

  loadJobResult("autopose").then((saved) => {
    if (saved && Array.isArray(saved.recommendations) && saved.recommendations.length && !result) {
      result = saved;
      render();
    }
  });

  return {
    root: sec,
    runner,
    find,
    cancel() { runner.cancel(); },
    refresh,
    render,
    elements: el,
    get result() { return result; },
    get busy() { return busy; },
    get appliedRank() { return appliedRank; },
    clear() { result = null; appliedRank = null; setStatus(""); render(); refresh(); },
  };
}
