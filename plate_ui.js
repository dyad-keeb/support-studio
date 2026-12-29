// plate_ui.js - Phase 5 Multi-Part Plate Proximity & Load Balancing UI for the Pose tab.

import { runMcWorkerTask } from "./mc_worker.js";
import { runWithOffload } from "./compute_offload.js";

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
const f1 = (v) => (Number.isFinite(Number(v)) ? Number(v).toFixed(1) : "-");
const f2 = (v) => (Number.isFinite(Number(v)) ? Number(v).toFixed(2) : "-");

function createPlateWorker() {
  let worker = null, started = false, seq = 0;
  const pending = new Map();
  function ensure() {
    if (worker || started || typeof Worker === "undefined") return;
    started = true;
    try {
      worker = new Worker(new URL("./mc_worker.js", import.meta.url), { type: "module" });
      worker.onmessage = (ev) => {
        const { id, ok, result, error } = ev.data || {};
        const p = pending.get(id);
        if (!p) return;
        pending.delete(id);
        ok ? p.resolve(result) : p.reject(new Error(error));
      };
      worker.onerror = (e) => {
        for (const p of pending.values()) p.reject(new Error(e.message || "Plate worker failed."));
        pending.clear();
        worker = null;
      };
    } catch { worker = null; }
  }
  return {
    run(req) {
      ensure();
      if (!worker) {
        return new Promise((resolve, reject) => setTimeout(() => {
          try { resolve(runMcWorkerTask(req)); } catch (e) { reject(e); }
        }, 0));
      }
      const id = ++seq;
      return new Promise((resolve, reject) => {
        pending.set(id, { resolve, reject });
        worker.postMessage({ ...req, id });
      });
    },
    dispose() { if (worker) worker.terminate(); worker = null; started = false; pending.clear(); },
  };
}

/**
 * @param {object} o
 * @param {HTMLElement} o.containerEl
 * @param {Function} o.getInput        () => { parts: [{ id, name, positions }], vatConfig, calibration } | null
 * @param {Function} o.onApplyOffsets  (offsets) => void
 * @param {Function} o.onExport3MF     () => export the arranged plate as one multi-object .3mf
 */
export function createPlateLayoutUI({ containerEl, getInput, onApplyOffsets, onExport3MF } = {}) {
  const sec = document.createElement("section");
  sec.className = "platesec";
  sec.id = "plateLayoutSection";
  sec.innerHTML =
    '<div class="calhead"><h2>Plate layout</h2><span class="supbadge" data-el="badge">-</span></div>' +
    '<dl class="kv platestats" data-el="stats">' +
      '<div><dt>Active parts</dt><dd data-el="count">0</dd></div>' +
      '<div><dt>Min inter-part gap</dt><dd data-el="gap">-</dd></div>' +
      '<div><dt>Load balance</dt><dd data-el="balance">-</dd></div>' +
      '<div><dt>Worst capability ratio</dt><dd data-el="margin">-</dd></div>' +
    '</dl>' +
    '<label class="chk platelock"><input type="checkbox" data-el="lockRot"> Lock rotation</label>' +
    '<button type="button" class="btn secondary wide platebtn" data-act="balance" disabled>Balance plate</button>' +
    '<p class="status" data-el="status"></p>' +
    '<button type="button" class="btn secondary wide platebtn" data-act="export3mf" disabled>Export plate .3MF</button>';
  containerEl.appendChild(sec);

  const el = {};
  for (const n of sec.querySelectorAll("[data-el]")) el[n.dataset.el] = n;
  const balBtn = sec.querySelector('[data-act="balance"]');
  const worker = createPlateWorker();
  let busy = false;
  let lastResult = null;
  let evalSeq = 0;

  function setStatus(msg, err = false) {
    el.status.textContent = msg || "";
    el.status.classList.toggle("err", err);
  }

  function setBadge(status) {
    const s = String(status || "-").toUpperCase();
    el.badge.textContent = s;
    el.badge.className = "supbadge" + (s === "PASS" ? " pass" : s === "WARN" ? " warn" : s === "STOP" ? " stop" : "");
  }

  function renderEval(ev) {
    if (!ev) {
      el.count.textContent = "0";
      el.gap.textContent = "-";
      el.balance.textContent = "-";
      el.margin.textContent = "-";
      setBadge("-");
      return;
    }
    el.count.textContent = String(ev.partCount);
    el.gap.textContent = ev.minInterPartGapMm === null ? "Single part" : f1(ev.minInterPartGapMm) + " mm";
    el.balance.textContent = f1(ev.loadBalanceScore) + "%";
    el.margin.textContent = f2(ev.worstPartPeelMargin) + "x";
    setBadge(ev.status);
  }

  async function refresh() {
    const inp = getInput ? getInput() : null;
    const parts = inp && Array.isArray(inp.parts) ? inp.parts : [];
    balBtn.disabled = busy || parts.length < 2;
    expBtn.disabled = !parts.length;
    el.count.textContent = String(parts.length);

    if (!parts.length) {
      renderEval(null);
      setStatus("Load a part to check plate clearance.");
      return;
    }
    if (parts.length === 1) {
      el.gap.textContent = "Single part";
      el.balance.textContent = "-";
      el.margin.textContent = "-";
      setBadge("-");
      setStatus("Duplicate or open another part to balance a multi-part plate.");
      return;
    }

    const seq = ++evalSeq;
    try {
      const ev = await worker.run({
        op: "plate_eval",
        parts: parts.map((p) => ({ id: p.id, name: p.name, positions: p.positions.slice() })),
        vatConfig: inp.vatConfig,
        calibration: inp.calibration,
        options: { minGapMm: 6.0, wallMarginMm: 4.0 },
      });
      if (seq !== evalSeq) return;
      renderEval(ev);
      if (ev.issues && ev.issues.length) setStatus(ev.issues[0], ev.status === "STOP");
      else setStatus(parts.length + " parts on plate. Tap Balance plate to optimize spacing.");
    } catch (e) {
      if (seq !== evalSeq) return;
      setStatus("Plate check failed: " + e.message, true);
    }
  }

  async function balance() {
    const inp = getInput ? getInput() : null;
    if (!inp || !inp.parts || inp.parts.length < 2 || busy) return null;
    busy = true;
    balBtn.disabled = true;
    balBtn.textContent = "Balancing...";
    setStatus("Optimizing multi-part plate spacing and peel balance...");
    try {
      const payload = {
        parts: inp.parts.map((p) => ({ id: p.id, name: p.name, positions: p.positions.slice() })),
        vatConfig: inp.vatConfig,
        calibration: inp.calibration,
        options: { minGapMm: 6.0, wallMarginMm: 4.0 },
      };
      const res = await runWithOffload(
        "plate_layout",
        payload,
        () => worker.run({ op: "plate_opt", ...payload })
      );
      lastResult = res;
      if (onApplyOffsets && res.offsets) onApplyOffsets(res.offsets, res);
      renderEval(res.after);
      const srcNote = res.source === "remote-worker" ? " [remote]" : "";
      setStatus(
        "Balanced " + res.after.partCount + " parts: gap " + f1(res.minInterPartGapAfterMm) +
        " mm, worst capability ratio " + f2(res.worstPartPeelMarginAfter) + "x (was " + f2(res.worstPartPeelMarginBefore) +
        "x), " + Math.round(res.runtimeMs || 0) + " ms" + srcNote + "."
      );
      return res;
    } catch (e) {
      setStatus("Plate balance failed: " + e.message, true);
      return null;
    } finally {
      busy = false;
      balBtn.textContent = "Balance plate";
      const cur = getInput ? getInput() : null;
      balBtn.disabled = !(cur && cur.parts && cur.parts.length >= 2);
    }
  }

  const expBtn = sec.querySelector('[data-act="export3mf"]');
  expBtn.addEventListener("click", () => { if (onExport3MF) onExport3MF(); });
  balBtn.addEventListener("click", balance);
  refresh();

  return {
    el: sec,
    refresh,
    balance,
    get lockRotation() { const c = el.lockRot; return Boolean(c && c.checked); },
    get result() { return lastResult; },
    dispose() { worker.dispose(); sec.remove(); },
  };
}
