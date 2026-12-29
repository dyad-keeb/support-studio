// mc_ui.js - Phase 5 Parallel Web Worker Monte Carlo Print Confidence + Collapsible Remote Offload UI.

import { aggregateMonteCarloTrials, prepareMonteCarloModel, runMonteCarloBatch, computeWeibullTransitionStats } from "./engine/monte_carlo.js";
import { optimizeToTargetConfidence } from "./engine/confidence_optimizer.js";
import {
  saveJobResult,
  loadJobResult,
  getOffloadConfig,
  setOffloadConfig,
  testRemoteEndpoint,
  runWithOffload,
} from "./compute_offload.js";

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
const f1 = (v) => (Number.isFinite(Number(v)) ? Number(v).toFixed(1) : "-");
const f2 = (v) => (Number.isFinite(Number(v)) ? Number(v).toFixed(2) : "-");

function desiredWorkerCount() {
  const hc = typeof navigator !== "undefined" && navigator.hardwareConcurrency ? navigator.hardwareConcurrency : 2;
  return Math.max(1, Math.min(4, hc));
}

function createWorkerPool(size) {
  const workers = [];
  let seq = 0;
  const pending = new Map();

  function spawn() {
    if (workers.length || typeof Worker === "undefined") return;
    const url = new URL("./mc_worker.js", import.meta.url);
    for (let i = 0; i < size; i++) {
      try {
        const w = new Worker(url, { type: "module" });
        w.onmessage = (ev) => {
          const { id, ok, result, error, progress, pct, detail, heartbeat, bestPct } = ev.data || {};
          const p = pending.get(id);
          if (!p) return;
          if (progress) { if (p.onProgress) p.onProgress({ pct, detail, heartbeat, bestPct }); return; }
          pending.delete(id);
          ok ? p.resolve(result) : p.reject(new Error(error));
        };
        w.onerror = (e) => {
          const err = new Error((e && e.message) || "Monte Carlo worker stopped unexpectedly.");
          for (const p of pending.values()) p.reject(err);
          pending.clear();
          const idx = workers.indexOf(w);
          if (idx >= 0) workers.splice(idx, 1);
          try { w.terminate(); } catch {}
        };
        w.onmessageerror = () => {
          const err = new Error("Worker message failed. The browser may have run out of memory.");
          for (const p of pending.values()) p.reject(err);
          pending.clear();
        };
        workers.push(w);
      } catch {
        break;
      }
    }
  }

  function call(workerIdx, req, onProgress = null) {
    spawn();
    if (!workers.length) {
      return new Promise((resolve, reject) => setTimeout(() => {
        try {
          if (req.op === "mc_prepare") resolve(prepareMonteCarloModel(req.input));
          else if (req.op === "mc_batch") resolve(runMonteCarloBatch(req));
          else if (req.op === "confidence_opt") resolve(optimizeToTargetConfidence({ ...(req.input || {}), onProgress }));
          else reject(new Error("Unsupported fallback op"));
        } catch (e) { reject(e); }
      }, 0));
    }
    const w = workers[workerIdx % workers.length];
    const id = ++seq;
    return new Promise((resolve, reject) => {
      pending.set(id, { resolve, reject, onProgress });
      w.postMessage({ ...req, id });
    });
  }

  return {
    get count() { spawn(); return Math.max(1, workers.length); },
    call,
    cancel() {
      for (const w of workers) { try { w.terminate(); } catch {} }
      workers.length = 0;
      const err = new Error("Cancelled");
      for (const p of pending.values()) p.reject(err);
      pending.clear();
    },
    dispose() {
      for (const w of workers) w.terminate();
      workers.length = 0;
      pending.clear();
    },
  };
}

/**
 * @param {object} o
 * @param {HTMLElement} o.containerEl
 * @param {Function} o.getInput  () => { partPositions, supportPositions, neighborPositions, calibration, vat, resin, contacts } | null
 */
export function createMonteCarloUI({ containerEl, getInput, getOptimizeInput, onResult, onHeatmapToggle, onOptimized, formatRotation } = {}) {
  const wrap = document.createElement("div");
  wrap.className = "mcwrap";
  wrap.innerHTML =
    '<section class="mcsec" id="mcSection">' +
      '<div class="calhead"><h2>Print confidence (Monte Carlo)</h2><span class="supbadge" data-el="ciPill">-</span></div>' +
      '<div class="grid2 mccontrols">' +
        '<label>Trials<select data-el="trials">' +
          '<option value="100">100</option>' +
          '<option value="200" selected>200</option>' +
          '<option value="500">500</option>' +
        '</select></label>' +
        '<label>Uncertainty<select data-el="preset">' +
          '<option value="tight">Tight</option>' +
          '<option value="typical" selected>Typical</option>' +
          '<option value="aged_film">Aged film</option>' +
        '</select></label>' +
      '</div>' +
      '<button type="button" class="btn primary wide mcrun" data-act="run">Run confidence check</button>' +
      '<p class="status" data-el="status">Run a Monte Carlo check to estimate print survival across film, resin, and leveling scatter.</p>' +
      '<div class="mcres" data-el="results" hidden>' +
        '<div class="mchead">' +
          '<div class="mcprob" data-el="prob">-</div>' +
          '<div class="mcmeta">' +
            '<div class="mcmargins" data-el="margins">-</div>' +
            '<div class="mcsub" data-el="meta">-</div>' +
          '</div>' +
        '</div>' +
        '<div class="mcblock">' +
          '<div class="mclabel">Top failure modes by Z height</div>' +
          '<ul class="mclist" data-el="modes"></ul>' +
        '</div>' +
        '<div class="mcblock">' +
          '<div class="mclabel">Risk drivers</div>' +
          '<div class="mcbars" data-el="drivers"></div>' +
        '</div>' +
      '</div>' +
      '<label class="chk mcheat" hidden data-el="heatWrap"><input type="checkbox" data-el="heatChk"> Show confidence heatmap</label>' +
      '<div class="mcopt" id="mcOptSection">' +
        '<div class="calhead"><h3 class="mcoptTitle">Auto-optimize to target</h3><span class="supbadge" data-el="optBadge" hidden>-</span></div>' +
        '<div class="grid2 mccontrols">' +
          '<label>Target<select data-el="optTarget">' +
            '<option value="0.80">80%</option>' +
            '<option value="0.90" selected>90%</option>' +
            '<option value="0.95">95%</option>' +
          '</select></label>' +
          '<label>Max passes<select data-el="optPasses">' +
            '<option value="3">3</option>' +
            '<option value="5" selected>5</option>' +
            '<option value="8">8</option>' +
            '<option value="12">12</option>' +
            '<option value="16">16</option>' +
            '<option value="20">20</option>' +
          '</select></label>' +
        '</div>' +
        '<label class="chk"><input type="checkbox" data-el="optOrient" checked> Explore orientations</label>' +
        '<button type="button" class="btn secondary wide mcoptbtn" data-act="optimize">Optimize to target</button>' +
        '<p class="status" data-el="optStatus"></p>' +
        '<div class="mcoptres" data-el="optResults" hidden>' +
          '<div class="mcsub" data-el="optMeta"></div>' +
          '<p class="hint mcbottleneck" data-el="optBottleneck" hidden></p>' +
          '<ul class="mclist mcopthist" data-el="optLog"></ul>' +
        '</div>' +
      '</div>' +
    '</section>' +
    '<details class="offloadsec" id="offloadSection">' +
      '<summary>Background offload</summary>' +
      '<div class="offloadbody">' +
        '<label class="chk"><input type="checkbox" data-el="offloadEnabled"> Use remote worker</label>' +
        '<label class="offloadfield">Endpoint URL<input type="url" data-el="offloadUrl" placeholder="http://127.0.0.1:8787"></label>' +
        '<label class="offloadfield">Bearer token (optional)<input type="password" data-el="offloadToken" placeholder="Optional token"></label>' +
        '<button type="button" class="btn secondary wide" data-act="testOffload">Test connection</button>' +
        '<p class="status" data-el="offloadStatus">Local Web Workers (default)</p>' +
      '</div>' +
    '</details>';
  containerEl.appendChild(wrap);

  const el = {};
  for (const n of wrap.querySelectorAll("[data-el]")) el[n.dataset.el] = n;
  const runBtn = wrap.querySelector('[data-act="run"]');
  const optBtn = wrap.querySelector('[data-act="optimize"]');
  const testBtn = wrap.querySelector('[data-act="testOffload"]');

  const pool = createWorkerPool(desiredWorkerCount());
  let busy = false;
  let lastResult = null;
  let lastOptResult = null;

  function setStatus(msg, err = false) {
    el.status.textContent = msg || "";
    el.status.classList.toggle("err", err);
  }

  function setOptStatus(msg, err = false) {
    el.optStatus.textContent = msg || "";
    el.optStatus.classList.toggle("err", err);
  }

  function setOffloadStatus(msg, err = false) {
    el.offloadStatus.textContent = msg || "";
    el.offloadStatus.classList.toggle("err", err);
  }

  function syncOffloadUI() {
    const cfg = getOffloadConfig();
    el.offloadEnabled.checked = cfg.enabled;
    el.offloadUrl.value = cfg.url;
    el.offloadToken.value = cfg.token;
    if (!cfg.enabled || !cfg.url) {
      setOffloadStatus("Local Web Workers (default)");
    } else {
      setOffloadStatus("Remote worker enabled: " + cfg.url);
    }
  }

  function saveOffloadFromInputs() {
    const cfg = setOffloadConfig({
      enabled: el.offloadEnabled.checked,
      url: el.offloadUrl.value,
      token: el.offloadToken.value,
    });
    if (!cfg.enabled || !cfg.url) {
      setOffloadStatus("Local Web Workers (default)");
    } else {
      setOffloadStatus("Remote worker enabled: " + cfg.url);
    }
  }

  el.offloadEnabled.addEventListener("change", saveOffloadFromInputs);
  el.offloadUrl.addEventListener("change", saveOffloadFromInputs);
  el.offloadToken.addEventListener("change", saveOffloadFromInputs);

  testBtn.addEventListener("click", async () => {
    saveOffloadFromInputs();
    const cfg = getOffloadConfig();
    setOffloadStatus("Checking endpoint...");
    const r = await testRemoteEndpoint(cfg.url, cfg.token);
    setOffloadStatus(r.message, !r.ok);
  });

  function hasProfile(res) { return Boolean(res && Array.isArray(res.confidenceByZ) && res.confidenceByZ.length); }

  function renderResult(res, restored = false) {
    if (!res) {
      el.results.hidden = true;
      el.heatWrap.hidden = true;
      el.ciPill.textContent = "-";
      el.ciPill.className = "supbadge";
      return;
    }
    el.results.hidden = false;
    el.heatWrap.hidden = !hasProfile(res);
    const pct = Number(res.successPct ?? (res.successProbability * 100));
    const band = pct >= 85 ? "pass" : pct >= 50 ? "warn" : "stop";
    el.prob.textContent = f1(pct) + "%";
    el.prob.className = "mcprob " + band;

    const ciLo = res.ciLowPct !== undefined ? res.ciLowPct : (res.ciLow * 100);
    const ciHi = res.ciHighPct !== undefined ? res.ciHighPct : (res.ciHigh * 100);
    el.ciPill.textContent = "95% CI " + Math.round(ciLo) + "-" + Math.round(ciHi) + "%";
    el.ciPill.className = "supbadge " + band;

    const md = res.marginDistribution || {};
    el.margins.textContent = "Capability ratio p05 " + f2(md.p05) + "x | median " + f2(md.p50) + "x | p95 " + f2(md.p95) + "x";
    const srcLabel = res.source === "remote-worker" ? "remote worker" : (res.workerCount || 1) + " local workers";
    el.meta.textContent =
      (res.trialCount || 0) + " trials (" + (res.preset || "typical").replace("_", " ") + ") in " +
      Math.round(res.elapsedMs || 0) + " ms on " + srcLabel + (restored ? " (restored)" : "");

    // Failure modes by Z height
    const modes = res.failureModesByZ || [];
    if (!modes.length) {
      el.modes.innerHTML = '<li class="mcempty">No peel failures across ' + esc(res.trialCount) + " trials.</li>";
    } else {
      el.modes.innerHTML = modes.map((m) =>
        '<li><span class="mcz">' + esc(m.zBand) + '</span>' +
        '<span class="mcmode">' + esc(m.modeLabel || m.mode) + '</span>' +
        '<span class="mcshare">' + f1(m.failureSharePct) + "% (" + f2(m.meanMargin) + "x)</span></li>"
      ).join("");
    }

    // Risk drivers bars
    const drivers = res.sensitivityDrivers || [];
    el.drivers.innerHTML = drivers.map((d) => {
      const w = Math.max(2, Math.min(100, Number(d.impactPct) || 0));
      return '<div class="mcbar">' +
        '<div class="mcbarhead"><span>' + esc(d.label) + '</span><span>' + f1(d.impactPct) + '%</span></div>' +
        '<div class="mcbartrack"><div class="mcbarfill" style="width:' + w + '%"></div></div>' +
      '</div>';
    }).join("");
  }

  async function runLocalParallel(inp, trialCount, preset, seed) {
    const t0 = performance.now();
    const prep = await pool.call(0, { op: "mc_prepare", input: inp });
    const workerCount = pool.count;
    const basePer = Math.floor(trialCount / workerCount);
    const rem = trialCount % workerCount;
    const tasks = [];
    for (let w = 0; w < workerCount; w++) {
      const count = basePer + (w < rem ? 1 : 0);
      if (count <= 0) continue;
      tasks.push(pool.call(w, {
        op: "mc_batch",
        model: prep,
        trialCount: count,
        seed,
        preset,
        passMargin: 1.0,
        gridStepMm: 4.5,
        workerIndex: w,
      }));
    }
    const batches = await Promise.all(tasks);
    const allTrials = [];
    for (const b of batches) {
      for (let i = 0; i < b.length; i++) allTrials.push(b[i]);
    }
    return aggregateMonteCarloTrials(allTrials, {
      workerCount,
      elapsedMs: performance.now() - t0,
      seed,
      preset,
      passMargin: 1.0,
      layerZMm: (prep.layers || []).map((l) => Number(l.zMm)),
      contactCoords: (prep.contacts || []).map((c) => ({ longMm: c.longMm, shortMm: c.shortMm, zMm: c.zMm })),
      printability: inp.printability || null,
      supportGate: inp.supportGate || null,
      source: "local-workers",
      // Unified physics: nominal margin on the Peel-tab layers with the same plan contacts,
      // plus brittle-resin Weibull transition-fracture stats.
      unifiedNominal: prep.unifiedNominal || null,
      weibullTransition: computeWeibullTransitionStats(prep, allTrials, seed, preset),
    });
  }

  async function run(overrideOpts = {}) {
    const signal = overrideOpts && overrideOpts.signal;
    const inp = getInput ? getInput() : null;
    if (!inp || !inp.partPositions || inp.partPositions.length < 9) {
      setStatus("Load a part before running print confidence.", true);
      return null;
    }
    if (busy) return null;
    busy = true;
    runBtn.disabled = true;
    runBtn.textContent = "Running trials...";

    const trialCount = Number(overrideOpts.trialCount ?? el.trials.value) || 200;
    const preset = String(overrideOpts.preset ?? el.preset.value) || "typical";
    const seed = overrideOpts.seed !== undefined ? Number(overrideOpts.seed) : 20261221;
    setStatus("Running " + trialCount + " Monte Carlo trials...");

    try {
      const payload = {
        ...inp,
        trialCount,
        preset,
        seed,
      };
      const res = await runWithOffload(
        "monte_carlo",
        payload,
        () => runLocalParallel(inp, trialCount, preset, seed)
      );
      if (signal && signal.aborted) { setStatus("Monte Carlo cancelled."); return null; }
      lastResult = res;
      renderResult(res, false);
      if (hasProfile(res)) el.heatChk.checked = true;
      if (onResult) onResult(res, { restored: false, showHeatmap: hasProfile(res) && el.heatChk.checked });
      await saveJobResult("monte_carlo", res);
      if (res.fallbackReason) {
        setStatus("Remote worker unavailable (" + res.fallbackReason + "); completed locally on " + res.workerCount + " workers.");
      } else if (res.source === "remote-worker") {
        setStatus("Completed on remote worker in " + Math.round(res.elapsedMs || 0) + " ms.");
      } else {
        setStatus("Completed " + res.trialCount + " trials across " + res.workerCount + " workers in " + Math.round(res.elapsedMs || 0) + " ms.");
      }
      return res;
    } catch (e) {
      if (signal && signal.aborted) setStatus("Monte Carlo cancelled.");
      else setStatus("Monte Carlo failed: " + e.message, true);
      return null;
    } finally {
      busy = false;
      runBtn.disabled = false;
      runBtn.textContent = "Run confidence check";
    }
  }

  function fmtRot(rot) {
    if (!rot) return "(0, 0, 0)";
    const d = formatRotation ? formatRotation(rot) : [rot.rx || 0, rot.ry || 0, rot.rz || 0];
    return "(" + Math.round(d[0]) + ", " + Math.round(d[1]) + ", " + Math.round(d[2]) + ")";
  }

  function renderOptResult(res, restored = false) {
    if (!res) {
      el.optResults.hidden = true;
      el.optBadge.hidden = true;
      return;
    }
    el.optResults.hidden = false;
    el.optBadge.hidden = false;
    const pct = res.summary ? res.summary.overallPct : (res.monteCarlo?.successPct ?? 0);
    if (res.targetAchieved) {
      el.optBadge.textContent = "Target met: " + Math.round(pct) + "%";
      el.optBadge.className = "supbadge pass";
    } else {
      el.optBadge.textContent = "Best achievable: " + Math.round(pct) + "%";
      el.optBadge.className = "supbadge warn";
    }
    const minZ = res.summary ? res.summary.minZPct : 0;
    el.optMeta.textContent =
      "Explored " + (res.basinsExplored || 1) + " orientation basin" + ((res.basinsExplored || 1) === 1 ? "" : "s") +
      " | Winning rot " + fmtRot(res.winningPose?.rotationDeg) +
      " | Worst Z " + f1(minZ) + "% | " + Math.round(res.elapsedMs || 0) + " ms" + (restored ? " (restored)" : "");

    if (res.bottleneck) {
      el.optBottleneck.textContent = res.bottleneck;
      el.optBottleneck.hidden = false;
    } else {
      el.optBottleneck.hidden = true;
    }

    const log = res.iterations || [];
    el.optLog.innerHTML = log.map((it) =>
      '<li><span class="mcz">#' + esc(it.step) + " " + esc(fmtRot(it.rotationDeg)) + '</span>' +
      '<span class="mcmode" title="' + esc(it.action) + '">' + esc(it.action) + '</span>' +
      '<span class="mcshare">' + Math.round(it.overallPct) + "% / Z " + Math.round(it.minZPct) + "%</span></li>"
    ).join("");
  }

  async function optimize(overrideOpts = {}) {
    const signal = overrideOpts && overrideOpts.signal;
    const inp = getOptimizeInput ? getOptimizeInput() : (getInput ? getInput() : null);
    if (!inp || (!inp.basePositions && !inp.partPositions)) {
      setOptStatus("Load a part before optimizing.", true);
      return null;
    }
    if (busy) return null;
    busy = true;
    runBtn.disabled = true;
    optBtn.disabled = true;
    optBtn.textContent = "Optimizing...";

    const targetConfidence = Number(overrideOpts.targetConfidence ?? el.optTarget.value) || 0.90;
    const maxIterations = Number(overrideOpts.maxIterations ?? el.optPasses.value) || 5;
    const allowOrientationChange = overrideOpts.allowOrientationChange !== undefined ? Boolean(overrideOpts.allowOrientationChange) : el.optOrient.checked;
    const preset = String(overrideOpts.preset ?? el.preset.value) || "typical";
    const seed = overrideOpts.seed !== undefined ? Number(overrideOpts.seed) : 20261221;

    setOptStatus("Searching diverse orientation basins...");
    let lastProgressAt = Date.now();
    let lastDetail = "Searching diverse orientation basins...";
    let lastBestPct = null;
    let lastCheckpointAt = 0;
    let wasHidden = false;
    let wakeLock = null;
    let stallTimer = null;
    const requestWakeLock = async () => {
      try {
        if (typeof navigator !== "undefined" && navigator.wakeLock && typeof document !== "undefined" && document.visibilityState === "visible") {
          wakeLock = await navigator.wakeLock.request("screen");
        }
      } catch {}
    };
    const onVisibility = () => {
      if (typeof document === "undefined") return;
      if (document.visibilityState === "hidden") {
        wasHidden = true;
      } else {
        requestWakeLock();
        if (wasHidden && Date.now() - lastProgressAt > 15000) {
          setOptStatus("Returned from background. Waiting for solve to resume...");
        }
      }
    };
    if (typeof document !== "undefined") document.addEventListener("visibilitychange", onVisibility);
    await requestWakeLock();
    // Progress-resettable watchdog: never kills a solve that is still reporting progress.
    // If no heartbeat arrives for 45 s (or 20 s after backgrounding), update the status honestly.
    const scheduleWatchdog = () => {
      if (stallTimer) clearTimeout(stallTimer);
      stallTimer = setTimeout(() => {
        if (!busy) return;
        const idleMs = Date.now() - lastProgressAt;
        if (wasHidden && idleMs >= 20000) {
          const note = "Solve may have been paused in the background. Waiting to resume, or tap Cancel and Solve again.";
          setOptStatus(note);
          if (typeof overrideOpts.onProgress === "function") overrideOpts.onProgress({ pct: null, detail: note, heartbeat: true });
        } else if (idleMs >= 45000) {
          const note = "Still working: " + lastDetail;
          setOptStatus(note);
          if (typeof overrideOpts.onProgress === "function") overrideOpts.onProgress({ pct: null, detail: note, heartbeat: true });
        }
        scheduleWatchdog();
      }, 15000);
    };
    scheduleWatchdog();
    try {
      const payload = {
        ...inp,
        basePositions: inp.basePositions || inp.partPositions,
        worldPositions: inp.worldPositions || inp.partPositions,
        targetConfidence,
        maxIterations,
        allowOrientationChange,
        preset,
        seed,
      };
      const res = await runWithOffload(
        "confidence_opt",
        payload,
        () => pool.call(0, { op: "confidence_opt", input: payload }, (info) => {
          lastProgressAt = Date.now();
          if (info && info.detail) {
            lastDetail = info.detail;
            setOptStatus(info.detail);
          }
          if (info && Number.isFinite(Number(info.bestPct))) {
            lastBestPct = Number(info.bestPct);
          }
          if (Date.now() - lastCheckpointAt > 5000) {
            lastCheckpointAt = Date.now();
            saveJobResult("confidence_opt_progress", {
              inProgress: true,
              pct: info ? info.pct : null,
              detail: lastDetail,
              bestPct: lastBestPct,
              updatedAt: Date.now(),
            }).catch(() => {});
          }
          scheduleWatchdog();
          if (typeof overrideOpts.onProgress === "function") overrideOpts.onProgress(info);
        }),
        { timeoutMs: 600000 }
      );
      if (signal && signal.aborted) { setOptStatus("Optimization cancelled."); return null; }
      if (res.winningSupports && res.winningSupports.positions && !(res.winningSupports.positions instanceof Float32Array)) {
        res.winningSupports.positions = Float32Array.from(res.winningSupports.positions);
      }
      lastOptResult = res;
      renderOptResult(res, false);

      if (res.monteCarlo) {
        lastResult = res.monteCarlo;
        renderResult(res.monteCarlo, false);
        if (hasProfile(res.monteCarlo)) el.heatChk.checked = true;
        await saveJobResult("monte_carlo", res.monteCarlo);
      }
      await saveJobResult("confidence_opt", {
        targetAchieved: res.targetAchieved,
        targetConfidence: res.targetConfidence,
        winningPose: res.winningPose,
        summary: res.summary,
        basinsExplored: res.basinsExplored,
        iterations: res.iterations,
        bottleneck: res.bottleneck,
        elapsedMs: res.elapsedMs,
      });

      if (signal && signal.aborted) { setOptStatus("Optimization cancelled."); return null; }
      if (onOptimized) await onOptimized(res, { signal });
      if (res.monteCarlo && onResult) onResult(res.monteCarlo, { restored: false, showHeatmap: hasProfile(res.monteCarlo) && el.heatChk.checked });

      setOptStatus(
        (res.targetAchieved ? "Target met (" + f1(res.summary.overallPct) + "%)" : "Best achievable " + f1(res.summary.overallPct) + "%") +
        " across " + res.basinsExplored + " basins in " + (res.elapsedMs / 1000).toFixed(1) + " s."
      );
      return res;
    } catch (e) {
      if (signal && signal.aborted) {
        setOptStatus("Optimization canceled.");
      } else if (wasHidden) {
        const bestNote = lastBestPct !== null ? " Best reached before stopping: " + f1(lastBestPct) + "%." : "";
        setOptStatus("The browser stopped the solve in the background." + bestNote + " Tap Solve to try again.", true);
      } else {
        const bestNote = lastBestPct !== null ? " Best reached: " + f1(lastBestPct) + "%." : "";
        setOptStatus("Optimization failed: " + e.message + bestNote, true);
      }
      return null;
    } finally {
      if (stallTimer) clearTimeout(stallTimer);
      if (typeof document !== "undefined") document.removeEventListener("visibilitychange", onVisibility);
      if (wakeLock) { try { wakeLock.release(); } catch {} wakeLock = null; }
      saveJobResult("confidence_opt_progress", { inProgress: false, bestPct: lastBestPct, updatedAt: Date.now() }).catch(() => {});
      busy = false;
      runBtn.disabled = false;
      optBtn.disabled = false;
      optBtn.textContent = "Optimize to target";
    }
  }

  async function restore() {
    const savedOpt = await loadJobResult("confidence_opt");
    if (savedOpt && savedOpt.iterations) {
      lastOptResult = savedOpt;
      renderOptResult(savedOpt, true);
    }
    const saved = await loadJobResult("monte_carlo");
    if (saved && saved.trialCount) {
      lastResult = saved;
      renderResult(saved, true);
      if (hasProfile(saved)) el.heatChk.checked = true;
      if (onResult) onResult(saved, { restored: true, showHeatmap: hasProfile(saved) && el.heatChk.checked });
      setStatus("Restored last confidence result from browser storage.");
      return true;
    }
    return false;
  }

  runBtn.addEventListener("click", () => run());
  optBtn.addEventListener("click", () => optimize());
  el.heatChk.addEventListener("change", () => { if (onHeatmapToggle) onHeatmapToggle(el.heatChk.checked); });
  syncOffloadUI();
  restore();

  return {
    el: wrap,
    run,
    optimize,
    cancelRun() { pool.cancel(); },
    restore,
    get result() { return lastResult; },
    get optResult() { return lastOptResult; },
    get busy() { return busy; },
    get heatmapChecked() { return Boolean(el.heatChk && el.heatChk.checked && !el.heatWrap.hidden); },
    setHeatmapChecked(v) { el.heatChk.checked = Boolean(v); },
    dispose() { pool.dispose(); wrap.remove(); },
  };
}
