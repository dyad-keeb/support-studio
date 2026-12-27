// mc_worker.js - Phase 5 Parallel Web Worker for Monte Carlo trials & Multi-Part Plate Layout.
// ES module worker. Also importable from Node for tests.

import {
  prepareMonteCarloModel,
  runMonteCarloBatch,
  runMonteCarloSim,
} from "./engine/monte_carlo.js";

import {
  evaluatePlateLayout,
  optimizePlateLayout,
} from "./engine/plate_layout.js";

import {
  optimizeToTargetConfidence,
} from "./engine/confidence_optimizer.js";

export async function runMcWorkerTask(req, onProgress = null) {
  const op = req?.op || "mc_batch";

  if (op === "mc_prepare") {
    return prepareMonteCarloModel(req.input || {});
  }

  if (op === "mc_batch") {
    return runMonteCarloBatch({
      model: req.model,
      trialCount: req.trialCount,
      seed: req.seed,
      preset: req.preset,
      passMargin: req.passMargin,
      gridStepMm: req.gridStepMm,
      workerIndex: req.workerIndex,
    });
  }

  if (op === "mc_full") {
    return runMonteCarloSim(req.input || {});
  }

  if (op === "plate_eval") {
    return evaluatePlateLayout(req.parts, req.vatConfig, req.calibration, req.options || {});
  }

  if (op === "plate_opt") {
    return optimizePlateLayout(req.parts, req.vatConfig, req.calibration, req.options || {});
  }

  if (op === "confidence_opt") {
    return await optimizeToTargetConfidence({ ...(req.input || {}), onProgress });
  }

  throw new Error("Unknown Phase 5 worker op: " + op);
}

if (typeof WorkerGlobalScope !== "undefined" && typeof self !== "undefined" && self instanceof WorkerGlobalScope) {
  self.onmessage = async (ev) => {
    const req = ev.data || {};
    try {
      const onProg = (info) => self.postMessage({ id: req.id, progress: true, pct: info.pct, detail: info.detail, heartbeat: Boolean(info.heartbeat), bestPct: info.bestPct });
      const result = await runMcWorkerTask(req, onProg);
      const transfer = result?.winningSupports?.positions instanceof Float32Array ? [result.winningSupports.positions.buffer] : [];
      self.postMessage({ id: req.id, ok: true, result }, transfer);
    } catch (e) {
      self.postMessage({ id: req.id, ok: false, error: String((e && e.message) || e) });
    }
  };
}
