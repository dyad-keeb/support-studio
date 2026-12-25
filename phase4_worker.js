// phase4_worker.js - Phase 4 Auto-Pose search and topology optimization off the main thread.
// ES module worker. Also importable from Node for tests: the pure pipeline is exported as
// runPhase4Job(request), and the worker listener only attaches inside a real worker scope.
//
// Coordinates: printer frame, origin at the front-left LCD corner, +X right, +Y back, Z up. Units mm.
//
// Request (postMessage):
//   { id, op: 'autopose', positions: Float32Array, tags: Uint8Array | null, options: { calibration, allowYawSearch, allowOffCenter, ... } }
//   { id, op: 'topo',     positions: Float32Array, tags: Uint8Array | null, options: { calibration, removabilityWeight, targetMargin, redundancyRequired, ... } }
// Response:
//   { id, ok: true, result } or { id, ok: false, error }

import { searchAutoPose } from "./engine/autopose.js";
import { optimizeSupports } from "./engine/topo_optimizer.js";

const now = () => (typeof performance !== "undefined" ? performance.now() : Date.now());

function plain(o) {
  const out = {};
  for (const k of Object.keys(o || {})) {
    const v = o[k];
    if (typeof v !== "function") out[k] = v;
  }
  return out;
}

function calSummary(c) {
  if (!c) return null;
  return { status: c.status, tipTearStrengthMPa: c.tipTearStrengthMPa, adhesionStressMPa: c.adhesionStressMPa, T_short: c.T_short, alpha: c.alpha, peelSpeedMode: c.peelSpeedMode };
}

export function runPhase4Job(req) {
  const t0 = now();
  const op = req.op || "autopose";
  const positions = req.positions;
  const tags = req.tags || req.faceTags || (req.options && req.options.faceTags) || null;
  const options = { ...(req.options || {}) };
  delete options.onProgress;

  if (op === "autopose") {
    const res = searchAutoPose({ positions, faceTags: tags }, options);
    return {
      op,
      baseline: res.baseline,
      recommendations: res.recommendations,
      candidatesEvaluated: res.candidatesEvaluated,
      angleSweep: res.angleSweep || null,
      calibrationUsed: calSummary(res.calibration),
      runtimeMs: res.runtimeMs,
      wallMs: Number((now() - t0).toFixed(1)),
    };
  }

  if (op === "topo") {
    const res = optimizeSupports({ positions, faceTags: tags }, options);
    return {
      op,
      positions: res.positions,
      triCount: res.triCount,
      stats: plain(res.stats),
      optimization: plain(res.optimization),
      gate: res.gate,
      peelContacts: res.peelContacts,
      printability: res.printability,
      bladeAudit: res.bladeAudit || null,
      dimpleAudit: res.dimpleAudit || null,
      blades: res.blades || [],
      dimples: res.dimples,
      skippedDimples: res.skippedDimples || [],
      calibrationUsed: calSummary(res.calibration),
      tips: res.tips.map((t) => ({ x: t.x, y: t.y, z: t.z, tag: t.tag, trunkCount: (t.trunkIds || []).length })),
      runtimeMs: Number((now() - t0).toFixed(1)),
    };
  }

  throw new Error("Unknown Phase 4 job: " + op);
}

export function collectTransferables(result) {
  const list = [];
  if (result.positions && ArrayBuffer.isView(result.positions)) list.push(result.positions.buffer);
  return list;
}

if (typeof WorkerGlobalScope !== "undefined" && typeof self !== "undefined" && self instanceof WorkerGlobalScope) {
  self.onmessage = (ev) => {
    const req = ev.data || {};
    try {
      const result = runPhase4Job(req);
      self.postMessage({ id: req.id, ok: true, result }, collectTransferables(result));
    } catch (e) {
      self.postMessage({ id: req.id, ok: false, error: String((e && e.message) || e) });
    }
  };
}
