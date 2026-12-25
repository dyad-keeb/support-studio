// support_worker.js - Phase 3 support generation and clearance gate off the main thread.
// ES module worker. Also importable from Node for tests: the pure pipeline is exported as
// runSupportJob(request), and the worker listener only attaches inside a real worker scope.
//
// Coordinates: printer frame, origin at the front-left LCD corner, +X right, +Y back, Z up. Units mm.
//
// Request (postMessage):
//   { id, op: 'generate', positions: Float32Array (world, 9 floats per triangle), tags: Uint8Array | null, options }
//   { id, op: 'gate',     positions, tags, support: { positions, ...supportResult fields }, options }
//   { id, op: 'dimples',  positions, dimples }
// Response:
//   { id, ok: true, result } or { id, ok: false, error }
//   generate result: { positions (support triangles), stats, gate, peelContacts, dimples, options, runtimeMs,
//                      generateMs, gateMs, threaded-safe plain objects }

import { generateSupports, applyRecessedDimples } from "./engine/support_generator.js";
import { runClearanceGate } from "./engine/clearance_gate.js";

const now = () => (typeof performance !== "undefined" ? performance.now() : Date.now());

function plainStats(s) {
  const out = {};
  for (const k of Object.keys(s || {})) out[k] = s[k];
  return out;
}

function compactDiscontinuities(sup) {
  const rep = sup && (sup.stiffnessReport || sup.stiffnessRefinement);
  const bands = rep && Array.isArray(rep.partDiscontinuities) ? rep.partDiscontinuities : [];
  return bands.map((b) => ({
    zLoMm: Number(b.zLoMm), zHiMm: Number(b.zHiMm),
    zMidMm: Number.isFinite(Number(b.zMidMm)) ? Number(b.zMidMm) : (Number(b.zLoMm) + Number(b.zHiMm)) / 2,
    severity: b.severity || "low",
  }));
}

export function runSupportJob(req) {
  const t0 = now();
  const op = req.op || "generate";
  const positions = req.positions;
  const tags = req.tags || null;

  if (op === "dimples") {
    const d = applyRecessedDimples(positions, req.dimples || [], tags);
    return {
      op,
      previewPositions: d.previewPositions,
      cutterPositions: d.cutterPositions,
      dimpleCount: d.dimpleCount,
      recessedVertexCount: d.recessedVertexCount,
      runtimeMs: Number((now() - t0).toFixed(1)),
    };
  }

  if (op === "gate") {
    const gate = runClearanceGate({ positions, tags }, req.support, { ...(req.options || {}), tags });
    return { op, gate, runtimeMs: Number((now() - t0).toFixed(1)) };
  }

  const opts = { ...(req.options || {}), tags };
  const tg = now();
  const sup = generateSupports({ positions, tags }, opts);
  const generateMs = Number((now() - tg).toFixed(1));
  const tc = now();
  const gate = runClearanceGate({ positions, tags }, sup, {
    tags,
    minClearanceMm: opts.gateClearanceMm ?? opts.minClearanceMm,
    plateBounds: opts.plateBounds,
  });
  const gateMs = Number((now() - tc).toFixed(1));

  return {
    op: "generate",
    positions: sup.positions,
    triCount: sup.triCount,
    stats: plainStats(sup.stats),
    // Compact part stiffness-jump bands (with severity) so the readiness chip and risk lists match the stats.
    partDiscontinuities: compactDiscontinuities(sup),
    gate,
    peelContacts: sup.peelContacts,
    printability: sup.printability,
    bladeAudit: sup.bladeAudit || null,
    dimpleAudit: sup.dimpleAudit || null,
    blades: sup.blades || [],
    dimples: sup.dimples,
    skippedDimples: sup.skippedDimples || [],
    tips: sup.tips.map((t) => ({ x: t.x, y: t.y, z: t.z, tag: t.tag, trunkCount: t.trunkIds.length })),
    touchupSnapshot: sup.touchupSnapshot || null,
    roots: sup.roots.map((r) => ({ x: r.x ?? r.rootX, y: r.y ?? r.rootY })),
    requestedStyle: sup.requestedStyle || "bay_lattice",
    resolvedStyle: sup.resolvedStyle || "bay_lattice",
    styleReason: sup.styleReason || "",
    styleMetrics: sup.styleMetrics || null,
    options: {
      supportStyle: sup.options.supportStyle || "bay_lattice",
      requestedStyle: sup.requestedStyle || "bay_lattice",
      resolvedStyle: sup.resolvedStyle || "bay_lattice",
      styleReason: sup.styleReason || "",
      tipDiameterMm: sup.options.tipDiameterMm,
      aestheticTipDiameterMm: sup.options.aestheticTipDiameterMm,
      trunkDiameterMm: sup.options.trunkDiameterMm,
      minClearanceMm: sup.options.minClearanceMm,
    },
    generateMs,
    gateMs,
    runtimeMs: Number((now() - t0).toFixed(1)),
  };
}

export function collectTransferables(result) {
  const list = [];
  for (const k of ["positions", "previewPositions", "cutterPositions"]) {
    const a = result[k];
    if (a && ArrayBuffer.isView(a) && !list.includes(a.buffer)) list.push(a.buffer);
  }
  return list;
}

// Worker listener: only inside a dedicated worker.
if (typeof WorkerGlobalScope !== "undefined" && typeof self !== "undefined" && self instanceof WorkerGlobalScope) {
  self.onmessage = (ev) => {
    const req = ev.data || {};
    try {
      const result = runSupportJob(req);
      self.postMessage({ id: req.id, ok: true, result }, collectTransferables(result));
    } catch (e) {
      self.postMessage({ id: req.id, ok: false, error: String((e && e.message) || e) });
    }
  };
}
