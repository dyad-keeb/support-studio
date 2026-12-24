// verify_contoured_rafts.mjs - Verification for Increment 3 contoured, slimmer base rafts
// Pure-JS Node test suite (no browser required).

import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import path from "node:path";

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, "..");

const { generateSupports, pointMinDistToGrid, buildPartSpatialGrid, DEFAULT_SUPPORT_OPTIONS } =
  await import(path.join(webRoot, "engine/support_generator.js"));
const { runClearanceGate } = await import(path.join(webRoot, "engine/clearance_gate.js"));

let pass = 0;
let fail = 0;
const check = (name, ok, detail = "") => {
  ok ? pass++ : fail++;
  console.log((ok ? "PASS " : "FAIL ") + name + (detail ? " - " + detail : ""));
};

function parseBinSTL(buf) {
  const dv = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
  const n = dv.getUint32(80, true);
  const out = new Float32Array(n * 9);
  let o = 84;
  for (let t = 0; t < n; t++) {
    o += 12;
    for (let k = 0; k < 9; k++) { out[t * 9 + k] = dv.getFloat32(o, true); o += 4; }
    o += 2;
  }
  return out;
}
const load = (fp) => parseBinSTL(readFileSync(fp));

function centerOnPlate(pos, px, py, rz = 0) {
  let p = pos;
  if (rz === 90) { p = pos.slice(); for (let i = 0; i < p.length; i += 3) { const x = p[i], y = p[i + 1]; p[i] = -y; p[i + 1] = x; } }
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity, minZ = Infinity;
  for (let i = 0; i < p.length; i += 3) {
    minX = Math.min(minX, p[i]); maxX = Math.max(maxX, p[i]);
    minY = Math.min(minY, p[i + 1]); maxY = Math.max(maxY, p[i + 1]);
    minZ = Math.min(minZ, p[i + 2]);
  }
  const out = p.slice();
  for (let i = 0; i < out.length; i += 3) { out[i] += px - 0.5 * (minX + maxX); out[i + 1] += py - 0.5 * (minY + maxY); out[i + 2] -= minZ; }
  return out;
}

function meshVolume(pos) {
  let V = 0;
  for (let t = 0; t < pos.length; t += 9) {
    const ax = pos[t], ay = pos[t + 1], az = pos[t + 2], bx = pos[t + 3], by = pos[t + 4], bz = pos[t + 5], cx = pos[t + 6], cy = pos[t + 7], cz = pos[t + 8];
    V += (ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx)) / 6;
  }
  return V;
}

// Closed 2-manifold check with consistent orientation on a triangle soup.
function topology(pos) {
  const edges = new Map();
  const faces = new Map();
  const key = (i) => pos[i].toFixed(4) + "," + pos[i + 1].toFixed(4) + "," + pos[i + 2].toFixed(4);
  let degenerate = 0;
  for (let t = 0; t < pos.length; t += 9) {
    const k = [key(t), key(t + 3), key(t + 6)];
    if (k[0] === k[1] || k[1] === k[2] || k[0] === k[2]) { degenerate++; continue; }
    const fk = k.slice().sort().join("|");
    faces.set(fk, (faces.get(fk) || 0) + 1);
    for (let e = 0; e < 3; e++) {
      const a = k[e], b = k[(e + 1) % 3];
      const ek = a < b ? a + "|" + b : b + "|" + a;
      if (!edges.has(ek)) edges.set(ek, []);
      edges.get(ek).push(a < b ? 1 : -1);
    }
  }
  let open = 0, nonManifold = 0, badOrientation = 0, duplicateFaces = 0;
  for (const v of edges.values()) {
    if (v.length === 1) open++;
    else if (v.length !== 2) nonManifold++;
    else if (v[0] === v[1]) badOrientation++;
  }
  for (const c of faces.values()) if (c > 1) duplicateFaces += c - 1;
  return { open, nonManifold, badOrientation, duplicateFaces, degenerate, tris: pos.length / 9 };
}

const inTri = (ax, ay, bx, by, cx, cy, x, y) => {
  const d1 = (x - bx) * (ay - by) - (ax - bx) * (y - by);
  const d2 = (x - cx) * (by - cy) - (bx - cx) * (y - cy);
  const d3 = (x - ax) * (cy - ay) - (cx - ax) * (y - ay);
  const neg = d1 < -1e-9 || d2 < -1e-9 || d3 < -1e-9;
  const pos = d1 > 1e-9 || d2 > 1e-9 || d3 > 1e-9;
  return !(neg && pos);
};

// Bottom footprint (faces lying in z = 0) of one raft.
function bottomFootprint(rf) {
  const p = rf.positions;
  const tris = [];
  const edges = new Map();
  for (let t = 0; t < p.length; t += 9) {
    if (Math.abs(p[t + 2]) > 1e-5 || Math.abs(p[t + 5]) > 1e-5 || Math.abs(p[t + 8]) > 1e-5) continue;
    const v = [[p[t], p[t + 1]], [p[t + 3], p[t + 4]], [p[t + 6], p[t + 7]]];
    tris.push(v);
    for (let e = 0; e < 3; e++) {
      const a = v[e], b = v[(e + 1) % 3];
      const ka = a[0].toFixed(4) + "," + a[1].toFixed(4), kb = b[0].toFixed(4) + "," + b[1].toFixed(4);
      const k = ka < kb ? ka + "|" + kb : kb + "|" + ka;
      if (!edges.has(k)) edges.set(k, { n: 0, a, b });
      edges.get(k).n++;
    }
  }
  const boundary = [...edges.values()].filter((e) => e.n === 1);
  return {
    tris,
    boundary,
    contains: (x, y) => tris.some((v) => inTri(v[0][0], v[0][1], v[1][0], v[1][1], v[2][0], v[2][1], x, y)),
  };
}

function distSeg(px, py, a, b) {
  const dx = b[0] - a[0], dy = b[1] - a[1];
  let t = (dx * dx + dy * dy) > 1e-12 ? ((px - a[0]) * dx + (py - a[1]) * dy) / (dx * dx + dy * dy) : 0;
  t = Math.max(0, Math.min(1, t));
  return Math.hypot(px - a[0] - t * dx, py - a[1] - t * dy);
}

// Outward scraper lip: boundary vertices of the top face (z = zTop) must lie outside the bottom footprint.
function flareAudit(rf) {
  const p = rf.positions;
  const zT = rf.zTop;
  const topEdges = new Map();
  for (let t = 0; t < p.length; t += 9) {
    if (Math.abs(p[t + 2] - zT) > 1e-5 || Math.abs(p[t + 5] - zT) > 1e-5 || Math.abs(p[t + 8] - zT) > 1e-5) continue;
    const ks = [0, 1, 2].map((q) => p[t + 3 * q].toFixed(4) + "," + p[t + 3 * q + 1].toFixed(4));
    for (let e = 0; e < 3; e++) {
      const a = ks[e], b = ks[(e + 1) % 3];
      const k = a < b ? a + "|" + b : b + "|" + a;
      topEdges.set(k, (topEdges.get(k) || 0) + 1);
    }
  }
  const verts = new Set();
  for (const [k, c] of topEdges) if (c === 1) for (const q of k.split("|")) verts.add(q);
  const fp = bottomFootprint(rf);
  let outside = 0, notOutside = 0;
  for (const v of verts) {
    const [x, y] = v.split(",").map(Number);
    const inside = fp.contains(x, y);
    const onBoundary = fp.boundary.some((e) => distSeg(x, y, e.a, e.b) < 1e-3);
    if (!inside && !onBoundary) outside++; else notOutside++;
  }
  return { total: verts.size, outside, notOutside };
}

function raftAnchors(sup) {
  const anchors = [];
  for (const r of sup.roots || []) anchors.push({ x: r.x, y: r.y, kind: "root" });
  for (const bl of sup.blades || []) {
    if (bl.feedMode === "raft") for (const s of bl.spineSamples || []) anchors.push({ x: s.x, y: s.y, kind: "blade" });
  }
  return anchors;
}

function unconnectedIslandTips(sup) {
  return (sup.tips || []).filter((t) => (t.source === "mesh_minima" || t.source === "slice_island") && (!t.trunkIds || t.trunkIds.length === 0)).length;
}

const G = "/workspace/pose_research/tournament/gauntlet_v2/posed/";
const parts = [
  { id: "r1_cheburashka", pos: load(G + "r1_cheburashka_posed.stl") },
  { id: "r3_turbine", pos: load(G + "r3_turbine_posed.stl") },
  { id: "r2_xy_joint", pos: load(G + "r2_xy_joint_posed.stl") },
  { id: "d45_rigid", pos: load(path.join(webRoot, "samples/ripple_case_right_D45_part.stl")) },
  { id: "cat_low", pos: centerOnPlate(load("/workspace/cat_sculpture/grooming_cat_v2_90mm_solid.stl"), 116.5, 71, 0) },
  { id: "cat_low_0090", pos: centerOnPlate(load("/workspace/cat_sculpture/grooming_cat_v2_90mm_solid.stl"), 116.5, 71, 90) },
];

check("default_contoured_raft_enabled", DEFAULT_SUPPORT_OPTIONS.contouredRaft === true, "contouredRaft=" + DEFAULT_SUPPORT_OPTIONS.contouredRaft);

for (const part of parts) {
  const opts = { supportStyle: "dynamic", bladeMode: "auto" };
  const sup = generateSupports({ positions: part.pos }, opts);
  const legacy = generateSupports({ positions: part.pos }, { ...opts, contouredRaft: false });
  const rafts = sup.rafts || [];

  check(part.id + "_contoured_rafts_generated", rafts.length > 0 && rafts.every((r) => r.contoured && r.positions), "rafts=" + rafts.length);

  // Manifold / watertight raft solids, z range
  let topoOk = rafts.length > 0, zOk = rafts.length > 0;
  const topoNotes = [];
  let zMin = Infinity, zMax = -Infinity;
  for (const rf of rafts) {
    const tp = topology(rf.positions);
    topoNotes.push("open=" + tp.open + " nm=" + tp.nonManifold + " badOrient=" + tp.badOrientation + " dup=" + tp.duplicateFaces + " degen=" + tp.degenerate);
    if (tp.open || tp.nonManifold || tp.badOrientation || tp.duplicateFaces || tp.degenerate) topoOk = false;
    for (let i = 2; i < rf.positions.length; i += 3) { zMin = Math.min(zMin, rf.positions[i]); zMax = Math.max(zMax, rf.positions[i]); }
  }
  if (!(zMin === 0 && zMax <= 0.85 + 1e-6)) zOk = false;
  check(part.id + "_raft_manifold", topoOk, topoNotes.join(" | "));
  check(part.id + "_raft_z0_and_height_le_0p85", zOk, "zMin=" + zMin.toFixed(3) + " zMax=" + zMax.toFixed(3));

  const gate = runClearanceGate({ positions: part.pos, tags: null }, sup, {});
  check(part.id + "_support_mesh_watertight", gate.metrics.watertight === true && gate.metrics.openBoundaryEdges === 0,
    "watertight=" + gate.metrics.watertight + " open=" + gate.metrics.openBoundaryEdges);

  // Outward scraper-lip flare
  let fl = { total: 0, outside: 0, notOutside: 0 };
  for (const rf of rafts) { const f = flareAudit(rf); fl.total += f.total; fl.outside += f.outside; fl.notOutside += f.notOutside; }
  const flarePct = fl.total ? (100 * fl.outside) / fl.total : 0;
  // Where the lip is trimmed back for part clearance the cut side is vertical, so allow a tiny share there.
  check(part.id + "_raft_outward_scraper_lip", fl.total > 0 && flarePct >= 95.0,
    "topBoundaryVerts=" + fl.total + " outsideBottomFootprint=" + fl.outside + " (" + flarePct.toFixed(2) + "%)");

  // Root and blade anchor seating inside the bottom footprint, with margin to its edge
  const anchors = raftAnchors(sup);
  const fps = rafts.map(bottomFootprint);
  let unseated = 0, minMargin = Infinity;
  for (const a of anchors) {
    let seated = false, m = 0;
    for (const fp of fps) {
      if (!fp.contains(a.x, a.y)) continue;
      seated = true;
      let d = Infinity;
      for (const e of fp.boundary) d = Math.min(d, distSeg(a.x, a.y, e.a, e.b));
      m = Math.max(m, d);
    }
    if (!seated) unseated++;
    else minMargin = Math.min(minMargin, m);
  }
  check(part.id + "_roots_and_blade_anchors_seated_in_raft", anchors.length > 0 && unseated === 0 && minMargin >= 0.5,
    "anchors=" + anchors.length + " unseated=" + unseated + " minMarginToRaftEdge=" + (Number.isFinite(minMargin) ? minMargin.toFixed(2) : "n/a") + " mm");

  // Raft resin reduction vs legacy convex-hull pad (derived from total support volume difference)
  const contouredRaftVol = rafts.reduce((s, r) => s + (r.volumeMm3 || 0), 0);
  const legacyRaftVol = meshVolume(legacy.positions) - (meshVolume(sup.positions) - contouredRaftVol);
  const reductionPct = 100 * (1 - contouredRaftVol / legacyRaftVol);
  check(part.id + "_raft_resin_reduction_vs_legacy", legacyRaftVol > 0 && reductionPct >= 35,
    "legacyRaft=" + legacyRaftVol.toFixed(0) + " mm3 contouredRaft=" + contouredRaftVol.toFixed(0) + " mm3 reduction=" + reductionPct.toFixed(1) + "%");

  // Clearance: gate collisions / near-misses, plus a direct sweep of the raft surface against the part
  const grid = buildPartSpatialGrid(part.pos, null, 3.0);
  let minRaftClear = Infinity;
  for (const rf of rafts) {
    const p = rf.positions;
    for (let t = 0; t < p.length; t += 9) {
      for (let a = 0; a < 3; a++) {
        for (let b = a + 1; b < 3; b++) {
          for (let u = 0; u <= 4; u++) {
            const f = u / 4;
            const x = p[t + 3 * a] * (1 - f) + p[t + 3 * b] * f;
            const y = p[t + 3 * a + 1] * (1 - f) + p[t + 3 * b + 1] * f;
            const z = p[t + 3 * a + 2] * (1 - f) + p[t + 3 * b + 2] * f;
            minRaftClear = Math.min(minRaftClear, pointMinDistToGrid(grid, x, y, z, 3.0, -1));
          }
        }
      }
    }
  }
  const legacyGate = runClearanceGate({ positions: part.pos, tags: null }, legacy, {});
  check(part.id + "_zero_raft_clearance_collisions_or_near_misses",
    gate.metrics.clearanceCollisions === 0 && gate.metrics.clearanceNearMisses === 0 && minRaftClear >= 0.5,
    "gateCollisions=" + gate.metrics.clearanceCollisions + " gateNearMisses=" + gate.metrics.clearanceNearMisses + " minRaftSurfaceClearance=" + minRaftClear.toFixed(3) + " mm");

  // Island regressions vs legacy raft
  const islNew = unconnectedIslandTips(sup), islOld = unconnectedIslandTips(legacy);
  check(part.id + "_zero_island_regressions", islNew === 0 && islNew <= islOld &&
    gate.checks.find((c) => c.id === "printability")?.status === legacyGate.checks.find((c) => c.id === "printability")?.status,
    "unconnectedIslandTips contoured=" + islNew + " legacy=" + islOld + " printability=" + gate.checks.find((c) => c.id === "printability")?.status);
}

console.log("\nSUMMARY: " + pass + " PASS, " + fail + " FAIL");
process.exit(fail > 0 ? 1 : 0);
