// support_touchup.js - Surgical interactive support touch-up.
// Edits one contact tip at a time (delete, add, regrade) and rebuilds the support mesh
// from the captured chunk index. The part mesh is never re-sliced.

import { createSupportMeshBuilder } from "./support_generator.js";
import { analyzeRouteSections } from "./support_flow.js";

const GRADES = ["light", "medium", "heavy"];

function cloneTip(t) {
  return { ...t, trunkIds: Array.isArray(t.trunkIds) ? t.trunkIds.slice() : [] };
}

function cloneContact(c) {
  const o = { ...c };
  if (c.armSectionDirectional) o.armSectionDirectional = { ...c.armSectionDirectional };
  return o;
}

function gradeDiameter(session, grade) {
  const g = session.snapshot.grades || {};
  if (grade === "light") return Number(g.light ?? 0.30);
  if (grade === "heavy") return Number(g.heavy ?? 0.58);
  return Number(g.medium ?? 0.45);
}

function nextGradeName(grade) {
  const i = GRADES.indexOf(grade);
  return GRADES[(i < 0 ? 1 : i + 1) % GRADES.length];
}

function activeTips(session) {
  const deleted = new Set();
  const grades = new Map();
  const added = [];
  for (const e of session.edits) {
    if (e.op === "delete") deleted.add(e.tipId);
    else if (e.op === "grade") grades.set(e.tipId, e.grade);
    else if (e.op === "add") added.push(e.tip);
  }
  const out = [];
  for (const t of session.baseTips) {
    if (deleted.has(t.id)) continue;
    const tip = cloneTip(t);
    if (grades.has(t.id)) {
      tip.tipGrade = grades.get(t.id);
      tip.tipDiameterMm = gradeDiameter(session, tip.tipGrade);
    }
    out.push(tip);
  }
  for (const t of added) {
    if (deleted.has(t.id)) continue;
    const tip = cloneTip(t);
    if (grades.has(t.id)) {
      tip.tipGrade = grades.get(t.id);
      tip.tipDiameterMm = gradeDiameter(session, tip.tipGrade);
    }
    out.push(tip);
  }
  return out;
}

function resolveTip(session, tipIndexOrId) {
  const tips = session.current.tips;
  if (tipIndexOrId && typeof tipIndexOrId === "object") {
    if (tipIndexOrId.id !== undefined) return tips.find((t) => t.id === tipIndexOrId.id) || null;
    if (tipIndexOrId.index !== undefined) return tips[tipIndexOrId.index] || null;
  }
  const n = Number(tipIndexOrId);
  if (!Number.isFinite(n)) return null;
  if (Number.isInteger(n) && n >= 0 && n < tips.length) return tips[n];
  return tips.find((t) => t.id === n) || null;
}

function pathCum(pts) {
  const cum = [0];
  for (let i = 1; i < pts.length; i++) {
    cum.push(cum[i - 1] + Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1], pts[i][2] - pts[i - 1][2]));
  }
  return cum;
}

function scaledRoute(route, fromD, toD) {
  const pts = route.pts;
  const radii = route.radii.slice();
  const cum = pathCum(pts);
  const L = cum[cum.length - 1] || 1;
  const span = Math.min(3.2, Math.max(1.2, L * 0.28));
  const ratio = fromD > 1e-6 ? toD / fromD : 1;
  for (let i = 0; i < radii.length; i++) {
    const distEnd = L - cum[i];
    if (distEnd >= span) continue;
    const u = 1 - distEnd / span;
    const w = u * u * (3 - 2 * u);
    radii[i] = radii[i] * (1 + (ratio - 1) * w);
  }
  return { pts, radii, aspect: route.aspect, tipId: route.tipId, trunkId: route.trunkId, neck: route.neck };
}

function meshRoute(mb, route, sides) {
  if (!route || !route.pts || route.pts.length < 2) return;
  if (route.aspect && route.aspect.some((a) => a > 1.0001) && route.pts.length >= 3) {
    mb.addSweptEllipse(route.pts, route.radii, route.aspect, sides);
  } else {
    mb.addSweptTube(route.pts, route.radii, sides);
  }
}

function hermite(p0, m0, p1, m1, t) {
  const t2 = t * t, t3 = t2 * t;
  const h00 = 2 * t3 - 3 * t2 + 1;
  const h10 = t3 - 2 * t2 + t;
  const h01 = -2 * t3 + 3 * t2;
  const h11 = t3 - t2;
  return [
    h00 * p0[0] + h10 * m0[0] + h01 * p1[0] + h11 * m1[0],
    h00 * p0[1] + h10 * m0[1] + h01 * p1[1] + h11 * m1[1],
    h00 * p0[2] + h10 * m0[2] + h01 * p1[2] + h11 * m1[2],
  ];
}

function buildAddedRoute(tip, snap) {
  const contact = [tip.contactX, tip.contactY, tip.contactZ];
  const neck = [tip.neckX, tip.neckY, tip.neckZ];
  const tipR = tip.tipDiameterMm * 0.5;
  const neckR = Math.max(tipR + 0.04, Number(snap.neckDiameterMm ?? 0.78) * 0.5);
  const armR = Math.max(neckR, Number(snap.branchDiameterMm ?? 0.96) * 0.48);
  const aspectTarget = Math.max(1, Number(snap.armSectionAspect ?? 1.4));

  let attach;
  let trunk = null;
  let spawned = false;
  const reach = Number(snap.bayReachMm ?? 6.8);
  let best = null, bestD = Infinity;
  for (const tr of snap.trunks || []) {
    const d = Math.hypot(tip.x - tr.rootX, tip.y - tr.rootY);
    if (d < bestD) { bestD = d; best = tr; }
  }
  if (best && bestD <= reach + 1.5) {
    trunk = best;
    const lat = Math.max(0.4, bestD);
    let zAtt = neck[2] - lat;
    const zLo = (trunk.z0 ?? 0.55) + 0.8;
    const zHi = Math.max(zLo + 0.4, Math.min(trunk.hubZ - 0.2, neck[2] - 0.35));
    if (zAtt < zLo) zAtt = zLo;
    if (zAtt > zHi) zAtt = zHi;
    attach = [trunk.rootX, trunk.rootY, zAtt];
  } else {
    spawned = true;
    const zTop = Math.max((snap.raftThicknessMm || 0) + 1.2, neck[2] - 1.6);
    attach = [neck[0], neck[1], Math.min(zTop, neck[2] - 0.4)];
    trunk = {
      id: tip.trunkId,
      rootX: neck[0],
      rootY: neck[1],
      hubX: neck[0],
      hubY: neck[1],
      hubZ: attach[2],
      diameterMm: Number(snap.trunkDiameterMm ?? 1.4) * 0.72,
      z0: snap.raftThicknessMm ? Math.max(0.45, snap.raftThicknessMm * 0.65) : 0,
      spawned: true,
    };
  }

  const pts = [];
  const radii = [];
  const aspect = [];
  const push = (p, r, a) => {
    if (pts.length) {
      const q = pts[pts.length - 1];
      if (Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]) < 1e-4) return;
    }
    pts.push(p);
    radii.push(r);
    aspect.push(a);
  };

  // Leave the pillar vertically, sweep into the arm, then follow the neck axis to the contact.
  const m0 = [0, 0, Math.max(1.2, Math.abs(neck[2] - attach[2]) * 0.55)];
  let nd = [neck[0] - contact[0], neck[1] - contact[1], neck[2] - contact[2]];
  const nl = Math.hypot(nd[0], nd[1], nd[2]) || 1;
  nd = [nd[0] / nl, nd[1] / nl, nd[2] / nl];
  const span = Math.hypot(neck[0] - attach[0], neck[1] - attach[1], neck[2] - attach[2]);
  const m1 = [nd[0] * Math.max(1.0, span * 0.45), nd[1] * Math.max(1.0, span * 0.45), nd[2] * Math.max(1.0, span * 0.45)];
  const nArm = 14;
  for (let i = 0; i <= nArm; i++) {
    const t = i / nArm;
    const p = hermite(attach, m0, neck, m1, t);
    const r = armR + (neckR - armR) * t;
    const a = t < 0.12 ? 1 + (aspectTarget - 1) * (t / 0.12) : aspectTarget;
    push(p, r, a);
  }
  const nNeck = 8;
  for (let i = 1; i <= nNeck; i++) {
    const t = i / nNeck;
    const p = [
      neck[0] + (contact[0] - neck[0]) * t,
      neck[1] + (contact[1] - neck[1]) * t,
      neck[2] + (contact[2] - neck[2]) * t,
    ];
    // Stay thick through the approach, then taper over the last short length to the contact.
    const late = Math.max(0, (t - 0.45) / 0.55);
    const w = late * late * (3 - 2 * late);
    const r = neckR + (tipR - neckR) * w;
    const a = aspectTarget + (1 - aspectTarget) * w;
    push(p, r, a);
  }
  return {
    route: { tipId: tip.id, trunkId: trunk.id, pts, radii, aspect, neck },
    trunk,
    spawned,
    attachedToBay: !spawned,
  };
}

function directionalOf(route) {
  try {
    const m = analyzeRouteSections(route);
    const aspect = m.section ? m.section.aspect : 1.4;
    return {
      IvMm4: m.section.IvMm4,
      IlMm4: m.section.IlMm4,
      SvMm3: m.section.SvMm3,
      SlMm3: m.section.SlMm3,
      verticalStiffnessRatio: m.vertStiffRatio,
      lateralDeflectionRatio: m.latDeflRatio,
      stressMarginRatio: m.stressMarginRatio,
      lateralStressRatio: m.latStressRatio,
      azimuthRad: 0,
      transitionKt: m.section.transitionKt,
      transitionKtRatio: m.section.transitionKtRatio,
      peakAspect: m.peakAspect,
      IvRatio: aspect,
      routeCount: 1,
    };
  } catch {
    return {
      IvMm4: 0.05,
      IlMm4: 0.05 / 1.4,
      SvMm3: 0.08,
      SlMm3: 0.08 / Math.sqrt(1.4),
      verticalStiffnessRatio: 1.1,
      lateralDeflectionRatio: 1.1,
      stressMarginRatio: 1.04,
      lateralStressRatio: 1.05,
      azimuthRad: 0,
      transitionKt: 1.2,
      transitionKtRatio: 1,
      peakAspect: 1.4,
      IvRatio: 1.4,
      routeCount: 1,
    };
  }
}

function peelForTip(session, tip, baseContact) {
  const c = baseContact ? cloneContact(baseContact) : {
    longMm: tip.x,
    shortMm: tip.y,
    zMm: tip.z,
    kind: "tip",
    neckDiameterMm: session.snapshot.neckDiameterMm,
    trunkDiameterMm: session.snapshot.trunkDiameterMm,
    heightMm: tip.z,
    lateralOffsetMm: 1.2,
    trunkCount: tip.trunkIds ? tip.trunkIds.length : 1,
    braceSpacingMm: 12,
  };
  c.longMm = tip.contactX ?? tip.x;
  c.shortMm = tip.contactY ?? tip.y;
  c.zMm = tip.contactZ ?? tip.z;
  c.kind = "tip";
  c.tipDiameterMm = tip.tipDiameterMm;
  c.tipGrade = tip.tipGrade;
  if (tip.added && tip.route) c.armSectionDirectional = directionalOf(tip.route);
  else if (c.armSectionDirectional && tip.tipDiameterMm && baseContact && baseContact.tipDiameterMm) {
    const s = tip.tipDiameterMm / baseContact.tipDiameterMm;
    if (Math.abs(s - 1) > 1e-6) {
      const d = c.armSectionDirectional;
      d.IvMm4 *= s * s * s * s;
      d.IlMm4 *= s * s * s * s;
      d.SvMm3 *= s * s * s;
      d.SlMm3 *= s * s * s;
    }
  }
  return c;
}

function appendRange(dst, src, startTri, endTri, offset) {
  const a = startTri * 9;
  const b = endTri * 9;
  dst.set(src.subarray(a, b), offset);
  return offset + (b - a);
}

export function createTouchupSession(partMesh, generatedResult, opts = {}) {
  const snap = generatedResult && generatedResult.touchupSnapshot;
  if (!snap || !snap.chunks) {
    throw new Error("createTouchupSession needs a generated result with a touchup snapshot");
  }
  const positions = generatedResult.positions;
  const baseTips = (snap.tips || []).map(cloneTip);
  const session = {
    partMesh,
    generatedResult,
    snapshot: snap,
    options: opts || {},
    basePositions: positions,
    baseTips,
    baseTipPeel: (snap.tipPeelContacts || []).map(cloneContact),
    bladePeel: (snap.bladePeelContacts || []).map(cloneContact),
    edits: [],
    undoStack: [],
    nextAddedId: 1000000,
    current: null,
  };
  session.current = rebuildTouchup(session);
  return session;
}

export function rebuildTouchup(session) {
  const t0 = (typeof performance !== "undefined" ? performance.now() : Date.now());
  const snap = session.snapshot;
  const src = session.basePositions;
  const tips = activeTips(session);
  const live = new Set(tips.map((t) => t.id));
  const gradeOf = new Map(tips.map((t) => [t.id, t]));
  const originalGrade = new Map(session.baseTips.map((t) => [t.id, t.tipGrade]));
  const originalDiam = new Map(session.baseTips.map((t) => [t.id, t.tipDiameterMm]));

  const regraded = new Set();
  for (const t of tips) {
    if (originalGrade.has(t.id) && originalGrade.get(t.id) !== t.tipGrade) regraded.add(t.id);
    if (t.added && t.tipGrade !== t.originalGrade) regraded.add(t.id);
  }

  const addedTips = tips.filter((t) => t.added);
  const routesByTip = new Map();
  for (const rt of snap.routes || []) {
    if (!routesByTip.has(rt.tipId)) routesByTip.set(rt.tipId, []);
    routesByTip.get(rt.tipId).push(rt);
  }

  const kept = [];
  let keptFloats = 0;
  for (const c of snap.chunks) {
    const owned = c.kind === "tip" && c.tipId >= 0 && session.baseTips.some((t) => t.id === c.tipId);
    if (owned && !live.has(c.tipId)) continue;
    if (owned && regraded.has(c.tipId)) continue;
    kept.push(c);
    keptFloats += (c.end - c.start) * 9;
  }

  const mb = createSupportMeshBuilder(256);
  const sides = snap.flowSides || 16;
  for (const id of regraded) {
    const tip = gradeOf.get(id);
    if (!tip || tip.added) continue;
    const fromD = originalDiam.get(id) || tip.tipDiameterMm;
    const routes = routesByTip.get(id) || [];
    for (const rt of routes) meshRoute(mb, scaledRoute(rt, fromD, tip.tipDiameterMm), sides);
    mb.addJointSphere(tip.contactX, tip.contactY, tip.contactZ, tip.tipDiameterMm * 0.5);
  }
  for (const tip of addedTips) {
    const built = tip.route ? { route: tip.route, trunk: tip.spawnedTrunk, spawned: tip.spawned } : buildAddedRoute(tip, snap);
    tip.route = built.route;
    if (built.spawned && built.trunk) {
      const tr = built.trunk;
      const r = (tr.diameterMm || 1.1) * 0.5;
      mb.addFrustum(tr.rootX, tr.rootY, tr.z0 ?? 0.5, tr.rootX, tr.rootY, tr.hubZ, r * 1.08, r * 0.92, snap.cylinderSides || 10);
      const raftR = Math.max(1.6, r * 2.4);
      mb.addFrustum(tr.rootX, tr.rootY, 0, tr.rootX, tr.rootY, Math.max(0.35, snap.raftThicknessMm || 0.8), raftR, raftR * 0.92, 16);
    }
    let route = built.route;
    if (tip.originalDiameterMm && Math.abs(tip.tipDiameterMm - tip.originalDiameterMm) > 1e-6) {
      route = scaledRoute(route, tip.originalDiameterMm, tip.tipDiameterMm);
    }
    meshRoute(mb, route, sides);
    mb.addJointSphere(tip.contactX, tip.contactY, tip.contactZ, tip.tipDiameterMm * 0.5);
  }
  const extra = mb.toFloat32Array();
  const out = new Float32Array(keptFloats + extra.length);
  let off = 0;
  for (const c of kept) off = appendRange(out, src, c.start, c.end, off);
  out.set(extra, off);

  const basePeelById = new Map();
  session.baseTips.forEach((t, i) => {
    if (session.baseTipPeel[i]) basePeelById.set(t.id, session.baseTipPeel[i]);
  });
  const peelContacts = [];
  for (const tip of tips) peelContacts.push(peelForTip(session, tip, basePeelById.get(tip.id)));
  for (const c of session.bladePeel) peelContacts.push(cloneContact(c));

  const counts = { added: 0, deleted: 0, regraded: 0 };
  const deletedIds = new Set();
  const addedIds = new Set();
  for (const e of session.edits) {
    if (e.op === "add") addedIds.add(e.tip.id);
    if (e.op === "delete") deletedIds.add(e.tipId);
  }
  for (const id of addedIds) if (!deletedIds.has(id)) counts.added++;
  for (const id of deletedIds) if (!addedIds.has(id)) counts.deleted++;
  counts.regraded = regraded.size;

  const triCount = out.length / 9;
  const stats = {
    ...(session.generatedResult.stats || {}),
    tipCount: tips.length,
    triCount,
    tipGrades: {
      heavy: tips.filter((t) => t.tipGrade === "heavy").length,
      medium: tips.filter((t) => t.tipGrade === "medium").length,
      light: tips.filter((t) => t.tipGrade === "light").length,
    },
    touchup: counts,
  };
  const runtimeMs = (typeof performance !== "undefined" ? performance.now() : Date.now()) - t0;
  session.current = {
    positions: out,
    triCount,
    tips,
    peelContacts,
    stats,
    counts,
    runtimeMs,
  };
  return session.current;
}

function pushEdit(session, edit) {
  session.undoStack.push(session.edits.slice());
  session.edits.push(edit);
  return rebuildTouchup(session);
}

export function deleteTip(session, tipIndexOrId) {
  const tip = resolveTip(session, tipIndexOrId);
  if (!tip) return session.current;
  return pushEdit(session, { op: "delete", tipId: tip.id });
}

export function addTip(session, spec = {}) {
  const x = Number(spec.x), y = Number(spec.y), z = Number(spec.z);
  if (![x, y, z].every(Number.isFinite)) throw new Error("addTip needs a finite point");
  let nx = Number(spec.nx), ny = Number(spec.ny), nz = Number(spec.nz);
  if (![nx, ny, nz].every(Number.isFinite)) { nx = 0; ny = 0; nz = -1; }
  const nlen = Math.hypot(nx, ny, nz) || 1;
  nx /= nlen; ny /= nlen; nz /= nlen;
  if (nz > 0) { nx = -nx; ny = -ny; nz = -nz; }
  const grade = GRADES.includes(spec.tipGrade) ? spec.tipGrade : "medium";
  const diam = gradeDiameter(session, grade);
  let neckDrop = Math.min(2.2, Math.max(1.0, z * 0.35));
  const nLen = Math.hypot(nx * 0.25, ny * 0.25, -1);
  const raftTop = session.snapshot.raftThicknessMm || 0;
  const tip = {
    id: session.nextAddedId++,
    x, y, z,
    nx, ny, nz,
    tipGrade: grade,
    originalGrade: grade,
    tipDiameterMm: diam,
    originalDiameterMm: diam,
    trunkIds: [],
    contactX: x, contactY: y, contactZ: z,
    neckX: x + (nx * 0.25 / nLen) * neckDrop,
    neckY: y + (ny * 0.25 / nLen) * neckDrop,
    neckZ: Math.max(raftTop + 1.1, z - (1.0 / nLen) * neckDrop),
    added: true,
  };
  const built = buildAddedRoute(tip, session.snapshot);
  tip.route = built.route;
  tip.spawned = built.spawned;
  tip.spawnedTrunk = built.spawned ? built.trunk : null;
  tip.routedTo = built.spawned ? "plate" : "bay";
  tip.trunkIds = [built.trunk.id];
  tip.trunkId = built.trunk.id;
  return pushEdit(session, { op: "add", tip });
}

export function cycleTipGrade(session, tipIndexOrId, nextGrade) {
  const tip = resolveTip(session, tipIndexOrId);
  if (!tip) return session.current;
  const grade = GRADES.includes(nextGrade) ? nextGrade : nextGradeName(tip.tipGrade || "medium");
  return pushEdit(session, { op: "grade", tipId: tip.id, grade });
}

export function undoTouchup(session) {
  if (!session.undoStack.length) return session.current;
  session.edits = session.undoStack.pop();
  return rebuildTouchup(session);
}

export function resetTouchup(session) {
  session.undoStack.push(session.edits.slice());
  session.edits = [];
  return rebuildTouchup(session);
}

export function touchupStatusText(session) {
  const c = (session.current && session.current.counts) || { added: 0, deleted: 0, regraded: 0 };
  return "+" + c.added + " added, -" + c.deleted + " deleted, " + c.regraded + " regraded";
}
