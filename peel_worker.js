// peel_worker.js - Phase 2 peel simulation off the main thread.
// ES module worker. Also importable from Node (no DOM, no worker globals needed) for tests:
// the pure pipeline is exported as runPeelJob(request) and the worker listener only attaches
// inside a real DedicatedWorkerGlobalScope.
//
// Coordinates: printer frame, origin at the front-left LCD corner, long axis along L_long,
// short axis along L_short (+short = back, vat hinge), Z up. Units mm.
//
// Request (postMessage):
//   {
//     id,
//     part:     STL ArrayBuffer | Uint8Array | Float32Array positions (9 floats per triangle) | mesh | array of these
//     supports: same
//     neighbors: optional array of other objects on the plate (same forms), stamped as neighbor footprints
//     pose:     optional pose applied to part + supports + neighbors (see applyPose)
//     poses:    optional { part, supports, neighbors } per-group poses
//     vat:      { L_long_mm, L_short_mm, T_short_N_per_mm, alpha, vat_type | tilting }  (Film Tension Tuner keys work too)
//     resin:    { normalExposureS, greenModulusMpa, tipTearStrengthMpa, lateralBleedMm, ... }
//     options:  { zStepMm = 4, zStartMm = 8, zEndMm = 76, pixelMm = 0.85, gridStepMm = 3.5,
//                 includeFields = true, architecture = 'auto' | 'trees' | 'single_stem',
//                 supportArchitecture: { trunkCount, braceSpacingMm } }
//   }
// Response:
//   { id, ok: true, result } or { id, ok: false, error }
//   result: verdict, riskScore, minMargin, dominantFailureMode, worstLayerZMm, runtimeMs (engine + total),
//           timeline, contacts (envelopes + LCD positions), worstLayerField, summary, vat, resin, architecture, input

import {
  runPeelSim,
  parseBinarySTL,
  sliceMeshAtZ,
  extractMaskBlobs,
  normalizeVatConfig,
  DEFAULT_RESIN_PARAMS,
} from "./engine/index.js";

import { summarizeTransitionFracture } from "./engine/support_mechanics.js";

const now = () => (typeof performance !== "undefined" ? performance.now() : Date.now());

// ---------------------------------------------------------------- mesh input
function isBinaryStlBuffer(buf) {
  if (buf.byteLength < 84) return false;
  const dv = new DataView(buf.buffer ? buf.buffer : buf, buf.byteOffset || 0, buf.byteLength);
  const n = dv.getUint32(80, true);
  return 84 + 50 * n === buf.byteLength;
}

function parseAsciiSTL(text) {
  const out = [];
  const re = /vertex\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)/g;
  let m;
  while ((m = re.exec(text))) out.push(+m[1], +m[2], +m[3]);
  return new Float32Array(out);
}

function meshFromPositions(pos) {
  const verts = pos instanceof Float32Array ? pos : Float32Array.from(pos);
  const triCount = Math.floor(verts.length / 9);
  const triZMin = new Float32Array(triCount);
  const triZMax = new Float32Array(triCount);
  let minU = Infinity, maxU = -Infinity, minV = Infinity, maxV = -Infinity, minZ = Infinity, maxZ = -Infinity;
  for (let t = 0; t < triCount; t++) {
    const b = t * 9;
    let lo = Infinity, hi = -Infinity;
    for (let k = 0; k < 3; k++) {
      const u = verts[b + k * 3], v = verts[b + k * 3 + 1], z = verts[b + k * 3 + 2];
      if (z < lo) lo = z;
      if (z > hi) hi = z;
      if (u < minU) minU = u;
      if (u > maxU) maxU = u;
      if (v < minV) minV = v;
      if (v > maxV) maxV = v;
    }
    triZMin[t] = lo; triZMax[t] = hi;
    if (lo < minZ) minZ = lo;
    if (hi > maxZ) maxZ = hi;
  }
  return { triCount, verts, triZMin, triZMax, bounds: { longMin: minU, longMax: maxU, shortMin: minV, shortMax: maxV, zMin: minZ, zMax: maxZ } };
}

/** Turn any supported mesh form into the engine mesh shape { triCount, verts, triZMin, triZMax, bounds }. */
export function toMesh(src) {
  if (src == null) return null;
  if (src.verts && src.triZMin) return src;                         // already an engine mesh
  if (src.positions) return meshFromPositions(src.positions);       // { positions }
  if (src.stl) return toMesh(src.stl);
  if (src instanceof Float32Array || src instanceof Float64Array) return meshFromPositions(src);
  if (src instanceof ArrayBuffer || ArrayBuffer.isView(src)) {
    const bytes = src instanceof ArrayBuffer ? new Uint8Array(src) : new Uint8Array(src.buffer, src.byteOffset, src.byteLength);
    if (isBinaryStlBuffer(bytes)) {
      const p = parseBinarySTL(bytes);
      return p;
    }
    const head = new TextDecoder().decode(bytes.subarray(0, 6)).toLowerCase();
    if (head.startsWith("solid")) return meshFromPositions(parseAsciiSTL(new TextDecoder().decode(bytes)));
    if (bytes.byteLength % 36 === 0) return meshFromPositions(new Float32Array(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength)));
    throw new Error("Unrecognized mesh data (not a binary STL or triangle array).");
  }
  throw new Error("Unsupported mesh input.");
}

function mergeMeshes(list) {
  const meshes = list.filter(Boolean);
  if (meshes.length === 0) return null;
  if (meshes.length === 1) return meshes[0];
  let total = 0;
  for (const m of meshes) total += m.triCount;
  const verts = new Float32Array(total * 9);
  let off = 0;
  for (const m of meshes) { verts.set(m.verts.subarray(0, m.triCount * 9), off); off += m.triCount * 9; }
  return meshFromPositions(verts);
}

function asList(x) { return x == null ? [] : (Array.isArray(x) ? x : [x]); }

// ---------------------------------------------------------------- pose
/**
 * Apply a pose to a mesh and return a new mesh.
 * pose forms:
 *   - null / undefined: unchanged
 *   - 16-number array or { matrix }: column-major 4x4 (Three.js Matrix4.elements), applied directly
 *   - { rotDeg: [rx, ry, rz], offsetMm: [dl, ds, dz], center: [cl, cs, cz] }:
 *       same convention as the Support Studio Transform panel: rotate XYZ about the object's center,
 *       then translate by the offset. center defaults to the mesh bounding-box center.
 */
export function applyPose(mesh, pose) {
  if (!mesh || !pose) return mesh;
  const v = mesh.verts;
  const out = new Float32Array(v.length);
  let M = null;
  if (Array.isArray(pose) || ArrayBuffer.isView(pose)) M = Array.from(pose);
  else if (pose.matrix) M = Array.from(pose.matrix.elements || pose.matrix);

  if (M && M.length === 16) {
    for (let i = 0; i < v.length; i += 3) {
      const x = v[i], y = v[i + 1], z = v[i + 2];
      out[i] = M[0] * x + M[4] * y + M[8] * z + M[12];
      out[i + 1] = M[1] * x + M[5] * y + M[9] * z + M[13];
      out[i + 2] = M[2] * x + M[6] * y + M[10] * z + M[14];
    }
    return meshFromPositions(out);
  }

  const rot = pose.rotDeg || [0, 0, 0];
  const off = pose.offsetMm || [0, 0, 0];
  const b = mesh.bounds;
  const c = pose.center || [0.5 * (b.longMin + b.longMax), 0.5 * (b.shortMin + b.shortMax), 0.5 * (b.zMin + b.zMax)];
  const [ax, ay, az] = rot.map((d) => (Number(d) || 0) * Math.PI / 180);
  const cx = Math.cos(ax), sx = Math.sin(ax), cy = Math.cos(ay), sy = Math.sin(ay), cz = Math.cos(az), sz = Math.sin(az);
  // R = Rx * Ry * Rz applied as Rz, then Ry, then Rx (matches THREE.Euler 'XYZ')
  for (let i = 0; i < v.length; i += 3) {
    let x = v[i] - c[0], y = v[i + 1] - c[1], z = v[i + 2] - c[2];
    let x1 = cz * x - sz * y, y1 = sz * x + cz * y, z1 = z;
    let x2 = cy * x1 + sy * z1, y2 = y1, z2 = -sy * x1 + cy * z1;
    let x3 = x2, y3 = cx * y2 - sx * z2, z3 = sx * y2 + cx * z2;
    out[i] = x3 + c[0] + (Number(off[0]) || 0);
    out[i + 1] = y3 + c[1] + (Number(off[1]) || 0);
    out[i + 2] = z3 + c[2] + (Number(off[2]) || 0);
  }
  return meshFromPositions(out);
}

// ---------------------------------------------------------------- layers + contacts
export function sampleHeights(partMesh, opt) {
  const step = Math.max(0.5, Number(opt.zStepMm ?? 4));
  const zTop = partMesh.bounds.zMax;
  const zBot = partMesh.bounds.zMin;
  let start = Number(opt.zStartMm ?? 8);
  // Cover the full part height. An explicit zEndMm still caps the timeline; otherwise the
  // last sample sits just below the top of the part (tall parts are no longer cut off at 76 mm).
  let end = opt.zEndMm !== undefined && opt.zEndMm !== null ? Number(opt.zEndMm) : zTop - 0.25 * step;
  // Models whose height range differs from the Ripple case calibration range: cover the part span instead.
  if (!(zTop > start + step)) { start = zBot + 0.5 * step; end = zTop - 0.25 * step; }
  else if (zTop < end) end = zTop - 0.25 * step;
  if (zBot > start) start = zBot + 0.5 * step;
  const zs = [];
  for (let z = start; z <= end + 1e-6; z += step) zs.push(Number(z.toFixed(3)));
  return zs;
}

/**
 * Slice part + supports at the sampled heights and extract support contacts where support
 * blobs sit within 3 mm of the part. Same extraction as the Phase 2 calibration run.
 */
export function buildLayersAndContacts(partMesh, supMesh, neighborMeshes, opt = {}) {
  const pixelMm = Number(opt.pixelMm ?? 0.85);
  const zHeights = opt.zHeights || sampleHeights(partMesh, opt);
  const layers = [];
  const raw = [];

  const supSlices = zHeights.map((z) => (supMesh ? sliceMeshAtZ(supMesh, z, pixelMm) : { empty: true, nLong: 0 }));
  const partSlices = zHeights.map((z) => sliceMeshAtZ(partMesh, z, pixelMm));
  const nbrSlices = zHeights.map((z) => neighborMeshes.map((nm) => sliceMeshAtZ(nm, z, pixelMm)));

  for (let zi = 0; zi < zHeights.length; zi++) {
    const z = zHeights[zi];
    const ps = partSlices[zi];
    const ss = supSlices[zi];
    if (ps.empty) continue;
    layers.push({
      zMm: z, partSlice: ps, supportSlice: ss, neighborSlices: nbrSlices[zi],
      partAreaMm2: ps.areaMm2, partPerimeterMm: ps.perimeterMm, minWallMm: ps.minWallMm,
    });
    if (ss.empty) continue;
    const blobs = extractMaskBlobs(ss, pixelMm);
    const prevIdx = Math.max(0, zi - 2);
    const prevBlobs = !supSlices[prevIdx].empty ? extractMaskBlobs(supSlices[prevIdx], pixelMm) : [];
    for (const bl of blobs) {
      const pi = Math.round((bl.longMm - ps.bounds.longMin) / pixelMm);
      const pj = Math.round((bl.shortMm - ps.bounds.shortMin) / pixelMm);
      let nearPart = false;
      const r = 4;
      for (let dj = -r; dj <= r && !nearPart; dj++) {
        const jj = pj + dj;
        if (jj < 0 || jj >= ps.nShort) continue;
        for (let di = -r; di <= r; di++) {
          const ii = pi + di;
          if (ii < 0 || ii >= ps.nLong) continue;
          if (ps.mask[jj * ps.nLong + ii]) { nearPart = true; break; }
        }
      }
      if (!nearPart) continue;
      let minOffset = 2.0;
      for (const pb of prevBlobs) {
        const d = Math.hypot(bl.longMm - pb.longMm, bl.shortMm - pb.shortMm);
        if (d < minOffset) minOffset = d;
      }
      const isBlade = bl.aspect >= 3.2 && bl.areaMm2 >= 4.0;
      const frontLimit = ps.bounds.shortMin + 0.45 * (ps.bounds.shortMax - ps.bounds.shortMin);
      raw.push({ z, bl, minOffset, isBlade, minWallMm: ps.minWallMm, lowFrontEdge: z <= 35.0 && bl.shortMm < frontLimit });
    }
  }

  const architecture = detectArchitecture(raw, supMesh, opt);
  const contacts = raw.map((c) => contactFromBlob(c, architecture));
  return { layers, contacts, architecture, zHeights };
}

/**
 * Support architecture for the structural model. The Phase 2 calibration used labeled
 * architectures: redundant multi-trunk trees (trunkCount 2, braces every 11 mm; v4 trees 3 / 8 mm)
 * versus slicer autosupport single stems (trunkCount 1, unbraced on the low front edge).
 * 'auto' tells them apart by trunk thickness: single-stem autosupports are thin columns.
 */
export function detectArchitecture(raw, supMesh, opt = {}) {
  const mode = opt.architecture || "auto";
  if (opt.supportArchitecture && opt.supportArchitecture.trunkCount) {
    return { kind: "custom", trunkCount: Number(opt.supportArchitecture.trunkCount), braceSpacingMm: Number(opt.supportArchitecture.braceSpacingMm ?? 0), detectedBy: "user" };
  }
  if (mode === "trees") return { kind: "trees", trunkCount: 2, braceSpacingMm: 11.0, detectedBy: "user" };
  if (mode === "single_stem") return { kind: "single_stem", trunkCount: 1, braceSpacingMm: 18.0, detectedBy: "user" };

  const diams = raw.filter((c) => !c.isBlade).map((c) => c.bl.equivDiamMm).sort((a, b) => a - b);
  const median = diams.length ? diams[Math.floor(diams.length / 2)] : 2.0;
  const single = median < 1.3;
  return single
    ? { kind: "single_stem", trunkCount: 1, braceSpacingMm: 18.0, medianBlobDiamMm: Number(median.toFixed(3)), detectedBy: "auto" }
    : { kind: "trees", trunkCount: 2, braceSpacingMm: 11.0, medianBlobDiamMm: Number(median.toFixed(3)), detectedBy: "auto" };
}

function contactFromBlob(c, arch) {
  const { z, bl, minOffset, isBlade } = c;
  const single = arch.kind === "single_stem";
  const tipD = isBlade ? 0.45
    : (single ? Math.min(0.30, Math.max(0.22, bl.equivDiamMm * 0.28)) : Math.min(0.50, Math.max(0.36, bl.equivDiamMm * 0.35)));
  const neckD = isBlade ? 0.85
    : (single ? Math.min(0.65, Math.max(0.45, bl.equivDiamMm * 0.55)) : Math.min(1.35, Math.max(0.85, bl.equivDiamMm * 0.72)));
  const trunkD = single ? Math.max(neckD, Math.min(1.15, bl.equivDiamMm * 0.85)) : Math.max(1.8, bl.equivDiamMm);
  const trunkCount = isBlade && arch.kind === "custom" ? arch.trunkCount : (single ? 1 : arch.trunkCount);
  const braceSpacingMm = single ? (c.lowFrontEdge ? 0 : arch.braceSpacingMm) : arch.braceSpacingMm;
  const lateralOffsetMm = single ? (c.lowFrontEdge ? Math.max(5.5, minOffset * 2.5) : Math.max(2.5, minOffset)) : Math.max(1.5, minOffset);
  return {
    longMm: bl.longMm, shortMm: bl.shortMm, zMm: z,
    kind: isBlade ? "blade" : "tip",
    tipDiameterMm: tipD, neckDiameterMm: neckD, trunkDiameterMm: trunkD,
    heightMm: z, lateralOffsetMm, trunkCount, braceSpacingMm,
    bladeLengthMm: isBlade ? Math.max(bl.spanLong, bl.spanShort) : 0,
    wallThicknessMm: c.minWallMm,
  };
}

// ---------------------------------------------------------------- plan contacts
/**
 * Known contacts from the support generator plan. Accepts req.contacts, req.peelContacts, or
 * req.plan.peelContacts. Returns null when none are present (raw imported support STL path).
 */
export function resolvePlanContacts(req = {}) {
  if (Array.isArray(req.contacts) && req.contacts.length) return { contacts: req.contacts, source: "plan" };
  if (Array.isArray(req.peelContacts) && req.peelContacts.length) return { contacts: req.peelContacts, source: "plan" };
  const pc = req.plan && Array.isArray(req.plan.peelContacts) ? req.plan.peelContacts : null;
  if (pc && pc.length) return { contacts: pc, source: "plan" };
  return null;
}

/** Apply the same pose convention as applyPose() to contact points (longMm, shortMm, zMm). */
export function applyPoseToContacts(contacts, pose, bounds) {
  if (!pose || !contacts || !contacts.length) return contacts;
  let M = null;
  if (Array.isArray(pose) || ArrayBuffer.isView(pose)) M = Array.from(pose);
  else if (pose.matrix) M = Array.from(pose.matrix.elements || pose.matrix);
  const out = contacts.map((c) => ({ ...c }));
  if (M && M.length === 16) {
    for (const c of out) {
      const x = Number(c.longMm ?? c.u ?? 0), y = Number(c.shortMm ?? c.v ?? 0), z = Number(c.zMm ?? c.z ?? 0);
      c.longMm = M[0] * x + M[4] * y + M[8] * z + M[12];
      c.shortMm = M[1] * x + M[5] * y + M[9] * z + M[13];
      c.zMm = M[2] * x + M[6] * y + M[10] * z + M[14];
      if (c.heightMm !== undefined) c.heightMm = c.zMm;
    }
    return out;
  }
  const rot = pose.rotDeg || [0, 0, 0];
  const off = pose.offsetMm || [0, 0, 0];
  if (rot.every((d) => !Number(d)) && off.every((d) => !Number(d))) return out;
  const b = bounds || { longMin: 0, longMax: 0, shortMin: 0, shortMax: 0, zMin: 0, zMax: 0 };
  const ctr = pose.center || [0.5 * (b.longMin + b.longMax), 0.5 * (b.shortMin + b.shortMax), 0.5 * (b.zMin + b.zMax)];
  const [ax, ay, az] = rot.map((d) => (Number(d) || 0) * Math.PI / 180);
  const cx = Math.cos(ax), sx = Math.sin(ax), cy = Math.cos(ay), sy = Math.sin(ay), cz = Math.cos(az), sz = Math.sin(az);
  for (const c of out) {
    let x = Number(c.longMm ?? c.u ?? 0) - ctr[0], y = Number(c.shortMm ?? c.v ?? 0) - ctr[1], z = Number(c.zMm ?? c.z ?? 0) - ctr[2];
    const x1 = cz * x - sz * y, y1 = sz * x + cz * y, z1 = z;
    const x2 = cy * x1 + sy * z1, y2 = y1, z2 = -sy * x1 + cy * z1;
    const x3 = x2, y3 = cx * y2 - sx * z2, z3 = sx * y2 + cx * z2;
    c.longMm = x3 + ctr[0] + (Number(off[0]) || 0);
    c.shortMm = y3 + ctr[1] + (Number(off[1]) || 0);
    c.zMm = z3 + ctr[2] + (Number(off[2]) || 0);
    if (c.heightMm !== undefined) c.heightMm = c.zMm;
  }
  return out;
}

/** Z band label shared by Peel and Monte Carlo (8 mm bands). */
export function zBandLabel(zMm) {
  const z0 = Math.floor(Number(zMm) / 8) * 8;
  return "z = " + z0 + "-" + (z0 + 8) + " mm";
}

// ---------------------------------------------------------------- resin
/**
 * Map UI resin inputs onto engine resin params. lateralBleedMm (lateral overcure) grows the
 * cured tip and neck sections; it is applied to the extracted contacts, not passed as a param.
 */
export function normalizeUiResin(raw = {}) {
  const num = (v, d) => (v === undefined || v === null || v === "" || !Number.isFinite(Number(v)) ? d : Number(v));
  return {
    ...raw,
    normalExposureS: num(raw.normalExposureS, DEFAULT_RESIN_PARAMS.normalExposureS),
    greenModulusMpa: num(raw.greenModulusMpa, DEFAULT_RESIN_PARAMS.greenModulusMpa),
    tipTearStrengthMpa: num(raw.tipTearStrengthMpa, DEFAULT_RESIN_PARAMS.tipTearStrengthMpa),
    lateralBleedMm: Math.max(0, num(raw.lateralBleedMm, 0)),
  };
}

function applyBleed(contacts, bleedMm) {
  if (!(bleedMm > 0)) return contacts;
  return contacts.map((c) => ({
    ...c,
    tipDiameterMm: c.tipDiameterMm + 2 * bleedMm,
    neckDiameterMm: c.neckDiameterMm + 2 * bleedMm,
  }));
}

// ---------------------------------------------------------------- job
export function runPeelJob(req) {
  const t0 = now();
  const opt = req.options || {};
  const poses = req.poses || {};
  const groupPose = (k) => poses[k] || req.pose || null;

  const partMesh = applyPose(mergeMeshes(asList(req.part).map(toMesh)), groupPose("part"));
  if (!partMesh || partMesh.triCount === 0) throw new Error("Load a part before running the peel sim.");
  const supMesh = applyPose(mergeMeshes(asList(req.supports).map(toMesh)), groupPose("supports"));
  const neighbors = asList(req.neighbors).map(toMesh).filter(Boolean).map((m) => applyPose(m, groupPose("neighbors")));

  const built = buildLayersAndContacts(partMesh, supMesh, neighbors, opt);
  const resin = normalizeUiResin(req.resin || {});
  // Known contacts from the support generator plan (exact tip/neck diameters, trunk redundancy,
  // directional 1.4:1 arm sections, transition K_t). Default: contacts extracted from slices.
  const planKnown = resolvePlanContacts(req);
  let known = planKnown ? planKnown.contacts.map((c) => ({ ...c })) : null;
  if (known && req.contactsInPlanFrame) {
    // Contacts are in the unposed plan frame: apply the supports pose (or the shared pose).
    known = applyPoseToContacts(known, groupPose("supports"), supMesh ? supMesh.bounds : partMesh.bounds);
  }
  const contactSource = known ? "plan" : "mesh";
  const contacts = applyBleed(known || built.contacts, resin.lateralBleedMm);

  const vatIn = { ...(req.vat || {}) };
  if (vatIn.tilting !== undefined && vatIn.vat_type === undefined) vatIn.vat_type = vatIn.tilting ? "tilting" : "nontilting";
  const vat = normalizeVatConfig(vatIn);

  const sim = runPeelSim({
    vat,
    resin,
    layers: built.layers,
    contacts,
    isLcdOrigin: true,
    gridStepMm: Number(opt.gridStepMm ?? 3.5),
    includeFields: opt.includeFields !== false,
  });

  const t1 = now();
  return {
    ...sim,
    totalMs: Number((t1 - t0).toFixed(2)),
    prepMs: Number((t1 - t0 - sim.runtimeMs).toFixed(2)),
    architecture: built.architecture,
    contactSource,
    nominalMinMargin: Number(Number(sim.minMargin).toFixed(3)),
    nominalWorstZMm: sim.worstLayerZMm,
    worstZBand: zBandLabel(sim.worstLayerZMm),
    directionalContactCount: contacts.filter((c) => c.armSectionDirectional).length,
    transitionFracture: summarizeTransitionFracture(contacts, sim.contacts && sim.contacts.margin ? Array.from(sim.contacts.margin) : null, {
      weibullModulus: (req.resin && req.resin.weibullModulus) || undefined,
      fallbackMargin: sim.minMargin,
    }),
    contacts: {
      ...sim.contacts,
      longMm: Float32Array.from(contacts, (c) => c.longMm),
      shortMm: Float32Array.from(contacts, (c) => c.shortMm),
      zMm: Float32Array.from(contacts, (c) => c.zMm),
      kind: contacts.map((c) => c.kind),
    },
    input: {
      layersEvaluated: built.layers.length,
      zHeightsMm: built.layers.map((l) => l.zMm),
      contactsExtracted: contacts.length,
      contactSource,
      partTriangles: partMesh.triCount,
      supportTriangles: supMesh ? supMesh.triCount : 0,
      neighborMeshes: neighbors.length,
      partBounds: partMesh.bounds,
    },
  };
}

export function collectTransferables(result) {
  const list = [];
  const add = (a) => { if (a && ArrayBuffer.isView(a) && !list.includes(a.buffer)) list.push(a.buffer); };
  if (result.contacts) for (const k of Object.keys(result.contacts)) add(result.contacts[k]);
  if (result.worstLayerField) for (const k of Object.keys(result.worstLayerField)) add(result.worstLayerField[k]);
  return list;
}

// Worker listener: only inside a dedicated worker.
if (typeof WorkerGlobalScope !== "undefined" && typeof self !== "undefined" && self instanceof WorkerGlobalScope) {
  self.onmessage = (ev) => {
    const req = ev.data || {};
    try {
      const result = runPeelJob(req);
      self.postMessage({ id: req.id, ok: true, result }, collectTransferables(result));
    } catch (e) {
      self.postMessage({ id: req.id, ok: false, error: String((e && e.message) || e) });
    }
  };
}
