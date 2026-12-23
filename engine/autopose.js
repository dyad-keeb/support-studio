// autopose.js - Phase 4a Coarse-to-Fine Auto-Pose Search Engine
// Zero-dependency ES module (Browser Web Worker + Headless Node).
// Coordinates: printer frame (+X right / long axis, +Y back / short axis / vat hinge, Z up, Z = 0 plate).
//
// Pipeline:
//   Stage 1: Fast vectorized orientation sweep on downsampled faces (overhangs, No-Touch, Aesthetic, peak area, Z height)
//   Stage 2: Off-center plate placement sweep exploiting anisotropic vat membrane stiffness (T_short, alpha, clamp walls)
//   Stage 3: Fine verification with real Phase 2 runPeelSim on top candidates, returning Top K ranked poses

import {
  runPeelSim,
  sliceMeshAtZ,
  lcdToVatCoords,
} from "./index.js";
import {
  DEFAULT_CALIBRATION_PROFILE,
  mergeCalibration,
  toPeelSimParams,
} from "./calibration_profile.js";
import { runMonteCarloSim } from "./monte_carlo.js";

const CLASS_NO_TOUCH = 1;
const CLASS_AESTHETIC = 2;
const CLASS_DIMPLE_ALLOWED = 3;
const CLASS_CRITICAL_EDGE = 4;

const DEG = Math.PI / 180;
function wrapDelta(d) {
  let v = d;
  while (v > 180) v -= 360;
  while (v < -180) v += 360;
  return v;
}

const now = () => (typeof performance !== "undefined" ? performance.now() : Date.now());

export const DEFAULT_AUTOPOSE_OPTIONS = Object.freeze({
  topK: 3,
  allowYawSearch: true,
  allowOffCenter: true,
  targetClearanceMm: 6.0,
  overhangAngleDeg: 45,
  plateMarginMm: 5.0,
  maxHeightMm: 195.0,
  maxSampleTris: 24000,
  stage1KeepCount: 6,
  stage3MaxCandidates: 14,
  stage3Layers: 13,
  stage3PixelMm: 1.0,
  stage3GridStepMm: 4.0,
  calibration: null,
  plateBounds: null,
  onProgress: null,
});

function buildRotMatrixXYZ(rxDeg, ryDeg, rzDeg) {
  const ax = rxDeg * DEG, ay = ryDeg * DEG, az = rzDeg * DEG;
  const cx = Math.cos(ax), sx = Math.sin(ax);
  const cy = Math.cos(ay), sy = Math.sin(ay);
  const cz = Math.cos(az), sz = Math.sin(az);
  // R = Rz * Ry * Rx
  const r00 = cz * cy;
  const r01 = cz * sy * sx - sz * cx;
  const r02 = cz * sy * cx + sz * sx;
  const r10 = sz * cy;
  const r11 = sz * sy * sx + cz * cx;
  const r12 = sz * sy * cx - cz * sx;
  const r20 = -sy;
  const r21 = cy * sx;
  const r22 = cy * cx;
  return [r00, r01, r02, r10, r11, r12, r20, r21, r22];
}

function computeBounds(positions) {
  let minX = Infinity, maxX = -Infinity;
  let minY = Infinity, maxY = -Infinity;
  let minZ = Infinity, maxZ = -Infinity;
  for (let i = 0; i < positions.length; i += 3) {
    const x = positions[i], y = positions[i + 1], z = positions[i + 2];
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
    if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
  }
  return {
    minX, maxX, minY, maxY, minZ, maxZ,
    cx: 0.5 * (minX + maxX),
    cy: 0.5 * (minY + maxY),
    cz: 0.5 * (minZ + maxZ),
    sx: maxX - minX,
    sy: maxY - minY,
    sz: maxZ - minZ,
  };
}

/**
 * Transform a flat triangle-soup Float32Array by a pose:
 *   { rotationDeg: { rx, ry, rz }, offsetMm: { x, y, z }, absoluteZ?: boolean }
 * Rotates XYZ about the mesh bounding-box center, shifts XY by offsetMm.x/y,
 * and places minZ at offsetMm.z (when absoluteZ !== false).
 * Returns a new Float32Array without mutating the input.
 */
export function transformPartPositions(positions, pose = {}) {
  const src = positions instanceof Float32Array ? positions : Float32Array.from(positions);
  const rot = pose.rotationDeg || pose.rotDeg || { rx: 0, ry: 0, rz: 0 };
  const rx = Number(Array.isArray(rot) ? rot[0] : (rot.rx ?? 0));
  const ry = Number(Array.isArray(rot) ? rot[1] : (rot.ry ?? 0));
  const rz = Number(Array.isArray(rot) ? rot[2] : (rot.rz ?? 0));

  const off = pose.offsetMm || { x: 0, y: 0, z: 0 };
  const ox = Number(Array.isArray(off) ? off[0] : (off.x ?? 0));
  const oy = Number(Array.isArray(off) ? off[1] : (off.y ?? 0));
  const hasOz = Array.isArray(off) ? off[2] !== undefined : off.z !== undefined;
  const oz = Number(Array.isArray(off) ? (off[2] ?? 0) : (off.z ?? 0));
  const absoluteZ = pose.absoluteZ !== false && hasOz;

  const b = computeBounds(src);
  const [r00, r01, r02, r10, r11, r12, r20, r21, r22] = buildRotMatrixXYZ(rx, ry, rz);

  const out = new Float32Array(src.length);
  let rotMinZ = Infinity;

  for (let i = 0; i < src.length; i += 3) {
    const px = src[i] - b.cx;
    const py = src[i + 1] - b.cy;
    const pz = src[i + 2] - b.cz;
    const nx = r00 * px + r01 * py + r02 * pz + b.cx + ox;
    const ny = r10 * px + r11 * py + r12 * pz + b.cy + oy;
    const nz = r20 * px + r21 * py + r22 * pz + b.cz;
    out[i] = nx;
    out[i + 1] = ny;
    out[i + 2] = nz;
    if (nz < rotMinZ) rotMinZ = nz;
  }

  const dz = absoluteZ ? (oz - rotMinZ) : oz;
  if (Math.abs(dz) > 1e-7) {
    for (let i = 2; i < out.length; i += 3) {
      out[i] += dz;
    }
  }
  return out;
}

/**
 * Transform positions and build an engine mesh object { triCount, verts, triZMin, triZMax, bounds }
 * in a single pass.
 */
function transformToEngineMesh(positions, origBounds, rx, ry, rz, targetCx, targetCy, targetMinZ) {
  const [r00, r01, r02, r10, r11, r12, r20, r21, r22] = buildRotMatrixXYZ(rx, ry, rz);
  const nFloats = positions.length;
  const triCount = Math.floor(nFloats / 9);
  const verts = new Float32Array(nFloats);
  const triZMin = new Float32Array(triCount);
  const triZMax = new Float32Array(triCount);

  const cx = origBounds.cx, cy = origBounds.cy, cz = origBounds.cz;
  const ox = targetCx - cx;
  const oy = targetCy - cy;

  let minX = Infinity, maxX = -Infinity;
  let minY = Infinity, maxY = -Infinity;
  let minZ = Infinity, maxZ = -Infinity;

  for (let i = 0; i < nFloats; i += 3) {
    const px = positions[i] - cx;
    const py = positions[i + 1] - cy;
    const pz = positions[i + 2] - cz;
    const nx = r00 * px + r01 * py + r02 * pz + cx + ox;
    const ny = r10 * px + r11 * py + r12 * pz + cy + oy;
    const nz = r20 * px + r21 * py + r22 * pz + cz;
    verts[i] = nx;
    verts[i + 1] = ny;
    verts[i + 2] = nz;
    if (nx < minX) minX = nx; if (nx > maxX) maxX = nx;
    if (ny < minY) minY = ny; if (ny > maxY) maxY = ny;
    if (nz < minZ) minZ = nz; if (nz > maxZ) maxZ = nz;
  }

  const dz = targetMinZ - minZ;
  for (let t = 0; t < triCount; t++) {
    const o = t * 9;
    const z0 = verts[o + 2] + dz;
    const z1 = verts[o + 5] + dz;
    const z2 = verts[o + 8] + dz;
    verts[o + 2] = z0;
    verts[o + 5] = z1;
    verts[o + 8] = z2;
    triZMin[t] = z0 < z1 ? (z0 < z2 ? z0 : z2) : (z1 < z2 ? z1 : z2);
    triZMax[t] = z0 > z1 ? (z0 > z2 ? z0 : z2) : (z1 > z2 ? z1 : z2);
  }

  return {
    triCount,
    verts,
    triZMin,
    triZMax,
    bounds: {
      longMin: minX,
      longMax: maxX,
      shortMin: minY,
      shortMax: maxY,
      zMin: targetMinZ,
      zMax: maxZ + dz,
    },
  };
}

/**
 * Pre-sample triangles for ultra-fast Stage 1 orientation scoring.
 */
function buildSampledFaces(positions, faceTags, origBounds, maxSampleTris) {
  const triCount = Math.floor(positions.length / 9);
  const stride = Math.max(1, Math.floor(triCount / maxSampleTris));
  const count = Math.ceil(triCount / stride);
  const scaleArea = triCount / count;

  const px = new Float32Array(count);
  const py = new Float32Array(count);
  const pz = new Float32Array(count);
  const nx = new Float32Array(count);
  const ny = new Float32Array(count);
  const nz = new Float32Array(count);
  const area = new Float32Array(count);
  const tags = new Uint8Array(count);

  let k = 0;
  for (let t = 0; t < triCount && k < count; t += stride) {
    const o = t * 9;
    const ax = positions[o], ay = positions[o + 1], az = positions[o + 2];
    const bx = positions[o + 3], by = positions[o + 4], bz = positions[o + 5];
    const cx = positions[o + 6], cy = positions[o + 7], cz = positions[o + 8];

    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const vx = cx - ax, vy = cy - ay, vz = cz - az;
    const crx = uy * vz - uz * vy;
    const cry = uz * vx - ux * vz;
    const crz = ux * vy - uy * vx;
    const len = Math.hypot(crx, cry, crz);
    if (len < 1e-10) continue;

    px[k] = (ax + bx + cx) / 3 - origBounds.cx;
    py[k] = (ay + by + cy) / 3 - origBounds.cy;
    pz[k] = (az + bz + cz) / 3 - origBounds.cz;
    nx[k] = crx / len;
    ny[k] = cry / len;
    nz[k] = crz / len;
    area[k] = 0.5 * len * scaleArea;
    tags[k] = faceTags ? faceTags[t] : 0;
    k++;
  }

  return { count: k, px, py, pz, nx, ny, nz, area, tags };
}

/**
 * Evaluate one orientation on sampled faces (Stage 1).
 */
function scoreOrientationFast(sample, rx, ry, rz, cosOverhang, maxX, maxY, maxZ) {
  const [r00, r01, r02, r10, r11, r12, r20, r21, r22] = buildRotMatrixXYZ(rx, ry, rz);
  const { count, px, py, pz, nx, ny, nz, area, tags } = sample;

  let minX = Infinity, hiX = -Infinity;
  let minY = Infinity, hiY = -Infinity;
  let minZ = Infinity, hiZ = -Infinity;

  let overhangAreaMm2 = 0;
  let noTouchOverhangMm2 = 0;
  let aestheticOverhangMm2 = 0;
  let projectedXYAreaMm2 = 0;

  // 16 Z-bins to estimate peak cross-sectional peel area
  const bins = new Float64Array(16);

  // First pass for bounds + overhang metrics
  for (let i = 0; i < count; i++) {
    const x = r00 * px[i] + r01 * py[i] + r02 * pz[i];
    const y = r10 * px[i] + r11 * py[i] + r12 * pz[i];
    const z = r20 * px[i] + r21 * py[i] + r22 * pz[i];
    if (x < minX) minX = x; if (x > hiX) hiX = x;
    if (y < minY) minY = y; if (y > hiY) hiY = y;
    if (z < minZ) minZ = z; if (z > hiZ) hiZ = z;

    const rnz = r20 * nx[i] + r21 * ny[i] + r22 * nz[i];
    const a = area[i];
    projectedXYAreaMm2 += Math.abs(rnz) * a * 0.5;

    if (rnz < -cosOverhang) {
      const proj = -rnz * a;
      overhangAreaMm2 += proj;
      const tg = tags[i];
      if (tg === CLASS_NO_TOUCH) noTouchOverhangMm2 += proj;
      else if (tg === CLASS_AESTHETIC) aestheticOverhangMm2 += proj;
    }
  }

  const sizeX = hiX - minX;
  const sizeY = hiY - minY;
  const heightMm = hiZ - minZ;

  // Check print volume fit
  if (sizeX > maxX || sizeY > maxY || heightMm > maxZ) {
    return null;
  }

  // Second pass for Z-slice cross-section peak proxy
  const invH = heightMm > 1e-3 ? 15.999 / heightMm : 0;
  for (let i = 0; i < count; i++) {
    const z = r20 * px[i] + r21 * py[i] + r22 * pz[i];
    const rnz = r20 * nx[i] + r21 * ny[i] + r22 * nz[i];
    const bi = Math.max(0, Math.min(15, Math.floor((z - minZ) * invH)));
    // Faces with larger |rnz| contribute to horizontal cross-section change; vertical walls contribute perimeter
    bins[bi] += (0.35 + 0.65 * Math.abs(rnz)) * area[i];
  }
  let peakBin = 0;
  for (let b = 0; b < 16; b++) {
    if (bins[b] > peakBin) peakBin = bins[b];
  }
  // Normalize peak bin to approximate mm^2 cross-section
  const estPeakAreaMm2 = peakBin * 0.45;

  // Lower penalty = better
  const penalty =
    noTouchOverhangMm2 * 18.0 +
    aestheticOverhangMm2 * 2.8 +
    overhangAreaMm2 * 0.35 +
    estPeakAreaMm2 * 2.4 +
    heightMm * 2.2 +
    (sizeX * sizeY) * 0.06;

  return {
    rx, ry, rz,
    sizeX, sizeY, heightMm,
    overhangAreaMm2,
    noTouchOverhangMm2,
    aestheticOverhangMm2,
    projectedXYAreaMm2,
    estPeakAreaMm2,
    stage1Penalty: penalty,
  };
}

/**
 * Membrane stiffness proxy at a candidate LCD center (cx, cy).
 * Higher value => closer to stiffer vat clamp walls / lower film deflection / less snap.
 */
function membraneStiffnessProxy(vat, cx, cy, sizeX, sizeY) {
  const [u, v] = lcdToVatCoords(vat, cx, cy);
  const halfL = 0.5 * vat.L_long_mm;
  const halfS = 0.5 * vat.L_short_mm;
  const distLong = Math.max(6.0, halfL - Math.abs(u) - 0.35 * sizeX);
  const distShort = Math.max(6.0, halfS - Math.abs(v) - 0.35 * sizeY);
  // Stiffness ~ T_long / distLong^2 + T_short / distShort^2
  const kMem = (vat.T_long_N_per_mm / (distLong * distLong)) + (vat.T_short_N_per_mm / (distShort * distShort));
  // Tilting vat peels from front (-short) toward hinge (+short); front (-v) drops first with clean peel angle,
  // while back (+v) near the hinge has low peel angle and snaps harder. Reward front-corner clamp proximity.
  const hingeBonus = vat.vat_type === "tilting" ? (1.0 - 0.32 * (v / halfS)) : 1.0;
  return kMem * hingeBonus;
}

/**
 * Extract fast representative redundant-tree support contacts for Stage 3 peel evaluation.
 */
function extractFastContacts(mesh, faceTags, cosOverhang, zMinPlate) {
  const verts = mesh.verts;
  const triCount = mesh.triCount;
  const cellSize = 4.0;
  const cells = new Map();
  const stride = Math.max(1, Math.floor(triCount / 40000));

  for (let t = 0; t < triCount; t += stride) {
    const tag = faceTags ? faceTags[t] : 0;
    if (tag === CLASS_NO_TOUCH) continue;
    const o = t * 9;
    const ax = verts[o], ay = verts[o + 1], az = verts[o + 2];
    const bx = verts[o + 3], by = verts[o + 4], bz = verts[o + 5];
    const cx = verts[o + 6], cy = verts[o + 7], cz = verts[o + 8];
    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const vx = cx - ax, vy = cy - ay, vz = cz - az;
    const crx = uy * vz - uz * vy;
    const cry = uz * vx - ux * vz;
    const crz = ux * vy - uy * vx;
    const len = Math.hypot(crx, cry, crz);
    if (len < 1e-10) continue;
    const nz = crz / len;
    if (nz >= -cosOverhang) continue;

    const mx = (ax + bx + cx) / 3;
    const my = (ay + by + cy) / 3;
    const mz = (az + bz + cz) / 3;
    if (mz < zMinPlate - 0.5) continue;

    const gx = Math.floor(mx / cellSize);
    const gy = Math.floor(my / cellSize);
    const key = gx * 4096 + gy;
    const prev = cells.get(key);
    if (!prev || mz < prev.zMm) {
      const isBaseAnchor = mz <= zMinPlate + 16.0 && tag !== CLASS_AESTHETIC;
      cells.set(key, {
        longMm: mx,
        shortMm: my,
        zMm: mz,
        kind: "tip",
        tipDiameterMm: isBaseAnchor ? 0.58 : (tag === CLASS_AESTHETIC ? 0.30 : (tag === CLASS_CRITICAL_EDGE ? 0.48 : 0.45)),
        neckDiameterMm: isBaseAnchor ? 1.15 : 1.05,
        trunkDiameterMm: 2.20,
        heightMm: Math.max(2.0, mz),
        lateralOffsetMm: isBaseAnchor ? 1.1 : 1.6,
        trunkCount: isBaseAnchor ? 3 : 2,
        braceSpacingMm: 10.0,
      });
    }
  }

  return Array.from(cells.values());
}

/**
 * Evaluate one full candidate with real Phase 2 runPeelSim (Stage 3).
 */
function evaluateCandidateStage3(positions, faceTags, origBounds, cand, simParams, opts) {
  const cosOverhang = Math.cos(opts.overhangAngleDeg * DEG);
  const mesh = transformToEngineMesh(
    positions,
    origBounds,
    cand.rx, cand.ry, cand.rz,
    cand.plateCenterX, cand.plateCenterY,
    cand.targetMinZ
  );

  const zLo = mesh.bounds.zMin + 2.0;
  const zHi = Math.max(zLo + 2.0, mesh.bounds.zMax - 4.0);
  const nLayers = Math.max(6, opts.stage3Layers);
  const contacts = extractFastContacts(mesh, faceTags, cosOverhang, mesh.bounds.zMin);

  const layers = [];
  let peakAreaMm2 = 0;

  for (let i = 0; i < nLayers; i++) {
    const frac = nLayers > 1 ? i / (nLayers - 1) : 0.5;
    const z = zLo + frac * Math.max(1.0, zHi - zLo);
    const ps = sliceMeshAtZ(mesh, z, opts.stage3PixelMm);
    if (ps.empty) continue;
    if (ps.areaMm2 > peakAreaMm2) peakAreaMm2 = ps.areaMm2;

    // Active support points at this Z (contacts whose tip Z >= layer Z)
    const supPts = [];
    for (let c = 0; c < contacts.length; c++) {
      if (contacts[c].zMm >= z - 0.5) {
        supPts.push([contacts[c].longMm, contacts[c].shortMm]);
      }
    }

    layers.push({
      zMm: Number(z.toFixed(2)),
      partSlice: ps,
      supportPoints: supPts,
      partAreaMm2: ps.areaMm2,
      partPerimeterMm: ps.perimeterMm,
      minWallMm: ps.minWallMm,
    });
  }

  const peel = runPeelSim({
    vat: simParams.vat,
    resin: simParams.resin,
    layers,
    contacts,
    isLcdOrigin: true,
    gridStepMm: opts.stage3GridStepMm,
    includeFields: false,
  });

  const heightMm = mesh.bounds.zMax - mesh.bounds.zMin;
  const peelMargin = peel.minMargin;

  // Composite score (higher is better):
  // - Strongly rewards peel margin (especially crossing STOP 1.0x and WARN 3.0x)
  // - Strongly penalizes No-Touch overhangs
  // - Moderately penalizes Aesthetic overhangs, peak cross-section area, and excessive height
  const marginScore =
    Math.min(peelMargin, 6.0) * 42.0 +
    (peelMargin >= simParams.resin.peelMarginStop ? 28.0 : -35.0 * (simParams.resin.peelMarginStop - peelMargin)) +
    (peelMargin >= simParams.resin.peelMarginWarn ? 18.0 : 0.0);

  const penalty =
    cand.noTouchOverhangMm2 * 0.14 +
    cand.aestheticOverhangMm2 * 0.025 +
    peakAreaMm2 * 0.012 +
    heightMm * 0.18;

  const score = Number((marginScore - penalty).toFixed(2));

  const rationaleParts = [];
  if (cand.rx === 0 && cand.ry === 0 && cand.rz === 0) {
    rationaleParts.push("Baseline orientation");
  } else {
    rationaleParts.push("Tilted (" + cand.rx + ", " + cand.ry + ", " + cand.rz + " deg)");
  }
  if (cand.posLabel && cand.posLabel !== "center") {
    rationaleParts.push("shifted " + cand.posLabel + " toward stiffer vat film edge");
  } else {
    rationaleParts.push("centered on build plate");
  }
  rationaleParts.push(
    "peel margin " + peelMargin.toFixed(2) + "x (" + peel.verdict + ", " + peel.dominantFailureMode + " at z=" + peel.worstLayerZMm.toFixed(1) + " mm)"
  );
  if (cand.noTouchOverhangMm2 < 1.0) {
    rationaleParts.push("zero No-Touch overhang");
  } else {
    rationaleParts.push("No-Touch overhang " + cand.noTouchOverhangMm2.toFixed(0) + " mm2");
  }

  return {
    label: cand.label,
    posLabel: cand.posLabel,
    rotationDeg: { rx: cand.rx, ry: cand.ry, rz: cand.rz },
    offsetMm: {
      x: Number((cand.plateCenterX - origBounds.cx).toFixed(2)),
      y: Number((cand.plateCenterY - origBounds.cy).toFixed(2)),
      z: Number(cand.targetMinZ.toFixed(2)),
    },
    plateCenterMm: {
      x: Number(cand.plateCenterX.toFixed(2)),
      y: Number(cand.plateCenterY.toFixed(2)),
    },
    peelMargin: Number(peelMargin.toFixed(3)),
    verdict: peel.verdict,
    dominantFailureMode: peel.dominantFailureMode,
    worstZMm: Number(peel.worstLayerZMm.toFixed(2)),
    peakAreaMm2: Number(peakAreaMm2.toFixed(1)),
    heightMm: Number(heightMm.toFixed(2)),
    noTouchOverhangMm2: Number(cand.noTouchOverhangMm2.toFixed(1)),
    aestheticOverhangMm2: Number(cand.aestheticOverhangMm2.toFixed(1)),
    score,
    rationale: rationaleParts.join("; "),
    _mcData: { layers, contacts },
  };
}

/**
 * Coarse-to-fine Auto-Pose Search.
 *
 * @param {Float32Array | { positions?: Float32Array, verts?: Float32Array, faceTags?: Uint8Array, tags?: Uint8Array }} partMesh
 * @param {object} [userOptions]
 */
export function searchAutoPose(partMesh, userOptions = {}) {
  const t0 = now();
  const opts = { ...DEFAULT_AUTOPOSE_OPTIONS, ...userOptions };
  const positions = partMesh instanceof Float32Array ? partMesh : (partMesh.positions || partMesh.verts);
  if (!positions || positions.length < 9) {
    throw new Error("searchAutoPose requires a non-empty triangle mesh.");
  }
  const faceTags = opts.faceTags || (partMesh instanceof Float32Array ? null : (partMesh.faceTags || partMesh.tags || null));

  const cal = mergeCalibration(DEFAULT_CALIBRATION_PROFILE, opts.calibration || {});
  const simParams = toPeelSimParams(cal);
  const vat = simParams.vat;

  // Usable XY placement bounds: stay inside LCD print area (and inside optional plateBounds)
  const lcdW = vat.lcd_long_mm;
  const lcdH = vat.lcd_short_mm;
  const pb = opts.plateBounds || { minX: 0, maxX: lcdW, minY: 0, maxY: lcdH };
  const usableMinX = Math.max(pb.minX ?? 0, 0) + opts.plateMarginMm;
  const usableMaxX = Math.min(pb.maxX ?? lcdW, lcdW) - opts.plateMarginMm;
  const usableMinY = Math.max(pb.minY ?? 0, 0) + opts.plateMarginMm;
  const usableMaxY = Math.min(pb.maxY ?? lcdH, lcdH) - opts.plateMarginMm;
  const maxSpanX = Math.max(10, usableMaxX - usableMinX);
  const maxSpanY = Math.max(10, usableMaxY - usableMinY);

  const origBounds = computeBounds(positions);
  const cosOverhang = Math.cos(opts.overhangAngleDeg * DEG);
  const sample = buildSampledFaces(positions, faceTags, origBounds, opts.maxSampleTris);

  if (opts.onProgress) opts.onProgress({ stage: 1, pct: 10, detail: "Global orientation sweep" });

  // ------------------------------------------------------------------ Stage 1: Global orientation sweep
  // Coarse-to-fine multi-stage sweep resolved to 1 deg on rx, ry and rz:
  //   Stage 1: globalAngleStepDeg grid over the full orientation space (rx/rz -180..180, ry -90..90)
  //   Stage 1b: 3 deg sweep of the local neighborhood around the top diverse basins
  //   Stage 1c: 1 deg sweep (neighborhood + coordinate descent + per-axis line sweeps) around each basin
  const globalStep = Math.max(5, Math.round(Number(opts.globalAngleStepDeg ?? 6)));
  const mediumStep = 3;
  const sweepSample = buildSampledFaces(positions, faceTags, origBounds, Math.min(opts.maxSampleTris, 900));
  const wrap180 = (a) => {
    let v = Math.round(a);
    while (v > 180) v -= 360;
    while (v < -180) v += 360;
    return v;
  };
  const orientScores = [];
  const seenOrient = new Set();
  let baselineOrient = null;
  const addOrient = (rx, ry, rz) => {
    rx = wrap180(rx); ry = Math.round(ry); rz = wrap180(rz);
    const key = rx + "," + ry + "," + rz;
    if (seenOrient.has(key)) return null;
    seenOrient.add(key);
    const sc = scoreOrientationFast(sweepSample, rx, ry, rz, cosOverhang, maxSpanX, maxSpanY, opts.maxHeightMm);
    if (!sc) return null;
    orientScores.push(sc);
    return sc;
  };

  for (let rx = -180; rx < 180; rx += globalStep) {
    for (let ry = -90; ry <= 90; ry += globalStep) {
      if (!opts.allowYawSearch) { addOrient(rx, ry, 0); continue; }
      for (let rz = -180; rz < 180; rz += globalStep) addOrient(rx, ry, rz);
    }
  }
  // Anchor orientations (0/0/0 baseline and 90 deg yaw) are always scored
  addOrient(0, 0, 0);
  if (opts.allowYawSearch) addOrient(0, 0, 90);
  const globalCount = orientScores.length;

  // Fallback if baseline somehow exceeded strict LCD bounds
  baselineOrient = orientScores.find(o => o.rx === 0 && o.ry === 0 && o.rz === 0) || null;
  if (!baselineOrient) {
    baselineOrient = scoreOrientationFast(sample, 0, 0, 0, cosOverhang, 9999, 9999, 9999);
  }
  // Score everything on the sweep sample so penalties are comparable across stages.
  orientScores.sort((a, b) => a.stage1Penalty - b.stage1Penalty || a.rx - b.rx || a.ry - b.ry || a.rz - b.rz);

  // Pick diverse basins from the global sweep (at least 15 deg apart)
  const basinSeeds = [];
  const basinTarget = Math.max(opts.stage1KeepCount, Math.round(Number(opts.refineBasinCount ?? 10)));
  for (let i = 0; i < orientScores.length && basinSeeds.length < basinTarget; i++) {
    const o = orientScores[i];
    let tooClose = false;
    for (let k = 0; k < basinSeeds.length; k++) {
      const p = basinSeeds[k];
      const dAng = Math.hypot(wrapDelta(o.rx - p.rx), o.ry - p.ry, wrapDelta(o.rz - p.rz) * 0.7);
      if (dAng < 15.0) { tooClose = true; break; }
    }
    if (!tooClose) basinSeeds.push(o);
  }

  const yawOk = (rz) => opts.allowYawSearch || wrap180(rz) === 0;
  const evalCached = (rx, ry, rz) => {
    rx = wrap180(rx); ry = Math.round(ry); rz = wrap180(rz);
    if (!yawOk(rz)) return null;
    const key = rx + "," + ry + "," + rz;
    if (refineCache.has(key)) return refineCache.get(key);
    const sc = scoreOrientationFast(sweepSample, rx, ry, rz, cosOverhang, maxSpanX, maxSpanY, opts.maxHeightMm);
    refineCache.set(key, sc);
    if (sc && !seenOrient.has(key)) { seenOrient.add(key); orientScores.push(sc); }
    return sc;
  };
  const refineCache = new Map();
  const better = (a, b) => a && (!b || a.stage1Penalty < b.stage1Penalty - 1e-9);
  let mediumCount = 0;
  let fineCount = 0;

  // ---------------------------------------------------------- Stage 1b: 3 deg neighborhood sweep around each basin
  if (opts.onProgress) opts.onProgress({ stage: 1, pct: 20, detail: "Refining top orientations in 3 deg steps" });
  const mediumBest = [];
  for (const seed of basinSeeds) {
    let best = seed;
    const R = globalStep;
    for (let dx = -R; dx <= R; dx += mediumStep) {
      for (let dy = -R; dy <= R; dy += mediumStep) {
        for (let dz = (opts.allowYawSearch ? -R : 0); dz <= R; dz += mediumStep) {
          const sc = evalCached(seed.rx + dx, seed.ry + dy, seed.rz + dz);
          mediumCount++;
          if (better(sc, best)) best = sc;
        }
      }
    }
    mediumBest.push(best);
  }

  // ---------------------------------------------------------- Stage 1c: true 1 deg sweep around each basin
  if (opts.onProgress) opts.onProgress({ stage: 1, pct: 26, detail: "Refining orientations to 1 deg" });
  const fineBest = [];
  const fineOneDeg = (start) => {
    let best = start;
    // 1 deg neighborhood: all offsets -2..2 on each axis
    for (let dx = -2; dx <= 2; dx++) {
      for (let dy = -2; dy <= 2; dy++) {
        for (let dz = (opts.allowYawSearch ? -2 : 0); dz <= 2; dz++) {
          const sc = evalCached(best.rx + dx, best.ry + dy, best.rz + dz);
          fineCount++;
          if (better(sc, best)) best = sc;
        }
      }
    }
    // 1 deg coordinate descent (with diagonals) until a local optimum at 1 deg precision
    for (let round = 0; round < 12; round++) {
      let improved = false;
      const axes = opts.allowYawSearch ? [0, 1, 2] : [0, 1];
      const trials = [];
      for (const ax of axes) for (const d of [-1, 1]) { const t = [0, 0, 0]; t[ax] = d; trials.push(t); }
      for (let a = 0; a < axes.length; a++) {
        for (let b = a + 1; b < axes.length; b++) {
          for (const sa of [-1, 1]) for (const sb of [-1, 1]) {
            const t = [0, 0, 0]; t[axes[a]] = sa; t[axes[b]] = sb; trials.push(t);
          }
        }
      }
      for (const t of trials) {
        const sc = evalCached(best.rx + t[0], best.ry + t[1], best.rz + t[2]);
        fineCount++;
        if (better(sc, best)) { best = sc; improved = true; }
      }
      if (!improved) break;
    }
    // 1 deg line sweeps along each axis (+/- mediumStep neighborhood) so no 1 deg improvement is missed
    for (let pass = 0; pass < 2; pass++) {
      let improved = false;
      const axes = opts.allowYawSearch ? [0, 1, 2] : [0, 1];
      for (const ax of axes) {
        const base = [best.rx, best.ry, best.rz];
        for (let d = -mediumStep - 2; d <= mediumStep + 2; d++) {
          if (d === 0) continue;
          const t = base.slice(); t[ax] += d;
          const sc = evalCached(t[0], t[1], t[2]);
          fineCount++;
          if (better(sc, best)) { best = sc; improved = true; }
        }
      }
      if (!improved) break;
    }
    return best;
  };
  for (const m of mediumBest) fineBest.push(fineOneDeg(m));

  orientScores.sort((a, b) => a.stage1Penalty - b.stage1Penalty || a.rx - b.rx || a.ry - b.ry || a.rz - b.rz);

  // Deduplicate top orientations (at least 15 deg apart in angle space)
  const topOrients = [];
  for (let i = 0; i < orientScores.length && topOrients.length < opts.stage1KeepCount; i++) {
    const o = orientScores[i];
    let tooClose = false;
    for (let k = 0; k < topOrients.length; k++) {
      const p = topOrients[k];
      const dAng = Math.hypot(o.rx - p.rx, o.ry - p.ry, (o.rz - p.rz) * 0.7);
      if (dAng < 15.0) { tooClose = true; break; }
    }
    if (!tooClose) topOrients.push(o);
  }

  // Always include baseline (0,0,0) and 90-deg yaw (0,0,90) in Stage 2 so off-center & plate-axis swaps are always tested
  if (!topOrients.some(o => o.rx === 0 && o.ry === 0 && o.rz === 0)) {
    topOrients.push(baselineOrient);
  }
  if (opts.allowYawSearch && !topOrients.some(o => o.rx === 0 && o.ry === 0 && o.rz === 90)) {
    const yaw90 = orientScores.find(o => o.rx === 0 && o.ry === 0 && o.rz === 90);
    if (yaw90) topOrients.push(yaw90);
  }

  // Re-score the orientations that continue to Stage 2 on the full Stage 1 sample so placement
  // sizes and overhang penalties match the full-resolution proxy (sweep sample is only for coverage).
  for (let i = 0; i < topOrients.length; i++) {
    const o = topOrients[i];
    const full = scoreOrientationFast(sample, o.rx, o.ry, o.rz, cosOverhang, maxSpanX, maxSpanY, opts.maxHeightMm);
    if (full) topOrients[i] = full;
  }

  // Previous coarse anchor grid (kept so orientations the earlier search relied on stay verified)
  const legacyGrid = [
    [0, 0],
    [15, 0], [-15, 0], [30, 0], [-30, 0], [45, 0], [-45, 0],
    [0, 15], [0, -15], [0, 30], [0, -30], [0, 45], [0, -45],
    [20, 20], [20, -20], [-20, 20], [-20, -20],
    [35, 25], [35, -25], [-35, 25], [-35, -25],
    [45, 30], [-45, 30], [30, -45], [-30, -45],
    [60, 0], [-60, 0], [0, 60], [0, -60],
  ];
  const legacyYaws = opts.allowYawSearch ? [0, 30, -30, 60, 90] : [0];
  const legacyOrients = [];
  for (let i = 0; i < legacyGrid.length; i++) {
    const [rx, ry] = legacyGrid[i];
    const yaws = (rx === 0 && ry === 0) ? (opts.allowYawSearch ? [0, 45, 90] : [0]) : legacyYaws;
    for (let j = 0; j < yaws.length; j++) {
      const rz = yaws[j];
      if (topOrients.some(o => o.rx === rx && o.ry === ry && o.rz === rz)) continue;
      const sc = scoreOrientationFast(sample, rx, ry, rz, cosOverhang, maxSpanX, maxSpanY, opts.maxHeightMm);
      if (sc) legacyOrients.push(sc);
    }
  }
  legacyOrients.sort((a, b) => a.stage1Penalty - b.stage1Penalty);
  const legacyKeep = Math.max(0, Math.round(Number(opts.legacyAnchorKeepCount ?? 6)));
  const legacyTop = [];
  for (let i = 0; i < legacyOrients.length && legacyTop.length < legacyKeep; i++) {
    const o = legacyOrients[i];
    const dup = topOrients.concat(legacyTop).some(p => Math.hypot(wrapDelta(o.rx - p.rx), o.ry - p.ry, wrapDelta(o.rz - p.rz) * 0.7) < 8.0);
    if (!dup) legacyTop.push(o);
  }

  if (opts.onProgress) opts.onProgress({ stage: 2, pct: 35, detail: "Off-center plate search" });

  // ------------------------------------------------------------------ Stage 2: Off-Center Plate Search
  const stage2Candidates = [];
  const centerPlateX = 0.5 * (usableMinX + usableMaxX);
  const centerPlateY = 0.5 * (usableMinY + usableMaxY);

  for (let i = 0; i < topOrients.length; i++) {
    const o = topOrients[i];
    const halfX = 0.5 * o.sizeX;
    const halfY = 0.5 * o.sizeY;
    const loX = Math.min(centerPlateX, usableMinX + halfX);
    const hiX = Math.max(centerPlateX, usableMaxX - halfX);
    const loY = Math.min(centerPlateY, usableMinY + halfY);
    const hiY = Math.max(centerPlateY, usableMaxY - halfY);

    const placements = [{ x: centerPlateX, y: centerPlateY, posLabel: "center" }];
    if (opts.allowOffCenter) {
      placements.push(
        { x: loX, y: hiY, posLabel: "back-left" },
        { x: hiX, y: hiY, posLabel: "back-right" },
        { x: loX, y: loY, posLabel: "front-left" },
        { x: hiX, y: loY, posLabel: "front-right" },
        { x: centerPlateX, y: hiY, posLabel: "back-edge" },
        { x: loX, y: centerPlateY, posLabel: "left-edge" },
        { x: hiX, y: centerPlateY, posLabel: "right-edge" }
      );
    }

    // Score each placement with membrane stiffness proxy and keep best 2 per orientation
    const scoredPlaces = placements.map(pl => ({
      ...o,
      plateCenterX: pl.x,
      plateCenterY: pl.y,
      posLabel: pl.posLabel,
      targetMinZ: (o.rx === 0 && o.ry === 0 && o.rz === 0 && pl.posLabel === "center")
        ? Math.max(opts.targetClearanceMm, origBounds.minZ)
        : opts.targetClearanceMm,
      kProxy: membraneStiffnessProxy(vat, pl.x, pl.y, o.sizeX, o.sizeY),
    }));
    scoredPlaces.sort((a, b) => b.kProxy - a.kProxy);

    // Keep best 2 off-center placements for top orientations and anchored poses (0/0/0, 0/0/90)
    const isAnchoredOrient = (o.rx === 0 && o.ry === 0 && (o.rz === 0 || o.rz === 90));
    const keepPerOrient = (i < 4 || isAnchoredOrient) ? 2 : 1;
    // For anchored orientations, include best front-biased AND best left/back-edge placement to cover both peel regimes
    const pickedPlaces = scoredPlaces.slice(0, Math.min(keepPerOrient, scoredPlaces.length));
    if (isAnchoredOrient) {
      const alt = scoredPlaces.find(pl => (pl.posLabel === "back-left" || pl.posLabel === "left-edge") && !pickedPlaces.includes(pl));
      if (alt) pickedPlaces.push(alt);
    }
    for (let k = 0; k < pickedPlaces.length; k++) {
      const p = pickedPlaces[k];
      const isAnchoredPose = (p.rx === 0 && p.ry === 0 && (p.rz === 0 || p.rz === 90));
      stage2Candidates.push({
        ...p,
        label: (p.rx === 0 && p.ry === 0 && p.rz === 0 ? "Baseline" : "Tilt " + p.rx + "/" + p.ry + "/" + p.rz) + " (" + p.posLabel + ")",
        stage2RankScore: p.kProxy * 12000.0 - p.stage1Penalty * 0.001 + (isAnchoredPose ? 25.0 : 0.0),
      });
    }
  }

  stage2Candidates.sort((a, b) => b.stage2RankScore - a.stage2RankScore);
  const stage3Queue = stage2Candidates.slice(0, opts.stage3MaxCandidates);
  // Add best placements of the legacy anchor orientations so earlier verified poses are never lost
  for (const o of legacyTop) {
    const halfX = 0.5 * o.sizeX;
    const halfY = 0.5 * o.sizeY;
    const loX = Math.min(centerPlateX, usableMinX + halfX);
    const hiX = Math.max(centerPlateX, usableMaxX - halfX);
    const loY = Math.min(centerPlateY, usableMinY + halfY);
    const hiY = Math.max(centerPlateY, usableMaxY - halfY);
    const placements = [{ x: centerPlateX, y: centerPlateY, posLabel: "center" }];
    if (opts.allowOffCenter) {
      placements.push(
        { x: loX, y: hiY, posLabel: "back-left" },
        { x: hiX, y: hiY, posLabel: "back-right" },
        { x: loX, y: loY, posLabel: "front-left" },
        { x: hiX, y: loY, posLabel: "front-right" }
      );
    }
    const scored = placements.map(pl => ({ ...o, plateCenterX: pl.x, plateCenterY: pl.y, posLabel: pl.posLabel, targetMinZ: opts.targetClearanceMm, kProxy: membraneStiffnessProxy(vat, pl.x, pl.y, o.sizeX, o.sizeY) }));
    scored.sort((a, b) => b.kProxy - a.kProxy);
    for (const p of scored.slice(0, 2)) {
      stage2Candidates.push(p);
      stage3Queue.push({
        ...p,
        label: "Tilt " + p.rx + "/" + p.ry + "/" + p.rz + " (" + p.posLabel + ")",
        stage2RankScore: p.kProxy * 12000.0 - p.stage1Penalty * 0.001,
      });
    }
  }

  if (opts.onProgress) opts.onProgress({ stage: 3, pct: 55, detail: "Phase 2 peel verification" });

  // ------------------------------------------------------------------ Stage 3: Fine Phase 2 Peel Verification
  // Always evaluate original baseline pose as reference
  const baselineResult = evaluateCandidateStage3(
    positions,
    faceTags,
    origBounds,
    {
      ...baselineOrient,
      plateCenterX: origBounds.cx,
      plateCenterY: origBounds.cy,
      posLabel: "center",
      targetMinZ: Math.max(0.5, origBounds.minZ),
      label: "Baseline (original)",
    },
    simParams,
    opts
  );

  const evaluated = [];
  for (let i = 0; i < stage3Queue.length; i++) {
    const res = evaluateCandidateStage3(positions, faceTags, origBounds, stage3Queue[i], simParams, opts);
    evaluated.push(res);
    if (opts.onProgress) {
      opts.onProgress({
        stage: 3,
        pct: Math.round(55 + (40 * (i + 1)) / stage3Queue.length),
        detail: "Verified " + (i + 1) + "/" + stage3Queue.length + " poses",
      });
    }
  }

  evaluated.sort((a, b) => b.score - a.score);

  // Deduplicate top K recommendations so each recommendation is distinct
  const recommendations = [];
  for (let i = 0; i < evaluated.length && recommendations.length < opts.topK; i++) {
    const c = evaluated[i];
    const dup = recommendations.some(r =>
      Math.abs(r.rotationDeg.rx - c.rotationDeg.rx) < 5 &&
      Math.abs(r.rotationDeg.ry - c.rotationDeg.ry) < 5 &&
      Math.abs(r.rotationDeg.rz - c.rotationDeg.rz) < 5 &&
      Math.hypot(r.offsetMm.x - c.offsetMm.x, r.offsetMm.y - c.offsetMm.y) < 10
    );
    if (!dup) {
      recommendations.push({ rank: recommendations.length + 1, ...c });
    }
  }

  // Fast Monte Carlo print confidence pass on baseline + Top K recommendations
  const mcTrials = Math.max(0, Math.round(Number(opts.mcTrials ?? 40)));
  const mcPreset = opts.mcPreset || "typical";
  const attachMc = (cand, seedOffset) => {
    if (!cand) return;
    if (mcTrials > 0 && cand._mcData && cand._mcData.layers && cand._mcData.layers.length) {
      const mc = runMonteCarloSim({
        layers: cand._mcData.layers,
        contacts: cand._mcData.contacts,
        vat: simParams.vat,
        resin: simParams.resin,
        isLcdOrigin: true,
        trialCount: mcTrials,
        maxLayers: cand._mcData.layers.length,
        gridStepMm: 6.0,
        seed: 20261221 + seedOffset * 97,
        preset: mcPreset,
      });
      cand.successProbability = mc.successProbability;
      cand.successPct = mc.successPct;
      cand.ciLow = mc.ciLow;
      cand.ciHigh = mc.ciHigh;
    }
    delete cand._mcData;
  };
  attachMc(baselineResult, 0);
  for (let i = 0; i < recommendations.length; i++) attachMc(recommendations[i], i + 1);
  for (let i = 0; i < evaluated.length; i++) delete evaluated[i]._mcData;

  const runtimeMs = Number((now() - t0).toFixed(1));
  if (opts.onProgress) opts.onProgress({ stage: 3, pct: 100, detail: "Auto-Pose complete" });

  return {
    baseline: baselineResult,
    recommendations,
    angleSweep: {
      globalStepDeg: globalStep,
      mediumStepDeg: mediumStep,
      fineStepDeg: 1,
      globalOrientations: globalCount,
      mediumEvaluations: mediumCount,
      fineEvaluations: fineCount,
      basinsRefined: fineBest.length,
      refinedBasins: fineBest.map((o) => ({ rx: o.rx, ry: o.ry, rz: o.rz, stage1Penalty: Number(o.stage1Penalty.toFixed(2)) })),
    },
    candidatesEvaluated: {
      stage1Orientations: orientScores.length,
      stage2Placements: stage2Candidates.length,
      stage3Verified: evaluated.length,
    },
    calibration: cal,
    runtimeMs,
  };
}
