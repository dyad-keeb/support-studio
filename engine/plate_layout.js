// plate_layout.js - Phase 5 Multi-Part Plate Proximity & Load Balancing Engine.
// Evaluates inter-part XY clearance (convex hull polygon distance), build-area wall clearance,
// coupled anisotropic membrane peel interaction across all parts on the L_long x L_short vat window,
// and center-of-peel load balance. Optimizes 2+ part placements to maximize worst-case part peel margin
// while keeping clean inter-part clearance and balanced plate load.

import {
  normalizeVatConfig,
  createMembraneGrid,
  clearGridRoles,
  stampMaskOnGrid,
  lcdToVatCoords,
  solveMembranePeel,
} from "./peel_membrane.js";

import {
  normalizeResinParams,
  computeContactStiffness,
  evaluateLayerMechanics,
} from "./support_mechanics.js";

import {
  mergeCalibration,
  toPeelSimParams,
} from "./calibration_profile.js";

import {
  sliceMeshAtZ,
} from "./stl_slice.js";

const now = () => (typeof performance !== "undefined" ? performance.now() : Date.now());

// ---------------------------------------------------------------- 2D geometry & clearance
function computeBoundsAndHull(positions) {
  const nVerts = Math.floor((positions?.length || 0) / 3);
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity, minZ = Infinity, maxZ = -Infinity;
  const step = Math.max(1, Math.floor(nVerts / 4000));
  const pts = [];
  for (let i = 0; i < nVerts; i++) {
    const x = positions[i * 3];
    const y = positions[i * 3 + 1];
    const z = positions[i * 3 + 2];
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
    if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
    if (i % step === 0) pts.push([x, y]);
  }
  if (!pts.length) {
    return {
      bounds: { minX: 0, maxX: 0, minY: 0, maxY: 0, minZ: 0, maxZ: 0, sizeX: 0, sizeY: 0, cx: 0, cy: 0 },
      hull: [],
    };
  }
  // Andrew's monotone chain convex hull
  pts.sort((a, b) => (a[0] === b[0] ? a[1] - b[1] : a[0] - b[0]));
  const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lower = [];
  for (const p of pts) {
    while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], p) <= 0) lower.pop();
    lower.push(p);
  }
  const upper = [];
  for (let i = pts.length - 1; i >= 0; i--) {
    const p = pts[i];
    while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], p) <= 0) upper.pop();
    upper.push(p);
  }
  lower.pop();
  upper.pop();
  const hull = lower.concat(upper);
  return {
    bounds: {
      minX, maxX, minY, maxY, minZ, maxZ,
      sizeX: Math.max(0, maxX - minX),
      sizeY: Math.max(0, maxY - minY),
      cx: 0.5 * (minX + maxX),
      cy: 0.5 * (minY + maxY),
    },
    hull: hull.length >= 3 ? hull : [[minX, minY], [maxX, minY], [maxX, maxY], [minX, maxY]],
  };
}

function translateHull(hull, dx, dy) {
  return hull.map((p) => [p[0] + dx, p[1] + dy]);
}

function pointToSegDist(px, py, ax, ay, bx, by) {
  const vx = bx - ax, vy = by - ay;
  const l2 = vx * vx + vy * vy;
  if (l2 < 1e-12) return Math.hypot(px - ax, py - ay);
  const t = Math.max(0, Math.min(1, ((px - ax) * vx + (py - ay) * vy) / l2));
  return Math.hypot(px - (ax + t * vx), py - (ay + t * vy));
}

function pointInConvexPoly(px, py, poly) {
  const n = poly.length;
  if (n < 3) return false;
  for (let i = 0; i < n; i++) {
    const a = poly[i], b = poly[(i + 1) % n];
    const c = (b[0] - a[0]) * (py - a[1]) - (b[1] - a[1]) * (px - a[0]);
    if (c < -1e-9) return false;
  }
  return true;
}

function segsIntersect(a, b, c, d) {
  const orient = (p, q, r) => (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
  const o1 = orient(a, b, c), o2 = orient(a, b, d);
  const o3 = orient(c, d, a), o4 = orient(c, d, b);
  return (o1 * o2 < 0) && (o3 * o4 < 0);
}

/**
 * Signed minimum XY edge-to-edge distance between two convex polygons.
 * Positive = separated gap (mm); <= 0 = touching or overlapping.
 */
export function convexPolygonDistanceMm(polyA, polyB) {
  if (!polyA.length || !polyB.length) return 999;
  const nA = polyA.length, nB = polyB.length;
  for (let i = 0; i < nA; i++) {
    if (pointInConvexPoly(polyA[i][0], polyA[i][1], polyB)) return -1.0;
  }
  for (let j = 0; j < nB; j++) {
    if (pointInConvexPoly(polyB[j][0], polyB[j][1], polyA)) return -1.0;
  }
  for (let i = 0; i < nA; i++) {
    const a1 = polyA[i], a2 = polyA[(i + 1) % nA];
    for (let j = 0; j < nB; j++) {
      const b1 = polyB[j], b2 = polyB[(j + 1) % nB];
      if (segsIntersect(a1, a2, b1, b2)) return -1.0;
    }
  }
  let minD = Infinity;
  for (let i = 0; i < nA; i++) {
    const p = polyA[i];
    for (let j = 0; j < nB; j++) {
      const b1 = polyB[j], b2 = polyB[(j + 1) % nB];
      const d = pointToSegDist(p[0], p[1], b1[0], b1[1], b2[0], b2[1]);
      if (d < minD) minD = d;
    }
  }
  for (let j = 0; j < nB; j++) {
    const p = polyB[j];
    for (let i = 0; i < nA; i++) {
      const a1 = polyA[i], a2 = polyA[(i + 1) % nA];
      const d = pointToSegDist(p[0], p[1], a1[0], a1[1], a2[0], a2[1]);
      if (d < minD) minD = d;
    }
  }
  return minD;
}

// ---------------------------------------------------------------- slicing cache per part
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
      if (u < minU) minU = u; if (u > maxU) maxU = u;
      if (v < minV) minV = v; if (v > maxV) maxV = v;
      if (z < lo) lo = z; if (z > hi) hi = z;
    }
    triZMin[t] = lo; triZMax[t] = hi;
    if (lo < minZ) minZ = lo; if (hi > maxZ) maxZ = hi;
  }
  return {
    triCount, verts, triZMin, triZMax,
    bounds: { longMin: minU, longMax: maxU, shortMin: minV, shortMax: maxV, zMin: minZ, zMax: maxZ },
  };
}

function buildPartDescriptor(part, idx, nSlices = 5, pixelMm = 1.2) {
  const pos = part.positions instanceof Float32Array ? part.positions : Float32Array.from(part.positions || []);
  const { bounds, hull } = computeBoundsAndHull(pos);
  const mesh = meshFromPositions(pos);
  const spanZ = Math.max(1.0, bounds.maxZ - bounds.minZ);
  const slices = [];
  for (let i = 0; i < nSlices; i++) {
    const frac = nSlices === 1 ? 0.5 : i / (nSlices - 1);
    const z = bounds.minZ + (0.12 + 0.78 * frac) * spanZ;
    const sl = sliceMeshAtZ(mesh, z, pixelMm);
    if (!sl.empty) slices.push({ zMm: Number(z.toFixed(2)), slice: sl });
  }
  // Synthesize baseline contacts for this part in its original LCD coordinates
  const contacts = [];
  for (let si = 0; si < slices.length; si++) {
    const sl = slices[si].slice;
    const b = sl.bounds;
    const uSpan = Math.max(1, b.longMax - b.longMin);
    const vSpan = Math.max(1, b.shortMax - b.shortMin);
    const nU = Math.max(2, Math.min(4, Math.round(uSpan / 24)));
    const nV = Math.max(2, Math.min(3, Math.round(vSpan / 24)));
    for (let iu = 0; iu < nU; iu++) {
      for (let iv = 0; iv < nV; iv++) {
        contacts.push({
          longMm: b.longMin + ((iu + 0.5) / nU) * uSpan,
          shortMm: b.shortMin + ((iv + 0.5) / nV) * vSpan,
          zMm: Math.max(0.5, slices[si].zMm - 0.5),
          kind: "tip",
          tipDiameterMm: 0.55,
          neckDiameterMm: 1.0,
          trunkDiameterMm: 2.0,
          heightMm: Math.max(3.0, slices[si].zMm),
          lateralOffsetMm: 1.5,
          trunkCount: 2,
          braceSpacingMm: 14.0,
        });
      }
    }
  }
  return {
    id: part.id ?? idx,
    name: part.name || ("Part " + (idx + 1)),
    bounds,
    hull,
    slices,
    contacts,
  };
}

function shiftSlice(sl, dx, dy) {
  return {
    ...sl,
    bounds: {
      longMin: sl.bounds.longMin + dx,
      longMax: sl.bounds.longMax + dx,
      shortMin: sl.bounds.shortMin + dy,
      shortMax: sl.bounds.shortMax + dy,
    },
  };
}

function resolvePlateDims(vatConfig, calibration) {
  const cal = mergeCalibration(undefined, calibration || {});
  const sim = toPeelSimParams(cal);
  const vat = normalizeVatConfig(vatConfig ? { ...sim.vat, ...vatConfig } : sim.vat);
  const resin = normalizeResinParams(sim.resin);
  const lcdLong = Number(vatConfig?.lcdLongMm ?? vatConfig?.lcd_long_mm ?? vat.lcd_long_mm ?? cal.lcdLongMm ?? 218.88);
  const lcdShort = Number(vatConfig?.lcdShortMm ?? vatConfig?.lcd_short_mm ?? vat.lcd_short_mm ?? cal.lcdShortMm ?? 122.88);
  return { cal, vat, resin, lcdLong, lcdShort };
}

// ---------------------------------------------------------------- layout evaluation
function evaluateDescriptorsAtOffsets(descs, offsets, ctx, options = {}) {
  const { vat, resin, lcdLong, lcdShort } = ctx;
  const minGapMm = Number(options.minGapMm ?? 6.0);
  const wallMarginMm = Number(options.wallMarginMm ?? 4.0);
  const gridStepMm = Number(options.gridStepMm ?? 5.0);
  const n = descs.length;

  // 1. Bounds, wall clearance, and pairwise convex-hull XY gap
  const shiftedBounds = new Array(n);
  const shiftedHulls = new Array(n);
  let minWallClearanceMm = Infinity;

  for (let i = 0; i < n; i++) {
    const dx = offsets[i][0], dy = offsets[i][1];
    const b = descs[i].bounds;
    const sb = {
      minX: b.minX + dx,
      maxX: b.maxX + dx,
      minY: b.minY + dy,
      maxY: b.maxY + dy,
      cx: b.cx + dx,
      cy: b.cy + dy,
      sizeX: b.sizeX,
      sizeY: b.sizeY,
    };
    shiftedBounds[i] = sb;
    shiftedHulls[i] = translateHull(descs[i].hull, dx, dy);
    const wc = Math.min(sb.minX, lcdLong - sb.maxX, sb.minY, lcdShort - sb.maxY);
    if (wc < minWallClearanceMm) minWallClearanceMm = wc;
  }
  if (!Number.isFinite(minWallClearanceMm)) minWallClearanceMm = 0;

  let minInterPartGapMm = n < 2 ? null : Infinity;
  let overlapCount = 0;
  for (let i = 0; i < n; i++) {
    for (let j = i + 1; j < n; j++) {
      const d = convexPolygonDistanceMm(shiftedHulls[i], shiftedHulls[j]);
      if (d <= 0) overlapCount++;
      if (d < minInterPartGapMm) minInterPartGapMm = d;
    }
  }

  // 2. Coupled Stage 1 anisotropic membrane peel + Stage 2 mechanics per part
  const grid = createMembraneGrid(vat, gridStepMm);
  const perPart = new Array(n);
  let worstPartPeelMargin = Infinity;
  let totalForce = 0;
  let weightedU = 0;
  let weightedV = 0;

  for (let i = 0; i < n; i++) {
    const d = descs[i];
    const dx = offsets[i][0], dy = offsets[i][1];

    // Shift this part's contacts into vat-centered coordinates
    const contacts = new Array(d.contacts.length);
    const stiffnesses = new Array(d.contacts.length);
    for (let ci = 0; ci < d.contacts.length; ci++) {
      const rc = d.contacts[ci];
      const [u, v] = lcdToVatCoords(vat, rc.longMm + dx, rc.shortMm + dy);
      const norm = { ...rc, longMm: u, shortMm: v };
      contacts[ci] = norm;
      stiffnesses[ci] = computeContactStiffness(norm, resin);
    }

    let partWorstMargin = 99.0;
    let partPeakForceN = 0;
    let partDominantMode = "none";

    for (let si = 0; si < d.slices.length; si++) {
      const zMm = d.slices[si].zMm;
      const targetSlice = shiftSlice(d.slices[si].slice, dx, dy);
      clearGridRoles(grid);

      // Stamp all OTHER parts on the plate as ROLE_NEIGHBOR at matching relative height
      for (let j = 0; j < n; j++) {
        if (j === i) continue;
        const other = descs[j];
        if (!other.slices.length) continue;
        // Find closest Z slice on neighbor
        let bestSl = other.slices[0];
        let bestDz = Math.abs(bestSl.zMm - zMm);
        for (let k = 1; k < other.slices.length; k++) {
          const dz = Math.abs(other.slices[k].zMm - zMm);
          if (dz < bestDz) { bestDz = dz; bestSl = other.slices[k]; }
        }
        if (bestDz <= 25.0) {
          const ns = shiftSlice(bestSl.slice, offsets[j][0], offsets[j][1]);
          stampMaskOnGrid(grid, ns.mask, ns.nLong, ns.nShort, ns.bounds, 3, true);
        }
      }

      // Stamp target part as ROLE_TARGET_PART
      stampMaskOnGrid(grid, targetSlice.mask, targetSlice.nLong, targetSlice.nShort, targetSlice.bounds, 1, true);

      const membrane = solveMembranePeel(grid, {
        adhesionToughnessNPerMm: resin.adhesionToughnessNPerMm,
        suctionViscosityScale: resin.suctionViscosityScale,
        partAreaMm2: targetSlice.areaMm2,
        partPerimeterMm: targetSlice.perimeterMm,
        includeFields: false,
      });

      const layer = {
        zMm,
        partSlice: targetSlice,
        partAreaMm2: targetSlice.areaMm2,
        partPerimeterMm: targetSlice.perimeterMm,
        minWallMm: targetSlice.minWallMm,
      };
      const mech = evaluateLayerMechanics(layer, membrane, grid, contacts, stiffnesses, resin);
      if (mech.minMargin < partWorstMargin) {
        partWorstMargin = mech.minMargin;
        partDominantMode = mech.dominantMode;
      }
      if (mech.totalVerticalForceN > partPeakForceN) partPeakForceN = mech.totalVerticalForceN;
    }

    if (partWorstMargin < worstPartPeelMargin) worstPartPeelMargin = partWorstMargin;

    const [partVatU, partVatV] = lcdToVatCoords(vat, shiftedBounds[i].cx, shiftedBounds[i].cy);
    const wForce = Math.max(0.5, partPeakForceN);
    totalForce += wForce;
    weightedU += partVatU * wForce;
    weightedV += partVatV * wForce;

    perPart[i] = {
      id: d.id,
      name: d.name,
      dx: Number(dx.toFixed(2)),
      dy: Number(dy.toFixed(2)),
      centerLongMm: Number(shiftedBounds[i].cx.toFixed(2)),
      centerShortMm: Number(shiftedBounds[i].cy.toFixed(2)),
      peelMargin: Number(partWorstMargin.toFixed(2)),
      peakForceN: Number(partPeakForceN.toFixed(2)),
      dominantMode: partDominantMode,
    };
  }

  if (!Number.isFinite(worstPartPeelMargin)) worstPartPeelMargin = 0;

  // 3. Center-of-peel load balance across L_long and L_short
  const copLongMm = totalForce > 0 ? weightedU / totalForce : 0;
  const copShortMm = totalForce > 0 ? weightedV / totalForce : 0;
  const eccLong = Math.min(1, Math.abs(copLongMm) / Math.max(1, vat.L_long_mm * 0.5));
  const eccShort = Math.min(1, Math.abs(copShortMm) / Math.max(1, vat.L_short_mm * 0.5));
  const loadBalanceScore = Number((100 * Math.max(0, 1 - Math.hypot(eccLong, eccShort))).toFixed(1));

  // 4. Overall status
  let status = "PASS";
  const issues = [];
  if (overlapCount > 0 || (minInterPartGapMm !== null && minInterPartGapMm <= 0)) {
    status = "STOP";
    issues.push("Parts overlap on the plate.");
  } else if (minInterPartGapMm !== null && minInterPartGapMm < 4.0) {
    status = "WARN";
    issues.push("Tight inter-part clearance (" + minInterPartGapMm.toFixed(1) + " mm < 4 mm).");
  } else if (minInterPartGapMm !== null && minInterPartGapMm < minGapMm) {
    status = "WARN";
    issues.push("Inter-part clearance below target (" + minInterPartGapMm.toFixed(1) + " mm < " + minGapMm.toFixed(0) + " mm).");
  }

  if (minWallClearanceMm < 0) {
    status = "STOP";
    issues.push("Part extends outside usable build area.");
  } else if (minWallClearanceMm < Math.min(2.0, wallMarginMm)) {
    if (status === "PASS") status = "WARN";
    issues.push("Part sits close to build-area edge (" + minWallClearanceMm.toFixed(1) + " mm).");
  }

  if (worstPartPeelMargin < 1.0) {
    status = "STOP";
    issues.push("Worst part peel margin below 1.0x (" + worstPartPeelMargin.toFixed(2) + "x).");
  } else if (worstPartPeelMargin < 3.0 && status === "PASS") {
    status = "WARN";
    issues.push("Worst part peel margin in watch band (" + worstPartPeelMargin.toFixed(2) + "x).");
  }

  if (n >= 2 && loadBalanceScore < 55 && status === "PASS") {
    status = "WARN";
    issues.push("Plate peel load is off-center (" + loadBalanceScore.toFixed(0) + "% balance).");
  }

  return {
    partCount: n,
    vatWindow: { L_long_mm: vat.L_long_mm, L_short_mm: vat.L_short_mm },
    lcdArea: { L_long_mm: lcdLong, L_short_mm: lcdShort },
    minInterPartGapMm: minInterPartGapMm === null ? null : Number(minInterPartGapMm.toFixed(2)),
    minWallClearanceMm: Number(minWallClearanceMm.toFixed(2)),
    overlapCount,
    worstPartPeelMargin: Number(worstPartPeelMargin.toFixed(2)),
    centerOfPeelMm: { L_long: Number(copLongMm.toFixed(2)), L_short: Number(copShortMm.toFixed(2)) },
    eccentricity: { L_long: Number(eccLong.toFixed(3)), L_short: Number(eccShort.toFixed(3)) },
    loadBalanceScore,
    perPart,
    status,
    issues,
  };
}

/**
 * Evaluate current multi-part plate layout without moving parts.
 */
export function evaluatePlateLayout(parts, vatConfig, calibration, options = {}) {
  const t0 = now();
  const list = Array.isArray(parts) ? parts : [];
  const ctx = resolvePlateDims(vatConfig, calibration);
  const descs = list.map((p, i) => buildPartDescriptor(p, i, Number(options.nSlices ?? 5), Number(options.pixelMm ?? 1.2)));
  const zeroOffsets = descs.map(() => [0, 0]);
  const evalRes = evaluateDescriptorsAtOffsets(descs, zeroOffsets, ctx, options);
  return { ...evalRes, runtimeMs: Number((now() - t0).toFixed(1)) };
}

// ---------------------------------------------------------------- candidate generation
function clampCenter(cx, cy, sizeX, sizeY, lcdLong, lcdShort, margin) {
  const halfX = sizeX * 0.5;
  const halfY = sizeY * 0.5;
  const loX = Math.min(lcdLong * 0.5, margin + halfX);
  const hiX = Math.max(lcdLong * 0.5, lcdLong - margin - halfX);
  const loY = Math.min(lcdShort * 0.5, margin + halfY);
  const hiY = Math.max(lcdShort * 0.5, lcdShort - margin - halfY);
  return [
    Math.max(loX, Math.min(hiX, cx)),
    Math.max(loY, Math.min(hiY, cy)),
  ];
}

function offsetsFromCenters(descs, centers) {
  return descs.map((d, i) => [centers[i][0] - d.bounds.cx, centers[i][1] - d.bounds.cy]);
}

function generateCandidates(descs, lcdLong, lcdShort, minGapMm, wallMarginMm) {
  const n = descs.length;
  const candidates = [];

  const pushCenters = (label, rawCenters) => {
    const clamped = rawCenters.map((c, i) =>
      clampCenter(c[0], c[1], descs[i].bounds.sizeX, descs[i].bounds.sizeY, lcdLong, lcdShort, wallMarginMm)
    );
    candidates.push({ label, offsets: offsetsFromCenters(descs, clamped) });
  };

  if (n === 2) {
    const b0 = descs[0].bounds, b1 = descs[1].bounds;
    const xL0 = wallMarginMm + b0.sizeX * 0.5;
    const xR1 = lcdLong - wallMarginMm - b1.sizeX * 0.5;
    const xL1 = wallMarginMm + b1.sizeX * 0.5;
    const xR0 = lcdLong - wallMarginMm - b0.sizeX * 0.5;
    const yF0 = wallMarginMm + b0.sizeY * 0.5;
    const yB0 = lcdShort - wallMarginMm - b0.sizeY * 0.5;
    const yF1 = wallMarginMm + b1.sizeY * 0.5;
    const yB1 = lcdShort - wallMarginMm - b1.sizeY * 0.5;
    const yMid = lcdShort * 0.5;
    const xMid = lcdLong * 0.5;

    // Diagonal corners (highest film stiffness + near-zero center-of-peel eccentricity)
    pushCenters("diagonal-FL-BR", [[xL0, yF0], [xR1, yB1]]);
    pushCenters("diagonal-BL-FR", [[xL0, yB0], [xR1, yF1]]);
    pushCenters("diagonal-BR-FL", [[xR0, yB0], [xL1, yF1]]);
    pushCenters("diagonal-FR-BL", [[xR0, yF0], [xL1, yB1]]);

    // Edge pairs along L_long (back, front, mid)
    pushCenters("back-pair", [[xL0, yB0], [xR1, yB1]]);
    pushCenters("front-pair", [[xL0, yF0], [xR1, yF1]]);
    pushCenters("mid-LR-pair", [[xL0, yMid], [xR1, yMid]]);

    // Inset diagonal & quarter-span pairs
    pushCenters("inset-diag-1", [[lcdLong * 0.25, lcdShort * 0.28], [lcdLong * 0.75, lcdShort * 0.72]]);
    pushCenters("inset-diag-2", [[lcdLong * 0.25, lcdShort * 0.72], [lcdLong * 0.75, lcdShort * 0.28]]);
    pushCenters("inset-LR", [[lcdLong * 0.26, yMid], [lcdLong * 0.74, yMid]]);

    // Front-back along L_short
    pushCenters("front-back-pair", [[xMid, yF0], [xMid, yB1]]);
  } else if (n >= 3) {
    // 4-corner quadrant placement + row packing along L_long
    const corners = [
      [0.22, 0.25], [0.78, 0.75], [0.22, 0.75], [0.78, 0.25],
      [0.50, 0.25], [0.50, 0.75],
    ];
    pushCenters("quadrant-corners", descs.map((_, i) => {
      const c = corners[i % corners.length];
      return [lcdLong * c[0], lcdShort * c[1]];
    }));
    // Staggered row along L_long
    pushCenters("staggered-row", descs.map((_, i) => {
      const frac = n === 1 ? 0.5 : (i + 0.5) / n;
      const yFrac = i % 2 === 0 ? 0.28 : 0.72;
      return [lcdLong * frac, lcdShort * yFrac];
    }));
    // Even row along L_long
    pushCenters("even-row", descs.map((_, i) => {
      const frac = (i + 0.5) / n;
      return [lcdLong * frac, lcdShort * 0.5];
    }));
  }

  // Add a greedy repulsion-resolved candidate starting from current positions (fallback for large parts)
  const centers = descs.map((d) => [d.bounds.cx, d.bounds.cy]);
  for (let iter = 0; iter < 40; iter++) {
    let moved = false;
    for (let i = 0; i < n; i++) {
      for (let j = i + 1; j < n; j++) {
        const dx = centers[j][0] - centers[i][0];
        const dy = centers[j][1] - centers[i][1];
        const reqX = 0.5 * (descs[i].bounds.sizeX + descs[j].bounds.sizeX) + minGapMm;
        const reqY = 0.5 * (descs[i].bounds.sizeY + descs[j].bounds.sizeY) + minGapMm;
        const ox = reqX - Math.abs(dx);
        const oy = reqY - Math.abs(dy);
        if (ox > 0 && oy > 0) {
          moved = true;
          if (ox < oy) {
            const sgn = dx >= 0 ? 1 : -1;
            centers[i][0] -= sgn * ox * 0.52;
            centers[j][0] += sgn * ox * 0.52;
          } else {
            const sgn = dy >= 0 ? 1 : -1;
            centers[i][1] -= sgn * oy * 0.52;
            centers[j][1] += sgn * oy * 0.52;
          }
        }
      }
    }
    for (let i = 0; i < n; i++) {
      centers[i] = clampCenter(centers[i][0], centers[i][1], descs[i].bounds.sizeX, descs[i].bounds.sizeY, lcdLong, lcdShort, wallMarginMm);
    }
    if (!moved) break;
  }
  pushCenters("repulsion-resolved", centers);

  return candidates;
}

/**
 * Optimize multi-part plate placement across the L_long x L_short vat window.
 */
export function optimizePlateLayout(parts, vatConfig, calibration, options = {}) {
  const t0 = now();
  const list = Array.isArray(parts) ? parts : [];
  const minGapMm = Number(options.minGapMm ?? 6.0);
  const wallMarginMm = Number(options.wallMarginMm ?? 4.0);
  const ctx = resolvePlateDims(vatConfig, calibration);
  const descs = list.map((p, i) => buildPartDescriptor(p, i, Number(options.nSlices ?? 5), Number(options.pixelMm ?? 1.2)));

  const zeroOffsets = descs.map(() => [0, 0]);
  const before = evaluateDescriptorsAtOffsets(descs, zeroOffsets, ctx, { minGapMm, wallMarginMm, gridStepMm: 5.0 });

  if (descs.length < 2) {
    return {
      before,
      after: before,
      offsets: descs.map((d) => ({ id: d.id, name: d.name, dx: 0, dy: 0 })),
      worstPartPeelMarginBefore: before.worstPartPeelMargin,
      worstPartPeelMarginAfter: before.worstPartPeelMargin,
      minInterPartGapBeforeMm: before.minInterPartGapMm,
      minInterPartGapAfterMm: before.minInterPartGapMm,
      loadBalanceScoreBefore: before.loadBalanceScore,
      loadBalanceScoreAfter: before.loadBalanceScore,
      status: before.status,
      summary: "Load at least 2 parts to balance a multi-part plate.",
      candidatesEvaluated: 1,
      runtimeMs: Number((now() - t0).toFixed(1)),
    };
  }

  let candidates = generateCandidates(descs, ctx.lcdLong, ctx.lcdShort, minGapMm, wallMarginMm);
  // If parts are large and tight, also add candidates with relaxed 1 mm wall margin
  if (wallMarginMm > 1.0) {
    candidates = candidates.concat(generateCandidates(descs, ctx.lcdLong, ctx.lcdShort, minGapMm, 1.0));
  }

  // Include current layout as baseline candidate
  candidates.unshift({ label: "current", offsets: zeroOffsets });
  // Score each candidate: strictly prioritize non-overlapping & in-bounds, then worst-case peel margin, then load balance
  let best = null;
  let bestScore = -Infinity;
  let bestOffsets = zeroOffsets;
  let bestLabel = "current";

  for (let ci = 0; ci < candidates.length; ci++) {
    const cand = candidates[ci];
    // Quick geometry pre-check before membrane solve
    const hulls = descs.map((d, i) => translateHull(d.hull, cand.offsets[i][0], cand.offsets[i][1]));
    let gap = Infinity;
    for (let i = 0; i < descs.length; i++) {
      for (let j = i + 1; j < descs.length; j++) {
        const g = convexPolygonDistanceMm(hulls[i], hulls[j]);
        if (g < gap) gap = g;
      }
    }
    let wallMin = Infinity;
    for (let i = 0; i < descs.length; i++) {
      const b = descs[i].bounds;
      const dx = cand.offsets[i][0], dy = cand.offsets[i][1];
      const w = Math.min(b.minX + dx, ctx.lcdLong - (b.maxX + dx), b.minY + dy, ctx.lcdShort - (b.maxY + dy));
      if (w < wallMin) wallMin = w;
    }

    const ev = evaluateDescriptorsAtOffsets(descs, cand.offsets, ctx, { minGapMm, wallMarginMm, gridStepMm: 5.0 });
    const feasibleGap = gap >= minGapMm ? 1 : (gap > 0 ? 0.3 : -5.0);
    const feasibleWall = wallMin >= 0 ? 1 : -5.0;
    const score =
      feasibleGap * 1000 +
      feasibleWall * 1000 +
      ev.worstPartPeelMargin * 250 +
      ev.loadBalanceScore * 0.35 +
      Math.min(minGapMm + 4, Math.max(-10, gap)) * 1.0;

    if (score > bestScore) {
      bestScore = score;
      best = ev;
      bestOffsets = cand.offsets;
      bestLabel = cand.label;
    }
  }

  const after = best || before;
  const offsets = descs.map((d, i) => ({
    id: d.id,
    name: d.name,
    dx: Number(bestOffsets[i][0].toFixed(2)),
    dy: Number(bestOffsets[i][1].toFixed(2)),
  }));

  const summary =
    "Arranged " + descs.length + " parts (" + bestLabel + "): min gap " +
    (after.minInterPartGapMm !== null ? after.minInterPartGapMm.toFixed(1) + " mm" : "-") +
    ", worst peel margin " + after.worstPartPeelMargin.toFixed(2) + "x (was " + before.worstPartPeelMargin.toFixed(2) + "x)" +
    ", balance " + after.loadBalanceScore.toFixed(0) + "%.";

  return {
    before,
    after,
    offsets,
    bestLabel,
    worstPartPeelMarginBefore: before.worstPartPeelMargin,
    worstPartPeelMarginAfter: after.worstPartPeelMargin,
    minInterPartGapBeforeMm: before.minInterPartGapMm,
    minInterPartGapAfterMm: after.minInterPartGapMm,
    loadBalanceScoreBefore: before.loadBalanceScore,
    loadBalanceScoreAfter: after.loadBalanceScore,
    status: after.status,
    summary,
    candidatesEvaluated: candidates.length,
    runtimeMs: Number((now() - t0).toFixed(1)),
  };
}
