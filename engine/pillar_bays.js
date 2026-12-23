// pillar_bays.js - Pure-JS organized tip grading, bay partitioning, and anti-tangle layout
// Zero-dependency ES module runnable in Browser Web Workers and Node.
// Coordinates: printer frame (+X right / long axis, +Y back / short axis, Z up, Z = 0 build plate).

const CLASS_AESTHETIC = 2;
const CLASS_DIMPLE_ALLOWED = 3;
const CLASS_CRITICAL_EDGE = 4;

/**
 * Mechanics-driven vertical backbone pillar diameter (mm) from pillar height and tributary load.
 * Green resin tension + X-braced lateral stability:
 *   H < 25 mm      -> 1.20 mm
 *   25 <= H < 60   -> 1.40 mm
 *   H >= 60 mm     -> 1.60 mm
 * Smooth modest bump for multi-tip or heavy-anchor tributary peel demand, capped at maxDiamMm.
 */
export function computePillarDiameterMm(heightMm, opts = {}, loadInfo = {}) {
  const h = Math.max(0, Number(heightMm) || 0);
  const shortD = Number(opts.shortPillarDiameterMm ?? 1.20);
  const midD = Number(opts.midPillarDiameterMm ?? 1.40);
  const tallD = Number(opts.tallPillarDiameterMm ?? 1.60);
  const maxD = Math.max(tallD, Number(opts.maxPillarDiameterMm ?? 2.00));

  let d = h < 25.0 ? shortD : (h < 60.0 ? midD : tallD);
  const loadCount = Math.max(1, Number(loadInfo.loadCount ?? 1));
  const hasHeavy = Boolean(loadInfo.hasHeavy);
  const bump = (hasHeavy ? 0.08 : 0.0) + Math.max(0, loadCount - 1) * 0.05;
  d = Math.min(maxD, d + Math.min(0.32, bump));
  return Number(d.toFixed(2));
}

export const DEFAULT_BAY_OPTIONS = Object.freeze({
  enableOrganizedBays: true,
  latticePitchMm: 5.0,
  bayNodesPerSide: 3,
  allowHalfPitchFallback: true,
  baySizeMm: 15.0,
  bayGapMm: 5.0,
  heavyTipDiameterMm: 0.58,
  mediumTipDiameterMm: 0.45,
  lightTipDiameterMm: 0.30,
  heavyZBandMm: 12.0,
  lightZFraction: 0.65,
  minPillarsPerBay: 2,
  pillarSpacingMm: 5.0,
  autoGradePillarDiameters: true,
  shortPillarDiameterMm: 1.20,
  midPillarDiameterMm: 1.40,
  tallPillarDiameterMm: 1.60,
  maxPillarDiameterMm: 2.00,
  maxBranchSpanMm: 10.0,
});

/**
 * Build one deterministic global XY lattice aligned to the part XY bounding box.
 * Full-pitch nodes sit at (originX + gx * pitch, originY + gy * pitch).
 * Optional half-pitch fallback sub-nodes sit at half-step intervals (pitch * 0.5).
 */
export function createGlobalLattice(bounds = {}, opts = {}) {
  const pitch = Math.max(4.0, Number(opts.latticePitchMm ?? DEFAULT_BAY_OPTIONS.latticePitchMm));
  const halfPitch = pitch * 0.5;
  const bayNodes = Math.max(
    2,
    Math.min(
      5,
      Math.round(
        Number(
          opts.bayNodesPerSide ??
            (opts.baySizeMm !== undefined ? opts.baySizeMm / pitch : DEFAULT_BAY_OPTIONS.bayNodesPerSide)
        )
      )
    )
  );
  const originX = Math.floor((bounds.minX ?? 0) / 1.0) * 1.0;
  const originY = Math.floor((bounds.minY ?? 0) / 1.0) * 1.0;
  return {
    originX,
    originY,
    pitch,
    halfPitch,
    bayNodes,
    baySpanMm: bayNodes * pitch,
  };
}

/**
 * Snap (x, y) to the nearest global lattice node (or half-pitch sub-node if allowHalf=true).
 */
export function snapToGlobalLattice(x, y, lattice, allowHalf = false) {
  const step = allowHalf ? lattice.halfPitch : lattice.pitch;
  const ix = Math.round((x - lattice.originX) / step);
  const iy = Math.round((y - lattice.originY) / step);
  const sx = lattice.originX + ix * step;
  const sy = lattice.originY + iy * step;
  const isHalfPitch = allowHalf && (Math.abs(ix) % 2 === 1 || Math.abs(iy) % 2 === 1);
  return {
    x: Number(sx.toFixed(6)),
    y: Number(sy.toFixed(6)),
    gx: allowHalf ? ix * 0.5 : ix,
    gy: allowHalf ? iy * 0.5 : iy,
    isHalfPitch,
  };
}

/**
 * Test whether (x, y) lies on the global XY lattice (within tolMm).
 */
export function isPointOnLattice(x, y, lattice, { allowHalf = true, tolMm = 0.02 } = {}) {
  const fullDx = Math.abs((x - lattice.originX) - Math.round((x - lattice.originX) / lattice.pitch) * lattice.pitch);
  const fullDy = Math.abs((y - lattice.originY) - Math.round((y - lattice.originY) / lattice.pitch) * lattice.pitch);
  const fullErr = Math.hypot(fullDx, fullDy);
  if (fullErr <= tolMm) return { ok: true, isHalfPitch: false, errorMm: fullErr };
  if (allowHalf) {
    const halfDx = Math.abs((x - lattice.originX) - Math.round((x - lattice.originX) / lattice.halfPitch) * lattice.halfPitch);
    const halfDy = Math.abs((y - lattice.originY) - Math.round((y - lattice.originY) / lattice.halfPitch) * lattice.halfPitch);
    const halfErr = Math.hypot(halfDx, halfDy);
    if (halfErr <= tolMm) return { ok: true, isHalfPitch: true, errorMm: halfErr };
    return { ok: false, isHalfPitch: false, errorMm: halfErr };
  }
  return { ok: false, isHalfPitch: false, errorMm: fullErr };
}

/**
 * Audit how cleanly all vertical trunks snap to the global XY lattice.
 */
export function auditLatticeRegularity(trunks = [], lattice, tolMm = 0.02) {
  let fullPitchCount = 0;
  let halfPitchCount = 0;
  let offGridCount = 0;
  let maxDeviationMm = 0;

  for (let i = 0; i < trunks.length; i++) {
    const tr = trunks[i];
    const chk = isPointOnLattice(tr.rootX, tr.rootY, lattice, { allowHalf: true, tolMm });
    if (chk.errorMm > maxDeviationMm) maxDeviationMm = chk.errorMm;
    if (chk.ok) {
      if (chk.isHalfPitch) halfPitchCount++;
      else fullPitchCount++;
    } else {
      offGridCount++;
    }
  }
  const total = trunks.length;
  return {
    totalTrunks: total,
    fullPitchCount,
    halfPitchCount,
    offGridCount,
    fullPitchPct: total ? Number(((100 * fullPitchCount) / total).toFixed(1)) : 100,
    onLatticePct: total ? Number(((100 * (fullPitchCount + halfPitchCount)) / total).toFixed(1)) : 100,
    maxDeviationMm: Number(maxDeviationMm.toFixed(4)),
    latticePitchMm: lattice.pitch,
    halfPitchMm: lattice.halfPitch,
    bayNodesPerSide: lattice.bayNodes,
    originX: lattice.originX,
    originY: lattice.originY,
  };
}

/**
 * Assign graded tip classes ("heavy" | "medium" | "light") and row/col coordinates
 * while preserving aesthetic (<= 0.30 mm) and dimple radial-clearance constraints.
 */
export function gradeAndAlignTips(tips, bounds, opts = {}) {
  const minZ = bounds.minZ ?? 0;
  const maxZ = bounds.maxZ ?? minZ + 1;
  const spanZ = Math.max(1.0, maxZ - minZ);
  const heavyZ = minZ + Number(opts.heavyZBandMm ?? DEFAULT_BAY_OPTIONS.heavyZBandMm);
  const lightZ = minZ + spanZ * Number(opts.lightZFraction ?? DEFAULT_BAY_OPTIONS.lightZFraction);

  const heavyD = Number(opts.heavyTipDiameterMm ?? DEFAULT_BAY_OPTIONS.heavyTipDiameterMm);
  const mediumD = Number(opts.mediumTipDiameterMm ?? opts.tipDiameterMm ?? DEFAULT_BAY_OPTIONS.mediumTipDiameterMm);
  const lightD = Math.min(
    Number(opts.lightTipDiameterMm ?? DEFAULT_BAY_OPTIONS.lightTipDiameterMm),
    Number(opts.aestheticTipDiameterMm ?? 0.30)
  );
  const rowPitch = Math.max(2.0, Number(opts.tipSpacingMm ?? 5.5));
  const minX = bounds.minX ?? 0;
  const minY = bounds.minY ?? 0;

  const counts = { heavy: 0, medium: 0, light: 0 };

  for (let i = 0; i < tips.length; i++) {
    const tp = tips[i];
    let grade = "medium";
    if (tp.tag === CLASS_AESTHETIC) {
      grade = "light";
    } else if (
      tp.tag === CLASS_CRITICAL_EDGE ||
      tp.source === "slice_island" ||
      (tp.isIsland && tp.z <= heavyZ)
    ) {
      grade = "heavy";
    } else if (tp.z > lightZ && !tp.isIsland) {
      grade = "light";
    } else {
      grade = "medium";
    }

    tp.tipGrade = grade;
    counts[grade]++;

    // Preserve exact dimple diameter for subflush radial clearance and <= 0.30 for aesthetic faces
    if (tp.tag === CLASS_DIMPLE_ALLOWED) {
      tp.tipDiameterMm = Number(opts.dimpleTipDiameterMm ?? 0.42);
    } else if (tp.tag === CLASS_AESTHETIC) {
      tp.tipDiameterMm = Number(opts.aestheticTipDiameterMm ?? 0.30);
    } else if (grade === "heavy") {
      tp.tipDiameterMm = Math.max(heavyD, tp.tag === CLASS_CRITICAL_EDGE ? Number(opts.criticalTipDiameterMm ?? 0.48) : 0);
    } else if (grade === "light") {
      tp.tipDiameterMm = lightD;
    } else {
      tp.tipDiameterMm = mediumD;
    }

    tp.rowIndex = Math.max(0, Math.floor((tp.y - minY) / rowPitch));
    tp.colIndex = Math.max(0, Math.floor((tp.x - minX) / rowPitch));
  }

  return counts;
}

/**
 * Partition tips into clean, axis-aligned, non-overlapping spatial pillar bays.
 * Each active bay carries explicit outer bounds and inset innerBounds (break-away gap).
 */
export function partitionTipsIntoBays(tips, bounds, opts = {}) {
  const lattice = opts.lattice || createGlobalLattice(bounds, opts);
  const { originX, originY, pitch, halfPitch, bayNodes } = lattice;
  const bayGap = pitch; // Center-to-center break-away gap between outer columns of adjacent bays

  const bayForPoint = (x, y) => {
    const nx = Math.max(0, Math.round((x - originX) / pitch));
    const ny = Math.max(0, Math.round((y - originY) / pitch));
    return { bx: Math.floor(nx / bayNodes), by: Math.floor(ny / bayNodes) };
  };

  const bayMap = new Map();
  for (let i = 0; i < tips.length; i++) {
    const tp = tips[i];
    const { bx, by } = bayForPoint(tp.x, tp.y);
    const key = bx + ":" + by;
    let bay = bayMap.get(key);
    if (!bay) {
      const gx0 = bx * bayNodes;
      const gy0 = by * bayNodes;
      const innerMinX = originX + gx0 * pitch;
      const innerMaxX = originX + (gx0 + bayNodes - 1) * pitch;
      const innerMinY = originY + gy0 * pitch;
      const innerMaxY = originY + (gy0 + bayNodes - 1) * pitch;
      bay = {
        key,
        gx: bx,
        gy: by,
        nodeOriginGX: gx0,
        nodeOriginGY: gy0,
        bayNodes,
        pitchMm: pitch,
        lattice,
        id: -1,
        bounds: {
          minX: innerMinX - halfPitch,
          maxX: innerMaxX + halfPitch,
          minY: innerMinY - halfPitch,
          maxY: innerMaxY + halfPitch,
        },
        innerBounds: {
          minX: innerMinX,
          maxX: innerMaxX,
          minY: innerMinY,
          maxY: innerMaxY,
        },
        gapMm: bayGap,
        tipIds: [],
        trunkIds: [],
        branchIds: [],
        braceIds: [],
        pillarCoords: [],
        cx: 0,
        cy: 0,
        maxZ: 0,
        minZ: Infinity,
      };
      bayMap.set(key, bay);
    }
    bay.tipIds.push(tp.id);
    bay.cx += tp.x;
    bay.cy += tp.y;
    if (tp.z > bay.maxZ) bay.maxZ = tp.z;
    if (tp.z < bay.minZ) bay.minZ = tp.z;
  }

  // Deterministic ordering by (gy, gx)
  const bays = Array.from(bayMap.values()).sort((a, b) => (a.gy - b.gy) || (a.gx - b.gx));
  const keyToId = new Map();
  for (let i = 0; i < bays.length; i++) {
    const bay = bays[i];
    bay.id = i;
    bay.cx /= bay.tipIds.length;
    bay.cy /= bay.tipIds.length;
    if (!Number.isFinite(bay.minZ)) bay.minZ = 0;
    keyToId.set(bay.key, i);
    delete bay.key;
  }

  for (let i = 0; i < tips.length; i++) {
    const tp = tips[i];
    const { bx, by } = bayForPoint(tp.x, tp.y);
    tp.bayId = keyToId.get(bx + ":" + by);
  }

  return bays;
}

/**
 * Deterministic check that no two bay outer rectangles overlap in area.
 */
export function baysAreNonOverlapping(bays) {
  for (let i = 0; i < bays.length; i++) {
    const a = bays[i].bounds;
    for (let j = i + 1; j < bays.length; j++) {
      const b = bays[j].bounds;
      const overlapX = Math.min(a.maxX, b.maxX) - Math.max(a.minX, b.minX);
      const overlapY = Math.min(a.maxY, b.maxY) - Math.max(a.minY, b.minY);
      if (overlapX > 1e-4 && overlapY > 1e-4) return false;
    }
  }
  return true;
}

/**
 * Check if point (x, y) lies inside bay outer bounds (with tiny tolerance).
 */
export function pointInBay(x, y, bay, tol = 1e-3) {
  const b = bay.bounds;
  return x >= b.minX - tol && x <= b.maxX + tol && y >= b.minY - tol && y <= b.maxY + tol;
}

/**
 * Clamp (x, y) inside bay innerBounds (preserving the break-away gap between bays).
 */
export function clampToBayInner(x, y, bay) {
  const ib = bay.innerBounds;
  return [
    Math.max(ib.minX, Math.min(ib.maxX, x)),
    Math.max(ib.minY, Math.min(ib.maxY, y)),
  ];
}

/**
 * Generate deterministic, axis-aligned, strictly vertical candidate pillar coordinates
 * strictly inside bay.innerBounds (preserving the break-away gap between bays).
 * Zero index-based angle jitter or pseudo-random offsets.
 */
export function buildBayPillarGrid(bay, spacingMm = 6.0) {
  if (bay && bay.lattice) {
    const { originX, originY, pitch, bayNodes } = bay.lattice;
    const gx0 = bay.nodeOriginGX ?? (bay.gx * bayNodes);
    const gy0 = bay.nodeOriginGY ?? (bay.gy * bayNodes);
    const coords = [];
    for (let ry = 0; ry < bayNodes; ry++) {
      const gy = gy0 + ry;
      const y = Number((originY + gy * pitch).toFixed(6));
      for (let cx = 0; cx < bayNodes; cx++) {
        const gx = gx0 + cx;
        const x = Number((originX + gx * pitch).toFixed(6));
        coords.push({ x, y, row: ry, col: cx, gx, gy, isHalfPitch: false });
      }
    }
    return coords;
  }
  const ib = bay.innerBounds;
  const w = Math.max(0.5, ib.maxX - ib.minX);
  const h = Math.max(0.5, ib.maxY - ib.minY);
  const nx = Math.max(2, Math.min(5, Math.floor(w / Math.max(3.5, spacingMm)) + 1));
  const ny = Math.max(2, Math.min(5, Math.floor(h / Math.max(3.5, spacingMm)) + 1));
  const stepX = nx > 1 ? w / (nx - 1) : 0;
  const stepY = ny > 1 ? h / (ny - 1) : 0;
  const coords = [];
  for (let ry = 0; ry < ny; ry++) {
    const y = ib.minY + ry * stepY;
    for (let cx = 0; cx < nx; cx++) {
      const x = ib.minX + cx * stepX;
      coords.push({ x, y, row: ry, col: cx, isHalfPitch: false });
    }
  }
  return coords;
}

/**
 * Generate exact half-pitch (pitch * 0.5) sub-lattice nodes strictly inside bay.innerBounds,
 * excluding full-pitch nodes. Preserves the >= pitch center-to-center break-away gap between bays.
 */
export function buildBayHalfPitchSubGrid(bay) {
  if (!bay || !bay.lattice) return [];
  const { originX, originY, pitch, halfPitch, bayNodes } = bay.lattice;
  const gx0 = bay.nodeOriginGX ?? (bay.gx * bayNodes);
  const gy0 = bay.nodeOriginGY ?? (bay.gy * bayNodes);
  const maxStep = (bayNodes - 1) * 2;
  const coords = [];
  for (let hy = 0; hy <= maxStep; hy++) {
    const y = Number((originY + gy0 * pitch + hy * halfPitch).toFixed(6));
    for (let hx = 0; hx <= maxStep; hx++) {
      if (hx % 2 === 0 && hy % 2 === 0) continue;
      const x = Number((originX + gx0 * pitch + hx * halfPitch).toFixed(6));
      coords.push({
        x,
        y,
        row: hy * 0.5,
        col: hx * 0.5,
        gx: gx0 + hx * 0.5,
        gy: gy0 + hy * 0.5,
        isHalfPitch: true,
      });
    }
  }
  return coords;
}

/**
 * Check if a trunk is strictly vertical (within maxTiltDeg from Z axis).
 */
export function isTrunkVertical(tr, maxTiltDeg = 1.0) {
  const segs = tr && tr.segments;
  if (!segs || !segs.length) return false;
  for (let i = 0; i < segs.length; i++) {
    const sg = segs[i];
    const dxy = Math.hypot(sg.x1 - sg.x0, sg.y1 - sg.y0);
    const dz = sg.z1 - sg.z0;
    if (dz <= 0) return false;
    const tiltDeg = Math.atan2(dxy, dz) * (180 / Math.PI);
    if (tiltDeg > maxTiltDeg) return false;
  }
  return true;
}

/**
 * Check if a trunk root lies inside bay bounds (with small tolerance).
 */
export function trunkInBay(tr, bay, tol = 1e-3) {
  if (!tr || !bay) return false;
  return pointInBay(tr.rootX, tr.rootY, bay, tol);
}

/**
 * Strict 2D segment intersection test in XY plane (excludes touching endpoints).
 */
export function segmentsCross2D(a, b, eps = 1e-4) {
  const o = (x1, y1, x2, y2, x3, y3) => (x2 - x1) * (y3 - y1) - (y2 - y1) * (x3 - x1);
  const o1 = o(a.x0, a.y0, a.x1, a.y1, b.x0, b.y0);
  const o2 = o(a.x0, a.y0, a.x1, a.y1, b.x1, b.y1);
  const o3 = o(b.x0, b.y0, b.x1, b.y1, a.x0, a.y0);
  const o4 = o(b.x0, b.y0, b.x1, b.y1, a.x1, a.y1);
  return (
    ((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps)) &&
    ((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps))
  );
}

/**
 * Audit tip branches for bay isolation, XY crossings, length, angle, and N-1 redundancy.
 * Note: blade feed branches are tracked separately (linked to blades, not tips).
 */
export function auditBayRouting({ tips = [], trunks = [], branches = [], bays = [] }) {
  const tipMap = new Map();
  for (let i = 0; i < tips.length; i++) tipMap.set(tips[i].id, tips[i]);
  const trunkMap = new Map();
  for (let i = 0; i < trunks.length; i++) trunkMap.set(trunks[i].id, trunks[i]);

  const tipBranches = [];
  let crossBayBranchLinks = 0;
  let maxBranchLenMm = 0;
  let minBranchAngleDeg = 90;

  for (let i = 0; i < branches.length; i++) {
    const br = branches[i];
    if (br.kind === "blade_feed" || br.bladeId !== undefined) continue;
    tipBranches.push(br);
    const tp = tipMap.get(br.tipId);
    const tr = trunkMap.get(br.trunkId);
    if (!tp || !tr || br.bayId !== tp.bayId || br.bayId !== tr.bayId) {
      crossBayBranchLinks++;
    }
    const dxy = Math.hypot(br.x1 - br.x0, br.y1 - br.y0);
    const dz = br.z1 - br.z0;
    const len = Math.hypot(dxy, dz);
    if (len > maxBranchLenMm) maxBranchLenMm = len;
    const ang = dxy <= 1e-6 ? (dz > 0 ? 90 : -90) : Math.atan2(dz, dxy) * (180 / Math.PI);
    if (ang < minBranchAngleDeg) minBranchAngleDeg = ang;
  }

  let crossBayXYIntersections = 0;
  let intraBayXYIntersections = 0;
  for (let i = 0; i < tipBranches.length; i++) {
    const a = tipBranches[i];
    for (let j = i + 1; j < tipBranches.length; j++) {
      const b = tipBranches[j];
      if (a.tipId === b.tipId || a.trunkId === b.trunkId) continue;
      if (!segmentsCross2D(a, b)) continue;
      if (a.bayId !== b.bayId) crossBayXYIntersections++;
      else intraBayXYIntersections++;
    }
  }

  const redundantTips = tips.filter((t) => (t.trunkIds || []).length >= 2).length;
  const redundantTipPct = tips.length ? Number(((100 * redundantTips) / tips.length).toFixed(1)) : 100;
  const activeTipBays = bays.filter((b) => (b.trunkIds || []).length > 0);
  const redundantBays = activeTipBays.filter((b) => b.trunkIds.length >= 2).length;

  return {
    tipBranchCount: tipBranches.length,
    crossBayBranchLinks,
    crossBayXYIntersections,
    intraBayXYIntersections,
    maxBranchLenMm: Number(maxBranchLenMm.toFixed(1)),
    minBranchAngleDeg: Number(minBranchAngleDeg.toFixed(1)),
    redundantTipCount: redundantTips,
    totalTipCount: tips.length,
    redundantTipPct,
    activeBayCount: activeTipBays.length,
    redundantBayCount: redundantBays,
  };
}
