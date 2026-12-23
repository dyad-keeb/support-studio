// pillar_bays.js - Pure-JS organized tip grading, bay partitioning, and anti-tangle layout
// Zero-dependency ES module runnable in Browser Web Workers and Node.
// Coordinates: printer frame (+X right / long axis, +Y back / short axis, Z up, Z = 0 build plate).

const CLASS_AESTHETIC = 2;
const CLASS_DIMPLE_ALLOWED = 3;
const CLASS_CRITICAL_EDGE = 4;

export const DEFAULT_BAY_OPTIONS = Object.freeze({
  enableOrganizedBays: true,
  baySizeMm: 22.0,
  bayGapMm: 2.0,
  heavyTipDiameterMm: 0.58,
  mediumTipDiameterMm: 0.45,
  lightTipDiameterMm: 0.30,
  heavyZBandMm: 12.0,
  lightZFraction: 0.65,
  minPillarsPerBay: 2,
  pillarSpacingMm: 7.0,
});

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
  const baySize = Math.max(10.0, Number(opts.baySizeMm ?? DEFAULT_BAY_OPTIONS.baySizeMm));
  const bayGap = Math.max(1.0, Math.min(baySize * 0.35, Number(opts.bayGapMm ?? DEFAULT_BAY_OPTIONS.bayGapMm)));
  const halfGap = bayGap * 0.5;
  const originX = Math.floor((bounds.minX ?? 0) / 1.0) * 1.0;
  const originY = Math.floor((bounds.minY ?? 0) / 1.0) * 1.0;

  const bayMap = new Map();
  for (let i = 0; i < tips.length; i++) {
    const tp = tips[i];
    const gx = Math.max(0, Math.floor((tp.x - originX) / baySize));
    const gy = Math.max(0, Math.floor((tp.y - originY) / baySize));
    const key = gx + ":" + gy;
    let bay = bayMap.get(key);
    if (!bay) {
      const minX = originX + gx * baySize;
      const maxX = minX + baySize;
      const minY = originY + gy * baySize;
      const maxY = minY + baySize;
      bay = {
        key,
        gx,
        gy,
        id: -1,
        bounds: { minX, maxX, minY, maxY },
        innerBounds: {
          minX: minX + halfGap,
          maxX: maxX - halfGap,
          minY: minY + halfGap,
          maxY: maxY - halfGap,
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
    const gx = Math.max(0, Math.floor((tp.x - originX) / baySize));
    const gy = Math.max(0, Math.floor((tp.y - originY) / baySize));
    tp.bayId = keyToId.get(gx + ":" + gy);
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
      coords.push({ x, y, row: ry, col: cx });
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
