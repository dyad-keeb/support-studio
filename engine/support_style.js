// support_style.js - Deterministic geometry-driven support style classifier and presets.
// Zero-dependency ES module runnable in Browser Web Workers and Node.
//
// Supported styles:
//   "dynamic"        - Inspects the posed mesh and selects the best style automatically.
//   "bay_lattice"    - Rigid-part regular XY lattice, 15x15 mm bays, X-bracing, notched blades.
//   "even_branching" - Uniform Poisson-disk tips and clean Y-branching for curved/organic parts.
//   "slim_tree"      - Lean trunks, minimal bracing, and lower resin for slender or sweeping parts.

export const SUPPORT_STYLES = Object.freeze([
  "dynamic",
  "bay_lattice",
  "even_branching",
  "slim_tree",
]);

export const SUPPORT_STYLE_LABELS = Object.freeze({
  dynamic: "Dynamic (Auto)",
  bay_lattice: "Bay Lattice",
  even_branching: "Even Branching",
  slim_tree: "Slim Tree",
});

export const STYLE_PRESET_OVERRIDES = Object.freeze({
  bay_lattice: Object.freeze({}),
  even_branching: Object.freeze({
    tipSpacingMm: 4.2,
    aestheticSpacingMm: 6.5,
    matingSpacingMm: 5.5,
    latticePitchMm: 5.0,
    maxBranchSpanMm: 10.5,
    maxBranchLateralMm: 7.5,
    tipDiameterMm: 0.42,
    neckDiameterMm: 0.72,
    branchDiameterMm: 0.86,
    braceDiameterMm: 0.62,
    shortPillarDiameterMm: 1.05,
    midPillarDiameterMm: 1.25,
    tallPillarDiameterMm: 1.45,
    maxPillarDiameterMm: 1.80,
    fullXBracing: false,
    braceSpacingZMm: 16.0,
    braceMaxNeighbors: 1,
    braceSlendernessLimit: 14.0,
    suppressAutoBlades: true,
  }),
  slim_tree: Object.freeze({
    tipSpacingMm: 4.6,
    aestheticSpacingMm: 7.5,
    matingSpacingMm: 6.0,
    sliceIslandSpacingMm: 2.0,
    islandMinSpacingMm: 1.05,
    maxBranchSpanMm: 10.5,
    maxBranchLateralMm: 7.2,
    tipDiameterMm: 0.40,
    aestheticTipDiameterMm: 0.28,
    neckDiameterMm: 0.64,
    branchDiameterMm: 0.76,
    braceDiameterMm: 0.56,
    shortPillarDiameterMm: 0.90,
    midPillarDiameterMm: 1.10,
    tallPillarDiameterMm: 1.30,
    maxPillarDiameterMm: 1.60,
    enableCrossBracing: false,
    fullXBracing: false,
    suppressAutoBlades: true,
  }),
});

export function normalizeSupportStyle(value) {
  const s = String(value || "bay_lattice").trim().toLowerCase();
  if (s === "auto") return "dynamic";
  return SUPPORT_STYLES.includes(s) ? s : "bay_lattice";
}

export function getStyleLabel(style) {
  return SUPPORT_STYLE_LABELS[normalizeSupportStyle(style)] || "Bay Lattice";
}

export function getStylePresetOverrides(resolvedStyle) {
  return STYLE_PRESET_OVERRIDES[resolvedStyle] || STYLE_PRESET_OVERRIDES.bay_lattice;
}

function measureBladeRunLengthMm(run) {
  if (!run || !Array.isArray(run) || run.length < 2) return 0;
  let total = 0;
  for (let i = 1; i < run.length; i++) {
    const a = run[i - 1];
    const b = run[i];
    total += Math.hypot(b.x - a.x, b.y - a.y, b.z - a.z);
  }
  return total;
}

/**
 * Compute deterministic geometric descriptors from a spatial grid built by buildPartSpatialGrid.
 */
export function analyzePartGeometryForStyle(grid, opts = {}, bladeRuns = []) {
  const positions = grid.positions;
  const nTris = grid.triCount || Math.floor(positions.length / 9);
  const overhangAngleDeg = Number(opts.overhangAngleDeg ?? 45);
  const sinOv = Math.sin((overhangAngleDeg * Math.PI) / 180);

  let totalArea = 0;
  let downArea = 0;
  let downFlatArea = 0;
  let signedVol = 0;
  let sumNx = 0;
  let sumNy = 0;
  let sumNz = 0;
  const downNormalBins = new Map();

  for (let t = 0; t < nTris; t++) {
    const i = t * 9;
    const ax = positions[i], ay = positions[i + 1], az = positions[i + 2];
    const bx = positions[i + 3], by = positions[i + 4], bz = positions[i + 5];
    const cx = positions[i + 6], cy = positions[i + 7], cz = positions[i + 8];
    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const vx = cx - ax, vy = cy - ay, vz = cz - az;
    const nx0 = uy * vz - uz * vy;
    const ny0 = uz * vx - ux * vz;
    const nz0 = ux * vy - uy * vx;
    const a2 = Math.hypot(nx0, ny0, nz0);
    const area = a2 * 0.5;
    totalArea += area;
    signedVol += (ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx)) / 6;
    if (a2 > 1e-12) {
      const nx = nx0 / a2;
      const ny = ny0 / a2;
      const nz = nz0 / a2;
      if (nz <= -sinOv) {
        downArea += area;
        sumNx += nx * area;
        sumNy += ny * area;
        sumNz += nz * area;
        if (nz <= -0.985) downFlatArea += area;
        const bk = Math.round(nx * 12) + "," + Math.round(ny * 12) + "," + Math.round(nz * 12);
        downNormalBins.set(bk, (downNormalBins.get(bk) || 0) + area);
      }
    }
  }

  const b = grid.bounds || { minX: 0, maxX: 0, minY: 0, maxY: 0, minZ: 0, maxZ: 0 };
  const dx = Math.max(1e-3, b.maxX - b.minX);
  const dy = Math.max(1e-3, b.maxY - b.minY);
  const dz = Math.max(1e-3, b.maxZ - b.minZ);
  const minSpanXY = Math.max(1e-3, Math.min(dx, dy));
  const maxSpanXY = Math.max(dx, dy);
  const footprintAreaMm2 = dx * dy;
  const volumeMm3 = Math.abs(signedVol);
  const equivThicknessMm = (2 * volumeMm3) / Math.max(1e-3, totalArea);
  const slenderness = dz / minSpanXY;
  const aspectXY = maxSpanXY / minSpanXY;

  const sortedBins = Array.from(downNormalBins.values()).sort((a, bVal) => bVal - a);
  const top1Share = downArea > 0 ? (sortedBins[0] || 0) / downArea : 0;
  const top6Share = downArea > 0 ? sortedBins.slice(0, 6).reduce((s, v) => s + v, 0) / downArea : 0;
  const downFlatFraction = downArea > 0 ? downFlatArea / downArea : 0;
  const downAreaFraction = totalArea > 0 ? downArea / totalArea : 0;
  const downFootprintRatio = footprintAreaMm2 > 0 ? downArea / footprintAreaMm2 : 0;
  const normalResultant = downArea > 0 ? Math.hypot(sumNx, sumNy, sumNz) / downArea : 0;

  let bladeRunCount = 0;
  let geoBladeRunCount = 0;
  let bladeTotalLengthMm = 0;
  let geoBladeLengthMm = 0;
  if (Array.isArray(bladeRuns)) {
    for (let i = 0; i < bladeRuns.length; i++) {
      const r = bladeRuns[i];
      const len = measureBladeRunLengthMm(r);
      bladeRunCount++;
      bladeTotalLengthMm += len;
      if (r && r.geometricEdge) {
        geoBladeRunCount++;
        geoBladeLengthMm += len;
      }
    }
  }

  return {
    triangleCount: nTris,
    bboxMm: [Number(dx.toFixed(1)), Number(dy.toFixed(1)), Number(dz.toFixed(1))],
    volumeMm3: Number(volumeMm3.toFixed(1)),
    totalAreaMm2: Number(totalArea.toFixed(1)),
    downAreaMm2: Number(downArea.toFixed(1)),
    equivThicknessMm: Number(equivThicknessMm.toFixed(2)),
    slenderness: Number(slenderness.toFixed(2)),
    aspectXY: Number(aspectXY.toFixed(2)),
    top1NormalShare: Number(top1Share.toFixed(3)),
    top6NormalShare: Number(top6Share.toFixed(3)),
    downFlatFraction: Number(downFlatFraction.toFixed(3)),
    downAreaFraction: Number(downAreaFraction.toFixed(3)),
    downFootprintRatio: Number(downFootprintRatio.toFixed(3)),
    normalResultant: Number(normalResultant.toFixed(3)),
    bladeRunCount,
    geoBladeRunCount,
    bladeTotalLengthMm: Number(bladeTotalLengthMm.toFixed(1)),
    geoBladeLengthMm: Number(geoBladeLengthMm.toFixed(1)),
    bladeEdgeDensity: Number((bladeTotalLengthMm / Math.max(1, downArea)).toFixed(4)),
  };
}

/**
 * Resolve requested supportStyle against part geometry.
 * Returns { requestedStyle, resolvedStyle, styleReason, metrics }.
 */
export function resolveSupportStyle(requestedStyle, grid, opts = {}, bladeRuns = []) {
  const req = normalizeSupportStyle(requestedStyle);
  if (req !== "dynamic") {
    const reasons = {
      bay_lattice: "Selected manually: Bay Lattice",
      even_branching: "Selected manually: Even Branching",
      slim_tree: "Selected manually: Slim Tree",
    };
    return {
      requestedStyle: req,
      resolvedStyle: req,
      styleReason: reasons[req] || "Selected manually",
      metrics: null,
    };
  }

  const m = analyzePartGeometryForStyle(grid, opts, bladeRuns);

  // Flexible parts stay lean and blade-free unless explicitly overridden.
  if (opts.partType === "flexible") {
    return {
      requestedStyle: "dynamic",
      resolvedStyle: "slim_tree",
      styleReason: "Flexible part profile; using Slim Tree",
      metrics: m,
    };
  }

  // 1) Rigid straight-edged / planar overhang parts -> Bay Lattice
  // Require meaningful edge density relative to overhang area so a huge smooth
  // airfoil with a few trailing edges stays eligible for Slim Tree.
  const hasRigidBladeDominance =
    m.bladeTotalLengthMm >= 60 &&
    m.bladeRunCount >= 3 &&
    m.bladeEdgeDensity >= 0.08;
  const hasCornerWrappedBlade =
    Array.isArray(bladeRuns) &&
    bladeRuns.some((r) => r && r.cornerWrapped) &&
    m.bladeTotalLengthMm >= 12;
  if (
    hasRigidBladeDominance ||
    hasCornerWrappedBlade ||
    m.top6NormalShare >= 0.55 ||
    (m.downFlatFraction >= 0.45 && m.top6NormalShare >= 0.40)
  ) {
    const edgeNote = hasRigidBladeDominance
      ? m.bladeRunCount + " straight edges (" + Math.round(m.bladeTotalLengthMm) + " mm)"
      : "planar overhang concentration (" + Math.round(m.top6NormalShare * 100) + "%)";
    return {
      requestedStyle: "dynamic",
      resolvedStyle: "bay_lattice",
      styleReason: "Rigid " + edgeNote + "; using Bay Lattice",
      metrics: m,
    };
  }

  // 2) Sweeping airfoil / broad thin-vane overhang OR slender low-mass geometry -> Slim Tree
  const isSweepingVane =
    m.bladeEdgeDensity < 0.06 &&
    m.top6NormalShare < 0.45 &&
    m.downAreaFraction >= 0.22 &&
    m.downFootprintRatio >= 0.55 &&
    m.normalResultant >= 0.88;
  const isSlenderDelicate =
    m.bladeEdgeDensity < 0.06 &&
    m.bladeTotalLengthMm < 45 &&
    ((m.slenderness >= 3.2 && m.equivThicknessMm <= 4.5 && m.volumeMm3 <= 12000) ||
      (m.equivThicknessMm <= 2.6 && m.volumeMm3 <= 5000));
  if (isSweepingVane || isSlenderDelicate) {
    return {
      requestedStyle: "dynamic",
      resolvedStyle: "slim_tree",
      styleReason: isSweepingVane
        ? "Sweeping low-edge overhang profile; using Slim Tree"
        : "Slender low-mass profile; using Slim Tree",
      metrics: m,
    };
  }

  // 3) Curved / sculpted / organic overhangs -> Even Branching
  return {
    requestedStyle: "dynamic",
    resolvedStyle: "even_branching",
    styleReason: "Curved organic overhang profile; using Even Branching",
    metrics: m,
  };
}
