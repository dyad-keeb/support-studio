// support_generator.js - Phase 3a Parametric Special Support Library
// Zero-dependency typed-array ES module runnable in Browser Web Workers and Node.
// Coordinates: printer frame (+X right / long axis, +Y back / short axis, Z up, Z = 0 build plate).

export const CLASS_SUPPORT_OK = 0;
export const CLASS_NO_TOUCH = 1;
export const CLASS_AESTHETIC = 2;
export const CLASS_DIMPLE_ALLOWED = 3;
export const CLASS_CRITICAL_EDGE = 4;

export const DEFAULT_SUPPORT_OPTIONS = Object.freeze({
  plateBounds: Object.freeze({ minX: 0, maxX: 233, minY: 0, maxY: 142 }),
  overhangAngleDeg: 45,
  // Tip and strut diameters (mm)
  tipDiameterMm: 0.45,
  aestheticTipDiameterMm: 0.30,
  criticalTipDiameterMm: 0.48,
  dimpleTipDiameterMm: 0.42,
  neckDiameterMm: 0.95,
  branchDiameterMm: 1.35,
  trunkDiameterMm: 2.20,
  braceDiameterMm: 1.05,
  // Contact spacing per surface class (mm)
  tipSpacingMm: 5.5,
  aestheticSpacingMm: 8.5,
  criticalSpacingMm: 3.2,
  matingSpacingMm: 6.5,
  maxTips: 240,
  // Multi-trunk redundancy and clearance
  enableRedundantTrees: true,
  minTrunksPerCluster: 2,
  rootSeparationMm: 12.0,
  clusterRadiusMm: 18.0,
  minClearanceMm: 0.85,
  noTouchClearanceMm: 1.50,
  // Dashed blades / fins for lowest edges
  enableDashedBlades: true,
  bladeMaxHeightMm: 14.0,
  bladeEdgeBandMm: 3.5,
  bladeThicknessMm: 0.55,
  bladeSegmentMm: 2.4,
  bladeGapMm: 1.6,
  bladeMaxLineForceNPerMm: 1.0,
  // Subflush recessed dimples on Mating / Dimple faces
  enableDimples: true,
  dimpleRadiusMm: 0.42,
  dimpleDepthMm: 0.40,
  // Cross-bracing and sacrificial window ties
  enableCrossBracing: true,
  braceSpacingZMm: 11.0,
  braceMaxSpanMm: 26.0,
  enableWindowTies: true,
  windowTieDiameterMm: 0.90,
  windowMinGapMm: 8.0,
  windowMaxGapMm: 32.0,
  // Split / island rafts with chamfered pry tabs
  enableSplitRafts: true,
  raftThicknessMm: 1.4,
  raftMarginMm: 3.0,
  raftChamferMm: 1.1,
  raftClusterRadiusMm: 18.0,
  // Primitive tessellation
  cylinderSides: 10,
});

const DEG = Math.PI / 180;
const now = () => (typeof performance !== "undefined" ? performance.now() : Date.now());

// ------------------------------------------------------------------ Mesh Builder (Watertight Outward Solids)
class MeshBuilder {
  constructor(initialTris = 4096) {
    this.data = new Float32Array(initialTris * 9);
    this.triCount = 0;
  }

  _ensure(extraTris) {
    const need = (this.triCount + extraTris) * 9;
    if (need <= this.data.length) return;
    let cap = this.data.length;
    while (cap < need) cap *= 2;
    const next = new Float32Array(cap);
    next.set(this.data.subarray(0, this.triCount * 9));
    this.data = next;
  }

  addTri(ax, ay, az, bx, by, bz, cx, cy, cz) {
    this._ensure(1);
    const o = this.triCount * 9;
    const d = this.data;
    d[o] = ax; d[o + 1] = ay; d[o + 2] = az;
    d[o + 3] = bx; d[o + 4] = by; d[o + 5] = bz;
    d[o + 6] = cx; d[o + 7] = cy; d[o + 8] = cz;
    this.triCount++;
  }

  // Watertight tapered cylinder (frustum) from p0 to p1 with radii r0, r1.
  addFrustum(x0, y0, z0, x1, y1, z1, r0, r1, sides = 10) {
    const dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
    const len = Math.hypot(dx, dy, dz);
    if (len < 1e-4 || (r0 <= 1e-5 && r1 <= 1e-5)) return;
    const wx = dx / len, wy = dy / len, wz = dz / len;
    // Orthonormal basis (u, v, w) with u x v = w
    let ux, uy, uz;
    if (Math.abs(wz) < 0.9) {
      const inv = 1 / Math.hypot(-wy, wx);
      ux = -wy * inv; uy = wx * inv; uz = 0;
    } else {
      const inv = 1 / Math.hypot(wz, -wy);
      ux = 0; uy = wz * inv; uz = -wy * inv;
    }
    const vx = wy * uz - wz * uy;
    const vy = wz * ux - wx * uz;
    const vz = wx * uy - wy * ux;

    const rr0 = Math.max(1e-4, r0);
    const rr1 = Math.max(1e-4, r1);
    this._ensure(sides * 4);

    const aX = new Float64Array(sides), aY = new Float64Array(sides), aZ = new Float64Array(sides);
    const bX = new Float64Array(sides), bY = new Float64Array(sides), bZ = new Float64Array(sides);
    for (let i = 0; i < sides; i++) {
      const ang = (i * 2 * Math.PI) / sides;
      const c = Math.cos(ang), s = Math.sin(ang);
      const rx = c * ux + s * vx;
      const ry = c * uy + s * vy;
      const rz = c * uz + s * vz;
      aX[i] = x0 + rr0 * rx; aY[i] = y0 + rr0 * ry; aZ[i] = Math.max(0, z0 + rr0 * rz);
      bX[i] = x1 + rr1 * rx; bY[i] = y1 + rr1 * ry; bZ[i] = z1 + rr1 * rz;
    }

    for (let i = 0; i < sides; i++) {
      const j = (i + 1) % sides;
      // Side quad (outward radial)
      this.addTri(aX[i], aY[i], aZ[i], aX[j], aY[j], aZ[j], bX[j], bY[j], bZ[j]);
      this.addTri(aX[i], aY[i], aZ[i], bX[j], bY[j], bZ[j], bX[i], bY[i], bZ[i]);
      // Bottom cap (outward -w)
      this.addTri(x0, y0, z0, aX[j], aY[j], aZ[j], aX[i], aY[i], aZ[i]);
      // Top cap (outward +w)
      this.addTri(x1, y1, z1, bX[i], bY[i], bZ[i], bX[j], bY[j], bZ[j]);
    }
  }

  // Watertight icosahedron joint sphere (20 outward triangles, zero polar degeneracy).
  addJointSphere(cx, cy, cz, r) {
    if (r <= 1e-4) return;
    this._ensure(20);
    for (let f = 0; f < 20; f++) {
      const i0 = ICO_FACES[f * 3] * 3;
      const i1 = ICO_FACES[f * 3 + 1] * 3;
      const i2 = ICO_FACES[f * 3 + 2] * 3;
      this.addTri(
        cx + r * ICO_VERTS[i0], cy + r * ICO_VERTS[i0 + 1], cz + r * ICO_VERTS[i0 + 2],
        cx + r * ICO_VERTS[i1], cy + r * ICO_VERTS[i1 + 1], cz + r * ICO_VERTS[i1 + 2],
        cx + r * ICO_VERTS[i2], cy + r * ICO_VERTS[i2 + 1], cz + r * ICO_VERTS[i2 + 2]
      );
    }
  }

  // Watertight dashed blade segment prism (slightly wider base tapering to top crest).
  addBladePrism(x0, y0, zTop0, x1, y1, zTop1, zBot, halfWBot, halfWTop) {
    const dx = x1 - x0, dy = y1 - y0;
    const len = Math.hypot(dx, dy);
    if (len < 1e-3) return;
    const nx = -dy / len, ny = dx / len;
    const zt0 = Math.max(zBot + 0.2, zTop0);
    const zt1 = Math.max(zBot + 0.2, zTop1);

    // CCW bottom ring in XY
    const bx0 = x0 - nx * halfWBot, by0 = y0 - ny * halfWBot;
    const bx1 = x1 - nx * halfWBot, by1 = y1 - ny * halfWBot;
    const bx2 = x1 + nx * halfWBot, by2 = y1 + ny * halfWBot;
    const bx3 = x0 + nx * halfWBot, by3 = y0 + ny * halfWBot;
    // CCW top ring in XY
    const tx0 = x0 - nx * halfWTop, ty0 = y0 - ny * halfWTop;
    const tx1 = x1 - nx * halfWTop, ty1 = y1 - ny * halfWTop;
    const tx2 = x1 + nx * halfWTop, ty2 = y1 + ny * halfWTop;
    const tx3 = x0 + nx * halfWTop, ty3 = y0 + ny * halfWTop;

    this._ensure(12);
    // Bottom cap (-Z)
    this.addTri(bx0, by0, zBot, bx2, by2, zBot, bx1, by1, zBot);
    this.addTri(bx0, by0, zBot, bx3, by3, zBot, bx2, by2, zBot);
    // Top cap (+Z)
    this.addTri(tx0, ty0, zt0, tx1, ty1, zt1, tx2, ty2, zt1);
    this.addTri(tx0, ty0, zt0, tx2, ty2, zt1, tx3, ty3, zt0);
    // 4 sides
    const bX = [bx0, bx1, bx2, bx3], bY = [by0, by1, by2, by3];
    const tX = [tx0, tx1, tx2, tx3], tY = [ty0, ty1, ty2, ty3], tZ = [zt0, zt1, zt1, zt0];
    for (let i = 0; i < 4; i++) {
      const j = (i + 1) % 4;
      this.addTri(bX[i], bY[i], zBot, bX[j], bY[j], zBot, tX[j], tY[j], tZ[j]);
      this.addTri(bX[i], bY[i], zBot, tX[j], tY[j], tZ[j], tX[i], tY[i], tZ[i]);
    }
  }

  // Watertight split island raft with 45-degree undercut chamfered pry edge.
  addChamferedRaft(hullCCW, zBot, zTop, chamferMm) {
    const k = hullCCW.length;
    if (k < 3) return;
    let cx = 0, cy = 0;
    for (let i = 0; i < k; i++) { cx += hullCCW[i][0]; cy += hullCCW[i][1]; }
    cx /= k; cy /= k;

    let minR = Infinity;
    for (let i = 0; i < k; i++) {
      const r = Math.hypot(hullCCW[i][0] - cx, hullCCW[i][1] - cy);
      if (r < minR) minR = r;
    }
    const ch = Math.min(chamferMm, Math.max(0.2, (zTop - zBot) * 0.9), minR * 0.55);
    const zMid = zBot + ch;
    const hasUpperBand = zTop - zMid > 0.05;

    const p0 = new Array(k);
    for (let i = 0; i < k; i++) {
      const dx = hullCCW[i][0] - cx, dy = hullCCW[i][1] - cy;
      const r = Math.hypot(dx, dy) || 1;
      const scale = Math.max(0.35, (r - ch) / r);
      p0[i] = [cx + dx * scale, cy + dy * scale];
    }

    this._ensure(k * (hasUpperBand ? 6 : 4));
    for (let i = 0; i < k; i++) {
      const j = (i + 1) % k;
      // Bottom cap (-Z)
      this.addTri(cx, cy, zBot, p0[j][0], p0[j][1], zBot, p0[i][0], p0[i][1], zBot);
      // 45-deg chamfered lower band
      this.addTri(p0[i][0], p0[i][1], zBot, p0[j][0], p0[j][1], zBot, hullCCW[j][0], hullCCW[j][1], zMid);
      this.addTri(p0[i][0], p0[i][1], zBot, hullCCW[j][0], hullCCW[j][1], zMid, hullCCW[i][0], hullCCW[i][1], zMid);
      if (hasUpperBand) {
        // Upper vertical wall
        this.addTri(hullCCW[i][0], hullCCW[i][1], zMid, hullCCW[j][0], hullCCW[j][1], zMid, hullCCW[j][0], hullCCW[j][1], zTop);
        this.addTri(hullCCW[i][0], hullCCW[i][1], zMid, hullCCW[j][0], hullCCW[j][1], zTop, hullCCW[i][0], hullCCW[i][1], zTop);
      }
      // Top cap (+Z)
      this.addTri(cx, cy, zTop, hullCCW[i][0], hullCCW[i][1], zTop, hullCCW[j][0], hullCCW[j][1], zTop);
    }
  }

  toFloat32Array() {
    return this.data.slice(0, this.triCount * 9);
  }
}

// Precomputed unit icosahedron (12 vertices, 20 outward CCW faces)
const PHI = (1 + Math.sqrt(5)) / 2;
const ICO_LEN = Math.hypot(1, PHI);
const ICO_A = 1 / ICO_LEN, ICO_B = PHI / ICO_LEN;
const ICO_VERTS = new Float32Array([
  -ICO_A,  ICO_B, 0,   ICO_A,  ICO_B, 0,  -ICO_A, -ICO_B, 0,   ICO_A, -ICO_B, 0,
   0, -ICO_A,  ICO_B,  0,  ICO_A,  ICO_B,  0, -ICO_A, -ICO_B,  0,  ICO_A, -ICO_B,
   ICO_B, 0, -ICO_A,   ICO_B, 0,  ICO_A,  -ICO_B, 0, -ICO_A,  -ICO_B, 0,  ICO_A,
]);
const ICO_FACES = new Uint8Array([
  0,11,5,  0,5,1,  0,1,7,  0,7,10,  0,10,11,
  1,5,9,   5,11,4, 11,10,2, 10,7,6, 7,1,8,
  3,9,4,   3,4,2,  3,2,6,  3,6,8,   3,8,9,
  4,9,5,   2,4,11, 6,2,10, 8,6,7,   9,8,1,
]);

// ------------------------------------------------------------------ Spatial Hash Grid (CSR Typed Arrays)
export function buildPartSpatialGrid(positions, tags, cellSizeMm = 3.0) {
  const nTris = Math.floor(positions.length / 9);
  let minX = Infinity, maxX = -Infinity;
  let minY = Infinity, maxY = -Infinity;
  let minZ = Infinity, maxZ = -Infinity;

  for (let i = 0; i < positions.length; i += 3) {
    const x = positions[i], y = positions[i + 1], z = positions[i + 2];
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
    if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
  }

  const invCell = 1 / cellSizeMm;
  const nx = Math.max(1, Math.min(256, Math.ceil((maxX - minX) * invCell) + 1));
  const ny = Math.max(1, Math.min(256, Math.ceil((maxY - minY) * invCell) + 1));
  const nz = Math.max(1, Math.min(256, Math.ceil((maxZ - minZ) * invCell) + 1));
  const nCells = nx * ny * nz;
  const counts = new Int32Array(nCells);

  const triCell = new Int32Array(nTris);
  const centroids = new Float32Array(nTris * 3);
  const triRadius = new Float32Array(nTris);

  for (let t = 0; t < nTris; t++) {
    const b = t * 9;
    const ax = positions[b], ay = positions[b + 1], az = positions[b + 2];
    const bx = positions[b + 3], by = positions[b + 4], bz = positions[b + 5];
    const cx = positions[b + 6], cy = positions[b + 7], cz = positions[b + 8];
    const mx = (ax + bx + cx) / 3;
    const my = (ay + by + cy) / 3;
    const mz = (az + bz + cz) / 3;
    centroids[t * 3] = mx;
    centroids[t * 3 + 1] = my;
    centroids[t * 3 + 2] = mz;
    const r0 = Math.hypot(ax - mx, ay - my, az - mz);
    const r1 = Math.hypot(bx - mx, by - my, bz - mz);
    const r2 = Math.hypot(cx - mx, cy - my, cz - mz);
    triRadius[t] = r0 > r1 ? (r0 > r2 ? r0 : r2) : (r1 > r2 ? r1 : r2);

    let ix = Math.floor((mx - minX) * invCell); if (ix < 0) ix = 0; else if (ix >= nx) ix = nx - 1;
    let iy = Math.floor((my - minY) * invCell); if (iy < 0) iy = 0; else if (iy >= ny) iy = ny - 1;
    let iz = Math.floor((mz - minZ) * invCell); if (iz < 0) iz = 0; else if (iz >= nz) iz = nz - 1;
    const cell = (iz * ny + iy) * nx + ix;
    triCell[t] = cell;
    counts[cell]++;
  }

  const offsets = new Int32Array(nCells + 1);
  for (let c = 0; c < nCells; c++) offsets[c + 1] = offsets[c] + counts[c];
  const indices = new Int32Array(nTris);
  const cursor = offsets.slice(0, nCells);
  for (let t = 0; t < nTris; t++) {
    const cell = triCell[t];
    indices[cursor[cell]++] = t;
  }

  return {
    positions,
    tags: tags || null,
    nTris,
    bounds: { minX, maxX, minY, maxY, minZ, maxZ },
    cellSizeMm,
    invCell,
    nx, ny, nz,
    offsets,
    indices,
    centroids,
    triRadius,
  };
}

// Exact point-to-triangle squared distance in 3D (Ericson, Real-Time Collision Detection).
export function pointToTriDistSq(px, py, pz, positions, t) {
  const o = t * 9;
  const ax = positions[o], ay = positions[o + 1], az = positions[o + 2];
  const bx = positions[o + 3], by = positions[o + 4], bz = positions[o + 5];
  const cx = positions[o + 6], cy = positions[o + 7], cz = positions[o + 8];

  const abx = bx - ax, aby = by - ay, abz = bz - az;
  const acx = cx - ax, acy = cy - ay, acz = cz - az;
  const apx = px - ax, apy = py - ay, apz = pz - az;

  const d1 = abx * apx + aby * apy + abz * apz;
  const d2 = acx * apx + acy * apy + acz * apz;
  if (d1 <= 0 && d2 <= 0) return apx * apx + apy * apy + apz * apz;

  const bpx = px - bx, bpy = py - by, bpz = pz - bz;
  const d3 = abx * bpx + aby * bpy + abz * bpz;
  const d4 = acx * bpx + acy * bpy + acz * bpz;
  if (d3 >= 0 && d4 <= d3) return bpx * bpx + bpy * bpy + bpz * bpz;

  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    const v = d1 / (d1 - d3);
    const dx = apx - v * abx, dy = apy - v * aby, dz = apz - v * abz;
    return dx * dx + dy * dy + dz * dz;
  }

  const cpx = px - cx, cpy = py - cy, cpz = pz - cz;
  const d5 = abx * cpx + aby * cpy + abz * cpz;
  const d6 = acx * cpx + acy * cpy + acz * cpz;
  if (d6 >= 0 && d5 <= d6) return cpx * cpx + cpy * cpy + cpz * cpz;

  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    const w = d2 / (d2 - d6);
    const dx = apx - w * acx, dy = apy - w * acy, dz = apz - w * acz;
    return dx * dx + dy * dy + dz * dz;
  }

  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
    const w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    const dx = bpx - w * (cx - bx), dy = bpy - w * (cy - by), dz = bpz - w * (cz - bz);
    return dx * dx + dy * dy + dz * dz;
  }

  const denom = 1 / (va + vb + vc);
  const v = vb * denom;
  const w = vc * denom;
  const dx = apx - abx * v - acx * w;
  const dy = apy - aby * v - acy * w;
  const dz = apz - abz * v - acz * w;
  return dx * dx + dy * dy + dz * dz;
}

// Minimum distance from point (px, py, pz) to part triangles within searchRadiusMm.
export function pointMinDistToGrid(grid, px, py, pz, searchRadiusMm, onlyTag = -1) {
  const { minX, maxX, minY, maxY, minZ, maxZ } = grid.bounds;
  if (
    px < minX - searchRadiusMm || px > maxX + searchRadiusMm ||
    py < minY - searchRadiusMm || py > maxY + searchRadiusMm ||
    pz < minZ - searchRadiusMm || pz > maxZ + searchRadiusMm
  ) {
    return Infinity;
  }

  const inv = grid.invCell;
  const rPad = searchRadiusMm + grid.cellSizeMm * 0.6;
  let ix0 = Math.floor((px - rPad - minX) * inv); if (ix0 < 0) ix0 = 0;
  let ix1 = Math.floor((px + rPad - minX) * inv); if (ix1 >= grid.nx) ix1 = grid.nx - 1;
  let iy0 = Math.floor((py - rPad - minY) * inv); if (iy0 < 0) iy0 = 0;
  let iy1 = Math.floor((py + rPad - minY) * inv); if (iy1 >= grid.ny) iy1 = grid.ny - 1;
  let iz0 = Math.floor((pz - rPad - minZ) * inv); if (iz0 < 0) iz0 = 0;
  let iz1 = Math.floor((pz + rPad - minZ) * inv); if (iz1 >= grid.nz) iz1 = grid.nz - 1;

  let bestSq = searchRadiusMm * searchRadiusMm;
  const { offsets, indices, centroids, triRadius, positions, tags, nx, ny } = grid;

  for (let iz = iz0; iz <= iz1; iz++) {
    const zOff = iz * ny;
    for (let iy = iy0; iy <= iy1; iy++) {
      const yOff = (zOff + iy) * nx;
      for (let ix = ix0; ix <= ix1; ix++) {
        const cell = yOff + ix;
        const start = offsets[cell], end = offsets[cell + 1];
        for (let k = start; k < end; k++) {
          const t = indices[k];
          if (onlyTag >= 0 && (!tags || tags[t] !== onlyTag)) continue;
          const dx = px - centroids[t * 3];
          const dy = py - centroids[t * 3 + 1];
          const dz = pz - centroids[t * 3 + 2];
          const bound = Math.sqrt(bestSq) + triRadius[t];
          if (dx * dx + dy * dy + dz * dz > bound * bound) continue;
          const dSq = pointToTriDistSq(px, py, pz, positions, t);
          if (dSq < bestSq) bestSq = dSq;
        }
      }
    }
  }
  return bestSq < searchRadiusMm * searchRadiusMm ? Math.sqrt(bestSq) : Infinity;
}

// Check segment clearance against part grid (samples along segment, skipping endpoints within excludeStart/End).
export function segmentClearanceCheck(grid, x0, y0, z0, x1, y1, z1, minClearMm, noTouchClearMm, radiusMm = 0, excludeStartMm = 0, excludeEndMm = 0) {
  const dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
  const len = Math.hypot(dx, dy, dz);
  if (len < 1e-4) return { ok: true, minDist: Infinity, noTouchDist: Infinity };
  const tStart = Math.min(1, excludeStartMm / len);
  const tEnd = Math.max(0, 1 - excludeEndMm / len);
  if (tEnd <= tStart) return { ok: true, minDist: Infinity, noTouchDist: Infinity };

  const stepMm = 1.8;
  const steps = Math.max(2, Math.ceil(((tEnd - tStart) * len) / stepMm));
  const searchR = Math.max(minClearMm, noTouchClearMm) + radiusMm + 0.5;
  let worstDist = Infinity;
  let worstNoTouch = Infinity;

  for (let i = 0; i <= steps; i++) {
    const u = tStart + (tEnd - tStart) * (i / steps);
    const px = x0 + dx * u, py = y0 + dy * u, pz = z0 + dz * u;
    const d = pointMinDistToGrid(grid, px, py, pz, searchR, -1) - radiusMm;
    if (d < worstDist) worstDist = d;
    if (d < minClearMm) return { ok: false, minDist: d, noTouchDist: worstNoTouch, hitPt: [px, py, pz] };
    if (grid.tags && noTouchClearMm > minClearMm) {
      const dNT = pointMinDistToGrid(grid, px, py, pz, noTouchClearMm + radiusMm + 0.3, CLASS_NO_TOUCH) - radiusMm;
      if (dNT < worstNoTouch) worstNoTouch = dNT;
      if (dNT < noTouchClearMm) return { ok: false, minDist: worstDist, noTouchDist: dNT, hitPt: [px, py, pz] };
    }
  }
  return { ok: true, minDist: worstDist, noTouchDist: worstNoTouch };
}

// ------------------------------------------------------------------ 2D Convex Hull (Andrew's Monotone Chain)
function convexHull2D(points) {
  if (points.length <= 3) return points.slice();
  const pts = points.slice().sort((a, b) => (a[0] !== b[0] ? a[0] - b[0] : a[1] - b[1]));
  const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lower = [];
  for (let i = 0; i < pts.length; i++) {
    while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], pts[i]) <= 0) lower.pop();
    lower.push(pts[i]);
  }
  const upper = [];
  for (let i = pts.length - 1; i >= 0; i--) {
    while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], pts[i]) <= 0) upper.pop();
    upper.push(pts[i]);
  }
  lower.pop();
  upper.pop();
  return lower.concat(upper);
}

function clampToPlate(x, y, pb, pad = 1.0) {
  return [
    Math.max(pb.minX + pad, Math.min(pb.maxX - pad, x)),
    Math.max(pb.minY + pad, Math.min(pb.maxY - pad, y)),
  ];
}

// ------------------------------------------------------------------ Binary STL Encoder
export function encodeBinarySTL(positions, headerText = "Support Studio Phase 3 Supports") {
  const n = Math.floor(positions.length / 9);
  const buf = new ArrayBuffer(84 + n * 50);
  const bytes = new Uint8Array(buf);
  const dv = new DataView(buf);
  for (let i = 0; i < Math.min(80, headerText.length); i++) bytes[i] = headerText.charCodeAt(i) & 0x7f;
  dv.setUint32(80, n, true);
  let o = 84;
  for (let t = 0; t < n; t++, o += 50) {
    const b = t * 9;
    const ax = positions[b], ay = positions[b + 1], az = positions[b + 2];
    const ux = positions[b + 3] - ax, uy = positions[b + 4] - ay, uz = positions[b + 5] - az;
    const vx = positions[b + 6] - ax, vy = positions[b + 7] - ay, vz = positions[b + 8] - az;
    let nx = uy * vz - uz * vy;
    let ny = uz * vx - ux * vz;
    let nz = ux * vy - uy * vx;
    const len = Math.hypot(nx, ny, nz) || 1;
    nx /= len; ny /= len; nz /= len;
    dv.setFloat32(o, nx, true);
    dv.setFloat32(o + 4, ny, true);
    dv.setFloat32(o + 8, nz, true);
    for (let k = 0; k < 9; k++) dv.setFloat32(o + 12 + k * 4, positions[b + k], true);
    dv.setUint16(o + 48, 0, true);
  }
  return buf;
}

// ------------------------------------------------------------------ Subflush Recessed Dimples Helper
export function applyRecessedDimples(partMesh, dimples = []) {
  const src = partMesh instanceof Float32Array ? partMesh : (partMesh.positions || partMesh.verts);
  const previewPositions = new Float32Array(src);
  const cutterBuilder = new MeshBuilder(Math.max(64, dimples.length * 40));
  let recessedVertexCount = 0;

  if (!dimples.length) {
    return {
      dimpleCount: 0,
      recessedVertexCount: 0,
      cutterPositions: new Float32Array(0),
      previewPositions,
    };
  }

  for (let d = 0; d < dimples.length; d++) {
    const dm = dimples[d];
    const [ix, iy, iz] = dm.inwardNormal;
    const r = dm.radiusMm;
    const depth = dm.depthMm;
    cutterBuilder.addFrustum(
      dm.x - ix * 0.05, dm.y - iy * 0.05, dm.z - iz * 0.05,
      dm.x + ix * depth, dm.y + iy * depth, dm.z + iz * depth,
      r, r * 0.55, 10
    );
  }

  const nVerts = Math.floor(previewPositions.length / 3);
  const splitTris = [];
  for (let d = 0; d < dimples.length; d++) {
    const dm = dimples[d];
    const r2 = dm.radiusMm * dm.radiusMm;
    const [ix, iy, iz] = dm.inwardNormal;
    let hitAny = false;
    for (let v = 0; v < nVerts; v++) {
      const o = v * 3;
      const dx = previewPositions[o] - dm.x;
      const dy = previewPositions[o + 1] - dm.y;
      const dz = previewPositions[o + 2] - dm.z;
      const axial = dx * ix + dy * iy + dz * iz;
      if (Math.abs(axial) > 0.25) continue;
      const radialSq = dx * dx + dy * dy + dz * dz - axial * axial;
      if (radialSq < r2) {
        const frac = Math.sqrt(Math.max(0, radialSq)) / dm.radiusMm;
        const shift = dm.depthMm * Math.cos(frac * Math.PI * 0.5);
        previewPositions[o] += ix * shift;
        previewPositions[o + 1] += iy * shift;
        previewPositions[o + 2] += iz * shift;
        recessedVertexCount++;
        hitAny = true;
      }
    }
    if (!hitAny && dm.faceIndex !== undefined && dm.faceIndex >= 0 && dm.faceIndex * 9 + 8 < previewPositions.length) {
      splitTris.push(dm);
    }
  }

  let finalPreview = previewPositions;
  if (splitTris.length > 0) {
    // 1-to-3 split of coarse planar mating triangles at the recessed dimple apex
    const extra = new Float32Array(splitTris.length * 2 * 9);
    let eOff = 0;
    for (let s = 0; s < splitTris.length; s++) {
      const dm = splitTris[s];
      const o = dm.faceIndex * 9;
      const ax = finalPreview[o], ay = finalPreview[o + 1], az = finalPreview[o + 2];
      const bx = finalPreview[o + 3], by = finalPreview[o + 4], bz = finalPreview[o + 5];
      const cx = finalPreview[o + 6], cy = finalPreview[o + 7], cz = finalPreview[o + 8];
      const [ix, iy, iz] = dm.inwardNormal;
      const px = dm.x + ix * dm.depthMm;
      const py = dm.y + iy * dm.depthMm;
      const pz = dm.z + iz * dm.depthMm;
      // Replace original tri with (a, b, p)
      finalPreview[o + 6] = px; finalPreview[o + 7] = py; finalPreview[o + 8] = pz;
      // Append (b, c, p) and (c, a, p)
      extra[eOff++] = bx; extra[eOff++] = by; extra[eOff++] = bz;
      extra[eOff++] = cx; extra[eOff++] = cy; extra[eOff++] = cz;
      extra[eOff++] = px; extra[eOff++] = py; extra[eOff++] = pz;
      extra[eOff++] = cx; extra[eOff++] = cy; extra[eOff++] = cz;
      extra[eOff++] = ax; extra[eOff++] = ay; extra[eOff++] = az;
      extra[eOff++] = px; extra[eOff++] = py; extra[eOff++] = pz;
      recessedVertexCount++;
    }
    const merged = new Float32Array(finalPreview.length + extra.length);
    merged.set(finalPreview, 0);
    merged.set(extra, finalPreview.length);
    finalPreview = merged;
  }

  return {
    dimpleCount: dimples.length,
    recessedVertexCount,
    cutterPositions: cutterBuilder.toFloat32Array(),
    previewPositions: finalPreview,
  };
}

// ------------------------------------------------------------------ Candidate Contact Detection
function detectContactsAndLowestEdges(grid, opts) {
  const { positions, tags, nTris, bounds } = grid;
  const overhangSin = Math.sin(opts.overhangAngleDeg * DEG);
  const { minX, maxX, minY, maxY, minZ } = bounds;

  const xyStep = 1.5;
  const gnx = Math.max(1, Math.ceil((maxX - minX) / xyStep) + 1);
  const gny = Math.max(1, Math.ceil((maxY - minY) / xyStep) + 1);
  const xyMinZ = new Float32Array(gnx * gny);
  xyMinZ.fill(Infinity);
  const xyMinTri = new Int32Array(gnx * gny);
  xyMinTri.fill(-1);

  const vStep = 2.2;
  const vnx = Math.max(1, Math.ceil((maxX - minX) / vStep) + 1);
  const vny = Math.max(1, Math.ceil((maxY - minY) / vStep) + 1);
  const voxelBest = new Map();

  for (let t = 0; t < nTris; t++) {
    const b = t * 9;
    const ax = positions[b], ay = positions[b + 1], az = positions[b + 2];
    const bx = positions[b + 3], by = positions[b + 4], bz = positions[b + 5];
    const cx = positions[b + 6], cy = positions[b + 7], cz = positions[b + 8];
    const mx = (ax + bx + cx) / 3;
    const my = (ay + by + cy) / 3;
    const mz = (az + bz + cz) / 3;

    const gix = Math.min(gnx - 1, Math.max(0, Math.floor((mx - minX) / xyStep)));
    const giy = Math.min(gny - 1, Math.max(0, Math.floor((my - minY) / xyStep)));
    const gi = giy * gnx + gix;
    if (mz < xyMinZ[gi]) {
      xyMinZ[gi] = mz;
      xyMinTri[gi] = t;
    }

    const tag = tags ? tags[t] : CLASS_SUPPORT_OK;
    if (tag === CLASS_NO_TOUCH) continue; // STRICT: zero contacts on No-Touch

    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const vx = cx - ax, vy = cy - ay, vz = cz - az;
    let nx = uy * vz - uz * vy;
    let ny = uz * vx - ux * vz;
    let nz = ux * vy - uy * vx;
    const area2 = Math.hypot(nx, ny, nz);
    if (area2 < 1e-7) continue;
    nx /= area2; ny /= area2; nz /= area2;

    let eligible = false;
    if (tag === CLASS_CRITICAL_EDGE) {
      eligible = nz <= -0.15;
    } else if (tag === CLASS_DIMPLE_ALLOWED) {
      eligible = nz <= -0.50;
    } else if (tag === CLASS_AESTHETIC) {
      eligible = nz <= -Math.max(overhangSin, 0.72);
    } else {
      eligible = nz <= -overhangSin;
    }
    if (!eligible || mz < 1.2) continue;

    const vix = Math.floor((mx - minX) / vStep);
    const viy = Math.floor((my - minY) / vStep);
    const viz = Math.floor((mz - minZ) / vStep);
    const vKey = ((viz * vny + viy) * vnx + vix) * 8 + tag;
    const prev = voxelBest.get(vKey);
    const score = -nz * 10 - (mz - minZ) * 0.05 + (tag === CLASS_CRITICAL_EDGE ? 8 : 0) + (tag === CLASS_DIMPLE_ALLOWED ? 4 : 0);
    if (!prev || score > prev.score) {
      voxelBest.set(vKey, { t, mx, my, mz, nx, ny, nz, tag, score });
    }
  }

  // Detect lowest plate-facing edge cells for dashed blades
  const bladeEdges = [];
  if (opts.enableDashedBlades && minZ >= 1.5 && minZ <= opts.bladeMaxHeightMm) {
    const zBandMax = minZ + opts.bladeEdgeBandMm;
    const lowPts = [];
    for (let giy = 0; giy < gny; giy++) {
      for (let gix = 0; gix < gnx; gix++) {
        const gi = giy * gnx + gix;
        const z = xyMinZ[gi];
        if (z > zBandMax) continue;
        const t = xyMinTri[gi];
        if (t < 0) continue;
        if (tags && tags[t] === CLASS_NO_TOUCH) continue;
        const mx = grid.centroids[t * 3];
        const my = grid.centroids[t * 3 + 1];
        const mz = grid.centroids[t * 3 + 2];
        if (tags && pointMinDistToGrid(grid, mx, my, mz, opts.noTouchClearanceMm, CLASS_NO_TOUCH) < opts.noTouchClearanceMm) {
          continue;
        }
        lowPts.push({ x: mx, y: my, z: mz, t, used: false });
      }
    }

    const pitch = opts.bladeSegmentMm + opts.bladeGapMm;
    for (let i = 0; i < lowPts.length; i++) {
      if (lowPts[i].used) continue;
      lowPts[i].used = true;
      const chain = [lowPts[i]];
      let cur = lowPts[i];
      while (chain.length < 40) {
        let bestIdx = -1, bestD = 3.2;
        for (let j = 0; j < lowPts.length; j++) {
          if (lowPts[j].used) continue;
          const d = Math.hypot(lowPts[j].x - cur.x, lowPts[j].y - cur.y);
          if (d < bestD && d >= 0.8) { bestD = d; bestIdx = j; }
        }
        if (bestIdx < 0) break;
        lowPts[bestIdx].used = true;
        chain.push(lowPts[bestIdx]);
        cur = lowPts[bestIdx];
      }

      if (chain.length >= 2) {
        let acc = 0;
        let segStart = chain[0];
        let inSeg = true;
        for (let c = 1; c < chain.length; c++) {
          const pA = chain[c - 1], pB = chain[c];
          const d = Math.hypot(pB.x - pA.x, pB.y - pA.y);
          acc += d;
          if (inSeg && acc >= opts.bladeSegmentMm) {
            const segLen = Math.hypot(pB.x - segStart.x, pB.y - segStart.y);
            if (segLen >= 1.0 && segLen <= opts.bladeSegmentMm * 1.8) {
              const dutyCycle = opts.bladeSegmentMm / pitch;
              const estLineForce = Math.min(opts.bladeMaxLineForceNPerMm, 0.45 + 0.55 * dutyCycle * (opts.bladeThicknessMm / 0.6));
              bladeEdges.push({
                x0: segStart.x, y0: segStart.y, z0: segStart.z,
                x1: pB.x, y1: pB.y, z1: pB.z,
                lengthMm: segLen,
                thicknessMm: opts.bladeThicknessMm,
                lineForceNPerMm: Number(estLineForce.toFixed(3)),
              });
            }
            inSeg = false;
            acc = 0;
          } else if (!inSeg && acc >= opts.bladeGapMm) {
            segStart = pB;
            inSeg = true;
            acc = 0;
          }
        }
      }
    }
  }

  const rawCands = Array.from(voxelBest.values());
  for (let i = 0; i < rawCands.length; i++) {
    const c = rawCands[i];
    const gix = Math.min(gnx - 1, Math.max(0, Math.floor((c.mx - minX) / xyStep)));
    const giy = Math.min(gny - 1, Math.max(0, Math.floor((c.my - minY) / xyStep)));
    let isIsland = true;
    for (let dy = -1; dy <= 1 && isIsland; dy++) {
      const yy = giy + dy;
      if (yy < 0 || yy >= gny) continue;
      for (let dx = -1; dx <= 1; dx++) {
        const xx = gix + dx;
        if (xx < 0 || xx >= gnx) continue;
        if (xyMinZ[yy * gnx + xx] < c.mz - 0.8) { isIsland = false; break; }
      }
    }
    c.isIsland = isIsland;
    if (isIsland) c.score += 20;
    if (c.tag === CLASS_AESTHETIC && !isIsland && c.nz > -0.82) {
      c.skip = true;
    }
  }

  rawCands.sort((a, b) => b.score - a.score);

  const tips = [];
  for (let i = 0; i < rawCands.length && tips.length < opts.maxTips; i++) {
    const c = rawCands[i];
    if (c.skip) continue;

    if (tags && pointMinDistToGrid(grid, c.mx, c.my, c.mz, 0.75, CLASS_NO_TOUCH) < 0.75) {
      continue;
    }

    let onBlade = false;
    for (let b = 0; b < bladeEdges.length; b++) {
      const bl = bladeEdges[b];
      const bx = 0.5 * (bl.x0 + bl.x1), by = 0.5 * (bl.y0 + bl.y1), bz = 0.5 * (bl.z0 + bl.z1);
      if (Math.hypot(c.mx - bx, c.my - by, c.mz - bz) < 2.4) { onBlade = true; break; }
    }
    if (onBlade && c.tag !== CLASS_CRITICAL_EDGE && c.tag !== CLASS_DIMPLE_ALLOWED) continue;

    const spacing =
      c.tag === CLASS_CRITICAL_EDGE ? opts.criticalSpacingMm :
      c.tag === CLASS_AESTHETIC ? opts.aestheticSpacingMm :
      c.tag === CLASS_DIMPLE_ALLOWED ? opts.matingSpacingMm :
      opts.tipSpacingMm;

    let tooClose = false;
    for (let j = 0; j < tips.length; j++) {
      const tp = tips[j];
      const minSp = Math.min(spacing, tp.spacing);
      const d = Math.hypot(c.mx - tp.x, c.my - tp.y, (c.mz - tp.z) * 0.7);
      if (d < minSp) { tooClose = true; break; }
    }
    if (tooClose) continue;

    const tipDiameterMm =
      c.tag === CLASS_AESTHETIC ? opts.aestheticTipDiameterMm :
      c.tag === CLASS_CRITICAL_EDGE ? opts.criticalTipDiameterMm :
      c.tag === CLASS_DIMPLE_ALLOWED ? opts.dimpleTipDiameterMm :
      opts.tipDiameterMm;

    tips.push({
      id: tips.length,
      x: c.mx, y: c.my, z: c.mz,
      nx: c.nx, ny: c.ny, nz: c.nz,
      tag: c.tag,
      isIsland: c.isIsland,
      tipDiameterMm,
      spacing,
      faceIndex: c.t,
      trunkIds: [],
    });
  }

  return { tips, bladeEdges };
}

// ------------------------------------------------------------------ Window Cutout Tie Detection
function detectWindowTies(grid, opts) {
  if (!opts.enableWindowTies) return [];
  const { positions, tags, nTris, bounds } = grid;
  const { minZ, maxZ } = bounds;
  if (maxZ - minZ < 15) return [];

  const ties = [];
  const zBands = [
    minZ + 0.30 * (maxZ - minZ),
    minZ + 0.50 * (maxZ - minZ),
    minZ + 0.70 * (maxZ - minZ),
  ];

  for (let zi = 0; zi < zBands.length && ties.length < 6; zi++) {
    const zTarget = zBands[zi];
    const walls = [];
    for (let t = 0; t < nTris; t++) {
      if (tags && tags[t] === CLASS_NO_TOUCH) continue;
      const mz = grid.centroids[t * 3 + 2];
      if (Math.abs(mz - zTarget) > 1.2) continue;
      const b = t * 9;
      const ux = positions[b + 3] - positions[b], uy = positions[b + 4] - positions[b + 1], uz = positions[b + 5] - positions[b + 2];
      const vx = positions[b + 6] - positions[b], vy = positions[b + 7] - positions[b + 1], vz = positions[b + 8] - positions[b + 2];
      let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
      const len = Math.hypot(nx, ny, nz);
      if (len < 1e-6) continue;
      nx /= len; ny /= len; nz /= len;
      if (Math.abs(nz) > 0.35) continue;
      const mx = grid.centroids[t * 3], my = grid.centroids[t * 3 + 1];
      let dup = false;
      for (let w = 0; w < walls.length; w++) {
        if (Math.hypot(walls[w].x - mx, walls[w].y - my) < 5.0) { dup = true; break; }
      }
      if (!dup) walls.push({ x: mx, y: my, z: mz, nx, ny, nz });
      if (walls.length >= 60) break;
    }

    for (let i = 0; i < walls.length && ties.length < 6; i++) {
      const a = walls[i];
      for (let j = i + 1; j < walls.length; j++) {
        const b = walls[j];
        const dx = b.x - a.x, dy = b.y - a.y;
        const dist = Math.hypot(dx, dy);
        if (dist < opts.windowMinGapMm || dist > opts.windowMaxGapMm) continue;
        const ux = dx / dist, uy = dy / dist;
        if (a.nx * ux + a.ny * uy < 0.75) continue;
        if (b.nx * (-ux) + b.ny * (-uy) < 0.75) continue;
        const chk = segmentClearanceCheck(
          grid, a.x, a.y, a.z, b.x, b.y, b.z,
          opts.minClearanceMm, opts.noTouchClearanceMm,
          opts.windowTieDiameterMm * 0.5, 1.8, 1.8
        );
        if (!chk.ok) continue;
        const midX = 0.5 * (a.x + b.x), midY = 0.5 * (a.y + b.y), midZ = 0.5 * (a.z + b.z);
        let near = false;
        for (let k = 0; k < ties.length; k++) {
          if (Math.hypot(ties[k].midX - midX, ties[k].midY - midY, ties[k].midZ - midZ) < 12.0) {
            near = true; break;
          }
        }
        if (near) continue;
        ties.push({
          id: ties.length,
          x0: a.x, y0: a.y, z0: a.z,
          x1: b.x, y1: b.y, z1: b.z,
          midX, midY, midZ,
          lengthMm: dist,
          diameterMm: opts.windowTieDiameterMm,
        });
        break;
      }
    }
  }
  return ties;
}

// ------------------------------------------------------------------ Main Support Generator
export function generateSupports(partMesh, userOptions = {}) {
  const t0 = now();
  const positions = partMesh instanceof Float32Array ? partMesh : (partMesh.positions || partMesh.verts);
  if (!positions || !positions.length) {
    throw new Error("generateSupports requires a non-empty triangle positions Float32Array");
  }
  const tags = userOptions.tags || (partMesh instanceof Float32Array ? null : (partMesh.tags || null));

  const opts = {
    ...DEFAULT_SUPPORT_OPTIONS,
    ...userOptions,
    plateBounds: { ...DEFAULT_SUPPORT_OPTIONS.plateBounds, ...(userOptions.plateBounds || {}) },
  };
  const pb = opts.plateBounds;

  const grid = buildPartSpatialGrid(positions, tags, 3.0);

  // 1. Detect candidate contacts and lowest-edge dashed blades
  const { tips, bladeEdges } = detectContactsAndLowestEdges(grid, opts);

  // 2. Build subflush recessed dimple specs on Mating / Dimple faces
  const dimples = [];
  for (let i = 0; i < tips.length; i++) {
    const tp = tips[i];
    if (opts.enableDimples && tp.tag === CLASS_DIMPLE_ALLOWED) {
      const ix = -tp.nx, iy = -tp.ny, iz = -tp.nz;
      const tipEnd = [
        tp.x + ix * opts.dimpleDepthMm,
        tp.y + iy * opts.dimpleDepthMm,
        tp.z + iz * opts.dimpleDepthMm,
      ];
      tp.dimpleId = dimples.length;
      tp.contactX = tipEnd[0];
      tp.contactY = tipEnd[1];
      tp.contactZ = tipEnd[2];
      dimples.push({
        id: dimples.length,
        tipId: tp.id,
        faceIndex: tp.faceIndex,
        x: tp.x, y: tp.y, z: tp.z,
        nx: tp.nx, ny: tp.ny, nz: tp.nz,
        inwardNormal: [ix, iy, iz],
        radiusMm: opts.dimpleRadiusMm,
        depthMm: opts.dimpleDepthMm,
        tipEnd,
      });
    } else {
      tp.contactX = tp.x;
      tp.contactY = tp.y;
      tp.contactZ = tp.z;
    }

    const neckDrop = Math.min(2.2, Math.max(1.0, tp.z * 0.35));
    const nLen = Math.hypot(tp.nx * 0.25, tp.ny * 0.25, -1.0);
    tp.neckX = tp.x + (tp.nx * 0.25 / nLen) * neckDrop;
    tp.neckY = tp.y + (tp.ny * 0.25 / nLen) * neckDrop;
    tp.neckZ = Math.max(1.8, tp.z - (1.0 / nLen) * neckDrop);
  }

  // 3. Cluster tips into spatial regions for redundant multi-trunk trees
  const clusters = [];
  for (let i = 0; i < tips.length; i++) {
    const tp = tips[i];
    let bestC = null, bestD = opts.clusterRadiusMm;
    for (let c = 0; c < clusters.length; c++) {
      const cl = clusters[c];
      const d = Math.hypot(tp.x - cl.cx, tp.y - cl.cy, (tp.z - cl.cz) * 0.6);
      if (d < bestD && cl.tips.length < 10) { bestD = d; bestC = cl; }
    }
    if (bestC) {
      bestC.tips.push(tp);
      const n = bestC.tips.length;
      bestC.cx += (tp.x - bestC.cx) / n;
      bestC.cy += (tp.y - bestC.cy) / n;
      bestC.cz += (tp.z - bestC.cz) / n;
      if (tp.neckZ < bestC.minNeckZ) bestC.minNeckZ = tp.neckZ;
      if (tp.neckZ > bestC.maxNeckZ) bestC.maxNeckZ = tp.neckZ;
    } else {
      clusters.push({
        id: clusters.length,
        cx: tp.x, cy: tp.y, cz: tp.z,
        minNeckZ: tp.neckZ, maxNeckZ: tp.neckZ,
        tips: [tp],
        trunkIds: [],
      });
    }
  }

  // 4. Route redundant multi-trunk trees with spatially separated roots & clearance verification
  const roots = [];
  const trunks = [];
  const branches = [];
  const partCenterX = 0.5 * (grid.bounds.minX + grid.bounds.maxX);
  const partCenterY = 0.5 * (grid.bounds.minY + grid.bounds.maxY);

  const wantTrunks = opts.enableRedundantTrees ? Math.max(2, opts.minTrunksPerCluster) : 1;
  const trunkR = opts.trunkDiameterMm * 0.5;
  const branchR = opts.branchDiameterMm * 0.5;

  function tryCandidateTrunk(hubX, hubY, hubZ, rx, ry) {
    const [cx, cy] = clampToPlate(rx, ry, pb, opts.raftMarginMm + 1.0);
    const chk = segmentClearanceCheck(
      grid, cx, cy, 0.2, hubX, hubY, hubZ,
      opts.minClearanceMm, opts.noTouchClearanceMm, trunkR, 0, 0
    );
    if (chk.ok) {
      return { rx: cx, ry: cy, elbow: null, hubX, hubY, hubZ, minClear: chk.minDist };
    }
    const outX = cx - partCenterX, outY = cy - partCenterY;
    const outL = Math.hypot(outX, outY) || 1;
    const ex = cx + (outX / outL) * 8.0;
    const ey = cy + (outY / outL) * 8.0;
    const [ecx, ecy] = clampToPlate(ex, ey, pb, opts.raftMarginMm + 1.0);
    const ez = hubZ * 0.55;
    const chk1 = segmentClearanceCheck(grid, cx, cy, 0.2, ecx, ecy, ez, opts.minClearanceMm, opts.noTouchClearanceMm, trunkR, 0, 0);
    if (chk1.ok) {
      const chk2 = segmentClearanceCheck(grid, ecx, ecy, ez, hubX, hubY, hubZ, opts.minClearanceMm, opts.noTouchClearanceMm, trunkR, 0, 0);
      if (chk2.ok) {
        return { rx: cx, ry: cy, elbow: [ecx, ecy, ez], hubX, hubY, hubZ, minClear: Math.min(chk1.minDist, chk2.minDist) };
      }
    }
    return null;
  }

  for (let c = 0; c < clusters.length; c++) {
    const cl = clusters[c];
    const baseHubZ = Math.max(2.6, cl.minNeckZ - 2.4);

    const candidates = [];
    const rings = [
      { r: 0, n: 1 },
      { r: 7.5, n: 8 },
      { r: 13.5, n: 12 },
      { r: 21.0, n: 12 },
      { r: 30.0, n: 12 },
    ];
    for (let ri = 0; ri < rings.length; ri++) {
      const { r, n } = rings[ri];
      for (let ai = 0; ai < n; ai++) {
        const ang = (ai * 2 * Math.PI) / n + (c * 0.41);
        const rx = cl.cx + r * Math.cos(ang);
        const ry = cl.cy + r * Math.sin(ang);
        const hx = cl.cx + Math.min(r * 0.35, 6.0) * Math.cos(ang);
        const hy = cl.cy + Math.min(r * 0.35, 6.0) * Math.sin(ang);
        const res = tryCandidateTrunk(hx, hy, baseHubZ, rx, ry);
        if (res) candidates.push(res);
      }
      if (candidates.length >= 10 && r >= 13.5) break;
    }

    if (candidates.length < wantTrunks) {
      const outX = cl.cx - partCenterX, outY = cl.cy - partCenterY;
      const outL = Math.hypot(outX, outY) || 1;
      for (let step = 6; step <= 28; step += 6) {
        for (const side of [-1, 1]) {
          const px = -outY / outL, py = outX / outL;
          const rx = cl.cx + (outX / outL) * step + px * side * 8.0;
          const ry = cl.cy + (outY / outL) * step + py * side * 8.0;
          const res = tryCandidateTrunk(rx, ry, baseHubZ, rx, ry);
          if (res) candidates.push(res);
        }
      }
    }

    const chosen = [];
    for (let i = 0; i < candidates.length && chosen.length < wantTrunks; i++) {
      const cand = candidates[i];
      let farEnough = true;
      for (let j = 0; j < chosen.length; j++) {
        if (Math.hypot(cand.rx - chosen[j].rx, cand.ry - chosen[j].ry) < opts.rootSeparationMm) {
          farEnough = false; break;
        }
      }
      if (farEnough) chosen.push(cand);
    }
    if (chosen.length < wantTrunks) {
      for (let i = 0; i < candidates.length && chosen.length < wantTrunks; i++) {
        const cand = candidates[i];
        let farEnough = true;
        for (let j = 0; j < chosen.length; j++) {
          if (Math.hypot(cand.rx - chosen[j].rx, cand.ry - chosen[j].ry) < opts.rootSeparationMm * 0.5) {
            farEnough = false; break;
          }
        }
        if (farEnough) chosen.push(cand);
      }
    }

    for (let i = 0; i < chosen.length; i++) {
      const ch = chosen[i];
      const rootId = roots.length;
      roots.push({ id: rootId, x: ch.rx, y: ch.ry, z: 0, clusterId: cl.id });
      const trunkId = trunks.length;
      const rootZ0 = opts.enableSplitRafts ? Math.max(0.65, opts.raftThicknessMm * 0.55) : 0.0;
      const segments = ch.elbow
        ? [
            { x0: ch.rx, y0: ch.ry, z0: rootZ0, x1: ch.elbow[0], y1: ch.elbow[1], z1: ch.elbow[2] },
            { x0: ch.elbow[0], y0: ch.elbow[1], z0: ch.elbow[2], x1: ch.hubX, y1: ch.hubY, z1: ch.hubZ },
          ]
        : [
            { x0: ch.rx, y0: ch.ry, z0: rootZ0, x1: ch.hubX, y1: ch.hubY, z1: ch.hubZ },
          ];
      trunks.push({
        id: trunkId,
        rootId,
        clusterId: cl.id,
        rootX: ch.rx, rootY: ch.ry,
        hubX: ch.hubX, hubY: ch.hubY, hubZ: ch.hubZ,
        diameterMm: opts.trunkDiameterMm,
        segments,
      });
      cl.trunkIds.push(trunkId);
    }

    // Connect every tip in this cluster to up to wantTrunks distinct trunks (redundant load paths)
    for (let ti = 0; ti < cl.tips.length; ti++) {
      const tp = cl.tips[ti];
      const pool = cl.trunkIds.slice();
      if (pool.length < wantTrunks) {
        const ext = trunks
          .filter(tr => !pool.includes(tr.id))
          .map(tr => ({ id: tr.id, d: Math.hypot(tr.hubX - tp.neckX, tr.hubY - tp.neckY, tr.hubZ - tp.neckZ) }))
          .sort((a, b) => a.d - b.d);
        for (let e = 0; e < ext.length && pool.length < wantTrunks + 2; e++) {
          if (ext[e].d < 35) pool.push(ext[e].id);
        }
      }

      for (let pi = 0; pi < pool.length && tp.trunkIds.length < wantTrunks; pi++) {
        const tr = trunks[pool[pi]];
        const chk = segmentClearanceCheck(
          grid, tr.hubX, tr.hubY, tr.hubZ, tp.neckX, tp.neckY, tp.neckZ,
          opts.minClearanceMm * 0.85, opts.noTouchClearanceMm, branchR, 0, 1.4
        );
        if (chk.ok) {
          branches.push({
            id: branches.length,
            trunkId: tr.id,
            tipId: tp.id,
            x0: tr.hubX, y0: tr.hubY, z0: tr.hubZ,
            x1: tp.neckX, y1: tp.neckY, z1: tp.neckZ,
            r0: branchR,
            r1: opts.neckDiameterMm * 0.5,
          });
          tp.trunkIds.push(tr.id);
        } else {
          const mx = 0.5 * (tr.hubX + tp.neckX);
          const my = 0.5 * (tr.hubY + tp.neckY);
          const mz = Math.max(1.8, Math.min(tr.hubZ, tp.neckZ) - 2.0);
          const c1 = segmentClearanceCheck(grid, tr.hubX, tr.hubY, tr.hubZ, mx, my, mz, opts.minClearanceMm * 0.85, opts.noTouchClearanceMm, branchR, 0, 0);
          const c2 = c1.ok ? segmentClearanceCheck(grid, mx, my, mz, tp.neckX, tp.neckY, tp.neckZ, opts.minClearanceMm * 0.85, opts.noTouchClearanceMm, branchR, 0, 1.6) : { ok: false };
          if (c1.ok && c2.ok) {
            branches.push({
              id: branches.length, trunkId: tr.id, tipId: tp.id,
              x0: tr.hubX, y0: tr.hubY, z0: tr.hubZ,
              x1: mx, y1: my, z1: mz,
              r0: branchR, r1: branchR * 0.9,
            });
            branches.push({
              id: branches.length, trunkId: tr.id, tipId: tp.id,
              x0: mx, y0: my, z0: mz,
              x1: tp.neckX, y1: tp.neckY, z1: tp.neckZ,
              r0: branchR * 0.9, r1: opts.neckDiameterMm * 0.5,
            });
            tp.trunkIds.push(tr.id);
          }
        }
      }
    }
  }

  // 5. Inter-trunk truss cross-bracing
  const braces = [];
  const braceR = opts.braceDiameterMm * 0.5;
  if (opts.enableCrossBracing && trunks.length >= 2) {
    const trunkPosAtZ = (tr, z) => {
      for (let s = 0; s < tr.segments.length; s++) {
        const sg = tr.segments[s];
        if (z >= sg.z0 - 1e-4 && z <= sg.z1 + 1e-4) {
          const u = sg.z1 > sg.z0 + 1e-4 ? (z - sg.z0) / (sg.z1 - sg.z0) : 0;
          return [sg.x0 + (sg.x1 - sg.x0) * u, sg.y0 + (sg.y1 - sg.y0) * u, z];
        }
      }
      return [tr.hubX, tr.hubY, Math.min(z, tr.hubZ)];
    };

    for (let i = 0; i < trunks.length; i++) {
      const a = trunks[i];
      const nbrs = [];
      for (let j = i + 1; j < trunks.length; j++) {
        const b = trunks[j];
        const d = Math.hypot(a.rootX - b.rootX, a.rootY - b.rootY);
        if (d >= 4.0 && d <= opts.braceMaxSpanMm) nbrs.push({ b, d });
      }
      nbrs.sort((p, q) => p.d - q.d);

      for (let ni = 0; ni < Math.min(3, nbrs.length); ni++) {
        const b = nbrs[ni].b;
        const maxSharedZ = Math.min(a.hubZ, b.hubZ) - 1.5;
        if (maxSharedZ < 5.0) continue;

        for (let z = 4.5; z <= maxSharedZ; z += opts.braceSpacingZMm) {
          const zNext = Math.min(maxSharedZ, z + opts.braceSpacingZMm);
          const pA0 = trunkPosAtZ(a, z);
          const pB0 = trunkPosAtZ(b, z);
          const chkH = segmentClearanceCheck(
            grid, pA0[0], pA0[1], pA0[2], pB0[0], pB0[1], pB0[2],
            opts.minClearanceMm, opts.noTouchClearanceMm, braceR, 0, 0
          );
          if (chkH.ok) {
            braces.push({
              id: braces.length, trunkA: a.id, trunkB: b.id, kind: "horizontal",
              x0: pA0[0], y0: pA0[1], z0: pA0[2],
              x1: pB0[0], y1: pB0[1], z1: pB0[2],
              diameterMm: opts.braceDiameterMm,
            });
          }
          if (zNext - z >= 4.0) {
            const pA1 = trunkPosAtZ(a, zNext);
            const pB1 = trunkPosAtZ(b, zNext);
            const chkD1 = segmentClearanceCheck(
              grid, pA0[0], pA0[1], pA0[2], pB1[0], pB1[1], pB1[2],
              opts.minClearanceMm, opts.noTouchClearanceMm, braceR, 0, 0
            );
            if (chkD1.ok) {
              braces.push({
                id: braces.length, trunkA: a.id, trunkB: b.id, kind: "diagonal",
                x0: pA0[0], y0: pA0[1], z0: pA0[2],
                x1: pB1[0], y1: pB1[1], z1: pB1[2],
                diameterMm: opts.braceDiameterMm,
              });
            }
            const chkD2 = segmentClearanceCheck(
              grid, pB0[0], pB0[1], pB0[2], pA1[0], pA1[1], pA1[2],
              opts.minClearanceMm, opts.noTouchClearanceMm, braceR, 0, 0
            );
            if (chkD2.ok) {
              braces.push({
                id: braces.length, trunkA: a.id, trunkB: b.id, kind: "diagonal",
                x0: pB0[0], y0: pB0[1], z0: pB0[2],
                x1: pA1[0], y1: pA1[1], z1: pA1[2],
                diameterMm: opts.braceDiameterMm,
              });
            }
          }
        }
      }
    }
  }

  // 6. Sacrificial window ties
  const windowTies = detectWindowTies(grid, opts);

  // 7. Smart split / island rafts with 45-degree chamfered pry tabs
  const rafts = [];
  if (opts.enableSplitRafts) {
    const anchors = [];
    for (let i = 0; i < roots.length; i++) anchors.push({ x: roots[i].x, y: roots[i].y, kind: "root", refId: roots[i].id });
    for (let i = 0; i < bladeEdges.length; i++) {
      anchors.push({ x: bladeEdges[i].x0, y: bladeEdges[i].y0, kind: "blade", refId: i });
      anchors.push({ x: bladeEdges[i].x1, y: bladeEdges[i].y1, kind: "blade", refId: i });
    }

    const islands = [];
    for (let i = 0; i < anchors.length; i++) {
      const a = anchors[i];
      let bestIsl = null, bestD = opts.raftClusterRadiusMm;
      for (let k = 0; k < islands.length; k++) {
        const isl = islands[k];
        if (isl.pts.length >= 12) continue;
        const d = Math.hypot(a.x - isl.cx, a.y - isl.cy);
        if (d < bestD) { bestD = d; bestIsl = isl; }
      }
      if (bestIsl) {
        bestIsl.pts.push(a);
        const n = bestIsl.pts.length;
        bestIsl.cx += (a.x - bestIsl.cx) / n;
        bestIsl.cy += (a.y - bestIsl.cy) / n;
      } else {
        islands.push({ cx: a.x, cy: a.y, pts: [a] });
      }
    }

    for (let k = 0; k < islands.length; k++) {
      const isl = islands[k];
      const padPts = [];
      const padR = opts.raftMarginMm;
      for (let i = 0; i < isl.pts.length; i++) {
        const p = isl.pts[i];
        for (let s = 0; s < 8; s++) {
          const ang = (s * Math.PI) / 4;
          const [cx, cy] = clampToPlate(p.x + padR * Math.cos(ang), p.y + padR * Math.sin(ang), pb, 0.25);
          padPts.push([cx, cy]);
        }
      }
      const hull = convexHull2D(padPts);
      let area = 0;
      for (let i = 0; i < hull.length; i++) {
        const j = (i + 1) % hull.length;
        area += hull[i][0] * hull[j][1] - hull[j][0] * hull[i][1];
      }
      area = Math.abs(area) * 0.5;
      rafts.push({
        id: rafts.length,
        hull,
        zBot: 0,
        zTop: opts.raftThicknessMm,
        chamferMm: opts.raftChamferMm,
        areaMm2: Number(area.toFixed(2)),
        anchorCount: isl.pts.length,
      });
    }
  }

  // 8. Tessellate all 5 support families into a single watertight, outward-oriented Float32Array
  const mb = new MeshBuilder(Math.max(4096, trunks.length * 120 + branches.length * 60 + tips.length * 60));
  const sides = opts.cylinderSides;

  for (let i = 0; i < rafts.length; i++) {
    const rf = rafts[i];
    mb.addChamferedRaft(rf.hull, rf.zBot, rf.zTop, rf.chamferMm);
  }

  for (let i = 0; i < trunks.length; i++) {
    const tr = trunks[i];
    const rBase = tr.diameterMm * 0.55;
    const rTop = tr.diameterMm * 0.45;
    for (let s = 0; s < tr.segments.length; s++) {
      const sg = tr.segments[s];
      const r0 = s === 0 ? rBase : tr.diameterMm * 0.5;
      const r1 = s === tr.segments.length - 1 ? rTop : tr.diameterMm * 0.5;
      mb.addFrustum(sg.x0, sg.y0, sg.z0, sg.x1, sg.y1, sg.z1, r0, r1, sides);
      if (s > 0) mb.addJointSphere(sg.x0, sg.y0, sg.z0, r0 * 1.04);
    }
    mb.addJointSphere(tr.hubX, tr.hubY, tr.hubZ, rTop * 1.08);
  }

  for (let i = 0; i < branches.length; i++) {
    const br = branches[i];
    mb.addFrustum(br.x0, br.y0, br.z0, br.x1, br.y1, br.z1, br.r0, br.r1, sides);
  }

  for (let i = 0; i < tips.length; i++) {
    const tp = tips[i];
    if (tp.trunkIds.length === 0) continue;
    mb.addJointSphere(tp.neckX, tp.neckY, tp.neckZ, opts.neckDiameterMm * 0.52);
    mb.addFrustum(
      tp.neckX, tp.neckY, tp.neckZ,
      tp.contactX, tp.contactY, tp.contactZ,
      opts.neckDiameterMm * 0.5, tp.tipDiameterMm * 0.5,
      Math.max(8, sides - 2)
    );
    mb.addJointSphere(tp.contactX, tp.contactY, tp.contactZ, tp.tipDiameterMm * 0.5);
  }

  const bladeZBot = opts.enableSplitRafts ? opts.raftThicknessMm * 0.85 : 0;
  for (let i = 0; i < bladeEdges.length; i++) {
    const bl = bladeEdges[i];
    mb.addBladePrism(
      bl.x0, bl.y0, bl.z0,
      bl.x1, bl.y1, bl.z1,
      bladeZBot,
      bl.thicknessMm * 0.70,
      bl.thicknessMm * 0.45
    );
  }

  for (let i = 0; i < braces.length; i++) {
    const br = braces[i];
    mb.addFrustum(br.x0, br.y0, br.z0, br.x1, br.y1, br.z1, braceR, braceR, Math.max(8, sides - 2));
  }

  for (let i = 0; i < windowTies.length; i++) {
    const wt = windowTies[i];
    const r = wt.diameterMm * 0.5;
    mb.addFrustum(wt.x0, wt.y0, wt.z0, wt.x1, wt.y1, wt.z1, r, r, 8);
  }

  const supportPositions = mb.toFloat32Array();
  const connectedTips = tips.filter(tp => tp.trunkIds.length > 0);
  const redundantTips = connectedTips.filter(tp => tp.trunkIds.length >= 2);
  const runtimeMs = now() - t0;

  const peelContacts = [];
  for (let i = 0; i < connectedTips.length; i++) {
    const tp = connectedTips[i];
    let minRootDist = 2.0;
    for (let k = 0; k < tp.trunkIds.length; k++) {
      const tr = trunks[tp.trunkIds[k]];
      const d = Math.hypot(tp.x - tr.rootX, tp.y - tr.rootY);
      if (d < minRootDist) minRootDist = d;
    }
    peelContacts.push({
      longMm: tp.x,
      shortMm: tp.y,
      zMm: tp.z,
      kind: "tip",
      tipDiameterMm: tp.tipDiameterMm,
      neckDiameterMm: opts.neckDiameterMm,
      trunkDiameterMm: opts.trunkDiameterMm,
      heightMm: tp.z,
      lateralOffsetMm: Math.min(10.0, Math.max(1.2, minRootDist * 0.35)),
      trunkCount: tp.trunkIds.length,
      braceSpacingMm: opts.enableCrossBracing ? opts.braceSpacingZMm : 0,
    });
  }
  for (let i = 0; i < bladeEdges.length; i++) {
    const bl = bladeEdges[i];
    peelContacts.push({
      longMm: 0.5 * (bl.x0 + bl.x1),
      shortMm: 0.5 * (bl.y0 + bl.y1),
      zMm: 0.5 * (bl.z0 + bl.z1),
      kind: "blade",
      tipDiameterMm: bl.thicknessMm,
      neckDiameterMm: bl.thicknessMm * 1.4,
      trunkDiameterMm: bl.thicknessMm * 1.8,
      heightMm: 0.5 * (bl.z0 + bl.z1),
      lateralOffsetMm: 1.0,
      trunkCount: 2,
      braceSpacingMm: opts.braceSpacingZMm,
      bladeLengthMm: bl.lengthMm,
    });
  }

  return {
    positions: supportPositions,
    triCount: mb.triCount,
    roots,
    trunks,
    branches,
    tips: connectedTips,
    allCandidateTips: tips,
    blades: bladeEdges,
    windowTies,
    braces,
    rafts,
    dimples,
    peelContacts,
    options: opts,
    stats: {
      triCount: mb.triCount,
      rootCount: roots.length,
      trunkCount: trunks.length,
      branchCount: branches.length,
      tipCount: connectedTips.length,
      redundantTipCount: redundantTips.length,
      bladeCount: bladeEdges.length,
      windowTieCount: windowTies.length,
      braceCount: braces.length,
      raftCount: rafts.length,
      dimpleCount: dimples.length,
      runtimeMs: Number(runtimeMs.toFixed(1)),
    },
  };
}
