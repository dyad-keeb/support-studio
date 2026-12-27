import { triCellKey } from "./fast_hash.js";
// subflush_dimple.js - Subflush recessed dimples on tagged hidden/mating faces.
// Zero-dependency ES module (Browser Web Worker + Headless Node).
//
// Proven geometry recipe (C3e / D45 v4 / B5R11e):
// - STRICT guard: ONLY on faces tagged CLASS_DIMPLE_ALLOWED (3, "Mating / Dimple").
//   ZERO dimples on cosmetic/visible, general, no-touch, or critical edge faces.
// - Depth 0.30 mm (fallback 0.20 mm if remaining wall < 0.45 mm).
// - Local thickness >= 1.00 mm and remaining wall >= 0.45 mm.
// - Bottom radius = tipRadius + 0.06 mm radial clearance; countersink mouth = rb + depth * 0.267 (~15 deg).
// - Pair gap between dimple mouths >= 0.45 mm.
// - Tip fracture neck sits strictly subflush inside the dimple below the nominal mating plane.
// - Exact local planar-patch hole + countersink stitcher produces a watertight mesh (0 open edges)
//   on both small boxes and multi-hundred-thousand-triangle STLs without leaving T-junctions.

export const CLASS_DIMPLE_ALLOWED_VAL = 3;

export const DEFAULT_DIMPLE_OPTIONS = Object.freeze({
  enableDimples: true,
  dimpleDepthMm: 0.30,
  dimpleFallbackDepthMm: 0.20,
  dimpleClearanceMm: 0.06,      // radial clearance between tip plug and dimple floor wall
  dimpleTaperSlope: 0.267,        // countersink slope (0.40 -> 0.56 mm dia at 0.30 mm depth)
  dimpleMinThicknessMm: 1.00,     // skip if local part thickness < 1.0 mm
  dimpleMinWallMm: 0.45,          // min remaining thickness below dimple floor and side wall
  dimpleMinPairGapMm: 0.45,       // min gap between two dimple mouths
  dimpleEmbedMm: 0.12,            // tip plug embed below dimple floor
  dimpleNeckSubflushMm: 0.06,     // fracture neck distance above floor (stays strictly subflush)
  dimpleSides: 16,
});

export function resolveDimpleOptions(opts = {}) {
  return {
    ...DEFAULT_DIMPLE_OPTIONS,
    ...opts,
  };
}

function buildOrthoBasis(nx, ny, nz) {
  let ax = 1, ay = 0, az = 0;
  if (Math.abs(nx) > 0.85) { ax = 0; ay = 1; az = 0; }
  let ux = ny * az - nz * ay;
  let uy = nz * ax - nx * az;
  let uz = nx * ay - ny * ax;
  const ul = Math.hypot(ux, uy, uz) || 1;
  ux /= ul; uy /= ul; uz /= ul;
  const vx = ny * uz - nz * uy;
  const vy = nz * ux - nx * uz;
  const vz = nx * uy - ny * ux;
  return { u: [ux, uy, uz], v: [vx, vy, vz] };
}

// Triangle spatial hash (2 mm cells in X/Y/Z). Built once per part so ray and
// proximity queries only touch nearby triangles, even on 500k-triangle meshes.
function buildTriHash(positions, cellMm = 2.0) {
  const nTris = Math.floor(positions.length / 9);
  const cells = new Map();
  const inv = 1.0 / cellMm;
  for (let t = 0; t < nTris; t++) {
    const o = t * 9;
    const x0 = Math.min(positions[o], positions[o + 3], positions[o + 6]);
    const x1 = Math.max(positions[o], positions[o + 3], positions[o + 6]);
    const y0 = Math.min(positions[o + 1], positions[o + 4], positions[o + 7]);
    const y1 = Math.max(positions[o + 1], positions[o + 4], positions[o + 7]);
    const z0 = Math.min(positions[o + 2], positions[o + 5], positions[o + 8]);
    const z1 = Math.max(positions[o + 2], positions[o + 5], positions[o + 8]);
    const ix0 = Math.floor(x0 * inv), ix1 = Math.floor(x1 * inv);
    const iy0 = Math.floor(y0 * inv), iy1 = Math.floor(y1 * inv);
    const iz0 = Math.floor(z0 * inv), iz1 = Math.floor(z1 * inv);
    for (let ix = ix0; ix <= ix1; ix++) {
      for (let iy = iy0; iy <= iy1; iy++) {
        for (let iz = iz0; iz <= iz1; iz++) {
          const k = triCellKey(ix, iy, iz);
          let b = cells.get(k);
          if (!b) { b = []; cells.set(k, b); }
          b.push(t);
        }
      }
    }
  }
  return { cells, cellMm, nTris, stamp: new Int32Array(nTris), stampId: 0 };
}

function rayTriHit(positions, t, rox, roy, roz, dx, dy, dz) {
  const o = t * 9;
  const v0x = positions[o], v0y = positions[o + 1], v0z = positions[o + 2];
  const e1x = positions[o + 3] - v0x, e1y = positions[o + 4] - v0y, e1z = positions[o + 5] - v0z;
  const e2x = positions[o + 6] - v0x, e2y = positions[o + 7] - v0y, e2z = positions[o + 8] - v0z;
  const hx = dy * e2z - dz * e2y;
  const hy = dz * e2x - dx * e2z;
  const hz = dx * e2y - dy * e2x;
  const a = e1x * hx + e1y * hy + e1z * hz;
  if (a > -1e-7 && a < 1e-7) return -1;
  const f = 1.0 / a;
  const sx = rox - v0x, sy = roy - v0y, sz = roz - v0z;
  const u = f * (sx * hx + sy * hy + sz * hz);
  if (u < -1e-5 || u > 1.00001) return -1;
  const qx = sy * e1z - sz * e1y;
  const qy = sz * e1x - sx * e1z;
  const qz = sx * e1y - sy * e1x;
  const v = f * (dx * qx + dy * qy + dz * qz);
  if (v < -1e-5 || u + v > 1.00001) return -1;
  return f * (e2x * qx + e2y * qy + e2z * qz);
}

// Ray-triangle thickness probe (Moller-Trumbore) along inward normal from surface point,
// walking the spatial hash with a 3D DDA so cost is independent of total triangle count.
function measureLocalThicknessMm(positions, hash, ox, oy, oz, dx, dy, dz, maxProbe = 60.0) {
  const startEps = 0.03;
  const rox = ox + dx * startEps;
  const roy = oy + dy * startEps;
  const roz = oz + dz * startEps;
  let bestT = Infinity;
  if (!hash) return Infinity;
  const cs = hash.cellMm;
  const inv = 1.0 / cs;
  hash.stampId++;
  const sid = hash.stampId;
  let ix = Math.floor(rox * inv), iy = Math.floor(roy * inv), iz = Math.floor(roz * inv);
  const stepX = dx > 0 ? 1 : -1, stepY = dy > 0 ? 1 : -1, stepZ = dz > 0 ? 1 : -1;
  const tDeltaX = Math.abs(dx) > 1e-12 ? Math.abs(cs / dx) : Infinity;
  const tDeltaY = Math.abs(dy) > 1e-12 ? Math.abs(cs / dy) : Infinity;
  const tDeltaZ = Math.abs(dz) > 1e-12 ? Math.abs(cs / dz) : Infinity;
  const nextBoundary = (p, i, step) => (step > 0 ? (i + 1) * cs - p : p - i * cs);
  let tMaxX = Math.abs(dx) > 1e-12 ? nextBoundary(rox, ix, stepX) / Math.abs(dx) : Infinity;
  let tMaxY = Math.abs(dy) > 1e-12 ? nextBoundary(roy, iy, stepY) / Math.abs(dy) : Infinity;
  let tMaxZ = Math.abs(dz) > 1e-12 ? nextBoundary(roz, iz, stepZ) / Math.abs(dz) : Infinity;
  let tEnter = 0;
  let guard = 0;
  while (tEnter <= maxProbe && guard++ < 10000) {
    const b = hash.cells.get(triCellKey(ix, iy, iz));
    if (b) {
      for (let q = 0; q < b.length; q++) {
        const t = b[q];
        if (hash.stamp[t] === sid) continue;
        hash.stamp[t] = sid;
        const hitT = rayTriHit(positions, t, rox, roy, roz, dx, dy, dz);
        if (hitT > 0.02 && hitT < bestT && hitT <= maxProbe) bestT = hitT;
      }
    }
    const tExit = Math.min(tMaxX, tMaxY, tMaxZ);
    // Stop once the ray has left the cell in which the closest hit was found.
    if (Number.isFinite(bestT) && bestT < tEnter - 1e-9) break;
    if (tMaxX <= tMaxY && tMaxX <= tMaxZ) { ix += stepX; tEnter = tMaxX; tMaxX += tDeltaX; }
    else if (tMaxY <= tMaxZ) { iy += stepY; tEnter = tMaxY; tMaxY += tDeltaY; }
    else { iz += stepZ; tEnter = tMaxZ; tMaxZ += tDeltaZ; }
    if (!Number.isFinite(tExit)) break;
  }
  return Number.isFinite(bestT) ? (bestT + startEps) : Infinity;
}

// Squared distance from point p to triangle abc (Ericson, Real-Time Collision Detection).
function pointTriDist2(px, py, pz, ax, ay, az, bx, by, bz, cx, cy, cz) {
  const abx = bx - ax, aby = by - ay, abz = bz - az;
  const acx = cx - ax, acy = cy - ay, acz = cz - az;
  const apx = px - ax, apy = py - ay, apz = pz - az;
  const d1 = abx * apx + aby * apy + abz * apz;
  const d2 = acx * apx + acy * apy + acz * apz;
  let qx, qy, qz;
  if (d1 <= 0 && d2 <= 0) {
    qx = ax; qy = ay; qz = az;
  } else {
    const bpx = px - bx, bpy = py - by, bpz = pz - bz;
    const d3 = abx * bpx + aby * bpy + abz * bpz;
    const d4 = acx * bpx + acy * bpy + acz * bpz;
    if (d3 >= 0 && d4 <= d3) {
      qx = bx; qy = by; qz = bz;
    } else {
      const vc = d1 * d4 - d3 * d2;
      if (vc <= 0 && d1 >= 0 && d3 <= 0) {
        const w = d1 / (d1 - d3);
        qx = ax + w * abx; qy = ay + w * aby; qz = az + w * abz;
      } else {
        const cpx = px - cx, cpy = py - cy, cpz = pz - cz;
        const d5 = abx * cpx + aby * cpy + abz * cpz;
        const d6 = acx * cpx + acy * cpy + acz * cpz;
        if (d6 >= 0 && d5 <= d6) {
          qx = cx; qy = cy; qz = cz;
        } else {
          const vb = d5 * d2 - d1 * d6;
          if (vb <= 0 && d2 >= 0 && d6 <= 0) {
            const w = d2 / (d2 - d6);
            qx = ax + w * acx; qy = ay + w * acy; qz = az + w * acz;
          } else {
            const va = d3 * d6 - d5 * d4;
            if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
              const w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
              qx = bx + w * (cx - bx); qy = by + w * (cy - by); qz = bz + w * (cz - bz);
            } else {
              const denom = va + vb + vc;
              const vv = vb / denom, ww = vc / denom;
              qx = ax + abx * vv + acx * ww; qy = ay + aby * vv + acy * ww; qz = az + abz * vv + acz * ww;
            }
          }
        }
      }
    }
  }
  const dx = px - qx, dy = py - qy, dz = pz - qz;
  return dx * dx + dy * dy + dz * dz;
}

// Distance from point to nearest non-mating triangle (side-wall guard), via the spatial hash.
function minDistToNonMating(positions, tags, hash, x, y, z, maxR = 2.0) {
  if (!tags) return Infinity;
  const maxR2 = maxR * maxR;
  let best2 = maxR2;
  const cs = hash.cellMm;
  const inv = 1.0 / cs;
  const ix0 = Math.floor((x - maxR) * inv), ix1 = Math.floor((x + maxR) * inv);
  const iy0 = Math.floor((y - maxR) * inv), iy1 = Math.floor((y + maxR) * inv);
  const iz0 = Math.floor((z - maxR) * inv), iz1 = Math.floor((z + maxR) * inv);
  hash.stampId++;
  const sid = hash.stampId;
  for (let ix = ix0; ix <= ix1; ix++) {
    for (let iy = iy0; iy <= iy1; iy++) {
      for (let iz = iz0; iz <= iz1; iz++) {
        const b = hash.cells.get(triCellKey(ix, iy, iz));
        if (!b) continue;
        for (let q = 0; q < b.length; q++) {
          const t = b[q];
          if (hash.stamp[t] === sid) continue;
          hash.stamp[t] = sid;
          if (tags[t] === CLASS_DIMPLE_ALLOWED_VAL) continue;
          const o = t * 9;
          const d2 = pointTriDist2(
            x, y, z,
            positions[o], positions[o + 1], positions[o + 2],
            positions[o + 3], positions[o + 4], positions[o + 5],
            positions[o + 6], positions[o + 7], positions[o + 8],
          );
          if (d2 < best2) best2 = d2;
        }
      }
    }
  }
  return best2 < maxR2 ? Math.sqrt(best2) : Infinity;
}

/**
 * Plan subflush dimples ONLY for tips seated on CLASS_DIMPLE_ALLOWED faces.
 * Mutates tp.contactX/Y/Z (floor+embed), tp.dimpleId, tp.dimpleNeckPt (strictly subflush).
 */
export function planSubflushDimples(grid, tips, rawOpts = {}) {
  const opts = resolveDimpleOptions(rawOpts);
  const dimples = [];
  const skipped = [];

  if (!opts.enableDimples) {
    for (let i = 0; i < tips.length; i++) {
      const tp = tips[i];
      tp.contactX = tp.x; tp.contactY = tp.y; tp.contactZ = tp.z;
      tp.dimple = false;
    }
    return { dimples, skipped };
  }

  const positions = grid.positions;
  const tags = grid.tags;
  const triHash = buildTriHash(positions, 2.0);

  for (let i = 0; i < tips.length; i++) {
    const tp = tips[i];
    tp.contactX = tp.x; tp.contactY = tp.y; tp.contactZ = tp.z;
    tp.dimple = false;

    if (tp.tag !== CLASS_DIMPLE_ALLOWED_VAL) continue;

    const nLen = Math.hypot(tp.nx, tp.ny, tp.nz) || 1;
    const nx = tp.nx / nLen, ny = tp.ny / nLen, nz = tp.nz / nLen;
    const ix = -nx, iy = -ny, iz = -nz;
    const tipR = Math.max(0.10, Number(tp.tipDiameterMm ?? opts.dimpleTipDiameterMm ?? 0.42) * 0.5);

    const localThk = measureLocalThicknessMm(positions, triHash, tp.x, tp.y, tp.z, ix, iy, iz);

    if (localThk < opts.dimpleMinThicknessMm) {
      skipped.push({ tipId: tp.id, reason: "thin_wall", localThicknessMm: Number(localThk.toFixed(2)) });
      continue;
    }

    const depths = [Number(opts.dimpleDepthMm), Number(opts.dimpleFallbackDepthMm)];
    let picked = null;
    let skipWhy = "remaining_wall";

    for (let di = 0; di < depths.length; di++) {
      const dep = depths[di];
      if (!(dep > 0.05)) continue;
      if (localThk - dep < opts.dimpleMinWallMm) {
        skipWhy = "remaining_wall";
        continue;
      }
      const rb = tipR + Math.max(0.02, Number(opts.dimpleClearanceMm));
      const rm = rb + dep * Number(opts.dimpleTaperSlope);
      const nonMateD = minDistToNonMating(positions, tags, triHash, tp.x, tp.y, tp.z, rm + opts.dimpleMinWallMm + 0.5);
      if (nonMateD < rm + 0.05) {
        skipWhy = "near_non_mating";
        continue;
      }
      let pairOk = true;
      for (let j = 0; j < dimples.length; j++) {
        const od = dimples[j];
        const dd = Math.hypot(tp.x - od.x, tp.y - od.y, tp.z - od.z);
        if (dd - rm - od.mouthRadiusMm < opts.dimpleMinPairGapMm) {
          pairOk = false;
          skipWhy = "pair_gap";
          break;
        }
      }
      if (!pairOk) continue;

      const neckSubflush = Math.max(0.04, dep - Math.min(dep * 0.45, Number(opts.dimpleNeckSubflushMm)));
      picked = { dep, rb, rm, neckSubflush };
      break;
    }

    if (!picked) {
      skipped.push({ tipId: tp.id, reason: skipWhy });
      continue;
    }

    const { dep, rb, rm, neckSubflush } = picked;
    const tipPlugR = Math.min(tipR, rb - 0.02);
    const tipMouthR = tipPlugR + Math.max(0.01, (dep - neckSubflush) * 0.12);
    const radClearFloor = rb - tipPlugR;
    const radClearMouth = rm - tipMouthR;

    const floorPt = [tp.x + ix * dep, tp.y + iy * dep, tp.z + iz * dep];
    const embedPt = [tp.x + ix * (dep + opts.dimpleEmbedMm), tp.y + iy * (dep + opts.dimpleEmbedMm), tp.z + iz * (dep + opts.dimpleEmbedMm)];
    const neckPt = [tp.x + ix * neckSubflush, tp.y + iy * neckSubflush, tp.z + iz * neckSubflush];

    const dm = {
      id: dimples.length,
      tipId: tp.id,
      tag: tp.tag,
      faceIndex: tp.faceIndex,
      x: tp.x, y: tp.y, z: tp.z,
      nx, ny, nz,
      inwardNormal: [ix, iy, iz],
      radiusMm: Number(rm.toFixed(4)),
      mouthRadiusMm: Number(rm.toFixed(4)),
      bottomRadiusMm: Number(rb.toFixed(4)),
      tipPlugRadiusMm: Number(tipPlugR.toFixed(4)),
      depthMm: Number(dep.toFixed(4)),
      embedMm: Number(opts.dimpleEmbedMm),
      neckSubflushMm: Number(neckSubflush.toFixed(4)),
      radialClearanceFloorMm: Number(radClearFloor.toFixed(4)),
      radialClearanceMouthMm: Number(radClearMouth.toFixed(4)),
      localThicknessMm: Number.isFinite(localThk) ? Number(localThk.toFixed(3)) : null,
      floorPt,
      tipEnd: embedPt,
      neckPt,
      sides: opts.dimpleSides,
      carved: false,
    };

    tp.dimple = true;
    tp.dimpleId = dm.id;
    tp.contactX = embedPt[0];
    tp.contactY = embedPt[1];
    tp.contactZ = embedPt[2];
    tp.dimpleNeckPt = neckPt;
    tp.dimpleFloorPt = floorPt;
    tp.dimplePlugRadiusMm = tipPlugR;
    dimples.push(dm);
  }

  return { dimples, skipped };
}

// ------------------------------------------------------------------ Exact 2D Polygon Hole Bridging + Ear Clipping
function polyArea2D(poly) {
  let a = 0;
  for (let i = 0; i < poly.length; i++) {
    const p = poly[i], q = poly[(i + 1) % poly.length];
    a += p.u * q.v - q.u * p.v;
  }
  return a * 0.5;
}

function pointInPoly2D(u, v, poly) {
  let inside = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const xi = poly[i].u, yi = poly[i].v;
    const xj = poly[j].u, yj = poly[j].v;
    if ((yi > v) !== (yj > v) && u < ((xj - xi) * (v - yi)) / (yj - yi) + xi) {
      inside = !inside;
    }
  }
  return inside;
}

function distToSegment2D(pu, pv, ax, ay, bx, by) {
  const dx = bx - ax, dy = by - ay;
  const l2 = dx * dx + dy * dy;
  if (l2 < 1e-12) return Math.hypot(pu - ax, pv - ay);
  const t = Math.max(0, Math.min(1, ((pu - ax) * dx + (pv - ay) * dy) / l2));
  return Math.hypot(pu - (ax + t * dx), pv - (ay + t * dy));
}

function circleStrictlyInsidePoly(cu, cv, r, poly, margin = 0.03) {
  if (!pointInPoly2D(cu, cv, poly)) return false;
  const req = r + margin;
  for (let i = 0; i < poly.length; i++) {
    const a = poly[i], b = poly[(i + 1) % poly.length];
    if (distToSegment2D(cu, cv, a.u, a.v, b.u, b.v) < req) return false;
  }
  return true;
}

function cross2D(ax, ay, bx, by, cx, cy) {
  return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
}

function pointInTri2D(pu, pv, a, b, c) {
  const c1 = cross2D(a.u, a.v, b.u, b.v, pu, pv);
  const c2 = cross2D(b.u, b.v, c.u, c.v, pu, pv);
  const c3 = cross2D(c.u, c.v, a.u, a.v, pu, pv);
  return c1 >= -1e-9 && c2 >= -1e-9 && c3 >= -1e-9;
}

function bridgeHoleIntoOuter(outer, hole) {
  let mIdx = 0;
  for (let i = 1; i < hole.length; i++) {
    if (hole[i].u > hole[mIdx].u || (hole[i].u === hole[mIdx].u && hole[i].v < hole[mIdx].v)) {
      mIdx = i;
    }
  }
  const M = hole[mIdx];

  let bestT = Infinity;
  let bestEdge = -1;
  let bestI = null;
  for (let i = 0; i < outer.length; i++) {
    const A = outer[i], B = outer[(i + 1) % outer.length];
    if (A.v === B.v) continue;
    if ((A.v > M.v) === (B.v > M.v)) continue;
    const frac = (M.v - A.v) / (B.v - A.v);
    if (frac < 0 || frac > 1) continue;
    const iu = A.u + frac * (B.u - A.u);
    if (iu >= M.u - 1e-9 && iu - M.u < bestT) {
      bestT = iu - M.u;
      bestEdge = i;
      bestI = { u: iu, v: M.v };
    }
  }
  if (bestEdge < 0) return null;

  const A = outer[bestEdge], B = outer[(bestEdge + 1) % outer.length];
  let pIdx = A.u >= B.u ? bestEdge : (bestEdge + 1) % outer.length;
  const P = outer[pIdx];

  let triA = { u: M.u, v: M.v }, triB = { u: bestI.u, v: bestI.v }, triC = { u: P.u, v: P.v };
  if (cross2D(triA.u, triA.v, triB.u, triB.v, triC.u, triC.v) < 0) {
    const tmp = triB; triB = triC; triC = tmp;
  }

  let bestAng = Infinity;
  let bestDist = Infinity;
  for (let i = 0; i < outer.length; i++) {
    if (i === pIdx) continue;
    const R = outer[i];
    if (R.u < M.u - 1e-9) continue;
    if (Math.hypot(R.u - P.u, R.v - P.v) < 1e-9) continue;
    const prev = outer[(i - 1 + outer.length) % outer.length];
    const next = outer[(i + 1) % outer.length];
    if (cross2D(prev.u, prev.v, R.u, R.v, next.u, next.v) >= 0) continue;
    if (!pointInTri2D(R.u, R.v, triA, triB, triC)) continue;
    const ang = Math.atan2(Math.abs(R.v - M.v), R.u - M.u);
    const dist = Math.hypot(R.u - M.u, R.v - M.v);
    if (ang < bestAng - 1e-9 || (Math.abs(ang - bestAng) <= 1e-9 && dist < bestDist)) {
      bestAng = ang;
      bestDist = dist;
      pIdx = i;
    }
  }

  const merged = [];
  for (let i = 0; i <= pIdx; i++) merged.push(outer[i]);
  for (let k = 0; k <= hole.length; k++) merged.push(hole[(mIdx + k) % hole.length]);
  for (let i = pIdx; i < outer.length; i++) merged.push(outer[i]);
  return merged;
}

function earClipCCW(poly) {
  const work = poly.slice();
  const tris = [];
  let guard = work.length * work.length + 100;

  while (work.length > 3 && guard-- > 0) {
    let clipped = false;
    const n = work.length;
    for (let i = 0; i < n; i++) {
      const a = work[(i - 1 + n) % n];
      const b = work[i];
      const c = work[(i + 1) % n];
      const area2 = cross2D(a.u, a.v, b.u, b.v, c.u, c.v);
      if (area2 <= 1e-10) continue;
      let hasInside = false;
      for (let j = 0; j < n; j++) {
        if (j === i || j === (i - 1 + n) % n || j === (i + 1) % n) continue;
        const p = work[j];
        if (p.vid === a.vid || p.vid === b.vid || p.vid === c.vid) continue;
        if (pointInTri2D(p.u, p.v, a, b, c)) { hasInside = true; break; }
      }
      if (!hasInside) {
        tris.push([a, b, c]);
        work.splice(i, 1);
        clipped = true;
        break;
      }
    }
    if (!clipped) {
      for (let i = 0; i < n; i++) {
        const a = work[(i - 1 + n) % n];
        const b = work[i];
        const c = work[(i + 1) % n];
        if (cross2D(a.u, a.v, b.u, b.v, c.u, c.v) > 0) {
          tris.push([a, b, c]);
          work.splice(i, 1);
          clipped = true;
          break;
        }
      }
      if (!clipped) return null;
    }
  }
  if (work.length === 3) tris.push([work[0], work[1], work[2]]);
  return tris;
}

const vKeyOf = (x, y, z) => Math.round(x * 1e4) + "," + Math.round(y * 1e4) + "," + Math.round(z * 1e4);

function extractBoundaryLoop(triPositionsList) {
  const directed = new Map();
  const vPos = new Map();
  for (let i = 0; i < triPositionsList.length; i++) {
    const t = triPositionsList[i];
    const ks = [
      vKeyOf(t[0], t[1], t[2]),
      vKeyOf(t[3], t[4], t[5]),
      vKeyOf(t[6], t[7], t[8]),
    ];
    for (let k = 0; k < 3; k++) {
      if (!vPos.has(ks[k])) vPos.set(ks[k], [t[k * 3], t[k * 3 + 1], t[k * 3 + 2]]);
      const a = ks[k], b = ks[(k + 1) % 3];
      const rev = b + "|" + a;
      if (directed.has(rev)) directed.delete(rev);
      else directed.set(a + "|" + b, [a, b]);
    }
  }
  if (directed.size < 3) return null;
  const adj = new Map();
  for (const [a, b] of directed.values()) {
    if (adj.has(a)) return null;
    adj.set(a, b);
  }
  const start = directed.values().next().value[0];
  const loop = [];
  let cur = start;
  for (let step = 0; step <= directed.size + 1; step++) {
    const p = vPos.get(cur);
    loop.push({ key: cur, x: p[0], y: p[1], z: p[2] });
    cur = adj.get(cur);
    if (!cur) return null;
    if (cur === start) break;
  }
  if (loop.length !== directed.size) return null;
  return loop;
}

function localPatchIsClosedWithDimples(origTrisFlat, newTrisFlat) {
  const countEdges = (arr) => {
    const m = new Map();
    for (let i = 0; i < arr.length; i += 9) {
      const ks = [
        vKeyOf(arr[i], arr[i + 1], arr[i + 2]),
        vKeyOf(arr[i + 3], arr[i + 4], arr[i + 5]),
        vKeyOf(arr[i + 6], arr[i + 7], arr[i + 8]),
      ];
      for (let k = 0; k < 3; k++) {
        const a = ks[k], b = ks[(k + 1) % 3];
        const rev = b + "|" + a;
        const fwd = a + "|" + b;
        if (m.has(rev)) {
          const c = m.get(rev) - 1;
          if (c === 0) m.delete(rev); else m.set(rev, c);
        } else {
          m.set(fwd, (m.get(fwd) || 0) + 1);
        }
      }
    }
    return m;
  };
  const bOrig = countEdges(origTrisFlat);
  const bNew = countEdges(newTrisFlat);
  if (bOrig.size !== bNew.size) return false;
  for (const [k, v] of bOrig.entries()) {
    if (bNew.get(k) !== v) return false;
  }
  return true;
}

// Build the re-triangulated coplanar patch for one connected mating-face component with the
// given dimple holes bridged in. Returns { newTris, holeRings } or null when bridging,
// ear clipping, or the local closed-patch check fails.
function buildDimpledPatchTris(localDimples, outerPoly, nx, ny, nz, ox, oy, oz, u, v, origFlat) {
  const ordered = localDimples.slice();
  ordered.sort((a, b) => (b.cu + b.rm) - (a.cu + a.rm));

  let nextVid = outerPoly.length;
  let merged = outerPoly.slice();
  const holeRings = [];
  let bridgeOk = true;

  for (let hi = 0; hi < ordered.length; hi++) {
    const hd = ordered[hi];
    const dm = hd.dm;
    const sides = Math.max(10, Math.min(24, Number(dm.sides || 16)));
    const holePts = [];
    const floorPts = [];
    const dep = Number(dm.depthMm);
    for (let s = 0; s < sides; s++) {
      const ang = -(s * 2 * Math.PI) / sides;
      const ca = Math.cos(ang), sa = Math.sin(ang);
      const mu = hd.cu + hd.rm * ca;
      const mv = hd.cv + hd.rm * sa;
      const mx = ox + u[0] * mu + v[0] * mv;
      const my = oy + u[1] * mu + v[1] * mv;
      const mz = oz + u[2] * mu + v[2] * mv;
      holePts.push({ vid: nextVid++, u: mu, v: mv, x: mx, y: my, z: mz });

      const fu = hd.cu + hd.rb * ca;
      const fv = hd.cv + hd.rb * sa;
      const fx = ox + u[0] * fu + v[0] * fv - nx * dep;
      const fy = oy + u[1] * fu + v[1] * fv - ny * dep;
      const fz = oz + u[2] * fu + v[2] * fv - nz * dep;
      floorPts.push({ x: fx, y: fy, z: fz });
    }
    const nextMerged = bridgeHoleIntoOuter(merged, holePts);
    if (!nextMerged) { bridgeOk = false; break; }
    merged = nextMerged;
    holeRings.push({
      hd,
      holePts,
      floorPts,
      floorCenter: [
        ox + u[0] * hd.cu + v[0] * hd.cv - nx * dep,
        oy + u[1] * hd.cu + v[1] * hd.cv - ny * dep,
        oz + u[2] * hd.cu + v[2] * hd.cv - nz * dep,
      ],
    });
  }
  if (!bridgeOk) return null;

  const patchTris = earClipCCW(merged);
  if (!patchTris || !patchTris.length) return null;

  const newTris = [];
  const pushTri = (a, b, c) => {
    newTris.push(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  };

  for (let ti = 0; ti < patchTris.length; ti++) {
    const [a, b, c] = patchTris[ti];
    const e1x = b.x - a.x, e1y = b.y - a.y, e1z = b.z - a.z;
    const e2x = c.x - a.x, e2y = c.y - a.y, e2z = c.z - a.z;
    const dot = (e1y * e2z - e1z * e2y) * nx + (e1z * e2x - e1x * e2z) * ny + (e1x * e2y - e1y * e2x) * nz;
    if (dot >= 0) pushTri([a.x, a.y, a.z], [b.x, b.y, b.z], [c.x, c.y, c.z]);
    else pushTri([a.x, a.y, a.z], [c.x, c.y, c.z], [b.x, b.y, b.z]);
  }

  for (let hi = 0; hi < holeRings.length; hi++) {
    const { holePts, floorPts, floorCenter } = holeRings[hi];
    const sides = holePts.length;
    for (let s = 0; s < sides; s++) {
      const j = (s + 1) % sides;
      const mA = holePts[s], mB = holePts[j];
      const fA = floorPts[s], fB = floorPts[j];
      pushTri([mB.x, mB.y, mB.z], [mA.x, mA.y, mA.z], [fA.x, fA.y, fA.z]);
      pushTri([mB.x, mB.y, mB.z], [fA.x, fA.y, fA.z], [fB.x, fB.y, fB.z]);
      pushTri(floorCenter, [fB.x, fB.y, fB.z], [fA.x, fA.y, fA.z]);
    }
  }

  if (!localPatchIsClosedWithDimples(origFlat, newTris)) return null;
  return { newTris, holeRings };
}

/**
 * Carve exact watertight countersunk subflush dimples into a triangle mesh.
 * Leaves all non-dimpled triangles untouched. Guarantees 0 open boundary edges.
 */
export function carveSubflushDimples(partPositions, dimples = [], tags = null) {
  const t0 = typeof performance !== "undefined" ? performance.now() : Date.now();
  const src = partPositions instanceof Float32Array ? partPositions : Float32Array.from(partPositions || []);
  const nTris = Math.floor(src.length / 9);
  if (!dimples || !dimples.length || nTris === 0) {
    return {
      positions: new Float32Array(src),
      carvedDimples: [],
      skippedDimples: [],
      carvedCount: 0,
      skippedCount: 0,
      originalTriCount: nTris,
      outputTriCount: nTris,
      runtimeMs: 0,
    };
  }

  const patchGroups = [];
  const skippedDimples = [];
  for (let d = 0; d < dimples.length; d++) {
    const dm = dimples[d];
    if (dm.tag !== undefined && dm.tag !== CLASS_DIMPLE_ALLOWED_VAL) {
      skippedDimples.push({ dimpleId: dm.id, reason: "non_mating_tag" });
      continue;
    }
    const nLen = Math.hypot(dm.nx, dm.ny, dm.nz) || 1;
    const nx = dm.nx / nLen, ny = dm.ny / nLen, nz = dm.nz / nLen;
    const planeD = dm.x * nx + dm.y * ny + dm.z * nz;
    let grp = null;
    for (let g = 0; g < patchGroups.length; g++) {
      const pg = patchGroups[g];
      if (pg.nx * nx + pg.ny * ny + pg.nz * nz >= 0.995 && Math.abs(pg.planeD - planeD) <= 0.05) {
        grp = pg; break;
      }
    }
    if (!grp) {
      const { u, v } = buildOrthoBasis(nx, ny, nz);
      grp = { nx, ny, nz, planeD, ox: dm.x, oy: dm.y, oz: dm.z, u, v, dimples: [] };
      patchGroups.push(grp);
    }
    grp.dimples.push(dm);
  }

  const removeSet = new Set();
  const appended = [];
  const carvedDimples = [];

  for (let g = 0; g < patchGroups.length; g++) {
    const pg = patchGroups[g];
    const { nx, ny, nz, planeD, ox, oy, oz, u, v } = pg;

    const candTris = [];
    let gMinX = Infinity, gMaxX = -Infinity, gMinY = Infinity, gMaxY = -Infinity, gMinZ = Infinity, gMaxZ = -Infinity;
    for (let i = 0; i < pg.dimples.length; i++) {
      const dm = pg.dimples[i];
      const pad = Math.max(2.0, (dm.mouthRadiusMm || dm.radiusMm) * 3.0);
      if (dm.x - pad < gMinX) gMinX = dm.x - pad;
      if (dm.x + pad > gMaxX) gMaxX = dm.x + pad;
      if (dm.y - pad < gMinY) gMinY = dm.y - pad;
      if (dm.y + pad > gMaxY) gMaxY = dm.y + pad;
      if (dm.z - pad < gMinZ) gMinZ = dm.z - pad;
      if (dm.z + pad > gMaxZ) gMaxZ = dm.z + pad;
    }

    for (let t = 0; t < nTris; t++) {
      if (removeSet.has(t)) continue;
      if (tags && tags[t] !== CLASS_DIMPLE_ALLOWED_VAL) continue;
      const o = t * 9;
      const ax = src[o], ay = src[o + 1], az = src[o + 2];
      const bx = src[o + 3], by = src[o + 4], bz = src[o + 5];
      const cx = src[o + 6], cy = src[o + 7], cz = src[o + 8];
      if (Math.abs(ax * nx + ay * ny + az * nz - planeD) > 0.05) continue;
      if (Math.abs(bx * nx + by * ny + bz * nz - planeD) > 0.05) continue;
      if (Math.abs(cx * nx + cy * ny + cz * nz - planeD) > 0.05) continue;
      const ux = bx - ax, uy = by - ay, uz = bz - az;
      const vx = cx - ax, vy = cy - ay, vz = cz - az;
      const fnx = uy * vz - uz * vy, fny = uz * vx - ux * vz, fnz = ux * vy - uy * vx;
      const fl = Math.hypot(fnx, fny, fnz);
      if (fl < 1e-8) continue;
      if ((fnx * nx + fny * ny + fnz * nz) / fl < 0.96) continue;
      const tMinX = Math.min(ax, bx, cx), tMaxX = Math.max(ax, bx, cx);
      const tMinY = Math.min(ay, by, cy), tMaxY = Math.max(ay, by, cy);
      const tMinZ = Math.min(az, bz, cz), tMaxZ = Math.max(az, bz, cz);
      if (tMaxX < gMinX || tMinX > gMaxX || tMaxY < gMinY || tMinY > gMaxY || tMaxZ < gMinZ || tMinZ > gMaxZ) continue;
      candTris.push(t);
    }

    if (!candTris.length) {
      for (const dm of pg.dimples) skippedDimples.push({ dimpleId: dm.id, reason: "no_coplanar_patch" });
      continue;
    }

    const vToTris = new Map();
    for (let ci = 0; ci < candTris.length; ci++) {
      const t = candTris[ci];
      const o = t * 9;
      for (let k = 0; k < 3; k++) {
        const key = vKeyOf(src[o + k * 3], src[o + k * 3 + 1], src[o + k * 3 + 2]);
        let arr = vToTris.get(key);
        if (!arr) { arr = []; vToTris.set(key, arr); }
        arr.push(t);
      }
    }

    const visited = new Set();
    const components = [];
    for (let ci = 0; ci < candTris.length; ci++) {
      const seed = candTris[ci];
      if (visited.has(seed)) continue;
      const comp = [];
      const stack = [seed];
      visited.add(seed);
      while (stack.length) {
        const t = stack.pop();
        comp.push(t);
        const o = t * 9;
        for (let k = 0; k < 3; k++) {
          const key = vKeyOf(src[o + k * 3], src[o + k * 3 + 1], src[o + k * 3 + 2]);
          const nbrs = vToTris.get(key) || [];
          for (let ni = 0; ni < nbrs.length; ni++) {
            const nt = nbrs[ni];
            if (!visited.has(nt)) { visited.add(nt); stack.push(nt); }
          }
        }
      }
      components.push(comp);
    }

    const assignedDimples = new Set();
    for (let ci = 0; ci < components.length; ci++) {
      const comp = components[ci];
      const triArr = [];
      const origFlat = new Float32Array(comp.length * 9);
      for (let i = 0; i < comp.length; i++) {
        const o = comp[i] * 9;
        const sl = src.subarray(o, o + 9);
        triArr.push(sl);
        origFlat.set(sl, i * 9);
      }
      const loop = extractBoundaryLoop(triArr);
      if (!loop) continue;

      const to2D = (x, y, z) => ({
        u: (x - ox) * u[0] + (y - oy) * u[1] + (z - oz) * u[2],
        v: (x - ox) * v[0] + (y - oy) * v[1] + (z - oz) * v[2],
      });

      const outerPoly = loop.map((p, idx) => {
        const uv = to2D(p.x, p.y, p.z);
        return { vid: idx, u: uv.u, v: uv.v, x: p.x, y: p.y, z: p.z };
      });
      if (polyArea2D(outerPoly) < 0) outerPoly.reverse();

      const localDimples = [];
      for (let di = 0; di < pg.dimples.length; di++) {
        const dm = pg.dimples[di];
        if (assignedDimples.has(dm.id)) continue;
        const rm = Number(dm.mouthRadiusMm || dm.radiusMm);
        const uv = to2D(dm.x, dm.y, dm.z);
        if (!circleStrictlyInsidePoly(uv.u, uv.v, rm, outerPoly, 0.45)) continue;
        let overlap = false;
        for (let k = 0; k < localDimples.length; k++) {
          const prev = localDimples[k];
          if (Math.hypot(uv.u - prev.cu, uv.v - prev.cv) < rm + prev.rm + 0.12) { overlap = true; break; }
        }
        if (overlap) continue;
        localDimples.push({ dm, cu: uv.u, cv: uv.v, rm, rb: Number(dm.bottomRadiusMm || (rm * 0.85)) });
      }
      if (!localDimples.length) continue;

      const patchGeom = [outerPoly, nx, ny, nz, ox, oy, oz, u, v, origFlat];
      let built = buildDimpledPatchTris(localDimples, ...patchGeom);
      if (!built && localDimples.length > 1) {
        // Multi-hole bridging can fail for some hole layouts (for example several holes whose
        // bridge rays line up on the same outer vertex). Keep the largest greedy subset that
        // carves cleanly instead of dropping every dimple on the patch.
        let keptLocal = [];
        for (let li = 0; li < localDimples.length; li++) {
          const trial = keptLocal.concat([localDimples[li]]);
          const b = buildDimpledPatchTris(trial, ...patchGeom);
          if (b) { keptLocal = trial; built = b; }
        }
        if (!built) {
          for (let li = 0; li < localDimples.length && !built; li++) {
            const b = buildDimpledPatchTris([localDimples[li]], ...patchGeom);
            if (b) built = b;
          }
        }
      }
      if (!built) continue;
      const { newTris, holeRings } = built;

      for (let i = 0; i < comp.length; i++) removeSet.add(comp[i]);
      for (let i = 0; i < newTris.length; i++) appended.push(newTris[i]);
      for (let hi = 0; hi < holeRings.length; hi++) {
        const dm = holeRings[hi].hd.dm;
        assignedDimples.add(dm.id);
        carvedDimples.push({ ...dm, carved: true });
      }
    }

    for (let di = 0; di < pg.dimples.length; di++) {
      const dm = pg.dimples[di];
      if (!assignedDimples.has(dm.id)) {
        skippedDimples.push({ dimpleId: dm.id, reason: "breakout_edge" });
      }
    }
  }

  const keptCount = nTris - removeSet.size;
  const out = new Float32Array(keptCount * 9 + appended.length);
  let w = 0;
  for (let t = 0; t < nTris; t++) {
    if (removeSet.has(t)) continue;
    const o = t * 9;
    out[w++] = src[o]; out[w++] = src[o + 1]; out[w++] = src[o + 2];
    out[w++] = src[o + 3]; out[w++] = src[o + 4]; out[w++] = src[o + 5];
    out[w++] = src[o + 6]; out[w++] = src[o + 7]; out[w++] = src[o + 8];
  }
  out.set(appended, w);

  const t1 = typeof performance !== "undefined" ? performance.now() : Date.now();
  return {
    positions: out,
    carvedDimples,
    skippedDimples,
    carvedCount: carvedDimples.length,
    skippedCount: skippedDimples.length,
    originalTriCount: nTris,
    outputTriCount: Math.floor(out.length / 9),
    runtimeMs: Number((t1 - t0).toFixed(1)),
  };
}

// After planning, drop planned dimples that the carver could not cut and put their
// support tips back on the nominal surface contact (never leave a tip plunged into
// solid material where no recess exists).
export function reconcileDimpleCarving(positions, tags, tips, dimples, skipped = []) {
  if (!dimples || !dimples.length) return { dimples: dimples || [], skipped, carved: null };
  const carved = carveSubflushDimples(positions, dimples, tags);
  const okIds = new Set(carved.carvedDimples.map((d) => d.id));
  const kept = [];
  const reasonById = new Map((carved.skippedDimples || []).map((x) => [x.dimpleId, x.reason]));
  for (let i = 0; i < dimples.length; i++) {
    const dm = dimples[i];
    if (okIds.has(dm.id)) { dm.carved = true; kept.push(dm); continue; }
    const tp = tips.find((t) => t.id === dm.tipId);
    if (tp) {
      tp.contactX = tp.x; tp.contactY = tp.y; tp.contactZ = tp.z;
      tp.dimple = false;
      delete tp.dimpleId;
      delete tp.dimpleNeckPt;
      delete tp.dimpleFloorPt;
      delete tp.dimplePlugRadiusMm;
    }
    skipped.push({ tipId: dm.tipId, reason: "carve_" + (reasonById.get(dm.id) || "failed") });
  }
  return { dimples: kept, skipped, carved };
}

export function auditSubflushDimples(dimples = [], tips = [], tags = null) {
  let nonMatingViolations = 0;
  let nonSubflushViolations = 0;
  let clearanceViolations = 0;
  let minRadialClearanceMm = dimples.length ? Infinity : 0;
  let minNeckSubflushMm = dimples.length ? Infinity : 0;
  const reasons = [];

  for (let i = 0; i < dimples.length; i++) {
    const dm = dimples[i];
    const tip = tips && dm.tipId !== undefined ? tips.find((t) => t.id === dm.tipId) : null;
    const tag = dm.tag !== undefined ? dm.tag : (tip ? tip.tag : (tags && dm.faceIndex >= 0 ? tags[dm.faceIndex] : CLASS_DIMPLE_ALLOWED_VAL));
    if (tag !== CLASS_DIMPLE_ALLOWED_VAL) {
      nonMatingViolations++;
      reasons.push("Dimple " + i + " sits on non-mating face (tag=" + tag + ")");
    }
    const neckSub = Number(dm.neckSubflushMm ?? 0);
    if (neckSub < minNeckSubflushMm) minNeckSubflushMm = neckSub;
    if (!(neckSub > 0.02)) {
      nonSubflushViolations++;
      reasons.push("Dimple " + i + " fracture neck is not subflush (" + neckSub.toFixed(3) + " mm)");
    }
    const rcFloor = Number(dm.radialClearanceFloorMm ?? ((dm.bottomRadiusMm ?? dm.radiusMm) - (dm.tipPlugRadiusMm ?? 0)));
    const rcMouth = Number(dm.radialClearanceMouthMm ?? ((dm.mouthRadiusMm ?? dm.radiusMm) - (dm.tipPlugRadiusMm ?? 0)));
    const minRc = Math.min(rcFloor, rcMouth);
    if (minRc < minRadialClearanceMm) minRadialClearanceMm = minRc;
    if (!(rcFloor > 0) || !(rcMouth > 0)) {
      clearanceViolations++;
      reasons.push("Dimple " + i + " tip collides with dimple wall (clearance=" + minRc.toFixed(3) + " mm)");
    }
  }

  return {
    dimpleCount: dimples.length,
    nonMatingViolations,
    nonSubflushViolations,
    clearanceViolations,
    minRadialClearanceMm: Number(minRadialClearanceMm.toFixed(4)),
    minNeckSubflushMm: Number(minNeckSubflushMm.toFixed(4)),
    reasons,
  };
}
