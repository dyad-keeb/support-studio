// support_printability.js -- Shared SLA/MSLA support printability geometry & audit helpers
// Enforces:
// - >= 45 deg minimum elevation angle on every brace, branch, and trunk segment (0 horizontal braces)
// - <= 4 branch fan-out per trunk
// - 0 orphan / dead-end trunks or stubs (every trunk trimmed cleanly to its highest active branch)

export const MIN_PRINTABLE_ANGLE_DEG = 45.0;
export const TARGET_GEN_TAN = 1.07; // atan(1.07) = 46.94 deg (safe margin above 45.0 deg)
export const MAX_BRANCH_FANOUT = 4;

/**
 * Elevation angle in degrees from horizontal for a 3D segment.
 * If directed=true (branches, trunk segments), dz <= 0 yields <= 0 deg.
 * If directed=false (inter-trunk braces), uses |dz|.
 */
export function segmentElevationDeg(x0, y0, z0, x1, y1, z1, directed = true) {
  const dxy = Math.hypot(x1 - x0, y1 - y0);
  const dz = directed ? (z1 - z0) : Math.abs(z1 - z0);
  if (dxy <= 1e-6) {
    if (!directed) return 90.0;
    return dz > 0 ? 90.0 : -90.0;
  }
  return Math.atan2(dz, dxy) * (180 / Math.PI);
}

/**
 * Interpolate [x, y, z] along a trunk's segments at height z.
 * Returns null if z is outside the trunk's vertical span.
 */
export function trunkPosAtZ(tr, z) {
  const segs = tr && tr.segments;
  if (!segs || !segs.length) return null;
  for (let s = 0; s < segs.length; s++) {
    const sg = segs[s];
    const lo = Math.min(sg.z0, sg.z1);
    const hi = Math.max(sg.z0, sg.z1);
    if (z >= lo - 1e-3 && z <= hi + 1e-3) {
      const span = sg.z1 - sg.z0;
      const u = Math.abs(span) > 1e-5 ? Math.max(0, Math.min(1, (z - sg.z0) / span)) : 0;
      return [
        sg.x0 + (sg.x1 - sg.x0) * u,
        sg.y0 + (sg.y1 - sg.y0) * u,
        z,
      ];
    }
  }
  return null;
}

/**
 * Find the highest legal attachment point (x, y, z) on trunk `tr` that can reach
 * (tipX, tipY, tipZ) with rising elevation angle >= atan(minTan) (strictly >= 45 deg).
 * Returns { x, y, z, angleDeg } or null if no point on this trunk can reach steeply enough.
 */
export function findSteepAttachmentOnTrunk(tr, tipX, tipY, tipZ, minZ, minTan = TARGET_GEN_TAN) {
  const segs = tr && tr.segments;
  if (!segs || !segs.length) return null;
  const maxAttachZ = Math.min(tr.hubZ, tipZ - 1.0);
  if (maxAttachZ < minZ) return null;

  // Walk segments from top down and binary-search highest valid z
  for (let s = segs.length - 1; s >= 0; s--) {
    const sg = segs[s];
    const segLo = Math.max(minZ, Math.min(sg.z0, sg.z1));
    const segHi = Math.min(maxAttachZ, Math.max(sg.z0, sg.z1));
    if (segHi < segLo - 1e-4) continue;

    const evalAt = (z) => {
      const span = sg.z1 - sg.z0;
      const u = Math.abs(span) > 1e-5 ? Math.max(0, Math.min(1, (z - sg.z0) / span)) : 0;
      const x = sg.x0 + (sg.x1 - sg.x0) * u;
      const y = sg.y0 + (sg.y1 - sg.y0) * u;
      const dxy = Math.hypot(tipX - x, tipY - y);
      const dz = tipZ - z;
      return { x, y, z, dxy, dz, ok: dz > 0.5 && dz >= minTan * dxy };
    };

    const topCheck = evalAt(segHi);
    if (topCheck.ok) {
      return {
        x: topCheck.x,
        y: topCheck.y,
        z: topCheck.z,
        angleDeg: segmentElevationDeg(topCheck.x, topCheck.y, topCheck.z, tipX, tipY, tipZ, true),
      };
    }

    const botCheck = evalAt(segLo);
    if (!botCheck.ok) continue;

    // Binary search for highest valid z in [segLo, segHi]
    let lo = segLo, hi = segHi;
    let best = botCheck;
    for (let it = 0; it < 10; it++) {
      const mid = 0.5 * (lo + hi);
      const m = evalAt(mid);
      if (m.ok) {
        best = m;
        lo = mid;
      } else {
        hi = mid;
      }
    }
    return {
      x: best.x,
      y: best.y,
      z: best.z,
      angleDeg: segmentElevationDeg(best.x, best.y, best.z, tipX, tipY, tipZ, true),
    };
  }
  return null;
}

/**
 * Trim a trunk's segments so it ends cleanly at `targetZ` (its highest active branch attachment),
 * eliminating any dead-end stub extending past the top branch.
 */
export function trimTrunkToZ(tr, targetZ) {
  const segs = tr.segments || [];
  if (!segs.length) return tr;
  const trimmed = [];
  for (let s = 0; s < segs.length; s++) {
    const sg = segs[s];
    if (sg.z0 >= targetZ - 1e-4 && trimmed.length > 0) break;
    if (sg.z1 <= targetZ + 1e-4) {
      trimmed.push({ ...sg });
    } else {
      const span = sg.z1 - sg.z0;
      const u = span > 1e-5 ? Math.max(0.01, Math.min(1, (targetZ - sg.z0) / span)) : 1;
      const ex = sg.x0 + (sg.x1 - sg.x0) * u;
      const ey = sg.y0 + (sg.y1 - sg.y0) * u;
      const ez = sg.z0 + (sg.z1 - sg.z0) * u;
      trimmed.push({
        ...sg,
        x1: ex,
        y1: ey,
        z1: ez,
        lengthMm: Math.hypot(ex - sg.x0, ey - sg.y0, ez - sg.z0),
      });
      break;
    }
  }
  if (!trimmed.length) {
    const sg = segs[0];
    trimmed.push({ ...sg });
  }
  const last = trimmed[trimmed.length - 1];
  tr.segments = trimmed;
  tr.hubX = last.x1;
  tr.hubY = last.y1;
  tr.hubZ = last.z1;
  return tr;
}

/**
 * Build strictly printable (>= 45 deg) diagonal X-braces between neighboring trunks.
 * Never creates horizontal (0 deg) or shallow (< 45 deg) braces.
 */
export function buildDiagonalBraces({
  trunks,
  grid,
  raftZTop = 0.8,
  minClearanceMm = 0.6,
  noTouchClearanceMm = 0.6,
  braceDiameterMm = 1.0,
  braceSpacingZMm = 10.0,
  braceMaxSpanMm = 26.0,
  maxNeighbors = 2,
  slendernessLimit = 0,
  enforceSameBay = false,
  fullXBracing = false,
  segmentClearanceCheck,
}) {
  const braces = [];
  if (!trunks || trunks.length < 2) return braces;
  const braceR = braceDiameterMm * 0.5;
  const bracedPairs = new Set();

  for (let i = 0; i < trunks.length; i++) {
    const a = trunks[i];
    if (slendernessLimit > 0) {
      const hA = a.hubZ - raftZTop;
      if (hA / Math.max(0.5, a.diameterMm || 2.0) < slendernessLimit) continue;
    }
    const nbrs = [];
    for (let j = 0; j < trunks.length; j++) {
      if (j === i) continue;
      const b = trunks[j];
      if (enforceSameBay) {
        if (a.bayId === undefined || b.bayId === undefined || a.bayId < 0 || a.bayId !== b.bayId) {
          continue;
        }
      }
      const d = Math.hypot(a.rootX - b.rootX, a.rootY - b.rootY);
      if (d >= 3.2 && d <= braceMaxSpanMm) nbrs.push({ j, b, d });
    }
    nbrs.sort((p, q) => p.d - q.d);

    let linked = 0;
    for (let ni = 0; ni < nbrs.length && linked < maxNeighbors; ni++) {
      const { j, b } = nbrs[ni];
      const lo = i < j ? i : j, hi = i < j ? j : i;
      const pKey = lo * 8192 + hi;
      if (bracedPairs.has(pKey)) { linked++; continue; }

      const zStartA = a.segments && a.segments.length ? a.segments[0].z0 : raftZTop;
      const zStartB = b.segments && b.segments.length ? b.segments[0].z0 : raftZTop;
      const zMin = Math.max(raftZTop + 1.2, zStartA + 0.8, zStartB + 0.8);
      const zMax = Math.min(a.hubZ, b.hubZ) - 0.8;
      if (zMax - zMin < 4.0) continue;

      let addedForPair = false;
      let z = zMin;
      while (z < zMax - 3.5) {
        const pA0 = trunkPosAtZ(a, z);
        const pB0 = trunkPosAtZ(b, z);
        if (!pA0 || !pB0) break;

        const dxy0 = Math.hypot(pB0[0] - pA0[0], pB0[1] - pA0[1]);
        // Required vertical span for >= 47.2 deg diagonal (strictly >= 45 deg)
        const minDz = Math.max(4.5, dxy0 * 1.08);
        const desiredDz = Math.max(minDz, Math.min(braceSpacingZMm * 1.35, dxy0 * 1.28));
        let zNext = z + desiredDz;
        if (zNext > zMax) {
          // Only fit a final bay if remaining height still gives >= 47 deg
          if (zMax - z >= minDz) {
            zNext = zMax;
          } else {
            break;
          }
        }

        const pA1 = trunkPosAtZ(a, zNext);
        const pB1 = trunkPosAtZ(b, zNext);
        if (!pA1 || !pB1) break;

        // Alternating chevron / X-brace (strictly >= 45.5 deg; X-brace on tall bays, single steep diagonal on compact bays)
        const bayIdx = Math.round((z - zMin) / Math.max(1, desiredDz));
        const tryDiag = (p0, p1, tA, tB) => {
          const ang = segmentElevationDeg(p0[0], p0[1], p0[2], p1[0], p1[1], p1[2], false);
          if (ang < 45.5) return false;
          const chk = segmentClearanceCheck(
            grid, p0[0], p0[1], p0[2], p1[0], p1[1], p1[2],
            minClearanceMm, noTouchClearanceMm, braceR, 0, 0
          );
          if (!chk.ok) return false;
          braces.push({
            id: braces.length,
            trunkA: tA,
            trunkB: tB,
            bayId: a.bayId !== undefined && a.bayId === b.bayId ? a.bayId : -1,
            kind: fullXBracing ? "x_brace" : "diagonal",
            angleDeg: Number(ang.toFixed(1)),
            x0: p0[0], y0: p0[1], z0: p0[2],
            x1: p1[0], y1: p1[1], z1: p1[2],
            diameterMm: braceDiameterMm,
          });
          addedForPair = true;
          return true;
        };

        const firstOk = (bayIdx % 2 === 0)
          ? tryDiag(pA0, pB1, a.id, b.id)
          : tryDiag(pB0, pA1, b.id, a.id);
        // Add opposing X-diagonal on full X-braced tall bays, base bay, or if first diagonal was blocked
        if (fullXBracing || bayIdx === 0 || !firstOk) {
          if (bayIdx % 2 === 0) tryDiag(pB0, pA1, b.id, a.id);
          else tryDiag(pA0, pB1, a.id, b.id);
        }

        if (zNext >= zMax - 1e-3) break;
        z = zNext;
      }

      if (addedForPair) {
        bracedPairs.add(pKey);
        linked++;
      }
    }
  }

  return braces;
}

/**
 * Audit a support structure's printability:
 * - brace angles (>= 45 deg, 0 horizontal)
 * - branch & trunk segment angles (>= 45 deg rising)
 * - orphan / dead-end trunks, dangling stubs above highest branch, broken references
 * - branch fan-out per trunk (<= 4)
 */
export function analyzeSupportPrintability(supportResult, opts = {}) {
  const minAngleDeg = Number(opts.minAngleDeg ?? MIN_PRINTABLE_ANGLE_DEG);
  const maxAllowedFanout = Number(opts.maxBranchFanout ?? MAX_BRANCH_FANOUT);
  const tol = 1e-6; // numeric tolerance only; 44.95 deg must not pass the >= 45 deg rule

  const trunks = supportResult?.trunks || [];
  const branches = supportResult?.branches || [];
  const braces = supportResult?.braces || [];
  const tips = supportResult?.tips || [];

  const trunkMap = new Map();
  for (let i = 0; i < trunks.length; i++) trunkMap.set(trunks[i].id, trunks[i]);
  const tipMap = new Map();
  for (let i = 0; i < tips.length; i++) tipMap.set(tips[i].id, tips[i]);

  // 1. Braces
  let minBraceAngleDeg = 90.0;
  let horizontalBraceCount = 0;
  let orphanBraceCount = 0;
  let crossBayBraceCount = 0;
  for (let i = 0; i < braces.length; i++) {
    const br = braces[i];
    const ang = segmentElevationDeg(br.x0, br.y0, br.z0, br.x1, br.y1, br.z1, false);
    if (ang < minBraceAngleDeg) minBraceAngleDeg = ang;
    if (ang < minAngleDeg - tol) horizontalBraceCount++;
    if (br.trunkA !== undefined && !trunkMap.has(br.trunkA)) orphanBraceCount++;
    else if (br.trunkB !== undefined && !trunkMap.has(br.trunkB)) orphanBraceCount++;
    else if (br.trunkA !== undefined && br.trunkB !== undefined) {
      const tA = trunkMap.get(br.trunkA);
      const tB = trunkMap.get(br.trunkB);
      if (tA && tB && tA.bayId !== undefined && tB.bayId !== undefined && tA.bayId >= 0 && tB.bayId >= 0 && tA.bayId !== tB.bayId) {
        crossBayBraceCount++;
      }
    }
  }

  // 2. Branches
  let minBranchAngleDeg = 90.0;
  let shallowBranchCount = 0;
  let orphanBranchCount = 0;
  const trunkTipsMap = new Map();
  const trunkMaxAttachZ = new Map();

  for (let i = 0; i < branches.length; i++) {
    const br = branches[i];
    const ang = segmentElevationDeg(br.x0, br.y0, br.z0, br.x1, br.y1, br.z1, true);
    if (ang < minBranchAngleDeg) minBranchAngleDeg = ang;
    if (ang < minAngleDeg - tol) shallowBranchCount++;

    const hasTrunk = trunkMap.has(br.trunkId);
    const isBladeFeed = br.kind === "blade_feed" || br.bladeId !== undefined;
    const hasBlade = isBladeFeed && (supportResult?.blades || []).some((bl) => bl.id === br.bladeId);
    const hasTip = isBladeFeed ? hasBlade : (tipMap.size === 0 ? true : tipMap.has(br.tipId));
    if (!hasTrunk || !hasTip) {
      orphanBranchCount++;
      continue;
    }

    let tSet = trunkTipsMap.get(br.trunkId);
    if (!tSet) { tSet = new Set(); trunkTipsMap.set(br.trunkId, tSet); }
    tSet.add(br.tipId);

    // Track highest attachment point on this trunk (only for trunk-attached start segments)
    const tr = trunkMap.get(br.trunkId);
    const pOnTrunk = trunkPosAtZ(tr, br.z0);
    if (pOnTrunk && Math.hypot(pOnTrunk[0] - br.x0, pOnTrunk[1] - br.y0) <= 2.5) {
      const prev = trunkMaxAttachZ.get(br.trunkId);
      if (prev === undefined || br.z0 > prev) trunkMaxAttachZ.set(br.trunkId, br.z0);
    }
  }

  // 3. Trunks (angles, dead-end trunks, and dangling stubs above highest branch)
  let minTrunkAngleDeg = 90.0;
  let shallowTrunkCount = 0;
  let orphanTrunkCount = 0;
  let danglingStubCount = 0;
  let maxBranchFanout = 0;

  for (let i = 0; i < trunks.length; i++) {
    const tr = trunks[i];
    const segs = tr.segments || [];
    let maxSegZ = tr.hubZ ?? 0;
    for (let s = 0; s < segs.length; s++) {
      const sg = segs[s];
      const ang = segmentElevationDeg(sg.x0, sg.y0, sg.z0, sg.x1, sg.y1, sg.z1, true);
      if (ang < minTrunkAngleDeg) minTrunkAngleDeg = ang;
      if (ang < minAngleDeg - tol) shallowTrunkCount++;
      if (sg.z1 > maxSegZ) maxSegZ = sg.z1;
    }

    const tSet = trunkTipsMap.get(tr.id);
    const fanout = tSet ? tSet.size : 0;
    if (fanout > maxBranchFanout) maxBranchFanout = fanout;

    if (fanout === 0) {
      orphanTrunkCount++;
    } else {
      const maxAtt = trunkMaxAttachZ.get(tr.id);
      if (maxAtt !== undefined && maxSegZ - maxAtt > 0.75) {
        danglingStubCount++;
      }
    }
  }

  // 4. Window ties (if present): checked like braces so shallow ties cannot bypass the gate
  const windowTies = supportResult?.windowTies || [];
  let shallowWindowTieCount = 0;
  let minWindowTieAngleDeg = 90.0;
  for (let i = 0; i < windowTies.length; i++) {
    const wt = windowTies[i];
    const ang = segmentElevationDeg(wt.x0, wt.y0, wt.z0, wt.x1, wt.y1, wt.z1, false);
    if (ang < minWindowTieAngleDeg) minWindowTieAngleDeg = ang;
    if (ang < minAngleDeg - tol) shallowWindowTieCount++;
  }
  if (windowTies.length && minWindowTieAngleDeg < minBraceAngleDeg) minBraceAngleDeg = minWindowTieAngleDeg;
  horizontalBraceCount += shallowWindowTieCount;

  const orphanStrutCount = orphanTrunkCount + danglingStubCount + orphanBranchCount + orphanBraceCount;
  const totalShallowBranchAndTrunk = shallowBranchCount + shallowTrunkCount;

  const reasons = [];
  if (shallowWindowTieCount > 0) {
    reasons.push(shallowWindowTieCount + " window tie(s) below " + minAngleDeg + " deg (min " + minWindowTieAngleDeg.toFixed(1) + " deg)");
  }
  if (horizontalBraceCount - shallowWindowTieCount > 0) {
    reasons.push((horizontalBraceCount - shallowWindowTieCount) + " horizontal/shallow brace(s) below " + minAngleDeg + " deg (min " + minBraceAngleDeg.toFixed(1) + " deg)");
  }
  if (shallowBranchCount > 0) {
    reasons.push(shallowBranchCount + " shallow branch(es) below " + minAngleDeg + " deg (min " + minBranchAngleDeg.toFixed(1) + " deg)");
  }
  if (shallowTrunkCount > 0) {
    reasons.push(shallowTrunkCount + " shallow trunk segment(s) below " + minAngleDeg + " deg (min " + minTrunkAngleDeg.toFixed(1) + " deg)");
  }
  if (orphanStrutCount > 0) {
    reasons.push(orphanStrutCount + " orphan/dead-end strut(s) (trunks=" + orphanTrunkCount + ", stubs=" + danglingStubCount + ", branches=" + orphanBranchCount + ")");
  }
  if (maxBranchFanout > maxAllowedFanout) {
    reasons.push("max branch fan-out " + maxBranchFanout + " exceeds limit " + maxAllowedFanout);
  }

  // 5. Notched blade audit (if supplied by generator or optimizer)
  const bladeAudit = supportResult?.bladeAudit || null;
  const invalidBladeCount = Number(bladeAudit?.invalidBladeCount || 0);
  const unbracedVerticalFenceCount = Number(bladeAudit?.unbracedVerticalFenceCount || 0);
  if (bladeAudit && Array.isArray(bladeAudit.reasons) && bladeAudit.reasons.length) {
    for (let i = 0; i < bladeAudit.reasons.length; i++) reasons.push(bladeAudit.reasons[i]);
  }

  // 6. Subflush dimple audit (if supplied by generator or optimizer)
  const dimpleAudit = supportResult?.dimpleAudit || null;
  const dimpleNonMatingViolations = Number(dimpleAudit?.nonMatingViolations || 0);
  const dimpleNonSubflushViolations = Number(dimpleAudit?.nonSubflushViolations || 0);
  const dimpleClearanceViolations = Number(dimpleAudit?.clearanceViolations || 0);
  const dimpleViolationCount = dimpleNonMatingViolations + dimpleNonSubflushViolations + dimpleClearanceViolations;
  if (dimpleAudit && Array.isArray(dimpleAudit.reasons) && dimpleAudit.reasons.length) {
    for (let i = 0; i < dimpleAudit.reasons.length; i++) reasons.push(dimpleAudit.reasons[i]);
  }

  const printable =
    horizontalBraceCount === 0 &&
    totalShallowBranchAndTrunk === 0 &&
    orphanStrutCount === 0 &&
    maxBranchFanout <= maxAllowedFanout &&
    invalidBladeCount === 0 &&
    unbracedVerticalFenceCount === 0 &&
    dimpleViolationCount === 0;

  return {
    minBraceAngleDeg: Number(minBraceAngleDeg.toFixed(1)),
    horizontalBraceCount,
    crossBayBraceCount,
    minBranchAngleDeg: Number(Math.min(minBranchAngleDeg, minTrunkAngleDeg).toFixed(1)),
    shallowBranchCount: totalShallowBranchAndTrunk,
    minTrunkAngleDeg: Number(minTrunkAngleDeg.toFixed(1)),
    shallowTrunkCount,
    orphanStrutCount,
    orphanTrunkCount,
    danglingStubCount,
    maxBranchFanout,
    windowTieCount: windowTies.length,
    shallowWindowTieCount,
    invalidBladeCount,
    unbracedVerticalFenceCount,
    dimpleNonMatingViolations,
    dimpleNonSubflushViolations,
    dimpleClearanceViolations,
    dimpleViolationCount,
    printable,
    reasons,
  };
}

/**
 * Cluster raft anchors into non-overlapping islands using connected-components union-find.
 * Any two anchors within `mergeDistMm` (at least 2 * raftMarginMm + 2.5 mm) belong to the same
 * raft island, preventing slivers or near-touching raft edges (< 1.5 mm apart).
 */
export function clusterRaftAnchors(anchors, clusterRadiusMm = 18.0, raftMarginMm = 3.0) {
  const n = anchors.length;
  if (n === 0) return [];
  const mergeDist = Math.max(clusterRadiusMm * 0.75, 2.0 * raftMarginMm + 3.0);
  const parent = new Int32Array(n);
  for (let i = 0; i < n; i++) parent[i] = i;
  const find = (i) => { while (parent[i] !== i) { parent[i] = parent[parent[i]]; i = parent[i]; } return i; };
  const union = (a, b) => { const ra = find(a), rb = find(b); if (ra !== rb) parent[rb] = ra; };

  for (let i = 0; i < n; i++) {
    for (let j = i + 1; j < n; j++) {
      if (Math.hypot(anchors[i].x - anchors[j].x, anchors[i].y - anchors[j].y) <= mergeDist) {
        union(i, j);
      }
    }
  }

  const groups = new Map();
  for (let i = 0; i < n; i++) {
    const r = find(i);
    let g = groups.get(r);
    if (!g) { g = { cx: 0, cy: 0, pts: [] }; groups.set(r, g); }
    g.pts.push(anchors[i]);
    g.cx += anchors[i].x;
    g.cy += anchors[i].y;
  }
  const islands = [];
  for (const g of groups.values()) {
    g.cx /= g.pts.length;
    g.cy /= g.pts.length;
    islands.push(g);
  }
  return islands;
}
