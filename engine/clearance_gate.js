// clearance_gate.js - Phase 3a Fast Browser Clearance & Collision Gate (g15fast style)
// Zero-dependency typed-array ES module runnable in Browser Web Workers and Node.
// Checks No-Touch violations, trunk-to-part clearance, N-1 trunk redundancy, plate bounds, and watertightness.

import {
  CLASS_NO_TOUCH,
  DEFAULT_SUPPORT_OPTIONS,
  buildPartSpatialGrid,
  pointMinDistToGrid,
  segmentClearanceCheck,
} from "./support_generator.js";
import { analyzeSupportPrintability } from "./support_printability.js";
import { createVec3Table, createEdgeCounter } from "./fast_hash.js";

const now = () => (typeof performance !== "undefined" ? performance.now() : Date.now());

// Fast exact watertightness & consistent-orientation check on a flat triangle-soup Float32Array.
// Quantizes vertices to 1e-4 mm and counts signed directed half-edges (u -> v adds +1, v -> u adds -1).
// A closed, outward-oriented solid has net balance 0 on every edge (0 open boundary edges).
function checkMeshWatertightAndBounds(positions, pb) {
  const nTris = Math.floor(positions.length / 9);
  let outOfBoundsCount = 0;
  let belowPlateCount = 0;
  let nonFiniteCount = 0;
  let degenerateNormalCount = 0;

  const qScale = 2000; // 0.0005 mm quantization
  const vTab = createVec3Table(Math.max(64, Math.floor(nTris * 0.6)));
  const eCnt = createEdgeCounter(Math.max(64, Math.floor(nTris * 1.6)));
  const getVid = (x, y, z) => vTab.getOrAdd(Math.round(x * qScale), Math.round(y * qScale), Math.round(z * qScale));
  const addHalfEdge = (a, b) => eCnt.add(a, b);

  const eps = 1e-2;
  for (let t = 0; t < nTris; t++) {
    const o = t * 9;
    const ax = positions[o], ay = positions[o + 1], az = positions[o + 2];
    const bx = positions[o + 3], by = positions[o + 4], bz = positions[o + 5];
    const cx = positions[o + 6], cy = positions[o + 7], cz = positions[o + 8];

    if (
      !Number.isFinite(ax) || !Number.isFinite(ay) || !Number.isFinite(az) ||
      !Number.isFinite(bx) || !Number.isFinite(by) || !Number.isFinite(bz) ||
      !Number.isFinite(cx) || !Number.isFinite(cy) || !Number.isFinite(cz)
    ) {
      nonFiniteCount++;
      continue;
    }

    // Bounds & Z >= 0 check
    const minX = Math.min(ax, bx, cx), maxX = Math.max(ax, bx, cx);
    const minY = Math.min(ay, by, cy), maxY = Math.max(ay, by, cy);
    const minZ = Math.min(az, bz, cz);
    if (minX < pb.minX - eps || maxX > pb.maxX + eps || minY < pb.minY - eps || maxY > pb.maxY + eps) {
      outOfBoundsCount++;
    }
    if (minZ < -eps) belowPlateCount++;

    // Normal check
    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const vx = cx - ax, vy = cy - ay, vz = cz - az;
    const nx = uy * vz - uz * vy;
    const ny = uz * vx - ux * vz;
    const nz = ux * vy - uy * vx;
    if (nx * nx + ny * ny + nz * nz < 1e-16) {
      degenerateNormalCount++;
    }

    const va = getVid(ax, ay, az);
    const vb = getVid(bx, by, bz);
    const vc = getVid(cx, cy, cz);
    addHalfEdge(va, vb);
    addHalfEdge(vb, vc);
    addHalfEdge(vc, va);
  }

  return {
    supportTriCount: nTris,
    outOfBoundsCount,
    belowPlateCount,
    nonFiniteCount,
    degenerateNormalCount,
    openBoundaryEdges: eCnt.openCount,
    watertight: eCnt.openCount === 0 && nonFiniteCount === 0,
  };
}

/**
 * Run fast browser clearance, No-Touch, N-1 redundancy, plate bounds, and watertightness gate.
 *
 * @param {Float32Array | { positions?: Float32Array, verts?: Float32Array, tags?: Uint8Array }} partMesh
 * @param {object} supportResult Output of generateSupports()
 * @param {object} [userOptions]
 */
export function runClearanceGate(partMesh, supportResult, userOptions = {}) {
  const t0 = now();
  const positions = partMesh instanceof Float32Array ? partMesh : (partMesh.positions || partMesh.verts);
  const tags = userOptions.tags || (partMesh instanceof Float32Array ? null : (partMesh.tags || null));

  const minClearanceMm = userOptions.minClearanceMm ?? 0.50;
  const hardCollisionMm = userOptions.hardCollisionMm ?? 0.15;
  const noTouchClearanceMm = userOptions.noTouchClearanceMm ?? 0.60;
  const pb = {
    ...DEFAULT_SUPPORT_OPTIONS.plateBounds,
    ...(supportResult.options ? supportResult.options.plateBounds : {}),
    ...(userOptions.plateBounds || {}),
  };

  const grid = userOptions._grid || buildPartSpatialGrid(positions, tags, 3.0);
  const issues = [];

  // ------------------------------------------------------------------ 1. No-Touch Violation Check
  let noTouchViolations = 0;
  let hasNoTouchFaces = false;
  if (tags) {
    for (let i = 0; i < tags.length; i++) {
      if (tags[i] === CLASS_NO_TOUCH) { hasNoTouchFaces = true; break; }
    }
  }

  const tips = supportResult.tips || [];
  const trunks = supportResult.trunks || [];
  const branches = supportResult.branches || [];
  const braces = supportResult.braces || [];
  const blades = supportResult.blades || [];
  const windowTies = supportResult.windowTies || [];
  const rafts = supportResult.rafts || [];

  if (hasNoTouchFaces) {
    for (let i = 0; i < tips.length; i++) {
      const tp = tips[i];
      if (tp.tag === CLASS_NO_TOUCH) {
        noTouchViolations++;
        issues.push({ check: "no_touch", severity: "STOP", kind: "tip", id: tp.id, coords: [tp.x, tp.y, tp.z], detail: "Tip placed on No-Touch face" });
        continue;
      }
      const d = pointMinDistToGrid(grid, tp.x, tp.y, tp.z, 0.35, CLASS_NO_TOUCH);
      if (d < 0.25) {
        noTouchViolations++;
        issues.push({ check: "no_touch", severity: "STOP", kind: "tip", id: tp.id, coords: [tp.x, tp.y, tp.z], detail: "Tip within 0.25 mm of No-Touch face" });
      }
    }

    for (let i = 0; i < blades.length; i++) {
      const bl = blades[i];
      const chk = segmentClearanceCheck(grid, bl.x0, bl.y0, bl.z0, bl.x1, bl.y1, bl.z1, 0, 0.25, 0, 0, 0, true);
      if (chk.noTouchDist < 0.25) {
        noTouchViolations++;
        issues.push({ check: "no_touch", severity: "STOP", kind: "blade", id: i, coords: [bl.x0, bl.y0, bl.z0], detail: "Blade touches No-Touch face" });
      }
    }

    for (let i = 0; i < windowTies.length; i++) {
      const wt = windowTies[i];
      const d0 = pointMinDistToGrid(grid, wt.x0, wt.y0, wt.z0, 0.35, CLASS_NO_TOUCH);
      const d1 = pointMinDistToGrid(grid, wt.x1, wt.y1, wt.z1, 0.35, CLASS_NO_TOUCH);
      if (d0 < 0.25 || d1 < 0.25) {
        noTouchViolations++;
        issues.push({ check: "no_touch", severity: "STOP", kind: "window_tie", id: wt.id, coords: [wt.midX, wt.midY, wt.midZ], detail: "Window tie touches No-Touch face" });
      }
    }

    for (let i = 0; i < trunks.length; i++) {
      const tr = trunks[i];
      const r = (tr.diameterMm || 2.0) * 0.5;
      for (let s = 0; s < tr.segments.length; s++) {
        const sg = tr.segments[s];
        const chk = segmentClearanceCheck(grid, sg.x0, sg.y0, sg.z0, sg.x1, sg.y1, sg.z1, -999, noTouchClearanceMm, r, 0, 0, true);
        if (!chk.ok && chk.noTouchDist < noTouchClearanceMm) {
          noTouchViolations++;
          issues.push({ check: "no_touch", severity: "STOP", kind: "trunk", id: tr.id, coords: chk.hitPt || [sg.x0, sg.y0, sg.z0], detail: "Trunk violates No-Touch clearance" });
        }
      }
    }
  }

  const noTouchStatus = noTouchViolations === 0 ? "PASS" : "STOP";

  // ------------------------------------------------------------------ 2. Trunk-to-Part Clearance Check
  let clearanceCollisions = 0;
  let clearanceNearMisses = 0;
  let minObservedClearanceMm = Infinity;

  function evalStrutClearance(kind, id, x0, y0, z0, x1, y1, z1, r, excStart, excEnd) {
    const chk = segmentClearanceCheck(grid, x0, y0, z0, x1, y1, z1, minClearanceMm, 0, r, excStart, excEnd, true);
    if (chk.minDist < minObservedClearanceMm) minObservedClearanceMm = chk.minDist;
    if (!chk.ok) {
      if (chk.minDist < hardCollisionMm) {
        clearanceCollisions++;
        if (issues.length < 64) {
          issues.push({
            check: "clearance",
            severity: "STOP",
            kind,
            id,
            coords: chk.hitPt || [x0, y0, z0],
            distanceMm: Number(chk.minDist.toFixed(3)),
            detail: kind + " collides with part body",
          });
        }
      } else {
        clearanceNearMisses++;
        if (issues.length < 64) {
          issues.push({
            check: "clearance",
            severity: "WARN",
            kind,
            id,
            coords: chk.hitPt || [x0, y0, z0],
            distanceMm: Number(chk.minDist.toFixed(3)),
            detail: kind + " below " + minClearanceMm.toFixed(2) + " mm clearance",
          });
        }
      }
    }
  }

  for (let i = 0; i < trunks.length; i++) {
    const tr = trunks[i];
    const r = (tr.diameterMm || 2.0) * 0.5;
    for (let s = 0; s < tr.segments.length; s++) {
      const sg = tr.segments[s];
      evalStrutClearance("trunk", tr.id, sg.x0, sg.y0, sg.z0, sg.x1, sg.y1, sg.z1, r, 0, 0);
    }
  }

  for (let i = 0; i < branches.length; i++) {
    const br = branches[i];
    const r = Math.max(br.r0 || 0.6, br.r1 || 0.5);
    evalStrutClearance("branch", br.id, br.x0, br.y0, br.z0, br.x1, br.y1, br.z1, r, 0, 1.8);
  }

  for (let i = 0; i < braces.length; i++) {
    const br = braces[i];
    const r = (br.diameterMm || 1.0) * 0.5;
    evalStrutClearance("brace", br.id, br.x0, br.y0, br.z0, br.x1, br.y1, br.z1, r, 0, 0);
  }

  for (let i = 0; i < windowTies.length; i++) {
    const wt = windowTies[i];
    const r = (wt.diameterMm || 0.9) * 0.5;
    evalStrutClearance("window_tie", wt.id, wt.x0, wt.y0, wt.z0, wt.x1, wt.y1, wt.z1, r, 1.8, 1.8);
  }

  for (let i = 0; i < rafts.length; i++) {
    const rf = rafts[i];
    for (let k = 0; k < rf.hull.length; k++) {
      const [hx, hy] = rf.hull[k];
      const d = pointMinDistToGrid(grid, hx, hy, rf.zTop, minClearanceMm + 0.5, -1);
      if (d < minObservedClearanceMm) minObservedClearanceMm = d;
      if (d < hardCollisionMm) {
        clearanceCollisions++;
        issues.push({ check: "clearance", severity: "STOP", kind: "raft", id: rf.id, coords: [hx, hy, rf.zTop], distanceMm: Number(d.toFixed(3)), detail: "Raft collides with part" });
      }
    }
  }

  const clearanceStatus = clearanceCollisions > 0 ? "STOP" : (clearanceNearMisses > 0 ? "WARN" : "PASS");

  // ------------------------------------------------------------------ 3. N-1 Trunk Redundancy Check
  // Simulate dropping each individual trunk one at a time and check which tips retain a live root path.
  const spofTips = [];
  let minPairRootSepMm = Infinity;

  if (tips.length > 0 && trunks.length > 0) {
    // Map trunkId -> rootId
    const trunkRoot = new Map();
    for (let i = 0; i < trunks.length; i++) trunkRoot.set(trunks[i].id, trunks[i].rootId);

    for (let ti = 0; ti < tips.length; ti++) {
      const tp = tips[ti];
      const uniqueRoots = new Set();
      for (let k = 0; k < tp.trunkIds.length; k++) {
        const rid = trunkRoot.get(tp.trunkIds[k]);
        if (rid !== undefined) uniqueRoots.add(rid);
      }
      if (uniqueRoots.size < 2) {
        spofTips.push({ tipId: tp.id, coords: [tp.x, tp.y, tp.z], rootCount: uniqueRoots.size });
      } else {
        const rArr = Array.from(uniqueRoots);
        for (let a = 0; a < rArr.length; a++) {
          for (let b = a + 1; b < rArr.length; b++) {
            const ra = supportResult.roots[rArr[a]];
            const rb = supportResult.roots[rArr[b]];
            if (ra && rb) {
              const sep = Math.hypot(ra.x - rb.x, ra.y - rb.y);
              if (sep < minPairRootSepMm) minPairRootSepMm = sep;
            }
          }
        }
      }
    }
  }

  const spofTipCount = spofTips.length;
  const redundancyCoveragePct = tips.length > 0
    ? Number((((tips.length - spofTipCount) / tips.length) * 100).toFixed(1))
    : 100.0;

  let redundancyStatus = "PASS";
  if (tips.length > 0) {
    if (redundancyCoveragePct < 70) redundancyStatus = "STOP";
    else if (redundancyCoveragePct < 90) redundancyStatus = "WARN";
  }
  if (spofTipCount > 0 && issues.length < 64) {
    issues.push({
      check: "redundancy",
      severity: redundancyStatus === "STOP" ? "STOP" : "WARN",
      kind: "spof_cluster",
      count: spofTipCount,
      coords: spofTips[0].coords,
      detail: spofTipCount + " tip(s) lack a second independent root under N-1 trunk loss",
    });
  }

  // ------------------------------------------------------------------ 4. Plate Bounds & Watertightness
  const meshCheck = checkMeshWatertightAndBounds(supportResult.positions || new Float32Array(0), pb);
  const plateWatertightStatus =
    meshCheck.outOfBoundsCount > 0 || meshCheck.belowPlateCount > 0 || meshCheck.nonFiniteCount > 0 || !meshCheck.watertight
      ? "STOP"
      : (meshCheck.degenerateNormalCount > 0 ? "WARN" : "PASS");

  if (plateWatertightStatus !== "PASS") {
    issues.push({
      check: "plate_watertight",
      severity: plateWatertightStatus,
      kind: "mesh",
      detail:
        "oob=" + meshCheck.outOfBoundsCount +
        " belowZ=" + meshCheck.belowPlateCount +
        " openEdges=" + meshCheck.openBoundaryEdges +
        " nonFinite=" + meshCheck.nonFiniteCount,
    });
  }

  // ------------------------------------------------------------------ 5. Support Printability Check (>= 45 deg braces/branches, 0 orphans, <= 4 fan-out)
  const printability = analyzeSupportPrintability(supportResult, {
    minAngleDeg: userOptions.minPrintableAngleDeg ?? 45.0,
    maxBranchFanout: userOptions.maxBranchFanout ?? 4,
  });
  let printabilityStatus = "PASS";
  if (
    printability.horizontalBraceCount > 0 ||
    printability.shallowBranchCount > 0 ||
    printability.orphanStrutCount > 0 ||
    printability.invalidBladeCount > 0 ||
    printability.unbracedVerticalFenceCount > 0 ||
    printability.dimpleViolationCount > 0
  ) {
    printabilityStatus = "STOP";
  } else if (printability.maxBranchFanout > (userOptions.maxBranchFanout ?? 4)) {
    printabilityStatus = "STOP";
  }
  if (printabilityStatus !== "PASS") {
    issues.push({
      check: "printability",
      severity: printabilityStatus,
      kind: "printability",
      detail: printability.reasons.join("; "),
    });
  }

  const checks = [
    {
      id: "printability",
      label: "Support printability",
      status: printabilityStatus,
      detail:
        printabilityStatus === "PASS"
          ? "Braces >= 45 deg (min " + printability.minBraceAngleDeg.toFixed(1) + " deg), branches >= 45 deg (min " + printability.minBranchAngleDeg.toFixed(1) + " deg), 0 orphans, max fan-out " + printability.maxBranchFanout
          : printability.reasons.join("; "),
    },
    {
      id: "no_touch",
      label: "No-Touch zones",
      status: noTouchStatus,
      detail: noTouchViolations === 0 ? "0 No-Touch violations" : noTouchViolations + " No-Touch violation(s)",
    },
    {
      id: "clearance",
      label: "Trunk-to-part clearance",
      status: clearanceStatus,
      detail:
        clearanceCollisions + " collision(s), " +
        clearanceNearMisses + " near-miss(es), min=" +
        (Number.isFinite(minObservedClearanceMm) ? minObservedClearanceMm.toFixed(2) + " mm" : "n/a"),
    },
    {
      id: "redundancy",
      label: "N-1 trunk redundancy",
      status: redundancyStatus,
      detail: redundancyCoveragePct.toFixed(1) + "% multi-root coverage (" + spofTipCount + " SPOF tip(s))",
    },
    {
      id: "plate_watertight",
      label: "Plate bounds & watertightness",
      status: plateWatertightStatus,
      detail:
        (meshCheck.watertight ? "Watertight" : meshCheck.openBoundaryEdges + " open edge(s)") +
        ", " + meshCheck.outOfBoundsCount + " out-of-bounds, " + meshCheck.belowPlateCount + " below Z=0",
    },
  ];

  const finalFloating = supportResult?.islandClosureReport?.finalFloatingIslands;
  const floatingIslandCount = Array.isArray(finalFloating) ? finalFloating.length : 0;
  if (Array.isArray(finalFloating)) {
    const floatingIslandStatus = floatingIslandCount === 0 ? "PASS" : "STOP";
    if (floatingIslandStatus !== "PASS") {
      issues.push({
        check: "floating_islands",
        severity: "STOP",
        kind: "floating_islands",
        detail: floatingIslandCount + " unresolved floating island(s)",
      });
    }
    checks.push({
      id: "floating_islands",
      label: "Floating islands",
      status: floatingIslandStatus,
      detail: floatingIslandCount === 0 ? "0 floating islands" : floatingIslandCount + " unresolved floating island(s)",
    });
  }

  let verdict = "PASS";
  for (let i = 0; i < checks.length; i++) {
    if (checks[i].status === "STOP") { verdict = "STOP"; break; }
    if (checks[i].status === "WARN") verdict = "WARN";
  }

  const runtimeMs = Number((now() - t0).toFixed(1));

  return {
    verdict,
    checks,
    issues,
    metrics: {
      noTouchViolations,
      clearanceCollisions,
      clearanceNearMisses,
      minObservedClearanceMm: Number.isFinite(minObservedClearanceMm) ? Number(minObservedClearanceMm.toFixed(3)) : null,
      redundancyCoveragePct,
      spofTipCount,
      minPairRootSepMm: Number.isFinite(minPairRootSepMm) ? Number(minPairRootSepMm.toFixed(2)) : null,
      ...meshCheck,
      minBraceAngleDeg: printability.minBraceAngleDeg,
      horizontalBraceCount: printability.horizontalBraceCount,
      minBranchAngleDeg: printability.minBranchAngleDeg,
      shallowBranchCount: printability.shallowBranchCount,
      minTrunkAngleDeg: printability.minTrunkAngleDeg,
      orphanStrutCount: printability.orphanStrutCount,
      maxBranchFanout: printability.maxBranchFanout,
      invalidBladeCount: printability.invalidBladeCount || 0,
      unbracedVerticalFenceCount: printability.unbracedVerticalFenceCount || 0,
      dimpleViolationCount: printability.dimpleViolationCount || 0,
      bladeCount: (supportResult.blades || []).length,
      dimpleCount: (supportResult.dimples || []).length,
      floatingIslandCount,
      printable: printability.printable,
    },
    runtimeMs,
  };
}
