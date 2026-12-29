import { createVec3Table, nextPow2 } from "./fast_hash.js";
// notched_blade.js - Watertight notched blade support generator & auditor.
// Zero-dependency ES module (Browser Web Worker + Headless Node).
// Coordinates: printer frame (+X right, +Y back, Z up, Z = 0 build plate). Units: mm.
//
// Proven geometry recipe:
// - Thin contact crest (0.18-0.26 mm) embedded slightly into the part edge.
// - Short fracture neck (0.12-0.20 mm) 0.06-0.15 mm below the edge so break-off stays clean.
// - Periodic trapezoidal teeth with 45 deg V-notch crack-initiation flanks cutting down to
//   a continuous lower spine / rail (prevents rigid-beam warping and tearing).
// - Redundant >= 45 deg branching tree trunks feed the lower spine from below (no dense
//   vertical column fence). Direct raft connection only when the spine sits too close to Z=0.
// - Stiff geometric parts only; flexible parts stay tree-only to prevent warping on release.

import { trimTrunkToZ as __trimTrunkToZ } from "./support_printability.js";
import {
  TARGET_GEN_TAN,
  MAX_BRANCH_FANOUT,
  segmentElevationDeg,
  findSteepAttachmentOnTrunk,
} from "./support_printability.js";
import { pointInBay, segmentsCross2D, computePillarDiameterMm, createGlobalLattice } from "./pillar_bays.js";

const DEG = Math.PI / 180;
const BLADE_SEAM_OVERLAP_MM = 0.03; // overlap so crack-stop tooth cap and web do not share coplanar seam edges
export const BLADE_FEED_MIN_DEG = 47.0;   // shallowest allowed blade tree-feed branch
export const BLADE_FEED_MAX_DEG = 80.0;   // steepest allowed blade tree-feed branch
export const BLADE_FEED_VERTICAL_DEG = 82.0; // >= this elevation counts as a vertical direct post (audit failure)
const BLADE_FEED_TARGET_DEG = 58.0;
export const CLASS_NO_TOUCH_VAL = 1;
export const CLASS_AESTHETIC_VAL = 2;

export const DEFAULT_BLADE_OPTIONS = Object.freeze({
  bladeMode: "auto",          // "auto" | "on" | "off"
  partType: "rigid",          // "rigid" | "flexible"
  enableDashedBlades: true,
  bladeMaxHeightMm: 14.0,
  bladeEdgeBandMm: 3.5,
  bladeMinRunLengthMm: 4.0,
  bladeMaxRunLengthMm: 48.0,
  bladeStraightRunMaxLengthMm: 140.0,
  bladeThicknessMm: 0.55,     // web thickness (0.40 gentle, 0.50-0.55 standard, 0.70 stiff)
  bladeContactWidthMm: 0.22,  // contact crest width along normal
  bladeContactEmbedMm: 0.05,  // embed into edge for watertight contact
  bladeNeckWidthMm: 0.16,     // fracture neck width
  bladeNeckOffsetMm: 0.10,    // neck distance below part edge
  bladeFlareAngleDeg: 43.0,   // flare angle from neck to web
  bladeToothWidthMm: 1.20,    // contact tooth length along edge
  bladeToothPitchMm: 2.40,    // center-to-center tooth pitch
  bladeNotchDepthMm: 1.20,    // V-notch relief depth below neck down to spine top
  bladeNotchFlankDeg: 45.0,   // trapezoidal crack-initiation flank angle
  bladeSpineHeightMm: 1.45,   // continuous lower spine/rail height below notches
  bladeSpineWidthMm: 0.72,    // lower spine base width for trunk landing
  bladeCrackStopRadiusMm: 0.20,     // R0.20 crack-stop through-hole (blades_b5.py)
  bladeCrackStopOffsetMm: 1.00,     // 1.0 mm inboard from low-Z end (blades_b5.py)
  bladeCrackStopNeckClearMm: 0.05,  // cs_c: solid ligament between hole top and fracture neck (blades_b5.py)
  bladeCrackStopTopMarginMm: 0.30,  // fallback ligament when no teeth are present
  bladeCrackStopSides: 12,          // watertight 12-gon through-hole tunnel
  bladeCurveCrackStopAngleDeg: 15.0,// bend/corner angle threshold for curve crack-stop holes
  bladeCurveCrackStopSpacingMm: 4.0,// min arc-length spacing between adjacent curve crack-stop holes
  bladeCrackStarterLenMm: 2.0,   // 2.0 mm crack-starter wedge along the contact (owner keycap design)
  bladeCrackStarterDeg: 18.0,    // 18 deg downward free-lip taper (blades_b5/v10.py)
  bladeFeedSpacingMm: 9.0,    // legacy spacing hint (spine feeds now use bladeSpineFeedMaxSpanMm)
  bladeSpineFeedMaxSpanMm: 5.0, // max span between bottom-spine feed anchors, anchors at both ends
  bladeMinTreeHeightMm: 2.4,  // min spineBottomZ - raftZTop to feed via >= 45 deg branches
  bladeMaxLineForceNPerMm: 1.0,
  bladeSelfSupportFilter: true,
  bladeSelfSupportEdgeSlopeDeg: 56.0,
  bladeSelfSupportFaceNz: 0.707,
});

export function resolveBladeOptions(opts = {}) {
  return {
    ...DEFAULT_BLADE_OPTIONS,
    ...opts,
  };
}

export function shouldEnableNotchedBlades(opts = {}) {
  const o = resolveBladeOptions(opts);
  if (o.enableDashedBlades === false) return false;
  if (o.bladeMode === "off") return false;
  if (o.partType === "flexible" && o.bladeMode !== "on") return false;
  if (o.partType === "flexible" && !o.allowFlexibleBlades) return false;
  return true;
}

function signedVolume6(ax, ay, az, bx, by, bz, cx, cy, cz) {
  return ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
}

// Append a closed, watertight, strictly outward-wound hexahedron / tapered prism.
// bot: 4 points [p0, p1, p2, p3] forming a CCW ring when viewed from +Z (or bottom loop).
// top: 4 points [q0, q1, q2, q3] corresponding to bot.
function pushOrientedPrism(mb, bot, top) {
  const tris = [
    // Bottom face
    [bot[0], bot[2], bot[1]],
    [bot[0], bot[3], bot[2]],
    // Top face
    [top[0], top[1], top[2]],
    [top[0], top[2], top[3]],
  ];
  for (let i = 0; i < 4; i++) {
    const j = (i + 1) % 4;
    tris.push([bot[i], bot[j], top[j]]);
    tris.push([bot[i], top[j], top[i]]);
  }
  let vol6 = 0;
  for (let i = 0; i < tris.length; i++) {
    const [a, b, c] = tris[i];
    vol6 += signedVolume6(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  }
  const flip = vol6 < 0;
  for (let i = 0; i < tris.length; i++) {
    const [a, b, c] = tris[i];
    if (flip) mb.addTri(a[0], a[1], a[2], c[0], c[1], c[2], b[0], b[1], b[2]);
    else mb.addTri(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  }
}

// Append a watertight multi-section closed loft (exact ring vertex sharing, start/end caps, outward normals).
// sections: array of length M >= 2, each section is array of 4 [x,y,z] vertices in consistent loop order.
function pushWatertightLoft4(mb, sections) {
  const m = sections.length;
  if (m < 2) return;
  const tris = [];
  // Start cap (section 0)
  const s0 = sections[0];
  tris.push([s0[0], s0[2], s0[1]]);
  tris.push([s0[0], s0[3], s0[2]]);
  // End cap (section m - 1)
  const sm = sections[m - 1];
  tris.push([sm[0], sm[1], sm[2]]);
  tris.push([sm[0], sm[2], sm[3]]);
  // Side quads between adjacent sections
  for (let k = 0; k < m - 1; k++) {
    const A = sections[k];
    const B = sections[k + 1];
    for (let i = 0; i < 4; i++) {
      const j = (i + 1) % 4;
      tris.push([A[i], A[j], B[j]]);
      tris.push([A[i], B[j], B[i]]);
    }
  }
  let vol6 = 0;
  for (let i = 0; i < tris.length; i++) {
    const [a, b, c] = tris[i];
    vol6 += signedVolume6(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  }
  const flip = vol6 < 0;
  for (let i = 0; i < tris.length; i++) {
    const [a, b, c] = tris[i];
    if (flip) mb.addTri(a[0], a[1], a[2], c[0], c[1], c[2], b[0], b[1], b[2]);
    else mb.addTri(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  }
}


// Emit a watertight extruded spine panel with a real circular through-hole (crack-stop hole).
// Outer boundary is a closed 4-vertex quad [p0..p3] in local (s, z) mapped along tangent (tx, ty)
// and centered at (ox, oy) across thickness [-halfBotW..+halfBotW] at bottom and [-halfTopW..+halfTopW] at top.
function emitSpinePanelWithHole(mb, sA, sB, zBotA, zBotB, zTopA, zTopB, originX, originY, tx, ty, nx, ny, halfBotW, halfTopW, holeS, holeZ, holeR, holeSides = 12) {
  const nSides = Math.max(8, Math.min(20, Math.round(holeSides)));
  // Compute interpolated half-width at height z
  const widthAt = (s, z) => {
    const fS = Math.max(0, Math.min(1, (s - sA) / Math.max(1e-6, sB - sA)));
    const zb = zBotA + (zBotB - zBotA) * fS;
    const zt = zTopA + (zTopB - zTopA) * fS;
    const fZ = Math.max(0, Math.min(1, (z - zb) / Math.max(1e-6, zt - zb)));
    return halfBotW + (halfTopW - halfBotW) * fZ;
  };
  const pt3 = (s, z, sideSign) => {
    const hw = widthAt(s, z) * sideSign;
    return [originX + tx * s + nx * hw, originY + ty * s + ny * hw, z];
  };

  // Outer quad corners CCW in (s, z) plane: BL -> BR -> TR -> TL
  const outer2D = [
    [sA, zBotA],
    [sB, zBotB],
    [sB, zTopB],
    [sA, zTopA],
  ];
  // Hole ring in (s, z) plane (angle 0 = +s, going CCW; we connect outer[k] to nearest hole vertex cleanly)
  const hole2D = [];
  for (let i = 0; i < nSides; i++) {
    const ang = (i * 2 * Math.PI) / nSides;
    hole2D.push([holeS + holeR * Math.cos(ang), holeZ + holeR * Math.sin(ang)]);
  }

  // Build exact radial-fan strip between outer quad and hole ring:
  // Partition hole ring angles into 4 quadrants matching the 4 outer corners cleanly -> guaranteed non-overlapping!
  // Simply pick for each outer edge [outer2D[e], outer2D[e+1]] the hole vertices in that quadrant:
  const annulusTris2D = [];
  const cornerOfAngle = (ang) => {
    if (ang >= -Math.PI * 0.75 && ang < -Math.PI * 0.25) return 0;
    if (ang >= -Math.PI * 0.25 && ang < Math.PI * 0.25) return 1;
    if (ang >= Math.PI * 0.25 && ang < Math.PI * 0.75) return 2;
    return 3;
  };
  // Exact 4-quadrant star-shaped triangulation around convex hole (outer edges stay EXACTLY 4 edges: 0-1, 1-2, 2-3, 3-0!)
  // Assign each hole vertex to the outer edge it faces: 0=bottom(0->1), 1=right(1->2), 2=top(2->3), 3=left(3->0)
  const edgePts = [[], [], [], []];
  for (let i = 0; i < nSides; i++) {
    const ang = Math.atan2(hole2D[i][1] - holeZ, hole2D[i][0] - holeS);
    edgePts[cornerOfAngle(ang)].push(i);
  }
  // Fallback guard if any quadrant ended up empty
  const nonEmpty = edgePts.every((arr) => arr.length > 0);
  if (!nonEmpty) {
    // Simple 4-point diamond fallback if holeSides is unusual
    void annulusTris2D;
    pushWatertightLoft4(mb, [
      [pt3(sA, zBotA, -1), pt3(sA, zBotA, 1), pt3(sA, zTopA, 1), pt3(sA, zTopA, -1)],
      [pt3(sB, zBotB, -1), pt3(sB, zBotB, 1), pt3(sB, zTopB, 1), pt3(sB, zTopB, -1)],
    ]);
    return false;
  }
  // Sort each edge's hole vertices CCW along the hole boundary (matching outer edge direction)
  for (let e = 0; e < 4; e++) {
    const a = outer2D[e], b = outer2D[(e + 1) % 4];
    const edx = b[0] - a[0], edy = b[1] - a[1];
    edgePts[e].sort((i, j) => {
      const pi = hole2D[i][0] * edx + hole2D[i][1] * edy;
      const pj = hole2D[j][0] * edx + hole2D[j][1] * edy;
      return pi - pj;
    });
  }
  // Collect CCW annulus triangles:
  // For each edge e (from corner c0 = outer2D[e] to c1 = outer2D[(e+1)%4]):
  //   - Bridge consecutive hole vertices edgePts[e][m] -> edgePts[e][m+1] to corner c0 (fan)
  //   - Close final triangle (c0, c1, edgePts[e][last])
  //   - Connect corner c1 across to the first hole vertex of edge (e+1)%4: (c1, edgePts[e+1][0], edgePts[e][last])
  for (let e = 0; e < 4; e++) {
    const c0 = outer2D[e];
    const c1 = outer2D[(e + 1) % 4];
    const list = edgePts[e];
    const nxtFirst = edgePts[(e + 1) % 4][0];
    for (let m = 0; m < list.length - 1; m++) {
      annulusTris2D.push([c0, hole2D[list[m + 1]], hole2D[list[m]]]);
    }
    const lastH = hole2D[list[list.length - 1]];
    annulusTris2D.push([c0, c1, lastH]);
    annulusTris2D.push([c1, hole2D[nxtFirst], lastH]);
  }

  // Emit ALL triangles of this closed solid:
  //   Front face (+1 normal), Back face (-1 normal), Outer 4 perimeter walls, Inner N-gon hole tunnel!
  const tris = [];
  // +1 side face (oriented along +n)
  for (let i = 0; i < annulusTris2D.length; i++) {
    const [p0, p1, p2] = annulusTris2D[i];
    tris.push([pt3(p0[0], p0[1], 1), pt3(p1[0], p1[1], 1), pt3(p2[0], p2[1], 1)]);
  }
  // -1 side face (reversed winding so every half-edge orientation matches outward!)
  for (let i = 0; i < annulusTris2D.length; i++) {
    const [p0, p1, p2] = annulusTris2D[i];
    tris.push([pt3(p0[0], p0[1], -1), pt3(p2[0], p2[1], -1), pt3(p1[0], p1[1], -1)]);
  }
  // Outer 4 perimeter walls: connect outer2D[e] -> outer2D[e+1] between -1 and +1 sides
  for (let e = 0; e < 4; e++) {
    const a = outer2D[e], b = outer2D[(e + 1) % 4];
    const aP = pt3(a[0], a[1], 1), bP = pt3(b[0], b[1], 1);
    const aM = pt3(a[0], a[1], -1), bM = pt3(b[0], b[1], -1);
    tris.push([aP, aM, bM]);
    tris.push([aP, bM, bP]);
  }
  // Inner circular through-hole tunnel: connect hole2D[i] -> hole2D[i+1] (cancels BOTH +1 and -1 face hole edges!)
  for (let i = 0; i < nSides; i++) {
    const j = (i + 1) % nSides;
    const hA = hole2D[i], hB = hole2D[j];
    const aP = pt3(hA[0], hA[1], 1), bP = pt3(hB[0], hB[1], 1);
    const aM = pt3(hA[0], hA[1], -1), bM = pt3(hB[0], hB[1], -1);
    // In annulusTris2D on +1 side, hole edge runs hB -> hA (clockwise around hole).
    // So tunnel wall uses hA -> hB on +1 side, and hB -> hA on -1 side!
    tris.push([aP, bP, bM]);
    tris.push([aP, bM, aM]);
  }

  // Verify outward orientation via signed volume
  let vol6 = 0;
  for (let i = 0; i < tris.length; i++) {
    const [a, b, c] = tris[i];
    vol6 += signedVolume6(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  }
  const flip = vol6 < 0;
  for (let i = 0; i < tris.length; i++) {
    const [a, b, c] = tris[i];
    if (flip) mb.addTri(a[0], a[1], a[2], c[0], c[1], c[2], b[0], b[1], b[2]);
    else mb.addTri(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  }
  return true;
}

// Emit a watertight trapezoidal tooth web panel with a real circular crack-stop through-hole
// positioned directly below the fracture neck (matching blades_b5.py: zn - cs_c - cs_r).
function emitToothWebWithHole(mb, originX, originY, tx, ty, nx, ny, sBotA, sBotB, sTopA, sTopB, zBase, zFlare, zNeck, twHalf, nwHalf, holeS, holeZ, holeR, holeSides = 12) {
  const nSides = Math.max(8, Math.min(20, Math.round(holeSides)));
  const widthAt = (z) => {
    if (z <= zFlare) return twHalf;
    const f = Math.max(0, Math.min(1, (z - zFlare) / Math.max(1e-6, zNeck - zFlare)));
    return twHalf + (nwHalf - twHalf) * f;
  };
  const pt3 = (sLoc, z, sideSign) => {
    const hw = widthAt(z) * sideSign;
    return [originX + tx * sLoc + nx * hw, originY + ty * sLoc + ny * hw, z];
  };
  // Exact 6-vertex convex tooth silhouette matching neighboring notched teeth:
  // vertical web walls [zBase..zFlare], then crisp 43 deg flare/bevel [zFlare..zNeck].
  const outer2D = [
    [sBotA, zBase],
    [sBotB, zBase],
    [sBotB, zFlare],
    [sTopB, zNeck],
    [sTopA, zNeck],
    [sBotA, zFlare],
  ];
  const nOut = outer2D.length;
  const hole2D = [];
  for (let i = 0; i < nSides; i++) {
    const ang = (i * 2 * Math.PI) / nSides;
    hole2D.push([holeS + holeR * Math.cos(ang), holeZ + holeR * Math.sin(ang)]);
  }
  // Exact radial-order CCW strip between strictly convex outer polygon (6 verts) and circular hole (nSides verts)
  const normAng = (p) => {
    let a = Math.atan2(p[1] - holeZ, p[0] - holeS);
    if (a < 0) a += Math.PI * 2;
    return a;
  };
  const outAngs = outer2D.map((p, idx) => ({ p, idx, a: normAng(p) })).sort((u, v) => u.a - v.a);
  const holeAngs = hole2D.map((p, idx) => ({ p, idx, a: normAng(p) })).sort((u, v) => u.a - v.a);
  const outerSeq = outAngs.map((x) => x.p);
  const holeSeq = holeAngs.map((x) => x.p);
  // Two-pointer angular merge keeping both outer and hole loops closed with zero open edges!
  const annulusTris2D = [];
  let oi = 0, hi = 0;
  const oStart = 0, hStart = 0;
  const angleAhead = (aO, aH) => {
    // Advance whichever next vertex appears earlier in [0..2pi) order (unwrapped by pass)
    const nextO = oi < nOut ? outAngs[oi % nOut].a : outAngs[0].a + Math.PI * 2;
    const nextH = hi < nSides ? holeAngs[hi % nSides].a : holeAngs[0].a + Math.PI * 2;
    return nextO <= nextH ? "o" : "h";
    void aO; void aH;
  };
  // Build clean starting alignment using angularly closest hole vertex to outerSeq[0]
  const totalSteps = nOut + nSides;
  for (let step = 0; step < totalSteps; step++) {
    const oCur = outerSeq[oi % nOut];
    const hCur = holeSeq[hi % nSides];
    const pickO = oi < nOut && (hi >= nSides || angleAhead() === "o");
    if (pickO) {
      const oNxt = outerSeq[(oi + 1) % nOut];
      annulusTris2D.push([oCur, oNxt, hCur]);
      oi++;
    } else {
      const hNxt = holeSeq[(hi + 1) % nSides];
      annulusTris2D.push([oCur, hNxt, hCur]);
      hi++;
    }
  }
  void oStart; void hStart;

  const tris = [];
  for (let i = 0; i < annulusTris2D.length; i++) {
    const [p0, p1, p2] = annulusTris2D[i];
    tris.push([pt3(p0[0], p0[1], 1), pt3(p1[0], p1[1], 1), pt3(p2[0], p2[1], 1)]);
  }
  for (let i = 0; i < annulusTris2D.length; i++) {
    const [p0, p1, p2] = annulusTris2D[i];
    tris.push([pt3(p0[0], p0[1], -1), pt3(p2[0], p2[1], -1), pt3(p1[0], p1[1], -1)]);
  }
  for (let e = 0; e < nOut; e++) {
    const a = outerSeq[e], b = outerSeq[(e + 1) % nOut];
    const aP = pt3(a[0], a[1], 1), bP = pt3(b[0], b[1], 1);
    const aM = pt3(a[0], a[1], -1), bM = pt3(b[0], b[1], -1);
    tris.push([aP, aM, bM]);
    tris.push([aP, bM, bP]);
  }
  for (let i = 0; i < nSides; i++) {
    const j = (i + 1) % nSides;
    const hA = holeSeq[i], hB = holeSeq[j];
    const aP = pt3(hA[0], hA[1], 1), bP = pt3(hB[0], hB[1], 1);
    const aM = pt3(hA[0], hA[1], -1), bM = pt3(hB[0], hB[1], -1);
    tris.push([aP, bP, bM]);
    tris.push([aP, bM, aM]);
  }
  let vol6 = 0;
  for (let i = 0; i < tris.length; i++) {
    const [a, b, c] = tris[i];
    vol6 += signedVolume6(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  }
  const flip = vol6 < 0;
  for (let i = 0; i < tris.length; i++) {
    const [a, b, c] = tris[i];
    if (flip) mb.addTri(a[0], a[1], a[2], c[0], c[1], c[2], b[0], b[1], b[2]);
    else mb.addTri(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  }
  return true;
}

// Compute cumulative arc length and interpolated sample along a polyline.
function polylineMetrics(pts) {
  const s = [0];
  for (let i = 1; i < pts.length; i++) {
    s.push(s[i - 1] + Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y));
  }
  return s;
}

function samplePolyline(pts, sArr, targetS) {
  const total = sArr[sArr.length - 1];
  const s = Math.max(0, Math.min(total, targetS));
  let idx = 0;
  while (idx < sArr.length - 2 && sArr[idx + 1] < s) idx++;
  const segLen = Math.max(1e-6, sArr[idx + 1] - sArr[idx]);
  const t = Math.max(0, Math.min(1, (s - sArr[idx]) / segLen));
  const a = pts[idx], b = pts[idx + 1];
  const dx = b.x - a.x, dy = b.y - a.y;
  const d = Math.hypot(dx, dy) || 1;
  return {
    x: a.x + dx * t,
    y: a.y + dy * t,
    z: a.z + (b.z - a.z) * t,
    tx: dx / d,
    ty: dy / d,
    nx: -dy / d,
    ny: dx / d,
  };
}

// Simplify near-collinear interior points so blade contours stay smooth and free of jitter.
function simplifyRunPoints(pts, tolMm = 0.25) {
  if (pts.length <= 2) return pts.slice();
  const out = [pts[0]];
  for (let i = 1; i < pts.length - 1; i++) {
    const prev = out[out.length - 1];
    const cur = pts[i];
    const next = pts[i + 1];
    const dx = next.x - prev.x, dy = next.y - prev.y, dz = next.z - prev.z;
    const len = Math.hypot(dx, dy, dz);
    if (len < 1e-6) continue;
    const t = Math.max(0, Math.min(1, ((cur.x - prev.x) * dx + (cur.y - prev.y) * dy + (cur.z - prev.z) * dz) / (len * len)));
    const dist = Math.hypot(cur.x - (prev.x + dx * t), cur.y - (prev.y + dy * t), cur.z - (prev.z + dz * t));
    if (dist > tolMm) out.push(cur);
  }
  out.push(pts[pts.length - 1]);
  return out;
}

// Detect sharp corners and curve-transition vertices along a polyline run so crack-stop holes
// can be placed right below the fracture neck to arrest break-off cracks at bends/curves.
export function detectCurveTransitions(runPts, sArr, minTurnDeg = 15.0, minSpacingMm = 4.0) {
  const transitions = [];
  if (!runPts || runPts.length < 3) return transitions;
  const totalLen = sArr[sArr.length - 1];
  const endGuard = Math.min(2.0, totalLen * 0.12);
  let lastS = -1e9;
  const segAng = (a, b) => {
    const dx = b.x - a.x, dy = b.y - a.y;
    const l = Math.hypot(dx, dy);
    return l > 1e-6 ? [dx / l, dy / l, l] : null;
  };
  for (let i = 1; i < runPts.length - 1; i++) {
    const sHere = sArr[i];
    if (sHere < endGuard || sHere > totalLen - endGuard) continue;
    if (sHere - lastS < minSpacingMm) continue;
    const vIn = segAng(runPts[i - 1], runPts[i]);
    const vOut = segAng(runPts[i], runPts[i + 1]);
    if (!vIn || !vOut) continue;
    const dotLocal = Math.max(-1, Math.min(1, vIn[0] * vOut[0] + vIn[1] * vOut[1]));
    let turnDeg = Math.acos(dotLocal) * (180 / Math.PI);
    // Also detect cumulative gentle curve bends over a short ~4-6 mm window
    if (turnDeg < minTurnDeg) {
      let i0 = i - 1;
      while (i0 > 0 && sHere - sArr[i0] < 4.0) i0--;
      let i1 = i + 1;
      while (i1 < runPts.length - 1 && sArr[i1] - sHere < 4.0) i1++;
      const wIn = segAng(runPts[i0], runPts[i]);
      const wOut = segAng(runPts[i], runPts[i1]);
      if (wIn && wOut) {
        const dotWin = Math.max(-1, Math.min(1, wIn[0] * wOut[0] + wIn[1] * wOut[1]));
        const winDeg = Math.acos(dotWin) * (180 / Math.PI);
        if (winDeg > turnDeg) turnDeg = winDeg;
      }
    }
    if (turnDeg >= minTurnDeg) {
      transitions.push({
        vertexIndex: i,
        s: Number(sHere.toFixed(3)),
        turnAngleDeg: Number(turnDeg.toFixed(1)),
        x: runPts[i].x,
        y: runPts[i].y,
        z: runPts[i].z,
      });
      lastS = sHere;
    }
  }
  return transitions;
}

// Merge collinear / near-collinear boundary rim edges into continuous full-length straight runs
// (so straight edges are covered end-to-end by a single notched blade rather than chopped into short stubs).
function mergeCollinearRimEdges(edges, maxAngleDeg = 8.0, maxGapMm = 0.65, maxZGapMm = 0.65) {
  const cosLim = Math.cos(maxAngleDeg * DEG);
  const used = new Uint8Array(edges.length);
  const chains = [];
  for (let i = 0; i < edges.length; i++) {
    if (used[i]) continue;
    used[i] = 1;
    const e0 = edges[i];
    const pts = [e0.p0, e0.p1];
    let dirX = e0.p1[0] - e0.p0[0], dirY = e0.p1[1] - e0.p0[1];
    let dirL = Math.hypot(dirX, dirY) || 1;
    dirX /= dirL; dirY /= dirL;
    let grown = true;
    while (grown) {
      grown = false;
      for (let j = 0; j < edges.length; j++) {
        if (used[j]) continue;
        const ej = edges[j];
        const jdx = ej.p1[0] - ej.p0[0], jdy = ej.p1[1] - ej.p0[1];
        const jl = Math.hypot(jdx, jdy);
        if (jl < 1e-6) continue;
        const dot = (jdx / jl) * dirX + (jdy / jl) * dirY;
        if (Math.abs(dot) < cosLim) continue;
        const tail = pts[pts.length - 1];
        const head = pts[0];
        const dTail0 = Math.hypot(ej.p0[0] - tail[0], ej.p0[1] - tail[1]);
        const dTail1 = Math.hypot(ej.p1[0] - tail[0], ej.p1[1] - tail[1]);
        const dHead0 = Math.hypot(ej.p0[0] - head[0], ej.p0[1] - head[1]);
        const dHead1 = Math.hypot(ej.p1[0] - head[0], ej.p1[1] - head[1]);
        if (dTail0 <= maxGapMm && Math.abs(ej.p0[2] - tail[2]) <= maxZGapMm && dot > 0) {
          pts.push(ej.p1); used[j] = 1; grown = true;
        } else if (dTail1 <= maxGapMm && Math.abs(ej.p1[2] - tail[2]) <= maxZGapMm && dot < 0) {
          pts.push(ej.p0); used[j] = 1; grown = true;
        } else if (dHead1 <= maxGapMm && Math.abs(ej.p1[2] - head[2]) <= maxZGapMm && dot > 0) {
          pts.unshift(ej.p0); used[j] = 1; grown = true;
        } else if (dHead0 <= maxGapMm && Math.abs(ej.p0[2] - head[2]) <= maxZGapMm && dot < 0) {
          pts.unshift(ej.p1); used[j] = 1; grown = true;
        }
        if (grown) {
          const pA = pts[0], pB = pts[pts.length - 1];
          const nl = Math.hypot(pB[0] - pA[0], pB[1] - pA[1]) || 1;
          dirX = (pB[0] - pA[0]) / nl; dirY = (pB[1] - pA[1]) / nl;
          break;
        }
      }
    }
    chains.push({ p0: pts[0], p1: pts[pts.length - 1], pts, t: e0.t });
  }
  return chains;
}


// ---------------------------------------------------------------- geometric edge detection (all heights)
// Finds convex sharp edges that border a downward-facing face, at any Z, including edges that run
// diagonally upward away from the build plate (edge slope up to bladeMaxEdgeSlopeDeg). Edges hidden
// under other part geometry (a downward ray just outside the edge hits the part) are skipped.
function buildBladeEdgeTable(positions) {
  const nTris = Math.floor(positions.length / 9);
  const normals = new Float32Array(nTris * 3);
  const vTab = createVec3Table(Math.max(64, Math.floor(nTris * 0.6)));
  let eCap = nextPow2(Math.max(64, Math.ceil(nTris * 2.2)));
  let eMask = eCap - 1;
  let eLo = new Int32Array(eCap);
  let eHi = new Int32Array(eCap);
  let eT0 = new Int32Array(eCap);
  let eT1 = new Int32Array(eCap);
  let eUsed = new Uint8Array(eCap);
  eT0.fill(-1);
  eT1.fill(-1);
  let eCount = 0;
  let eExtra = null;
  let eSeq = new Int32Array(eCap);

  function growEdges() {
    const oldCap = eCap;
    const oldLo = eLo, oldHi = eHi, oldT0 = eT0, oldT1 = eT1, oldUsed = eUsed;
    const oldExtra = eExtra;
    eCap <<= 1;
    eMask = eCap - 1;
    eLo = new Int32Array(eCap);
    eHi = new Int32Array(eCap);
    eT0 = new Int32Array(eCap);
    eT1 = new Int32Array(eCap);
    const oldSeq = eSeq;
    eUsed = new Uint8Array(eCap);
    eSeq = new Int32Array(eCap);
    eT0.fill(-1);
    eT1.fill(-1);
    eExtra = oldExtra ? new Map() : null;
    for (let i = 0; i < oldCap; i++) {
      if (!oldUsed[i]) continue;
      const lo = oldLo[i], hi = oldHi[i];
      let s = (Math.imul(lo, 73856093) ^ Math.imul(hi, 19349663)) & eMask;
      while (eUsed[s]) s = (s + 1) & eMask;
      eUsed[s] = 1;
      eLo[s] = lo;
      eHi[s] = hi;
      eT0[s] = oldT0[i];
      eT1[s] = oldT1[i];
      eSeq[s] = oldSeq[i];
      if (oldExtra) {
        const ex = oldExtra.get(i);
        if (ex) eExtra.set(s, ex);
      }
    }

  }

  function addEdgeTri(a, c, t) {
    if (a === c) return;
    const lo = a < c ? a : c;
    const hi = a < c ? c : a;
    let s = (Math.imul(lo, 73856093) ^ Math.imul(hi, 19349663)) & eMask;
    while (true) {
      if (!eUsed[s]) {
        eUsed[s] = 1;
        eLo[s] = lo;
        eHi[s] = hi;
        eT0[s] = t;
        eT1[s] = -1;
        eSeq[s] = eCount++;
        if (eCount * 2 >= eCap) growEdges();
        return;
      }
      if (eLo[s] === lo && eHi[s] === hi) {
        if (eT0[s] === t || eT1[s] === t) return;
        if (eT1[s] === -1) {
          eT1[s] = t;
          return;
        }
        if (!eExtra) eExtra = new Map();
        let ex = eExtra.get(s);
        if (!ex) { ex = []; eExtra.set(s, ex); }
        if (!ex.includes(t)) ex.push(t);
        return;
      }
      s = (s + 1) & eMask;
    }
  }

  for (let t = 0; t < nTris; t++) {
    const b = t * 9;
    const ax = positions[b], ay = positions[b + 1], az = positions[b + 2];
    const ux = positions[b + 3] - ax, uy = positions[b + 4] - ay, uz = positions[b + 5] - az;
    const vx = positions[b + 6] - ax, vy = positions[b + 7] - ay, vz = positions[b + 8] - az;
    const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const l = Math.hypot(nx, ny, nz);
    if (l > 1e-12) {
      normals[t * 3] = nx / l;
      normals[t * 3 + 1] = ny / l;
      normals[t * 3 + 2] = nz / l;
    } else {
      continue;
    }
    const k0 = vTab.getOrAdd(Math.round(ax * 1000), Math.round(ay * 1000), Math.round(az * 1000));
    const k1 = vTab.getOrAdd(Math.round(positions[b + 3] * 1000), Math.round(positions[b + 4] * 1000), Math.round(positions[b + 5] * 1000));
    const k2 = vTab.getOrAdd(Math.round(positions[b + 6] * 1000), Math.round(positions[b + 7] * 1000), Math.round(positions[b + 8] * 1000));
    addEdgeTri(k0, k1, t);
    addEdgeTri(k1, k2, t);
    addEdgeTri(k2, k0, t);
  }
  return { vTab, eCap, eUsed, eSeq, eLo, eHi, eT0, eT1, eExtra, normals, nTris };
}

function buildDownRayIndex(positions, bounds, cell) {
  const nx = Math.max(1, Math.ceil((bounds.maxX - bounds.minX) / cell) + 1);
  const ny = Math.max(1, Math.ceil((bounds.maxY - bounds.minY) / cell) + 1);
  const buckets = new Array(nx * ny);
  for (let i = 0; i < buckets.length; i++) buckets[i] = [];
  const invCell = 1 / cell;
  const minX = bounds.minX, minY = bounds.minY;
  for (let t = 0; t < positions.length; t += 9) {
    const ax = positions[t], bx = positions[t + 3], cx = positions[t + 6];
    const ay = positions[t + 1], by = positions[t + 4], cy = positions[t + 7];
    const x0 = ax < bx ? (ax < cx ? ax : cx) : (bx < cx ? bx : cx);
    const x1 = ax > bx ? (ax > cx ? ax : cx) : (bx > cx ? bx : cx);
    const y0 = ay < by ? (ay < cy ? ay : cy) : (by < cy ? by : cy);
    const y1 = ay > by ? (ay > cy ? ay : cy) : (by > cy ? by : cy);
    let i0 = Math.floor((x0 - minX) * invCell); if (i0 < 0) i0 = 0;
    let i1 = Math.floor((x1 - minX) * invCell); if (i1 >= nx) i1 = nx - 1;
    let j0 = Math.floor((y0 - minY) * invCell); if (j0 < 0) j0 = 0;
    let j1 = Math.floor((y1 - minY) * invCell); if (j1 >= ny) j1 = ny - 1;
    for (let j = j0; j <= j1; j++) {
      const row = j * nx;
      for (let i = i0; i <= i1; i++) buckets[row + i].push(t);
    }
  }
  return { nx, ny, buckets, cell, invCell, minX, minY };
}

// Highest part surface strictly below z at (x, y); -Infinity if nothing is below.
function highestSurfaceBelow(idx, positions, x, y, z, skip) {
  const i = Math.floor((x - idx.minX) * idx.invCell);
  const j = Math.floor((y - idx.minY) * idx.invCell);
  if (i < 0 || j < 0 || i >= idx.nx || j >= idx.ny) return -Infinity;
  const zCap = z - skip;
  let best = -Infinity;
  const list = idx.buckets[j * idx.nx + i];
  for (let q = 0; q < list.length; q++) {
    const t = list[q];
    const az = positions[t + 2], bz = positions[t + 5], cz = positions[t + 8];
    const zMax = az > bz ? (az > cz ? az : cz) : (bz > cz ? bz : cz);
    if (zMax <= best) continue;
    const zMin = az < bz ? (az < cz ? az : cz) : (bz < cz ? bz : cz);
    if (zMin >= zCap) continue;
    const ax = positions[t], ay = positions[t + 1];
    const bx = positions[t + 3], by = positions[t + 4];
    const cx = positions[t + 6], cy = positions[t + 7];
    const d = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
    if (d > -1e-12 && d < 1e-12) continue;
    const l1 = ((by - cy) * (x - cx) + (cx - bx) * (y - cy)) / d;
    if (l1 < -1e-9) continue;
    const l2 = ((cy - ay) * (x - cx) + (ax - cx) * (y - cy)) / d;
    if (l2 < -1e-9) continue;
    const l3 = 1 - l1 - l2;
    if (l3 < -1e-9) continue;
    const hz = l1 * az + l2 * bz + l3 * cz;
    if (hz < zCap && hz > best) best = hz;
  }
  return best;
}

function thirdVertexOfTri(positions, t, qxa, qya, qza, qxb, qyb, qzb) {
  const b = t * 9;
  for (let e = 0; e < 3; e++) {
    const i = b + e * 3;
    const x = positions[i], y = positions[i + 1], z = positions[i + 2];
    const qx = Math.round(x * 1000), qy = Math.round(y * 1000), qz = Math.round(z * 1000);
    if ((qx !== qxa || qy !== qya || qz !== qza) && (qx !== qxb || qy !== qyb || qz !== qzb)) {
      return [x, y, z];
    }
  }
  return null;
}

// Extract rotation-invariant sharp convex geometric crease segments from a full-resolution mesh
// (used once before dense-mesh surface-nets simplification so sharp bottom edges survive decimation).
export function extractSharpCreaseEdges(positions, creaseDeg = 25, minChainMm = 1.5) {
  if (!positions || positions.length < 27) return [];
  const cosCrease = Math.cos(Math.max(10, Number(creaseDeg)) * DEG);
  const { vTab, eCap, eUsed, eSeq, eLo, eHi, eT0, eT1, eExtra, normals } = buildBladeEdgeTable(positions);
  const qxs = vTab.qxs, qys = vTab.qys, qzs = vTab.qzs;
  const raw = [];
  for (let s = 0; s < eCap; s++) {
    if (!eUsed[s]) continue;
    const t0 = eT0[s], t1 = eT1[s];
    if (t1 === -1) continue;
    const extra = eExtra ? eExtra.get(s) : null;
    if (extra) continue; // skip non-manifold
    const a0 = t0 * 3, a1 = t1 * 3;
    const n0x = normals[a0], n0y = normals[a0 + 1], n0z = normals[a0 + 2];
    const n1x = normals[a1], n1y = normals[a1 + 1], n1z = normals[a1 + 2];
    if (n0x * n1x + n0y * n1y + n0z * n1z >= cosCrease) continue;
    const vA = eLo[s], vB = eHi[s];
    const qxa = qxs[vA], qya = qys[vA], qza = qzs[vA];
    const qxb = qxs[vB], qyb = qys[vB], qzb = qzs[vB];
    const p0x = qxa / 1000, p0y = qya / 1000, p0z = qza / 1000;
    const p1x = qxb / 1000, p1y = qyb / 1000, p1z = qzb / 1000;
    const dx = p1x - p0x, dy = p1y - p0y, dz = p1z - p0z;
    const len = Math.hypot(dx, dy, dz);
    if (len < 1e-4) continue;
    const tv0 = thirdVertexOfTri(positions, t0, qxa, qya, qza, qxb, qyb, qzb);
    const tv1 = thirdVertexOfTri(positions, t1, qxa, qya, qza, qxb, qyb, qzb);
    const conv0 = tv0 && ((tv0[0] - p0x) * n1x + (tv0[1] - p0y) * n1y + (tv0[2] - p0z) * n1z < -1e-6);
    const conv1 = tv1 && ((tv1[0] - p0x) * n0x + (tv1[1] - p0y) * n0y + (tv1[2] - p0z) * n0z < -1e-6);
    if (!conv0 && !conv1) continue;
    const b0 = t0 * 9, b1 = t1 * 9;
    raw.push({
      p0: [p0x, p0y, p0z], p1: [p1x, p1y, p1z],
      k0: vA, k1: vB, len, d: [dx, dy, dz],
      n0: [n0x, n0y, n0z], n1: [n1x, n1y, n1z],
      c0: [(positions[b0] + positions[b0 + 3] + positions[b0 + 6]) / 3, (positions[b0 + 1] + positions[b0 + 4] + positions[b0 + 7]) / 3, (positions[b0 + 2] + positions[b0 + 5] + positions[b0 + 8]) / 3],
      c1: [(positions[b1] + positions[b1 + 3] + positions[b1 + 6]) / 3, (positions[b1 + 1] + positions[b1 + 4] + positions[b1 + 7]) / 3, (positions[b1 + 2] + positions[b1 + 5] + positions[b1 + 8]) / 3],
      _seq: eSeq[s],
    });
  }
  // Chain collinear segments so tiny random micro-texture noise edges (< minChainMm) are filtered out.
  const adj = new Map();
  for (let i = 0; i < raw.length; i++) {
    const e = raw[i];
    if (!adj.has(e.k0)) adj.set(e.k0, []);
    if (!adj.has(e.k1)) adj.set(e.k1, []);
    adj.get(e.k0).push(i);
    adj.get(e.k1).push(i);
  }
  const used = new Uint8Array(raw.length);
  const cosChain = Math.cos(20 * DEG);
  const dirFrom = (e, from) => { const sg = e.k0 === from ? 1 : -1; return [e.d[0] * sg / e.len, e.d[1] * sg / e.len, e.d[2] * sg / e.len]; };
  const kept = [];
  for (let i = 0; i < raw.length; i++) {
    if (used[i]) continue;
    used[i] = 1;
    const e0 = raw[i];
    const idxs = [i];
    let chainLen = e0.len;
    for (const endSide of [1, 0]) {
      let endK = endSide ? e0.k1 : e0.k0;
      let d = dirFrom(e0, endSide ? e0.k0 : e0.k1);
      let go = true;
      while (go) {
        go = false;
        let best = -1, bd = -2;
        for (const j of adj.get(endK) || []) {
          if (used[j]) continue;
          const dj = dirFrom(raw[j], endK);
          const dd = dj[0] * d[0] + dj[1] * d[1] + dj[2] * d[2];
          if (dd > bd) { bd = dd; best = j; }
        }
        if (best >= 0 && bd > cosChain) {
          used[best] = 1;
          const e = raw[best];
          idxs.push(best);
          chainLen += e.len;
          endK = e.k0 === endK ? e.k1 : e.k0;
          d = dirFrom(e, e.k0 === endK ? e.k1 : e.k0);
          go = true;
        }
      }
    }
    if (chainLen >= minChainMm) {
      for (const idx of idxs) kept.push(raw[idx]);
    }
  }
  return kept;
}

// Transform cached object-space crease segments into a candidate pose (matching transformPartPositions).
export function transformSharpCreaseEdges(creases, basePositions, posedPositions, rotationDeg) {
  if (!creases || !creases.length) return null;
  const rx = ((rotationDeg && rotationDeg.rx) || 0) * DEG;
  const ry = ((rotationDeg && rotationDeg.ry) || 0) * DEG;
  const rz = ((rotationDeg && rotationDeg.rz) || 0) * DEG;
  const cx = Math.cos(rx), sx = Math.sin(rx);
  const cy = Math.cos(ry), sy = Math.sin(ry);
  const cz = Math.cos(rz), sz = Math.sin(rz);
  // Same XYZ Euler order as transformPartPositions: rotate X, then Y, then Z
  const rotPt = (x, y, z) => {
    const y1 = y * cx - z * sx, z1 = y * sx + z * cx;
    const x2 = x * cy + z1 * sy, z2 = -x * sy + z1 * cy;
    return [x2 * cz - y1 * sz, x2 * sz + y1 * cz, z2];
  };
  // Derive exact translation from first base vertex -> first posed vertex (exact rigid match!)
  const r0 = rotPt(basePositions[0], basePositions[1], basePositions[2]);
  const tx = posedPositions[0] - r0[0];
  const ty = posedPositions[1] - r0[1];
  const tz = posedPositions[2] - r0[2];
  const mapPt = (p) => { const r = rotPt(p[0], p[1], p[2]); return [r[0] + tx, r[1] + ty, r[2] + tz]; };
  const mapDir = (d) => rotPt(d[0], d[1], d[2]);
  return creases.map((e) => ({
    p0: mapPt(e.p0), p1: mapPt(e.p1),
    n0: mapDir(e.n0), n1: mapDir(e.n1),
    c0: mapPt(e.c0), c1: mapPt(e.c1),
    _seq: e._seq,
  }));
}

export function detectGeometricEdgeRuns(grid, rawOpts = {}, pointMinDistFn = null) {
  const opts = resolveBladeOptions(rawOpts);
  const { positions, tags, bounds } = grid;
  const creaseDeg = Math.max(10, Number(opts.bladeEdgeCreaseDeg ?? 25));
  const cosCrease = Math.cos(creaseDeg * DEG);
  const downNz = -0.25;
  const maxSlopeDeg = Math.max(10, Math.min(80, Number(opts.bladeMaxEdgeSlopeDeg ?? 62)));
  const minLen = Math.max(1.0, Number(opts.bladeMinRunLengthMm ?? 4.0));
  const straightTol = 0.35;
  const noTouchClear = Number(opts.noTouchClearanceMm ?? 1.2);
  const rayIdx = buildDownRayIndex(positions, bounds, 1.0);
  const edges = [];
  const trailingEdges = [];

  if (Array.isArray(rawOpts._poseCreaseEdges) && rawOpts._poseCreaseEdges.length > 0) {
    const vKeyMap = new Map();
    let nextVid = 0;
    const vidOf = (x, y, z) => {
      const k = Math.round(x * 1000) + "," + Math.round(y * 1000) + "," + Math.round(z * 1000);
      let id = vKeyMap.get(k);
      if (id === undefined) { id = nextVid++; vKeyMap.set(k, id); }
      return id;
    };
    for (let s = 0; s < rawOpts._poseCreaseEdges.length; s++) {
      const ce = rawOpts._poseCreaseEdges[s];
      const nz0 = ce.n0[2], nz1 = ce.n1[2];
      if (nz0 >= downNz && nz1 >= downNz) continue;
      const p0x = ce.p0[0], p0y = ce.p0[1], p0z = ce.p0[2];
      const p1x = ce.p1[0], p1y = ce.p1[1], p1z = ce.p1[2];
      if ((p0z < p1z ? p0z : p1z) < 1.2) continue;
      const dx = p1x - p0x, dy = p1y - p0y, dz = p1z - p0z;
      const xy2 = dx * dx + dy * dy;
      if (xy2 < 1e-8) continue;
      const len = Math.sqrt(xy2 + dz * dz);
      if (len < 1e-4) continue;
      const xy = Math.sqrt(xy2);
      if (Math.atan2(Math.abs(dz), xy) / DEG > maxSlopeDeg) continue;
      const mx = 0.5 * (p0x + p1x), my = 0.5 * (p0y + p1y), mz = 0.5 * (p0z + p1z);
      if (tags && pointMinDistFn && pointMinDistFn(grid, mx, my, mz, noTouchClear, CLASS_NO_TOUCH_VAL) < noTouchClear) continue;
      const ex = dx / xy, ey = dy / xy;
      const dirs = [];
      for (const [n, c] of [[ce.n0, ce.c0], [ce.n1, ce.c1]]) {
        if (n[2] < downNz) {
          let ox = mx - c[0], oy = my - c[1];
          const al = ox * ex + oy * ey;
          ox -= al * ex; oy -= al * ey;
          const l = Math.hypot(ox, oy);
          if (l > 1e-6) dirs.push([ox / l, oy / l]);
        } else {
          const l = Math.hypot(n[0], n[1]);
          if (l > 0.3) dirs.push([n[0] / l, n[1] / l]);
        }
      }
      let exposed = false;
      for (let i = 0; i < dirs.length; i++) {
        const hz = highestSurfaceBelow(rayIdx, positions, mx + dirs[i][0] * 0.35, my + dirs[i][1] * 0.35, mz, 0.05);
        if (!Number.isFinite(hz)) { exposed = true; break; }
      }
      if (!exposed) continue;
      const maxAbsNz = Math.max(Math.abs(nz0), Math.abs(nz1));
      const vA = vidOf(p0x, p0y, p0z), vB = vidOf(p1x, p1y, p1z);
      if (vA === vB) continue;
      edges.push({ p0: [p0x, p0y, p0z], p1: [p1x, p1y, p1z], k0: vA, k1: vB, len, d: [dx, dy, dz], maxAbsNz, _seq: ce._seq ?? s });
    }
  } else {
  const { vTab, eCap, eCount, eUsed, eSeq, eLo, eHi, eT0, eT1, eExtra, normals } = buildBladeEdgeTable(positions);
  const qxs = vTab.qxs, qys = vTab.qys, qzs = vTab.qzs;

  for (let s = 0; s < eCap; s++) {
    if (!eUsed[s]) continue;
    const t0 = eT0[s], t1 = eT1[s];
    if (t1 === -1) continue;
    const extra = eExtra ? eExtra.get(s) : null;

    // Fast path for manifold edges (99.9%): check normal sharpness + downward face + tags BEFORE any allocations
    if (!extra) {
      const a0 = t0 * 3, a1 = t1 * 3;
      const nz0 = normals[a0 + 2], nz1 = normals[a1 + 2];
      if (nz0 >= downNz && nz1 >= downNz) continue;
      if (normals[a0] * normals[a1] + normals[a0 + 1] * normals[a1 + 1] + nz0 * nz1 >= cosCrease) continue;
      if (tags && (tags[t0] === CLASS_NO_TOUCH_VAL || tags[t0] === CLASS_AESTHETIC_VAL || tags[t1] === CLASS_NO_TOUCH_VAL || tags[t1] === CLASS_AESTHETIC_VAL)) continue;
    }

    let vA = eLo[s], vB = eHi[s];
    let qxa = qxs[vA], qya = qys[vA], qza = qzs[vA];
    let qxb = qxs[vB], qyb = qys[vB], qzb = qzs[vB];
    const p0x = qxa / 1000, p0y = qya / 1000, p0z = qza / 1000;
    const p1x = qxb / 1000, p1y = qyb / 1000, p1z = qzb / 1000;
    if ((p0z < p1z ? p0z : p1z) < 1.2) continue;
    const dx = p1x - p0x, dy = p1y - p0y, dz = p1z - p0z;
    const xy2 = dx * dx + dy * dy;
    if (xy2 < 1e-8) continue;
    const len = Math.sqrt(xy2 + dz * dz);
    if (len < 1e-4) continue;
    const xy = Math.sqrt(xy2);
    if (Math.atan2(Math.abs(dz), xy) / DEG > maxSlopeDeg) continue;

    // Collect incident triangles only when extra exists
    const tris = extra ? [t0, t1, ...extra] : [t0, t1];
    if (extra) {
      let sharp = false;
      for (let i = 0; i < tris.length && !sharp; i++) {
        for (let j = i + 1; j < tris.length; j++) {
          const a = tris[i] * 3, b = tris[j] * 3;
          if (normals[a] * normals[b] + normals[a + 1] * normals[b + 1] + normals[a + 2] * normals[b + 2] < cosCrease) {
            sharp = true;
            break;
          }
        }
      }
      if (!sharp) continue;
      if (tags && tris.some((t) => tags[t] === CLASS_NO_TOUCH_VAL || tags[t] === CLASS_AESTHETIC_VAL)) continue;
    }

    // Convex edge: the third vertex of one face lies behind the other face's outward plane
    let convex = false;
    for (let i = 0; i < tris.length && !convex; i++) {
      const tv = thirdVertexOfTri(positions, tris[i], qxa, qya, qza, qxb, qyb, qzb);
      if (!tv) continue;
      for (let j = 0; j < tris.length; j++) {
        if (i === j) continue;
        const b = tris[j] * 3;
        const sd = (tv[0] - p0x) * normals[b] + (tv[1] - p0y) * normals[b + 1] + (tv[2] - p0z) * normals[b + 2];
        if (sd < -1e-6) { convex = true; break; }
      }
    }
    if (!convex) continue;

    const downFaces = [];
    let maxAbsNz = 0;
    for (let i = 0; i < tris.length; i++) {
      const nz = normals[tris[i] * 3 + 2];
      if (nz < downNz) downFaces.push(tris[i]);
      const anz = Math.abs(nz);
      if (anz > maxAbsNz) maxAbsNz = anz;
    }
    if (!downFaces.length) continue;

    // Exposed from below: cast downward just outside the edge
    const mx = 0.5 * (p0x + p1x), my = 0.5 * (p0y + p1y), mz = 0.5 * (p0z + p1z);
    if (tags && pointMinDistFn && pointMinDistFn(grid, mx, my, mz, noTouchClear, CLASS_NO_TOUCH_VAL) < noTouchClear) continue;
    const ex = dx / xy, ey = dy / xy;
    const dirs = [];
    for (let i = 0; i < downFaces.length; i++) {
      const b = downFaces[i] * 9;
      const cx = (positions[b] + positions[b + 3] + positions[b + 6]) / 3;
      const cy = (positions[b + 1] + positions[b + 4] + positions[b + 7]) / 3;
      let ox = mx - cx, oy = my - cy;
      const al = ox * ex + oy * ey;
      ox -= al * ex; oy -= al * ey;
      const l = Math.hypot(ox, oy);
      if (l > 1e-6) dirs.push([ox / l, oy / l]);
    }
    for (let i = 0; i < tris.length; i++) {
      const t = tris[i];
      if (downFaces.includes(t)) continue;
      const l = Math.hypot(normals[t * 3], normals[t * 3 + 1]);
      if (l > 0.3) dirs.push([normals[t * 3] / l, normals[t * 3 + 1] / l]);
    }
    let exposed = false;
    for (let i = 0; i < dirs.length; i++) {
      const hz = highestSurfaceBelow(rayIdx, positions, mx + dirs[i][0] * 0.35, my + dirs[i][1] * 0.35, mz, 0.05);
      if (!Number.isFinite(hz)) { exposed = true; break; }
    }
    if (!exposed) continue;
    const sA = qxa + "," + qya + "," + qza;
    const sB = qxb + "," + qyb + "," + qzb;
    if (sA > sB) {
      edges.push({ p0: [p1x, p1y, p1z], p1: [p0x, p0y, p0z], k0: vB, k1: vA, len, d: [-dx, -dy, -dz], maxAbsNz, _seq: eSeq[s] });
    } else {
      edges.push({ p0: [p0x, p0y, p0z], p1: [p1x, p1y, p1z], k0: vA, k1: vB, len, d: [dx, dy, dz], maxAbsNz, _seq: eSeq[s] });
    }
  }
  }
  edges.sort((a, b) => a._seq - b._seq);

  // Chain through shared vertices while the 3D tangent stays within 20 deg
  const adj = new Map();
  edges.forEach((e, i) => {
    for (const k of [e.k0, e.k1]) {
      if (!adj.has(k)) adj.set(k, []);
      adj.get(k).push(i);
    }
  });
  const used = new Uint8Array(edges.length);
  const dirFrom = (e, from) => { const sg = e.k0 === from ? 1 : -1; return [e.d[0] * sg / e.len, e.d[1] * sg / e.len, e.d[2] * sg / e.len]; };
  const cosChain = Math.cos(20 * DEG);
  const chains = [];
  for (let i = 0; i < edges.length; i++) {
    if (used[i]) continue;
    used[i] = 1;
    const e0 = edges[i];
    const kpos = new Map([[e0.k0, e0.p0], [e0.k1, e0.p1]]);
    const seq = [e0.k0, e0.k1];
    const segNz = [e0.maxAbsNz];
    for (const endSide of [1, 0]) {
      let endK = endSide ? e0.k1 : e0.k0;
      let d = dirFrom(e0, endSide ? e0.k0 : e0.k1);
      let go = true;
      while (go) {
        go = false;
        let best = -1, bd = -2;
        for (const j of adj.get(endK) || []) {
          if (used[j]) continue;
          const dj = dirFrom(edges[j], endK);
          const dd = dj[0] * d[0] + dj[1] * d[1] + dj[2] * d[2];
          if (dd > bd) { bd = dd; best = j; }
        }
        if (best >= 0 && bd > cosChain) {
          used[best] = 1;
          const e = edges[best];
          kpos.set(e.k0, e.p0); kpos.set(e.k1, e.p1);
          endK = e.k0 === endK ? e.k1 : e.k0;
          if (endSide) { seq.push(endK); segNz.push(e.maxAbsNz); } else { seq.unshift(endK); segNz.unshift(e.maxAbsNz); }
          d = dirFrom(e, e.k0 === endK ? e.k1 : e.k0);
          go = true;
        }
      }
    }
    chains.push({ pts: seq.map((k) => kpos.get(k)), segNz });
  }

  // Split chains into straight pieces (3D deviation <= straightTol)
  const pieces = [];
  const plen = (pts) => { let L = 0; for (let k = 1; k < pts.length; k++) L += Math.hypot(pts[k][0] - pts[k - 1][0], pts[k][1] - pts[k - 1][1], pts[k][2] - pts[k - 1][2]); return L; };
  for (const chain of chains) {
    const pts = chain.pts;
    const segNz = chain.segNz;
    let i = 0;
    while (i < pts.length - 1) {
      let j = i + 1;
      let last = j;
      while (j < pts.length) {
        const a = pts[i], b = pts[j];
        const ddx = b[0] - a[0], ddy = b[1] - a[1], ddz = b[2] - a[2];
        const L2 = ddx * ddx + ddy * ddy + ddz * ddz;
        let md = 0;
        for (let k = i + 1; k < j; k++) {
          const p = pts[k];
          const t = Math.max(0, Math.min(1, ((p[0] - a[0]) * ddx + (p[1] - a[1]) * ddy + (p[2] - a[2]) * ddz) / (L2 || 1)));
          md = Math.max(md, Math.hypot(p[0] - a[0] - ddx * t, p[1] - a[1] - ddy * t, p[2] - a[2] - ddz * t));
        }
        if (md > straightTol) break;
        last = j;
        j++;
      }
      const pc = pts.slice(i, last + 1);
      const L = plen(pc);
      if (L >= minLen) {
        let maxAbsFaceNz = 0;
        for (let k = i; k < last; k++) if (segNz[k] > maxAbsFaceNz) maxAbsFaceNz = segNz[k];
        pieces.push({ pts: pc, L, maxAbsFaceNz });
      }
      i = last;
    }
  }

  // Group near-parallel duplicates (same edge split by chamfers / tessellation bands), keep the longest
  pieces.sort((a, b) => b.L - a.L || a.pts[0][0] - b.pts[0][0] || a.pts[0][1] - b.pts[0][1]);
  const distToSeg = (p, a, b) => {
    const d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    const L2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    const t = Math.max(0, Math.min(1, ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1] + (p[2] - a[2]) * d[2]) / (L2 || 1)));
    return Math.hypot(p[0] - a[0] - d[0] * t, p[1] - a[1] - d[1] * t, p[2] - a[2] - d[2] * t);
  };
  const kept = [];
  const cosPar = Math.cos(12 * DEG);
  for (const pc of pieces) {
    const a = pc.pts[0], b = pc.pts[pc.pts.length - 1];
    const da = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    const la = Math.hypot(da[0], da[1], da[2]) || 1;
    let dup = false;
    for (const k of kept) {
      const ka = k.pts[0], kb = k.pts[k.pts.length - 1];
      const db = [kb[0] - ka[0], kb[1] - ka[1], kb[2] - ka[2]];
      const lb = Math.hypot(db[0], db[1], db[2]) || 1;
      const c = Math.abs((da[0] * db[0] + da[1] * db[1] + da[2] * db[2]) / (la * lb));
      if (c < cosPar) continue;
      const m = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2];
      const mk = [(ka[0] + kb[0]) / 2, (ka[1] + kb[1]) / 2, (ka[2] + kb[2]) / 2];
      const dd = Math.min(distToSeg(m, ka, kb), distToSeg(mk, a, b));
      if (dd < 2.5) { dup = true; break; }
    }
    if (!dup) kept.push(pc);
  }
  const maxRuns = Math.max(1, Math.round(Number(opts.bladeMaxGeometricRuns ?? 40)));
  const rawRuns = kept.slice(0, maxRuns).map((pc) => {
    const run = pc.pts.map((p) => ({ x: p[0], y: p[1], z: p[2] }));
    run.maxAbsFaceNz = pc.maxAbsFaceNz;
    return run;
  });
  const bottomRuns = opts.bladeExcludeUpperDiagonals === false ? rawRuns : excludeUpperDiagonalRuns(rawRuns, opts);
  return opts.bladeWrapLowCorners === false ? bottomRuns : wrapLowCornerBladeRuns(bottomRuns, opts, positions);
}

// Exclude upper diagonal runs that form an inverted-V (^) apex above already-supported lower
// runs of a tilted rim: when two rising edges meet at a shared high-Z corner and their low ends
// connect onto the high ends of lower runs below them, they grow continuously off the lower rim.
function excludeUpperDiagonalRuns(runs, opts = {}) {
  if (!runs || runs.length < 3) return runs;
  const maxGap = Math.max(0.8, Number(opts.bladeCornerWrapMaxGapMm ?? 2.8));
  const minRise = Math.max(0.5, Number(opts.bladeCornerWrapMinRiseMm ?? 0.8));
  const endInfo = runs.map((r) => {
    const a = r[0], b = r[r.length - 1];
    return a.z <= b.z
      ? { low: a, high: b, rise: b.z - a.z }
      : { low: b, high: a, rise: a.z - b.z };
  });
  const drop = new Uint8Array(runs.length);
  const dist3 = (p, q) => Math.hypot(p.x - q.x, p.y - q.y, p.z - q.z);
  const supportedAtLow = (idx) => {
    const lo = endInfo[idx].low;
    for (let k = 0; k < runs.length; k++) {
      if (k === idx || drop[k]) continue;
      // Another run whose high end meets this run's low end AND whose low end is strictly lower
      if (endInfo[k].low.z < lo.z - 0.8 && dist3(endInfo[k].high, lo) <= maxGap + 1.0) return true;
    }
    return false;
  };
  for (let i = 0; i < runs.length; i++) {
    if (drop[i] || endInfo[i].rise < minRise) continue;
    for (let j = i + 1; j < runs.length; j++) {
      if (drop[j] || endInfo[j].rise < minRise) continue;
      // Shared high-Z apex (^)
      if (dist3(endInfo[i].high, endInfo[j].high) > maxGap) continue;
      // Both low ends must be fed by lower runs below them
      if (supportedAtLow(i) && supportedAtLow(j)) {
        drop[i] = 1;
        drop[j] = 1;
      }
    }
  }
  return runs.filter((_, i) => !drop[i]);
}

// Merge adjacent bottom-leading straight runs that meet at a shared lowest V-corner into one
// continuous corner-wrapped blade polyline for a solid first part layer.
function wrapLowCornerBladeRuns(runs, opts = {}, positions = null) {
  if (!runs || runs.length < 2) return runs;
  const maxGap = Math.max(0.5, Number(opts.bladeCornerWrapMaxGapMm ?? 3.2));
  const minRise = Math.max(0.4, Number(opts.bladeCornerWrapMinRiseMm ?? 0.8));
  const cosMinTurn = Math.cos(155 * DEG); // reject nearly folded-back runs
  const cosMaxTurn = Math.cos(25 * DEG);  // reject nearly collinear runs (already chained)
  const used = new Uint8Array(runs.length);
  const out = [];

  const lowEndInfo = (run) => {
    const a = run[0], b = run[run.length - 1];
    if (a.z <= b.z) {
      return { lowIdx: 0, low: a, high: b, rise: b.z - a.z };
    }
    return { lowIdx: run.length - 1, low: b, high: a, rise: a.z - b.z };
  };

  for (let i = 0; i < runs.length; i++) {
    if (used[i]) continue;
    const ri = runs[i];
    const infoI = lowEndInfo(ri);
    if (infoI.rise < minRise) {
      used[i] = 1;
      out.push(ri);
      continue;
    }
    let bestJ = -1;
    let bestDist = maxGap + 1e-6;
    for (let j = i + 1; j < runs.length; j++) {
      if (used[j]) continue;
      const rj = runs[j];
      const infoJ = lowEndInfo(rj);
      if (infoJ.rise < minRise) continue;
      const d = Math.hypot(infoI.low.x - infoJ.low.x, infoI.low.y - infoJ.low.y, infoI.low.z - infoJ.low.z);
      if (d > bestDist) continue;
      // Check 2D angle between the two arms rising away from the shared low corner
      const diX = infoI.high.x - infoI.low.x, diY = infoI.high.y - infoI.low.y;
      const djX = infoJ.high.x - infoJ.low.x, djY = infoJ.high.y - infoJ.low.y;
      const li = Math.hypot(diX, diY), lj = Math.hypot(djX, djY);
      if (li < 1e-4 || lj < 1e-4) continue;
      const c = (diX * djX + diY * djY) / (li * lj);
      if (c > cosMaxTurn || c < cosMinTurn) continue;
      bestDist = d;
      bestJ = j;
    }
    used[i] = 1;
    if (bestJ < 0) {
      out.push(ri);
      continue;
    }
    used[bestJ] = 1;
    const rj = runs[bestJ];
    const infoJ = lowEndInfo(rj);
    // Orient A: high -> low, B: low -> high
    const ptsA = infoI.lowIdx === 0 ? ri.slice().reverse() : ri.slice();
    const ptsB = infoJ.lowIdx === 0 ? rj.slice() : rj.slice().reverse();
    const aLow = ptsA[ptsA.length - 1];
    const aPrev = ptsA[ptsA.length - 2] || ptsA[0];
    const bLow = ptsB[0];
    const bNext = ptsB[1] || ptsB[ptsB.length - 1];
    const gap = Math.hypot(bLow.x - aLow.x, bLow.y - aLow.y, bLow.z - aLow.z);

    // Build smooth 3-point quadratic Bezier arc around the corner so the loft turns cleanly without miter fold
    const arcPts = [];
    if (gap > 0.15) {
      const taX = aLow.x - aPrev.x, taY = aLow.y - aPrev.y;
      const taL = Math.hypot(taX, taY) || 1;
      const tbX = bLow.x - bNext.x, tbY = bLow.y - bNext.y;
      const tbL = Math.hypot(tbX, tbY) || 1;
      // 2D intersection of incoming tangent A and incoming tangent B (fallback to mid + outward nudge)
      const det = (taX / taL) * (tbY / tbL) - (taY / taL) * (tbX / tbL);
      const midX = 0.5 * (aLow.x + bLow.x), midY = 0.5 * (aLow.y + bLow.y);
      let cx = midX, cy = midY;
      if (Math.abs(det) > 0.15) {
        const rhsX = bLow.x - aLow.x, rhsY = bLow.y - aLow.y;
        const u = (rhsX * (tbY / tbL) - rhsY * (tbX / tbL)) / det;
        if (u > 0 && u < gap * 1.1) {
          cx = aLow.x + (taX / taL) * u;
          cy = aLow.y + (taY / taL) * u;
        }
      }
      const cOff = Math.hypot(cx - midX, cy - midY);
      if (cOff > gap * 0.65) {
        const sc = (gap * 0.65) / cOff;
        cx = midX + (cx - midX) * sc;
        cy = midY + (cy - midY) * sc;
      }
      let cz = Math.min(aLow.z, bLow.z);
      if (positions && positions.length >= 9) {
        let lowZ = cz;
        const r2 = 2.0 * 2.0;
        for (let vi = 0; vi + 2 < positions.length; vi += 3) {
          const vx = positions[vi], vy = positions[vi + 1], vz = positions[vi + 2];
          if (vz < lowZ && vz >= cz - 1.2) {
            const d2 = (vx - cx) * (vx - cx) + (vy - cy) * (vy - cy);
            if (d2 <= r2) lowZ = vz;
          }
        }
        cz = lowZ;
      }
      for (const t of [0.25, 0.5, 0.75]) {
        const omt = 1 - t;
        arcPts.push({
          x: omt * omt * aLow.x + 2 * omt * t * cx + t * t * bLow.x,
          y: omt * omt * aLow.y + 2 * omt * t * cy + t * t * bLow.y,
          z: omt * omt * aLow.z + 2 * omt * t * cz + t * t * bLow.z,
        });
      }
    }
    const merged = [...ptsA, ...arcPts, ...ptsB];
    merged.maxAbsFaceNz = Math.max(Number(ri.maxAbsFaceNz) || 0, Number(rj.maxAbsFaceNz) || 0);
    merged.cornerWrapped = true;
    out.push(merged);
  }
  return out;
}


// Near-horizontal blade edges can stop where a rounded end begins, leaving the end past the blade.
// Extend those runs past the part silhouette so the full end is supported, and keep the extra
// length outside the part so crack-starter and crack-stop features move onto the overrun.
function extendNearHorizontalBladeRuns(runs, grid, opts, pointMinDistFn) {
  if (opts && opts.bladeNearHorizontalOverrun === false) return runs;
  if (!runs || !runs.length || !grid || !grid.positions) return runs;
  const maxSlopeDeg = Number(opts.bladeNearHorizontalOverrunSlopeDeg ?? 12.0);
  const featurePad = Number(opts.bladeNearHorizontalOverrunPadMm ?? 2.2);
  const maxExtra = Number(opts.bladeNearHorizontalOverrunMaxMm ?? 6.0);
  const positions = grid.positions;
  const nVert = Math.floor(positions.length / 3);
  const clearNeed = 0.45;

  const slopeDeg = (run) => {
    const a = run[0], b = run[run.length - 1];
    return Math.atan2(Math.abs(b.z - a.z), Math.hypot(b.x - a.x, b.y - a.y)) / DEG;
  };

  const unitFrom = (from, to) => {
    const dx = to.x - from.x, dy = to.y - from.y, dz = to.z - from.z;
    const L = Math.hypot(dx, dy, dz) || 1;
    return { x: dx / L, y: dy / L, z: dz / L };
  };

  const partShortfall = (end, dir) => {
    let best = 0;
    for (let i = 0; i < nVert; i++) {
      const x = positions[i * 3], y = positions[i * 3 + 1], z = positions[i * 3 + 2];
      const rx = x - end.x, ry = y - end.y, rz = z - end.z;
      const along = rx * dir.x + ry * dir.y + rz * dir.z;
      if (along <= 0.05) continue;
      const lat = Math.hypot(rx - dir.x * along, ry - dir.y * along, rz - dir.z * along);
      if (lat > 2.4) continue;
      if (along > best) best = along;
    }
    return best;
  };

  const collides = (x, y, z) => {
    if (!pointMinDistFn) return false;
    const d = pointMinDistFn(grid, x, y, z, clearNeed + 0.4, -1);
    return Number.isFinite(d) && d < clearNeed;
  };

  const extendEnd = (run, atStart) => {
    const end = atStart ? run[0] : run[run.length - 1];
    const inward = atStart ? run[1] : run[run.length - 2];
    if (!inward) return 0;
    const dir = unitFrom(inward, end);
    const shortfall = partShortfall(end, dir);
    if (shortfall < 0.35) return 0;
    let want = Math.min(maxExtra, shortfall + featurePad);
    let ok = 0;
    const step = 0.25;
    for (let d = step; d <= want + 1e-6; d += step) {
      const x = end.x + dir.x * d;
      const y = end.y + dir.y * d;
      const z = end.z + dir.z * d;
      if (z < 1.0) break;
      // Check the contact line and the blade body just below it.
      // The contact line is meant to stay on the part edge, including a rounded end that
      // remains close to the tangent. Reject only if the blade body below that line enters the part.
      if (collides(x, y, z - 0.55) || collides(x, y, Math.max(0.4, z - 1.3))) break;
      ok = d;
    }
    if (ok < 0.3) return 0;
    const pt = { x: end.x + dir.x * ok, y: end.y + dir.y * ok, z: end.z + dir.z * ok };
    if (atStart) run.unshift(pt);
    else run.push(pt);
    return ok;
  };

  for (const run of runs) {
    if (!run || run.length < 2) continue;
    if (run.cornerWrapped) continue;
    if (slopeDeg(run) > maxSlopeDeg) continue;
    const a = extendEnd(run, true);
    const b = extendEnd(run, false);
    if (a > 0 || b > 0) {
      run.nearHorizontalOverrun = { startMm: Number(a.toFixed(2)), endMm: Number(b.toFixed(2)) };
    }
  }
  return runs;
}

// Detect qualifying overhanging lower rim/edge contours for notched blades.
export function detectBladeRuns(grid, rawOpts = {}, pointMinDistFn = null) {
  const opts = resolveBladeOptions(rawOpts);
  if (!shouldEnableNotchedBlades(opts)) return [];
  const { positions, tags, nTris, bounds, centroids } = grid;
  const { minX, maxX, minY, maxY, minZ } = bounds;
  if (minZ < 1.2 || minZ > opts.bladeMaxHeightMm) return [];

  const xyStep = 1.6;
  const gnx = Math.max(1, Math.ceil((maxX - minX) / xyStep) + 1);
  const gny = Math.max(1, Math.ceil((maxY - minY) / xyStep) + 1);
  const xyMinZ = new Float32Array(gnx * gny);
  xyMinZ.fill(Infinity);
  const xyMinTri = new Int32Array(gnx * gny);
  xyMinTri.fill(-1);

  for (let t = 0; t < nTris; t++) {
    const b = t * 9;
    const ux = positions[b + 3] - positions[b], uy = positions[b + 4] - positions[b + 1], uz = positions[b + 5] - positions[b + 2];
    const vx = positions[b + 6] - positions[b], vy = positions[b + 7] - positions[b + 1], vz = positions[b + 8] - positions[b + 2];
    const fnz = ux * vy - uy * vx;
    const flen = Math.hypot(uy * vz - uz * vy, uz * vx - ux * vz, fnz);
    if (flen < 1e-8 || fnz / flen > -0.25) continue;
    const mx = (positions[b] + positions[b + 3] + positions[b + 6]) / 3;
    const my = (positions[b + 1] + positions[b + 4] + positions[b + 7]) / 3;
    const mz = (positions[b + 2] + positions[b + 5] + positions[b + 8]) / 3;
    const gix = Math.min(gnx - 1, Math.max(0, Math.floor((mx - minX) / xyStep)));
    const giy = Math.min(gny - 1, Math.max(0, Math.floor((my - minY) / xyStep)));
    const gi = giy * gnx + gix;
    if (mz < xyMinZ[gi]) {
      xyMinZ[gi] = mz;
      xyMinTri[gi] = t;
    }
  }

  const zBandMax = Math.min(opts.bladeMaxHeightMm, minZ + opts.bladeEdgeBandMm);
  const noTouchClear = Number(opts.noTouchClearanceMm ?? 1.2);
  const lowPts = [];
  for (let giy = 0; giy < gny; giy++) {
    for (let gix = 0; gix < gnx; gix++) {
      const gi = giy * gnx + gix;
      const z = xyMinZ[gi];
      if (z > zBandMax || z < 1.2) continue;
      const t = xyMinTri[gi];
      if (t < 0) continue;
      if (tags && (tags[t] === CLASS_NO_TOUCH_VAL || tags[t] === CLASS_AESTHETIC_VAL)) continue;
      const mx = centroids ? centroids[t * 3] : (positions[t * 9] + positions[t * 9 + 3] + positions[t * 9 + 6]) / 3;
      const my = centroids ? centroids[t * 3 + 1] : (positions[t * 9 + 1] + positions[t * 9 + 4] + positions[t * 9 + 7]) / 3;
      const mz = centroids ? centroids[t * 3 + 2] : (positions[t * 9 + 2] + positions[t * 9 + 5] + positions[t * 9 + 8]) / 3;
      if (tags && pointMinDistFn && pointMinDistFn(grid, mx, my, mz, noTouchClear, CLASS_NO_TOUCH_VAL) < noTouchClear) {
        continue;
      }
      lowPts.push({ x: mx, y: my, z: mz, t, used: false });
    }
  }

  // Deterministic ordering by (z, x, y)
  lowPts.sort((a, b) => (a.z - b.z) || (a.x - b.x) || (a.y - b.y));

  const runs = [];
  for (let i = 0; i < lowPts.length && runs.length < 16; i++) {
    if (lowPts[i].used) continue;
    lowPts[i].used = true;
    const chain = [lowPts[i]];
    let cur = lowPts[i];
    let arcLen = 0;

    const straightMax = Math.max(opts.bladeMaxRunLengthMm, Number(opts.bladeStraightRunMaxLengthMm ?? 140.0));
    while (arcLen < straightMax && chain.length < 120) {
      let bestIdx = -1;
      let bestScore = Infinity;
      let bestDot = 1.0;
      let dirX = 0, dirY = 0;
      if (chain.length >= 2) {
        const prev = chain[chain.length - 2];
        const dl = Math.hypot(cur.x - prev.x, cur.y - prev.y) || 1;
        dirX = (cur.x - prev.x) / dl;
        dirY = (cur.y - prev.y) / dl;
      }
      for (let j = 0; j < lowPts.length; j++) {
        if (lowPts[j].used) continue;
        const dx = lowPts[j].x - cur.x;
        const dy = lowPts[j].y - cur.y;
        const d = Math.hypot(dx, dy);
        if (d < 0.7 || d > 5.0) continue;
        if (Math.abs(lowPts[j].z - cur.z) > 1.1) continue;
        let turnPenalty = 0;
        let dot = 1.0;
        if (chain.length >= 2) {
          dot = (dx / d) * dirX + (dy / d) * dirY;
          if (dot < 0.12) continue;
          // After bladeMaxRunLengthMm, only keep extending straight collinear runs to full edge length
          if (arcLen >= opts.bladeMaxRunLengthMm && dot < 0.96) continue;
          turnPenalty = (1 - dot) * 2.2;
        }
        const score = d + turnPenalty;
        if (score < bestScore) { bestScore = score; bestIdx = j; bestDot = dot; }
      }
      if (bestIdx < 0) break;
      const nxt = lowPts[bestIdx];
      arcLen += Math.hypot(nxt.x - cur.x, nxt.y - cur.y);
      nxt.used = true;
      chain.push(nxt);
      cur = nxt;
      void bestDot;
    }

    if (chain.length >= 2 && arcLen >= Math.max(opts.bladeMinRunLengthMm, 6.0)) {
      const a0 = chain[0], b0 = chain[chain.length - 1];
      const ldx = b0.x - a0.x, ldy = b0.y - a0.y, ldz = b0.z - a0.z;
      const ll2 = ldx * ldx + ldy * ldy + ldz * ldz || 1;
      let maxDev3D = 0;
      for (let pi = 0; pi < chain.length; pi++) {
        const pt = chain[pi];
        const u = Math.max(0, Math.min(1, ((pt.x - a0.x) * ldx + (pt.y - a0.y) * ldy + (pt.z - a0.z) * ldz) / ll2));
        const d = Math.hypot(pt.x - (a0.x + ldx * u), pt.y - (a0.y + ldy * u), pt.z - (a0.z + ldz * u));
        if (d > maxDev3D) maxDev3D = d;
      }
      const chordLen = Math.hypot(ldx, ldy);
      const straightRatio = chordLen / Math.max(1e-6, arcLen);
      // Legacy bottom-chain blades apply only to straight rigid edges (matching geometric straightTol = 0.35 mm)
      if (straightRatio >= 0.85 && maxDev3D <= 0.35) {
        const simplified = simplifyRunPoints(chain, 0.20);
        // Reject duplicate overlapping legacy chains (within 3.5 mm of an accepted run)
        const dup = runs.some((ex) => {
          if (ex.length < 2) return false;
          let hits = 0;
          for (let si = 0; si < simplified.length; si++) {
            const p = simplified[si];
            let minD = Infinity;
            for (let ei = 1; ei < ex.length; ei++) {
              const a = ex[ei - 1], b = ex[ei];
              const dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
              const l2 = dx * dx + dy * dy + dz * dz;
              const u = l2 > 1e-8 ? Math.max(0, Math.min(1, ((p.x - a.x) * dx + (p.y - a.y) * dy + (p.z - a.z) * dz) / l2)) : 0;
              const d = Math.hypot(p.x - a.x - dx * u, p.y - a.y - dy * u, p.z - a.z - dz * u);
              if (d < minD) minD = d;
            }
            if (minD < 3.5) hits++;
          }
          return hits >= Math.ceil(simplified.length * 0.6);
        });
        if (!dup) runs.push(simplified);
      }
    }
  }

  // Fallback for coarse planar rim meshes (box, keycap shell, spacer) where triangle centroids
  // sit too far apart to chain into rim contours: synthesize runs from outer downward rim edges.
  if (runs.length === 0) {
    const rimEdges = [];
    for (let t = 0; t < nTris; t++) {
      if (tags && (tags[t] === CLASS_NO_TOUCH_VAL || tags[t] === CLASS_AESTHETIC_VAL)) continue;
      const b = t * 9;
      const vs = [
        [positions[b], positions[b + 1], positions[b + 2]],
        [positions[b + 3], positions[b + 4], positions[b + 5]],
        [positions[b + 6], positions[b + 7], positions[b + 8]],
      ];
      const ux = vs[1][0] - vs[0][0], uy = vs[1][1] - vs[0][1], uz = vs[1][2] - vs[0][2];
      const vx = vs[2][0] - vs[0][0], vy = vs[2][1] - vs[0][1], vz = vs[2][2] - vs[0][2];
      let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
      const len = Math.hypot(nx, ny, nz);
      if (len < 1e-7) continue;
      nz /= len;
      if (nz > -0.45) continue;
      for (let e = 0; e < 3; e++) {
        const p0 = vs[e], p1 = vs[(e + 1) % 3];
        if (p0[2] > zBandMax || p1[2] > zBandMax) continue;
        if (p0[2] < 1.2 || p1[2] < 1.2) continue;
        const eLen = Math.hypot(p1[0] - p0[0], p1[1] - p0[1]);
        if (eLen < opts.bladeMinRunLengthMm) continue;
        rimEdges.push({ p0, p1, eLen, t, zAvg: 0.5 * (p0[2] + p1[2]) });
      }
    }
    const eKey = (p) => Math.round(p[0] * 100) + "," + Math.round(p[1] * 100) + "," + Math.round(p[2] * 100);
    const eCount = new Map();
    for (let i = 0; i < rimEdges.length; i++) {
      const k0 = eKey(rimEdges[i].p0), k1 = eKey(rimEdges[i].p1);
      const key = k0 < k1 ? k0 + "|" + k1 : k1 + "|" + k0;
      eCount.set(key, (eCount.get(key) || 0) + 1);
    }
    const seen = new Set();
    const boundaryEdges = [];
    for (let i = 0; i < rimEdges.length; i++) {
      const re = rimEdges[i];
      const k0 = eKey(re.p0), k1 = eKey(re.p1);
      const key = k0 < k1 ? k0 + "|" + k1 : k1 + "|" + k0;
      if ((eCount.get(key) || 0) >= 2) continue;
      if (seen.has(key)) continue;
      seen.add(key);
      boundaryEdges.push(re);
    }
    // Merge collinear/near-collinear boundary edges so straight rims get FULL single-blade coverage
    const mergedChains = mergeCollinearRimEdges(boundaryEdges, 8.0, 0.65, 0.65);
    const straightMax = Math.max(opts.bladeMaxRunLengthMm, Number(opts.bladeStraightRunMaxLengthMm ?? 140.0));
    for (let i = 0; i < mergedChains.length && runs.length < 12; i++) {
      const re = mergedChains[i];
      const totalLen = Math.hypot(re.p1[0] - re.p0[0], re.p1[1] - re.p0[1]);
      if (totalLen < opts.bladeMinRunLengthMm) continue;
      // Only split if exceeding straightMax (140 mm default); keep full straight length intact
      const pieces = Math.max(1, Math.ceil(totalLen / straightMax));
      for (let pi = 0; pi < pieces && runs.length < 12; pi++) {
        const fA = pi / pieces + (pieces > 1 ? 0.01 : 0.02);
        const fB = (pi + 1) / pieces - (pieces > 1 ? 0.01 : 0.02);
        const pLen = totalLen * (fB - fA);
        if (pLen < opts.bladeMinRunLengthMm) continue;
        const steps = Math.max(2, Math.min(48, Math.ceil(pLen / 2.5)));
        const pts = [];
        let blocked = false;
        for (let s = 0; s <= steps; s++) {
          const f = fA + (fB - fA) * (s / steps);
          const x = re.p0[0] + (re.p1[0] - re.p0[0]) * f;
          const y = re.p0[1] + (re.p1[1] - re.p0[1]) * f;
          const z = re.p0[2] + (re.p1[2] - re.p0[2]) * f;
          if (tags && pointMinDistFn && pointMinDistFn(grid, x, y, z, noTouchClear, CLASS_NO_TOUCH_VAL) < noTouchClear) {
            blocked = true; break;
          }
          pts.push({ x, y, z, t: re.t });
        }
        if (!blocked && pts.length >= 2) runs.push(pts);
      }
    }
  }

  // Additional qualifying geometric edges at any height, including edges running diagonally
  // upward away from the build plate. Existing bottom-rim runs are kept; new edges are added
  // only where no existing blade run already covers them.
  const geoRuns = detectGeometricEdgeRuns(grid, opts, pointMinDistFn);
  const runSegDist = (p, a, b) => {
    const dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
    const L2 = dx * dx + dy * dy + dz * dz;
    const t = Math.max(0, Math.min(1, ((p.x - a.x) * dx + (p.y - a.y) * dy + (p.z - a.z) * dz) / (L2 || 1)));
    return Math.hypot(p.x - a.x - dx * t, p.y - a.y - dy * t, p.z - a.z - dz * t);
  };
  const coveredBy = (p, run) => {
    let best = Infinity;
    for (let i = 1; i < run.length; i++) best = Math.min(best, runSegDist(p, run[i - 1], run[i]));
    return best;
  };
  for (const g of geoRuns) {
    const a = g[0], b = g[g.length - 1];
    const samples = [];
    for (let k = 0; k <= 6; k++) {
      const f = k / 6;
      samples.push({ x: a.x + (b.x - a.x) * f, y: a.y + (b.y - a.y) * f, z: a.z + (b.z - a.z) * f });
    }
    const covered = runs.some((run) => {
      if (run.length < 2) return false;
      const near = samples.filter((p) => coveredBy(p, run) < 2.0).length;
      return near >= 5;
    });
    if (!covered) {
      // Drop any shorter/overlapping legacy bottom-rim run superseded by this geometric run
      for (let ri = runs.length - 1; ri >= 0; ri--) {
        const ex = runs[ri];
        if (ex.geometricEdge || ex.length < 2) continue;
        let exHits = 0;
        for (let ei = 0; ei < ex.length; ei++) {
          if (coveredBy(ex[ei], g) < 2.5) exHits++;
        }
        if (exHits >= Math.ceil(ex.length * 0.6)) runs.splice(ri, 1);
      }
      g.geometricEdge = true;
      runs.push(g);
    }
  }

  // Drop steep self-supporting geometric edge runs after coverage suppression so
  // removing a blade does not uncover a chamfer/fillet duplicate beside it.
  const selfSupFilter = opts.bladeSelfSupportFilter !== false;
  const selfSupSlopeDeg = Number(opts.bladeSelfSupportEdgeSlopeDeg ?? 56.0);
  const selfSupFaceNz = Number(opts.bladeSelfSupportFaceNz ?? 0.707);
  if (
    selfSupFilter &&
    Number.isFinite(selfSupSlopeDeg) && selfSupSlopeDeg > 0 && selfSupSlopeDeg < 90 &&
    Number.isFinite(selfSupFaceNz) && selfSupFaceNz > 0
  ) {
    return trimCollidingBladeEnds(extendNearHorizontalBladeRuns(runs.filter((g) => {
      if (!g.geometricEdge || !Number.isFinite(g.maxAbsFaceNz) || g.maxAbsFaceNz >= selfSupFaceNz) return true;
      const a = g[0], b = g[g.length - 1];
      const runSlopeDeg = Math.atan2(Math.abs(b.z - a.z), Math.hypot(b.x - a.x, b.y - a.y)) / DEG;
      return runSlopeDeg <= selfSupSlopeDeg;
    }), grid, opts, pointMinDistFn), grid, opts, pointMinDistFn);
  }

  return trimCollidingBladeEnds(extendNearHorizontalBladeRuns(runs, grid, opts, pointMinDistFn), grid, opts, pointMinDistFn);
}


// Trim blade run ends that sit directly above a concave part wall (e.g. an inside L-corner)
// where dropping the vertical blade spine would slice into the lower part leg.
function trimCollidingBladeEnds(runs, grid, opts, pointMinDistFn) {
  if (!grid || typeof pointMinDistFn !== "function" || !Array.isArray(runs) || !runs.length) return runs;
  const minLen = Math.max(2.0, Number(opts.bladeMinRunLengthMm ?? 5.0));
  const out = [];
  for (const run of runs) {
    if (!run || run.length < 2) { out.push(run); continue; }
    const sArr = polylineMetrics(run);
    const L = sArr[sArr.length - 1];
    if (L < minLen + 0.5) { out.push(run); continue; }
    const isClear = (s) => {
      const p = samplePolyline(run, sArr, s);
      if (p.z < 3.5) return true; // low raft-fed run near plate
      const d1 = pointMinDistFn(grid, p.x, p.y, p.z - 1.2, 3.0, -1);
      const d2 = pointMinDistFn(grid, p.x, p.y, p.z - 2.0, 3.0, -1);
      const d3 = pointMinDistFn(grid, p.x, p.y, p.z - 2.75, 3.0, -1);
      if (d2 < 0.55 || d3 < 0.75) return false;
      if (Number.isFinite(d1) && Number.isFinite(d3) && d3 < d1 - 0.08) return false;
      return true;
    };
    const maxTrim = Math.min(6.0, L * 0.25);
    let s0 = 0;
    while (s0 < maxTrim && !isClear(s0)) s0 += 0.5;
    let s1 = L;
    while (L - s1 < maxTrim && s1 > s0 + minLen && !isClear(s1)) s1 -= 0.5;
    if (s0 === 0 && s1 === L) { out.push(run); continue; }
    if (s1 - s0 < minLen) continue;
    const trimmed = [];
    trimmed.push(samplePolyline(run, sArr, s0));
    for (let i = 0; i < run.length; i++) {
      if (sArr[i] > s0 + 0.05 && sArr[i] < s1 - 0.05) trimmed.push(run[i]);
    }
    trimmed.push(samplePolyline(run, sArr, s1));
    if (run.geometricEdge) trimmed.geometricEdge = true;
    if (run.maxAbsFaceNz !== undefined) trimmed.maxAbsFaceNz = run.maxAbsFaceNz;
    if (run.overrunExtended) trimmed.overrunExtended = run.overrunExtended;
    if (run.nearHorizontalOverrun) trimmed.nearHorizontalOverrun = run.nearHorizontalOverrun;
    out.push(trimmed);
  }
  // Where the blade edge actually meets the part. Stored overrun length includes the
  // part shortfall, so it is not the contact end. Only overrun runs are measured.
  for (const run of out) {
    if (!run || !run.nearHorizontalOverrun || run.length < 2) continue;
    const sArr = polylineMetrics(run);
    const L = sArr[sArr.length - 1];
    if (!(L > 1)) continue;
    const contactTol = 0.15;
    const dist = (q) => {
      const p = samplePolyline(run, sArr, q);
      return pointMinDistFn(grid, p.x, p.y, p.z, 3.0, -1);
    };
    const n = Math.max(1, Math.ceil(L / 0.1));
    // Use the longest contiguous contact span so isolated near points do not extend it.
    let best = null, curStart = -1, prevOn = false;
    for (let i = 0; i <= n; i++) {
      const q = L * i / n;
      const on = dist(q) < contactTol;
      if (on && !prevOn) curStart = q;
      if (prevOn && !on || on && i === n) {
        const endQ = on ? q : L * (i - 1) / n;
        if (!best || endQ - curStart > best[1] - best[0]) best = [curStart, endQ];
      }
      prevOn = on;
    }
    if (best && best[1] - best[0] > 1.0) {
      const refine = (inside, outside) => {
        for (let k = 0; k < 6; k++) {
          const mid = 0.5 * (inside + outside);
          if (dist(mid) < contactTol) inside = mid; else outside = mid;
        }
        return inside;
      };
      let [c0, c1] = best;
      if (c0 > 0) c0 = refine(c0, Math.max(0, c0 - L / n));
      if (c1 < L) c1 = refine(c1, Math.min(L, c1 + L / n));
      run.partContactSpanS = { s0: Number(c0.toFixed(3)), s1: Number(c1.toFixed(3)) };
    }
  }
  return out;
}

// Build notched blade descriptor + feed anchor plan for a single contour run.
export function planNotchedBladeRun(runPts, rawOpts = {}, runId = 0, raftZTop = 0.8) {
  const opts = resolveBladeOptions(rawOpts);
  const sArr = polylineMetrics(runPts);
  const lengthMm = sArr[sArr.length - 1];
  if (lengthMm < opts.bladeMinRunLengthMm) return null;

  const tw = Math.max(0.15, Number(opts.bladeThicknessMm));
  const cw = Math.max(0.10, Number(opts.bladeContactWidthMm));
  const nw = Math.max(0.06, Math.min(tw, Number(opts.bladeNeckWidthMm)));
  const neckOff = Math.max(0.04, Number(opts.bladeNeckOffsetMm));
  const embed = Math.max(0.02, Number(opts.bladeContactEmbedMm));
  const flareTan = Math.tan(Math.max(25, Math.min(75, Number(opts.bladeFlareAngleDeg))) * DEG);
  const flareH = Math.max(0.08, ((tw - nw) * 0.5) / flareTan);
  const notchDepth = Math.max(0.15, Number(opts.bladeNotchDepthMm));
  const flankDeg = Math.max(25, Math.min(80, Number(opts.bladeNotchFlankDeg)));
  const flankTan = Math.tan(flankDeg * DEG);
  const spineH = Math.max(0.60, Number(opts.bladeSpineHeightMm));
  const spineW = Math.max(tw, Number(opts.bladeSpineWidthMm));

  let minRunZ = Infinity, maxRunZ = -Infinity;
  for (let i = 0; i < runPts.length; i++) {
    if (runPts[i].z < minRunZ) minRunZ = runPts[i].z;
    if (runPts[i].z > maxRunZ) maxRunZ = runPts[i].z;
  }

  // Spine vertical placement: below neck + notch relief, or seated into raft when very low.
  const notchBottomOffset = neckOff + notchDepth;
  const naturalSpineTopOffset = notchBottomOffset;
  const naturalMinSpineBot = minRunZ - naturalSpineTopOffset - spineH;
  const directRaftThreshold = raftZTop + Math.max(1.2, Number(opts.bladeMinTreeHeightMm));
  const feedMode = naturalMinSpineBot >= directRaftThreshold ? "tree" : "raft";

  // Tooth layout centered cleanly along [0, lengthMm]
  const toothW = Math.max(0.25, Number(opts.bladeToothWidthMm));
  const pitch = Math.max(toothW + 0.35, Number(opts.bladeToothPitchMm));
  const maxTeeth = Math.max(1, Math.floor((lengthMm - toothW) / pitch) + 1);
  const span = (maxTeeth - 1) * pitch;
  const sStart = (lengthMm - span) * 0.5;
  const teeth = [];
  for (let i = 0; i < maxTeeth; i++) {
    const sc = sStart + i * pitch;
    const s0 = Math.max(0.05, sc - toothW * 0.5);
    const s1 = Math.min(lengthMm - 0.05, sc + toothW * 0.5);
    if (s1 - s0 < 0.20) continue;
    const pMid = samplePolyline(runPts, sArr, sc);
    // V-notch flank flare at tooth base (trapezoidal tooth profile widens below the neck)
    const zEdge = pMid.z;
    // 45 deg V-notch flank (blades_v10.py): the tooth widens from the fracture neck down to the
    // flare level; horizontal run per side = vertical flank span / tan(flank angle from horizontal).
    const zNeckT = zEdge - neckOff;
    const zSpineTopT = feedMode === "raft"
      ? Math.max(raftZTop + 0.35, Math.min(zEdge - neckOff - 0.25, zEdge - naturalSpineTopOffset))
      : (zEdge - naturalSpineTopOffset);
    const zFlareT = Math.max(zSpineTopT + 0.05, zEdge - neckOff - flareH);
    const flankVertSpan = Math.max(0.04, zNeckT - zFlareT);
    const flankRun = Math.min(0.45 * (pitch - toothW), flankVertSpan / flankTan);
    const baseS0 = Math.max(0.02, s0 - flankRun);
    const baseS1 = Math.min(lengthMm - 0.02, s1 + flankRun);
    const zSpineTop = feedMode === "raft"
      ? Math.max(raftZTop + 0.35, Math.min(zEdge - neckOff - 0.25, zEdge - naturalSpineTopOffset))
      : (zEdge - naturalSpineTopOffset);
    const actualNotchDepth = Math.max(0.08, (zEdge - neckOff) - zSpineTop);
    teeth.push({
      s0, s1, sc, baseS0, baseS1,
      x: pMid.x, y: pMid.y, z: zEdge,
      nx: pMid.nx, ny: pMid.ny,
      tx: pMid.tx, ty: pMid.ty,
      zCrest: zEdge + embed,
      zNeck: zEdge - neckOff,
      zFlare: Math.max(zSpineTop + 0.05, zEdge - neckOff - flareH),
      zBase: zSpineTop - 0.12, // slight overlap into continuous spine rail for watertight union
      actualNotchDepth,
    });
  }
  if (!teeth.length) return null;

  // Spine samples matching polyline vertices
  const spineSamples = [];
  for (let i = 0; i < runPts.length; i++) {
    const p = samplePolyline(runPts, sArr, sArr[i]);
    const zTop = feedMode === "raft"
      ? Math.max(raftZTop + 0.35, Math.min(p.z - neckOff - 0.25, p.z - naturalSpineTopOffset))
      : (p.z - naturalSpineTopOffset);
    const zBot = feedMode === "raft"
      ? Math.max(0.0, raftZTop - 0.20) // overlaps directly into outward-flared raft
      : (zTop - spineH);
    spineSamples.push({
      s: sArr[i],
      x: p.x, y: p.y, zEdge: p.z,
      nx: p.nx, ny: p.ny,
      tx: p.tx, ty: p.ty,
      zTop,
      zBot,
    });
  }

  // Sparse feed anchor points along spine (NOT one per tooth -> zero picket fence!)
  const feedAnchors = [];
  if (feedMode === "tree") {
    // Denser spine feeds: anchors sit right at both spine ends and no span along the spine
    // exceeds ~5 mm, so the bottom rail never starts as a floating island or long overhang.
    const feedStep = Math.min(5.0, Math.max(3.0, Number(opts.bladeSpineFeedMaxSpanMm ?? 5.0)));
    const endInset = Math.min(0.35, lengthMm * 0.03);
    const s0 = endInset;
    const s1 = Math.max(s0, lengthMm - endInset);
    const nInt = Math.max(1, Math.ceil((s1 - s0) / feedStep - 1e-6));
    const nFeeds = nInt + 1;
    for (let f = 0; f < nFeeds; f++) {
      const fs = nFeeds === 1 ? lengthMm * 0.5 : s0 + (s1 - s0) * (f / nInt);
      const p = samplePolyline(runPts, sArr, fs);
      const zTop = p.z - naturalSpineTopOffset;
      const zBot = zTop - spineH;
      feedAnchors.push({
        id: f,
        bladeId: runId,
        x: p.x,
        y: p.y,
        z: zBot + 0.02, // flush with spine bottom so blade never prints a floating lip below its branch
        s: fs,
        trunkIds: [],
      });
    }
    // Guarantee the lowest spine sample has a direct anchor underneath (prevents mid-air spine start islands)
    let minSpIdx = 0;
    for (let i = 1; i < spineSamples.length; i++) {
      if (spineSamples[i].zBot < spineSamples[minSpIdx].zBot) minSpIdx = i;
    }
    const lowSp = spineSamples[minSpIdx];
    const hasLowAnc = feedAnchors.some((a) => Math.abs(a.s - lowSp.s) < 1.6 && a.z <= lowSp.zBot + 0.06);
    if (!hasLowAnc) {
      feedAnchors.push({
        id: feedAnchors.length,
        bladeId: runId,
        x: lowSp.x,
        y: lowSp.y,
        z: lowSp.zBot + 0.02,
        s: lowSp.s,
        trunkIds: [],
      });
    }
    feedAnchors.sort((a, b) => a.s - b.s);
    for (let i = 0; i < feedAnchors.length; i++) feedAnchors[i].id = i;
  } else {
    // Low direct-raft blade anchors both ends to the raft hull generator
    const p0 = spineSamples[0], p1 = spineSamples[spineSamples.length - 1];
    feedAnchors.push({ id: 0, bladeId: runId, x: p0.x, y: p0.y, z: 0, s: 0, trunkIds: [] });
    feedAnchors.push({ id: 1, bladeId: runId, x: p1.x, y: p1.y, z: 0, s: lengthMm, trunkIds: [] });
  }

  const pStart = runPts[0];
  const pEnd = runPts[runPts.length - 1];
  const dutyCycle = Math.min(1.0, (teeth.length * toothW) / Math.max(lengthMm, 0.1));
  const avgNotchDepth = teeth.reduce((a, t) => a + t.actualNotchDepth, 0) / teeth.length;
  const estLineForce = Math.min(opts.bladeMaxLineForceNPerMm, 0.36 * (cw + nw) * dutyCycle * 2.2);
  const effectiveNeckAreaMm2 = teeth.length * toothW * nw;

  // Directional end detection: low-Z end gets the crack-stop hole (anchor corner);
  // high-Z end gets the 18 deg crack-starter wedge end cut (peel-start / break-off trigger).
  // When both ends are level (e.g. horizontal box rim), tie-break deterministically toward smaller X then Y.
  const lowEndIndex = (pStart.z < pEnd.z - 1e-3)
    ? 0
    : (pEnd.z < pStart.z - 1e-3)
      ? 1
      : ((pStart.x < pEnd.x - 1e-3) || (Math.abs(pStart.x - pEnd.x) <= 1e-3 && pStart.y <= pEnd.y))
        ? 0
        : 1;
  const highEndIndex = lowEndIndex === 0 ? 1 : 0;

  // Low-side crack-stop hole (blades_b5.py:93-95: R0.20 just under the fracture neck, inside the low-Z end tooth)
  const csR = Math.max(0.10, Number(opts.bladeCrackStopRadiusMm ?? 0.20));
  const csClear = Math.max(0.04, Number(opts.bladeCrackStopNeckClearMm ?? 0.05));
  const csSides = Math.max(8, Math.round(Number(opts.bladeCrackStopSides ?? 12)));
  const lowToothIdx = lowEndIndex === 0 ? 0 : (teeth.length - 1);
  const highToothIdx = highEndIndex === 0 ? 0 : (teeth.length - 1);
  const lowTooth = teeth[lowToothIdx];
  const csOff = Math.max(csR + 0.35, Math.min(lengthMm * 0.35, Number(opts.bladeCrackStopOffsetMm ?? 1.00)));
  const csS = lowTooth ? lowTooth.sc : (lowEndIndex === 0 ? csOff : (lengthMm - csOff));
  const csSample = samplePolyline(runPts, sArr, csS);
  const csSpineTop = feedMode === "raft"
    ? Math.max(raftZTop + 0.35, Math.min(csSample.z - neckOff - 0.25, csSample.z - naturalSpineTopOffset))
    : (csSample.z - naturalSpineTopOffset);
  const csSpineBot = feedMode === "raft"
    ? Math.max(0.0, raftZTop - 0.20)
    : (csSpineTop - spineH);
  const csZ = lowTooth
    ? Math.max(lowTooth.zBase + csR + 0.14, lowTooth.zNeck - csClear - csR)
    : Math.max(csSpineBot + csR + 0.20, Math.min(csSpineTop - csR - 0.16, csSpineTop - Number(opts.bladeCrackStopTopMarginMm ?? 0.30) - csR));
  if (lowTooth) {
    lowTooth.hasCrackStopHole = true;
    lowTooth.holeRole = "low_z_anchor";
    lowTooth.crackStopRadiusMm = csR;
    lowTooth.crackStopNeckClearMm = csClear;
    lowTooth.crackStopSides = csSides;
    lowTooth.crackStopZ = csZ;
  }

  // Curve / corner transition crack-stop holes (arrest break-off cracks where a straight edge meets a curve/bend)
  const curveMinTurnDeg = Math.max(8.0, Number(opts.bladeCurveCrackStopAngleDeg ?? 15.0));
  const curveMinSpacingMm = Math.max(2.5, Number(opts.bladeCurveCrackStopSpacingMm ?? 4.0));
  const curveTransitions = detectCurveTransitions(runPts, sArr, curveMinTurnDeg, curveMinSpacingMm);
  const curveCrackStopHoles = [];
  const usedHoleTeeth = new Set([lowToothIdx, highToothIdx]);
  for (let ci = 0; ci < curveTransitions.length; ci++) {
    const tr = curveTransitions[ci];
    let bestTi = -1;
    let bestDist = Infinity;
    for (let ti = 0; ti < teeth.length; ti++) {
      if (usedHoleTeeth.has(ti)) continue;
      const d = Math.abs(teeth[ti].sc - tr.s);
      if (d < bestDist) { bestDist = d; bestTi = ti; }
    }
    if (bestTi < 0 || bestDist > Math.max(2.8, pitch * 1.25)) continue;
    usedHoleTeeth.add(bestTi);
    const ct = teeth[bestTi];
    const ctZ = Math.max(ct.zBase + csR + 0.14, ct.zNeck - csClear - csR);
    ct.hasCrackStopHole = true;
    ct.holeRole = "curve_corner";
    ct.turnAngleDeg = tr.turnAngleDeg;
    ct.crackStopRadiusMm = csR;
    ct.crackStopNeckClearMm = csClear;
    ct.crackStopSides = csSides;
    ct.crackStopZ = ctZ;
    curveCrackStopHoles.push({
      endRole: "curve_corner",
      toothIndex: bestTi,
      s: Number(ct.sc.toFixed(3)),
      radiusMm: Number(csR.toFixed(3)),
      neckClearMm: Number(csClear.toFixed(3)),
      turnAngleDeg: tr.turnAngleDeg,
      position: [Number(ct.x.toFixed(3)), Number(ct.y.toFixed(3)), Number(ctZ.toFixed(3))],
    });
  }

  const crackStopHole = {
    count: 1 + curveCrackStopHoles.length,
    anchorCount: 1,
    curveCount: curveCrackStopHoles.length,
    endIndex: lowEndIndex,
    endRole: "low_z_anchor",
    s: Number(csS.toFixed(3)),
    radiusMm: Number(csR.toFixed(3)),
    neckClearMm: Number(csClear.toFixed(3)),
    offsetFromEndMm: Number(Math.min(csOff, lowEndIndex === 0 ? csS : (lengthMm - csS)).toFixed(3)),
    sides: csSides,
    position: [Number((lowTooth ? lowTooth.x : csSample.x).toFixed(3)), Number((lowTooth ? lowTooth.y : csSample.y).toFixed(3)), Number(csZ.toFixed(3))],
    tx: lowTooth ? lowTooth.tx : csSample.tx,
    ty: lowTooth ? lowTooth.ty : csSample.ty,
    nx: lowTooth ? lowTooth.nx : csSample.nx,
    ny: lowTooth ? lowTooth.ny : csSample.ny,
    spineTopZ: csSpineTop,
    spineBotZ: csSpineBot,
    spanStartS: Number(Math.max(0.05, csS - Math.max(0.75, csR * 3.5)).toFixed(3)),
    spanEndS: Number(Math.min(lengthMm - 0.05, csS + Math.max(0.75, csR * 3.5)).toFixed(3)),
  };

  // Crack-starter layout. A blade whose lowest contact point is interior (both ends rise away
  // from it, e.g. a corner-wrapped blade) gets an 18 deg crack-starter wedge at BOTH high ends.
  // A one-direction blade gets one starter at its high-Z end.
  const highEndPt = highEndIndex === 0 ? pStart : pEnd;
  const lowEndPt = lowEndIndex === 0 ? pStart : pEnd;
  let interiorLowS = null;
  {
    let minZ = Infinity, minS = null;
    const nSamp = Math.max(40, Math.ceil(lengthMm / 0.1));
    for (let k = 0; k <= nSamp; k++) {
      const ss = (lengthMm * k) / nSamp;
      const q = samplePolyline(runPts, sArr, ss);
      if (q.z < minZ) { minZ = q.z; minS = ss; }
    }
    const endMargin = Math.max(1.5, lengthMm * 0.12);
    if (minS !== null && minS > endMargin && minS < lengthMm - endMargin && pStart.z - minZ > 0.6 && pEnd.z - minZ > 0.6) interiorLowS = minS;
  }
  const bothEndsHigh = interiorLowS !== null || (Boolean(runPts.cornerWrapped) && Math.abs(pStart.z - pEnd.z) <= 1.0 && lengthMm > 8);
  if (bothEndsHigh && interiorLowS === null) interiorLowS = lengthMm * 0.5;

  // Starter size: 2.0 mm along the contact at 18 deg from the contact plane (owner keycap design).
  // Short blades scale the starter down so contact and the crack stops stay intact.
  const wedgeDeg = Math.max(10.0, Math.min(35.0, Number(opts.bladeCrackStarterDeg ?? 18.0)));
  const wedgeNom = Math.max(0.6, Number(opts.bladeCrackStarterLenMm ?? 2.0));
  const slopeAt = (s) => {
    const a = samplePolyline(runPts, sArr, Math.max(0, s - 0.5)), b = samplePolyline(runPts, sArr, Math.min(lengthMm, s + 0.5));
    const ds = Math.hypot(b.x - a.x, b.y - a.y);
    return ds > 1e-6 ? (b.z - a.z) / ds : 0;
  };
  const starterEnds = bothEndsHigh ? [0, 1] : [highEndIndex];
  const crackStarterEnds = starterEnds.map((ei) => {
    const slope = slopeAt(ei === 0 ? Math.min(lengthMm, 1.0) : Math.max(0, lengthMm - 1.0));
    const cosA = 1 / Math.sqrt(1 + slope * slope);
    let lenContact = Math.min(wedgeNom, lengthMm * (bothEndsHigh ? 0.16 : 0.28) / Math.max(0.3, cosA));
    lenContact = Math.max(0.5, lenContact);
    const lenS = lenContact * cosA;
    const pt = ei === 0 ? pStart : pEnd;
    return {
      endIndex: ei,
      endRole: "high_z_free_lip",
      sStart: Number((ei === 0 ? 0 : lengthMm - lenS).toFixed(3)),
      sEnd: Number((ei === 0 ? lenS : lengthMm).toFixed(3)),
      angleDeg: Number(wedgeDeg.toFixed(1)),
      lengthMm: Number(lenContact.toFixed(3)),
      lengthAlongSMm: Number(lenS.toFixed(3)),
      dropMm: Number((lenContact * Math.sin(wedgeDeg * DEG)).toFixed(3)),
      gapNormalMm: Number((lenContact * Math.sin(wedgeDeg * DEG)).toFixed(3)),
      contactSlope: Number(slope.toFixed(4)),
      position: [Number(pt.x.toFixed(3)), Number(pt.y.toFixed(3)), Number(pt.z.toFixed(3))],
    };
  });
  const primaryStarter = crackStarterEnds.find((w) => w.endIndex === highEndIndex) || crackStarterEnds[0];
  const crackStarterEndCut = { count: crackStarterEnds.length, ...primaryStarter };
  crackStarterEndCut.count = crackStarterEnds.length;

  // Crack-stop layout: D-shaped notches opening on the contact plane (flat top on the contact
  // plane, round bottom). Interior-low blades: one on each side of the lowest point, leaving the
  // lowest corner itself solid. One-direction blades: one on the low-Z side.
  const dR = csR;
  const dDrop = Math.max(0.0, Number(opts.bladeCrackStopCenterDropMm ?? 0.05));
  const crackStopNotches = [];
  if (bothEndsHigh) {
    const flank = Math.max(dR + 0.3, Number(opts.bladeCornerCrackStopFlankMm ?? 0.58));
    for (const sgn of [-1, 1]) {
      const sn = interiorLowS + sgn * flank;
      if (sn > dR + 0.3 && sn < lengthMm - dR - 0.3) crackStopNotches.push({ s: Number(sn.toFixed(3)), r: dR, centerDropMm: dDrop, role: "corner_flank" });
    }
    const near = crackStopNotches[0];
    if (near) {
      crackStopHole.s = near.s;
      crackStopHole.endRole = "corner_flank";
      crackStopHole.endIndex = null;
      crackStopHole.offsetFromEndMm = Number(Math.abs(near.s - interiorLowS).toFixed(3));
    }
  } else {
    crackStopNotches.push({ s: Number(csS.toFixed(3)), r: dR, centerDropMm: dDrop, role: "low_z_anchor" });
  }
  for (const h of curveCrackStopHoles) {
    if (crackStopNotches.some((n) => Math.abs(n.s - h.s) < 2.0)) continue;
    if (crackStarterEnds.some((w) => h.s > w.sStart - 0.4 && h.s < w.sEnd + 0.4)) continue;
    crackStopNotches.push({ s: h.s, r: h.radiusMm, centerDropMm: dDrop, role: "curve_corner" });
  }
  // Crack-stop positions are distances along the contact edge (3D arc), not horizontal
  // arc length, so a sloped edge does not stretch the flank spacing. A low-side stop that
  // would land on a near-horizontal overrun (outside the part) moves onto the part, the
  // same edge distance inside the low contact end.
  {
    const arc = [0];
    for (let i = 1; i < runPts.length; i++) {
      arc.push(arc[i - 1] + Math.hypot(runPts[i].x - runPts[i - 1].x, runPts[i].y - runPts[i - 1].y, runPts[i].z - runPts[i - 1].z));
    }
    const sToArc = (s) => {
      const q = Math.max(0, Math.min(lengthMm, s));
      let i = 0;
      while (i < sArr.length - 2 && sArr[i + 1] < q) i++;
      const ds = sArr[i + 1] - sArr[i];
      const f = ds > 1e-9 ? (q - sArr[i]) / ds : 0;
      return arc[i] + (arc[i + 1] - arc[i]) * f;
    };
    const arcToS = (a) => {
      const q = Math.max(0, Math.min(arc[arc.length - 1], a));
      let i = 0;
      while (i < arc.length - 2 && arc[i + 1] < q) i++;
      const da = arc[i + 1] - arc[i];
      const f = da > 1e-9 ? (q - arc[i]) / da : 0;
      return sArr[i] + (sArr[i + 1] - sArr[i]) * f;
    };
    const ov = runPts.nearHorizontalOverrun || null;
    const ovStart = ov ? Math.max(0, Number(ov.startMm) || 0) : 0;
    const ovEnd = ov ? Math.max(0, Number(ov.endMm) || 0) : 0;
    const arcTotal = arc[arc.length - 1];
    if (bothEndsHigh && interiorLowS !== null) {
      const flank = Math.max(dR + 0.3, Number(opts.bladeCornerCrackStopFlankMm ?? 0.58));
      const aLow = sToArc(interiorLowS);
      for (const n of crackStopNotches) {
        if (n.role !== "corner_flank") continue;
        const sgn = n.s < interiorLowS ? -1 : 1;
        const sn = arcToS(aLow + sgn * flank);
        if (sn > dR + 0.3 && sn < lengthMm - dR - 0.3) n.s = Number(sn.toFixed(3));
      }
    }
    for (const n of crackStopNotches) {
      if (n.role !== "low_z_anchor") continue;
      const lowAtStart = lowEndIndex === 0;
      const ovLow = lowAtStart ? ovStart : ovEnd;
      if (ovLow < 0.3) continue;
      const contactEndArc = lowAtStart ? ovLow : arcTotal - ovLow;
      const inset = lowAtStart ? sToArc(n.s) : arcTotal - sToArc(n.s);
      const wantArc = lowAtStart ? contactEndArc + Math.max(inset, dR + 0.45) : contactEndArc - Math.max(inset, dR + 0.45);
      const sn = arcToS(wantArc);
      if (sn > dR + 0.3 && sn < lengthMm - dR - 0.3) {
        n.s = Number(sn.toFixed(3));
        n.movedOffOverrunMm = Number(ovLow.toFixed(2));
      }
    }
    // Drop a curve stop that now sits on an overrun, or inside a starter wedge.
    for (let i = crackStopNotches.length - 1; i >= 0; i--) {
      const n = crackStopNotches[i];
      if (n.role !== "curve_corner") continue;
      const a = sToArc(n.s);
      if ((ovStart > 0.3 && a < ovStart + dR) || (ovEnd > 0.3 && a > arcTotal - ovEnd - dR)) crackStopNotches.splice(i, 1);
    }
  }

  // Overrun ends: the wedge is a void under the part. Its apex sits one wedge length
  // inside the actual contact end, and the wedge opens at that end. Beyond it the
  // overrun remains as a free lip. Use the final crack-stop positions to clamp short spans.
  const contactSpan = runPts.partContactSpanS || null;
  if (contactSpan && runPts.nearHorizontalOverrun) {
    const arc = [0];
    for (let i = 1; i < runPts.length; i++) {
      arc.push(arc[i - 1] + Math.hypot(runPts[i].x - runPts[i - 1].x, runPts[i].y - runPts[i - 1].y, runPts[i].z - runPts[i - 1].z));
    }
    const interp = (from, to, v) => {
      const q = Math.max(from[0], Math.min(from[from.length - 1], v));
      let i = 0;
      while (i < from.length - 2 && from[i + 1] < q) i++;
      const d = from[i + 1] - from[i];
      const f = d > 1e-9 ? (q - from[i]) / d : 0;
      return to[i] + (to[i + 1] - to[i]) * f;
    };
    const toArc = (v) => interp(sArr, arc, v);
    const toS = (v) => interp(arc, sArr, v);
    const ov = runPts.nearHorizontalOverrun;
    const c0 = Math.max(0, contactSpan.s0), c1 = Math.min(lengthMm, contactSpan.s1);
    const a0 = toArc(c0), a1 = toArc(c1);
    let changed = false;
    for (const w of crackStarterEnds) {
      const atStart = w.endIndex === 0;
      const overrun = Number(atStart ? ov.startMm : ov.endMm) || 0;
      if (!(overrun > 0)) continue;
      const outside = atStart ? w.sStart < c0 - 0.01 : w.sEnd > c1 + 0.01;
      if (!outside) continue;
      const dir = atStart ? 1 : -1;
      const outer = atStart ? c0 : c1;
      const outerArc = toArc(outer);
      // Keep some of the contact span solid; share the span when both ends have starters.
      const others = crackStarterEnds.some((o) => o !== w);
      let available = (a1 - a0) * (bothEndsHigh || others ? 0.35 : 0.5);
      for (const h of crackStopNotches) {
        const ha = toArc(h.s);
        const inward = (ha - outerArc) * dir;
        if (inward < 0) continue;
        const room = inward - (Number(h.r) || dR) - 0.4;
        available = Math.min(available, room);
      }
      const len = Math.min(Number(w.lengthMm) || wedgeNom, available);
      if (!(len > 0.05)) continue;
      const apex = toS(outerArc + dir * len);
      // Use the slope across the relocated wedge itself.
      const p0 = samplePolyline(runPts, sArr, Math.min(apex, outer));
      const p1 = samplePolyline(runPts, sArr, Math.max(apex, outer));
      const dh = Math.hypot(p1.x - p0.x, p1.y - p0.y);
      const slope = dh > 1e-6 ? (p1.z - p0.z) / dh : w.contactSlope;
      Object.assign(w, {
        sStart: Number((atStart ? outer : apex).toFixed(3)),
        sEnd: Number((atStart ? apex : outer).toFixed(3)),
        lengthMm: Number(len.toFixed(3)),
        lengthAlongSMm: Number(Math.abs(apex - outer).toFixed(3)),
        dropMm: Number((len * Math.sin(wedgeDeg * DEG)).toFixed(3)),
        gapNormalMm: Number((len * Math.sin(wedgeDeg * DEG)).toFixed(3)),
        contactSlope: Number(slope.toFixed(4)),
        movedToContactEnd: true,
      });
      changed = true;
    }
    if (changed) {
      const primary = crackStarterEnds.find((w) => w.endIndex === highEndIndex) || crackStarterEnds[0];
      Object.assign(crackStarterEndCut, primary);
    }
  }

  crackStopNotches.sort((a, b) => a.s - b.s);
  crackStopHole.count = crackStopNotches.length;
  crackStopHole.shape = "D_open_on_contact_plane";
  crackStopHole.anchorCount = bothEndsHigh ? crackStopNotches.filter((n) => n.role === "corner_flank").length : 1;

  // Mark the outermost tooth at the high-Z end with the 18 deg crack-starter wedge taper
  const highTooth = highEndIndex === 0 ? teeth[0] : teeth[teeth.length - 1];
  if (highTooth) {
    highTooth.hasCrackStarterWedge = true;
    highTooth.wedgeEndIndex = highEndIndex;
    // Local edge slope dz/ds at the high-Z end tooth (wedge angle is measured from the contact plane).
    const sA = Math.max(0, highTooth.sc - 0.5), sB = Math.min(lengthMm, highTooth.sc + 0.5);
    const pA = samplePolyline(runPts, sArr, sA), pB = samplePolyline(runPts, sArr, sB);
    highTooth.edgeSlope = (pB.z - pA.z) / Math.max(1e-6, sB - sA);
    const span = Math.max(0.2, highTooth.s1 - highTooth.s0);
    // Vertical drop of the outer crest relative to the inner crest so the top falls away from the
    // contact plane at exactly wedgeDeg.
    const topSlope = Math.tan(Math.atan(highTooth.edgeSlope) - (highEndIndex === 1 ? 1 : -1) * wedgeDeg * DEG);
    // Inner crest sits at the tooth-center height; the outer crest is offset by topSlope * span.
    highTooth.wedgeDropMm = -(highEndIndex === 1 ? 1 : -1) * topSlope * span;
  }

  return {
    id: runId,
    isNotched: true,
    cornerWrapped: Boolean(runPts.cornerWrapped),
    feedMode,
    lowEndIndex,
    highEndIndex,
    lowEndPos: [Number(lowEndPt.x.toFixed(3)), Number(lowEndPt.y.toFixed(3)), Number(lowEndPt.z.toFixed(3))],
    highEndPos: [Number(highEndPt.x.toFixed(3)), Number(highEndPt.y.toFixed(3)), Number(highEndPt.z.toFixed(3))],
    crackStopHole,
    curveCrackStopHoles,
    crackStarterEndCut,
    crackStarterEnds,
    crackStopNotches,
    interiorLowS: interiorLowS === null ? null : Number(interiorLowS.toFixed(3)),
    bothEndsHigh,
    x0: pStart.x, y0: pStart.y, z0: pStart.z,
    x1: pEnd.x, y1: pEnd.y, z1: pEnd.z,
    lengthMm: Number(lengthMm.toFixed(2)),
    thicknessMm: Number(tw.toFixed(3)),
    contactWidthMm: Number(cw.toFixed(3)),
    neckWidthMm: Number(nw.toFixed(3)),
    neckOffsetMm: Number(neckOff.toFixed(3)),
    flareAngleDeg: Number(opts.bladeFlareAngleDeg),
    toothWidthMm: Number(toothW.toFixed(3)),
    toothPitchMm: Number(pitch.toFixed(3)),
    notchDepthMm: Number(avgNotchDepth.toFixed(3)),
    notchFlankDeg: Number(flankDeg),
    spineHeightMm: Number(spineH.toFixed(3)),
    spineWidthMm: Number(spineW.toFixed(3)),
    toothCount: teeth.length,
    dutyCycle: Number(dutyCycle.toFixed(3)),
    effectiveNeckAreaMm2: Number(effectiveNeckAreaMm2.toFixed(3)),
    lineForceNPerMm: Number(estLineForce.toFixed(3)),
    minSpineBotZ: Number(Math.min(...spineSamples.map(s => s.zBot)).toFixed(3)),
    teeth,
    spineSamples,
    feedAnchors,
    trunkIds: [],
    verticalColumnCount: 0,
  };
}

// Append a watertight closed loft through sections that are convex N-gons (>= 3 verts) in consistent loop order.
function pushWatertightLoftN(mb, sections) {
  const m = sections.length;
  if (m < 2) return;
  const n = sections[0].length;
  if (n < 3) return;
  const tris = [];
  const cap = (sec, reverse) => {
    const c = [0, 0, 0];
    for (let i = 0; i < n; i++) { c[0] += sec[i][0] / n; c[1] += sec[i][1] / n; c[2] += sec[i][2] / n; }
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      if (reverse) tris.push([c, sec[j], sec[i]]);
      else tris.push([c, sec[i], sec[j]]);
    }
  };
  cap(sections[0], true);
  cap(sections[m - 1], false);
  for (let k = 0; k < m - 1; k++) {
    const A = sections[k], B = sections[k + 1];
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      tris.push([A[i], A[j], B[j]]);
      tris.push([A[i], B[j], B[i]]);
    }
  }
  let vol6 = 0;
  for (let i = 0; i < tris.length; i++) {
    const [a, b, c] = tris[i];
    vol6 += signedVolume6(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  }
  const flip = vol6 < 0;
  for (let i = 0; i < tris.length; i++) {
    const [a, b, c] = tris[i];
    if (flip) mb.addTri(a[0], a[1], a[2], c[0], c[1], c[2], b[0], b[1], b[2]);
    else mb.addTri(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  }
}

function bladeFrameAt(blade, s) {
  const sp = blade.spineSamples;
  const clamped = Math.max(sp[0].s, Math.min(sp[sp.length - 1].s, s));
  let idx = 0;
  while (idx < sp.length - 2 && sp[idx + 1].s < clamped) idx++;
  const a = sp[idx], b = sp[idx + 1];
  const f = Math.max(0, Math.min(1, (clamped - a.s) / Math.max(1e-6, b.s - a.s)));
  let nx = a.nx + (b.nx - a.nx) * f, ny = a.ny + (b.ny - a.ny) * f;
  const nl = Math.hypot(nx, ny) || 1;
  nx /= nl; ny /= nl;
  return {
    s: clamped,
    x: a.x + (b.x - a.x) * f,
    y: a.y + (b.y - a.y) * f,
    zEdge: a.zEdge + (b.zEdge - a.zEdge) * f,
    zTop: a.zTop + (b.zTop - a.zTop) * f,
    zBot: a.zBot + (b.zBot - a.zBot) * f,
    nx, ny, tx: -ny, ty: nx,
  };
}

// Plan lower-web compliance V-notches and crack-stop hole panels for a continuous-contact blade.
// B5: crest and fracture neck run unbroken along the whole edge; compliance comes from 45 deg
// V-notches cut up from the bottom of the lower web, with the apex bladeComplianceClearMm
// (0.8-1.0) below the fracture neck, leaving a continuous top strip.
export function planContinuousBladeFeatures(blade, rawOpts = {}) {
  const opts = resolveBladeOptions(rawOpts);
  const L = blade.spineSamples[blade.spineSamples.length - 1].s;
  const neckOff = blade.neckOffsetMm;
  const clear = Math.max(0.8, Math.min(1.0, Number(opts.bladeComplianceClearMm ?? 0.9)));
  const slotW = Math.max(0.2, Number(opts.bladeComplianceSlotWidthMm ?? 0.35));
  const slotPitch = Math.max(slotW + 1.2, Number(opts.bladeComplianceSlotPitchMm ?? 5.0));
  const holes = [];
  const useDNotches = Array.isArray(blade.crackStopNotches);
  const cs = useDNotches ? null : blade.crackStopHole;
  if (cs && cs.radiusMm > 0.05) holes.push({ s: cs.s, z: cs.position[2], r: cs.radiusMm, sides: cs.sides || 12, role: "low_z_anchor" });
  for (const t of blade.teeth || []) {
    if (!useDNotches && t.hasCrackStopHole && t.holeRole === "curve_corner") {
      holes.push({ s: t.sc, z: t.crackStopZ, r: t.crackStopRadiusMm || 0.2, sides: t.crackStopSides || 12, role: "curve_corner" });
    }
  }
  holes.sort((a, b) => a.s - b.s);
  const panels = [];
  for (const h of holes) {
    const half = Math.max(0.75, h.r * 3.5);
    const a = Math.max(0, h.s - half), b = Math.min(L, h.s + half);
    if (b - a < h.r * 2.6) continue;
    if (panels.length && a < panels[panels.length - 1].b + 0.1) continue;
    panels.push({ a, b, hole: h });
  }
  const wedge = blade.crackStarterEndCut;
  const apexRise = slotW * 0.5;
  const notches = [];
  const endMargin = 1.2;
  const count = Math.floor((L - 2 * endMargin) / slotPitch) + 1;
  if (count >= 1 && L > 2 * endMargin + slotW) {
    const span = (count - 1) * slotPitch;
    const s0 = (L - span) * 0.5;
    for (let i = 0; i < count; i++) {
      const sc = s0 + i * slotPitch;
      if (sc - slotW * 0.5 < 0.6 || sc + slotW * 0.5 > L - 0.6) continue;
      const startersHere = Array.isArray(blade.crackStarterEnds) && blade.crackStarterEnds.length ? blade.crackStarterEnds : (wedge ? [wedge] : []);
      if (startersHere.some((w) => sc + slotW * 0.5 > w.sStart - 0.3 && sc - slotW * 0.5 < w.sEnd + 0.3)) continue;
      if (Array.isArray(blade.crackStopNotches) && blade.crackStopNotches.some((n) => Math.abs(sc - n.s) < n.r + slotW * 0.5 + 0.3)) continue;
      if (panels.some((p) => sc + slotW * 0.5 + 0.25 > p.a && sc - slotW * 0.5 - 0.25 < p.b)) continue;
      const fr = bladeFrameAt(blade, sc);
      const zNeck = fr.zEdge - neckOff;
      const zApex = zNeck - clear;
      if (zApex - apexRise - fr.zBot < 0.15) continue;
      notches.push({ s: sc, halfW: slotW * 0.5, zApex, zMouthTop: zApex - apexRise, clearMm: clear });
    }
  }
  return { L, clearMm: clear, slotWidthMm: slotW, slotPitchMm: slotPitch, flankDeg: 45, panels, notches };
}

// Emit watertight outward-oriented mesh geometry for a planned notched blade with a
// continuous unbroken contact crest and fracture neck (B5 continuous blade).
const relocatedStarterProfiles = new WeakMap();

export function emitNotchedBladeMesh(mb, blade, grid = null, pointMinDistFn = null) {
  if (!blade || !blade.spineSamples || blade.spineSamples.length < 2) return;
  const twHalf = blade.thicknessMm * 0.5;
  const cwHalf = blade.contactWidthMm * 0.5;
  const nwHalf = blade.neckWidthMm * 0.5;
  const swHalf = blade.spineWidthMm * 0.5;
  const neckOff = blade.neckOffsetMm;
  const embed = (blade.teeth && blade.teeth.length) ? (blade.teeth[0].zCrest - blade.teeth[0].z) : 0.03;
  const flareTan = Math.tan(Math.max(25, Math.min(75, Number(blade.flareAngleDeg || 43))) * DEG);
  const flareH = Math.max(0.08, (twHalf - nwHalf) / flareTan);
  const feat = planContinuousBladeFeatures(blade, {});
  blade.continuousContact = true;
  blade.complianceNotches = feat.notches.map((n) => ({
    s: Number(n.s.toFixed(3)), widthMm: Number((2 * n.halfW).toFixed(3)), flankDeg: 45, clearBelowNeckMm: n.clearMm,
  }));
  const L = feat.L;
  const sp = blade.spineSamples;

  const wedgeTooth = (blade.teeth || []).find((t) => t.hasCrackStarterWedge && !t.hasCrackStopHole);
  const wedge = blade.crackStarterEndCut;
  // Continuous crest: the 18 deg crack-starter cut is measured over the wedge length itself
  // (drop = wedge length * tan 18 deg), not over the old tooth span.
  void wedgeTooth;
  const wedgeDrop = wedge ? Math.abs(Number(wedge.dropMm) || 0) : 0;
  const starterList = Array.isArray(blade.crackStarterEnds) && blade.crackStarterEnds.length ? blade.crackStarterEnds : (wedge ? [wedge] : []);
  const dNotches = Array.isArray(blade.crackStopNotches) ? blade.crackStopNotches : [];
  const highAtStart = blade.highEndIndex === 0;
  const wLen = wedge ? Math.max(0.2, wedge.sEnd - wedge.sStart) : 0;
  const wedgeFrac = (s) => {
    if (!wedge || wLen <= 0) return 0;
    if (highAtStart) return s < wedge.sEnd ? Math.max(0, Math.min(1, (wedge.sEnd - s) / wLen)) : 0;
    return s > wedge.sStart ? Math.max(0, Math.min(1, (s - wedge.sStart) / wLen)) : 0;
  };

  const stations = new Set([0, L]);
  for (const p of sp) stations.add(p.s);
  for (const w of starterList) { stations.add(w.sStart); stations.add(w.sEnd); }
  for (const n of dNotches) {
    const rr = n.r;
    for (let k = 0; k <= 12; k++) {
      const ss = n.s - rr + (2 * rr * k) / 12;
      if (ss > 0.005 && ss < L - 0.005) stations.add(ss);
    }
  }
  for (const p of feat.panels) { stations.add(p.a); stations.add(p.b); }
  // Merge stations closer than 0.01 mm (e.g. a spine sample a few microns before the end) so no
  // zero-length loft segment emits degenerate triangles or duplicated end caps.
  const Sraw = Array.from(stations).filter((v) => v >= -1e-9 && v <= L + 1e-9).sort((a, b) => a - b);
  const S = [];
  for (const v of Sraw) {
    if (S.length && v - S[S.length - 1] < 0.01) {
      if (Math.abs(v - L) < 1e-9 || Math.abs(S[S.length - 1] - L) < 1e-9) S[S.length - 1] = L;
      else if (Math.abs(v) < 1e-9) S[S.length - 1] = 0;
      continue;
    }
    S.push(v);
  }
  if (S.length && Math.abs(S[S.length - 1] - L) > 1e-9 && L - S[S.length - 1] < 0.01) S[S.length - 1] = L;
  if (S.length < 2) { S.length = 0; S.push(0, L); }

  // Crack-starter wedge: the lip top is a straight line through the apex (on the contact plane)
  // at angleDeg from the local contact plane, falling away from the part toward the blade end.
  const starterTopZ = (s, fr, contactTop) => {
    let z = contactTop;
    for (const w of starterList) {
      const atStart = w.endIndex === 0;
      const sApex = atStart ? w.sEnd : w.sStart;
      const inZone = atStart ? s < sApex - 1e-9 : s > sApex + 1e-9;
      if (!inZone) continue;
      const fA = bladeFrameAt(blade, sApex);
      const m = Number.isFinite(w.contactSlope) ? w.contactSlope : 0;
      const alpha = Math.atan(m);
      const beta = atStart ? alpha + w.angleDeg * DEG : alpha - w.angleDeg * DEG;
      const horiz = Math.hypot(fr.x - fA.x, fr.y - fA.y);
      const sOuter = atStart ? w.sStart : w.sEnd;
      if (w.movedToContactEnd && (atStart ? s <= sOuter : s >= sOuter)) {
        // Hold the free overrun lip at the drop reached where the wedge opens.
        const fO = bladeFrameAt(blade, sOuter);
        const hO = Math.hypot(fO.x - fA.x, fO.y - fA.y);
        const zO = fA.zEdge + embed + Math.tan(beta) * hO * (atStart ? -1 : 1);
        const drop = Math.max(0, fO.zEdge + embed - zO);
        if (contactTop - drop < z) z = contactTop - drop;
        continue;
      }
      const zLine = fA.zEdge + embed + Math.tan(beta) * horiz * (atStart ? -1 : 1);
      if (zLine < z) z = zLine;
    }
    return z;
  };
  // D crack-stop notch: circle of radius r centered centerDropMm below the contact plane; the
  // blade top follows the lower arc, so the notch opens on the contact plane with a round bottom.
  const notchTopZ = (s, contactTop) => {
    let z = contactTop;
    for (const n of dNotches) {
      const ds = s - n.s;
      if (Math.abs(ds) >= n.r) continue;
      const zc = contactTop - (n.centerDropMm || 0);
      const zb = zc - Math.sqrt(Math.max(0, n.r * n.r - ds * ds));
      if (zb < z) z = zb;
    }
    return z;
  };
  const prof = (s) => {
    const fr = bladeFrameAt(blade, s);
    const contactTop = fr.zEdge + embed;
    let zTopFeat = starterList.length ? starterTopZ(s, fr, contactTop) : contactTop - wedgeDrop * wedgeFrac(s);
    zTopFeat = notchTopZ(s, zTopFeat);
    const d = Math.max(0, contactTop - zTopFeat);
    const zCrest = fr.zEdge + embed - d;
    let zNeck = fr.zEdge - neckOff;
    if (d > 0) zNeck = Math.min(zNeck, zCrest - Math.max(0.06, neckOff));
    const zFlare = Math.min(fr.zEdge - neckOff - flareH, zNeck - 0.05);
    let zStripBot = fr.zEdge - neckOff - feat.clearMm;
    zStripBot = Math.min(zStripBot, zFlare - 0.05);
    zStripBot = Math.max(zStripBot, fr.zBot + 0.05);
    return { fr, zCrest, zNeck, zFlare, zStripBot };
  };
  if (starterList.some((w) => w.movedToContactEnd)) relocatedStarterProfiles.set(blade, prof);
  else relocatedStarterProfiles.delete(blade);
  const P = (fr, hw, z, side) => [fr.x + fr.nx * hw * side, fr.y + fr.ny * hw * side, z];
  const PT = (s, hw, z, side) => { const fr = bladeFrameAt(blade, s); return P(fr, hw, z, side); };

  // 1. Continuous crest -> fracture neck cap, unbroken along the full edge (18 deg wedge at high end)
  {
    const secs = [];
    for (const s of S) {
      const q = prof(s);
      const neckZ = q.zNeck - BLADE_SEAM_OVERLAP_MM;
      secs.push([
        P(q.fr, cwHalf, q.zCrest, -1), P(q.fr, cwHalf, q.zCrest, +1),
        P(q.fr, nwHalf, neckZ, +1), P(q.fr, nwHalf, neckZ, -1),
      ]);
    }
    pushWatertightLoft4(mb, secs);
  }

  // 2. Continuous web from the fracture neck down to the strip bottom (solid spans + crack-stop hole panels)
  const webSection = (s) => {
    const q = prof(s);
    const topZ = q.zNeck + BLADE_SEAM_OVERLAP_MM * 0.5;
    const flareZ = Math.min(q.zFlare, topZ - 0.02);
    return [
      P(q.fr, twHalf, q.zStripBot, -1), P(q.fr, twHalf, q.zStripBot, +1),
      P(q.fr, twHalf, flareZ, +1), P(q.fr, nwHalf, topZ, +1),
      P(q.fr, nwHalf, topZ, -1), P(q.fr, twHalf, flareZ, -1),
    ];
  };
  const panelAt = (s) => feat.panels.find((p) => Math.abs(p.a - s) < 1e-6 && p.b - p.a > 1e-6);
  let run = [];
  for (let i = 0; i < S.length; i++) {
    const s = S[i];
    run.push(webSection(s));
    const pn = panelAt(s);
    if (pn) {
      if (run.length >= 2 && s - S[i - run.length + 1] > 1e-4) pushWatertightLoftN(mb, run);
      const qa = prof(pn.a), qb = prof(pn.b);
      const h = pn.hole;
      const fh = bladeFrameAt(blade, h.s);
      // The hole panel maps s along (tx, ty) from an origin at s = 0. Frame tangents (-ny, nx) can
      // point against increasing s, which would mirror the panel so the low-s end gets the high-s
      // heights (a spike above the edge at one end, a dip at the other). Keep tx along +s.
      let ptx = fh.tx, pty = fh.ty;
      const fPrev = bladeFrameAt(blade, Math.max(0, h.s - 0.5)), fNext = bladeFrameAt(blade, Math.min(L, h.s + 0.5));
      if (ptx * (fNext.x - fPrev.x) + pty * (fNext.y - fPrev.y) < 0) { ptx = -ptx; pty = -pty; }
      const ox = fh.x - ptx * h.s, oy = fh.y - pty * h.s;
      const topA = qa.zNeck + BLADE_SEAM_OVERLAP_MM * 0.5, topB = qb.zNeck + BLADE_SEAM_OVERLAP_MM * 0.5;
      emitContinuousWebPanelWithHole(mb, ox, oy, ptx, pty, fh.nx, fh.ny,
        Math.max(0, pn.a - 0.03), Math.min(L, pn.b + 0.03),
        qa.zStripBot, qb.zStripBot,
        Math.min(qa.zFlare, topA - 0.02), Math.min(qb.zFlare, topB - 0.02),
        topA, topB, twHalf, nwHalf, h.s, h.z, h.r, h.sides);
      run = [];
      let j = i + 1;
      while (j < S.length && S[j] < pn.b - 1e-6) j++;
      i = j - 1;
      continue;
    }
    if (i === S.length - 1 && run.length >= 2) pushWatertightLoftN(mb, run);
    if (run.length === 0) run = [webSection(s)];
  }

  // 3. Lower web pads between bottom-open 45 deg V compliance notches, overlapping up into the strip
  //    (elevated tree-fed blades only; grounded raft/buttress blades transition continuously to the raft in Step 5).
  const isGroundedCurtain = Boolean(blade.feedMode === 'raft' || (blade.undersideButtress && blade.undersideButtress.stations && blade.undersideButtress.stations.length >= 2));
  if (!isGroundedCurtain) {
    const cuts = feat.notches.slice().sort((a, b) => a.s - b.s);
    const pads = [];
    let a = 0, slopeA = false;
    for (const c of cuts) {
      pads.push({ a, b: c.s - c.halfW, slopeA, slopeB: true });
      a = c.s + c.halfW;
      slopeA = true;
    }
    pads.push({ a, b: L, slopeA, slopeB: false });
    for (const pad of pads) {
      if (pad.b - pad.a < 0.08) continue;
      const qA = prof(pad.a), qB = prof(pad.b);
      const riseA = Math.max(0.05, qA.zStripBot + 0.10 - qA.fr.zBot);
      const riseB = Math.max(0.05, qB.zStripBot + 0.10 - qB.fr.zBot);
      // Solve |sTop - s0| = zStripBot(sTop) + 0.10 - zBot(s0) along the sloped strip so each
      // V-notch flank stays at 45 deg from vertical AND never protrudes above the sloped edge.
      const qA2 = prof(Math.min(pad.b, pad.a + 0.25));
      const mA = (qA2.fr.s > qA.fr.s + 1e-4) ? ((qA2.zStripBot - qA.zStripBot) / (qA2.fr.s - qA.fr.s)) : 0;
      const qB2 = prof(Math.max(pad.a, pad.b - 0.25));
      const mB = (qB.fr.s > qB2.fr.s + 1e-4) ? ((qB.zStripBot - qB2.zStripBot) / (qB.fr.s - qB2.fr.s)) : 0;
      const shiftA = riseA / Math.max(0.25, 1.0 - mA);
      const shiftB = riseB / Math.max(0.25, 1.0 + mB);
      const maxShift = (pad.b - pad.a) * 0.45;
      const sTopMin = pad.slopeA ? pad.a + Math.min(shiftA, maxShift) : pad.a;
      const sTopMax = pad.slopeB ? pad.b - Math.min(shiftB, maxShift) : pad.b;
      // Keep only interior stations strictly inside (sTopMin, sTopMax) so top-edge s is strictly
      // monotonic and never folds backward into a bowtie/inverted triangle at a 45 deg V-notch.
      const sts = [pad.a];
      for (const s of S) {
        if (s > sTopMin + 0.04 && s < sTopMax - 0.04) sts.push(s);
      }
      sts.push(pad.b);
      const secs = [];
      for (let k = 0; k < sts.length; k++) {
        const s = sts[k];
        const q = prof(s);
        const sTop = k === 0 ? sTopMin : (k === sts.length - 1 ? sTopMax : s);
        const qTop = sTop === s ? q : prof(sTop);
        const zT = qTop.zStripBot + 0.10;
        secs.push([
          PT(s, swHalf, q.fr.zBot, -1), PT(s, swHalf, q.fr.zBot, +1),
          PT(sTop, swHalf, zT, +1), PT(sTop, swHalf, zT, -1),
        ]);
      }
      if (secs.length >= 2) pushWatertightLoft4(mb, secs);
    }
  }

  // 4. Elevated (tree-fed) continuous blades: the bottom-open compliance slots split the lower web into
  // separate pads, so each pad would start in mid-air. A continuous base rail under the pads (the
  // elevated equivalent of the raft that B5 blades stand on) joins every pad bottom and carries the
  // tree-feed anchors. Skip when undersideButtress already provides the continuous top rib.
  if (blade.feedMode === "tree" && feat.notches.length > 0 && !blade.undersideButtress) {
    const railH = 0.6;
    const railHalf = Math.max(0.15, swHalf - 0.04);
    const secs = [];
    for (const s of S) {
      const q = prof(s);
      const zb = q.fr.zBot;
      secs.push([
        // Rail bottom sits on the spine bottom, level with the tree-feed anchors (zBot + 0.02).
        // Hanging the rail below the spine left its low end starting in mid-air under the feeds.
        P(q.fr, railHalf, zb, -1), P(q.fr, railHalf, zb, +1),
        P(q.fr, railHalf, zb + railH, +1), P(q.fr, railHalf, zb + railH, -1),
      ]);
    }
    if (secs.length >= 2) pushWatertightLoft4(mb, secs);
    blade.baseRailHeightMm = railH;
  }

  // 4b. Raised tree-fed blades: carry the underside on sloped webs that stay in the
  // blade plane and run down to the feed pillars. Low points sit on the pillar
  // stations; between pillars the underside rises to the blade along a printable slope.
  const raisedMinZ = Math.min(...(blade.spineSamples || [{ zBot: 0 }]).map((p) => Number(p.zBot) || 0));
  const slopeA = (blade.spineSamples || [])[0] || {};
  const slopeB = (blade.spineSamples || [])[(blade.spineSamples || []).length - 1] || {};
  const bladeSlopeDeg = Math.atan2(Math.abs((Number(slopeB.zEdge) || 0) - (Number(slopeA.zEdge) || 0)), Math.hypot((Number(slopeB.x) || 0) - (Number(slopeA.x) || 0), (Number(slopeB.y) || 0) - (Number(slopeA.y) || 0))) * 180 / Math.PI;
  if (blade.feedMode === "tree" && !blade.undersideButtress && raisedMinZ >= 40 && bladeSlopeDeg <= 20 && Array.isArray(blade.feedBranches) && blade.feedBranches.length) {
    const halfW = Math.max(0.18, swHalf - 0.02);
    const feeds = [];
    for (const br of blade.feedBranches) {
      const z0 = Number(br.z0), z1 = Number(br.z1);
      if (![br.x0, br.y0, z0, br.x1, br.y1, z1].every(Number.isFinite)) continue;
      const low = z0 <= z1 ? { x: br.x0, y: br.y0, z: z0 } : { x: br.x1, y: br.y1, z: z1 };
      const up = z0 <= z1 ? { x: br.x1, y: br.y1, z: z1 } : { x: br.x0, y: br.y0, z: z0 };
      if (up.z - low.z < 0.8) continue;
      let bestS = 0, bestD = Infinity;
      const steps = Math.max(8, Math.ceil(L / 0.4));
      for (let k = 0; k <= steps; k++) {
        const s = (L * k) / steps;
        const fr = bladeFrameAt(blade, s);
        const d = Math.hypot(fr.x - low.x, fr.y - low.y);
        if (d < bestD) { bestD = d; bestS = s; }
      }
      if (bestD > 6.0) continue;
      feeds.push({ s: bestS, low, lat: bestD });
    }
    feeds.sort((a, b) => a.s - b.s);
    const merged = [];
    for (const f of feeds) {
      if (merged.length && Math.abs(f.s - merged[merged.length - 1].s) < 2.6) {
        if (f.low.z < merged[merged.length - 1].low.z) merged[merged.length - 1] = f;
      } else merged.push(f);
    }
    const slopeMin = Math.tan(50 * Math.PI / 180);
    const stations = merged.map((f) => {
      const s = Math.max(0, Math.min(L, f.s));
      const fr = bladeFrameAt(blade, s);
      return { s, low: f.low, zBot: fr.zBot, drop: Math.max(1.2, fr.zBot - f.low.z) };
    });
    for (let i = 0; i < stations.length; i++) {
      const st = stations[i];
      const left = i === 0 ? st.s - 0 : st.s - 0.5 * (stations[i - 1].s + st.s);
      const right = i === stations.length - 1 ? L - st.s : 0.5 * (st.s + stations[i + 1].s) - st.s;
      const reach = Math.max(left, right, 1.0);
      // Do not drop below the feed. A deeper in-plane point is unsupported until the pillar is reached.
      st.zLow = Math.max(0.8, Math.min(st.zBot - 0.8, st.low.z));
    }
    for (let i = 0; i < stations.length; i++) {
      const f = stations[i];
      const sL = i === 0 ? Math.max(0, f.s - Math.max(1.6, f.drop / slopeMin)) : 0.5 * (stations[i - 1].s + f.s);
      const sR = i === stations.length - 1 ? Math.min(L, f.s + Math.max(1.6, f.drop / slopeMin)) : 0.5 * (f.s + stations[i + 1].s);
      if (sR - sL < 0.4) continue;
      const nSamp = Math.max(6, Math.ceil((sR - sL) / 0.45));
      const secs = [];
      for (let k = 0; k <= nSamp; k++) {
        const s = sL + (sR - sL) * (k / nSamp);
        const fr = bladeFrameAt(blade, s);
        const span = s <= f.s ? Math.max(0.3, f.s - sL) : Math.max(0.3, sR - f.s);
        const ds = Math.abs(s - f.s);
        const w = ds <= 0.7 ? 1 : Math.max(0, 1 - (ds - 0.7) / span);
        const topZ = fr.zBot + 0.18;
        let bz = topZ - 0.12 - (topZ - 0.12 - f.zLow) * w;
        if (grid && typeof pointMinDistFn === "function") {
          const minWebClear = halfW + 0.45;
          while (bz < topZ - 0.15) {
            const dBot = pointMinDistFn(grid, fr.x, fr.y, bz, minWebClear + 0.4, -1);
            const dMid = pointMinDistFn(grid, fr.x, fr.y, 0.5 * (bz + topZ), minWebClear + 0.4, -1);
            if (dBot >= minWebClear && dMid >= minWebClear) break;
            bz += 0.35;
          }
        }
        secs.push([
          P(fr, halfW, topZ, -1), P(fr, halfW, topZ, +1),
          P(fr, halfW, Math.min(topZ - 0.1, bz), +1), P(fr, halfW, Math.min(topZ - 0.1, bz), -1),
        ]);
      }
      if (secs.length >= 2) pushWatertightLoft4(mb, secs);
      // Tie the in-plane low point to the offset feed so the web lands on the pillar.
      const fr = bladeFrameAt(blade, f.s);
      const lat = Math.hypot(f.low.x - fr.x, f.low.y - fr.y);
      if (lat > 0.45) {
        const zA = f.zLow;
        const zB = f.low.z;
        const tie = [];
        const nT = 3;
        for (let k = 0; k <= nT; k++) {
          const t = k / nT;
          const x = fr.x + (f.low.x - fr.x) * t;
          const y = fr.y + (f.low.y - fr.y) * t;
          const z = Math.min(zA, zB) - 0.08;
          const hw = 0.45;
          tie.push([
            [x + fr.nx * hw, y + fr.ny * hw, z + 0.9],
            [x - fr.nx * hw, y - fr.ny * hw, z + 0.9],
            [x - fr.nx * hw, y - fr.ny * hw, z],
            [x + fr.nx * hw, y + fr.ny * hw, z],
          ]);
        }
        let tieClear = true;
        if (grid && typeof pointMinDistFn === "function") {
          for (let k = 0; k <= nT; k++) {
            const t = k / nT;
            const tx = fr.x + (f.low.x - fr.x) * t;
            const ty = fr.y + (f.low.y - fr.y) * t;
            const tz = Math.min(zA, zB) - 0.08 + 0.45;
            if (pointMinDistFn(grid, tx, ty, tz, 1.2, -1) < 0.70) { tieClear = false; break; }
          }
        }
        if (tieClear) pushWatertightLoft4(mb, tie);
      }
    }
    if (stations.length) blade.raisedUnderside = true;
  }

  // 5. Continuous ribbed curtain transitioning grounded blade undersides cleanly down into the raft
  //    (solid continuous curtain wall overlapping into the blade web + vertical tapered reinforcing ribs,
  //    zero floating bottom edges or open gaps).
  if (isGroundedCurtain) {
    const ub = blade.undersideButtress;
    const zFoot = ub ? ub.zFoot : Math.max(0.0, Math.min(...sp.map((p) => Number(p.zBot) || 0.6)) - 0.25);
    const webHalf = ub ? Math.max(0.18, Math.min(twHalf, ub.pierTopHalf)) : Math.max(0.18, Math.min(twHalf, swHalf));
    const maxZEdge = Math.max(...sp.map((p) => Number(p.zEdge) || 6));
    const ribBotHalf = ub ? ub.pierBotHalf : Math.min(0.75, Math.max(webHalf + 0.16, webHalf + 0.024 * maxZEdge));
    // 5a. Continuous curtain web running smoothly from q.zStripBot + 0.10 straight down to zFoot along the full blade
    const skirtSecs = [];
    for (let si = 0; si < S.length; si++) {
      const s = si === 0 ? Math.min(L * 0.5, S[si] + 0.02) : (si === S.length - 1 ? Math.max(L * 0.5, S[si] - 0.02) : S[si]);
      const q = prof(s);
      const zTop = q.zStripBot + 0.10;
      const zU = Math.min(zTop - 0.30, zFoot);
      skirtSecs.push([
        P(q.fr, webHalf + 0.05, zU, -1), P(q.fr, webHalf + 0.05, zU, +1),
        P(q.fr, webHalf, zTop, +1), P(q.fr, webHalf, zTop, -1),
      ]);
    }
    if (skirtSecs.length >= 2) pushWatertightLoft4(mb, skirtSecs);
    // 5b. Vertical tapered reinforcing ribs/columns at regular stations down into the raft
    let ribPiers = (ub && Array.isArray(ub.piers) && ub.piers.length) ? ub.piers : null;
    if (!ribPiers) {
      const wRib = Math.max(1.0, Math.min(1.35, webHalf * 4.2));
      const nSpan = Math.max(2, Math.round(L / 5.2));
      ribPiers = [];
      for (let ri = 0; ri <= nSpan; ri++) {
        const sc = (ri / nSpan) * L;
        ribPiers.push({ sA: Math.max(0.03, sc - wRib * 0.5), sB: Math.min(L - 0.03, sc + wRib * 0.5) });
      }
    }
    for (const pr of ribPiers) {
      const s0 = Math.max(0.03, pr.sA);
      const s1 = Math.min(L - 0.03, pr.sB);
      if (s1 - s0 < 0.20) continue;
      const sMid = 0.5 * (s0 + s1);
      const ribS = [s0, sMid, s1];
      const ribSecs = [];
      for (const s of ribS) {
        const q = prof(s);
        const zTop = q.zStripBot + 0.05;
        const zU = Math.min(zTop - 0.30, zFoot);
        const edgeFrac = (s === sMid) ? 1.0 : 0.45;
        const hwBot = webHalf + (ribBotHalf - webHalf) * edgeFrac;
        const hwTop = webHalf + 0.06 * edgeFrac;
        ribSecs.push([
          P(q.fr, hwBot, zU, -1), P(q.fr, hwBot, zU, +1),
          P(q.fr, hwTop, zTop, +1), P(q.fr, hwTop, zTop, -1),
        ]);
      }
      if (ribSecs.length >= 2) pushWatertightLoft4(mb, ribSecs);
    }
  }
}

const connectorRayIndexes = new WeakMap();
const CONNECTOR_PART_CLEARANCE_MM = 0.25;

const connectorLerp = (a, b, t) => [
  a[0] + (b[0] - a[0]) * t,
  a[1] + (b[1] - a[1]) * t,
  a[2] + (b[2] - a[2]) * t,
];

function connectorPoint(A, B, u, v, w) {
  const at = (S) => connectorLerp(connectorLerp(S[0], S[1], u), connectorLerp(S[3], S[2], u), v);
  return connectorLerp(at(A), at(B), w);
}

function connectorSection(S, trim) {
  const u0 = trim[0], u1 = 1 - trim[1], v0 = trim[2], v1 = 1 - trim[3];
  return [
    connectorPoint(S, S, u0, v0, 0),
    connectorPoint(S, S, u1, v0, 0),
    connectorPoint(S, S, u1, v1, 0),
    connectorPoint(S, S, u0, v1, 0),
  ];
}

function connectorInsidePart(grid, p) {
  const P = grid.positions, bd = grid.bounds;
  if (!P || !bd) return true;
  if (p[0] < bd.minX || p[0] > bd.maxX || p[1] < bd.minY || p[1] > bd.maxY ||
      p[2] < bd.minZ || p[2] > bd.maxZ) return false;
  let idx = connectorRayIndexes.get(grid);
  if (!idx) {
    let cell = 3.0;
    while (((bd.maxX - bd.minX) / cell + 1) * ((bd.maxY - bd.minY) / cell + 1) > 4096) cell *= 2;
    const minX = bd.minX - 0.001, minY = bd.minY - 0.001;
    const nx = Math.max(1, Math.ceil((bd.maxX - minX) / cell) + 1);
    const ny = Math.max(1, Math.ceil((bd.maxY - minY) / cell) + 1);
    const buckets = Array.from({ length: nx * ny }, () => []);
    const large = [];
    const clamp = (v, n) => Math.max(0, Math.min(n - 1, v));
    for (let t = 0; t + 8 < P.length; t += 9) {
      const i0 = clamp(Math.floor((Math.min(P[t], P[t + 3], P[t + 6]) - minX) / cell), nx);
      const i1 = clamp(Math.floor((Math.max(P[t], P[t + 3], P[t + 6]) - minX) / cell), nx);
      const j0 = clamp(Math.floor((Math.min(P[t + 1], P[t + 4], P[t + 7]) - minY) / cell), ny);
      const j1 = clamp(Math.floor((Math.max(P[t + 1], P[t + 4], P[t + 7]) - minY) / cell), ny);
      if ((i1 - i0 + 1) * (j1 - j0 + 1) > 64) { large.push(t); continue; }
      for (let j = j0; j <= j1; j++) for (let i = i0; i <= i1; i++) buckets[j * nx + i].push(t);
    }
    idx = { nx, ny, buckets, large, minX, minY, cell };
    connectorRayIndexes.set(grid, idx);
  }
  const x = p[0] + 0.0000137, y = p[1] + 0.0000271;
  const i = Math.floor((x - idx.minX) / idx.cell), j = Math.floor((y - idx.minY) / idx.cell);
  if (i < 0 || j < 0 || i >= idx.nx || j >= idx.ny) return false;
  const hits = [];
  const test = (t) => {
    const ax = P[t], ay = P[t + 1], bx = P[t + 3], by = P[t + 4], cx = P[t + 6], cy = P[t + 7];
    if (x < Math.min(ax, bx, cx) || x > Math.max(ax, bx, cx) ||
        y < Math.min(ay, by, cy) || y > Math.max(ay, by, cy)) return;
    const d = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
    if (Math.abs(d) < 1e-12) return;
    const l1 = ((by - cy) * (x - cx) + (cx - bx) * (y - cy)) / d;
    const l2 = ((cy - ay) * (x - cx) + (ax - cx) * (y - cy)) / d;
    const l3 = 1 - l1 - l2;
    if (l1 < 0 || l2 < 0 || l3 < 0) return;
    const z = l1 * P[t + 2] + l2 * P[t + 5] + l3 * P[t + 8];
    if (z > p[2]) hits.push(z);
  };
  for (const t of idx.buckets[j * idx.nx + i]) test(t);
  for (const t of idx.large) test(t);
  hits.sort((a, b) => a - b);
  let count = 0;
  for (let k = 0; k < hits.length; k++) if (k === 0 || hits[k] - hits[k - 1] > 1e-6) count++;
  return (count & 1) === 1;
}

function connectorSpineDistance(b, x, y) {
  let best = Infinity;
  const sp = b.spineSamples;
  for (let i = 1; i < sp.length; i++) {
    const a = sp[i - 1], c = sp[i];
    const dx = c.x - a.x, dy = c.y - a.y, l2 = dx * dx + dy * dy;
    const t = l2 > 1e-12 ? Math.max(0, Math.min(1, ((x - a.x) * dx + (y - a.y) * dy) / l2)) : 0;
    best = Math.min(best, Math.hypot(x - a.x - dx * t, y - a.y - dy * t));
  }
  return best;
}

// Restore connections that previously rested on the top of a blade whose starter moved.
// Emit only local extensions below the attached support; leave the lower blade's wedge open.
export function emitRelocatedStarterAttachments(mb, blades, structures = [], grid = null, pointMinDistFn = null) {
  const list = (blades || []).filter((b) => b && b.spineSamples && b.spineSamples.length >= 2);
  const lowered = list.filter((b) => relocatedStarterProfiles.has(b));
  if (!lowered.length) return 0;
  let emitted = 0;
  const project = (b, x, y) => {
    const sp = b.spineSamples;
    let best = null;
    for (let i = 1; i < sp.length; i++) {
      const a = sp[i - 1], c = sp[i];
      const dx = c.x - a.x, dy = c.y - a.y, l2 = dx * dx + dy * dy;
      if (l2 < 1e-12) continue;
      const t = ((x - a.x) * dx + (y - a.y) * dy) / l2;
      if (t < 0 || t > 1) continue;
      const d = Math.hypot(x - (a.x + dx * t), y - (a.y + dy * t));
      if (!best || d < best.d) best = { d, s: a.s + (c.s - a.s) * t };
    }
    if (!best) return null;
    const pr = relocatedStarterProfiles.get(b)(best.s);
    const embed = (b.teeth && b.teeth.length) ? (b.teeth[0].zCrest - b.teeth[0].z) : 0.03;
    return { ...best, fr: pr.fr, oldTop: pr.fr.zEdge + embed, newTop: pr.zCrest };
  };
  // Check edges, faces and interior of each loft segment. Distance to the part
  // is 1-Lipschitz, so a center farther away than clearance plus cell radius
  // proves that the whole cell is clear.
  const segmentClear = (A, B, required = CONNECTOR_PART_CLEARANCE_MM) => {
    if (!grid || !pointMinDistFn) return false;
    for (const p of [...A, ...B]) {
      if (!p.every(Number.isFinite)) return false;
      if (!(pointMinDistFn(grid, p[0], p[1], p[2], required, -1) >= required)) return false;
    }
    const stack = [[0, 1, 0, 1, 0, 1]];
    let visited = 0;
    while (stack.length) {
      if (++visited > 20000) return false;
      const cell = stack.pop();
      const [u0, u1, v0, v1, w0, w1] = cell;
      const u = (u0 + u1) / 2, v = (v0 + v1) / 2, w = (w0 + w1) / 2;
      const c = connectorPoint(A, B, u, v, w);
      let radius = 0;
      for (let k = 0; k < 8; k++) {
        const p = connectorPoint(A, B, k & 1 ? u1 : u0, k & 2 ? v1 : v0, k & 4 ? w1 : w0);
        radius = Math.max(radius, Math.hypot(p[0] - c[0], p[1] - c[1], p[2] - c[2]));
      }
      const d = pointMinDistFn(grid, c[0], c[1], c[2], required + radius + 0.001, -1);
      if (!(d >= required)) return false;
      if (d >= required + radius) continue;
      if (radius <= 0.01) {
        // Check the corners as well before accepting a cell at sampling resolution.
        for (let k = 0; k < 8; k++) {
          const p = connectorPoint(A, B, k & 1 ? u1 : u0, k & 2 ? v1 : v0, k & 4 ? w1 : w0);
          if (!(pointMinDistFn(grid, p[0], p[1], p[2], required, -1) >= required)) return false;
        }
        continue;
      }
      const lengths = [0, 1, 2].map((axis) => {
        let len = 0;
        for (let k = 0; k < 4; k++) {
          const lo = [u0, v0, w0], hi = [u0, v0, w0];
          const others = [0, 1, 2].filter((a) => a !== axis);
          lo[others[0]] = hi[others[0]] = k & 1 ? cell[others[0] * 2 + 1] : cell[others[0] * 2];
          lo[others[1]] = hi[others[1]] = k & 2 ? cell[others[1] * 2 + 1] : cell[others[1] * 2];
          hi[axis] = cell[axis * 2 + 1];
          const a = connectorPoint(A, B, ...lo), b = connectorPoint(A, B, ...hi);
          len = Math.max(len, Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]));
        }
        return len;
      });
      let axis = 0;
      if (lengths[1] > lengths[axis]) axis = 1;
      if (lengths[2] > lengths[axis]) axis = 2;
      const first = cell.slice(), second = cell.slice();
      const mid = (cell[axis * 2] + cell[axis * 2 + 1]) / 2;
      first[axis * 2 + 1] = mid;
      second[axis * 2] = mid;
      stack.push(first, second);
    }
    return !connectorInsidePart(grid, connectorPoint(A, B, 0.5, 0.5, 0.5));
  };

  // If the full connector is too close to the part, trim its sides while keeping
  // an overlap with both supports. Trimming never changes the blade starter wedge.
  const fitConnector = (original, isClear, overlap, twoAxes = false) => {
    if (isClear(original, CONNECTOR_PART_CLEARANCE_MM)) return original;
    const initialOverlap = overlap(original);
    if (initialOverlap.some((v) => v <= 0)) return null;
    const S = original[0];
    const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    const widths = [dist(S[0], S[1]), dist(S[0], S[3])];
    const score = (cand) => {
      const sections = cand;
      let penalty = 0;
      const pairs = sections.length === 1 ? 1 : sections.length - 1;
      for (let s = 0; s < pairs; s++) {
        const A = sections[s], B = sections[Math.min(s + 1, sections.length - 1)];
        for (let i = 0; i <= 8; i++) for (let j = 0; j <= 4; j++) {
          for (let k = 0; k <= 1; k++) {
            const p = connectorPoint(A, B, i / 8, j / 4, k);
            const d = pointMinDistFn(grid, p[0], p[1], p[2], CONNECTOR_PART_CLEARANCE_MM + 0.1, -1);
            penalty += Math.max(0, CONNECTOR_PART_CLEARANCE_MM + 0.02 - d);
          }
        }
      }
      return -penalty;
    };
    let state = [0, 0, 0, 0];
    for (let iter = 0; iter < 80; iter++) {
      let best = null;
      for (let side = 0; side < (twoAxes ? 4 : 2); side++) {
        const axis = side >> 1;
        const next = state.slice();
        next[side] += 0.04 / Math.max(widths[axis], 1e-6);
        const remaining = (1 - next[axis * 2] - next[axis * 2 + 1]) * widths[axis];
        if (remaining < Math.min(0.20, widths[axis]) - 1e-9) continue;
        const cand = original.map((sec) => connectorSection(sec, next));
        const ov = overlap(cand);
        if (ov.some((v, k) => v + 1e-9 < Math.min(0.15, initialOverlap[k] * 0.5) || v <= 0)) continue;
        if (isClear(cand, CONNECTOR_PART_CLEARANCE_MM + 0.02)) return cand;
        const sc = score(cand);
        if (!best || sc > best.sc + 1e-9) best = { next, cand, sc };
      }
      if (!best) return null;
      if (isClear(best.cand, CONNECTOR_PART_CLEARANCE_MM + 0.01)) return best.cand;
      state = best.next;
    }
    return null;
  };

  for (const lo of lowered) {
    const loHalf = lo.spineWidthMm * 0.5;
    for (const up of list) {
      if (up === lo) continue;
      const sp = up.spineSamples;
      const L = sp[sp.length - 1].s;
      const upHalf = up.spineWidthMm * 0.5;
      const n = Math.max(1, Math.ceil(L / 0.2));
      let secs = [];
      const flush = () => {
        if (secs.length >= 2) { pushWatertightLoft4(mb, secs); emitted++; }
        secs = [];
      };
      for (let i = 0; i <= n; i++) {
        const uf = bladeFrameAt(up, sp[0].s + (L - sp[0].s) * i / n);
        const q = project(lo, uf.x, uf.y);
        if (!q) { flush(); continue; }
        const movedCut = (lo.crackStarterEnds || []).some((w) => w.movedToContactEnd &&
          (w.endIndex === 0 ? q.s < w.sEnd : q.s > w.sStart));
        if (!movedCut || q.oldTop - q.newTop < 0.01) { flush(); continue; }

        // Measure lateral overlap across the lower blade, allowing crossing blades.
        const lf = q.fr;
        const upperHalfOnLower = upHalf;
        const lateralGap = Math.max(0, q.d - upperHalfOnLower);
        const originallyResting = uf.zEdge > q.oldTop + 0.3 &&
          uf.zBot <= q.oldTop + 0.10 && uf.zBot > q.newTop - 0.05 &&
          lateralGap < loHalf + 0.05;
        if (!originallyResting) { flush(); continue; }

        // Bridge the lateral offset between the two blades as well as the vertical gap.
        const lat = (lf.x - uf.x) * uf.nx + (lf.y - uf.y) * uf.ny;
        // Use the overlap along the upper blade normal; transverse direction is handled below.
        const sideA = Math.min(-upHalf, lat - Math.min(loHalf, upHalf));
        const sideB = Math.max(upHalf, lat + Math.min(loHalf, upHalf));
        let ax = uf.x + uf.nx * sideA, ay = uf.y + uf.ny * sideA;
        let bx = uf.x + uf.nx * sideB, by = uf.y + uf.ny * sideB;
        const alignment = Math.abs(uf.nx * lf.nx + uf.ny * lf.ny);
        if (alignment < 0.5) {
          // Crossing blades: put the short vertical connector on the lower blade center.
          ax = lf.x - lf.nx * Math.min(loHalf, upHalf);
          ay = lf.y - lf.ny * Math.min(loHalf, upHalf);
          bx = lf.x + lf.nx * Math.min(loHalf, upHalf);
          by = lf.y + lf.ny * Math.min(loHalf, upHalf);
        }
        const bottom = Math.max(lf.zBot + 0.05, Math.min(uf.zBot - 0.03, q.newTop - 0.15));
        const top = uf.zBot + 0.12;
        if (top <= bottom) { flush(); continue; }
        const original = [[[ax, ay, bottom], [bx, by, bottom], [bx, by, top], [ax, ay, top]]];
        const overlap = (cand) => {
          const S = cand[0];
          const width = Math.hypot(S[1][0] - S[0][0], S[1][1] - S[0][1]);
          let upper = 0, lower = 0;
          const samples = 40;
          for (let k = 0; k < samples; k++) {
            const p = connectorLerp(S[0], S[1], (k + 0.5) / samples);
            if (connectorSpineDistance(up, p[0], p[1]) <= upHalf + 1e-6) upper += width / samples;
            if (connectorSpineDistance(lo, p[0], p[1]) <= loHalf + 1e-6) lower += width / samples;
          }
          return [upper, lower];
        };
        const prev = secs.length ? secs[secs.length - 1] : null;
        let fitted = fitConnector(original,
          (cand, req) => segmentClear(prev || cand[0], cand[0], req) &&
            (!prev || segmentClear(cand[0], cand[0], req)),
          overlap);
        if (!fitted && prev) {
          // Start a separate connector if the joint with the previous section cannot clear.
          flush();
          fitted = fitConnector(original,
            (cand, req) => segmentClear(cand[0], cand[0], req), overlap);
        }
        if (!fitted) { flush(); continue; }
        secs.push(fitted[0]);
      }
      flush();
    }

    // Struts whose lower end originally rested on this blade.
    for (const group of structures || []) {
      for (const item of group || []) {
        if (!item) continue;
        const segs = Array.isArray(item.segments) && item.segments.length ? item.segments : [item];
        for (const seg of segs) {
          for (const e of [0, 1]) {
            const o = 1 - e;
            const x = seg["x" + e], y = seg["y" + e], z = seg["z" + e], zo = seg["z" + o];
            if (![x, y, z, zo].every(Number.isFinite) || zo <= z + 0.05) continue;
            const q = project(lo, x, y);
            if (!q || q.oldTop - q.newTop < 0.01) continue;
            const cut = (lo.crackStarterEnds || []).some((w) => w.movedToContactEnd &&
              (w.endIndex === 0 ? q.s < w.sEnd : q.s > w.sStart));
            if (!cut) continue;
            const r = Math.max(0.12, Number(seg["r" + e]) || (Number(item.diameterMm) || 0.4) * 0.5);
            if (q.d > loHalf + r * 0.5) continue;
            if (z < q.oldTop - 0.30 || z > q.oldTop + 0.30 || z - r >= q.oldTop + 0.30) continue;
            if (z <= q.newTop - 0.05) continue;
            const lf = q.fr;
            const bottom = Math.max(lf.zBot + 0.05, q.newTop - 0.15);
            const hw = Math.max(0.12, Math.min(r, loHalf));
            const lat = (x - lf.x) * lf.nx + (y - lf.y) * lf.ny;
            const a = Math.min(-hw, lat - hw), b = Math.max(hw, lat + hw);
            // Limit the connector to the width needed to join the strut and blade.
            const tangent = [-lf.ny, lf.nx];
            const cx = lf.x, cy = lf.y;
            const along = (x - lf.x) * tangent[0] + (y - lf.y) * tangent[1];
            const mx = cx + tangent[0] * along, my = cy + tangent[1] * along;
            const ring = [[a, -hw], [b, -hw], [b, hw], [a, hw]].map(([u, v]) =>
              [mx + lf.nx * u + tangent[0] * v, my + lf.ny * u + tangent[1] * v]);
            const bottomRing = ring.map((p) => [p[0], p[1], bottom]);
            const topRing = ring.map((p) => [p[0], p[1], z + 0.05]);
            if (z + 0.05 <= bottom) continue;
            const overlap = (cand) => {
              const S = cand[0];
              const area = Math.hypot(S[1][0] - S[0][0], S[1][1] - S[0][1]) *
                Math.hypot(S[3][0] - S[0][0], S[3][1] - S[0][1]);
              let strut = 0, lower = 0;
              const samples = 12;
              for (let i = 0; i < samples; i++) for (let j = 0; j < samples; j++) {
                const p = connectorPoint(S, S, (i + 0.5) / samples, (j + 0.5) / samples, 0);
                if (Math.hypot(p[0] - x, p[1] - y) <= r + 1e-6) strut += area / (samples * samples);
                if (connectorSpineDistance(lo, p[0], p[1]) <= loHalf + 1e-6) lower += area / (samples * samples);
              }
              // Return equivalent widths for the common minimum-overlap test.
              return [Math.sqrt(strut), Math.sqrt(lower)];
            };
            const fitted = fitConnector([bottomRing, topRing],
              (cand, req) => segmentClear(cand[0], cand[1], req), overlap, true);
            if (!fitted) continue;
            pushWatertightLoft4(mb, fitted);
            emitted++;
          }
        }
      }
    }
  }
  return emitted;
}

// Plan vaulted >=54 deg buttress piers transitioning unobstructed blade undersides cleanly down to the raft.
export function planBladeUndersideButtresses({ blades, grid, opts = {}, raftZTop = 0.8, pointMinDistFn = null }) {
  if (!blades || !blades.length || !grid || opts.bladeUndersideButtress === false) return { buttressBladeCount: 0, pierCount: 0 };
  const { positions, bounds } = grid;
  const maxHeightMm = Number(opts.bladeButtressMaxHeightMm ?? 26.0);
  const minClear = Math.max(0.35, Number(opts.minClearanceMm ?? 0.45));
  const tanArch = Math.tan(54.0 * DEG);
  const zFoot = Math.max(0.0, raftZTop - 0.20);
  const rayIdx = buildDownRayIndex(positions, bounds, 1.0);

  let buttressBladeCount = 0;
  let pierCount = 0;

  for (let bi = 0; bi < blades.length; bi++) {
    const bl = blades[bi];
    if (!bl || bl.undersideButtress || bl.feedMode !== "tree" || !bl.spineSamples || bl.spineSamples.length < 2) continue;
    const L = bl.lengthMm;
    if (L < 3.5) continue;
    let maxZBot = -Infinity, minZBot = Infinity, minS = 0;
    for (let i = 0; i < bl.spineSamples.length; i++) {
      const sp = bl.spineSamples[i];
      if (sp.zBot > maxZBot) maxZBot = sp.zBot;
      if (sp.zBot < minZBot) { minZBot = sp.zBot; minS = sp.s; }
    }
    if (maxZBot > maxHeightMm || minZBot < zFoot + 0.5) continue;

    const swHalf = bl.spineWidthMm * 0.5;
    const pierTopHalf = Math.max(0.15, swHalf - 0.03);
    const pierBotHalf = Math.min(0.80, Math.max(pierTopHalf + 0.14, pierTopHalf + 0.022 * maxZBot));
    const wPier = Math.max(1.15, Math.min(1.50, bl.spineWidthMm * 1.9));
    const halfPier = wPier * 0.5;
    const archTopRibMm = 0.65;

    // Build initial pier intervals: low end, high end, and interior V-corner (if corner-wrapped)
    let piers = [
      { sA: 0, sB: Math.min(L, wPier) },
      { sA: Math.max(0, L - wPier), sB: L },
    ];
    if (minS > wPier + 1.0 && minS < L - wPier - 1.0) {
      piers.push({ sA: Math.max(0, minS - halfPier * 1.15), sB: Math.min(L, minS + halfPier * 1.15) });
    }
    const sortAndMerge = (list) => {
      list.sort((a, b) => a.sA - b.sA);
      const m = [];
      for (const p of list) {
        if (m.length && p.sA - m[m.length - 1].sB < 1.2) {
          m[m.length - 1].sB = Math.max(m[m.length - 1].sB, p.sB);
        } else {
          m.push({ sA: p.sA, sB: p.sB });
        }
      }
      return m;
    };
    piers = sortAndMerge(piers);

    // Subdivide wide spans so piers stay spaced cleanly (~4.5-6.5 mm apart)
    const maxGapMm = 6.5;
    for (let iter = 0; iter < 12; iter++) {
      let split = false;
      const next = piers.slice();
      for (let i = 0; i < piers.length - 1; i++) {
        const gA = piers[i].sB, gB = piers[i + 1].sA;
        const gap = gB - gA;
        if (gap > maxGapMm) {
          const sMid = 0.5 * (gA + gB);
          next.push({ sA: Math.max(gA, sMid - halfPier), sB: Math.min(gB, sMid + halfPier) });
          split = true;
        }
      }
      if (!split) break;
      piers = sortAndMerge(next);
      if (piers.length > 24) break;
    }

    // Precompute top-anchored 55 deg gothic arch peak for each window gap:
    // vertical pier faces rise to zShoulder, then 55 deg arch flanks meet at zApex = zBot(sPeak) - 0.65 mm.
    const tanGothic = Math.tan(55.0 * DEG);
    const gaps = [];
    for (let i = 0; i < piers.length - 1; i++) {
      const gA = piers[i].sB, gB = piers[i + 1].sA;
      const sPeak = 0.5 * (gA + gB);
      const frPeak = bladeFrameAt(bl, sPeak);
      const zApex = Math.max(zFoot, frPeak.zBot - archTopRibMm);
      gaps.push({ gA, gB, sPeak, zApex });
    }

    // Evaluate zUnder(s) for any s along [0, L]
    const evalZUnder = (s) => {
      const fr = bladeFrameAt(bl, s);
      for (let i = 0; i < piers.length; i++) {
        if (s >= piers[i].sA - 1e-6 && s <= piers[i].sB + 1e-6) return zFoot;
      }
      for (let i = 0; i < gaps.length; i++) {
        const gp = gaps[i];
        if (s > gp.gA && s < gp.gB) {
          const zArch = Math.max(zFoot, gp.zApex - Math.abs(s - gp.sPeak) * tanGothic);
          return Math.min(fr.zBot - 0.20, zArch);
        }
      }
      return zFoot;
    };

    // Check vertical & lateral part clearance for every pier and arch span
    let allClear = true;
    const checkStep = 1.0;
    const nCheck = Math.max(4, Math.ceil(L / checkStep));
    const latClear = pierBotHalf + minClear;
    for (let k = 0; k <= nCheck && allClear; k++) {
      const s = (L * k) / nCheck;
      const fr = bladeFrameAt(bl, s);
      const zU = evalZUnder(s);
      const zTopCheck = fr.zBot - 0.15;
      if (zTopCheck <= zU + 0.05) continue;
      // Downward ray check at center and lateral flanks
      for (const side of [0, -1, 1]) {
        const qx = fr.x + fr.nx * latClear * side;
        const qy = fr.y + fr.ny * latClear * side;
        const hz = highestSurfaceBelow(rayIdx, positions, qx, qy, zTopCheck, 0.05);
        if (Number.isFinite(hz) && hz >= zU - minClear) {
          allClear = false;
          break;
        }
      }
      if (allClear && pointMinDistFn) {
        // Also check pier foot clearance to part mesh
        if (zU <= raftZTop + 0.5) {
          const dFoot = pointMinDistFn(grid, fr.x, fr.y, Math.max(0.2, raftZTop + 0.2), latClear, -1);
          if (dFoot < latClear) allClear = false;
        }
      }
    }
    if (!allClear) continue;

    // Build sorted loft stations (pier edges, arch peaks, spine samples)
    const stSet = new Set([0, L]);
    for (const sp of bl.spineSamples) stSet.add(sp.s);
    for (let i = 0; i < piers.length; i++) {
      stSet.add(piers[i].sA);
      stSet.add(piers[i].sB);
      if (i < piers.length - 1) {
        const gA = piers[i].sB, gB = piers[i + 1].sA;
        if (gB - gA > 0.12) {
          stSet.add(gA + 0.03);
          stSet.add(gB - 0.03);
        }
        stSet.add(0.5 * (gA + gB));
      }
    }
    const rawS = Array.from(stSet).filter((v) => v >= -1e-9 && v <= L + 1e-9).sort((a, b) => a - b);
    const cleanS = [];
    for (const v of rawS) {
      if (cleanS.length && v - cleanS[cleanS.length - 1] < 0.02) {
        if (Math.abs(v - L) < 1e-9) cleanS[cleanS.length - 1] = L;
        continue;
      }
      cleanS.push(Math.max(0, Math.min(L, v)));
    }
    if (cleanS[cleanS.length - 1] < L - 1e-6) cleanS.push(L);
    const stations = cleanS.map((s) => ({ s, zUnder: evalZUnder(s) }));

    // Record pier world centers for contoured raft anchoring
    const pierRecords = piers.map((p) => {
      const sMid = 0.5 * (p.sA + p.sB);
      const fr0 = bladeFrameAt(bl, p.sA);
      const frM = bladeFrameAt(bl, sMid);
      const fr1 = bladeFrameAt(bl, p.sB);
      return {
        sA: p.sA, sB: p.sB, sMid,
        x0: fr0.x, y0: fr0.y,
        x: frM.x, y: frM.y, zBot: frM.zBot,
        x1: fr1.x, y1: fr1.y,
      };
    });

    bl.undersideButtress = {
      zFoot,
      pierTopHalf,
      pierBotHalf,
      piers: pierRecords,
      stations,
    };

    // Grounded buttress piers transition directly down into the raft, so no redundant
    // curved tree-feed branches or duplicate trunks are needed beside the piers.
    bl.feedAnchors = [];
    bl.unlinkedAnchorCount = 0;

    buttressBladeCount++;
    pierCount += pierRecords.length;
  }

  return { buttressBladeCount, pierCount };
}

// Hole panel for the continuous web: silhouette follows the strip bottom, the 43 deg flare and the neck,
// with sloped top/bottom allowed along a diagonal edge.
function emitContinuousWebPanelWithHole(mb, originX, originY, tx, ty, nx, ny, sA, sB, zBotA, zBotB, zFlareA, zFlareB, zTopA, zTopB, twHalf, nwHalf, holeS, holeZ, holeR, holeSides = 12) {
  const nSides = Math.max(8, Math.min(20, Math.round(holeSides)));
  const lerp = (a, b, s) => a + (b - a) * Math.max(0, Math.min(1, (s - sA) / Math.max(1e-6, sB - sA)));
  const widthAt = (s, z) => {
    const zf = lerp(zFlareA, zFlareB, s), zt = lerp(zTopA, zTopB, s);
    if (z <= zf) return twHalf;
    const f = Math.max(0, Math.min(1, (z - zf) / Math.max(1e-6, zt - zf)));
    return twHalf + (nwHalf - twHalf) * f;
  };
  const pt3 = (sLoc, z, sideSign) => {
    const hw = widthAt(sLoc, z) * sideSign;
    return [originX + tx * sLoc + nx * hw, originY + ty * sLoc + ny * hw, z];
  };
  const outer2D = [[sA, zBotA], [sB, zBotB], [sB, zFlareB], [sB, zTopB], [sA, zTopA], [sA, zFlareA]];
  const hole2D = [];
  for (let i = 0; i < nSides; i++) {
    const ang = (i * 2 * Math.PI) / nSides;
    hole2D.push([holeS + holeR * Math.cos(ang), holeZ + holeR * Math.sin(ang)]);
  }
  // Radial triangulation between the convex outer polygon and the hole ring, ordered by angle.
  const angOf = (p) => Math.atan2(p[1] - holeZ, p[0] - holeS);
  const events = [];
  outer2D.forEach((p, i) => events.push({ kind: "o", p, a: angOf(p), i }));
  hole2D.forEach((p, i) => events.push({ kind: "h", p, a: angOf(p), i }));
  events.sort((u, v) => u.a - v.a);
  const annulus = [];
  // start from first outer vertex event
  const startIdx = events.findIndex((e) => e.kind === "o");
  const seq = events.slice(startIdx).concat(events.slice(0, startIdx));
  let curO = seq[0].p;
  let curH = null;
  // find hole vertex just before start (last hole event)
  for (let k = seq.length - 1; k >= 0; k--) if (seq[k].kind === "h") { curH = seq[k].p; break; }
  for (let k = 1; k <= seq.length; k++) {
    const e = seq[k % seq.length];
    if (e.kind === "h") {
      annulus.push([curO, curH, e.p]);
      curH = e.p;
    } else {
      annulus.push([curO, curH, e.p]);
      curO = e.p;
    }
  }
  const tris = [];
  for (const [a, b, c] of annulus) {
    tris.push([pt3(a[0], a[1], -1), pt3(b[0], b[1], -1), pt3(c[0], c[1], -1)]);
    tris.push([pt3(a[0], a[1], +1), pt3(c[0], c[1], +1), pt3(b[0], b[1], +1)]);
  }
  for (let e = 0; e < outer2D.length; e++) {
    const a = outer2D[e], b = outer2D[(e + 1) % outer2D.length];
    tris.push([pt3(a[0], a[1], -1), pt3(b[0], b[1], -1), pt3(b[0], b[1], +1)]);
    tris.push([pt3(a[0], a[1], -1), pt3(b[0], b[1], +1), pt3(a[0], a[1], +1)]);
  }
  for (let i = 0; i < nSides; i++) {
    const a = hole2D[i], b = hole2D[(i + 1) % nSides];
    tris.push([pt3(a[0], a[1], -1), pt3(b[0], b[1], +1), pt3(b[0], b[1], -1)]);
    tris.push([pt3(a[0], a[1], -1), pt3(a[0], a[1], +1), pt3(b[0], b[1], +1)]);
  }
  let vol6 = 0;
  for (const [a, b, c] of tris) vol6 += signedVolume6(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  const flip = vol6 < 0;
  for (const [a, b, c] of tris) {
    if (flip) mb.addTri(a[0], a[1], a[2], c[0], c[1], c[2], b[0], b[1], b[2]);
    else mb.addTri(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  }
}

// Feed elevated notched blades from below using redundant >= 45 deg tree trunks/branches.
// Reuses existing trunks with available fan-out capacity or spawns separated vertical trunks.
// Never places a dense picket fence of vertical columns under every tooth.
export function connectBladesWithTreeFeeds({
  blades,
  trunks,
  roots,
  branches,
  tips = [],
  bays = [],
  lattice = null,
  grid,
  opts,
  raftZTop,
  rootZ0,
  minAttachZ,
  clampToPlate,
  segmentClearanceCheck,
  clusterIdBase = 1000,
}) {
  if (!blades || !blades.length) {
    return {
      linkedAnchors: 0,
      spawnedTrunks: 0,
      backboneLinkedAnchors: 0,
      dedicatedLinkedAnchors: 0,
      backboneFeedBranches: 0,
      dedicatedFeedBranches: 0,
      extendedPillars: 0,
    };
  }

  const branchR = Math.max(0.32, Number(opts.branchDiameterMm || 0.96) * 0.5);
  const autoGrade = opts.autoGradePillarDiameters !== false;
  const fixedTrunkD = Number(opts.trunkDiameterMm || opts.initTrunkDiameterMm || 1.40);
  const trunkDForHeight = (h) => autoGrade ? computePillarDiameterMm(h, opts, { loadCount: 1, hasHeavy: true }) : Math.max(0.90, fixedTrunkD);
  const trunkR = (autoGrade ? Number(opts.shortPillarDiameterMm ?? 1.20) : Math.max(0.90, fixedTrunkD)) * 0.5;
  const maxFeedSpanMm = Math.max(4.0, Number(opts.maxBranchSpanMm ?? 10.0));
  const minClear = Number(opts.minClearanceMm ?? 0.55);
  const globalLattice = lattice || createGlobalLattice(grid.bounds, opts);
  const allowHalfPitch = opts.allowHalfPitchFallback !== false;
  const noTouchClear = Number(opts.noTouchClearanceMm ?? 1.40);
  const pb = opts.plateBounds || { minX: 0, maxX: 233, minY: 0, maxY: 142 };
  const margin = Number(opts.raftMarginMm ?? 3.0) + 1.0;
  const minFeedTan = Math.tan(BLADE_FEED_MIN_DEG * DEG);
  const maxFeedLat = Math.max(1.2, (maxFeedSpanMm - 0.1) / Math.sqrt(1 + minFeedTan * minFeedTan));
  // Allow low blade anchors to attach closer to raft top while staying strictly above it.
  const effMinAttachZ = Math.min(minAttachZ, Math.max(raftZTop + 0.35, rootZ0 + 0.35));

  // Precompute bay lookup helper so blade feeds strongly prefer planned backbone pillars in the same bay.
  const findBayIdForPoint = (x, y) => {
    for (let i = 0; i < bays.length; i++) {
      if (pointInBay(x, y, bays[i], 0.05)) return bays[i].id;
    }
    return -1;
  };
  const isPlannedBackbone = (tr) => Boolean(tr && tr.bladeId === undefined && tr.bayId !== undefined && tr.bayId >= 0);

  // Track branch fan-out per trunk id
  const trunkTipSet = new Map();
  for (let i = 0; i < branches.length; i++) {
    const br = branches[i];
    let s = trunkTipSet.get(br.trunkId);
    if (!s) { s = new Set(); trunkTipSet.set(br.trunkId, s); }
    s.add(br.tipId);
  }
  const getFanout = (tid) => (trunkTipSet.get(tid) ? trunkTipSet.get(tid).size : 0);
  const markFanout = (tid, refId) => {
    let s = trunkTipSet.get(tid);
    if (!s) { s = new Set(); trunkTipSet.set(tid, s); }
    s.add(refId);
  };

  // Count XY crossings between a candidate blade feed branch and existing tip branches in other bays.
  const countCrossBayTipCrossings = (x0, y0, x1, y1, feedBayId) => {
    const cand = { x0, y0, x1, y1 };
    let hits = 0;
    for (let i = 0; i < branches.length; i++) {
      const eb = branches[i];
      if (eb.kind === "blade_feed" || eb.bladeId !== undefined) continue;
      if (feedBayId >= 0 && eb.bayId === feedBayId) continue;
      if (segmentsCross2D(cand, eb)) hits++;
    }
    return hits;
  };

  // Check whether a candidate blade feed crosses an existing tip branch in the same bay (soft tie-breaker).
  const countSameBayBranchCrossings = (x0, y0, x1, y1, feedBayId, trunkId) => {
    if (feedBayId < 0) return 0;
    const cand = { x0, y0, x1, y1 };
    let hits = 0;
    for (let i = 0; i < branches.length; i++) {
      const eb = branches[i];
      if (eb.bayId !== feedBayId || eb.trunkId === trunkId) continue;
      if (segmentsCross2D(cand, eb)) hits++;
    }
    return hits;
  };

  // Try extending a trimmed vertical planned backbone pillar upward so it can feed a blade anchor steeply.
  const tryVerticalExtension = (tr, anc) => {
    if (!tr.isVertical) return null;
    const rx = tr.rootX, ry = tr.rootY;
    const lat = Math.hypot(rx - anc.x, ry - anc.y);
    if (lat < 1.0 || lat > maxFeedLat + 0.05) return null;
    const maxExtZ = anc.z - 0.65;
    if (maxExtZ <= tr.hubZ + 0.15) return null;
    const dzSpanCap = Math.sqrt(Math.max(0.25, maxFeedSpanMm * maxFeedSpanMm - lat * lat));
    const dzMin = lat * minFeedTan;
    const dzTarget = Math.min(dzSpanCap - 0.12, Math.max(dzMin + 0.08, Math.max(0.8, lat * Math.tan(BLADE_FEED_TARGET_DEG * DEG))));
    const needZ = anc.z - dzTarget;
    const extZ = Math.max(tr.hubZ + 0.18, Math.min(maxExtZ, Math.max(needZ, anc.z - dzSpanCap + 0.05)));
    const len3 = Math.hypot(anc.x - rx, anc.y - ry, anc.z - extZ);
    if (len3 > maxFeedSpanMm) return null;
    const deg = segmentElevationDeg(rx, ry, extZ, anc.x, anc.y, anc.z, true);
    if (!(deg >= BLADE_FEED_MIN_DEG && deg <= BLADE_FEED_MAX_DEG)) return null;
    const extR = autoGrade
      ? computePillarDiameterMm(Math.max(0.1, extZ - rootZ0), opts, { loadCount: MAX_BRANCH_FANOUT, hasHeavy: true }) * 0.5
      : Math.max(0.45, Number(tr.diameterMm || trunkDForHeight(extZ - rootZ0)) * 0.5);
    const extChk = segmentClearanceCheck(grid, rx, ry, tr.hubZ, rx, ry, extZ, minClear, noTouchClear, extR, 0, 0);
    if (!extChk.ok) return null;
    const brChk = segmentClearanceCheck(grid, rx, ry, extZ, anc.x, anc.y, anc.z, minClear, noTouchClear, branchR, 0, 1.0);
    if (!brChk.ok) return null;
    return { x: rx, y: ry, z: extZ, deg, extended: true };
  };

  const tryCommitBackboneOrExisting = (tr, bl, anc, refId, allowCrossBay) => {
    const useBackbone = isPlannedBackbone(tr);
    const feedBayId = useBackbone ? tr.bayId : (bays.length + bl.id);
    const maxReachLat = Math.min(maxFeedLat, Math.max(1.0, (anc.z - effMinAttachZ) / minFeedTan));
    const dxy = Math.hypot((tr.rootX ?? tr.x) - anc.x, (tr.rootY ?? tr.y) - anc.y);
    if (dxy < 1.0 || dxy > maxReachLat + 0.05) return null;

    let att = findSteepAttachmentOnTrunk(tr, anc.x, anc.y, anc.z, effMinAttachZ, Math.max(minFeedTan, TARGET_GEN_TAN));
    let extended = false;
    if (att) {
      const deg = segmentElevationDeg(att.x, att.y, att.z, anc.x, anc.y, anc.z, true);
      const len3 = Math.hypot(anc.x - att.x, anc.y - att.y, anc.z - att.z);
      if (!(deg >= BLADE_FEED_MIN_DEG && deg <= BLADE_FEED_MAX_DEG)) att = null;
      else if (Math.hypot(att.x - anc.x, att.y - anc.y) < 1.0) att = null;
      else if (len3 > maxFeedSpanMm) att = null;
      else {
        const chk = segmentClearanceCheck(grid, att.x, att.y, att.z, anc.x, anc.y, anc.z, minClear, noTouchClear, branchR, 0, 1.0);
        if (!chk.ok) att = null;
        else att = { x: att.x, y: att.y, z: att.z, deg, extended: false };
      }
    }
    if (!att) {
      const ext = tryVerticalExtension(tr, anc);
      if (ext) { att = ext; extended = true; }
    }
    if (!att) return null;

    const crossBayHits = countCrossBayTipCrossings(att.x, att.y, anc.x, anc.y, feedBayId);
    if (!allowCrossBay && crossBayHits > 0) return null;

    const sameBayHits = countSameBayBranchCrossings(att.x, att.y, anc.x, anc.y, feedBayId, tr.id);
    return { tr, att, extended, useBackbone, feedBayId, crossBayHits, sameBayHits, dxy };
  };

  let linkedAnchors = 0;
  let spawnedTrunks = 0;
  let backboneLinkedAnchors = 0;
  let dedicatedLinkedAnchors = 0;
  let backboneFeedBranches = 0;
  let dedicatedFeedBranches = 0;
  let extendedPillars = 0;

  for (let bi = 0; bi < blades.length; bi++) {
    const bl = blades[bi];
    if (bl.feedMode !== "tree" || !bl.feedAnchors || !bl.feedAnchors.length) continue;

    const bladeTrunkSet = new Set();
    const bladeBayId = bays.length + bl.id;

    // Deterministic blade-aligned orthonormal frame (zero index-based angle jitter).
    const btx = bl.x1 - bl.x0, bty = bl.y1 - bl.y0;
    const btl = Math.hypot(btx, bty) || 1;
    const ux = btx / btl, uy = bty / btl;
    const nx = -uy, ny = ux;
    const axisDirs = [
      [nx, ny], [-nx, -ny],
      [ux, uy], [-ux, -uy],
      [0.7071 * (nx + ux), 0.7071 * (ny + uy)],
      [0.7071 * (nx - ux), 0.7071 * (ny - uy)],
      [0.7071 * (-nx + ux), 0.7071 * (-ny + uy)],
      [0.7071 * (-nx - ux), 0.7071 * (-ny - uy)],
      [1, 0], [-1, 0], [0, 1], [0, -1],
    ];

    for (let ai = 0; ai < bl.feedAnchors.length; ai++) {
      const anc = bl.feedAnchors[ai];
      const refId = 100000 + bi * 100 + ai;
      const wantPerAnchor = bl.feedAnchors.length >= 2 ? 1 : 2;
      const connected = new Set();
      const ancBayId = findBayIdForPoint(anc.x, anc.y);
      let ancUsedBackbone = false;

      // Helper: try reusing existing pillars (backbone first, same bay first, zero cross-bay XY when strict)
      const tryReusePass = (allowCrossBay) => {
        const candidates = [];
        for (let ti = 0; ti < trunks.length; ti++) {
          const tr = trunks[ti];
          if (connected.has(tr.id)) continue;
          if (getFanout(tr.id) >= MAX_BRANCH_FANOUT) continue;
          const d = Math.hypot((tr.rootX ?? tr.x) - anc.x, (tr.rootY ?? tr.y) - anc.y);
          const maxD = Math.min(maxFeedLat, Math.max(1.0, (anc.z - effMinAttachZ) / minFeedTan));
          if (d < 1.0 || d > maxD + 0.05) continue;
          const isBackbone = isPlannedBackbone(tr);
          const sameAncBay = isBackbone && ancBayId >= 0 && tr.bayId === ancBayId;
          const sameBladeBay = tr.bladeId === bl.id;
          candidates.push({ tr, d, isBackbone, sameAncBay, sameBladeBay });
        }
        candidates.sort((a, b) =>
          (a.isBackbone === b.isBackbone ? 0 : (a.isBackbone ? -1 : 1)) ||
          (a.sameAncBay === b.sameAncBay ? 0 : (a.sameAncBay ? -1 : 1)) ||
          (a.sameBladeBay === b.sameBladeBay ? 0 : (a.sameBladeBay ? -1 : 1)) ||
          (a.d - b.d)
        );

        const viable = [];
        for (let k = 0; k < candidates.length && viable.length < 16; k++) {
          const res = tryCommitBackboneOrExisting(candidates[k].tr, bl, anc, refId, allowCrossBay);
          if (res) viable.push(res);
        }
        viable.sort((a, b) =>
          (a.useBackbone === b.useBackbone ? 0 : (a.useBackbone ? -1 : 1)) ||
          (a.crossBayHits - b.crossBayHits) ||
          (a.sameBayHits - b.sameBayHits) ||
          (a.dxy - b.dxy)
        );

        for (let v = 0; v < viable.length && connected.size < wantPerAnchor; v++) {
          const pick = viable[v];
          const tr = pick.tr;
          if (connected.has(tr.id) || getFanout(tr.id) >= MAX_BRANCH_FANOUT) continue;
          if (pick.extended) {
            const lastSeg = tr.segments[tr.segments.length - 1];
            tr.segments.push({
              x0: lastSeg.x1, y0: lastSeg.y1, z0: lastSeg.z1,
              x1: pick.att.x, y1: pick.att.y, z1: pick.att.z,
              lengthMm: Math.max(0.05, pick.att.z - lastSeg.z1),
              r0: trunkR * 0.9, r1: trunkR * 0.9,
            });
            tr.hubX = pick.att.x;
            tr.hubY = pick.att.y;
            tr.hubZ = pick.att.z;
            extendedPillars++;
          }
          branches.push({
            id: branches.length,
            trunkId: tr.id,
            tipId: refId,
            bladeId: bl.id,
            bayId: pick.feedBayId,
            kind: "blade_feed",
            reusedBackbonePillar: pick.useBackbone,
            x0: pick.att.x, y0: pick.att.y, z0: pick.att.z,
            x1: anc.x, y1: anc.y, z1: anc.z,
            r0: Math.min(Math.max(0.32, branchR * 0.98), Number(tr.diameterMm || 1.2) * 0.45),
            r1: Math.max(0.30, Math.min(branchR * 0.82, 0.40)),
            diameterMm: branchR * 2,
            angleDeg: Number(pick.att.deg.toFixed(1)),
          });
          connected.add(tr.id);
          bladeTrunkSet.add(tr.id);
          markFanout(tr.id, refId);
          if (pick.useBackbone) {
            ancUsedBackbone = true;
            backboneFeedBranches++;
          } else {
            dedicatedFeedBranches++;
          }
        }
      };

      // Helper: spawn/reuse straight vertical pillars snapped strictly to the global XY lattice
      // (full-pitch nodes first; half-pitch sub-nodes only when zero full-pitch nodes work).
      const feedTan = Math.tan(BLADE_FEED_TARGET_DEG * DEG);
      const availH = Math.max(0.6, anc.z - effMinAttachZ);
      const rMax = Math.max(1.15, Math.min(maxFeedLat, availH / minFeedTan));
      const collectLatticeCandidates = (halfMode) => {
        const step = halfMode ? globalLattice.halfPitch : globalLattice.pitch;
        const ix0 = Math.floor((anc.x - rMax - globalLattice.originX) / step);
        const ix1 = Math.ceil((anc.x + rMax - globalLattice.originX) / step);
        const iy0 = Math.floor((anc.y - rMax - globalLattice.originY) / step);
        const iy1 = Math.ceil((anc.y + rMax - globalLattice.originY) / step);
        const list = [];
        for (let iy = iy0; iy <= iy1; iy++) {
          const ry = Number((globalLattice.originY + iy * step).toFixed(6));
          if (ry < pb.minY + margin || ry > pb.maxY - margin) continue;
          for (let ix = ix0; ix <= ix1; ix++) {
            if (halfMode && Math.abs(ix) % 2 === 0 && Math.abs(iy) % 2 === 0) continue;
            const rx = Number((globalLattice.originX + ix * step).toFixed(6));
            if (rx < pb.minX + margin || rx > pb.maxX - margin) continue;
            const lat = Math.hypot(rx - anc.x, ry - anc.y);
            if (lat < 1.0 || lat > rMax + 0.05) continue;
            list.push({
              rx,
              ry,
              lat,
              gx: halfMode ? ix * 0.5 : ix,
              gy: halfMode ? iy * 0.5 : iy,
              isHalfPitch: halfMode && (Math.abs(ix) % 2 === 1 || Math.abs(iy) % 2 === 1),
            });
          }
        }
        list.sort((a, b) => (a.lat - b.lat) || (a.ry - b.ry) || (a.rx - b.rx));
        return list;
      };
      const fullNodes = collectLatticeCandidates(false);
      const halfNodes = allowHalfPitch ? collectLatticeCandidates(true) : [];

      const tryDedicatedPass = (allowCrossBay) => {
        const tiers = allowHalfPitch ? [fullNodes, halfNodes] : [fullNodes];
        for (let tierIdx = 0; tierIdx < tiers.length && connected.size < wantPerAnchor; tierIdx++) {
          const nodes = allowCrossBay
            ? tiers[tierIdx].slice().sort((a, b) =>
                (countCrossBayTipCrossings(a.rx, a.ry, anc.x, anc.y, bladeBayId) -
                 countCrossBayTipCrossings(b.rx, b.ry, anc.x, anc.y, bladeBayId)) ||
                (a.lat - b.lat)
              )
            : tiers[tierIdx];
          for (let ni = 0; ni < nodes.length && connected.size < wantPerAnchor; ni++) {
            const node = nodes[ni];
            const rx = node.rx;
            const ry = node.ry;
            const lat = node.lat;

            // Reuse an already-spawned pillar in this blade's local bay on the same lattice node
            let reused = false;
            for (let ti = 0; ti < trunks.length; ti++) {
              const ex = trunks[ti];
              if (ex.bladeId !== bl.id || connected.has(ex.id)) continue;
              if (getFanout(ex.id) >= MAX_BRANCH_FANOUT) continue;
              if (Math.hypot((ex.rootX ?? ex.x) - rx, (ex.rootY ?? ex.y) - ry) > 0.6) continue;
              const hubZ = Number(ex.hubZ);
              const aLen = Math.hypot(anc.x - ex.hubX, anc.y - ex.hubY, anc.z - hubZ);
              if (aLen > maxFeedSpanMm) continue;
              const aDeg = segmentElevationDeg(ex.hubX, ex.hubY, hubZ, anc.x, anc.y, anc.z, true);
              if (!(aDeg >= BLADE_FEED_MIN_DEG && aDeg <= BLADE_FEED_MAX_DEG)) continue;
              if (!allowCrossBay && countCrossBayTipCrossings(ex.hubX, ex.hubY, anc.x, anc.y, bladeBayId) > 0) continue;
              const brChk0 = segmentClearanceCheck(grid, ex.hubX, ex.hubY, hubZ, anc.x, anc.y, anc.z, minClear, noTouchClear, branchR, 0, 1.0);
              if (!brChk0.ok) continue;
              branches.push({
                id: branches.length, trunkId: ex.id, tipId: refId, bladeId: bl.id, bayId: bladeBayId,
                kind: "blade_feed", reusedBackbonePillar: false,
                x0: ex.hubX, y0: ex.hubY, z0: hubZ, x1: anc.x, y1: anc.y, z1: anc.z,
                r0: Math.min(Math.max(0.32, branchR * 0.98), Number(ex.diameterMm || 1.2) * 0.45),
                r1: Math.max(0.30, Math.min(branchR * 0.82, 0.40)), diameterMm: branchR * 2,
                angleDeg: Number(aDeg.toFixed(1)),
              });
              connected.add(ex.id);
              bladeTrunkSet.add(ex.id);
              markFanout(ex.id, refId);
              dedicatedFeedBranches++;
              reused = true;
              break;
            }
            if (reused) continue;

            // Keep clean break-away separation from existing pillars (allow half-pitch spacing 3.0 mm cleanly)
            const minPillarSep = node.isHalfPitch ? 1.9 : 2.2;
            let tooClose = false;
            for (let ti = 0; ti < trunks.length; ti++) {
              const ex = trunks[ti];
              if (Math.hypot((ex.rootX ?? ex.x) - rx, (ex.rootY ?? ex.y) - ry) < minPillarSep) {
                tooClose = true; break;
              }
            }
            if (tooClose) continue;

            const dzSpanCap = Math.sqrt(Math.max(0.25, maxFeedSpanMm * maxFeedSpanMm - lat * lat));
            const dzMinReq = lat * minFeedTan;
            const desiredDz = Math.min(dzSpanCap - 0.12, Math.max(dzMinReq + 0.05, Math.max(0.95, lat * feedTan)));
            let zTop = Math.max(effMinAttachZ, anc.z - desiredDz);
            if (zTop >= anc.z - 0.4) zTop = anc.z - 0.4;
            if (zTop < rootZ0 + 0.35) zTop = Math.min(anc.z - 0.4, rootZ0 + 0.35);
            const feedLen = Math.hypot(anc.x - rx, anc.y - ry, anc.z - zTop);
            if (feedLen > maxFeedSpanMm) continue;
            const angDeg = segmentElevationDeg(rx, ry, zTop, anc.x, anc.y, anc.z, true);
            if (!(angDeg >= BLADE_FEED_MIN_DEG && angDeg <= BLADE_FEED_MAX_DEG)) continue;
            if (!allowCrossBay && countCrossBayTipCrossings(rx, ry, anc.x, anc.y, bladeBayId) > 0) continue;

            const newTrunkD = trunkDForHeight(Math.max(0.1, zTop - rootZ0));
            const newTrunkR = newTrunkD * 0.5;
            const newTrunkCheckR = autoGrade
              ? computePillarDiameterMm(Math.max(0.1, zTop - rootZ0), opts, { loadCount: MAX_BRANCH_FANOUT, hasHeavy: true }) * 0.5
              : newTrunkR;
            const brChk = segmentClearanceCheck(grid, rx, ry, zTop, anc.x, anc.y, anc.z, minClear, noTouchClear, branchR, 0, 1.0);
            if (!brChk.ok) continue;
            const trunkChk = segmentClearanceCheck(grid, rx, ry, rootZ0, rx, ry, zTop, minClear, noTouchClear, newTrunkCheckR, 0, 0);
            if (!trunkChk.ok) continue;

            const newRootId = roots.length;
            const newTrunkId = trunks.length;
            roots.push({
              id: newRootId,
              x: rx,
              y: ry,
              z: 0,
              clusterId: clusterIdBase + bi,
              bayId: bladeBayId,
              isHalfPitch: node.isHalfPitch,
              gx: node.gx,
              gy: node.gy,
            });
            trunks.push({
              id: newTrunkId,
              rootId: newRootId,
              clusterId: clusterIdBase + bi,
              bayId: bladeBayId,
              isVertical: true,
              isHalfPitch: node.isHalfPitch,
              gx: node.gx,
              gy: node.gy,
              rootX: rx, rootY: ry,
              hubX: rx, hubY: ry, hubZ: zTop,
              diameterMm: newTrunkD,
              pillarRow: node.gy,
              pillarCol: node.gx,
              segments: [{ x0: rx, y0: ry, z0: rootZ0, x1: rx, y1: ry, z1: zTop, lengthMm: Math.max(0.05, zTop - rootZ0), r0: newTrunkR, r1: newTrunkR * 0.9 }],
              tipIds: [],
              bladeId: bl.id,
              removability: 0.75,
            });
            branches.push({
              id: branches.length,
              trunkId: newTrunkId,
              tipId: refId,
              bladeId: bl.id,
              bayId: bladeBayId,
              kind: "blade_feed",
              reusedBackbonePillar: false,
              x0: rx, y0: ry, z0: zTop,
              x1: anc.x, y1: anc.y, z1: anc.z,
              r0: Math.min(Math.max(0.32, branchR * 0.98), newTrunkD * 0.45),
              r1: Math.max(0.30, Math.min(branchR * 0.82, 0.40)),
              diameterMm: branchR * 2,
              angleDeg: Number(angDeg.toFixed(1)),
            });
            connected.add(newTrunkId);
            bladeTrunkSet.add(newTrunkId);
            markFanout(newTrunkId, refId);
            dedicatedFeedBranches++;
            spawnedTrunks++;
          }
        }
      };

      // Tier 1: reuse planned backbone pillars with zero cross-bay XY crossings
      tryReusePass(false);
      // Tier 2: spawn/reuse organized local blade-bay pillar with zero cross-bay XY crossings
      if (connected.size < wantPerAnchor) tryDedicatedPass(false);
      // Tier 2.5: before accepting any cross-bay XY crossing, rebalance a full zero-crossing
      // backbone pillar by releasing one redundant non-island tip leg (tip keeps >= 1 other trunk).
      const tryRebalanceFullZeroCrossTrunk = () => {
        if (!Array.isArray(tips) || !tips.length) return;
        const tipById = new Map();
        for (let i = 0; i < tips.length; i++) if (tips[i]) tipById.set(tips[i].id, tips[i]);
        const cands = [];
        for (let ti = 0; ti < trunks.length; ti++) {
          const tr = trunks[ti];
          if (!isPlannedBackbone(tr) || connected.has(tr.id)) continue;
          if (getFanout(tr.id) < MAX_BRANCH_FANOUT) continue;
          const pick = tryCommitBackboneOrExisting(tr, bl, anc, refId, false);
          if (!pick) continue;
          const tipIdsOnTr = trunkTipSet.get(tr.id);
          if (!tipIdsOnTr) continue;
          let bestTip = null;
          let bestLen = -1;
          for (const tId of tipIdsOnTr) {
            const tp = tipById.get(tId);
            if (!tp || tp.isIsland || tp.source === "mesh_minima" || tp.source === "slice_island") continue;
            const hasOtherBranch = branches.some((eb) => eb.tipId === tId && eb.trunkId !== tr.id && eb.kind !== "blade_feed" && eb.bladeId === undefined);
            if (!hasOtherBranch || !Array.isArray(tp.trunkIds) || tp.trunkIds.length < 2) continue;
            let legLen = 0;
            for (let bi2 = 0; bi2 < branches.length; bi2++) {
              const eb = branches[bi2];
              if (eb.trunkId === tr.id && eb.tipId === tId && eb.kind !== "blade_feed" && eb.bladeId === undefined) {
                legLen += Math.hypot(eb.x1 - eb.x0, eb.y1 - eb.y0, eb.z1 - eb.z0);
              }
            }
            if (legLen > bestLen) {
              bestLen = legLen;
              bestTip = tp;
            }
          }
          if (!bestTip) continue;
          const sameAncBay = ancBayId >= 0 && tr.bayId === ancBayId;
          cands.push({ pick, bestTip, bestLen, sameAncBay });
        }
        cands.sort((a, b) =>
          (a.sameAncBay === b.sameAncBay ? 0 : (a.sameAncBay ? -1 : 1)) ||
          (b.bestLen - a.bestLen) ||
          (a.pick.dxy - b.pick.dxy)
        );
        for (let ci = 0; ci < cands.length && connected.size < wantPerAnchor; ci++) {
          const { pick, bestTip } = cands[ci];
          const tr = pick.tr;
          const tId = bestTip.id;
          for (let bi2 = branches.length - 1; bi2 >= 0; bi2--) {
            const eb = branches[bi2];
            if (eb.trunkId === tr.id && eb.tipId === tId && eb.kind !== "blade_feed" && eb.bladeId === undefined) {
              branches.splice(bi2, 1);
            }
          }
          for (let bi2 = 0; bi2 < branches.length; bi2++) branches[bi2].id = bi2;
          bestTip.trunkIds = bestTip.trunkIds.filter((id) => id !== tr.id);
          if (Array.isArray(tr.tipIds)) tr.tipIds = tr.tipIds.filter((id) => id !== tId);
          const s = trunkTipSet.get(tr.id);
          if (s) s.delete(tId);
          if (pick.extended) {
            const lastSeg = tr.segments[tr.segments.length - 1];
            tr.segments.push({
              x0: lastSeg.x1, y0: lastSeg.y1, z0: lastSeg.z1,
              x1: pick.att.x, y1: pick.att.y, z1: pick.att.z,
              lengthMm: Math.max(0.05, pick.att.z - lastSeg.z1),
              r0: trunkR * 0.9, r1: trunkR * 0.9,
            });
            tr.hubX = pick.att.x;
            tr.hubY = pick.att.y;
            tr.hubZ = pick.att.z;
            extendedPillars++;
          }
          branches.push({
            id: branches.length,
            trunkId: tr.id,
            tipId: refId,
            bladeId: bl.id,
            bayId: pick.feedBayId,
            kind: "blade_feed",
            reusedBackbonePillar: pick.useBackbone,
            x0: pick.att.x, y0: pick.att.y, z0: pick.att.z,
            x1: anc.x, y1: anc.y, z1: anc.z,
            r0: Math.min(Math.max(0.32, branchR * 0.98), Number(tr.diameterMm || 1.2) * 0.45),
            r1: Math.max(0.30, Math.min(branchR * 0.82, 0.40)),
            diameterMm: branchR * 2,
            angleDeg: Number(pick.att.deg.toFixed(1)),
          });
          connected.add(tr.id);
          bladeTrunkSet.add(tr.id);
          markFanout(tr.id, refId);
          ancUsedBackbone = true;
          backboneFeedBranches++;
        }
      };
      if (connected.size < wantPerAnchor) tryRebalanceFullZeroCrossTrunk();
      // Tier 3: fallback allowing cross-bay XY only if zero-crossing options could not link the anchor
      if (connected.size < wantPerAnchor) tryReusePass(true);
      if (connected.size < wantPerAnchor) tryDedicatedPass(true);

      // Last resort for an anchor the normal tiers could not feed (often a low end anchor
      // boxed in by nearby pillars): reuse any nearby under-capacity trunk whose hub gives a
      // 47-80 deg feed (respecting MAX_BRANCH_FANOUT), or plant a short dedicated pillar close
      // to the anchor allowing tighter pillar spacing. Keeps every spine anchor fed.
      if (connected.size === 0) {
        let bestReuse = null;
        for (let ti = 0; ti < trunks.length; ti++) {
          const tr = trunks[ti];
          if (!tr || !Number.isFinite(Number(tr.hubZ))) continue;
          if (getFanout(tr.id) >= MAX_BRANCH_FANOUT) continue;
          const lat = Math.hypot(tr.hubX - anc.x, tr.hubY - anc.y);
          if (lat < 1.0) continue;
          const deg = segmentElevationDeg(tr.hubX, tr.hubY, tr.hubZ, anc.x, anc.y, anc.z, true);
          if (!(deg >= BLADE_FEED_MIN_DEG && deg <= BLADE_FEED_MAX_DEG)) continue;
          const len3 = Math.hypot(anc.x - tr.hubX, anc.y - tr.hubY, anc.z - tr.hubZ);
          if (len3 > maxFeedSpanMm + 2.0) continue;
          const chk = segmentClearanceCheck(grid, tr.hubX, tr.hubY, tr.hubZ, anc.x, anc.y, anc.z, minClear, noTouchClear, branchR, 0, 1.0);
          if (!chk.ok) continue;
          if (!bestReuse || lat < bestReuse.lat) bestReuse = { tr, lat, deg };
        }
        if (bestReuse) {
          const tr = bestReuse.tr;
          branches.push({
            id: branches.length, trunkId: tr.id, tipId: refId, bladeId: bl.id, bayId: bladeBayId,
            kind: "blade_feed", reusedBackbonePillar: isPlannedBackbone(tr),
            x0: tr.hubX, y0: tr.hubY, z0: tr.hubZ, x1: anc.x, y1: anc.y, z1: anc.z,
            r0: Math.min(Math.max(0.32, branchR * 0.98), Number(tr.diameterMm || 1.2) * 0.45),
            r1: Math.max(0.30, Math.min(branchR * 0.82, 0.40)), diameterMm: branchR * 2,
            angleDeg: Number(bestReuse.deg.toFixed(1)),
          });
          connected.add(tr.id);
          bladeTrunkSet.add(tr.id);
          markFanout(tr.id, refId);
          if (isPlannedBackbone(tr)) { ancUsedBackbone = true; backboneFeedBranches++; } else dedicatedFeedBranches++;
        }
      }
      if (connected.size === 0) {
        const cands = [];
        for (let rad = 1.1; rad <= 3.2; rad += 0.3) {
          for (let k = 0; k < 24; k++) {
            const a = (k / 24) * Math.PI * 2;
            cands.push({ rx: anc.x + rad * Math.cos(a), ry: anc.y + rad * Math.sin(a), lat: rad });
          }
        }
        for (const c of cands) {
          if (connected.size > 0) break;
          const rx = c.rx, ry = c.ry, lat = c.lat;
          if (rx < pb.minX + margin || rx > pb.maxX - margin || ry < pb.minY + margin || ry > pb.maxY - margin) continue;
          let tooClose = false;
          for (let ti = 0; ti < trunks.length; ti++) {
            const ex = trunks[ti];
            if (Math.hypot((ex.rootX ?? ex.x) - rx, (ex.rootY ?? ex.y) - ry) < 1.3) { tooClose = true; break; }
          }
          if (tooClose) continue;
          const dzSpanCap = Math.sqrt(Math.max(0.25, (maxFeedSpanMm + 2.0) * (maxFeedSpanMm + 2.0) - lat * lat));
          const dzMinReq = lat * minFeedTan;
          const desiredDz = Math.min(dzSpanCap - 0.12, Math.max(dzMinReq + 0.05, Math.max(0.95, lat * feedTan)));
          let zTop = Math.max(effMinAttachZ, anc.z - desiredDz);
          if (zTop >= anc.z - 0.4) zTop = anc.z - 0.4;
          if (zTop < rootZ0 + 0.35) zTop = Math.min(anc.z - 0.4, rootZ0 + 0.35);
          const angDeg = segmentElevationDeg(rx, ry, zTop, anc.x, anc.y, anc.z, true);
          if (!(angDeg >= BLADE_FEED_MIN_DEG && angDeg <= BLADE_FEED_MAX_DEG)) continue;
          const newTrunkD = trunkDForHeight(Math.max(0.1, zTop - rootZ0));
          const newTrunkR = newTrunkD * 0.5;
          if (!segmentClearanceCheck(grid, rx, ry, rootZ0, rx, ry, zTop, minClear, noTouchClear, newTrunkR, 0, 0).ok) continue;
          if (!segmentClearanceCheck(grid, rx, ry, zTop, anc.x, anc.y, anc.z, minClear, noTouchClear, branchR, 0, 1.0).ok) continue;
          const newRootId = roots.length;
          const newTrunkId = trunks.length;
          roots.push({ id: newRootId, x: rx, y: ry, z: 0, clusterId: clusterIdBase + bi, bayId: bladeBayId });
          trunks.push({
            id: newTrunkId, rootId: newRootId, clusterId: clusterIdBase + bi, bayId: bladeBayId,
            isVertical: true, rootX: rx, rootY: ry, hubX: rx, hubY: ry, hubZ: zTop,
            diameterMm: newTrunkD,
            segments: [{ x0: rx, y0: ry, z0: rootZ0, x1: rx, y1: ry, z1: zTop, lengthMm: Math.max(0.05, zTop - rootZ0), r0: newTrunkR, r1: newTrunkR * 0.9 }],
            tipIds: [], bladeId: bl.id, removability: 0.75,
          });
          branches.push({
            id: branches.length, trunkId: newTrunkId, tipId: refId, bladeId: bl.id, bayId: bladeBayId,
            kind: "blade_feed", reusedBackbonePillar: false,
            x0: rx, y0: ry, z0: zTop, x1: anc.x, y1: anc.y, z1: anc.z,
            r0: Math.min(Math.max(0.32, branchR * 0.98), newTrunkD * 0.45),
            r1: Math.max(0.30, Math.min(branchR * 0.82, 0.40)), diameterMm: branchR * 2,
            angleDeg: Number(angDeg.toFixed(1)),
          });
          connected.add(newTrunkId);
          bladeTrunkSet.add(newTrunkId);
          markFanout(newTrunkId, refId);
          dedicatedFeedBranches++;
          spawnedTrunks++;
        }
      }
      anc.trunkIds = Array.from(connected);
      anc.backboneReused = ancUsedBackbone;
      anc.feedTrunkKind = connected.size === 0 ? "unlinked" : (ancUsedBackbone ? "backbone" : "blade_bay");
      if (connected.size > 0) {
        linkedAnchors++;
        if (ancUsedBackbone) backboneLinkedAnchors++;
        else dedicatedLinkedAnchors++;
      }
    }

    bl.trunkIds = Array.from(bladeTrunkSet);
    const feedBranches = branches.filter((br) => br.bladeId === bl.id && (br.kind === "blade_feed" || br.bladeId !== undefined));
    const feedAngles = feedBranches.map((br) => segmentElevationDeg(br.x0, br.y0, br.z0, br.x1, br.y1, br.z1, true));
    let vertCols = 0;
    for (let fi = 0; fi < feedBranches.length; fi++) {
      const br = feedBranches[fi];
      const lat = Math.hypot(br.x1 - br.x0, br.y1 - br.y0);
      if (feedAngles[fi] >= BLADE_FEED_VERTICAL_DEG || lat < 0.6) vertCols++;
    }
    for (let ti = 0; ti < trunks.length; ti++) {
      const tr = trunks[ti];
      if (!tr || tr.bladeId !== bl.id) continue;
      const landsOnAnchor = bl.feedAnchors.some((an) => Math.hypot(an.x - tr.hubX, an.y - tr.hubY) < 0.6 && Math.abs(an.z - tr.hubZ) < 0.8);
      const hasFeed = feedBranches.some((br) => br.trunkId === tr.id);
      if (landsOnAnchor && !hasFeed) vertCols++;
    }
    bl.feedBranchCount = feedBranches.length;
    bl.backboneFeedCount = feedBranches.filter((br) => br.reusedBackbonePillar).length;
    bl.dedicatedFeedCount = feedBranches.length - bl.backboneFeedCount;
    bl.feedAnglesDeg = feedAngles.map((x) => Number(x.toFixed(1)));
    bl.minFeedAngleDeg = feedAngles.length ? Number(Math.min(...feedAngles).toFixed(1)) : null;
    bl.maxFeedAngleDeg = feedAngles.length ? Number(Math.max(...feedAngles).toFixed(1)) : null;
    bl.verticalFeedCount = feedAngles.filter((x) => x >= BLADE_FEED_VERTICAL_DEG).length;
    bl.shallowFeedCount = feedAngles.filter((x) => x < BLADE_FEED_MIN_DEG).length;
    bl.steepFeedCount = feedAngles.filter((x) => x > BLADE_FEED_MAX_DEG && x < BLADE_FEED_VERTICAL_DEG).length;
    bl.unlinkedAnchorCount = bl.feedAnchors.filter((an) => !an.trunkIds || an.trunkIds.length === 0).length;
    bl.verticalColumnCount = vertCols;
  }

  return {
    linkedAnchors,
    spawnedTrunks,
    backboneLinkedAnchors,
    dedicatedLinkedAnchors,
    backboneFeedBranches,
    dedicatedFeedBranches,
    extendedPillars,
  };
}


// Drop added geometric-edge blades whose spine could not be fully linked to angled tree feeds,
// together with any feed branches / blade trunks / roots that only served them.
export function dropUnlinkedGeometricBlades({ blades, trunks, roots, branches }) {
  if (!Array.isArray(blades) || !blades.length) return 0;
  const bad = blades.filter((bl) => bl.geometricEdge && bl.feedMode === "tree" && !bl.undersideButtress &&
    ((Number(bl.unlinkedAnchorCount) || 0) > 0 || !bl.trunkIds || bl.trunkIds.length === 0));
  if (!bad.length) return 0;
  const badIds = new Set(bad.map((bl) => bl.id));
  const badTrunkIds = new Set();
  const affectedTrunkIds = new Set();
  for (const bl of bad) for (const t of bl.trunkIds || []) badTrunkIds.add(t);
  for (let i = branches.length - 1; i >= 0; i--) {
    const br = branches[i];
    if (br.bladeId !== undefined && badIds.has(br.bladeId)) { badTrunkIds.add(br.trunkId); affectedTrunkIds.add(br.trunkId); branches.splice(i, 1); }
  }
  // Keep trunks still used by other blades or tips
  for (const bl of blades) {
    if (badIds.has(bl.id)) continue;
    for (const t of bl.trunkIds || []) badTrunkIds.delete(t);
  }
  for (const br of branches) badTrunkIds.delete(br.trunkId);
  for (const tr of trunks) if (tr && tr.tipIds && tr.tipIds.length) badTrunkIds.delete(tr.id);
  const removedRoots = new Set();
  for (let i = trunks.length - 1; i >= 0; i--) {
    const tr = trunks[i];
    if (tr && badTrunkIds.has(tr.id) && tr.bladeId !== undefined) { removedRoots.add(tr.rootId); trunks.splice(i, 1); }
  }
  for (let i = roots.length - 1; i >= 0; i--) {
    if (removedRoots.has(roots[i].id) && !trunks.some((tr) => tr.rootId === roots[i].id)) roots.splice(i, 1);
  }
  for (let i = blades.length - 1; i >= 0; i--) if (badIds.has(blades[i].id)) blades.splice(i, 1);
  // Re-trim shared trunks that lost their highest blade feed so no dangling stub remains
  for (const tr of trunks) {
    if (!tr || !affectedTrunkIds.has(tr.id)) continue;
    let maxAtt;
    for (const br of branches) {
      if (br.trunkId !== tr.id) continue;
      const z = Math.min(Number(br.z0), Number(br.z1 ?? br.z0));
      if (maxAtt === undefined || z > maxAtt) maxAtt = z;
    }
    if (maxAtt !== undefined && tr.hubZ !== undefined && maxAtt < tr.hubZ - 0.1) __trimTrunkToZ(tr, maxAtt);
    // Reassign bayId/bladeId if this trunk's original blade was dropped so it stays in an active bracing bay.
    if (tr.bladeId !== undefined && badIds.has(tr.bladeId)) {
      const activeBr = branches.find((br) => br.trunkId === tr.id && br.bayId !== undefined);
      if (activeBr) {
        tr.bayId = activeBr.bayId;
        if (activeBr.bladeId !== undefined) tr.bladeId = activeBr.bladeId;
      }
    }
  }
  return bad.length;
}

// Convert planned notched blades into accurate peelContacts reflecting true fracture-neck area.
function bladePeelContactSingle(blades, opts = {}) {
  const out = [];
  const braceSpacing = Number(opts.braceSpacingZMm ?? 11.0);
  for (let i = 0; i < (blades || []).length; i++) {
    const bl = blades[i];
    const isGrounded = bl.feedMode === "raft" || Boolean(bl.undersideButtress);
    const trunkCount = isGrounded ? Math.max(2, bl.undersideButtress?.piers?.length || 2) : Math.max(1, (bl.trunkIds || []).length);
    let midX = 0.5 * (bl.x0 + bl.x1);
    let midY = 0.5 * (bl.y0 + bl.y1);
    let midZ = 0.5 * (bl.z0 + bl.z1);
    if (bl.cornerWrapped && bl.spineSamples && bl.spineSamples.length >= 2) {
      let sx = 0, sy = 0, sz = 0, minEz = Infinity;
      for (const sp of bl.spineSamples) {
        const ez = sp.zEdge ?? sp.zTop ?? midZ;
        sx += sp.x; sy += sp.y; sz += ez;
        if (ez < minEz) minEz = ez;
      }
      const nSp = bl.spineSamples.length;
      midX = sx / nSp;
      midY = sy / nSp;
      // A corner-wrapped blade engages from its lowest corner vertex upward (not at the two high ends).
      midZ = Math.min(sz / nSp, minEz + 0.5);
    }
    // Continuous-contact blades keep an unbroken fracture neck along the full edge (compliance
    // comes from V-notches in the lower web), so the discrete-tooth duty cycle does not apply.
    const continuous = Boolean(bl.continuousContact);
    const duty = continuous ? 1.0 : (bl.isNotched ? Math.max(0.05, Math.min(1.0, Number(bl.dutyCycle ?? 0.5))) : 1.0);
    out.push({
      longMm: midX,
      shortMm: midY,
      zMm: midZ,
      kind: "blade",
      isNotched: Boolean(bl.isNotched),
      tipDiameterMm: Number(bl.contactWidthMm ?? bl.thicknessMm ?? 0.22),
      neckDiameterMm: Number(bl.neckWidthMm ?? bl.thicknessMm ?? 0.16),
      trunkDiameterMm: Number(bl.thicknessMm ?? 0.55) * 1.4,
      heightMm: midZ,
      lateralOffsetMm: isGrounded ? 0.5 : 1.2,
      trunkCount,
      braceSpacingMm: braceSpacing,
      bladeLengthMm: Number(bl.lengthMm ?? 4.0),
      toothCount: continuous ? 0 : Number(bl.toothCount ?? 0),
      toothWidthMm: Number(bl.toothWidthMm ?? 0),
      toothPitchMm: Number(bl.toothPitchMm ?? 0),
      notchDepthMm: Number(bl.notchDepthMm ?? 0),
      dutyCycle: duty,
      effectiveNeckAreaMm2: Number(bl.effectiveNeckAreaMm2 ?? 0),
      bladeGrounded: isGrounded,
    });
  }
  return out;
}

// Peel / Monte Carlo contact accounting for notched blades.
// A blade touches the part along its whole edge, starting at its bottom (low) end, but a single
// contact at the blade midpoint only becomes active once the layer passes the midpoint, and it
// puts the blade's whole stiffness at one XY point. Represent each blade as several contacts
// distributed along its length from the bottom edge up to the top edge. Load sharing: the
// blade's contact length, tooth count and effective neck area are split evenly across the
// samples and every sample keeps the full blade's height for stiffness, so the summed area and
// stiffness of a blade are unchanged once the whole blade is printed (no artificial weakening
// or strengthening), while the lower samples engage as soon as their part of the edge exists.
const BLADE_CONTACT_SPACING_MM = 4.0;
const BLADE_CONTACT_MAX_SAMPLES = 8;

export function bladePeelContacts(blades, opts = {}) {
  const singles = bladePeelContactSingle(blades, opts);
  if (opts.distributeBladeContacts === false) return singles;
  const out = [];
  for (let i = 0; i < singles.length; i++) {
    const c = singles[i];
    const bl = blades[i];
    const pts = [bl && bl.x0, bl && bl.y0, bl && bl.z0, bl && bl.x1, bl && bl.y1, bl && bl.z1].map(Number);
    if (!bl || !pts.every(Number.isFinite)) { out.push(c); continue; }
    let [x0, y0, z0, x1, y1, z1] = pts;
    if (z1 < z0) { [x0, x1] = [x1, x0]; [y0, y1] = [y1, y0]; [z0, z1] = [z1, z0]; }
    const chordLen = Math.hypot(x1 - x0, y1 - y0, z1 - z0);
    const hasSpine = bl.spineSamples && bl.spineSamples.length >= 2 && bl.lengthMm > 0;
    const len = hasSpine ? Math.max(chordLen, Number(bl.lengthMm)) : chordLen;
    const n = Math.max(1, Math.min(BLADE_CONTACT_MAX_SAMPLES, Math.ceil(len / BLADE_CONTACT_SPACING_MM)));
    if (n <= 1) { out.push(c); continue; }
    // Strength contact: the original single blade contact (full section, active from the midpoint),
    // kept unchanged so splitting never weakens the blade's own capacity check.
    out.push({ ...c, bladeStrengthContact: true, bladeGroup: i, rockingExclude: true });
    const sampleList = [];
    for (let k = 0; k < n; k++) {
      const t = (k + 0.5) / n;
      if (hasSpine) {
        const fr = bladeFrameAt(bl, t * bl.lengthMm);
        sampleList.push({ x: fr.x, y: fr.y, z: fr.zEdge });
      } else {
        sampleList.push({ x: x0 + (x1 - x0) * t, y: y0 + (y1 - y0) * t, z: z0 + (z1 - z0) * t });
      }
    }
    sampleList.sort((a, b) => a.z - b.z);
    for (let k = 0; k < sampleList.length; k++) {
      const sp = sampleList[k];
      out.push({
        ...c,
        longMm: sp.x,
        shortMm: sp.y,
        zMm: sp.z,
        bladeLengthMm: Number(c.bladeLengthMm) / n,
        toothCount: Number(c.toothCount || 0) / n,
        effectiveNeckAreaMm2: Number(c.effectiveNeckAreaMm2 || 0) / n,
        bladeSampleIndex: k,
        bladeGroup: i,
        rockingOnly: true,
        bladeSampleCount: n,
        bladeMidZMm: c.zMm,
      });
    }
  }
  return out;
}

export function auditNotchedBlades(blades = [], opts = {}) {
  const minThickness = Number(opts.minBladeThicknessMm ?? 0.35);
  const minNeck = Number(opts.minBladeNeckWidthMm ?? 0.10);
  const minNotchDepth = Number(opts.minBladeNotchDepthMm ?? 0.40);
  const maxVertPer10mm = Number(opts.maxVerticalColsPer10mm ?? 4);
  const requireNotched = opts.requireNotched !== false;

  let totalTeeth = 0;
  let totalCrackStopHoles = 0;
  let totalCurveCrackStopHoles = 0;
  let totalCrackStarters = 0;
  let missingFractureFeatureCount = 0;
  let minBladeThicknessMm = blades.length ? Infinity : 0;
  let minNeckWidthMm = blades.length ? Infinity : 0;
  let minNotchDepthMm = blades.length ? Infinity : 0;
  let invalidBladeCount = 0;
  let unbracedVerticalFenceCount = 0;
  const reasons = [];

  for (let i = 0; i < blades.length; i++) {
    const bl = blades[i];
    const thk = Number(bl.thicknessMm ?? 0);
    const neck = Number(bl.neckWidthMm ?? bl.thicknessMm ?? 0);
    const nd = Number(bl.notchDepthMm ?? 0);
    const teeth = Number(bl.toothCount ?? 0);
    const duty = Number(bl.dutyCycle ?? 1.0);
    const len = Math.max(1.0, Number(bl.lengthMm ?? 1.0));
    totalTeeth += teeth;

    if (thk < minBladeThicknessMm) minBladeThicknessMm = thk;
    if (neck < minNeckWidthMm) minNeckWidthMm = neck;
    if (nd < minNotchDepthMm) minNotchDepthMm = nd;

    let bad = false;
    if (thk < minThickness) {
      bad = true;
      reasons.push("Blade " + i + " web thickness " + thk.toFixed(2) + " mm < " + minThickness.toFixed(2) + " mm");
    }
    if (neck < minNeck || neck > thk + 1e-4) {
      bad = true;
      reasons.push("Blade " + i + " fracture neck " + neck.toFixed(2) + " mm invalid (min " + minNeck.toFixed(2) + " mm, max web " + thk.toFixed(2) + " mm)");
    }
    if (requireNotched && (teeth < 1 || nd < minNotchDepth || duty <= 0 || duty > 0.90)) {
      bad = true;
      reasons.push("Blade " + i + " missing compliant notches (teeth=" + teeth + ", depth=" + nd.toFixed(2) + " mm, duty=" + duty.toFixed(2) + ")");
    }
    if (bl.feedMode === "tree" && Number(bl.unlinkedAnchorCount || 0) > 0 && bl.trunkIds && bl.trunkIds.length > 0) {
      bad = true;
      reasons.push("Blade " + i + " has " + bl.unlinkedAnchorCount + " spine feed anchor(s) without an angled tree feed");
    }
    if (bl.feedMode === "tree" && (Number(bl.shallowFeedCount || 0) > 0 || Number(bl.steepFeedCount || 0) > 0)) {
      bad = true;
      reasons.push("Blade " + i + " has feed branches outside 47-80 deg (shallow " + bl.shallowFeedCount + ", steep " + bl.steepFeedCount + ")");
    }
    if (bl.feedMode === "tree" && !bl.undersideButtress && (!bl.trunkIds || bl.trunkIds.length === 0)) {
      bad = true;
      reasons.push("Blade " + i + " spine is not connected to any support trunk");
    }
    if (requireNotched) {
      const csh = bl.crackStopHole;
      const cst = bl.crackStarterEndCut;
      if (csh && csh.count >= 1 && csh.radiusMm >= 0.10) {
        totalCrackStopHoles += csh.count;
        totalCurveCrackStopHoles += Array.isArray(bl.curveCrackStopHoles) ? bl.curveCrackStopHoles.length : Number(csh.curveCount || 0);
      }
      else {
        bad = true;
        missingFractureFeatureCount++;
        reasons.push("Blade " + i + " missing low-Z crack-stop hole");
      }
      if (cst && cst.count >= 1 && cst.angleDeg >= 10.0) totalCrackStarters += cst.count;
      else {
        bad = true;
        missingFractureFeatureCount++;
        reasons.push("Blade " + i + " missing high-Z crack-starter wedge end cut");
      }
      if (csh && cst && csh.endIndex === cst.endIndex) {
        bad = true;
        missingFractureFeatureCount++;
        reasons.push("Blade " + i + " crack-stop hole and crack-starter must sit on opposite ends");
      }
    }
    if (bl.feedMode === "tree" && (bl.verticalColumnCount > 0 || Number(bl.verticalFeedCount || 0) > 0)) {
      bad = true;
      unbracedVerticalFenceCount++;
      reasons.push("Blade " + i + " has vertical direct feed post(s) under the spine (" + Math.max(bl.verticalColumnCount, Number(bl.verticalFeedCount || 0)) + ")");
    } else if (bl.verticalColumnCount > 4 && (bl.verticalColumnCount / (len / 10.0)) > maxVertPer10mm) {
      unbracedVerticalFenceCount++;
      reasons.push("Blade " + i + " has dense vertical column fence (" + bl.verticalColumnCount + " cols over " + len.toFixed(1) + " mm)");
    }
    if (bad) invalidBladeCount++;
  }

  return {
    bladeCount: blades.length,
    totalTeeth,
    totalCrackStopHoles,
    totalCurveCrackStopHoles,
    totalCrackStarters,
    missingFractureFeatureCount,
    minBladeThicknessMm: Number(minBladeThicknessMm.toFixed(3)),
    minNeckWidthMm: Number(minNeckWidthMm.toFixed(3)),
    minNotchDepthMm: Number(minNotchDepthMm.toFixed(3)),
    invalidBladeCount,
    unbracedVerticalFenceCount,
    reasons,
  };
}
