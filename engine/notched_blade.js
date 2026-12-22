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

import {
  TARGET_GEN_TAN,
  MAX_BRANCH_FANOUT,
  segmentElevationDeg,
  findSteepAttachmentOnTrunk,
} from "./support_printability.js";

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
  bladeCrackStarterLenMm: 0.90,  // 0.90 mm high-Z crack-starter wedge cut (blades_v10.py)
  bladeCrackStarterDeg: 18.0,    // 18 deg downward free-lip taper (blades_b5/v10.py)
  bladeFeedSpacingMm: 9.0,    // sparse tree-feed spacing along spine (no picket fence)
  bladeMinTreeHeightMm: 2.4,  // min spineBottomZ - raftZTop to feed via >= 45 deg branches
  bladeMaxLineForceNPerMm: 1.0,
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

    if (chain.length >= 2 && arcLen >= opts.bladeMinRunLengthMm) {
      runs.push(simplifyRunPoints(chain, 0.20));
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

  return runs;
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
    const feedStep = Math.max(6.0, Number(opts.bladeFeedSpacingMm));
    const nFeeds = Math.max(2, Math.min(12, Math.ceil(lengthMm / feedStep) + 1));
    for (let f = 0; f < nFeeds; f++) {
      const frac = nFeeds === 1 ? 0.5 : (0.04 + 0.92 * (f / (nFeeds - 1)));
      const fs = lengthMm * frac;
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
    const hasLowAnc = feedAnchors.some((a) => Math.abs(a.s - lowSp.s) < 0.8 && a.z <= lowSp.zBot + 0.06);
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

  // High-side crack starter: 18 deg downward wedge end cut over the last crackStarterLenMm
  const wedgeLen = Math.max(0.45, Math.min(lengthMm * 0.28, Number(opts.bladeCrackStarterLenMm ?? 0.90)));
  const wedgeDeg = Math.max(10.0, Math.min(35.0, Number(opts.bladeCrackStarterDeg ?? 18.0)));
  const wedgeDropMm = wedgeLen * Math.tan(wedgeDeg * DEG);
  const highEndPt = highEndIndex === 0 ? pStart : pEnd;
  const lowEndPt = lowEndIndex === 0 ? pStart : pEnd;
  const crackStarterEndCut = {
    count: 1,
    endIndex: highEndIndex,
    endRole: "high_z_free_lip",
    sStart: Number((highEndIndex === 0 ? 0 : lengthMm - wedgeLen).toFixed(3)),
    sEnd: Number((highEndIndex === 0 ? wedgeLen : lengthMm).toFixed(3)),
    angleDeg: Number(wedgeDeg.toFixed(1)),
    lengthMm: Number(wedgeLen.toFixed(3)),
    dropMm: Number(wedgeDropMm.toFixed(3)),
    position: [Number(highEndPt.x.toFixed(3)), Number(highEndPt.y.toFixed(3)), Number(highEndPt.z.toFixed(3))],
  };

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
    feedMode,
    lowEndIndex,
    highEndIndex,
    lowEndPos: [Number(lowEndPt.x.toFixed(3)), Number(lowEndPt.y.toFixed(3)), Number(lowEndPt.z.toFixed(3))],
    highEndPos: [Number(highEndPt.x.toFixed(3)), Number(highEndPt.y.toFixed(3)), Number(highEndPt.z.toFixed(3))],
    crackStopHole,
    curveCrackStopHoles,
    crackStarterEndCut,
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

// Emit watertight outward-oriented mesh geometry for a planned notched blade.
export function emitNotchedBladeMesh(mb, blade) {
  if (!blade || !blade.spineSamples || blade.spineSamples.length < 2) return;
  const twHalf = blade.thicknessMm * 0.5;
  const cwHalf = blade.contactWidthMm * 0.5;
  const nwHalf = blade.neckWidthMm * 0.5;
  const swHalf = blade.spineWidthMm * 0.5;

  // 1. Continuous lower spine / rail (crack-stop holes sit directly below the fracture neck inside teeth;
  // fallback to spine panel only if a blade has zero teeth).
  const cs = blade.crackStopHole;
  const hasToothHole = blade.teeth && blade.teeth.some((t) => t.hasCrackStopHole);
  if (!hasToothHole && cs && cs.radiusMm > 0.05 && cs.spanEndS - cs.spanStartS > cs.radiusMm * 2.4) {
    // Build a clean hole-punched panel around the low-Z crack-stop hole (0 open edges!),
    // plus watertight lofted spine section(s) covering the rest of the run cleanly.
    const holeHalfSpan = 0.5 * (cs.spanEndS - cs.spanStartS);
    const holeMidS = 0.5 * (cs.spanStartS + cs.spanEndS);
    const sArrSp = blade.spineSamples.map((sp) => sp.s);
    const spStartS = sArrSp[0];
    const spEndS = sArrSp[sArrSp.length - 1];
    // Helper to linearly interpolate spine sample at any arc-length s
    const spAt = (sVal) => {
      const clamped = Math.max(spStartS, Math.min(spEndS, sVal));
      let idx = 0;
      while (idx < sArrSp.length - 2 && sArrSp[idx + 1] < clamped) idx++;
      const a = blade.spineSamples[idx], b = blade.spineSamples[idx + 1];
      const f = Math.max(0, Math.min(1, (clamped - a.s) / Math.max(1e-6, b.s - a.s)));
      return {
        s: clamped,
        x: a.x + (b.x - a.x) * f,
        y: a.y + (b.y - a.y) * f,
        zTop: a.zTop + (b.zTop - a.zTop) * f,
        zBot: a.zBot + (b.zBot - a.zBot) * f,
        nx: a.nx + (b.nx - a.nx) * f,
        ny: a.ny + (b.ny - a.ny) * f,
      };
    };
    const panelStart = spAt(cs.spanStartS);
    const panelEnd = spAt(cs.spanEndS);
    const originX = cs.position[0] - cs.tx * cs.s;
    const originY = cs.position[1] - cs.ty * cs.s;
    const makeRing = (sp) => [
      [sp.x - sp.nx * swHalf, sp.y - sp.ny * swHalf, sp.zBot],
      [sp.x + sp.nx * swHalf, sp.y + sp.ny * swHalf, sp.zBot],
      [sp.x + sp.nx * twHalf, sp.y + sp.ny * twHalf, sp.zTop],
      [sp.x - sp.nx * twHalf, sp.y - sp.ny * twHalf, sp.zTop],
    ];
    // Left solid spine span [spStartS .. cs.spanStartS]
    if (cs.spanStartS > spStartS + 0.08) {
      const leftSecs = [makeRing(blade.spineSamples[0])];
      for (let i = 1; i < blade.spineSamples.length; i++) {
        if (blade.spineSamples[i].s < cs.spanStartS - 0.05) leftSecs.push(makeRing(blade.spineSamples[i]));
      }
      leftSecs.push(makeRing(panelStart));
      pushWatertightLoft4(mb, leftSecs);
    }
    // Hole-punched low-Z crack-stop panel [cs.spanStartS .. cs.spanEndS]
    // Slightly overlap solid spans into the hole panel margins only away from the hole (exact end face match: no z-fighting)
    emitSpinePanelWithHole(
      mb,
      cs.spanStartS, cs.spanEndS,
      panelStart.zBot, panelEnd.zBot,
      panelStart.zTop, panelEnd.zTop,
      cs.position[0] - cs.tx * cs.s, cs.position[1] - cs.ty * cs.s,
      cs.tx, cs.ty, cs.nx, cs.ny,
      swHalf, twHalf,
      cs.s, cs.position[2], cs.radiusMm, cs.sides || 12
    );
    // Right solid spine span [cs.spanEndS .. spEndS]
    if (spEndS > cs.spanEndS + 0.08) {
      const rightSecs = [makeRing(panelEnd)];
      for (let i = 0; i < blade.spineSamples.length; i++) {
        if (blade.spineSamples[i].s > cs.spanEndS + 0.05 && blade.spineSamples[i].s < spEndS - 0.05) {
          rightSecs.push(makeRing(blade.spineSamples[i]));
        }
      }
      rightSecs.push(makeRing(blade.spineSamples[blade.spineSamples.length - 1]));
      pushWatertightLoft4(mb, rightSecs);
    }
    void holeHalfSpan; void holeMidS; void originX; void originY;
  } else {
    const sections = [];
    for (let i = 0; i < blade.spineSamples.length; i++) {
      const sp = blade.spineSamples[i];
      const nx = sp.nx, ny = sp.ny;
      sections.push([
        [sp.x - nx * swHalf, sp.y - ny * swHalf, sp.zBot],
        [sp.x + nx * swHalf, sp.y + ny * swHalf, sp.zBot],
        [sp.x + nx * twHalf, sp.y + ny * twHalf, sp.zTop],
        [sp.x - nx * twHalf, sp.y - ny * twHalf, sp.zTop],
      ]);
    }
    pushWatertightLoft4(mb, sections);
  }

  // 2. Individual notched trapezoidal teeth above the spine (each tooth is a closed outward solid)
  for (let i = 0; i < blade.teeth.length; i++) {
    const t = blade.teeth[i];
    const tx = t.tx, ty = t.ty;
    const nx = t.nx, ny = t.ny;
    const halfCrest = (t.s1 - t.s0) * 0.5;
    const halfBase = (t.baseS1 - t.baseS0) * 0.5;
    const cX = t.x, cY = t.y;
    const bCenterS = 0.5 * (t.baseS0 + t.baseS1) - t.sc;

    // 2a. Contact crest -> fracture neck (high-Z end tooth gets the 18 deg crack-starter wedge taper!)
    let zCrestNeg = t.zCrest, zCrestPos = t.zCrest;
    let zNeckNeg = t.zNeck, zNeckPos = t.zNeck;
    let zFlareNeg = t.zFlare, zFlarePos = t.zFlare;
    if (t.hasCrackStarterWedge && !t.hasCrackStopHole) {
      const drop = Number(t.wedgeDropMm) || 0;
      const neckGap = Math.max(0.06, t.zCrest - t.zNeck);
      if (t.wedgeEndIndex === 1) {
        zCrestPos = t.zCrest - drop;
        zNeckPos = Math.min(t.zNeck, zCrestPos - neckGap);
      } else {
        zCrestNeg = t.zCrest - drop;
        zNeckNeg = Math.min(t.zNeck, zCrestNeg - neckGap);
      }
      // Keep the flare strictly below the neck on both ends.
      zFlareNeg = Math.min(t.zFlare, zNeckNeg - 0.05);
      zFlarePos = Math.min(t.zFlare, zNeckPos - 0.05);
      zFlareNeg = Math.max(zFlareNeg, t.zBase + 0.05);
      zFlarePos = Math.max(zFlarePos, t.zBase + 0.05);
    }
    const crest = [
      [cX - tx * halfCrest - nx * cwHalf, cY - ty * halfCrest - ny * cwHalf, zCrestNeg],
      [cX + tx * halfCrest - nx * cwHalf, cY + ty * halfCrest - ny * cwHalf, zCrestPos],
      [cX + tx * halfCrest + nx * cwHalf, cY + ty * halfCrest + ny * cwHalf, zCrestPos],
      [cX - tx * halfCrest + nx * cwHalf, cY - ty * halfCrest + ny * cwHalf, zCrestNeg],
    ];
    const neck = [
      [cX - tx * halfCrest - nx * nwHalf, cY - ty * halfCrest - ny * nwHalf, zNeckNeg],
      [cX + tx * halfCrest - nx * nwHalf, cY + ty * halfCrest - ny * nwHalf, zNeckPos],
      [cX + tx * halfCrest + nx * nwHalf, cY + ty * halfCrest + ny * nwHalf, zNeckPos],
      [cX - tx * halfCrest + nx * nwHalf, cY - ty * halfCrest + ny * nwHalf, zNeckNeg],
    ];
    if (t.hasCrackStopHole && t.crackStopRadiusMm > 0.05) {
      // Closed crest -> neck cap sitting flush on top of the hole-punched tooth web panel
      const seamNeck = neck.map((q) => [q[0], q[1], q[2] - BLADE_SEAM_OVERLAP_MM]);
      pushWatertightLoft4(mb, [crest, seamNeck]);
      const hR = t.crackStopRadiusMm;
      const hZ = Number.isFinite(t.crackStopZ) ? t.crackStopZ : Math.max(t.zBase + hR + 0.14, t.zNeck - (t.crackStopNeckClearMm ?? 0.05) - hR);
      emitToothWebWithHole(
        mb,
        cX, cY, tx, ty, nx, ny,
        bCenterS - halfBase, bCenterS + halfBase,
        -halfCrest, halfCrest,
        t.zBase, t.zFlare, t.zNeck,
        twHalf, nwHalf,
        0.0, hZ, hR, t.crackStopSides || 12
      );
    } else {
      // 2b. 43 deg lateral flare + 45 deg V-notch flank widening down to web thickness
      const flare = [
        [cX + tx * (bCenterS - halfBase) - nx * twHalf, cY + ty * (bCenterS - halfBase) - ny * twHalf, zFlareNeg],
        [cX + tx * (bCenterS + halfBase) - nx * twHalf, cY + ty * (bCenterS + halfBase) - ny * twHalf, zFlarePos],
        [cX + tx * (bCenterS + halfBase) + nx * twHalf, cY + ty * (bCenterS + halfBase) + ny * twHalf, zFlarePos],
        [cX + tx * (bCenterS - halfBase) + nx * twHalf, cY + ty * (bCenterS - halfBase) + ny * twHalf, zFlareNeg],
      ];
      // 2c. Straight web base overlapping slightly into spine top
      const base = [
        [cX + tx * (bCenterS - halfBase) - nx * twHalf, cY + ty * (bCenterS - halfBase) - ny * twHalf, t.zBase],
        [cX + tx * (bCenterS + halfBase) - nx * twHalf, cY + ty * (bCenterS + halfBase) - ny * twHalf, t.zBase],
        [cX + tx * (bCenterS + halfBase) + nx * twHalf, cY + ty * (bCenterS + halfBase) + ny * twHalf, t.zBase],
        [cX + tx * (bCenterS - halfBase) + nx * twHalf, cY + ty * (bCenterS - halfBase) + ny * twHalf, t.zBase],
      ];
      pushWatertightLoft4(mb, [crest, neck, flare, base]);
    }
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
  grid,
  opts,
  raftZTop,
  rootZ0,
  minAttachZ,
  clampToPlate,
  segmentClearanceCheck,
  clusterIdBase = 1000,
}) {
  if (!blades || !blades.length) return { linkedAnchors: 0, spawnedTrunks: 0 };

  const branchR = Math.max(0.45, Number(opts.branchDiameterMm || 1.30) * 0.5);
  const trunkD = Math.max(1.5, Number(opts.trunkDiameterMm || opts.initTrunkDiameterMm || 2.1));
  const trunkR = trunkD * 0.5;
  const minClear = Number(opts.minClearanceMm ?? 0.65);
  const noTouchClear = Number(opts.noTouchClearanceMm ?? 1.40);
  const pb = opts.plateBounds || { minX: 0, maxX: 233, minY: 0, maxY: 142 };
  const margin = Number(opts.raftMarginMm ?? 3.0) + 1.0;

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

  let linkedAnchors = 0;
  let spawnedTrunks = 0;

  for (let bi = 0; bi < blades.length; bi++) {
    const bl = blades[bi];
    if (bl.feedMode !== "tree" || !bl.feedAnchors || !bl.feedAnchors.length) continue;

    const bladeTrunkSet = new Set();

    for (let ai = 0; ai < bl.feedAnchors.length; ai++) {
      const anc = bl.feedAnchors[ai];
      const refId = 100000 + bi * 100 + ai;
      const wantPerAnchor = bl.feedAnchors.length >= 2 ? 1 : 2;
      const connected = new Set();

      // 1) Try reusing nearby existing trunks with steep >= 47 deg clearance and fan-out < 4
      const nearTrunks = [];
      for (let ti = 0; ti < trunks.length; ti++) {
        const tr = trunks[ti];
        if (getFanout(tr.id) >= MAX_BRANCH_FANOUT) continue;
        const d = Math.hypot((tr.rootX ?? tr.x) - anc.x, (tr.rootY ?? tr.y) - anc.y);
        if (d <= Math.max(10.0, (anc.z - minAttachZ) / TARGET_GEN_TAN)) {
          nearTrunks.push({ tr, d });
        }
      }
      nearTrunks.sort((a, b) => a.d - b.d);

      for (let k = 0; k < nearTrunks.length && connected.size < wantPerAnchor; k++) {
        const tr = nearTrunks[k].tr;
        const att = findSteepAttachmentOnTrunk(tr, anc.x, anc.y, anc.z, minAttachZ, TARGET_GEN_TAN);
        if (!att) continue;
        const reuseDeg = segmentElevationDeg(att.x, att.y, att.z, anc.x, anc.y, anc.z, true);
        if (!(reuseDeg >= BLADE_FEED_MIN_DEG && reuseDeg <= BLADE_FEED_MAX_DEG)) continue;
        if (Math.hypot(att.x - anc.x, att.y - anc.y) < 1.0) continue;
        const chk = segmentClearanceCheck(grid, att.x, att.y, att.z, anc.x, anc.y, anc.z, minClear, noTouchClear, branchR, 0, 1.0);
        if (!chk.ok) continue;
        branches.push({
          id: branches.length,
          trunkId: tr.id,
          tipId: refId,
          bladeId: bl.id,
          kind: "blade_feed",
          x0: att.x, y0: att.y, z0: att.z,
          x1: anc.x, y1: anc.y, z1: anc.z,
          r0: Math.max(0.55, branchR * 1.05),
          r1: Math.max(0.45, branchR * 0.85),
          diameterMm: branchR * 2,
          angleDeg: Number(segmentElevationDeg(att.x, att.y, att.z, anc.x, anc.y, anc.z, true).toFixed(1)),
        });
        connected.add(tr.id);
        bladeTrunkSet.add(tr.id);
        markFanout(tr.id, refId);
      }

      // 2) Spawn separated trunks LATERALLY offset from the blade anchor so the feed branch
      //    climbs to the spine at a genuine 47-80 deg elevation. Never drop a vertical post
      //    straight under the anchor: if no clear angled spot exists, leave the anchor unlinked
      //    (the audit then reports it) rather than falling back to a 90 deg column.
      const feedTan = Math.tan(BLADE_FEED_TARGET_DEG * DEG);
      const availH = Math.max(0.6, anc.z - minAttachZ - 0.3);
      const rMax = Math.max(1.2, Math.min(9.0, availH / Math.tan(BLADE_FEED_MIN_DEG * DEG)));
      const rMin = 1.3;
      const ringList = [];
      for (let rr = rMin; rr <= rMax + 1e-6; rr += 0.7) ringList.push(rr);
      if (!ringList.length || ringList[ringList.length - 1] < rMax - 0.2) ringList.push(rMax);
      // Candidate directions: perpendicular to the blade (outboard / inboard) first, then diagonals, then along the tangent.
      const btx = bl.x1 - bl.x0, bty = bl.y1 - bl.y0;
      const btl = Math.hypot(btx, bty) || 1;
      const baseAng = Math.atan2(bty / btl, btx / btl) + Math.PI / 2 + bi * 0.17;
      const dirOffsets = [0, Math.PI, 0.5 * Math.PI, -0.5 * Math.PI, 0.25 * Math.PI, -0.25 * Math.PI, 0.75 * Math.PI, -0.75 * Math.PI,
        0.125 * Math.PI, -0.125 * Math.PI, 0.375 * Math.PI, -0.375 * Math.PI, 0.625 * Math.PI, -0.625 * Math.PI, 0.875 * Math.PI, -0.875 * Math.PI];
      for (let ri = 0; ri < ringList.length && connected.size < wantPerAnchor; ri++) {
        const r = ringList[ri];
        for (let di = 0; di < dirOffsets.length && connected.size < wantPerAnchor; di++) {
          const ang = baseAng + dirOffsets[di] + ai * 0.35;
          const cx0 = anc.x + r * Math.cos(ang), cy0 = anc.y + r * Math.sin(ang);
          const [rx, ry] = clampToPlate(cx0, cy0, pb, margin);
          const lat = Math.hypot(rx - anc.x, ry - anc.y);
          if (lat < rMin - 0.05) continue;

          // 2a) Reuse an existing (already spawned) blade trunk sitting at this spot via an angled branch
          let reused = false;
          for (let ti = 0; ti < trunks.length; ti++) {
            const ex = trunks[ti];
            if (ex.bladeId === undefined || connected.has(ex.id)) continue;
            if (getFanout(ex.id) >= MAX_BRANCH_FANOUT) continue;
            if (Math.hypot((ex.rootX ?? ex.x) - rx, (ex.rootY ?? ex.y) - ry) > 0.9) continue;
            const hubZ = Number(ex.hubZ);
            const aDeg = segmentElevationDeg(ex.hubX, ex.hubY, hubZ, anc.x, anc.y, anc.z, true);
            if (!(aDeg >= BLADE_FEED_MIN_DEG && aDeg <= BLADE_FEED_MAX_DEG)) continue;
            const brChk0 = segmentClearanceCheck(grid, ex.hubX, ex.hubY, hubZ, anc.x, anc.y, anc.z, minClear, noTouchClear, branchR, 0, 1.0);
            if (!brChk0.ok) continue;
            branches.push({
              id: branches.length, trunkId: ex.id, tipId: refId, bladeId: bl.id, kind: "blade_feed",
              x0: ex.hubX, y0: ex.hubY, z0: hubZ, x1: anc.x, y1: anc.y, z1: anc.z,
              r0: Math.max(0.55, branchR * 1.05), r1: Math.max(0.45, branchR * 0.85), diameterMm: branchR * 2,
              angleDeg: Number(aDeg.toFixed(1)),
            });
            connected.add(ex.id);
            bladeTrunkSet.add(ex.id);
            markFanout(ex.id, refId);
            reused = true;
            break;
          }
          if (reused) continue;

          let tooClose = false;
          for (let ti = 0; ti < trunks.length; ti++) {
            const ex = trunks[ti];
            if (Math.hypot((ex.rootX ?? ex.x) - rx, (ex.rootY ?? ex.y) - ry) < 2.2) { tooClose = true; break; }
          }
          if (tooClose) continue;
          let zTop = Math.max(minAttachZ + 0.3, anc.z - Math.max(1.0, lat * feedTan));
          if (zTop >= anc.z - 0.4) zTop = anc.z - 0.4;
          const angDeg = segmentElevationDeg(rx, ry, zTop, anc.x, anc.y, anc.z, true);
          if (!(angDeg >= BLADE_FEED_MIN_DEG && angDeg <= BLADE_FEED_MAX_DEG)) continue;
          const trunkChk = segmentClearanceCheck(grid, rx, ry, rootZ0, rx, ry, zTop, minClear, noTouchClear, trunkR, 0, 0);
          if (!trunkChk.ok) continue;
          const brChk = segmentClearanceCheck(grid, rx, ry, zTop, anc.x, anc.y, anc.z, minClear, noTouchClear, branchR, 0, 1.0);
          if (!brChk.ok) continue;

          const newRootId = roots.length;
          const newTrunkId = trunks.length;
          roots.push({ id: newRootId, x: rx, y: ry, z: 0, clusterId: clusterIdBase + bi });
          trunks.push({
            id: newTrunkId,
            rootId: newRootId,
            clusterId: clusterIdBase + bi,
            rootX: rx, rootY: ry,
            hubX: rx, hubY: ry, hubZ: zTop,
            diameterMm: trunkD,
            segments: [{ x0: rx, y0: ry, z0: rootZ0, x1: rx, y1: ry, z1: zTop, lengthMm: Math.max(0.05, zTop - rootZ0), r0: trunkR, r1: trunkR * 0.9 }],
            tipIds: [],
            bladeId: bl.id,
            removability: 0.75,
          });
          branches.push({
            id: branches.length,
            trunkId: newTrunkId,
            tipId: refId,
            bladeId: bl.id,
            kind: "blade_feed",
            x0: rx, y0: ry, z0: zTop,
            x1: anc.x, y1: anc.y, z1: anc.z,
            r0: Math.max(0.55, branchR * 1.05),
            r1: Math.max(0.45, branchR * 0.85),
            diameterMm: branchR * 2,
            angleDeg: Number(angDeg.toFixed(1)),
          });
          connected.add(newTrunkId);
          bladeTrunkSet.add(newTrunkId);
          markFanout(newTrunkId, refId);
          spawnedTrunks++;
        }
      }

      anc.trunkIds = Array.from(connected);
      if (connected.size > 0) linkedAnchors++;
    }

    bl.trunkIds = Array.from(bladeTrunkSet);
    // Blade feed audit: every feed branch into this blade's spine, its elevation, and vertical posts.
    const feedBranches = branches.filter((br) => br.bladeId === bl.id && (br.kind === "blade_feed" || br.bladeId !== undefined));
    const feedAngles = feedBranches.map((br) => segmentElevationDeg(br.x0, br.y0, br.z0, br.x1, br.y1, br.z1, true));
    let vertCols = 0;
    for (let fi = 0; fi < feedBranches.length; fi++) {
      const br = feedBranches[fi];
      const lat = Math.hypot(br.x1 - br.x0, br.y1 - br.y0);
      if (feedAngles[fi] >= BLADE_FEED_VERTICAL_DEG || lat < 0.6) vertCols++;
    }
    // Vertical trunk whose top lands directly on a spine anchor (post straight under the blade).
    for (let ti = 0; ti < trunks.length; ti++) {
      const tr = trunks[ti];
      if (!tr || tr.bladeId !== bl.id) continue;
      const landsOnAnchor = bl.feedAnchors.some((an) => Math.hypot(an.x - tr.hubX, an.y - tr.hubY) < 0.6 && Math.abs(an.z - tr.hubZ) < 0.8);
      const hasFeed = feedBranches.some((br) => br.trunkId === tr.id);
      if (landsOnAnchor && !hasFeed) vertCols++;
    }
    bl.feedBranchCount = feedBranches.length;
    bl.feedAnglesDeg = feedAngles.map((x) => Number(x.toFixed(1)));
    bl.minFeedAngleDeg = feedAngles.length ? Number(Math.min(...feedAngles).toFixed(1)) : null;
    bl.maxFeedAngleDeg = feedAngles.length ? Number(Math.max(...feedAngles).toFixed(1)) : null;
    bl.verticalFeedCount = feedAngles.filter((x) => x >= BLADE_FEED_VERTICAL_DEG).length;
    bl.shallowFeedCount = feedAngles.filter((x) => x < BLADE_FEED_MIN_DEG).length;
    bl.steepFeedCount = feedAngles.filter((x) => x > BLADE_FEED_MAX_DEG && x < BLADE_FEED_VERTICAL_DEG).length;
    bl.unlinkedAnchorCount = bl.feedAnchors.filter((an) => !an.trunkIds || an.trunkIds.length === 0).length;
    bl.verticalColumnCount = vertCols;
  }

  return { linkedAnchors, spawnedTrunks };
}

// Convert planned notched blades into accurate peelContacts reflecting true fracture-neck area.
export function bladePeelContacts(blades, opts = {}) {
  const out = [];
  const braceSpacing = Number(opts.braceSpacingZMm ?? 11.0);
  for (let i = 0; i < (blades || []).length; i++) {
    const bl = blades[i];
    const trunkCount = bl.feedMode === "raft" ? 2 : Math.max(1, (bl.trunkIds || []).length);
    const midX = 0.5 * (bl.x0 + bl.x1);
    const midY = 0.5 * (bl.y0 + bl.y1);
    const midZ = 0.5 * (bl.z0 + bl.z1);
    const duty = bl.isNotched ? Math.max(0.05, Math.min(1.0, Number(bl.dutyCycle ?? 0.5))) : 1.0;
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
      lateralOffsetMm: bl.feedMode === "raft" ? 0.5 : 1.2,
      trunkCount,
      braceSpacingMm: braceSpacing,
      bladeLengthMm: Number(bl.lengthMm ?? 4.0),
      toothCount: Number(bl.toothCount ?? 0),
      toothWidthMm: Number(bl.toothWidthMm ?? 0),
      toothPitchMm: Number(bl.toothPitchMm ?? 0),
      notchDepthMm: Number(bl.notchDepthMm ?? 0),
      dutyCycle: duty,
      effectiveNeckAreaMm2: Number(bl.effectiveNeckAreaMm2 ?? 0),
    });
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
    if (bl.feedMode === "tree" && (!bl.trunkIds || bl.trunkIds.length === 0)) {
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
