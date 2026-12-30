// face_angle.js - printer-matched preferred minimum angle between large planar faces and the build plate.
//
// Layer stepping on a flat face: a face tilted theta from the build plate advances sideways by
// h / tan(theta) for every layer of height h. When that run is wider than one pixel, each layer
// step covers several pixels and shows as a band; when the run equals one pixel, consecutive
// layers step by exactly one pixel and the steps are even and about one pixel wide. So the
// preferred minimum is theta = atan(h / pixel pitch), the published "optimal angle" for flat
// surfaces (arctan(layer height / pixel width)). For rectangular pixels the smaller pitch is
// used, so the run is at most one pixel along either screen axis.
//
// Faces within FLAT_TOLERANCE_DEG of parallel to the plate are left alone: a face parallel to the
// plate is printed in one layer (resting on the plate or on supports), so it shows no stepping.

export const DEFAULT_LAYER_HEIGHT_MM = 0.05;
export const FLAT_TOLERANCE_DEG = 1.0;
export const LARGE_FACE_MIN_FRACTION = 0.02;

// Pixel pitch in mm from official spec pages (build area / resolution).
export const PRINTER_PIXEL_PITCH_MM = Object.freeze({
  s4u: { x: 0.019, y: 0.024 },
  s4u16k: { x: 0.014, y: 0.019 },
  m5u: { x: 0.018, y: 0.018 },
  m4: { x: 0.018, y: 0.018 },
  m7: { x: 0.0168, y: 0.0248 },
  pmini8k: { x: 0.022, y: 0.022 },
  pmighty: { x: 0.028, y: 0.028 },
  gk3: { x: 0.014, y: 0.019 },
  mage: { x: 0.0297, y: 0.0297 },
  sl1s: { x: 0.0496, y: 0.0494 },
});

export const DEFAULT_FACE_ANGLE_PRINTER_ID = "s4u";

export function printerPixelPitchMm(printerId) {
  return PRINTER_PIXEL_PITCH_MM[printerId] || PRINTER_PIXEL_PITCH_MM[DEFAULT_FACE_ANGLE_PRINTER_ID];
}

/** Preferred minimum face-to-plate angle in degrees: atan(layer height / smaller pixel pitch). */
export function preferredFaceAngleDeg(printerId, layerHeightMm = DEFAULT_LAYER_HEIGHT_MM) {
  const p = printerPixelPitchMm(printerId);
  const pitch = Math.min(Number(p.x), Number(p.y));
  const h = Number(layerHeightMm) > 0 ? Number(layerHeightMm) : DEFAULT_LAYER_HEIGHT_MM;
  if (!(pitch > 0)) return 45;
  return (Math.atan(h / pitch) * 180) / Math.PI;
}

const DEG = Math.PI / 180;

function rotMatrix(rxDeg, ryDeg, rzDeg) {
  const ax = rxDeg * DEG, ay = ryDeg * DEG, az = rzDeg * DEG;
  const cx = Math.cos(ax), sx = Math.sin(ax);
  const cy = Math.cos(ay), sy = Math.sin(ay);
  const cz = Math.cos(az), sz = Math.sin(az);
  // Same convention as transformPartPositions: R = Rz * Ry * Rx.
  return [
    cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx,
    sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx,
    -sy, cy * sx, cy * cx,
  ];
}

/**
 * Group triangles into planar regions by normal direction (within about 2 deg).
 * Every triangle is used, so large flat faces made of a few big triangles on an otherwise dense
 * mesh are never skipped. Triangles are first gathered into fine normal bins (about 0.5 deg), then
 * the bins are clustered from the largest down, each joining the first cluster whose seed normal
 * is within clusterDeg. Opposite sides of a face share one region. Returns regions sorted by
 * area, largest first.
 */
export function planarRegions(positions, { clusterDeg = 2.0 } = {}) {
  const src = positions instanceof Float32Array ? positions : Float32Array.from(positions || []);
  const n = Math.floor(src.length / 9);
  const binDeg = 0.5;
  const nTheta = Math.ceil(90 / binDeg) + 1;
  const nPhi = Math.ceil(360 / binDeg);
  const bins = new Map();
  let total = 0;
  for (let t = 0; t < n; t++) {
    const b = t * 9;
    const ux = src[b + 3] - src[b], uy = src[b + 4] - src[b + 1], uz = src[b + 5] - src[b + 2];
    const vx = src[b + 6] - src[b], vy = src[b + 7] - src[b + 1], vz = src[b + 8] - src[b + 2];
    let cx = uy * vz - uz * vy, cy = uz * vx - ux * vz, cz = ux * vy - uy * vx;
    const l = Math.hypot(cx, cy, cz);
    if (!(l > 1e-12)) continue;
    const area = l / 2;
    total += area;
    cx /= l; cy /= l; cz /= l;
    // Fold opposite normals together: face angle uses |n.z|.
    if (cz < 0 || (cz === 0 && (cx < 0 || (cx === 0 && cy < 0)))) { cx = -cx; cy = -cy; cz = -cz; }
    const theta = Math.acos(Math.min(1, cz)) / DEG;
    let phi = Math.atan2(cy, cx) / DEG;
    if (phi < 0) phi += 360;
    const it = Math.min(nTheta - 1, Math.round(theta / binDeg));
    const ip = theta < binDeg / 2 ? 0 : Math.round(phi / binDeg) % nPhi;
    const key = it * nPhi + ip;
    let bin = bins.get(key);
    if (!bin) { bin = { area: 0, s: [0, 0, 0] }; bins.set(key, bin); }
    bin.area += area;
    bin.s[0] += cx * area; bin.s[1] += cy * area; bin.s[2] += cz * area;
  }
  const list = Array.from(bins.values()).map((b) => {
    const l = Math.hypot(b.s[0], b.s[1], b.s[2]) || 1;
    return { n: [b.s[0] / l, b.s[1] / l, b.s[2] / l], s: b.s, area: b.area };
  }).sort((a, b) => b.area - a.area);
  const ct = Math.cos(clusterDeg * DEG);
  const regs = [];
  for (const b of list) {
    let hit = null;
    for (let k = 0; k < regs.length; k++) {
      const r = regs[k];
      if (r.n[0] * b.n[0] + r.n[1] * b.n[1] + r.n[2] * b.n[2] > ct) { hit = r; break; }
    }
    if (hit) {
      hit.area += b.area;
      hit.sum[0] += b.s[0]; hit.sum[1] += b.s[1]; hit.sum[2] += b.s[2];
    } else {
      regs.push({ n: b.n, sum: [b.s[0], b.s[1], b.s[2]], area: b.area });
    }
  }
  const out = regs.map((r) => {
    const l = Math.hypot(r.sum[0], r.sum[1], r.sum[2]) || 1;
    return { normal: [r.sum[0] / l, r.sum[1] / l, r.sum[2] / l], area: r.area };
  }).sort((a, b) => b.area - a.area);
  return { regions: out, totalArea: total, triangleCount: n };
}

/**
 * Face-angle report for one orientation.
 * cost: area-weighted squared shortfall of large faces that sit in the shallow band (flat
 * tolerance, preferred), as a fraction of total surface area. Squaring makes very shallow faces
 * (like 8 deg) count much more than faces just under the preferred angle. 0 means no large face
 * is shallow. minLargeFaceAngleDeg is the lowest angle of a large face that is not flat.
 */
export function faceAngleReport(model, rotationDeg, preferredDeg, opts = {}) {
  const flatTol = Number(opts.flatToleranceDeg ?? FLAT_TOLERANCE_DEG);
  const minFrac = Number(opts.largeFaceMinFraction ?? LARGE_FACE_MIN_FRACTION);
  const r = rotationDeg || { rx: 0, ry: 0, rz: 0 };
  const M = rotMatrix(Number(r.rx) || 0, Number(r.ry) || 0, Number(r.rz) || 0);
  let cost = 0, shallowArea = 0, minAngle = 90;
  const shallow = [];
  for (const reg of model.regions) {
    if (reg.area < minFrac * model.totalArea) break;
    const nz = M[6] * reg.normal[0] + M[7] * reg.normal[1] + M[8] * reg.normal[2];
    const ang = Math.acos(Math.min(1, Math.abs(nz))) / DEG;
    if (ang > flatTol && ang < minAngle) minAngle = ang;
    if (ang > flatTol && ang < preferredDeg) {
      shallowArea += reg.area;
      const short = Math.min(1, (preferredDeg - ang) / Math.max(1e-6, preferredDeg - flatTol));
      cost += reg.area * short * short;
      shallow.push({ angleDeg: Number(ang.toFixed(1)), areaMm2: Number(reg.area.toFixed(1)) });
    }
  }
  const tot = model.totalArea || 1;
  return {
    preferredDeg,
    cost: cost / tot,
    shallowFraction: shallowArea / tot,
    minLargeFaceAngleDeg: minAngle,
    shallowFaces: shallow,
    ok: shallow.length === 0,
  };
}

/** Build a reusable evaluator for a part mesh. */
export function createFaceAngleEvaluator(positions, preferredDeg, opts = {}) {
  const model = planarRegions(positions, opts);
  const cache = new Map();
  const pref = Number(preferredDeg);
  return {
    model,
    preferredDeg: pref,
    evaluate(rotationDeg) {
      const r = rotationDeg || { rx: 0, ry: 0, rz: 0 };
      const key = [r.rx, r.ry, r.rz].map((v) => Number(v || 0).toFixed(2)).join(",");
      let v = cache.get(key);
      if (!v) { v = faceAngleReport(model, r, pref, opts); cache.set(key, v); }
      return v;
    },
  };
}

/** Preferred angle from optimizer / Auto-Pose options. */
export function resolvePreferredFaceAngle(options = {}) {
  if (options.faceAngleRule === false) return null;
  const explicit = Number(options.preferredFaceAngleDeg);
  if (Number.isFinite(explicit) && explicit > 0) return Math.min(89, explicit);
  const printerId = options.printerId || DEFAULT_FACE_ANGLE_PRINTER_ID;
  const h = Number(options.layerHeightMm ?? options.layerHeight ?? DEFAULT_LAYER_HEIGHT_MM);
  return preferredFaceAngleDeg(printerId, h);
}
