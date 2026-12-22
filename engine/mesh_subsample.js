// mesh_subsample.js - uniform-stride triangle subsampling for analysis copies of very large meshes.
// The viewport and STL export always keep the full-resolution mesh. Only the copies handed to Auto-Pose,
// plate layout, support generation, topology optimization, peel, Monte Carlo and confidence optimization
// are thinned, and only when a mesh has more than SUBSAMPLE_ABOVE_TRIS triangles.
//
// Uniform stride keeps the overall shape (micro-texture detail is far below the analysis resolution), and the
// six triangles that touch the bounding-box extremes are always kept so the bounds stay exact.

export const SUBSAMPLE_ABOVE_TRIS = 1000000;
export const SUBSAMPLE_TARGET_TRIS = 180000;

export function triangleCount(positions) {
  return positions && positions.length ? Math.floor(positions.length / 9) : 0;
}

/** Triangle indices kept by the subsampler (sorted ascending), or null when no thinning is needed. */
export function subsampleIndices(positions, { above = SUBSAMPLE_ABOVE_TRIS, target = SUBSAMPLE_TARGET_TRIS } = {}) {
  const n = triangleCount(positions);
  if (n <= above) return null;
  const stride = Math.max(1, Math.ceil(n / Math.max(1, target)));
  const keep = new Set();
  for (let t = 0; t < n; t += stride) keep.add(t);
  // Bounding-box extremes: track the triangle holding the min/max of each axis.
  const best = [Infinity, -Infinity, Infinity, -Infinity, Infinity, -Infinity];
  const bestTri = [-1, -1, -1, -1, -1, -1];
  for (let t = 0; t < n; t++) {
    const b = t * 9;
    for (let k = 0; k < 3; k++) {
      const o = b + k * 3;
      for (let a = 0; a < 3; a++) {
        const v = positions[o + a];
        if (v < best[a * 2]) { best[a * 2] = v; bestTri[a * 2] = t; }
        if (v > best[a * 2 + 1]) { best[a * 2 + 1] = v; bestTri[a * 2 + 1] = t; }
      }
    }
  }
  for (const t of bestTri) if (t >= 0) keep.add(t);
  return Uint32Array.from([...keep].sort((a, b) => a - b));
}

export function gatherTriangles(positions, idx) {
  const out = new Float32Array(idx.length * 9);
  for (let i = 0; i < idx.length; i++) {
    const s = idx[i] * 9, d = i * 9;
    for (let k = 0; k < 9; k++) out[d + k] = positions[s + k];
  }
  return out;
}

/**
 * Returns the analysis copy of a mesh.
 * @returns {{ positions, tags, subsampled: boolean, sourceTriCount: number, triCount: number, stride: number }}
 */
export function subsampleForAnalysis(positions, tags = null, opts = {}) {
  const n = triangleCount(positions);
  const idx = subsampleIndices(positions, opts);
  if (!idx) return { positions, tags, subsampled: false, sourceTriCount: n, triCount: n, stride: 1 };
  let outTags = tags;
  if (tags && tags.length === n) {
    outTags = new tags.constructor(idx.length);
    for (let i = 0; i < idx.length; i++) outTags[i] = tags[idx[i]];
  }
  const target = opts.target ?? SUBSAMPLE_TARGET_TRIS;
  return {
    positions: gatherTriangles(positions, idx),
    tags: outTags,
    subsampled: true,
    sourceTriCount: n,
    triCount: idx.length,
    stride: Math.max(1, Math.ceil(n / Math.max(1, target))),
  };
}

/**
 * Same triangle subset applied to two copies of one mesh (for example base-frame and world-frame positions),
 * so per-triangle tags stay aligned with both.
 */
export function subsamplePairForAnalysis(primary, secondary, tags = null, opts = {}) {
  const n = triangleCount(primary);
  const idx = subsampleIndices(primary, opts);
  if (!idx) return { primary, secondary, tags, subsampled: false, sourceTriCount: n, triCount: n };
  let outTags = tags;
  if (tags && tags.length === n) {
    outTags = new tags.constructor(idx.length);
    for (let i = 0; i < idx.length; i++) outTags[i] = tags[idx[i]];
  }
  const sec = secondary && triangleCount(secondary) === n ? gatherTriangles(secondary, idx) : secondary;
  return { primary: gatherTriangles(primary, idx), secondary: sec, tags: outTags, subsampled: true, sourceTriCount: n, triCount: idx.length };
}
