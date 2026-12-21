// selection_engine.js - Phase 1 smart mesh selection and surface tagging.
// Zero-dependency ES module. Input is flat triangle-soup positions (Float32Array, 9 numbers per triangle,
// [x0,y0,z0, x1,y1,z1, x2,y2,z2, ...]), the same layout app.js and slicer.js use. No DOM, no Three.js.
//
// Coordinates: the mesh's own (object) frame, mm. Face tags are per triangle index, so they stay valid under any
// pose. Anything that depends on "down" (mating-face detection) takes the world matrix as an option.
// Printer frame: +X right, +Y back (vat hinge), Z up.

export const SURFACE_CLASSES = Object.freeze([
  Object.freeze({ id: 0, key: 'support_ok', label: 'Support OK' }),
  Object.freeze({ id: 1, key: 'no_touch', label: 'No-Touch' }),
  Object.freeze({ id: 2, key: 'aesthetic', label: 'Aesthetic / Light' }),
  Object.freeze({ id: 3, key: 'dimple_allowed', label: 'Mating / Dimple' }),
  Object.freeze({ id: 4, key: 'critical_edge', label: 'Critical Edge' }),
]);
export const CLASS_SUPPORT_OK = 0;
export const CLASS_NO_TOUCH = 1;
export const CLASS_AESTHETIC = 2;
export const CLASS_DIMPLE_ALLOWED = 3;
export const CLASS_CRITICAL_EDGE = 4;
const N_CLASSES = 5;

const DEG = Math.PI / 180;
const now = () => (typeof performance !== 'undefined' ? performance.now() : Date.now());
const EMPTY = new Uint32Array(0);

function nextPow2(x) { let p = 16; while (p < x) p *= 2; return p; }

function mix32(h) {
  h ^= h >>> 15; h = Math.imul(h, 0x2c1b3c6d); h ^= h >>> 13; h = Math.imul(h, 0x297a2d39); h ^= h >>> 16;
  return h >>> 0;
}

function segPointDist2(ax, ay, az, bx, by, bz, px, py, pz) {
  const dx = bx - ax, dy = by - ay, dz = bz - az;
  const L2 = dx * dx + dy * dy + dz * dz;
  let u = L2 > 0 ? ((px - ax) * dx + (py - ay) * dy + (pz - az) * dz) / L2 : 0;
  u = u < 0 ? 0 : u > 1 ? 1 : u;
  return (ax + u * dx - px) ** 2 + (ay + u * dy - py) ** 2 + (az + u * dz - pz) ** 2;
}

// Point-in-triangle test in 3D with tolerance tol (absolute, mm), using barycentric coordinates.
function pointInTri3(px, py, pz, mp, tol) {
  const ax = mp[0], ay = mp[1], az = mp[2];
  const v0x = mp[6] - ax, v0y = mp[7] - ay, v0z = mp[8] - az;
  const v1x = mp[3] - ax, v1y = mp[4] - ay, v1z = mp[5] - az;
  const v2x = px - ax, v2y = py - ay, v2z = pz - az;
  const d00 = v0x * v0x + v0y * v0y + v0z * v0z, d01 = v0x * v1x + v0y * v1y + v0z * v1z, d11 = v1x * v1x + v1y * v1y + v1z * v1z;
  const d20 = v2x * v0x + v2y * v0y + v2z * v0z, d21 = v2x * v1x + v2y * v1y + v2z * v1z;
  const den = d00 * d11 - d01 * d01;
  if (Math.abs(den) < 1e-20) return false;
  const u = (d11 * d20 - d01 * d21) / den, v = (d00 * d21 - d01 * d20) / den;
  const eps = tol / Math.max(1e-9, Math.sqrt(Math.max(d00, d11)));
  return u >= -eps && v >= -eps && u + v <= 1 + eps;
}

// ---------------------------------------------------------------- mesh topology
export class SelectionMesh {
  // options:
  //   weldToleranceMm: vertices closer than this are welded (default 1e-6). Keep it below the shortest real edge.
  //   sharpEdgeDeg: edges with a larger dihedral angle stop the geodesic brush (default 30).
  constructor(positions, options = {}) {
    this.positions = positions;
    this.nTris = Math.floor(positions.length / 9);
    this.weldToleranceMm = options.weldToleranceMm ?? 1e-6;
    this.sharpEdgeDeg = options.sharpEdgeDeg ?? 30;
    this.tags = new Uint8Array(this.nTris);
    this._stampId = 0;
    this.timing = {};
    const t0 = now();
    this._buildGeometry();
    const t1 = now();
    this.cornerToVert = this._weldExact();
    const t2 = now();
    this._pairEdges();
    const t3 = now();
    // Cracks from exporters that write the same corner with tiny rounding differences: weld by tolerance and retry.
    this.toleranceWeldApplied = false;
    if (this.boundaryHalfEdges > 0 && this.weldToleranceMm > 0) {
      const merged = this._weldTolerance();
      if (merged) { this.cornerToVert = merged; this._pairEdges(); this.toleranceWeldApplied = true; }
    }
    const t4 = now();
    this._buildDihedral();
    const t5 = now();
    this.timing.geometryMs = t1 - t0;
    this.timing.weldMs = t2 - t1;
    this.timing.edgesMs = t3 - t2;
    this.timing.crackRepairMs = t4 - t3;
    this.timing.dihedralMs = t5 - t4;
    this.timing.buildMs = t5 - t0;
  }

  _buildGeometry() {
    const p = this.positions, n = this.nTris;
    const normals = new Float32Array(n * 3), centroids = new Float32Array(n * 3), areas = new Float32Array(n);
    const mn = [Infinity, Infinity, Infinity], mx = [-Infinity, -Infinity, -Infinity];
    for (let t = 0; t < n; t++) {
      const b = t * 9;
      const ax = p[b], ay = p[b + 1], az = p[b + 2];
      const ux = p[b + 3] - ax, uy = p[b + 4] - ay, uz = p[b + 5] - az;
      const vx = p[b + 6] - ax, vy = p[b + 7] - ay, vz = p[b + 8] - az;
      let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
      const len = Math.sqrt(nx * nx + ny * ny + nz * nz);
      if (len > 0) { nx /= len; ny /= len; nz /= len; }
      const o = t * 3;
      normals[o] = nx; normals[o + 1] = ny; normals[o + 2] = nz;
      areas[t] = len / 2;
      for (let k = 0; k < 3; k++) {
        centroids[o + k] = (p[b + k] + p[b + 3 + k] + p[b + 6 + k]) / 3;
        for (let j = 0; j < 3; j++) { const v = p[b + 3 * j + k]; if (v < mn[k]) mn[k] = v; if (v > mx[k]) mx[k] = v; }
      }
    }
    this.normals = normals; this.centroids = centroids; this.areas = areas;
    this.bounds = { min: n ? mn : [0, 0, 0], max: n ? mx : [0, 0, 0] };
  }

  // Exact weld on float32 bit patterns (-0 and +0 treated equal) with an open-addressing hash table.
  _weldExact() {
    const p = this.positions, nv = this.nTris * 3;
    const bits = (p instanceof Float32Array) ? new Uint32Array(p.buffer, p.byteOffset, nv * 3) : null;
    const kx = new Uint32Array(nv), ky = new Uint32Array(nv), kz = new Uint32Array(nv);
    const f32 = new Float32Array(1), f32bits = new Uint32Array(f32.buffer);
    for (let c = 0; c < nv; c++) {
      let x, y, z;
      if (bits) { x = bits[3 * c]; y = bits[3 * c + 1]; z = bits[3 * c + 2]; }
      else { f32[0] = p[3 * c]; x = f32bits[0]; f32[0] = p[3 * c + 1]; y = f32bits[0]; f32[0] = p[3 * c + 2]; z = f32bits[0]; }
      if ((x & 0x7fffffff) === 0) x = 0; if ((y & 0x7fffffff) === 0) y = 0; if ((z & 0x7fffffff) === 0) z = 0;
      kx[c] = x; ky[c] = y; kz[c] = z;
    }
    const size = nextPow2(Math.ceil(nv * 1.8));
    const mask = size - 1;
    const table = new Int32Array(size).fill(-1);
    const corner = new Int32Array(nv);
    let nVerts = 0;
    for (let c = 0; c < nv; c++) {
      const x = kx[c], y = ky[c], z = kz[c];
      let s = mix32(Math.imul(x, 0x8da6b343) ^ Math.imul(y, 0xd8163841) ^ Math.imul(z, 0xcb1ab31f)) & mask;
      for (;;) {
        const r = table[s];
        if (r === -1) { table[s] = c; corner[c] = nVerts++; break; }
        if (kx[r] === x && ky[r] === y && kz[r] === z) { corner[c] = corner[r]; break; }
        s = (s + 1) & mask;
      }
    }
    this.nVerts = nVerts;
    return corner;
  }

  // Quantized weld (cell size = weldToleranceMm), then merge vertices in neighboring cells that are within tolerance.
  _weldTolerance() {
    const p = this.positions, nv = this.nTris * 3;
    const inv = 1 / this.weldToleranceMm;
    const qx = new Int32Array(nv), qy = new Int32Array(nv), qz = new Int32Array(nv);
    for (let c = 0; c < nv; c++) { qx[c] = Math.round(p[3 * c] * inv); qy[c] = Math.round(p[3 * c + 1] * inv); qz[c] = Math.round(p[3 * c + 2] * inv); }
    const size = nextPow2(Math.ceil(nv * 1.8));
    const mask = size - 1;
    const table = new Int32Array(size).fill(-1);
    const corner = new Int32Array(nv);
    let nVerts = 0;
    for (let c = 0; c < nv; c++) {
      const x = qx[c], y = qy[c], z = qz[c];
      let s = mix32(Math.imul(x, 0x8da6b343) ^ Math.imul(y, 0xd8163841) ^ Math.imul(z, 0xcb1ab31f)) & mask;
      for (;;) {
        const r = table[s];
        if (r === -1) { table[s] = c; corner[c] = nVerts++; break; }
        if (qx[r] === x && qy[r] === y && qz[r] === z) { corner[c] = corner[r]; break; }
        s = (s + 1) & mask;
      }
    }
    // representative corner per vertex
    const rep = new Int32Array(nVerts).fill(-1);
    for (let c = 0; c < nv; c++) if (rep[corner[c]] < 0) rep[corner[c]] = c;
    const vsize = nextPow2(Math.ceil(nVerts * 1.8));
    const vmask = vsize - 1;
    const vtable = new Int32Array(vsize).fill(-1);
    const vhash = (x, y, z) => mix32(Math.imul(x, 0x8da6b343) ^ Math.imul(y, 0xd8163841) ^ Math.imul(z, 0xcb1ab31f));
    for (let v = 0; v < nVerts; v++) {
      const c = rep[v];
      let s = vhash(qx[c], qy[c], qz[c]) & vmask;
      while (vtable[s] !== -1) s = (s + 1) & vmask;
      vtable[s] = v;
    }
    const parent = new Int32Array(nVerts);
    for (let v = 0; v < nVerts; v++) parent[v] = v;
    const find = (a) => { while (parent[a] !== a) { parent[a] = parent[parent[a]]; a = parent[a]; } return a; };
    const tol2 = this.weldToleranceMm * this.weldToleranceMm;
    let merged = 0;
    for (let v = 0; v < nVerts; v++) {
      const cv = rep[v];
      for (let dx = -1; dx <= 1; dx++) for (let dy = -1; dy <= 1; dy++) for (let dz = -1; dz <= 1; dz++) {
        if (dx < 0 || (dx === 0 && dy < 0) || (dx === 0 && dy === 0 && dz <= 0)) continue; // forward half of the neighborhood
        const x = qx[cv] + dx, y = qy[cv] + dy, z = qz[cv] + dz;
        let s = vhash(x, y, z) & vmask;
        while (vtable[s] !== -1) {
          const w = vtable[s], cw = rep[w];
          if (qx[cw] === x && qy[cw] === y && qz[cw] === z) {
            const ex = p[3 * cv] - p[3 * cw], ey = p[3 * cv + 1] - p[3 * cw + 1], ez = p[3 * cv + 2] - p[3 * cw + 2];
            if (ex * ex + ey * ey + ez * ez <= tol2) {
              const ra = find(v), rb = find(w);
              if (ra !== rb) { if (ra < rb) parent[rb] = ra; else parent[ra] = rb; merged++; }
            }
          }
          s = (s + 1) & vmask;
        }
      }
    }
    if (!merged) return null;
    const map = new Int32Array(nVerts), rootId = new Int32Array(nVerts).fill(-1);
    let count = 0;
    for (let v = 0; v < nVerts; v++) { const r = find(v); if (rootId[r] < 0) rootId[r] = count++; map[v] = rootId[r]; }
    for (let c = 0; c < nv; c++) corner[c] = map[corner[c]];
    this.nVerts = count;
    return corner;
  }

  _normalDot(a, b) {
    const n = this.normals, oa = a * 3, ob = b * 3;
    return n[oa] * n[ob] + n[oa + 1] * n[ob + 1] + n[oa + 2] * n[ob + 2];
  }

  // Pair half-edges that share the same two welded vertices. Hash table of unpaired half-edges keyed by the vertex pair.
  _pairEdges() {
    const ne = this.nTris * 3, corner = this.cornerToVert;
    const size = nextPow2(Math.ceil(ne * 1.5));
    const mask = size - 1;
    const heads = new Int32Array(size).fill(-1);
    const chain = new Int32Array(ne);
    const neighbors = new Int32Array(ne).fill(-1);
    const edgeFlags = new Uint8Array(ne); // bit 1: boundary, bit 2: non-manifold, bit 4: sharp
    const bigIds = this.nVerts >= 2097152;
    const keyD = bigIds ? new Float64Array(ne) : null;
    for (let h = 0; h < ne; h++) {
      const t = (h / 3) | 0, e = h - t * 3;
      const a = corner[t * 3 + e], b = corner[t * 3 + (e + 1) % 3];
      const lo = a < b ? a : b, hi = a < b ? b : a;
      if (bigIds) keyD[h] = lo * 67108864 + hi;
      const key = bigIds ? keyD[h] : lo * 4194304 + hi;
      let s = mix32(Math.imul(lo, 0x8da6b343) ^ Math.imul(hi, 0xd8163841)) & mask;
      // Find an unpaired half-edge with the same key in this bucket chain.
      let found = -1, prev = -1, prevFound = -1;
      for (let q = heads[s]; q !== -1; prev = q, q = chain[q]) {
        const qk = bigIds ? keyD[q] : (() => { const qt = (q / 3) | 0, qe = q - qt * 3; const qa = corner[qt * 3 + qe], qb = corner[qt * 3 + (qe + 1) % 3]; return qa < qb ? qa * 4194304 + qb : qb * 4194304 + qa; })();
        if (qk === key) { found = q; prevFound = prev; break; }
      }
      if (found === -1) { chain[h] = heads[s]; heads[s] = h; continue; }
      neighbors[found] = t;
      neighbors[h] = (found / 3) | 0;
      // remove found from the chain
      if (prevFound === -1) heads[s] = chain[found]; else chain[prevFound] = chain[found];
    }
    // Whatever is left unpaired is either a boundary edge or the third+ face on a non-manifold edge.
    let boundary = 0, nonManifold = 0;
    const pairedLookup = new Map(); // only used for the rare leftover half-edges
    for (let s = 0; s < size; s++) {
      for (let q = heads[s]; q !== -1; q = chain[q]) {
        const qt = (q / 3) | 0, qe = q - qt * 3;
        const qa = corner[qt * 3 + qe], qb = corner[qt * 3 + (qe + 1) % 3];
        const key = qa < qb ? Math.min(qa, qb) + '_' + Math.max(qa, qb) : Math.min(qa, qb) + '_' + Math.max(qa, qb);
        let arr = pairedLookup.get(key); if (!arr) pairedLookup.set(key, (arr = []));
        arr.push(q);
      }
    }
    if (pairedLookup.size) {
      // map key -> one paired half-edge, to detect non-manifold leftovers
      const allByKey = new Map();
      for (let h = 0; h < ne; h++) {
        const t = (h / 3) | 0, e = h - t * 3;
        const a = corner[t * 3 + e], b = corner[t * 3 + (e + 1) % 3];
        const key = Math.min(a, b) + '_' + Math.max(a, b);
        if (!pairedLookup.has(key)) continue;
        let arr = allByKey.get(key); if (!arr) allByKey.set(key, (arr = []));
        arr.push(h);
      }
      for (const [key, leftovers] of pairedLookup) {
        const all = allByKey.get(key) || leftovers;
        if (all.length === 1) { edgeFlags[leftovers[0]] |= 1; boundary++; continue; }
        nonManifold++;
        // Non-manifold edge: link every face on it to the neighbor with the most continuous normal.
        for (const g of all) {
          const tg = (g / 3) | 0;
          let best = -1, bestDot = -2;
          for (const o of all) { if (o === g) continue; const d = this._normalDot(tg, (o / 3) | 0); if (d > bestDot) { bestDot = d; best = o; } }
          if (neighbors[g] < 0 && best >= 0) neighbors[g] = (best / 3) | 0;
          edgeFlags[g] |= 2;
        }
      }
    }
    this.neighbors = neighbors;
    this.edgeFlags = edgeFlags;
    this.boundaryHalfEdges = boundary;
    this.nonManifoldEdges = nonManifold;
  }

  _buildDihedral() {
    const ne = this.nTris * 3, nb = this.neighbors, ef = this.edgeFlags;
    const dihedral = new Float32Array(ne);
    const cosSharp = Math.cos(this.sharpEdgeDeg * DEG);
    for (let h = 0; h < ne; h++) {
      const q = nb[h];
      if (q < 0) { dihedral[h] = 180; continue; }
      let d = this._normalDot((h / 3) | 0, q);
      d = d > 1 ? 1 : d < -1 ? -1 : d;
      dihedral[h] = Math.acos(d) / DEG;
      if (d < cosSharp) ef[h] |= 4;
    }
    this.dihedralDeg = dihedral;
  }

  // ---------------------------------------------------------------- helpers
  neighborsOf(t) { const n = this.neighbors, b = t * 3; return [n[b], n[b + 1], n[b + 2]]; }

  regionArea(tris, matrix = null) {
    const w = matrix ? this.worldData(matrix) : null;
    let a = 0;
    for (let i = 0; i < tris.length; i++) a += this.areas[tris[i]] * (w?.areaScale ? w.areaScale[tris[i]] : 1);
    return a;
  }

  _grow(seed, accept) {
    const n = this.nTris;
    if (!(seed >= 0 && seed < n)) return new Uint32Array(0);
    if (!this._visited) this._visited = new Uint8Array(n);
    const vis = this._visited; vis.fill(0);
    const out = new Uint32Array(n);
    let len = 0, head = 0;
    vis[seed] = 1; out[len++] = seed;
    const nb = this.neighbors;
    while (head < len) {
      const t = out[head++];
      for (let e = 0; e < 3; e++) {
        const q = nb[t * 3 + e];
        if (q < 0 || vis[q]) continue;
        if (accept(t, q, t * 3 + e)) { vis[q] = 1; out[len++] = q; }
      }
    }
    return out.slice(0, len).sort();
  }

  // Crease-angle flood fill: spread across shared edges while the dihedral angle is <= maxAngleDeg.
  selectByCreaseAngle(seedTri, maxAngleDeg = 30) {
    const d = this.dihedralDeg, lim = maxAngleDeg + 1e-6;
    return this._grow(seedTri, (t, q, h) => d[h] <= lim);
  }

  // Connected coplanar region around the seed: neighbor normal within normalTolDeg of the seed normal and all
  // three neighbor vertices within planeDistMm of the seed plane.
  selectPlanarRegion(seedTri, normalTolDeg = 3, planeDistMm = 0.05) {
    const nrm = this.normals, p = this.positions, s = seedTri * 3, sb = seedTri * 9;
    const nx = nrm[s], ny = nrm[s + 1], nz = nrm[s + 2];
    const d0 = nx * p[sb] + ny * p[sb + 1] + nz * p[sb + 2];
    const cosTol = Math.cos(normalTolDeg * DEG) - 1e-9;
    return this._grow(seedTri, (t, q) => {
      const o = q * 3;
      if (nrm[o] * nx + nrm[o + 1] * ny + nrm[o + 2] * nz < cosTol) return false;
      const b = q * 9;
      for (let k = 0; k < 3; k++) {
        const dist = nx * p[b + 3 * k] + ny * p[b + 3 * k + 1] + nz * p[b + 3 * k + 2] - d0;
        if (dist > planeDistMm || dist < -planeDistMm) return false;
      }
      return true;
    });
  }

  // Smooth-surface clustering: connected faces whose normal lies within coneAngleDeg of the seed normal.
  selectByNormalCluster(seedTri, coneAngleDeg = 25) {
    const nrm = this.normals, s = seedTri * 3;
    const nx = nrm[s], ny = nrm[s + 1], nz = nrm[s + 2];
    const cosTol = Math.cos(coneAngleDeg * DEG) - 1e-9;
    return this._grow(seedTri, (t, q) => { const o = q * 3; return nrm[o] * nx + nrm[o + 1] * ny + nrm[o + 2] * nz >= cosTol; });
  }

  // World-space normals, centroids and per-face area scale for a column-major 4x4 matrix (Three.js Matrix4.elements).
  worldData(matrix) {
    if (!matrix) return { normals: this.normals, centroids: this.centroids, areaScale: null };
    const m = matrix;
    const key = Array.prototype.join.call(m, ',');
    if (this._worldKey === key) return this._world;
    const n = this.nTris, p = this.positions;
    const normals = new Float32Array(n * 3), centroids = new Float32Array(n * 3), areaScale = new Float32Array(n);
    const c = new Float64Array(9);
    for (let t = 0; t < n; t++) {
      const o = t * 3, b = t * 9;
      for (let k = 0; k < 3; k++) {
        const x = p[b + 3 * k], y = p[b + 3 * k + 1], z = p[b + 3 * k + 2];
        c[3 * k] = m[0] * x + m[4] * y + m[8] * z + m[12];
        c[3 * k + 1] = m[1] * x + m[5] * y + m[9] * z + m[13];
        c[3 * k + 2] = m[2] * x + m[6] * y + m[10] * z + m[14];
      }
      const ux = c[3] - c[0], uy = c[4] - c[1], uz = c[5] - c[2], vx = c[6] - c[0], vy = c[7] - c[1], vz = c[8] - c[2];
      let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
      const len = Math.hypot(nx, ny, nz);
      if (len > 0) { nx /= len; ny /= len; nz /= len; }
      normals[o] = nx; normals[o + 1] = ny; normals[o + 2] = nz;
      centroids[o] = (c[0] + c[3] + c[6]) / 3; centroids[o + 1] = (c[1] + c[4] + c[7]) / 3; centroids[o + 2] = (c[2] + c[5] + c[8]) / 3;
      areaScale[t] = this.areas[t] > 0 ? (len / 2) / this.areas[t] : 1;
    }
    this._worldKey = key; this._world = { normals, centroids, areaScale };
    return this._world;
  }

  // Hidden mating-face auto-detect. Finds connected, near-planar regions whose faces point down (normal within
  // maxAngleFromDownDeg of -Z after the pose matrix) and whose area is at least minAreaMm2.
  // options:
  //   matrix: world transform (column-major 4x4). Default: identity.
  //   planeTolDeg: max normal change inside one region (default 5)
  //   planeDistMm: max centroid distance from the seed plane (default 0.05)
  //   plateZ: world Z of the build plate surface; regions resting on it are skipped unless includeOnPlate
  //   includeOnPlate: default false
  // Returns regions sorted by area: { triangles, area_mm2, centroid, normal, angleFromDownDeg, heightAboveLowestMm, onPlate }
  detectMatingFaces(maxAngleFromDownDeg = 20, minAreaMm2 = 50, options = {}) {
    const w = this.worldData(options.matrix || null);
    const nrm = w.normals, cen = w.centroids, p = this.positions;
    const n = this.nTris;
    const cosDown = Math.cos(maxAngleFromDownDeg * DEG) - 1e-9;
    const planeTol = Math.cos((options.planeTolDeg ?? 5) * DEG) - 1e-9;
    const planeDist = options.planeDistMm ?? 0.05;
    const m = options.matrix || null;
    const cand = new Uint8Array(n);
    for (let t = 0; t < n; t++) if (-nrm[t * 3 + 2] >= cosDown && this.areas[t] > 0) cand[t] = 1;
    const seen = new Uint8Array(n);
    const nb = this.neighbors;
    const stack = new Int32Array(n), members = new Int32Array(n);
    const regions = [];
    let zMinAll = Infinity, zMaxAll = -Infinity;
    for (let t = 0; t < n; t++) { const z = cen[t * 3 + 2]; if (z < zMinAll) zMinAll = z; if (z > zMaxAll) zMaxAll = z; }
    const wz = (b, k) => { // world z of corner k of triangle at position offset b
      const x = p[b + 3 * k], y = p[b + 3 * k + 1], z = p[b + 3 * k + 2];
      return m ? m[2] * x + m[6] * y + m[10] * z + m[14] : z;
    };
    for (let s = 0; s < n; s++) {
      if (!cand[s] || seen[s]) continue;
      const so = s * 3;
      const nx = nrm[so], ny = nrm[so + 1], nz = nrm[so + 2];
      let sp = 0, mlen = 0;
      stack[sp++] = s; seen[s] = 1;
      let zlo = Infinity;
      while (sp > 0) {
        const t = stack[--sp];
        members[mlen++] = t;
        for (let k = 0; k < 3; k++) { const z = wz(t * 9, k); if (z < zlo) zlo = z; }
        for (let e = 0; e < 3; e++) {
          const q = nb[t * 3 + e];
          if (q < 0 || seen[q] || !cand[q]) continue;
          const o = q * 3;
          if (nrm[o] * nx + nrm[o + 1] * ny + nrm[o + 2] * nz < planeTol) continue;
          const dist = nx * (cen[o] - cen[so]) + ny * (cen[o + 1] - cen[so + 1]) + nz * (cen[o + 2] - cen[so + 2]);
          if (dist > planeDist || dist < -planeDist) continue;
          seen[q] = 1; stack[sp++] = q;
        }
      }
      let area = 0, cx = 0, cy = 0, cz = 0, ax = 0, ay = 0, az = 0;
      for (let i = 0; i < mlen; i++) {
        const t = members[i], o = t * 3;
        const a = this.areas[t] * (w.areaScale ? w.areaScale[t] : 1);
        area += a; cx += a * cen[o]; cy += a * cen[o + 1]; cz += a * cen[o + 2];
        ax += a * nrm[o]; ay += a * nrm[o + 1]; az += a * nrm[o + 2];
      }
      if (area < minAreaMm2) continue;
      const tris = members.slice(0, mlen); tris.sort();
      const czm = cz / area;
      const onPlate = options.plateZ != null ? zlo <= options.plateZ + 0.1 : zlo <= zMinAll + 0.05;
      if (onPlate && options.plateZ != null && !options.includeOnPlate) continue;
      const nl = Math.hypot(ax, ay, az) || 1;
      regions.push({
        triangles: tris, area_mm2: area,
        centroid: [cx / area, cy / area, czm],
        normal: [ax / nl, ay / nl, az / nl],
        angleFromDownDeg: Math.acos(Math.max(-1, Math.min(1, -az / nl))) / DEG,
        heightAboveLowestMm: zlo - zMinAll,
        onPlate,
      });
    }
    regions.sort((a, b) => b.area_mm2 - a.area_mm2);
    return regions;
  }

  // ---------------------------------------------------------------- spatial index on centroids (uniform grid)
  _centroidIndex() {
    if (this._cidx) return this._cidx;
    const n = this.nTris, c = this.centroids, bb = this.bounds;
    const ext = [bb.max[0] - bb.min[0], bb.max[1] - bb.min[1], bb.max[2] - bb.min[2]];
    const vol = Math.max(1e-9, ext[0] * ext[1] * ext[2]);
    const cell = Math.max(0.25, Math.cbrt(vol / Math.max(1, n)) * 2);
    const nx = Math.max(1, Math.ceil(ext[0] / cell) + 1), ny = Math.max(1, Math.ceil(ext[1] / cell) + 1), nz = Math.max(1, Math.ceil(ext[2] / cell) + 1);
    const nCells = nx * ny * nz;
    const cellOf = new Int32Array(n);
    const start = new Int32Array(nCells + 1);
    for (let t = 0; t < n; t++) {
      const ix = Math.min(nx - 1, Math.max(0, Math.floor((c[t * 3] - bb.min[0]) / cell)));
      const iy = Math.min(ny - 1, Math.max(0, Math.floor((c[t * 3 + 1] - bb.min[1]) / cell)));
      const iz = Math.min(nz - 1, Math.max(0, Math.floor((c[t * 3 + 2] - bb.min[2]) / cell)));
      const id = (iz * ny + iy) * nx + ix;
      cellOf[t] = id; start[id + 1]++;
    }
    for (let i = 0; i < nCells; i++) start[i + 1] += start[i];
    const fill = start.slice(0, nCells);
    const items = new Uint32Array(n);
    for (let t = 0; t < n; t++) items[fill[cellOf[t]]++] = t;
    this._cidx = { cell, nx, ny, nz, start, items, origin: bb.min };
    return this._cidx;
  }

  _forCentroidsNear(x, y, z, r, fn) {
    const g = this._centroidIndex(), o = g.origin;
    const clamp = (v, cnt) => Math.max(0, Math.min(cnt - 1, v));
    const x0 = clamp(Math.floor((x - r - o[0]) / g.cell), g.nx), x1 = clamp(Math.floor((x + r - o[0]) / g.cell), g.nx);
    const y0 = clamp(Math.floor((y - r - o[1]) / g.cell), g.ny), y1 = clamp(Math.floor((y + r - o[1]) / g.cell), g.ny);
    const z0 = clamp(Math.floor((z - r - o[2]) / g.cell), g.nz), z1 = clamp(Math.floor((z + r - o[2]) / g.cell), g.nz);
    if (x + r < o[0] || y + r < o[1] || z + r < o[2]) return;
    for (let iz = z0; iz <= z1; iz++) for (let iy = y0; iy <= y1; iy++) {
      const row = (iz * g.ny + iy) * g.nx;
      for (let ix = x0; ix <= x1; ix++) {
        const id = row + ix;
        for (let k = g.start[id]; k < g.start[id + 1]; k++) fn(g.items[k]);
      }
    }
  }

  _maxEdge() {
    if (this._maxEdgeLen === undefined) {
      const p = this.positions; let m = 0;
      for (let t = 0; t < this.nTris; t++) {
        const b = t * 9;
        for (let k = 0; k < 3; k++) { const j = (k + 1) % 3; const L = (p[b + 3 * k] - p[b + 3 * j]) ** 2 + (p[b + 3 * k + 1] - p[b + 3 * j + 1]) ** 2 + (p[b + 3 * k + 2] - p[b + 3 * j + 2]) ** 2; if (L > m) m = L; }
      }
      this._maxEdgeLen = Math.sqrt(m);
    }
    return this._maxEdgeLen;
  }

  // Closest point on triangle t to (px,py,pz), squared distance. Ericson, Real-Time Collision Detection.
  _pointTriDist2(px, py, pz, t) {
    const p = this.positions, b = t * 9;
    const ax = p[b], ay = p[b + 1], az = p[b + 2], bx = p[b + 3], by = p[b + 4], bz = p[b + 5], cx = p[b + 6], cy = p[b + 7], cz = p[b + 8];
    const abx = bx - ax, aby = by - ay, abz = bz - az, acx = cx - ax, acy = cy - ay, acz = cz - az, apx = px - ax, apy = py - ay, apz = pz - az;
    const d1 = abx * apx + aby * apy + abz * apz, d2 = acx * apx + acy * apy + acz * apz;
    let qx, qy, qz;
    const bpx = px - bx, bpy = py - by, bpz = pz - bz;
    const d3 = abx * bpx + aby * bpy + abz * bpz, d4 = acx * bpx + acy * bpy + acz * bpz;
    const cpx = px - cx, cpy = py - cy, cpz = pz - cz;
    const d5 = abx * cpx + aby * cpy + abz * cpz, d6 = acx * cpx + acy * cpy + acz * cpz;
    if (d1 <= 0 && d2 <= 0) { qx = ax; qy = ay; qz = az; }
    else if (d3 >= 0 && d4 <= d3) { qx = bx; qy = by; qz = bz; }
    else if (d1 * d4 - d3 * d2 <= 0 && d1 >= 0 && d3 <= 0) { const v = d1 / (d1 - d3); qx = ax + v * abx; qy = ay + v * aby; qz = az + v * abz; }
    else if (d6 >= 0 && d5 <= d6) { qx = cx; qy = cy; qz = cz; }
    else if (d5 * d2 - d1 * d6 <= 0 && d2 >= 0 && d6 <= 0) { const w = d2 / (d2 - d6); qx = ax + w * acx; qy = ay + w * acy; qz = az + w * acz; }
    else if (d3 * d6 - d5 * d4 <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) { const w = (d4 - d3) / ((d4 - d3) + (d5 - d6)); qx = bx + w * (cx - bx); qy = by + w * (cy - by); qz = bz + w * (cz - bz); }
    else {
      const va = d3 * d6 - d5 * d4, vb = d5 * d2 - d1 * d6, vc = d1 * d4 - d3 * d2;
      const den = 1 / (va + vb + vc), v = vb * den, w = vc * den;
      qx = ax + abx * v + acx * w; qy = ay + aby * v + acy * w; qz = az + abz * v + acz * w;
    }
    return (qx - px) ** 2 + (qy - py) ** 2 + (qz - pz) ** 2;
  }

  // Triangle closest to a point in mesh coordinates. Returns { triangle, distance }.
  closestTriangle(point) {
    const [x, y, z] = point;
    const c = this.centroids, n = this.nTris;
    if (!n) return { triangle: -1, distance: Infinity };
    let near = -1, nearD = Infinity;
    const diag = Math.hypot(this.bounds.max[0] - this.bounds.min[0], this.bounds.max[1] - this.bounds.min[1], this.bounds.max[2] - this.bounds.min[2]);
    for (let r = this._centroidIndex().cell; near < 0 && r <= diag * 4; r *= 2) {
      this._forCentroidsNear(x, y, z, r, (t) => {
        const d = (c[t * 3] - x) ** 2 + (c[t * 3 + 1] - y) ** 2 + (c[t * 3 + 2] - z) ** 2;
        if (d < nearD) { nearD = d; near = t; }
      });
    }
    if (near < 0) for (let t = 0; t < n; t++) { const d = (c[t * 3] - x) ** 2 + (c[t * 3 + 1] - y) ** 2 + (c[t * 3 + 2] - z) ** 2; if (d < nearD) { nearD = d; near = t; } }
    let best = near, bestD = this._pointTriDist2(x, y, z, near);
    // Any closer triangle has its centroid within distance + its longest edge of the point.
    const rad = Math.sqrt(nearD) + this._maxEdge();
    this._forCentroidsNear(x, y, z, rad, (t) => { const d = this._pointTriDist2(x, y, z, t); if (d < bestD) { bestD = d; best = t; } });
    return { triangle: best, distance: Math.sqrt(bestD) };
  }

  // Brush / radius selection around a point (mesh coordinates).
  // normalFilter (optional object, or a number meaning { maxAngleDeg: number }):
  //   seedTri           start from this triangle (for example the raycast hit) instead of the closest triangle
  //   mode              'geodesic' (default) walks across shared edges from the seed, so it does not jump onto a
  //                     nearby wall across a gap and stops at sharp edges; 'spatial' takes every triangle within
  //                     the radius of the point
  //   crossSharpEdges   true lets the geodesic brush cross edges sharper than sharpEdgeDeg
  //   maxAngleDeg       keep faces whose normal is within this angle of referenceNormal (default: seed face normal)
  //   referenceNormal   [x, y, z]
  //   frontFacing       true keeps faces whose normal points to the same side as the reference
  selectInSphere(point3, radiusMm, normalFilter = null) {
    const f = typeof normalFilter === 'number' ? { maxAngleDeg: normalFilter } : (normalFilter || {});
    const seed = f.seedTri != null && f.seedTri >= 0 ? f.seedTri : this.closestTriangle(point3).triangle;
    if (seed < 0) return EMPTY;
    const nrm = this.normals;
    const ref = f.referenceNormal || [nrm[seed * 3], nrm[seed * 3 + 1], nrm[seed * 3 + 2]];
    const rl = Math.hypot(ref[0], ref[1], ref[2]) || 1;
    const rx = ref[0] / rl, ry = ref[1] / rl, rz = ref[2] / rl;
    const cosMax = f.maxAngleDeg != null ? Math.cos(f.maxAngleDeg * DEG) - 1e-9 : null;
    const passNormal = (t) => {
      if (cosMax == null && !f.frontFacing) return true;
      const o = t * 3, d = nrm[o] * rx + nrm[o + 1] * ry + nrm[o + 2] * rz;
      if (cosMax != null && d < cosMax) return false;
      if (f.frontFacing && d <= 0) return false;
      return true;
    };
    const [px, py, pz] = point3;
    const out = [];
    if (f.mode === 'spatial') {
      const r2 = radiusMm * radiusMm;
      this._forCentroidsNear(px, py, pz, radiusMm + this._maxEdge(), (t) => {
        if (this._pointTriDist2(px, py, pz, t) <= r2 && passNormal(t)) out.push(t);
      });
      return Uint32Array.from(out).sort();
    }
    // Geodesic: breadth-first walk across shared edges from the seed, staying inside the brush sphere.
    // A neighbor is reached when the edge shared with the current triangle comes within radiusMm of the brush
    // point, so large triangles are handled by their edges rather than their centroids. Sharp edges stop the walk.
    const n = this.nTris, p = this.positions;
    if (!this._stamp || this._stamp.length !== n) this._stamp = new Int32Array(n);
    const stamp = this._stamp, sid = ++this._stampId;
    const nb = this.neighbors, ef = this.edgeFlags;
    const queue = new Uint32Array(n);
    let qh = 0, qt = 0;
    stamp[seed] = sid; queue[qt++] = seed;
    const r2 = radiusMm * radiusMm;
    while (qh < qt) {
      const t = queue[qh++];
      if (passNormal(t)) out.push(t);
      for (let e = 0; e < 3; e++) {
        const h = t * 3 + e, q = nb[h];
        if (q < 0 || stamp[q] === sid) continue;
        if (!f.crossSharpEdges && (ef[h] & 4)) continue;
        // endpoints of the shared edge: corners e and e+1 of triangle t
        const ba = t * 9 + 3 * e, bb2 = t * 9 + 3 * ((e + 1) % 3);
        const d2 = segPointDist2(p[ba], p[ba + 1], p[ba + 2], p[bb2], p[bb2 + 1], p[bb2 + 2], px, py, pz);
        if (d2 > r2) continue;
        stamp[q] = sid; queue[qt++] = q;
      }
    }
    return Uint32Array.from(out).sort();
  }

  // ---------------------------------------------------------------- mirror symmetry
  axisIndex(axis) {
    if (axis === 0 || axis === 1 || axis === 2) return axis;
    const a = String(axis).toLowerCase();
    return a === 'x' ? 0 : a === 'y' ? 1 : a === 'z' ? 2 : -1;
  }

  _medianEdge() {
    if (this._medEdge === undefined) {
      const p = this.positions, n = this.nTris;
      const stride = Math.max(1, Math.floor(n / 2000));
      const L = [];
      for (let t = 0; t < n; t += stride) { const b = t * 9; L.push(Math.hypot(p[b + 3] - p[b], p[b + 4] - p[b + 1], p[b + 5] - p[b + 2])); }
      L.sort((a, b) => a - b);
      this._medEdge = L.length ? L[L.length >> 1] : 0.1;
    }
    return this._medEdge;
  }

  // Welded vertex positions and a vertex -> incident triangles table, built on first mirror use.
  _vertexTables() {
    if (this._vt) return this._vt;
    const nv = this.nVerts, corner = this.cornerToVert, p = this.positions;
    const vp = new Float64Array(nv * 3);
    for (let c = 0; c < corner.length; c++) { const v = corner[c]; vp[3 * v] = p[3 * c]; vp[3 * v + 1] = p[3 * c + 1]; vp[3 * v + 2] = p[3 * c + 2]; }
    const start = new Int32Array(nv + 1);
    for (let c = 0; c < corner.length; c++) start[corner[c] + 1]++;
    for (let v = 0; v < nv; v++) start[v + 1] += start[v];
    const fill = start.slice(0, nv);
    const items = new Uint32Array(corner.length);
    for (let c = 0; c < corner.length; c++) items[fill[corner[c]]++] = (c / 3) | 0;
    // uniform grid over vertices
    const bb = this.bounds;
    const ext = [bb.max[0] - bb.min[0], bb.max[1] - bb.min[1], bb.max[2] - bb.min[2]];
    const cell = Math.max(0.05, Math.cbrt(Math.max(1e-9, ext[0] * ext[1] * ext[2]) / Math.max(1, nv)) * 2);
    const nx = Math.max(1, Math.ceil(ext[0] / cell) + 1), ny = Math.max(1, Math.ceil(ext[1] / cell) + 1), nz = Math.max(1, Math.ceil(ext[2] / cell) + 1);
    const nc = nx * ny * nz;
    const gstart = new Int32Array(nc + 1), cellOf = new Int32Array(nv);
    for (let v = 0; v < nv; v++) {
      const ix = Math.min(nx - 1, Math.max(0, Math.floor((vp[3 * v] - bb.min[0]) / cell)));
      const iy = Math.min(ny - 1, Math.max(0, Math.floor((vp[3 * v + 1] - bb.min[1]) / cell)));
      const iz = Math.min(nz - 1, Math.max(0, Math.floor((vp[3 * v + 2] - bb.min[2]) / cell)));
      const id = (iz * ny + iy) * nx + ix; cellOf[v] = id; gstart[id + 1]++;
    }
    for (let i = 0; i < nc; i++) gstart[i + 1] += gstart[i];
    const gfill = gstart.slice(0, nc), gitems = new Uint32Array(nv);
    for (let v = 0; v < nv; v++) gitems[gfill[cellOf[v]]++] = v;
    this._vt = { vp, start, items, cell, nx, ny, nz, gstart, gitems, origin: bb.min };
    return this._vt;
  }

  _nearestVertex(x, y, z, tol) {
    const g = this._vertexTables(), o = g.origin, vp = g.vp;
    const clamp = (v, cnt) => Math.max(0, Math.min(cnt - 1, v));
    const x0 = clamp(Math.floor((x - tol - o[0]) / g.cell), g.nx), x1 = clamp(Math.floor((x + tol - o[0]) / g.cell), g.nx);
    const y0 = clamp(Math.floor((y - tol - o[1]) / g.cell), g.ny), y1 = clamp(Math.floor((y + tol - o[1]) / g.cell), g.ny);
    const z0 = clamp(Math.floor((z - tol - o[2]) / g.cell), g.nz), z1 = clamp(Math.floor((z + tol - o[2]) / g.cell), g.nz);
    let best = -1, bestD = tol * tol;
    for (let iz = z0; iz <= z1; iz++) for (let iy = y0; iy <= y1; iy++) for (let ix = x0; ix <= x1; ix++) {
      const id = (iz * g.ny + iy) * g.nx + ix;
      for (let k = g.gstart[id]; k < g.gstart[id + 1]; k++) {
        const v = g.gitems[k];
        const d = (vp[3 * v] - x) ** 2 + (vp[3 * v + 1] - y) ** 2 + (vp[3 * v + 2] - z) ** 2;
        if (d <= bestD) { bestD = d; best = v; }
      }
    }
    return best;
  }

  // Append to out every triangle that matches the mirror image of triangle t across axis k = c.
  // 1. Exact: the three mirrored corners land on welded vertices that form a triangle.
  // 2. Otherwise (different triangulation on the other side): triangles on the mirrored surface whose centroid
  //    lies inside the mirrored triangle, plus the triangle under the mirrored centroid.
  _mirrorMatches(t, k, c, tol, out) {
    const corner = this.cornerToVert, g = this._vertexTables(), vp = g.vp, p = this.positions;
    const mv = [-1, -1, -1];
    const mp = new Float64Array(9);
    let ok = true;
    for (let j = 0; j < 3; j++) {
      const v = corner[t * 3 + j];
      const x = k === 0 ? 2 * c - vp[3 * v] : vp[3 * v], y = k === 1 ? 2 * c - vp[3 * v + 1] : vp[3 * v + 1], z = k === 2 ? 2 * c - vp[3 * v + 2] : vp[3 * v + 2];
      mp[3 * j] = x; mp[3 * j + 1] = y; mp[3 * j + 2] = z;
      mv[j] = ok ? this._nearestVertex(x, y, z, tol) : -1;
      if (mv[j] < 0) ok = false;
    }
    if (ok && mv[0] !== mv[1] && mv[1] !== mv[2] && mv[0] !== mv[2]) {
      for (let a = g.start[mv[0]]; a < g.start[mv[0] + 1]; a++) {
        const q = g.items[a];
        const c0 = corner[q * 3], c1 = corner[q * 3 + 1], c2 = corner[q * 3 + 2];
        const has1 = c0 === mv[1] || c1 === mv[1] || c2 === mv[1];
        const has2 = c0 === mv[2] || c1 === mv[2] || c2 === mv[2];
        if (has1 && has2) { out.push(q); return true; }
      }
    }
    const nrm = this.normals, cen = this.centroids, o = t * 3;
    // mirrored normal = normalize(mirror(n_t) * ...) ; compute from mirrored corners with flipped winding
    // mirroring reverses orientation, so the mirrored normal is the original normal with the axis component negated
    const nx = k === 0 ? -nrm[o] : nrm[o], ny = k === 1 ? -nrm[o + 1] : nrm[o + 1], nz = k === 2 ? -nrm[o + 2] : nrm[o + 2];
    const mx = (mp[0] + mp[3] + mp[6]) / 3, my = (mp[1] + mp[4] + mp[7]) / 3, mz = (mp[2] + mp[5] + mp[8]) / 3;
    let reach = tol;
    for (let j = 0; j < 3; j++) reach = Math.max(reach, Math.hypot(mp[3 * j] - mx, mp[3 * j + 1] - my, mp[3 * j + 2] - mz));
    let found = false;
    const consider = (q) => {
      if (out.includes(q)) return;
      out.push(q); found = true;
    };
    this._forCentroidsNear(mx, my, mz, reach + this._maxEdge(), (q) => {
      const qo = q * 3;
      if (nrm[qo] * nx + nrm[qo + 1] * ny + nrm[qo + 2] * nz < 0.9) return;
      // candidate must lie on the plane of the mirrored triangle
      const pd = nx * (cen[qo] - mx) + ny * (cen[qo + 1] - my) + nz * (cen[qo + 2] - mz);
      if (Math.abs(pd) > tol) return;
      if (pointInTri3(cen[qo], cen[qo + 1], cen[qo + 2], mp, tol)) consider(q);
    });
    // the triangle under the mirrored centroid
    let best = -1, bestD = Infinity;
    this._forCentroidsNear(mx, my, mz, tol + this._maxEdge(), (q) => {
      const qo = q * 3;
      if (nrm[qo] * nx + nrm[qo + 1] * ny + nrm[qo + 2] * nz < 0.7) return;
      const d = this._pointTriDist2(mx, my, mz, q);
      if (d > tol * tol) return;
      const cd = (cen[qo] - mx) ** 2 + (cen[qo + 1] - my) ** 2 + (cen[qo + 2] - mz) ** 2;
      if (cd < bestD) { bestD = cd; best = q; }
    });
    if (best >= 0 && !found) consider(best);
    void p;
    return found;
  }

  // Find the triangle that matches the mirror image of triangle t across axis k = c. -1 if none within tolerance.
  // Primary match: mirror the three corners, find the welded vertices there, and look for the triangle that uses
  // all three. Fallback for meshes whose triangulation is not mirror-symmetric: the triangle under the mirrored
  // centroid whose normal matches the mirrored normal.
  // Symmetry scoring: true when all three mirrored corners of triangle t land on mesh vertices (the
  // triangulation itself does not need to be mirrored).
  _mirrorCornersExist(t, k, c, tol) {
    const corner = this.cornerToVert, vp = this._vertexTables().vp;
    for (let j = 0; j < 3; j++) {
      const v = corner[t * 3 + j];
      const x = k === 0 ? 2 * c - vp[3 * v] : vp[3 * v], y = k === 1 ? 2 * c - vp[3 * v + 1] : vp[3 * v + 1], z = k === 2 ? 2 * c - vp[3 * v + 2] : vp[3 * v + 2];
      if (this._nearestVertex(x, y, z, tol) < 0) return false;
    }
    return true;
  }

  _mirrorMatch(t, k, c, tol, allowFallback = true) {
    const corner = this.cornerToVert, g = this._vertexTables(), vp = g.vp;
    const mv = [-1, -1, -1];
    let ok = true;
    for (let j = 0; j < 3 && ok; j++) {
      const v = corner[t * 3 + j];
      const x = k === 0 ? 2 * c - vp[3 * v] : vp[3 * v], y = k === 1 ? 2 * c - vp[3 * v + 1] : vp[3 * v + 1], z = k === 2 ? 2 * c - vp[3 * v + 2] : vp[3 * v + 2];
      mv[j] = this._nearestVertex(x, y, z, tol);
      if (mv[j] < 0) ok = false;
    }
    if (ok && mv[0] !== mv[1] && mv[1] !== mv[2] && mv[0] !== mv[2]) {
      for (let a = g.start[mv[0]]; a < g.start[mv[0] + 1]; a++) {
        const q = g.items[a];
        const c0 = corner[q * 3], c1 = corner[q * 3 + 1], c2 = corner[q * 3 + 2];
        const has1 = c0 === mv[1] || c1 === mv[1] || c2 === mv[1];
        const has2 = c0 === mv[2] || c1 === mv[2] || c2 === mv[2];
        if (has1 && has2) return q;
      }
    }
    // fallback
    if (!allowFallback) return -1;
    const cen = this.centroids, nrm = this.normals, o = t * 3;
    const mx = k === 0 ? 2 * c - cen[o] : cen[o], my = k === 1 ? 2 * c - cen[o + 1] : cen[o + 1], mz = k === 2 ? 2 * c - cen[o + 2] : cen[o + 2];
    const mnx = k === 0 ? -nrm[o] : nrm[o], mny = k === 1 ? -nrm[o + 1] : nrm[o + 1], mnz = k === 2 ? -nrm[o + 2] : nrm[o + 2];
    let best = -1, bestD = Infinity;
    this._forCentroidsNear(mx, my, mz, tol + this._maxEdge(), (q) => {
      const qo = q * 3;
      const nd = nrm[qo] * mnx + nrm[qo + 1] * mny + nrm[qo + 2] * mnz;
      if (nd < 0.7) return;
      if (this._pointTriDist2(mx, my, mz, q) > tol * tol) return;
      const cd = (cen[qo] - mx) ** 2 + (cen[qo + 1] - my) ** 2 + (cen[qo + 2] - mz) ** 2;
      if (cd < bestD) { bestD = cd; best = q; }
    });
    return best;
  }

  // Best symmetry plane perpendicular to axis. Samples face centroids and scores the fraction whose mirror image
  // lands on a matching face. Returns { axis, center, score, symmetric }.
  detectSymmetryPlane(axis = 'x', options = {}) {
    const k = this.axisIndex(axis);
    if (k < 0) throw new Error('axis must be x, y, z, 0, 1 or 2');
    const bb = this.bounds;
    const mid = (bb.min[k] + bb.max[k]) / 2, span = bb.max[k] - bb.min[k];
    const samples = options.samples || 1500;
    const stride = Math.max(1, Math.floor(this.nTris / samples));
    const tol = options.toleranceMm ?? Math.max(0.01, 0.1 * this._medianEdge());
    const score = (c) => {
      let hit = 0, tot = 0;
      for (let t = 0; t < this.nTris; t += stride) { tot++; if (this._mirrorCornersExist(t, k, c, tol)) hit++; }
      return tot ? hit / tot : 0;
    };
    let best = mid, bestScore = score(mid);
    let step = span / 20;
    for (let pass = 0; pass < 4; pass++, step /= 5) {
      const center = best;
      for (let i = -5; i <= 5; i++) {
        const c = center + i * step;
        const s = score(c);
        if (s > bestScore + 1e-9) { bestScore = s; best = c; }
      }
    }
    return { axis: k, center: best, score: bestScore, symmetric: bestScore >= (options.minScore ?? 0.9) };
  }

  // Mirror a selection across the plane axis = centerCoord (mesh coordinates).
  // centerCoord defaults to the detected symmetry plane for that axis.
  // options: includeOriginal (default true: result is the selection plus its mirror), toleranceMm
  // Returns a sorted Uint32Array with extra properties: mirrored (Uint32Array), unmatched (count), center.
  applyMirrorSelection(triIndices, axis = 'x', centerCoord = null, options = {}) {
    const k = this.axisIndex(axis);
    if (k < 0) throw new Error('axis must be x, y, z, 0, 1 or 2');
    const c = centerCoord == null ? this.detectSymmetryPlane(k).center : centerCoord;
    const tol = options.toleranceMm ?? Math.max(0.01, 0.1 * this._medianEdge());
    const set = new Set();
    const mirrored = [];
    let unmatched = 0;
    if (options.includeOriginal !== false) for (const t of triIndices) set.add(t);
    const hits = [];
    for (const t of triIndices) {
      hits.length = 0;
      if (!this._mirrorMatches(t, k, c, tol, hits)) { unmatched++; continue; }
      for (const m of hits) { mirrored.push(m); set.add(m); }
    }
    const res = Uint32Array.from(set).sort();
    res.mirrored = Uint32Array.from(mirrored).sort();
    res.unmatched = unmatched;
    res.center = c;
    return res;
  }

  // ---------------------------------------------------------------- tags
  // Apply a class to triangles. mode: 'replace' (default) or 'erase' (set back to support_ok).
  // Returns the change for undo: { indices, before }.
  applyClass(triIndices, classId, mode = 'replace') {
    if (!(Number.isInteger(classId) && classId >= 0 && classId < N_CLASSES)) throw new Error('bad class id ' + classId);
    const value = mode === 'erase' ? 0 : classId;
    const idx = [], before = [];
    for (const t of triIndices) {
      if (!(t >= 0 && t < this.nTris) || this.tags[t] === value) continue;
      idx.push(t); before.push(this.tags[t]);
      this.tags[t] = value;
    }
    return { indices: Uint32Array.from(idx), before: Uint8Array.from(before) };
  }

  restoreChange(change) {
    for (let i = 0; i < change.indices.length; i++) this.tags[change.indices[i]] = change.before[i];
  }

  clearTags() {
    const all = [];
    for (let t = 0; t < this.nTris; t++) if (this.tags[t]) all.push(t);
    return this.applyClass(all, 0, 'erase');
  }

  setTags(tags) {
    if (!tags || tags.length !== this.nTris) throw new Error('Tag count does not match the triangle count');
    for (let t = 0; t < this.nTris; t++) if (tags[t] >= N_CLASSES) throw new Error('Unknown surface class ' + tags[t]);
    this.tags.set(tags);
  }

  // Per-class triangle counts and surface areas (mm2). Pass the world matrix to measure posed area.
  classStats(matrix = null) {
    const w = matrix ? this.worldData(matrix) : null;
    const count = new Array(N_CLASSES).fill(0), area = new Array(N_CLASSES).fill(0);
    for (let t = 0; t < this.nTris; t++) {
      const c = this.tags[t];
      count[c]++;
      area[c] += this.areas[t] * (w?.areaScale ? w.areaScale[t] : 1);
    }
    return SURFACE_CLASSES.map((sc) => ({ ...sc, triangles: count[sc.id], area_mm2: area[sc.id] }));
  }
}

export function buildSelectionMesh(positions, options) { return new SelectionMesh(positions, options); }

// ---------------------------------------------------------------- .supproj serialization
export const SUPPROJ_FORMAT = 'support-studio-project';
export const SUPPROJ_VERSION = 1;

export function rleEncodeTags(tags) {
  const runs = [];
  let i = 0;
  while (i < tags.length) {
    const v = tags[i];
    let j = i + 1;
    while (j < tags.length && tags[j] === v) j++;
    runs.push(v, j - i);
    i = j;
  }
  return runs;
}

export function rleDecodeTags(runs, nTris) {
  const out = new Uint8Array(nTris);
  let o = 0;
  for (let r = 0; r + 1 < runs.length; r += 2) {
    const v = runs[r], len = runs[r + 1];
    if (!Number.isInteger(len) || len <= 0 || o + len > nTris || !Number.isInteger(v) || v < 0 || v >= N_CLASSES) throw new Error('Bad tag data in project file');
    if (v) out.fill(v, o, o + len);
    o += len;
  }
  if (o !== nTris) throw new Error('Tag data does not match the triangle count');
  return out;
}

// meta: plain JSON data such as { printer, pose, layerHeight, objects: [{ name, role, triangles, base, user }] }.
// faceTags: Uint8Array for one mesh, or an array of Uint8Array (one per object, same order as meta.objects).
// Returns a compact JSON string.
export function exportSupproj(meta = {}, faceTags = null) {
  const m = JSON.parse(JSON.stringify(meta, (k, v) => (ArrayBuffer.isView(v) ? Array.from(v) : v)));
  const objects = Array.isArray(m.objects) ? m.objects : [];
  if (faceTags != null) {
    const list = faceTags instanceof Uint8Array ? [faceTags] : Array.from(faceTags);
    list.forEach((tags, i) => {
      if (!tags) return;
      if (!objects[i]) objects[i] = {};
      objects[i].triangles = tags.length;
      objects[i].tags = { encoding: 'rle', runs: rleEncodeTags(tags) };
    });
  }
  m.objects = objects;
  return JSON.stringify({ format: SUPPROJ_FORMAT, version: SUPPROJ_VERSION, classes: SURFACE_CLASSES.map((c) => c.key), ...m });
}

// Accepts a JSON string, UTF-8 bytes (Uint8Array / ArrayBuffer), or a parsed object.
// Returns { meta, objects, faceTags, version }; objects[i].tags and faceTags[i] are Uint8Array.
export function importSupproj(jsonOrBytes) {
  let doc;
  if (typeof jsonOrBytes === 'string') doc = JSON.parse(jsonOrBytes);
  else if (jsonOrBytes instanceof ArrayBuffer) doc = JSON.parse(new TextDecoder().decode(new Uint8Array(jsonOrBytes)));
  else if (ArrayBuffer.isView(jsonOrBytes)) doc = JSON.parse(new TextDecoder().decode(jsonOrBytes));
  else if (jsonOrBytes && typeof jsonOrBytes === 'object') doc = jsonOrBytes;
  else throw new Error('Not a project file');
  if (doc.format !== SUPPROJ_FORMAT) throw new Error('Not a Support Studio project file');
  if (!(doc.version <= SUPPROJ_VERSION)) throw new Error('This project file was saved by a newer version');
  const objects = (doc.objects || []).map((o) => {
    let tags;
    if (o.tags) {
      if (o.tags.encoding !== 'rle') throw new Error('Unknown tag encoding');
      tags = rleDecodeTags(o.tags.runs, o.triangles);
    } else tags = new Uint8Array(o.triangles || 0);
    return { ...o, tags };
  });
  const meta = { ...doc };
  delete meta.format; delete meta.version; delete meta.classes;
  meta.objects = objects.map(({ tags, ...rest }) => rest);
  return { meta, objects, faceTags: objects.map((o) => o.tags), version: doc.version };
}
