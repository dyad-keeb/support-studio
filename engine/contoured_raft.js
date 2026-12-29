import { createVec3Table, nextPow2 } from "./fast_hash.js";
// contoured_raft.js - Contoured, slimmer base rafts (Increment 3).
//
// Instead of one convex-hull slab per anchor cluster (3.0 mm margin around every root, filled across
// empty space), the raft footprint is the union of:
//   - a disk around every pillar root and direct-raft blade spine sample (root seat radius), and
//   - slim tie strips along the minimum spanning tree of each anchor cluster, so every root of a
//     cluster stays on one connected raft without filling the space between roots.
// The footprint is rasterized on a fine grid and meshed as a closed solid:
//   - bottom face: core cells at z = 0 (flat on the plate),
//   - top face: core dilated by the chamfer width, at z = thickness,
//   - side skirt: the ring between them, with height rising linearly with distance from the core,
//     giving the same outward 45-degree scraper lip as the legacy raft.
// Every face is built from shared grid corners with one consistent diagonal, so the solid is a
// closed 2-manifold with outward normals.

export const CONTOURED_RAFT_DEFAULTS = Object.freeze({
  raftSeatRadiusMm: 1.9,   // XY radius of raft around each root / blade sample center
  raftTieHalfWidthMm: 1.1, // half width of MST tie strips between roots of one cluster
  raftGridMm: 0.25,        // raster pitch
  raftMinIslandMm2: 1.5,   // drop stray components smaller than this with no anchor inside
});

function distPointSeg(px, py, ax, ay, bx, by) {
  const dx = bx - ax, dy = by - ay;
  const L2 = dx * dx + dy * dy;
  let t = L2 > 1e-12 ? ((px - ax) * dx + (py - ay) * dy) / L2 : 0;
  if (t < 0) t = 0; else if (t > 1) t = 1;
  return Math.hypot(px - ax - t * dx, py - ay - t * dy);
}

function mstEdges(pts) {
  const n = pts.length;
  const edges = [];
  if (n < 2) return edges;
  const inTree = new Uint8Array(n);
  const best = new Float64Array(n).fill(Infinity);
  const from = new Int32Array(n).fill(-1);
  best[0] = 0;
  for (let k = 0; k < n; k++) {
    let u = -1, bd = Infinity;
    for (let i = 0; i < n; i++) if (!inTree[i] && best[i] < bd) { bd = best[i]; u = i; }
    if (u < 0) break;
    inTree[u] = 1;
    if (from[u] >= 0) edges.push([from[u], u]);
    for (let v = 0; v < n; v++) {
      if (inTree[v]) continue;
      const d = Math.hypot(pts[u].x - pts[v].x, pts[u].y - pts[v].y);
      if (d < best[v]) { best[v] = d; from[v] = u; }
    }
  }
  return edges;
}

// anchors: [{x, y}], clusters: array of arrays of anchor indices (legacy clustering)
export function buildContouredRafts(anchors, clusters, opts, plateBounds) {
  const h = Math.max(0.1, Number(opts.raftGridMm ?? CONTOURED_RAFT_DEFAULTS.raftGridMm));
  const seatR = Math.max(1.2, Number(opts.raftSeatRadiusMm ?? CONTOURED_RAFT_DEFAULTS.raftSeatRadiusMm));
  const tieW = Math.max(0.6, Number(opts.raftTieHalfWidthMm ?? CONTOURED_RAFT_DEFAULTS.raftTieHalfWidthMm));
  const zTop = Number(opts.raftThicknessMm ?? 0.8);
  const flare = Math.max(0, Math.min(Number(opts.raftChamferMm ?? 0.8), zTop));
  const pb = plateBounds || { minX: -Infinity, maxX: Infinity, minY: -Infinity, maxY: Infinity };
  if (!anchors.length) return [];

  // Tie strips: MST within each legacy cluster.
  const ties = [];
  for (const cl of clusters) {
    const pts = cl.map((i) => anchors[i]);
    for (const [a, b] of mstEdges(pts)) ties.push([pts[a], pts[b]]);
  }

  const pad = seatR + flare + 2 * h;
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  for (const a of anchors) {
    if (a.x < minX) minX = a.x; if (a.x > maxX) maxX = a.x;
    if (a.y < minY) minY = a.y; if (a.y > maxY) maxY = a.y;
  }
  for (const strip of opts.raftFootStrips || []) {
    for (const a of strip) {
      if (a.x < minX) minX = a.x; if (a.x > maxX) maxX = a.x;
      if (a.y < minY) minY = a.y; if (a.y > maxY) maxY = a.y;
    }
  }
  minX -= pad; minY -= pad; maxX += pad; maxY += pad;
  const nx = Math.ceil((maxX - minX) / h) + 1; // cells
  const ny = Math.ceil((maxY - minY) / h) + 1;
  const phi = new Float32Array(nx * ny).fill(1e6); // signed distance to core footprint, cell centers

  const stampDisk = (cx, cy, r, extra) => {
    const R = r + extra;
    const i0 = Math.max(0, Math.floor((cx - R - minX) / h)), i1 = Math.min(nx - 1, Math.ceil((cx + R - minX) / h));
    const j0 = Math.max(0, Math.floor((cy - R - minY) / h)), j1 = Math.min(ny - 1, Math.ceil((cy + R - minY) / h));
    for (let j = j0; j <= j1; j++) {
      const y = minY + (j + 0.5) * h;
      for (let i = i0; i <= i1; i++) {
        const x = minX + (i + 0.5) * h;
        const d = Math.hypot(x - cx, y - cy) - r;
        const k = j * nx + i;
        if (d < phi[k]) phi[k] = d;
      }
    }
  };
  const stampSeg = (a, b, r, extra) => {
    const R = r + extra;
    const i0 = Math.max(0, Math.floor((Math.min(a.x, b.x) - R - minX) / h)), i1 = Math.min(nx - 1, Math.ceil((Math.max(a.x, b.x) + R - minX) / h));
    const j0 = Math.max(0, Math.floor((Math.min(a.y, b.y) - R - minY) / h)), j1 = Math.min(ny - 1, Math.ceil((Math.max(a.y, b.y) + R - minY) / h));
    for (let j = j0; j <= j1; j++) {
      const y = minY + (j + 0.5) * h;
      for (let i = i0; i <= i1; i++) {
        const x = minX + (i + 0.5) * h;
        const d = distPointSeg(x, y, a.x, a.y, b.x, b.y) - r;
        const k = j * nx + i;
        if (d < phi[k]) phi[k] = d;
      }
    }
  };
  for (const a of anchors) stampDisk(a.x, a.y, seatR, flare + h);
  for (const [a, b] of ties) stampSeg(a, b, tieW, flare + h);
  // Grounded blade feet: a continuous seat strip along the whole foot, even when spine
  // samples cluster at the ends and the end clusters are farther apart than the raft merge distance.
  for (const strip of opts.raftFootStrips || []) {
    for (let i = 1; i < strip.length; i++) stampSeg(strip[i - 1], strip[i], seatR, flare + h);
  }

  // Cell classes: 1 = core, 2 = skirt (top only), 0 = outside. Clip cell corners to plate (>= 0.2 mm inset).
  const cls = new Uint8Array(nx * ny);
  const inset = Math.max(0.25, 0.5 * h + 0.2);
  for (let j = 0; j < ny; j++) {
    const y = minY + (j + 0.5) * h;
    for (let i = 0; i < nx; i++) {
      const x = minX + (i + 0.5) * h;
      const k = j * nx + i;
      if (x < pb.minX + inset || x > pb.maxX - inset || y < pb.minY + inset || y > pb.maxY - inset) continue;
      if (phi[k] <= 0) cls[k] = 1;
      else if (phi[k] <= flare) cls[k] = 2;
    }
  }
  // Part-clearance trim: the raft (including its outward lip) must stay clear of low part geometry
  // (feet, bellies, walls that dip toward the plate). Any raft cell whose column between z = 0 and
  // z = thickness comes within raftPartClearMm of the part is removed, sampled so that every point
  // of the cell (corners included) keeps the clearance. Anchor seats are never removed: roots keep
  // their own clearance, so cells within a small radius of an anchor are always left in place.
  if (typeof opts.raftClearanceAt === "function") {
    const clearMm = Number(opts.raftPartClearMm ?? 0.55);
    const seatKeepR = Number(opts.raftSeatKeepMm ?? 0.0);
    const corner = 0.5 * h * Math.SQRT2;
    const blocked = new Uint8Array(nx * ny);
    const needClear = clearMm + corner;
    for (let j = 0; j < ny; j++) {
      const y = minY + (j + 0.5) * h;
      for (let i = 0; i < nx; i++) {
        const k = j * nx + i;
        if (cls[k] === 0) continue;
        if (opts.raftClearanceAt(minX + (i + 0.5) * h, y, needClear) < needClear) blocked[k] = 1;
      }
    }
    const seat = new Uint8Array(nx * ny);
    for (const a of anchors) {
      const i0 = Math.max(0, Math.floor((a.x - seatKeepR - minX) / h)), i1 = Math.min(nx - 1, Math.ceil((a.x + seatKeepR - minX) / h));
      const j0 = Math.max(0, Math.floor((a.y - seatKeepR - minY) / h)), j1 = Math.min(ny - 1, Math.ceil((a.y + seatKeepR - minY) / h));
      for (let j = j0; j <= j1; j++) for (let i = i0; i <= i1; i++) {
        const x = minX + (i + 0.5) * h, y = minY + (j + 0.5) * h;
        if (Math.hypot(x - a.x, y - a.y) <= seatKeepR + corner) seat[j * nx + i] = 1;
      }
    }
    for (let k = 0; k < nx * ny; k++) if (blocked[k] && !seat[k]) cls[k] = 0;

    // Rebuild the core from what is left: trimmed skirt cells that lost their core become outside,
    // and remaining core cells next to the cut get a fresh lip where the clearance allows it.
    const core = new Uint8Array(nx * ny);
    for (let k = 0; k < nx * ny; k++) if (cls[k] === 1 && !blocked[k]) core[k] = 1;
    // seats that were trimmed skirt cells cannot happen (seats are around anchors, inside the core),
    // but keep any seat cell as core so the anchor always stands on full-thickness raft.
    for (let k = 0; k < nx * ny; k++) if (seat[k] && cls[k] !== 0) core[k] = 1;
    // distance (in cells) from each cell to the nearest core cell, limited to the lip width
    const INF = 1e9;
    const dist = new Float64Array(nx * ny).fill(INF);
    const R = Math.ceil(flare / h) + 2;
    for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) {
      if (!core[j * nx + i]) continue;
      for (let dj = -R; dj <= R; dj++) for (let di = -R; di <= R; di++) {
        const ci = i + di, cj = j + dj;
        if (ci < 0 || cj < 0 || ci >= nx || cj >= ny) continue;
        const d = Math.hypot(di, dj) * h;
        const k = cj * nx + ci;
        if (d < dist[k]) dist[k] = d;
      }
    }
    const inset2 = 0.25;
    for (let j = 0; j < ny; j++) {
      const y = minY + (j + 0.5) * h;
      for (let i = 0; i < nx; i++) {
        const x = minX + (i + 0.5) * h;
        const k = j * nx + i;
        if (core[k]) { cls[k] = 1; phi[k] = Math.min(phi[k], -0.5 * h); continue; }
        const inPlate = !(x < pb.minX + inset2 || x > pb.maxX - inset2 || y < pb.minY + inset2 || y > pb.maxY - inset2);
        if (inPlate && dist[k] <= flare && !blocked[k]) { cls[k] = 2; phi[k] = dist[k]; }
        else cls[k] = 0;
      }
    }
    // flood from anchor cells through remaining top cells; drop unreachable remnants
    const reach = new Uint8Array(nx * ny);
    const st = [];
    for (const a of anchors) {
      const i = Math.floor((a.x - minX) / h), j = Math.floor((a.y - minY) / h);
      if (i < 0 || j < 0 || i >= nx || j >= ny) continue;
      const k = j * nx + i;
      if (cls[k] !== 0 && !reach[k]) { reach[k] = 1; st.push(k); }
    }
    while (st.length) {
      const c = st.pop();
      const ci = c % nx, cj = (c - ci) / nx;
      const nb = [];
      if (ci > 0) nb.push(c - 1);
      if (ci < nx - 1) nb.push(c + 1);
      if (cj > 0) nb.push(c - nx);
      if (cj < ny - 1) nb.push(c + nx);
      for (const q of nb) if (cls[q] !== 0 && !reach[q]) { reach[q] = 1; st.push(q); }
    }
    for (let k = 0; k < nx * ny; k++) if (!reach[k]) cls[k] = 0;
  }
  // Guarantee the chamfer ring separates core from outside: flare must exceed the cell diagonal.
  // (h <= 0.3 and flare 0.8 by default; if a caller sets a tiny chamfer, keep a vertical wall.)
  const sloped = flare >= h * Math.SQRT2 * 1.05;

  // Connected components over top cells (4-connectivity).
  const comp = new Int32Array(nx * ny).fill(-1);
  const comps = [];
  const stack = [];
  for (let s = 0; s < nx * ny; s++) {
    if (cls[s] === 0 || comp[s] >= 0) continue;
    const id = comps.length;
    const cells = [];
    comp[s] = id; stack.push(s);
    while (stack.length) {
      const c = stack.pop();
      cells.push(c);
      const ci = c % nx, cj = (c - ci) / nx;
      const nb = [];
      if (ci > 0) nb.push(c - 1);
      if (ci < nx - 1) nb.push(c + 1);
      if (cj > 0) nb.push(c - nx);
      if (cj < ny - 1) nb.push(c + nx);
      for (const q of nb) if (cls[q] !== 0 && comp[q] < 0) { comp[q] = id; stack.push(q); }
    }
    comps.push(cells);
  }

  const nodeNX = nx + 1;
  const nodeX = (i) => minX + i * h;
  const nodeY = (j) => minY + j * h;
  const rafts = [];
  const minIsland = Number(opts.raftMinIslandMm2 ?? CONTOURED_RAFT_DEFAULTS.raftMinIslandMm2);

  for (let id = 0; id < comps.length; id++) {
    const cells = comps[id];
    let coreCells = 0;
    for (const c of cells) if (cls[c] === 1) coreCells++;
    if (coreCells === 0) continue;
    const coreArea = coreCells * h * h;
    // anchors inside this component
    const inside = [];
    for (let ai = 0; ai < anchors.length; ai++) {
      const a = anchors[ai];
      const i = Math.floor((a.x - minX) / h), j = Math.floor((a.y - minY) / h);
      if (i >= 0 && j >= 0 && i < nx && j < ny && comp[j * nx + i] === id) inside.push(ai);
    }
    if (inside.length === 0 && coreArea < minIsland) continue;

    // Node heights for the skirt.
    const nodeZ = new Map();
    const touch = (ni, nj) => {
      let core = false, outside = false, top = false;
      for (let dj = -1; dj <= 0; dj++) for (let di = -1; di <= 0; di++) {
        const ci = ni + di, cj = nj + dj;
        const c = (ci < 0 || cj < 0 || ci >= nx || cj >= ny) ? 0 : cls[cj * nx + ci];
        if (c === 1) core = true; else if (c === 2) top = true; else outside = true;
      }
      return { core, outside, top };
    };
    const getNodeZ = (ni, nj) => {
      const key = nj * nodeNX + ni;
      let z = nodeZ.get(key);
      if (z !== undefined) return z;
      const t = touch(ni, nj);
      if (!sloped) z = zTop;
      else if (t.core) z = 0;
      else if (t.outside) z = zTop;
      else {
        // bilinear-free: distance from node to core footprint approximated by min cell phi around node
        let best = Infinity;
        for (let dj = -1; dj <= 0; dj++) for (let di = -1; di <= 0; di++) {
          const ci = ni + di, cj = nj + dj;
          if (ci < 0 || cj < 0 || ci >= nx || cj >= ny) continue;
          const v = phi[cj * nx + ci];
          if (v < best) best = v;
        }
        // cell-center phi is within ~0.71 h of the node distance; shift by half a cell diagonal
        const dNode = best + 0.5 * h * Math.SQRT2 * 0.5;
        z = Math.max(0, Math.min(1, dNode / flare)) * zTop;
      }
      nodeZ.set(key, z);
      return z;
    };

    const tris = [];
    const P = (ni, nj, z) => [nodeX(ni), nodeY(nj), z];
    const tri = (a, b, c) => { tris.push(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]); };
    let topArea = 0;
    for (const c of cells) {
      const ci = c % nx, cj = (c - ci) / nx;
      // corners: A=(ci,cj) B=(ci+1,cj) C=(ci+1,cj+1) D=(ci,cj+1)
      // top (+Z): CCW from above
      tri(P(ci, cj, zTop), P(ci + 1, cj, zTop), P(ci + 1, cj + 1, zTop));
      tri(P(ci, cj, zTop), P(ci + 1, cj + 1, zTop), P(ci, cj + 1, zTop));
      topArea += h * h;
      if (cls[c] === 1) {
        // bottom (-Z)
        tri(P(ci, cj, 0), P(ci + 1, cj + 1, 0), P(ci + 1, cj, 0));
        tri(P(ci, cj, 0), P(ci, cj + 1, 0), P(ci + 1, cj + 1, 0));
      } else {
        // skirt: same XY footprint as this top cell, heights from node distance
        const zA = getNodeZ(ci, cj), zB = getNodeZ(ci + 1, cj), zC = getNodeZ(ci + 1, cj + 1), zD = getNodeZ(ci, cj + 1);
        tri(P(ci, cj, zA), P(ci + 1, cj + 1, zC), P(ci + 1, cj, zB));
        tri(P(ci, cj, zA), P(ci, cj + 1, zD), P(ci + 1, cj + 1, zC));
      }
      // vertical walls on exposed sides
      const side = (nci, ncj, e0, e1) => {
        const out = nci < 0 || ncj < 0 || nci >= nx || ncj >= ny || cls[ncj * nx + nci] === 0;
        if (!out) return;
        const topOnly = cls[c] === 2;
        // Skirt outer edges normally reach zTop at both ends (no wall). Where a lip was trimmed for
        // part clearance, or a skirt node touches the core, an end can sit below zTop; close that
        // side with a wall from the sloped bottom edge up to zTop.
        const zb0 = topOnly ? (sloped ? getNodeZ(e0[0], e0[1]) : zTop) : 0;
        const zb1 = topOnly ? (sloped ? getNodeZ(e1[0], e1[1]) : zTop) : 0;
        if (zb0 >= zTop - 1e-6 && zb1 >= zTop - 1e-6) return;
        // e0 -> e1 ordered so the wall faces outward
        const a0 = P(e0[0], e0[1], zb0), a1 = P(e1[0], e1[1], zb1);
        const b1 = P(e1[0], e1[1], zTop), b0 = P(e0[0], e0[1], zTop);
        if (zb1 < zTop - 1e-6) tri(a0, a1, b1);
        if (zb0 < zTop - 1e-6) tri(a0, b1, b0);
      };
      // left (x-): outward -x, edge from (ci,cj+1) to (ci,cj)
      side(ci - 1, cj, [ci, cj + 1], [ci, cj]);
      // right (x+): edge from (ci+1,cj) to (ci+1,cj+1)
      side(ci + 1, cj, [ci + 1, cj], [ci + 1, cj + 1]);
      // bottom (y-): edge from (ci,cj) to (ci+1,cj)
      side(ci, cj - 1, [ci, cj], [ci + 1, cj]);
      // top (y+): edge from (ci+1,cj+1) to (ci,cj+1)
      side(ci, cj + 1, [ci + 1, cj + 1], [ci, cj + 1]);
    }

    // Bottom outline loops (outer loop first) for hull consumers and tests.
    const loops = traceLoops(cells, cls, comp, id, nx, ny, nodeX, nodeY);
    const hull = loops.length ? loops[0] : [];
    // Drop zero-thickness flaps: a skirt triangle lying flat at zTop coincides with the top face
    // above it with opposite winding. Removing both leaves the neighbouring faces closed.
    const cleaned = dropCoincidentPairs(tris);
    tris.length = 0;
    for (let t = 0; t < cleaned.length; t++) tris.push(cleaned[t]);

    let volume = 0;
    for (let t = 0; t < tris.length; t += 9) {
      const ax = tris[t], ay = tris[t + 1], az = tris[t + 2];
      const bx = tris[t + 3], by = tris[t + 4], bz = tris[t + 5];
      const cx = tris[t + 6], cy = tris[t + 7], cz = tris[t + 8];
      volume += (ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx)) / 6;
    }
    rafts.push({
      id: rafts.length,
      hull,
      loops,
      zBot: 0,
      zTop,
      chamferMm: flare,
      areaMm2: Number(coreArea.toFixed(2)),
      topAreaMm2: Number(topArea.toFixed(2)),
      volumeMm3: Number(volume.toFixed(2)),
      anchorCount: inside.length,
      anchorIdx: inside,
      contoured: true,
      positions: Float32Array.from(tris),
    });
  }
  return rafts;
}

// Trace directed boundary edges of the core cells of one component (core on the left).
function traceLoops(cells, cls, comp, id, nx, ny, nodeX, nodeY) {
  const isCore = (i, j) => i >= 0 && j >= 0 && i < nx && j < ny && cls[j * nx + i] === 1 && comp[j * nx + i] === id;
  const nodeNX = nx + 1;
  const next = new Map(); // start node key -> list of end node keys
  const addEdge = (a, b) => { const k = a[1] * nodeNX + a[0]; if (!next.has(k)) next.set(k, []); next.get(k).push(b[1] * nodeNX + b[0]); };
  for (const c of cells) {
    if (cls[c] !== 1) continue;
    const i = c % nx, j = (c - i) / nx;
    if (!isCore(i, j - 1)) addEdge([i, j], [i + 1, j]);
    if (!isCore(i + 1, j)) addEdge([i + 1, j], [i + 1, j + 1]);
    if (!isCore(i, j + 1)) addEdge([i + 1, j + 1], [i, j + 1]);
    if (!isCore(i - 1, j)) addEdge([i, j + 1], [i, j]);
  }
  const loops = [];
  for (const [start] of next) {
    while (next.get(start) && next.get(start).length) {
      const loop = [];
      let cur = start;
      let guard = 0;
      while (guard++ < 1e7) {
        const outs = next.get(cur);
        if (!outs || !outs.length) break;
        loop.push(cur);
        const nxk = outs.pop();
        cur = nxk;
        if (cur === start) break;
      }
      if (loop.length >= 3) {
        // drop collinear points
        const pts = loop.map((k) => [nodeX(k % nodeNX), nodeY(Math.floor(k / nodeNX))]);
        const simp = [];
        for (let k = 0; k < pts.length; k++) {
          const p = pts[(k - 1 + pts.length) % pts.length], q = pts[k], r = pts[(k + 1) % pts.length];
          const cross = (q[0] - p[0]) * (r[1] - q[1]) - (q[1] - p[1]) * (r[0] - q[0]);
          if (Math.abs(cross) > 1e-9) simp.push(q);
        }
        let area = 0;
        for (let k = 0; k < simp.length; k++) { const q = simp[k], r = simp[(k + 1) % simp.length]; area += q[0] * r[1] - r[0] * q[1]; }
        loops.push({ pts: simp, area: area * 0.5 });
      }
    }
  }
  loops.sort((a, b) => b.area - a.area);
  return loops.map((l) => l.pts);
}

function dropCoincidentPairs(tris) {
  const nTris = Math.floor(tris.length / 9);
  if (nTris === 0) return [];
  const qScale = 10000;
  const vTab = createVec3Table(Math.max(64, Math.floor(nTris * 0.6)));
  const cap = nextPow2(Math.max(64, Math.ceil(nTris * 2.2)));
  const mask = cap - 1;
  const hA = new Int32Array(cap);
  const hB = new Int32Array(cap);
  const hC = new Int32Array(cap);
  const hCnt = new Int32Array(cap);
  const hFirst = new Int32Array(cap);
  const hSecond = new Int32Array(cap);
  const drop = new Uint8Array(nTris);
  for (let ti = 0; ti < nTris; ti++) {
    const t = ti * 9;
    let a = vTab.getOrAdd(Math.round(tris[t] * qScale), Math.round(tris[t + 1] * qScale), Math.round(tris[t + 2] * qScale));
    let b = vTab.getOrAdd(Math.round(tris[t + 3] * qScale), Math.round(tris[t + 4] * qScale), Math.round(tris[t + 5] * qScale));
    let c = vTab.getOrAdd(Math.round(tris[t + 6] * qScale), Math.round(tris[t + 7] * qScale), Math.round(tris[t + 8] * qScale));
    if (a > b) { const tmp = a; a = b; b = tmp; }
    if (b > c) { const tmp = b; b = c; c = tmp; }
    if (a > b) { const tmp = a; a = b; b = tmp; }
    let s = (Math.imul(a, 73856093) ^ Math.imul(b, 19349663) ^ Math.imul(c, 83492791)) & mask;
    while (true) {
      if (hCnt[s] === 0) {
        hA[s] = a; hB[s] = b; hC[s] = c;
        hCnt[s] = 1;
        hFirst[s] = ti;
        break;
      }
      if (hA[s] === a && hB[s] === b && hC[s] === c) {
        const cnt = ++hCnt[s];
        if (cnt === 2) hSecond[s] = ti;
        break;
      }
      s = (s + 1) & mask;
    }
  }
  for (let s = 0; s < cap; s++) {
    if (hCnt[s] === 2) { drop[hFirst[s]] = 1; drop[hSecond[s]] = 1; }
  }
  const out = [];
  for (let ti = 0; ti < nTris; ti++) {
    if (drop[ti]) continue;
    const t = ti * 9;
    for (let q = 0; q < 9; q++) out.push(tris[t + q]);
  }
  return out;
}
