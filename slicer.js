// slicer.js - fast typed-array STL reader, binary STL writer, and 2D layer slicer.
// Pure ES module, no DOM and no Three.js, so it runs the same on the main thread, in a Web Worker, in Node, and
// can be swapped for a WASM build later: keep the sliceMesh(positions, options) signature and the result shape.
//
// Coordinates: printer frame, Z up, mm. positions is a flat Float32Array/Float64Array of triangle vertices
// [x0,y0,z0, x1,y1,z1, x2,y2,z2, ...] (9 numbers per triangle), already in plate coordinates.

export function parseSTL(buffer) {
  const bytes = buffer instanceof Uint8Array ? buffer : new Uint8Array(buffer);
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  if (bytes.byteLength >= 84) {
    const n = dv.getUint32(80, true);
    if (84 + n * 50 === bytes.byteLength) {
      const pos = new Float32Array(n * 9);
      let o = 84;
      for (let i = 0; i < n; i++, o += 50) {
        const b = i * 9;
        for (let k = 0; k < 9; k++) pos[b + k] = dv.getFloat32(o + 12 + k * 4, true);
      }
      return { positions: pos, triangles: n, format: 'binary' };
    }
  }
  // ASCII
  const text = new TextDecoder().decode(bytes);
  if (!/^\s*solid/i.test(text) || !/facet/i.test(text)) throw new Error('Not an STL file');
  const vals = [];
  const re = /vertex\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)/gi;
  let m;
  while ((m = re.exec(text))) vals.push(parseFloat(m[1]), parseFloat(m[2]), parseFloat(m[3]));
  const n = Math.floor(vals.length / 9);
  return { positions: new Float32Array(vals.slice(0, n * 9)), triangles: n, format: 'ascii' };
}

export function writeBinarySTL(positions, header = 'Support Studio export') {
  const n = Math.floor(positions.length / 9);
  const buf = new ArrayBuffer(84 + n * 50);
  const bytes = new Uint8Array(buf);
  const dv = new DataView(buf);
  for (let i = 0; i < Math.min(80, header.length); i++) bytes[i] = header.charCodeAt(i) & 0x7f;
  dv.setUint32(80, n, true);
  let o = 84;
  for (let t = 0; t < n; t++, o += 50) {
    const b = t * 9;
    const ax = positions[b], ay = positions[b + 1], az = positions[b + 2];
    const ux = positions[b + 3] - ax, uy = positions[b + 4] - ay, uz = positions[b + 5] - az;
    const vx = positions[b + 6] - ax, vy = positions[b + 7] - ay, vz = positions[b + 8] - az;
    let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const len = Math.hypot(nx, ny, nz) || 1;
    nx /= len; ny /= len; nz /= len;
    dv.setFloat32(o, nx, true); dv.setFloat32(o + 4, ny, true); dv.setFloat32(o + 8, nz, true);
    for (let k = 0; k < 9; k++) dv.setFloat32(o + 12 + k * 4, positions[b + k], true);
    dv.setUint16(o + 48, 0, true);
  }
  return buf;
}

export function boundsOf(positions) {
  const mn = [Infinity, Infinity, Infinity], mx = [-Infinity, -Infinity, -Infinity];
  for (let i = 0; i < positions.length; i += 3) {
    for (let k = 0; k < 3; k++) {
      const v = positions[i + k];
      if (v < mn[k]) mn[k] = v;
      if (v > mx[k]) mx[k] = v;
    }
  }
  return { min: mn, max: mx };
}

// Slice planes sit at the middle of each layer: z_i = zBase + (i + 0.5) * layerHeight.
export function sliceMesh(positions, options = {}) {
  const t0 = now();
  const layerHeight = options.layerHeight || 0.05;
  const overhangAngle = options.overhangAngleDeg ?? 45; // measured from vertical
  const grid = options.gridMm || 0.15;
  const wantSegments = options.segments !== false;
  const nt = Math.floor(positions.length / 9);
  const bb = boundsOf(positions);
  const zBase = options.zBase ?? Math.min(0, bb.min[2]);
  const zTop = bb.max[2];
  const nLayers = Math.max(0, Math.ceil((zTop - zBase) / layerHeight - 1e-9));
  const planeZ = (i) => zBase + (i + 0.5) * layerHeight;

  // ---- bucket triangles by the layers whose plane they cross
  const counts = new Int32Array(nLayers + 1);
  const triLayerRange = new Int32Array(nt * 2);
  for (let t = 0; t < nt; t++) {
    const b = t * 9;
    const z0 = positions[b + 2], z1 = positions[b + 5], z2 = positions[b + 8];
    const lo = Math.min(z0, z1, z2), hi = Math.max(z0, z1, z2);
    // plane i crosses if lo <= planeZ(i) < hi  (half-open avoids double counting shared vertices)
    let i0 = Math.ceil((lo - zBase) / layerHeight - 0.5 - 1e-9);
    let i1 = Math.ceil((hi - zBase) / layerHeight - 0.5 - 1e-9) - 1;
    if (i0 < 0) i0 = 0;
    if (i1 > nLayers - 1) i1 = nLayers - 1;
    triLayerRange[t * 2] = i0; triLayerRange[t * 2 + 1] = i1;
    if (i1 >= i0) { counts[i0]++; counts[i1 + 1]--; }
  }
  const starts = new Int32Array(nLayers + 1);
  let run = 0;
  for (let i = 0; i < nLayers; i++) { run += counts[i]; starts[i] = run - (counts[i] + 0) + 0; }
  // prefix of counts
  const layerCount = new Int32Array(nLayers);
  run = 0;
  for (let i = 0; i < nLayers; i++) { run += counts[i]; layerCount[i] = run; starts[i] = 0; }
  let acc = 0;
  for (let i = 0; i < nLayers; i++) { starts[i] = acc; acc += layerCount[i]; }
  starts[nLayers] = acc;
  const cursor = starts.slice(0, nLayers);
  const bucket = new Int32Array(acc);
  for (let t = 0; t < nt; t++) {
    const i0 = triLayerRange[t * 2], i1 = triLayerRange[t * 2 + 1];
    for (let i = i0; i <= i1; i++) bucket[cursor[i]++] = t;
  }
  const tBucket = now();

  // ---- raster grid covering the XY bounds
  const pad = 2;
  const gx0 = bb.min[0] - pad * grid, gy0 = bb.min[1] - pad * grid;
  const gw = Math.max(1, Math.ceil((bb.max[0] - bb.min[0]) / grid) + 2 * pad);
  const gh = Math.max(1, Math.ceil((bb.max[1] - bb.min[1]) / grid) + 2 * pad);
  const cover = new Int32Array(gw * gh);   // winding coverage count
  const diff = new Int32Array(gw * (gh + 1));
  let prevMask = new Uint8Array(gw * gh);
  let curMask = new Uint8Array(gw * gh);
  let runCap = 4096;
  let runRow = new Int32Array(runCap), runA = new Int32Array(runCap), runB = new Int32Array(runCap), parent = new Int32Array(runCap), runSup = new Uint8Array(runCap);
  let compId = new Int32Array(runCap), compSize = new Float64Array(runCap), compSx = new Float64Array(runCap), compSy = new Float64Array(runCap), compSup = new Uint8Array(runCap);
  function growRuns() {
    runCap *= 2;
    const g = (old, T) => { const n = new T(runCap); n.set(old); return n; };
    runRow = g(runRow, Int32Array); runA = g(runA, Int32Array); runB = g(runB, Int32Array); parent = g(parent, Int32Array); runSup = g(runSup, Uint8Array);
    compId = g(compId, Int32Array); compSize = g(compSize, Float64Array); compSx = g(compSx, Float64Array); compSy = g(compSy, Float64Array); compSup = g(compSup, Uint8Array);
  }

  const area = new Float32Array(nLayers);
  const islands = new Int32Array(nLayers);      // regions in this layer not supported by the layer below
  const regions = new Int32Array(nLayers);      // connected filled regions in this layer
  const segCount = new Int32Array(nLayers);
  const segOffsets = new Int32Array(nLayers + 1);
  const segChunks = wantSegments ? new Array(nLayers) : null;
  const islandList = [];                         // { layer, z, x, y, area }

  // segment scratch
  let segBuf = new Float32Array(1024);
  // scanline crossings scratch: x and winding
  let crossX = new Float64Array(4096), crossW = new Int8Array(4096);
  let rowStart = new Int32Array(gh + 2); const rowCursor = new Int32Array(gh + 2);
  let order = new Int32Array(1024), active = new Int32Array(1024);
  let segTmp0 = new Int32Array(1024), segTmp1 = new Int32Array(1024);

  for (let li = 0; li < nLayers; li++) {
    const z = planeZ(li);
    const s0 = starts[li], s1 = starts[li + 1];
    let ns = 0;
    if (segBuf.length < (s1 - s0) * 4) segBuf = new Float32Array((s1 - s0) * 8);
    for (let k = s0; k < s1; k++) {
      const b = bucket[k] * 9;
      const ax = positions[b], ay = positions[b + 1], az = positions[b + 2];
      const bx = positions[b + 3], by = positions[b + 4], bz = positions[b + 5];
      const cx = positions[b + 6], cy = positions[b + 7], cz = positions[b + 8];
      const aUp = az >= z, bUp = bz >= z, cUp = cz >= z;
      const cnt = (aUp ? 1 : 0) + (bUp ? 1 : 0) + (cUp ? 1 : 0);
      if (cnt === 0 || cnt === 3) continue;
      // the lone vertex on one side
      let px, py, pz, qx, qy, qz, rx, ry, rz;
      if (cnt === 1) {
        if (aUp) { px = ax; py = ay; pz = az; qx = bx; qy = by; qz = bz; rx = cx; ry = cy; rz = cz; }
        else if (bUp) { px = bx; py = by; pz = bz; qx = cx; qy = cy; qz = cz; rx = ax; ry = ay; rz = az; }
        else { px = cx; py = cy; pz = cz; qx = ax; qy = ay; qz = az; rx = bx; ry = by; rz = bz; }
      } else {
        if (!aUp) { px = ax; py = ay; pz = az; qx = bx; qy = by; qz = bz; rx = cx; ry = cy; rz = cz; }
        else if (!bUp) { px = bx; py = by; pz = bz; qx = cx; qy = cy; qz = cz; rx = ax; ry = ay; rz = az; }
        else { px = cx; py = cy; pz = cz; qx = ax; qy = ay; qz = az; rx = bx; ry = by; rz = bz; }
      }
      const tq = (z - pz) / (qz - pz), tr = (z - pz) / (rz - pz);
      const x1 = px + (qx - px) * tq, y1 = py + (qy - py) * tq;
      const x2 = px + (rx - px) * tr, y2 = py + (ry - py) * tr;
      // orient so the inside is on the left: direction = z_hat x outward normal, projected
      const ux = bx - ax, uy = by - ay, uz = bz - az, vx = cx - ax, vy = cy - ay, vz = cz - az;
      const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz;
      // desired direction (-ny, nx); check (x2-x1, y2-y1)
      const dx = x2 - x1, dy = y2 - y1;
      const o = ns * 4;
      if (dx * -ny + dy * nx >= 0) { segBuf[o] = x1; segBuf[o + 1] = y1; segBuf[o + 2] = x2; segBuf[o + 3] = y2; }
      else { segBuf[o] = x2; segBuf[o + 1] = y2; segBuf[o + 2] = x1; segBuf[o + 3] = y1; }
      ns++;
    }
    segCount[li] = ns;
    segOffsets[li + 1] = segOffsets[li] + ns;
    // signed area (shoelace over oriented segments)
    let a2 = 0;
    for (let s = 0; s < ns; s++) { const o = s * 4; a2 += segBuf[o] * segBuf[o + 3] - segBuf[o + 2] * segBuf[o + 1]; }
    area[li] = Math.abs(a2) / 2;
    if (wantSegments) segChunks[li] = segBuf.slice(0, ns * 4);

    // ---- rasterize with nonzero winding, scanline through pixel centers.
    // Segments are bucketed by the first scanline row they cross, then swept with an active list.
    curMask.fill(0);
    if (ns > 0) {
      if (crossX.length < ns * 2) { crossX = new Float64Array(ns * 4); crossW = new Int8Array(ns * 4); }
      if (rowStart.length < gh + 2) { rowStart = new Int32Array(gh + 2); }
      if (order.length < ns) { order = new Int32Array(ns); active = new Int32Array(ns); }
      const segRow0 = segTmp0.length < ns ? (segTmp0 = new Int32Array(ns * 2), segTmp1 = new Int32Array(ns * 2), segTmp0) : segTmp0;
      rowStart.fill(0, 0, gh + 2);
      let rmin = gh, rmax = -1;
      for (let s = 0; s < ns; s++) {
        const o = s * 4;
        const ya = (segBuf[o + 1] - gy0) / grid - 0.5, yb = (segBuf[o + 3] - gy0) / grid - 0.5;
        let a0 = Math.ceil(Math.min(ya, yb)), a1 = Math.floor(Math.max(ya, yb));
        if (a0 < 0) a0 = 0;
        if (a1 > gh - 1) a1 = gh - 1;
        segRow0[s] = a0; segTmp1[s] = a1;
        if (a1 >= a0) { rowStart[a0 + 1]++; if (a0 < rmin) rmin = a0; if (a1 > rmax) rmax = a1; }
      }
      for (let r = 0; r < gh + 1; r++) rowStart[r + 1] += rowStart[r];
      const fill = rowCursor; 
      for (let r = 0; r <= gh; r++) rowCursor[r] = rowStart[r];
      for (let s = 0; s < ns; s++) if (segTmp1[s] >= segRow0[s]) order[rowCursor[segRow0[s]]++] = s;
      let nActive = 0;
      for (let r = rmin; r <= rmax; r++) {
        for (let k = rowStart[r]; k < rowStart[r + 1]; k++) active[nActive++] = order[k];
        const yc = gy0 + (r + 0.5) * grid;
        let nc = 0, keep = 0;
        for (let ai = 0; ai < nActive; ai++) {
          const s = active[ai];
          if (segTmp1[s] < r) continue;
          active[keep++] = s;
          const o = s * 4;
          const y1 = segBuf[o + 1], y2 = segBuf[o + 3];
          let w;
          if (y1 <= yc && y2 > yc) w = 1; else if (y2 <= yc && y1 > yc) w = -1; else continue;
          const x1 = segBuf[o], x2 = segBuf[o + 2];
          const xc = x1 + (x2 - x1) * (yc - y1) / (y2 - y1);
          let j = nc++;
          while (j > 0 && crossX[j - 1] > xc) { crossX[j] = crossX[j - 1]; crossW[j] = crossW[j - 1]; j--; }
          crossX[j] = xc; crossW[j] = w;
        }
        nActive = keep;
        let wind = 0;
        const rowBase = r * gw;
        for (let c = 0; c < nc; c++) {
          const before = wind;
          wind += crossW[c];
          if (before === 0 && wind !== 0) {
            let e = c + 1, w2 = wind;
            while (e < nc && w2 !== 0) { w2 += crossW[e]; e++; }
            const xs = (crossX[c] - gx0) / grid - 0.5, xe = (crossX[e - 1] - gx0) / grid - 0.5;
            let c0 = Math.max(0, Math.ceil(xs + 1e-9)), c1 = Math.min(gw - 1, Math.ceil(xe - 1e-9) - 1);
            for (let cc = c0; cc <= c1; cc++) curMask[rowBase + cc] = 1;
            c = e - 1;
            wind = w2;
          }
        }
      }
    }

    // ---- connected components by horizontal runs + union-find (4-connected), island test against previous layer
    let nruns = 0;
    for (let r = 0; r < gh; r++) {
      const rb = r * gw;
      let c = 0;
      while (c < gw) {
        if (!curMask[rb + c]) { c++; continue; }
        const c0 = c;
        while (c < gw && curMask[rb + c]) c++;
        if (nruns === runRow.length) growRuns();
        runRow[nruns] = r; runA[nruns] = c0; runB[nruns] = c - 1; parent[nruns] = nruns; runSup[nruns] = 0;
        nruns++;
      }
    }
    const find = (x) => { while (parent[x] !== x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; };
    // link runs on consecutive rows that overlap
    const rowFirst = new Int32Array(gh + 1).fill(-1);
    for (let j = 0; j < nruns; j++) if (rowFirst[runRow[j]] < 0) rowFirst[runRow[j]] = j;
    rowFirst[gh] = nruns;
    for (let r = 1; r < gh; r++) {
      if (rowFirst[r] < 0) continue;
      let rp = r - 1;
      while (rp >= 0 && rowFirst[rp] < 0) rp--;
      if (rp !== r - 1) continue;
      let jEnd = r + 1; while (rowFirst[jEnd] < 0 && jEnd < gh) jEnd++;
      const jStop = rowFirst[jEnd] < 0 ? nruns : rowFirst[jEnd];
      let pEnd = r; while (rowFirst[pEnd] < 0 && pEnd < gh) pEnd++;
      const pStop = rowFirst[pEnd] < 0 ? nruns : rowFirst[pEnd];
      let p = rowFirst[rp];
      for (let j = rowFirst[r]; j < jStop; j++) {
        while (p < pStop && runB[p] < runA[j]) p++;
        let q = p;
        while (q < pStop && runA[q] <= runB[j]) { const r1 = find(q), r2 = find(j); if (r1 !== r2) parent[r1] = r2; q++; }
      }
    }
    // support: run overlaps previous layer mask dilated by 1 pixel
    for (let j = 0; j < nruns; j++) {
      const r = runRow[j];
      let sup = 0;
      for (let rr = Math.max(0, r - 1); rr <= Math.min(gh - 1, r + 1) && !sup; rr++) {
        const rb = rr * gw;
        const a = Math.max(0, runA[j] - 1), b = Math.min(gw - 1, runB[j] + 1);
        for (let c = a; c <= b; c++) if (prevMask[rb + c]) { sup = 1; break; }
      }
      if (sup) runSup[j] = 1;
    }
    // gather per component
    let nreg = 0, nisl = 0;
    for (let j = 0; j < nruns; j++) {
      const root = find(j);
      if (root === j) { nreg++; compSize[j] = 0; compSx[j] = 0; compSy[j] = 0; compSup[j] = 0; }
    }
    for (let j = 0; j < nruns; j++) {
      const id = find(j);
      const len = runB[j] - runA[j] + 1;
      compSize[id] += len; compSx[id] += len * (runA[j] + runB[j]) / 2; compSy[id] += len * runRow[j];
      if (runSup[j]) compSup[id] = 1;
    }
    for (let id = 0; id < nruns; id++) {
      if (find(id) !== id || compSup[id]) continue;
      nisl++;
      const size = compSize[id];
      islandList.push({ layer: li, z: +(zBase + li * layerHeight).toFixed(4), x: +(gx0 + (compSx[id] / size + 0.5) * grid).toFixed(2), y: +(gy0 + (compSy[id] / size + 0.5) * grid).toFixed(2), area_mm2: +(size * grid * grid).toFixed(3), on_plate: li === 0 });
    }
    regions[li] = nreg;
    islands[li] = nisl;
    const tmp = prevMask; prevMask = curMask; curMask = tmp;
  }
  const tSlice = now();

  // ---- overhang faces: downward faces whose tilt from vertical exceeds overhangAngle
  // tilt from vertical = 90 - angle(normal, -Z); overhang when -nz > sin(overhangAngle)
  const thr = Math.sin(overhangAngle * Math.PI / 180);
  const overhangMask = new Uint8Array(nt);
  const overhangArea = new Float32Array(nLayers);
  let overhangFaces = 0, overhangAreaTotal = 0, downAreaTotal = 0;
  for (let t = 0; t < nt; t++) {
    const b = t * 9;
    const ax = positions[b], ay = positions[b + 1], az = positions[b + 2];
    const ux = positions[b + 3] - ax, uy = positions[b + 4] - ay, uz = positions[b + 5] - az;
    const vx = positions[b + 6] - ax, vy = positions[b + 7] - ay, vz = positions[b + 8] - az;
    const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const len = Math.hypot(nx, ny, nz);
    if (len === 0) continue;
    const half = len / 2;
    const zlo = Math.min(az, positions[b + 5], positions[b + 8]);
    if (nz < 0 && zlo > zBase + layerHeight * 0.5) downAreaTotal += half; // exclude faces resting on the plate
    if (-nz / len > thr + 1e-9 && zlo > zBase + layerHeight * 0.5) {
      overhangMask[t] = 1; overhangFaces++; overhangAreaTotal += half;
      let li = Math.floor((zlo - zBase) / layerHeight + 1e-9);
      if (li < 0) li = 0; if (li > nLayers - 1) li = nLayers - 1;
      if (nLayers > 0) overhangArea[li] += half;
    }
  }
  const tEnd = now();

  let segments = null;
  if (wantSegments) {
    segments = new Float32Array(segOffsets[nLayers] * 4);
    for (let i = 0; i < nLayers; i++) segments.set(segChunks[i], segOffsets[i] * 4);
  }
  let peakArea = 0, peakLayer = 0, totalIslands = 0, islandLayers = 0;
  for (let i = 0; i < nLayers; i++) { if (area[i] > peakArea) { peakArea = area[i]; peakLayer = i; } totalIslands += islands[i]; if (islands[i]) islandLayers++; }
  const islandsAbovePlate = islandList.filter((d) => d.layer > 0).length;

  return {
    layerHeight, zBase, zTop, nLayers, gridMm: grid, overhangAngleDeg: overhangAngle,
    bounds: bb,
    area, islands, regions, segCount, segOffsets, segments, overhangMask, overhangArea,
    islandList,
    summary: {
      triangles: nt, layers: nLayers, peakArea_mm2: peakArea, peakAreaZ_mm: nLayers ? planeZ(peakLayer) : 0,
      islands: totalIslands, islandsAbovePlate, islandLayers,
      overhangFaces, overhangArea_mm2: overhangAreaTotal, downwardArea_mm2: downAreaTotal,
    },
    timing: { bucketMs: tBucket - t0, sliceMs: tSlice - tBucket, overhangMs: tEnd - tSlice, totalMs: tEnd - t0 },
  };
}

function now() { return (typeof performance !== 'undefined' ? performance.now() : Date.now()); }

// Apply a 4x4 column-major matrix (Three.js Matrix4.elements) to triangle positions.
export function transformPositions(positions, m) {
  const out = new Float32Array(positions.length);
  for (let i = 0; i < positions.length; i += 3) {
    const x = positions[i], y = positions[i + 1], z = positions[i + 2];
    out[i] = m[0] * x + m[4] * y + m[8] * z + m[12];
    out[i + 1] = m[1] * x + m[5] * y + m[9] * z + m[13];
    out[i + 2] = m[2] * x + m[6] * y + m[10] * z + m[14];
  }
  return out;
}

// Run the slicer in a module Web Worker when available; otherwise fall back to the main thread.
export function createSliceRunner(workerUrl) {
  let worker = null;
  try {
    if (typeof Worker !== 'undefined' && workerUrl) worker = new Worker(workerUrl, { type: 'module' });
  } catch (e) { worker = null; }
  let seq = 0;
  const pending = new Map();
  if (worker) {
    worker.onmessage = (ev) => {
      const { id, result, error } = ev.data;
      const p = pending.get(id);
      if (!p) return;
      pending.delete(id);
      if (error) p.reject(new Error(error)); else p.resolve(result);
    };
    worker.onerror = () => { worker = null; };
  }
  return {
    get threaded() { return !!worker; },
    run(positions, options) {
      if (!worker) return Promise.resolve(sliceMesh(positions, options));
      const id = ++seq;
      const copy = positions.slice();
      return new Promise((resolve, reject) => {
        pending.set(id, { resolve, reject });
        worker.postMessage({ id, positions: copy, options }, [copy.buffer]);
      });
    },
  };
}
