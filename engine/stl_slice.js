// stl_slice.js — Zero-dependency Binary STL Parser, Fast Z-Slicer & Contact Extractor
// Uses typed arrays throughout; runs in Browser Web Worker and Node.
// Coordinates follow printer/LCD convention:
//   axis 0 = long axis (printer X, along L_long)
//   axis 1 = short axis (printer Y, along L_short, +short = back/hinge)
//   axis 2 = height Z (0 = build plate)

/**
 * Parse a binary STL ArrayBuffer / Uint8Array into a flat Float32Array of vertices
 * (9 floats per triangle: [u0,v0,z0, u1,v1,z1, u2,v2,z2]) plus bounding box.
 */
export function parseBinarySTL(buffer) {
  const view = buffer instanceof DataView
    ? buffer
    : (ArrayBuffer.isView(buffer)
      ? new DataView(buffer.buffer, buffer.byteOffset, buffer.byteLength)
      : new DataView(buffer));

  const triCount = view.getUint32(80, true);
  const verts = new Float32Array(triCount * 9);
  const triZMin = new Float32Array(triCount);
  const triZMax = new Float32Array(triCount);

  let minU = Infinity, maxU = -Infinity;
  let minV = Infinity, maxV = -Infinity;
  let minZ = Infinity, maxZ = -Infinity;

  let offset = 84;
  for (let t = 0; t < triCount; t++) {
    // Skip 12-byte normal
    offset += 12;
    const base = t * 9;
    let zLo = Infinity;
    let zHi = -Infinity;
    for (let k = 0; k < 3; k++) {
      const u = view.getFloat32(offset, true);
      const v = view.getFloat32(offset + 4, true);
      const z = view.getFloat32(offset + 8, true);
      offset += 12;
      verts[base + k * 3] = u;
      verts[base + k * 3 + 1] = v;
      verts[base + k * 3 + 2] = z;
      if (u < minU) minU = u;
      if (u > maxU) maxU = u;
      if (v < minV) minV = v;
      if (v > maxV) maxV = v;
      if (z < zLo) zLo = z;
      if (z > zHi) zHi = z;
    }
    triZMin[t] = zLo;
    triZMax[t] = zHi;
    if (zLo < minZ) minZ = zLo;
    if (zHi > maxZ) maxZ = zHi;
    // Skip 2-byte attribute count
    offset += 2;
  }

  return {
    triCount,
    verts,
    triZMin,
    triZMax,
    bounds: {
      longMin: minU, longMax: maxU,
      shortMin: minV, shortMax: maxV,
      zMin: minZ, zMax: maxZ,
    },
  };
}

/**
 * Apply an in-plane rigid transform (yaw about pivot + translation) to a parsed STL mesh,
 * returning a new transformed mesh object without mutating the source.
 */
export function transformMeshXY(mesh, options = {}) {
  const {
    yawDeg = 0,
    pivotLongMm = 0.5 * (mesh.bounds.longMin + mesh.bounds.longMax),
    pivotShortMm = 0.5 * (mesh.bounds.shortMin + mesh.bounds.shortMax),
    targetCenterLongMm = null,
    targetCenterShortMm = null,
    shiftLongMm = 0,
    shiftShortMm = 0,
  } = options;

  const rad = (yawDeg * Math.PI) / 180.0;
  const c = Math.cos(rad);
  const s = Math.sin(rad);

  const dx = targetCenterLongMm !== null ? (targetCenterLongMm - pivotLongMm) : shiftLongMm;
  const dy = targetCenterShortMm !== null ? (targetCenterShortMm - pivotShortMm) : shiftShortMm;

  const src = mesh.verts;
  const dst = new Float32Array(src.length);
  let minU = Infinity, maxU = -Infinity;
  let minV = Infinity, maxV = -Infinity;

  for (let i = 0; i < src.length; i += 3) {
    const du = src[i] - pivotLongMm;
    const dv = src[i + 1] - pivotShortMm;
    const u = pivotLongMm + c * du - s * dv + dx;
    const v = pivotShortMm + s * du + c * dv + dy;
    dst[i] = u;
    dst[i + 1] = v;
    dst[i + 2] = src[i + 2];
    if (u < minU) minU = u;
    if (u > maxU) maxU = u;
    if (v < minV) minV = v;
    if (v > maxV) maxV = v;
  }

  return {
    triCount: mesh.triCount,
    verts: dst,
    triZMin: mesh.triZMin,
    triZMax: mesh.triZMax,
    bounds: {
      longMin: minU, longMax: maxU,
      shortMin: minV, shortMax: maxV,
      zMin: mesh.bounds.zMin, zMax: mesh.bounds.zMax,
    },
  };
}

/**
 * Slice a mesh at a single height zMm, returning 2D boundary segments + scanline-filled raster metrics.
 */
export function sliceMeshAtZ(mesh, zMm, pixelMm = 0.75) {
  const { triCount, verts, triZMin, triZMax, bounds } = mesh;
  if (zMm <= bounds.zMin || zMm >= bounds.zMax) {
    return {
      zMm,
      empty: true,
      areaMm2: 0,
      perimeterMm: 0,
      minWallMm: 2.0,
      mask: new Uint8Array(0),
      nLong: 0,
      nShort: 0,
      bounds: { longMin: 0, longMax: 0, shortMin: 0, shortMax: 0 },
      centroidLongMm: 0,
      centroidShortMm: 0,
      segCount: 0,
    };
  }

  // Collect intersection segments [u0, v0, u1, v1, ...]
  const segs = [];
  let sMinU = Infinity, sMaxU = -Infinity;
  let sMinV = Infinity, sMaxV = -Infinity;
  let perimeterMm = 0.0;

  for (let t = 0; t < triCount; t++) {
    if (triZMin[t] > zMm || triZMax[t] < zMm) continue;
    const b = t * 9;
    const u0 = verts[b], v0 = verts[b + 1], z0 = verts[b + 2];
    const u1 = verts[b + 3], v1 = verts[b + 4], z1 = verts[b + 5];
    const u2 = verts[b + 6], v2 = verts[b + 7], z2 = verts[b + 8];

    // Check 3 edges for crossing zMm (strict half-open prevents double-counting shared vertices)
    let pu0 = 0, pv0 = 0, pu1 = 0, pv1 = 0, hits = 0;
    const edges = [
      [u0, v0, z0, u1, v1, z1],
      [u1, v1, z1, u2, v2, z2],
      [u2, v2, z2, u0, v0, z0],
    ];
    for (let e = 0; e < 3; e++) {
      const [au, av, az, bu, bv, bz] = edges[e];
      if ((az <= zMm && bz > zMm) || (bz <= zMm && az > zMm)) {
        const frac = (zMm - az) / (bz - az);
        const iu = au + frac * (bu - au);
        const iv = av + frac * (bv - av);
        if (hits === 0) { pu0 = iu; pv0 = iv; }
        else { pu1 = iu; pv1 = iv; }
        hits++;
      }
    }
    if (hits === 2) {
      const len = Math.hypot(pu1 - pu0, pv1 - pv0);
      if (len > 1e-5) {
        segs.push(pu0, pv0, pu1, pv1);
        perimeterMm += len;
        if (pu0 < sMinU) sMinU = pu0;
        if (pu0 > sMaxU) sMaxU = pu0;
        if (pu1 < sMinU) sMinU = pu1;
        if (pu1 > sMaxU) sMaxU = pu1;
        if (pv0 < sMinV) sMinV = pv0;
        if (pv0 > sMaxV) sMaxV = pv0;
        if (pv1 < sMinV) sMinV = pv1;
        if (pv1 > sMaxV) sMaxV = pv1;
      }
    }
  }

  const segCount = segs.length >> 2;
  if (segCount === 0) {
    return {
      zMm,
      empty: true,
      areaMm2: 0,
      perimeterMm: 0,
      minWallMm: 2.0,
      mask: new Uint8Array(0),
      nLong: 0,
      nShort: 0,
      bounds: { longMin: 0, longMax: 0, shortMin: 0, shortMax: 0 },
      centroidLongMm: 0,
      centroidShortMm: 0,
      segCount: 0,
    };
  }

  // Even-odd scanline rasterization onto local grid
  const pad = pixelMm;
  const longMin = sMinU - pad;
  const longMax = sMaxU + pad;
  const shortMin = sMinV - pad;
  const shortMax = sMaxV + pad;
  const nLong = Math.max(2, Math.ceil((longMax - longMin) / pixelMm));
  const nShort = Math.max(2, Math.ceil((shortMax - shortMin) / pixelMm));
  const mask = new Uint8Array(nLong * nShort);

  const crossings = [];
  let filledPixels = 0;
  let sumU = 0.0;
  let sumV = 0.0;

  for (let j = 0; j < nShort; j++) {
    const v = shortMin + (j + 0.5) * pixelMm;
    crossings.length = 0;
    for (let s = 0; s < segs.length; s += 4) {
      const v0 = segs[s + 1];
      const v1 = segs[s + 3];
      if ((v0 <= v && v1 > v) || (v1 <= v && v0 > v)) {
        const t = (v - v0) / (v1 - v0);
        crossings.push(segs[s] + t * (segs[s + 2] - segs[s]));
      }
    }
    if (crossings.length < 2) continue;
    crossings.sort((a, b) => a - b);
    const rowOff = j * nLong;
    for (let k = 0; k + 1 < crossings.length; k += 2) {
      const i0 = Math.max(0, Math.floor((crossings[k] - longMin) / pixelMm));
      const i1 = Math.min(nLong - 1, Math.floor((crossings[k + 1] - longMin) / pixelMm));
      for (let i = i0; i <= i1; i++) {
        if (!mask[rowOff + i]) {
          mask[rowOff + i] = 1;
          filledPixels++;
          sumU += longMin + (i + 0.5) * pixelMm;
          sumV += v;
        }
      }
    }
  }

  const areaMm2 = filledPixels * pixelMm * pixelMm;
  // Mean wall thickness estimate for thin shells: t ~ 2 * Area / Perimeter (clamped to realistic range)
  const minWallMm = perimeterMm > 1.0
    ? Math.max(0.8, Math.min(6.0, (2.0 * areaMm2) / perimeterMm))
    : 2.0;

  return {
    zMm,
    empty: filledPixels === 0,
    areaMm2,
    perimeterMm,
    minWallMm,
    mask,
    nLong,
    nShort,
    bounds: { longMin, longMax, shortMin, shortMax },
    centroidLongMm: filledPixels > 0 ? sumU / filledPixels : 0.5 * (longMin + longMax),
    centroidShortMm: filledPixels > 0 ? sumV / filledPixels : 0.5 * (shortMin + shortMax),
    segCount,
  };
}

/**
 * Extract 2D connected components (blobs) from a slice raster mask.
 * Used to measure support tip/neck diameters and trunk architecture directly from support STLs.
 */
export function extractMaskBlobs(slice, pixelMm = 0.75) {
  if (slice.empty || slice.nLong === 0) return [];
  const { mask, nLong, nShort, bounds } = slice;
  const visited = new Uint8Array(mask.length);
  const queue = new Int32Array(mask.length);
  const blobs = [];

  for (let j = 0; j < nShort; j++) {
    for (let i = 0; i < nLong; i++) {
      const start = j * nLong + i;
      if (!mask[start] || visited[start]) continue;

      let qh = 0, qt = 0;
      queue[qt++] = start;
      visited[start] = 1;

      let count = 0;
      let sumI = 0, sumJ = 0;
      let minI = i, maxI = i, minJ = j, maxJ = j;

      while (qh < qt) {
        const cur = queue[qh++];
        const cj = Math.floor(cur / nLong);
        const ci = cur - cj * nLong;
        count++;
        sumI += ci;
        sumJ += cj;
        if (ci < minI) minI = ci;
        if (ci > maxI) maxI = ci;
        if (cj < minJ) minJ = cj;
        if (cj > maxJ) maxJ = cj;

        // 4-connected neighbors
        if (ci > 0 && mask[cur - 1] && !visited[cur - 1]) { visited[cur - 1] = 1; queue[qt++] = cur - 1; }
        if (ci + 1 < nLong && mask[cur + 1] && !visited[cur + 1]) { visited[cur + 1] = 1; queue[qt++] = cur + 1; }
        if (cj > 0 && mask[cur - nLong] && !visited[cur - nLong]) { visited[cur - nLong] = 1; queue[qt++] = cur - nLong; }
        if (cj + 1 < nShort && mask[cur + nLong] && !visited[cur + nLong]) { visited[cur + nLong] = 1; queue[qt++] = cur + nLong; }
      }

      const areaMm2 = count * pixelMm * pixelMm;
      const spanLong = (maxI - minI + 1) * pixelMm;
      const spanShort = (maxJ - minJ + 1) * pixelMm;
      const equivDiamMm = 2.0 * Math.sqrt(areaMm2 / Math.PI);
      const aspect = Math.max(spanLong, spanShort) / Math.max(Math.min(spanLong, spanShort), pixelMm);

      blobs.push({
        longMm: bounds.longMin + (sumI / count + 0.5) * pixelMm,
        shortMm: bounds.shortMin + (sumJ / count + 0.5) * pixelMm,
        areaMm2,
        equivDiamMm,
        spanLong,
        spanShort,
        aspect,
      });
    }
  }
  return blobs;
}
