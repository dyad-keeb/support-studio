// fast_hash.js - Allocation-free open-addressing integer hash tables for triangle meshes.
// Zero-dependency ES module runnable in Browser Web Workers and Node.

export function nextPow2(n) {
  let p = 16;
  while (p < n) p <<= 1;
  return p;
}

/**
 * Open-addressing hash table mapping quantized integer (qx, qy, qz) -> sequential id (0, 1, ...).
 * Stores integer coordinates in parallel Int32Arrays for zero-allocation lookups.
 */
export function createVec3Table(estimatedVerts = 1024) {
  let cap = nextPow2(Math.max(64, Math.ceil(estimatedVerts * 2.2)));
  let mask = cap - 1;
  let slots = new Int32Array(cap);
  slots.fill(-1);

  let vCap = Math.max(64, estimatedVerts);
  let qxs = new Int32Array(vCap);
  let qys = new Int32Array(vCap);
  let qzs = new Int32Array(vCap);
  let count = 0;

  function growVerts() {
    vCap <<= 1;
    const nqxs = new Int32Array(vCap); nqxs.set(qxs); qxs = nqxs;
    const nqys = new Int32Array(vCap); nqys.set(qys); qys = nqys;
    const nqzs = new Int32Array(vCap); nqzs.set(qzs); qzs = nqzs;
  }

  function growSlots() {
    cap <<= 1;
    mask = cap - 1;
    slots = new Int32Array(cap);
    slots.fill(-1);
    for (let id = 0; id < count; id++) {
      let s = (Math.imul(qxs[id], 73856093) ^ Math.imul(qys[id], 19349663) ^ Math.imul(qzs[id], 83492791)) & mask;
      while (slots[s] !== -1) s = (s + 1) & mask;
      slots[s] = id;
    }
  }

  return {
    get count() { return count; },
    get qxs() { return qxs; },
    get qys() { return qys; },
    get qzs() { return qzs; },
    getOrAdd(qx, qy, qz) {
      let s = (Math.imul(qx, 73856093) ^ Math.imul(qy, 19349663) ^ Math.imul(qz, 83492791)) & mask;
      while (true) {
        const id = slots[s];
        if (id === -1) {
          if (count >= vCap) growVerts();
          const newId = count++;
          qxs[newId] = qx;
          qys[newId] = qy;
          qzs[newId] = qz;
          slots[s] = newId;
          if (count * 2 >= cap) growSlots();
          return newId;
        }
        if (qxs[id] === qx && qys[id] === qy && qzs[id] === qz) return id;
        s = (s + 1) & mask;
      }
    },
  };
}

/**
 * Open-addressing signed half-edge balance tracker.
 * Tracks net count of directed edges (a -> b adds +1, b -> a adds -1) and openCount in O(1).
 */
export function createEdgeCounter(estimatedEdges = 1024) {
  let cap = nextPow2(Math.max(64, Math.ceil(estimatedEdges * 2.2)));
  let mask = cap - 1;
  let loArr = new Int32Array(cap);
  let hiArr = new Int32Array(cap);
  let balArr = new Int32Array(cap);
  let used = new Uint8Array(cap);
  let entryCount = 0;
  let openCount = 0;

  function grow() {
    const oldCap = cap;
    const oldLo = loArr, oldHi = hiArr, oldBal = balArr, oldUsed = used;
    cap <<= 1;
    mask = cap - 1;
    loArr = new Int32Array(cap);
    hiArr = new Int32Array(cap);
    balArr = new Int32Array(cap);
    used = new Uint8Array(cap);
    for (let i = 0; i < oldCap; i++) {
      if (!oldUsed[i]) continue;
      const lo = oldLo[i], hi = oldHi[i];
      let s = (Math.imul(lo, 73856093) ^ Math.imul(hi, 19349663)) & mask;
      while (used[s]) s = (s + 1) & mask;
      used[s] = 1;
      loArr[s] = lo;
      hiArr[s] = hi;
      balArr[s] = oldBal[i];
    }
  }

  return {
    get openCount() { return openCount; },
    add(a, b) {
      if (a === b) return;
      const lo = a < b ? a : b;
      const hi = a < b ? b : a;
      const sign = a < b ? 1 : -1;
      let s = (Math.imul(lo, 73856093) ^ Math.imul(hi, 19349663)) & mask;
      while (true) {
        if (!used[s]) {
          used[s] = 1;
          loArr[s] = lo;
          hiArr[s] = hi;
          balArr[s] = sign;
          entryCount++;
          openCount++;
          if (entryCount * 2 >= cap) grow();
          return;
        }
        if (loArr[s] === lo && hiArr[s] === hi) {
          const prev = balArr[s];
          const next = prev + sign;
          balArr[s] = next;
          if (prev === 0 && next !== 0) openCount++;
          else if (prev !== 0 && next === 0) openCount--;
          return;
        }
        s = (s + 1) & mask;
      }
    },
  };
}

/**
 * Collision-free numeric key for 3D integer cell coordinates in [-2047, 2047].
 */
export function triCellKey(ix, iy, iz) {
  if (ix > -2048 && ix < 2048 && iy > -2048 && iy < 2048 && iz > -2048 && iz < 2048) {
    return (ix + 2048) + 4096 * ((iy + 2048) + 4096 * (iz + 2048));
  }
  return ix + "," + iy + "," + iz;
}
