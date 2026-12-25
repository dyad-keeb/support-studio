// threemf_exporter.js - Native 3MF (Core Spec 1.2.3) export and print-readiness summary.
// Pure ES module, no dependencies: builds a stored (uncompressed) ZIP with CRC-32, local file
// headers, central directory and EOCD. Part and supports stay separate named objects, and
// vertices are written in the printer frame (origin at the front-left LCD corner, mm).

const te = new TextEncoder();

// ---------------------------------------------------------------- CRC-32
const CRC_TABLE = (() => {
  const t = new Uint32Array(256);
  for (let n = 0; n < 256; n++) {
    let c = n;
    for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1;
    t[n] = c >>> 0;
  }
  return t;
})();

export function crc32(bytes) {
  let c = 0xffffffff;
  for (let i = 0; i < bytes.length; i++) c = CRC_TABLE[(c ^ bytes[i]) & 0xff] ^ (c >>> 8);
  return (c ^ 0xffffffff) >>> 0;
}

// ---------------------------------------------------------------- ZIP (store)
/**
 * Build a ZIP archive with stored entries.
 * @param {Array<{name: string, data: Uint8Array|string}>} entries
 * @returns {Uint8Array}
 */
export function buildZipStore(entries) {
  const DOS_TIME = 0;
  const DOS_DATE = ((2026 - 1980) << 9) | (1 << 5) | 1;
  const locals = [];
  const centrals = [];
  let offset = 0;
  for (const e of entries) {
    const name = te.encode(e.name);
    const data = typeof e.data === "string" ? te.encode(e.data) : e.data;
    const crc = crc32(data);
    const lh = new Uint8Array(30 + name.length);
    const lv = new DataView(lh.buffer);
    lv.setUint32(0, 0x04034b50, true);
    lv.setUint16(4, 20, true);
    lv.setUint16(6, 0, true);
    lv.setUint16(8, 0, true);
    lv.setUint16(10, DOS_TIME, true);
    lv.setUint16(12, DOS_DATE, true);
    lv.setUint32(14, crc, true);
    lv.setUint32(18, data.length, true);
    lv.setUint32(22, data.length, true);
    lv.setUint16(26, name.length, true);
    lv.setUint16(28, 0, true);
    lh.set(name, 30);
    locals.push(lh, data);

    const ch = new Uint8Array(46 + name.length);
    const cv = new DataView(ch.buffer);
    cv.setUint32(0, 0x02014b50, true);
    cv.setUint16(4, 20, true);
    cv.setUint16(6, 20, true);
    cv.setUint16(8, 0, true);
    cv.setUint16(10, 0, true);
    cv.setUint16(12, DOS_TIME, true);
    cv.setUint16(14, DOS_DATE, true);
    cv.setUint32(16, crc, true);
    cv.setUint32(20, data.length, true);
    cv.setUint32(24, data.length, true);
    cv.setUint16(28, name.length, true);
    cv.setUint16(30, 0, true);
    cv.setUint16(32, 0, true);
    cv.setUint16(34, 0, true);
    cv.setUint16(36, 0, true);
    cv.setUint32(38, 0, true);
    cv.setUint32(42, offset, true);
    ch.set(name, 46);
    centrals.push(ch);
    offset += lh.length + data.length;
  }
  const cdSize = centrals.reduce((a, c) => a + c.length, 0);
  const eocd = new Uint8Array(22);
  const ev = new DataView(eocd.buffer);
  ev.setUint32(0, 0x06054b50, true);
  ev.setUint16(4, 0, true);
  ev.setUint16(6, 0, true);
  ev.setUint16(8, entries.length, true);
  ev.setUint16(10, entries.length, true);
  ev.setUint32(12, cdSize, true);
  ev.setUint32(16, offset, true);
  ev.setUint16(20, 0, true);

  const out = new Uint8Array(offset + cdSize + 22);
  let p = 0;
  for (const c of locals) { out.set(c, p); p += c.length; }
  for (const c of centrals) { out.set(c, p); p += c.length; }
  out.set(eocd, p);
  return out;
}

// ---------------------------------------------------------------- mesh helpers
function applyTransform(positions, m) {
  if (!m) return positions;
  const a = Array.isArray(m) || ArrayBuffer.isView(m) ? m : m.elements;
  if (!a || a.length < 16) return positions;
  const out = new Float64Array(positions.length);
  for (let i = 0; i < positions.length; i += 3) {
    const x = positions[i], y = positions[i + 1], z = positions[i + 2];
    // column-major 4x4 (three.js Matrix4.elements)
    out[i] = a[0] * x + a[4] * y + a[8] * z + a[12];
    out[i + 1] = a[1] * x + a[5] * y + a[9] * z + a[13];
    out[i + 2] = a[2] * x + a[6] * y + a[10] * z + a[14];
  }
  return out;
}

/**
 * Merge duplicate vertices of a triangle soup into an indexed mesh.
 * @param {Float32Array|Float64Array|number[]} positions 9 numbers per triangle
 * @param {number} quantMm vertices closer than this grid step merge
 * @returns {{ vertices: Float64Array, triangles: Uint32Array, sourceVertexCount: number, vertexCount: number, triangleCount: number, droppedDegenerate: number }}
 */
export function dedupeMeshPositions(positions, quantMm = 1e-4) {
  const src = positions || [];
  const triTotal = Math.floor(src.length / 9);
  const q = quantMm > 0 ? 1 / quantMm : 1e4;
  const map = new Map();
  const verts = [];
  const tris = [];
  let dropped = 0;
  for (let t = 0; t < triTotal; t++) {
    const idx = [0, 0, 0];
    for (let k = 0; k < 3; k++) {
      const o = t * 9 + k * 3;
      const x = src[o], y = src[o + 1], z = src[o + 2];
      const key = Math.round(x * q) + "," + Math.round(y * q) + "," + Math.round(z * q);
      let id = map.get(key);
      if (id === undefined) {
        id = verts.length / 3;
        map.set(key, id);
        verts.push(x, y, z);
      }
      idx[k] = id;
    }
    if (idx[0] === idx[1] || idx[1] === idx[2] || idx[0] === idx[2]) { dropped++; continue; }
    tris.push(idx[0], idx[1], idx[2]);
  }
  return {
    vertices: Float64Array.from(verts),
    triangles: Uint32Array.from(tris),
    sourceVertexCount: triTotal * 3,
    vertexCount: verts.length / 3,
    triangleCount: tris.length / 3,
    droppedDegenerate: dropped,
  };
}

function fmt(v) {
  if (!Number.isFinite(v)) return "0";
  if (Object.is(v, -0) || v === 0) return "0";
  let s = v.toFixed(6);
  if (s.indexOf(".") >= 0) s = s.replace(/0+$/, "").replace(/\.$/, "");
  return s;
}

function xmlEscape(s) {
  return String(s).replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&apos;" }[c]))
    .replace(/[^\x20-\x7e]/g, "_");
}

const CONTENT_TYPES =
  '<?xml version="1.0" encoding="UTF-8"?>\n' +
  '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">' +
  '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>' +
  '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>' +
  "</Types>\n";

const RELS =
  '<?xml version="1.0" encoding="UTF-8"?>\n' +
  '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">' +
  '<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>' +
  "</Relationships>\n";

/**
 * Build a 3MF package.
 * @param {Array<{name?: string, positions?: ArrayLike<number>, vertices?: ArrayLike<number>, triangles?: ArrayLike<number>, transform?: ArrayLike<number>}>} objects
 *   Triangle soup (positions, 9 numbers per triangle) or an indexed mesh (vertices + triangles).
 *   An optional column-major 4x4 transform is baked into the vertices.
 * @param {{ quantMm?: number, title?: string, metadata?: object }} opts
 * @returns {{ bytes: Uint8Array, stats: { objectCount, totalVertices, totalTriangles, byteLength, boundsMm, sourceVertexCount, dedupeRatio } }}
 */
export function build3MF(objects, opts = {}) {
  const quantMm = opts.quantMm ?? 1e-4;
  const list = (objects || []).filter((o) => o && ((o.positions && o.positions.length >= 9) || (o.vertices && o.triangles && o.triangles.length >= 3)));
  const parts = [];
  parts.push(
    '<?xml version="1.0" encoding="UTF-8"?>\n' +
    '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">' +
    '<metadata name="Application">Support Studio</metadata>'
  );
  if (opts.title) parts.push('<metadata name="Title">' + xmlEscape(opts.title) + "</metadata>");
  parts.push("<resources>");

  const bounds = { minX: Infinity, minY: Infinity, minZ: Infinity, maxX: -Infinity, maxY: -Infinity, maxZ: -Infinity };
  let totalVertices = 0, totalTriangles = 0, sourceVertexCount = 0;
  const perObject = [];
  const buildItems = [];
  list.forEach((o, i) => {
    const id = i + 1;
    let mesh;
    if (o.positions) {
      const pos = applyTransform(o.positions, o.transform || o.matrix);
      mesh = dedupeMeshPositions(pos, quantMm);
    } else {
      // Indexed input: bake transform, then dedupe through a soup so duplicates still merge.
      const v = o.vertices, t = o.triangles;
      const soup = new Float64Array(t.length * 3);
      for (let k = 0; k < t.length; k++) { const vi = t[k] * 3; soup[k * 3] = v[vi]; soup[k * 3 + 1] = v[vi + 1]; soup[k * 3 + 2] = v[vi + 2]; }
      mesh = dedupeMeshPositions(applyTransform(soup, o.transform || o.matrix), quantMm);
    }
    const name = o.name || (o.role === "support" ? "Supports" : "Part");
    const vs = mesh.vertices, ts = mesh.triangles;
    const buf = ['<object id="' + id + '" name="' + xmlEscape(name) + '" type="model"><mesh><vertices>'];
    for (let k = 0; k < vs.length; k += 3) {
      const x = vs[k], y = vs[k + 1], z = vs[k + 2];
      if (x < bounds.minX) bounds.minX = x; if (x > bounds.maxX) bounds.maxX = x;
      if (y < bounds.minY) bounds.minY = y; if (y > bounds.maxY) bounds.maxY = y;
      if (z < bounds.minZ) bounds.minZ = z; if (z > bounds.maxZ) bounds.maxZ = z;
      buf.push('<vertex x="' + fmt(x) + '" y="' + fmt(y) + '" z="' + fmt(z) + '"/>');
    }
    buf.push("</vertices><triangles>");
    for (let k = 0; k < ts.length; k += 3) buf.push('<triangle v1="' + ts[k] + '" v2="' + ts[k + 1] + '" v3="' + ts[k + 2] + '"/>');
    buf.push("</triangles></mesh></object>");
    parts.push(buf.join(""));
    buildItems.push('<item objectid="' + id + '"/>');
    totalVertices += mesh.vertexCount;
    totalTriangles += mesh.triangleCount;
    sourceVertexCount += mesh.sourceVertexCount;
    perObject.push({ id, name, vertices: mesh.vertexCount, triangles: mesh.triangleCount, sourceTriangles: mesh.sourceVertexCount / 3 });
  });
  parts.push("</resources><build>" + buildItems.join("") + "</build></model>\n");

  const bytes = buildZipStore([
    { name: "[Content_Types].xml", data: CONTENT_TYPES },
    { name: "_rels/.rels", data: RELS },
    { name: "3D/3dmodel.model", data: parts.join("") },
  ]);
  const finite = Number.isFinite(bounds.minX);
  return {
    bytes,
    stats: {
      objectCount: list.length,
      totalVertices,
      totalTriangles,
      byteLength: bytes.length,
      boundsMm: finite ? bounds : null,
      sourceVertexCount,
      dedupeRatio: totalVertices ? Number((sourceVertexCount / totalVertices).toFixed(3)) : 0,
      objects: perObject,
    },
  };
}

// ---------------------------------------------------------------- readiness summary
/** Signed-tetrahedron volume of a triangle soup, in mm^3 (absolute value). */
export function meshVolumeMm3(positions) {
  if (!positions || positions.length < 9) return 0;
  let v6 = 0;
  for (let i = 0; i + 8 < positions.length; i += 9) {
    const ax = positions[i], ay = positions[i + 1], az = positions[i + 2];
    const bx = positions[i + 3], by = positions[i + 4], bz = positions[i + 5];
    const cx = positions[i + 6], cy = positions[i + 7], cz = positions[i + 8];
    v6 += ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
  }
  return Math.abs(v6) / 6;
}

function boundsOfList(list) {
  const b = { minX: Infinity, minY: Infinity, minZ: Infinity, maxX: -Infinity, maxY: -Infinity, maxZ: -Infinity };
  let any = false;
  for (const p of list) {
    if (!p) continue;
    for (let i = 0; i + 2 < p.length; i += 3) {
      const x = p[i], y = p[i + 1], z = p[i + 2];
      any = true;
      if (x < b.minX) b.minX = x; if (x > b.maxX) b.maxX = x;
      if (y < b.minY) b.minY = y; if (y > b.maxY) b.maxY = y;
      if (z < b.minZ) b.minZ = z; if (z > b.maxZ) b.maxZ = z;
    }
  }
  return any ? b : null;
}

function asList(x) {
  if (!x) return [];
  if (Array.isArray(x)) return x.filter(Boolean);
  return [x];
}

// Saturn 4 Ultra 12K LCD printable area, printer frame.
export const DEFAULT_PLATE_BOUNDS = Object.freeze({ minX: 0, maxX: 218.88, minY: 0, maxY: 122.88 });

/**
 * Concise print-readiness summary for the export handoff.
 * @returns {{ partVolumeCm3, supportVolumeCm3, totalVolumeCm3, minPeelMargin, peelVerdict, stiffnessJumpCount, fitsPlate, clearanceIssues, line, boundsMm }}
 */
export function buildReadinessSummary({ partPositions, supportPositions, peelResult, stiffnessReport, plateBounds, objects } = {}) {
  let parts = asList(partPositions);
  let sups = asList(supportPositions);
  if (Array.isArray(objects) && objects.length) {
    parts = objects.filter((o) => o && o.role !== "support").map((o) => o.positions).filter(Boolean);
    sups = objects.filter((o) => o && o.role === "support").map((o) => o.positions).filter(Boolean);
  }
  const partMm3 = parts.reduce((a, p) => a + meshVolumeMm3(p), 0);
  const supMm3 = sups.reduce((a, p) => a + meshVolumeMm3(p), 0);
  const partVolumeCm3 = partMm3 / 1000;
  const supportVolumeCm3 = supMm3 / 1000;
  const totalVolumeCm3 = partVolumeCm3 + supportVolumeCm3;

  let minPeelMargin = null, peelVerdict = "Not run";
  if (peelResult) {
    const m = Number(peelResult.minMargin ?? peelResult.minPeelMargin ?? peelResult.worstMargin);
    if (Number.isFinite(m)) minPeelMargin = m;
    if (peelResult.verdict) peelVerdict = String(peelResult.verdict).toUpperCase();
    else if (minPeelMargin !== null) peelVerdict = minPeelMargin >= 3 ? "PASS" : minPeelMargin >= 1 ? "WARN" : "STOP";
  }

  let stiffnessJumpCount = 0;
  if (stiffnessReport) {
    if (Array.isArray(stiffnessReport)) stiffnessJumpCount = stiffnessReport.length;
    else if (Array.isArray(stiffnessReport.partDiscontinuities)) stiffnessJumpCount = stiffnessReport.partDiscontinuities.length;
    else if (Number.isFinite(stiffnessReport.partDiscontinuityCount)) stiffnessJumpCount = stiffnessReport.partDiscontinuityCount;
    else if (stiffnessReport.stats && Number.isFinite(stiffnessReport.stats.partDiscontinuityCount)) stiffnessJumpCount = stiffnessReport.stats.partDiscontinuityCount;
  }

  const pb = { ...DEFAULT_PLATE_BOUNDS, ...(plateBounds || {}) };
  const b = boundsOfList(parts.concat(sups));
  const clearanceIssues = [];
  const eps = 1e-3;
  if (b) {
    if (b.minX < pb.minX - eps) clearanceIssues.push("Past left plate edge by " + (pb.minX - b.minX).toFixed(1) + " mm");
    if (b.maxX > pb.maxX + eps) clearanceIssues.push("Past right plate edge by " + (b.maxX - pb.maxX).toFixed(1) + " mm");
    if (b.minY < pb.minY - eps) clearanceIssues.push("Past front plate edge by " + (pb.minY - b.minY).toFixed(1) + " mm");
    if (b.maxY > pb.maxY + eps) clearanceIssues.push("Past back plate edge by " + (b.maxY - pb.maxY).toFixed(1) + " mm");
    if (b.minZ < -0.05) clearanceIssues.push("Below the build plate by " + (-b.minZ).toFixed(2) + " mm");
  }
  const fitsPlate = Boolean(b) && clearanceIssues.length === 0;

  const f2 = (v) => (Math.round(v * 100) / 100).toFixed(2);
  const line = [
    "Resin " + f2(totalVolumeCm3) + " mL (part " + f2(partVolumeCm3) + ", supports " + f2(supportVolumeCm3) + ")",
    minPeelMargin !== null ? "peel " + f2(minPeelMargin) + "x " + peelVerdict : "peel not run",
    stiffnessJumpCount + (stiffnessJumpCount === 1 ? " stiffness jump" : " stiffness jumps"),
    b ? (fitsPlate ? "Fits plate" : "Exceeds plate") : "No model",
  ].join(" | ");

  return {
    partVolumeCm3: Number(partVolumeCm3.toFixed(4)),
    supportVolumeCm3: Number(supportVolumeCm3.toFixed(4)),
    totalVolumeCm3: Number(totalVolumeCm3.toFixed(4)),
    minPeelMargin: minPeelMargin === null ? null : Number(minPeelMargin.toFixed(4)),
    peelVerdict,
    stiffnessJumpCount,
    fitsPlate,
    clearanceIssues,
    line,
    boundsMm: b,
  };
}

/** Objects for a single supported part: Part (dimpled geometry when provided) plus Supports. */
export function singlePartObjects({ partPositions, dimpledPartPositions, supportPositions, partName = "Part", supportName = "Supports" } = {}) {
  const out = [];
  const part = dimpledPartPositions && dimpledPartPositions.length ? dimpledPartPositions : partPositions;
  if (part && part.length) out.push({ name: partName, role: "part", positions: part });
  if (supportPositions && supportPositions.length) out.push({ name: supportName, role: "support", positions: supportPositions });
  return out;
}
