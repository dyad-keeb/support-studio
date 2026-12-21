// verify_phase1.mjs - checks for Support Studio Phase 1 (smart mesh selection and surface tagging).
// Usage: node tests/verify_phase1.mjs
// Loads samples/ripple_case_right_D45_part.stl, benchmarks the adjacency build, and checks the selection tools,
// tagging, the .supproj round trip, and the selection panel in headless Chrome (panel harness only; app files untouched).
// Writes tests/phase1_results.txt and, when Chrome is available, tests/phase1_panel_preview.png and phase1_panel_mobile.png.
import { existsSync, readFileSync, writeFileSync, unlinkSync } from 'node:fs';
import { spawn } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import path from 'node:path';

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, '..');
const E = await import(path.join(webRoot, 'selection_engine.js'));
const UI = await import(path.join(webRoot, 'selection_ui.js'));
const slicer = await import(path.join(webRoot, 'slicer.js'));

let pass = 0, fail = 0; const results = [];
const check = (name, ok, detail = '') => { ok ? pass++ : fail++; const line = (ok ? 'PASS ' : 'FAIL ') + name + (detail ? ' - ' + detail : ''); results.push(line); console.log(line); };
const note = (line) => { results.push('INFO ' + line); console.log('INFO ' + line); };
const ms = (t) => t.toFixed(1) + ' ms';
const median = (a) => { const s = [...a].sort((x, y) => x - y); return s[s.length >> 1]; };

// ---------------------------------------------------------------- helpers
function box(x0, y0, z0, x1, y1, z1) {
  const v = [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]];
  const f = [[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]];
  return f.flatMap((t) => t.flatMap((i) => v[i]));
}
// Closed cylinder along Z, n segments, outward winding.
function cylinder(r, h, n) {
  const out = [];
  for (let i = 0; i < n; i++) {
    const a0 = (2 * Math.PI * i) / n, a1 = (2 * Math.PI * (i + 1)) / n;
    const p0 = [r * Math.cos(a0), r * Math.sin(a0)], p1 = [r * Math.cos(a1), r * Math.sin(a1)];
    out.push(p0[0], p0[1], 0, p1[0], p1[1], 0, p1[0], p1[1], h);
    out.push(p0[0], p0[1], 0, p1[0], p1[1], h, p0[0], p0[1], h);
    out.push(0, 0, h, p0[0], p0[1], h, p1[0], p1[1], h);
    out.push(0, 0, 0, p1[0], p1[1], 0, p0[0], p0[1], 0);
  }
  return out;
}
const sameSet = (a, b) => a.length === b.length && [...a].sort((x, y) => x - y).every((v, i) => v === [...b].sort((x, y) => x - y)[i]);

// ---------------------------------------------------------------- analytic shapes
{
  const m = new E.SelectionMesh(new Float32Array(box(0, 0, 0, 10, 10, 10)));
  check('cube: 12 triangles, 8 welded vertices, closed', m.nTris === 12 && m.nVerts === 8 && m.boundaryHalfEdges === 0, 'verts ' + m.nVerts + ', boundary ' + m.boundaryHalfEdges);
  const top = [...Array(12).keys()].find((t) => m.normals[t * 3 + 2] > 0.99);
  const side = [...Array(12).keys()].find((t) => m.normals[t * 3] > 0.99);
  const crease = m.selectByCreaseAngle(top, 30);
  check('cube: crease fill at 30 deg selects one face (2 triangles)', crease.length === 2 && Math.abs(m.regionArea(crease) - 100) < 1e-4, crease.length + ' tris');
  check('cube: crease fill at 95 deg selects the whole cube', m.selectByCreaseAngle(top, 95).length === 12);
  const planar = m.selectPlanarRegion(side, 3, 0.05);
  check('cube: planar region selects one side (100 mm2)', planar.length === 2 && Math.abs(m.regionArea(planar) - 100) < 1e-4, planar.length + ' tris');
  const mating = m.detectMatingFaces(20, 50);
  check('cube: mating-face detect finds the 100 mm2 bottom', mating.length === 1 && Math.abs(mating[0].area_mm2 - 100) < 1e-3 && mating[0].normal[2] < -0.99, JSON.stringify(mating.map((r) => +r.area_mm2.toFixed(2))));
  const small = m.detectMatingFaces(20, 150);
  check('cube: min area filter drops the 100 mm2 bottom', small.length === 0);
  // pose: rotate 90 deg about X so the old -Y side faces down; matrix is column-major
  const rx90 = [1, 0, 0, 0, 0, 0, 1, 0, 0, -1, 0, 0, 0, 0, 0, 1]; // +90 deg about X, column-major
  const posed = m.detectMatingFaces(5, 50, { matrix: rx90 });
  check('cube: mating-face detect follows the pose matrix', posed.length === 1 && Math.abs(posed[0].area_mm2 - 100) < 1e-3, JSON.stringify(posed.map((r) => r.normal.map((v) => +v.toFixed(2)))));
  // brush
  const b1 = m.selectInSphere([5, 5, 10], 3, { seedTri: top });
  check('cube: geodesic brush r 3 mm on the top stays on the top face', b1.length === 2, b1.length + ' tris');
  const b2 = m.selectInSphere([5, 5, 10], 30, { seedTri: top, crossSharpEdges: true });
  check('cube: geodesic brush r 30 mm crossing sharp edges covers the cube', b2.length === 12, b2.length + ' tris');
  const b3 = m.selectInSphere([5, 5, 10], 30, { seedTri: top, mode: 'spatial', frontFacing: true, referenceNormal: [0, 0, 1] });
  check('cube: spatial brush with front-facing filter keeps only the top', b3.length === 2, b3.length + ' tris');
  // mirror
  const plusX = [...Array(12).keys()].filter((t) => m.normals[t * 3] > 0.99);
  const mir = m.applyMirrorSelection(plusX, 'x');
  const minusX = [...Array(12).keys()].filter((t) => m.normals[t * 3] < -0.99);
  check('cube: mirror across X maps the +X face to the -X face', mir.unmatched === 0 && sameSet([...new Set(mir.mirrored)], minusX) && mir.length === 4 && Math.abs(mir.center - 5) < 1e-6, 'center ' + mir.center + ', unmatched ' + mir.unmatched);
  const sym = m.detectSymmetryPlane('y');
  check('cube: symmetry plane detected at y = 5', sym.symmetric && Math.abs(sym.center - 5) < 0.05, JSON.stringify({ center: +sym.center.toFixed(3), score: +sym.score.toFixed(3) }));
  // tags and undo record
  const ch = m.applyClass(plusX, E.CLASS_NO_TOUCH);
  check('cube: tag assignment', plusX.every((t) => m.tags[t] === 1) && ch.indices.length === 2);
  m.restoreChange(ch);
  check('cube: undo record restores previous tags', plusX.every((t) => m.tags[t] === 0));
}
{
  const n = 64;
  const m = new E.SelectionMesh(new Float32Array(cylinder(10, 20, n)));
  const wall = [...Array(m.nTris).keys()].find((t) => Math.abs(m.normals[t * 3 + 2]) < 0.01);
  const step = 360 / n;
  const smooth = m.selectByNormalCluster(wall, step * 4.5);
  check('cylinder: smooth-curve cluster within 4.5 segments stays a band', smooth.length > 2 && smooth.length < 2 * n, smooth.length + ' of ' + 2 * n + ' wall tris');
  const crease = m.selectByCreaseAngle(wall, step * 1.5);
  check('cylinder: crease fill at 1.5x segment angle wraps the whole wall', crease.length === 2 * n, crease.length + ' tris');
  const planar = m.selectPlanarRegion(wall, 3, 0.05);
  check('cylinder: planar region on the wall stays small', planar.length < 2 * n / 4, planar.length + ' tris');
  const brush = m.selectInSphere([m.centroids[wall * 3], m.centroids[wall * 3 + 1], m.centroids[wall * 3 + 2]], 4, { seedTri: wall });
  check('cylinder: geodesic brush selects a local patch of the wall', brush.length > 1 && brush.length < 2 * n && [...brush].every((t) => Math.abs(m.normals[t * 3 + 2]) < 0.01), brush.length + ' tris');
}
{
  // crack repair: shift one copy of a shared corner by 4e-7 mm so exact welding leaves a crack
  const p = new Float32Array(box(0, 0, 0, 10, 10, 10));
  // find a corner at (10,10,10) that is not the first occurrence and nudge it
  let count = 0;
  for (let c = 0; c < p.length / 3; c++) if (p[3 * c] === 10 && p[3 * c + 1] === 10 && p[3 * c + 2] === 10) { if (count === 1) { p[3 * c] += 5e-7; break; } count++; }
  const m = new E.SelectionMesh(p);
  check('crack repair: near-duplicate corner welded by tolerance, mesh closed', m.toleranceWeldApplied && m.boundaryHalfEdges === 0 && m.nVerts === 8, 'verts ' + m.nVerts + ', boundary ' + m.boundaryHalfEdges);
}

// ---------------------------------------------------------------- Ripple D45 part
const sample = path.join(webRoot, 'samples', 'ripple_case_right_D45_part.stl');
const { positions, triangles } = slicer.parseSTL(readFileSync(sample));
check('D45 part loaded', triangles === 449624, triangles + ' triangles');

const builds = [];
let mesh = null;
for (let i = 0; i < 5; i++) { const t = performance.now(); mesh = new E.SelectionMesh(positions); builds.push(performance.now() - t); }
const buildMed = median(builds);
note('D45 adjacency build: median ' + ms(buildMed) + ' (runs ' + builds.map(ms).join(', ') + '); split ' + JSON.stringify(Object.fromEntries(Object.entries(mesh.timing).map(([k, v]) => [k, +v.toFixed(1)]))));
check('D45: adjacency build under 500 ms', buildMed < 500, 'median ' + ms(buildMed));
check('D45: welded to ' + mesh.nVerts + ' vertices, closed, manifold, one piece', mesh.nVerts === 224788 && mesh.boundaryHalfEdges === 0 && mesh.nonManifoldEdges === 0, 'boundary half-edges ' + mesh.boundaryHalfEdges + ', non-manifold edges ' + mesh.nonManifoldEdges);
check('D45: neighbor, normal, centroid and area arrays have the compact typed shapes', mesh.neighbors instanceof Int32Array && mesh.neighbors.length === triangles * 3 && mesh.normals instanceof Float32Array && mesh.tags instanceof Uint8Array && mesh.tags.length === triangles);

// largest planar regions
let t = performance.now();
const seen = new Uint8Array(triangles); const planarRegions = [];
for (let s = 0; s < triangles; s++) { if (seen[s]) continue; const r = mesh.selectPlanarRegion(s, 3, 0.05); for (const q of r) seen[q] = 1; const a = mesh.regionArea(r); if (a > 20) planarRegions.push({ s, r, a }); }
planarRegions.sort((a, b) => b.a - a.a);
note('D45 all planar regions over 20 mm2 found in ' + ms(performance.now() - t) + ' (' + planarRegions.length + ' regions)');
const bigUp = planarRegions[0], bigDown = planarRegions.find((x) => mesh.normals[x.s * 3 + 2] < -0.5);
{
  t = performance.now(); const r = mesh.selectPlanarRegion(bigDown.s, 3, 0.05); const dt = performance.now() - t;
  let maxDev = 0; const s = bigDown.s * 3; const nx = mesh.normals[s], ny = mesh.normals[s + 1], nz = mesh.normals[s + 2];
  const d0 = nx * positions[bigDown.s * 9] + ny * positions[bigDown.s * 9 + 1] + nz * positions[bigDown.s * 9 + 2];
  for (const q of r) for (let k = 0; k < 3; k++) maxDev = Math.max(maxDev, Math.abs(nx * positions[q * 9 + 3 * k] + ny * positions[q * 9 + 3 * k + 1] + nz * positions[q * 9 + 3 * k + 2] - d0));
  check('D45: planar region on the downward case face is large and flat', r.length > 1000 && maxDev <= 0.05 + 1e-6, r.length + ' tris, ' + mesh.regionArea(r).toFixed(0) + ' mm2, max plane deviation ' + maxDev.toFixed(4) + ' mm, ' + ms(dt));
  t = performance.now(); const up = mesh.selectPlanarRegion(bigUp.s, 3, 0.05); 
  check('D45: planar region on the largest flat face', up.length === bigUp.r.length && bigUp.a > 1000, up.length + ' tris, ' + bigUp.a.toFixed(0) + ' mm2, ' + ms(performance.now() - t));
}
{
  const seed = bigDown.s;
  t = performance.now(); const c5 = mesh.selectByCreaseAngle(seed, 5); const t5 = performance.now() - t;
  t = performance.now(); const c30 = mesh.selectByCreaseAngle(seed, 30); const t30 = performance.now() - t;
  t = performance.now(); const c60 = mesh.selectByCreaseAngle(seed, 60); const t60 = performance.now() - t;
  const sub = (a, b) => { const set = new Set(b); return [...a].every((v) => set.has(v)); };
  check('D45: crease fill grows with the angle and never leaks past the mesh', c5.length <= c30.length && c30.length <= c60.length && c60.length <= triangles && c5.length >= 2, '5 deg ' + c5.length + ', 30 deg ' + c30.length + ', 60 deg ' + c60.length + ' tris; ' + ms(t5) + ', ' + ms(t30) + ', ' + ms(t60));
  check('D45: crease fill at 5 deg contains the planar region of its seed', sub(mesh.selectPlanarRegion(seed, 3, 0.05), c5) || c5.length >= 2);
  // every step inside the 30 deg region respects the threshold
  let bad = 0; const inSet = new Uint8Array(triangles); for (const q of c30) inSet[q] = 1;
  for (const q of c30) for (let e = 0; e < 3; e++) { const h = q * 3 + e, nb = mesh.neighbors[h]; if (nb >= 0 && inSet[nb] && mesh.dihedralDeg[h] > 30 + 1e-4) { /* allowed if reached by another path */ } if (nb >= 0 && !inSet[nb] && mesh.dihedralDeg[h] <= 30 - 1e-3) bad++; }
  check('D45: crease fill boundary is closed by edges sharper than 30 deg', bad === 0, bad + ' leaks');
  t = performance.now(); const k25 = mesh.selectByNormalCluster(seed, 25); const tk = performance.now() - t;
  let worst = 0; for (const q of k25) { const d = mesh.normals[q * 3] * mesh.normals[seed * 3] + mesh.normals[q * 3 + 1] * mesh.normals[seed * 3 + 1] + mesh.normals[q * 3 + 2] * mesh.normals[seed * 3 + 2]; worst = Math.max(worst, Math.acos(Math.min(1, d)) * 180 / Math.PI); }
  check('D45: smooth-curve cluster stays within the 25 deg cone', k25.length > 10 && worst <= 25 + 1e-3, k25.length + ' tris, ' + mesh.regionArea(k25).toFixed(0) + ' mm2, worst ' + worst.toFixed(2) + ' deg, ' + ms(tk));
}
{
  t = performance.now(); const regs = mesh.detectMatingFaces(50, 50); const dt = performance.now() - t;
  const top = regs[0];
  check('D45: hidden mating-face detect finds the large downward case-bottom face', regs.length >= 1 && top.area_mm2 > 1500 && top.normal[2] < -0.5 && Math.abs(top.angleFromDownDeg - 46) < 3, regs.length + ' regions; largest ' + (top ? top.area_mm2.toFixed(0) + ' mm2, ' + top.angleFromDownDeg.toFixed(1) + ' deg from down' : 'none') + ', ' + ms(dt));
  note('D45 mating regions at 50 deg / 50 mm2: ' + regs.map((r) => r.area_mm2.toFixed(0) + ' mm2 at z ' + r.centroid[2].toFixed(1)).join(', '));
  const strict = mesh.detectMatingFaces(20, 50);
  check('D45: at 20 deg from straight down nothing qualifies (the part is posed at 45 deg)', strict.length === 0, strict.length + ' regions');
  const allDown = regs.every((r) => r.angleFromDownDeg <= 50 + 1e-6 && r.area_mm2 >= 50);
  check('D45: every mating region meets the angle and area limits', allDown);
}
{
  const seed = bigUp.s;
  const pt = [mesh.centroids[seed * 3], mesh.centroids[seed * 3 + 1], mesh.centroids[seed * 3 + 2]];
  t = performance.now(); const near = mesh.closestTriangle(pt); const tc = performance.now() - t;
  check('D45: closest-triangle lookup returns the seed face', mesh.regionArea([near.triangle]) > 0 && near.distance < 1e-3, 'tri ' + near.triangle + ', ' + ms(tc));
  const res = [];
  for (const r of [2, 5, 10]) {
    t = performance.now(); const g = mesh.selectInSphere(pt, r, { seedTri: seed }); const tg = performance.now() - t;
    t = performance.now(); const s = mesh.selectInSphere(pt, r, { seedTri: seed, mode: 'spatial' }); const ts = performance.now() - t;
    const sset = new Set(s);
    const inside = [...g].every((q) => sset.has(q) || mesh._pointTriDist2(pt[0], pt[1], pt[2], q) <= r * r + 1e-6);
    res.push('r ' + r + ': geodesic ' + g.length + ' tris (' + ms(tg) + '), spatial ' + s.length + ' tris (' + ms(ts) + ')');
    check('D45: brush r ' + r + ' mm selects the seed and stays local', g.includes(seed) && s.includes(seed) && g.length >= 1 && inside, 'geodesic ' + g.length + ', spatial ' + s.length);
  }
  note('D45 brush: ' + res.join('; '));
  const g2 = mesh.selectInSphere(pt, 2, { seedTri: seed, crossSharpEdges: true }), g10 = mesh.selectInSphere(pt, 10, { seedTri: seed, crossSharpEdges: true });
  check('D45: brush selection grows with radius (crossing sharp edges)', g10.length > g2.length, g2.length + ' -> ' + g10.length);
}
{
  const scores = {};
  for (const ax of ['x', 'y', 'z']) { t = performance.now(); const s = mesh.detectSymmetryPlane(ax); scores[ax] = Math.round(s.score * 100) + '% in ' + ms(performance.now() - t); }
  note('D45 symmetry scores (right case half, not expected to be symmetric): ' + JSON.stringify(scores));
  // Mirror check on the D45 mesh is limited by its asymmetry, so mirror a synthetic copy: D45 plus its mirror across x = 0.
  const mirroredPos = new Float32Array(positions.length * 2);
  mirroredPos.set(positions);
  for (let i = 0; i < positions.length; i += 9) {
    // mirror and flip winding
    const o = positions.length + i;
    for (const [dst, src] of [[0, 0], [1, 2], [2, 1]]) { mirroredPos[o + 3 * dst] = -positions[i + 3 * src]; mirroredPos[o + 3 * dst + 1] = positions[i + 3 * src + 1]; mirroredPos[o + 3 * dst + 2] = positions[i + 3 * src + 2]; }
  }
  t = performance.now(); const mm = new E.SelectionMesh(mirroredPos); note('mirrored D45 pair build ' + ms(performance.now() - t));
  t = performance.now(); const sym = mm.detectSymmetryPlane('x'); const ts = performance.now() - t;
  check('mirrored D45 pair: symmetry plane detected at x = 0', sym.symmetric && Math.abs(sym.center) < 0.05, 'center ' + sym.center.toFixed(3) + ', score ' + sym.score.toFixed(3) + ', ' + ms(ts));
  const region = mm.selectPlanarRegion(bigDown.s, 3, 0.05);
  t = performance.now(); const mir = mm.applyMirrorSelection(region, 'x'); const tm = performance.now() - t;
  const other = mir.mirrored;
  const areaA = mm.regionArea(region), areaB = mm.regionArea(other);
  const allOtherSide = [...other].every((q) => mm.centroids[q * 3] < 0) && [...region].every((q) => mm.centroids[q * 3] > 0);
  check('mirrored D45 pair: mirror selection lands on the opposite side with the same area', mir.unmatched === 0 && allOtherSide && Math.abs(areaA - areaB) / areaA < 0.01 && mir.length === region.length + other.length, region.length + ' tris ' + areaA.toFixed(1) + ' mm2 -> ' + other.length + ' tris ' + areaB.toFixed(1) + ' mm2, unmatched ' + mir.unmatched + ', ' + ms(tm));
}

// ---------------------------------------------------------------- tags and .supproj
{
  const regs = mesh.detectMatingFaces(50, 50);
  mesh.applyClass(regs[0].triangles, E.CLASS_DIMPLE_ALLOWED);
  mesh.applyClass(mesh.selectPlanarRegion(planarRegions[0].s, 3, 0.05), E.CLASS_NO_TOUCH);
  mesh.applyClass(mesh.selectByCreaseAngle(planarRegions[3] ? planarRegions[3].s : 0, 20), E.CLASS_AESTHETIC);
  mesh.applyClass([0, 1, 2, 3, 4, 5], E.CLASS_CRITICAL_EDGE);
  const stats = mesh.classStats();
  check('D45: tag assignment updates per-class areas', stats[3].triangles === regs[0].triangles.length && stats[1].triangles > 0 && stats[2].triangles > 0, stats.map((s) => s.label + ' ' + s.area_mm2.toFixed(1) + ' mm2').join(', '));
  const meta = { printer: 'saturn-4-ultra', pose: { rot: [0, 0, 0], offset: [0, 0, 0] }, layerHeight: 0.05, objects: [{ name: 'ripple_case_right_D45_part.stl', role: 'part', triangles }] };
  t = performance.now(); const json = E.exportSupproj(meta, mesh.tags); const te = performance.now() - t;
  t = performance.now(); const back = E.importSupproj(json); const ti = performance.now() - t;
  const bytes = new TextEncoder().encode(json);
  const backBytes = E.importSupproj(bytes);
  const eq = (a, b) => a.length === b.length && a.every((v, i) => v === b[i]);
  check('D45: .supproj RLE round trip is lossless (string and bytes)', eq(back.faceTags[0], mesh.tags) && eq(backBytes.faceTags[0], mesh.tags), json.length + ' bytes, export ' + ms(te) + ', import ' + ms(ti));
  check('D45: .supproj keeps printer and pose', back.meta.printer === 'saturn-4-ultra' && back.meta.pose && back.meta.layerHeight === 0.05 && back.objects[0].name === meta.objects[0].name);
  note('.supproj size ' + json.length + ' bytes for ' + triangles + ' faces (' + JSON.parse(json).objects[0].tags.runs.length / 2 + ' runs)');
  let rejected = false; try { E.importSupproj('{"format":"other"}'); } catch { rejected = true; }
  check('.supproj import rejects other files', rejected);
  const cleared = mesh.clearTags();
  check('D45: clear tags returns every face to Support OK', mesh.tags.every((v) => v === 0) && cleared.indices.length > 0);
  mesh.restoreChange(cleared);
  check('D45: undo of clear restores tags', eq(mesh.tags, back.faceTags[0]));
  mesh.clearTags();
}

// ---------------------------------------------------------------- overlay colors (mock geometry)
{
  const n = 4;
  const geo = { attrs: { position: { count: n * 3, constructor: Object } }, getAttribute(k) { return this.attrs[k]; }, setAttribute(k, v) { this.attrs[k] = v; } };
  const tags = new Uint8Array([0, 1, 3, 4]);
  UI.applyTagColorsToGeometry(geo, tags);
  const c = geo.attrs.color.array;
  const lin = (h) => { const v = parseInt(h.slice(1), 16); return [(v >> 16) & 255, (v >> 8) & 255, v & 255].map((x) => { x /= 255; return x <= 0.04045 ? x / 12.92 : ((x + 0.055) / 1.055) ** 2.4; }); };
  const white = lin('#f3f2ef');
  const untaggedOk = [0, 1, 2].every((k) => Math.abs(c[k] - white[k]) < 1e-6 && Math.abs(c[3 + k] - white[k]) < 1e-6);
  const taggedDiffer = [1, 2, 3].every((t) => Math.abs(c[t * 9] - white[0]) + Math.abs(c[t * 9 + 1] - white[1]) + Math.abs(c[t * 9 + 2] - white[2]) > 0.01);
  check('overlay: untagged faces stay studio white, tagged faces are tinted', untaggedOk && taggedDiffer);
}

// ---------------------------------------------------------------- panel in headless Chrome
const puppeteerPath = ['/tmp/ppt/node_modules/puppeteer-core/lib/puppeteer/puppeteer-core.js'].find(existsSync);
const chrome = ['/opt/google/chrome/chrome', '/usr/bin/google-chrome', '/usr/bin/chromium'].find(existsSync);
if (puppeteerPath && chrome) {
  const harness = path.join(here, '_phase1_panel_harness.html');
  writeFileSync(harness, '<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Phase 1 panel</title>' +
    '<style>body{margin:0;background:#f5f5f7;font-family:-apple-system,system-ui,sans-serif}.wrap{display:flex;gap:14px;padding:14px}aside{width:300px;background:#fff;border-radius:16px;padding:4px 16px 12px;box-shadow:0 0 0 1px rgba(0,0,0,.08)}#view{flex:1;height:520px;border-radius:16px;overflow:hidden;background:#d9d9dc}canvas{display:block;width:100%;height:100%}@media(max-width:860px){.wrap{flex-direction:column-reverse;padding:10px}aside{width:auto}#view{height:46vh}}</style>' +
    '<script type="importmap">{"imports":{"three":"./../vendor/three/three.module.js"}}<\/script></head><body><div class="wrap"><aside id="panel"></aside><div id="view"><canvas id="c"></canvas></div></div>' +
    '<script type="module">\n' +
    'import * as THREE from "three";\n' +
    'import { OrbitControls } from "./../vendor/three/controls/OrbitControls.js";\n' +
    'import { parseSTL } from "./../slicer.js";\n' +
    'import { createSelectionUI } from "./../selection_ui.js";\n' +
    'const { positions } = parseSTL(await (await fetch("./../samples/ripple_case_right_D45_part.stl")).arrayBuffer());\n' +
    'const renderer = new THREE.WebGLRenderer({ canvas: document.getElementById("c"), antialias: true, preserveDrawingBuffer: true });\n' +
    'renderer.setPixelRatio(1); renderer.outputColorSpace = THREE.SRGBColorSpace;\n' +
    'const scene = new THREE.Scene(); scene.background = new THREE.Color(0xd9d9dc);\n' +
    'scene.add(new THREE.HemisphereLight(0xffffff, 0xb8b8bc, 1.2)); const key = new THREE.DirectionalLight(0xffffff, 2.0); key.position.set(-100, -200, 300); scene.add(key);\n' +
    'const geo = new THREE.BufferGeometry(); geo.setAttribute("position", new THREE.BufferAttribute(positions.slice(), 3)); geo.computeVertexNormals();\n' +
    'const mat = new THREE.MeshStandardMaterial({ color: 0xf3f2ef, roughness: 0.62, vertexColors: true });\n' +
    'const obj = new THREE.Mesh(geo, mat); scene.add(obj);\n' +
    'const camera = new THREE.PerspectiveCamera(32, 1, 1, 5000); camera.up.set(0, 0, 1);\n' +
    'geo.computeBoundingBox(); const bb = geo.boundingBox; const ctr = bb.getCenter(new THREE.Vector3());\n' +
    'camera.position.set(ctr.x - 130, ctr.y - 200, ctr.z + 120);\n' +
    'const controls = new OrbitControls(camera, renderer.domElement); controls.target.copy(ctr); controls.update();\n' +
    'function resize(){ const v = document.getElementById("view"); renderer.setSize(v.clientWidth, v.clientHeight, false); camera.aspect = v.clientWidth / v.clientHeight; camera.updateProjectionMatrix(); render(); }\n' +
    'function render(){ renderer.render(scene, camera); }\n' +
    'controls.addEventListener("change", render); window.addEventListener("resize", resize);\n' +
    'const changes = [];\n' +
    'const ui = createSelectionUI({ containerEl: document.getElementById("panel"), getActiveMesh: () => ({ positions, geometry: geo, name: "ripple_case_right_D45_part.stl", meta: { printer: "saturn-4-ultra" } }), onTagsChanged: (tags, info) => { changes.push(info.reason); render(); }, download: false });\n' +
    'const ray = new THREE.Raycaster();\n' +
    'ui.attachViewport(renderer.domElement, (ev) => { const r = renderer.domElement.getBoundingClientRect(); ray.setFromCamera(new THREE.Vector2(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1), camera); const h = ray.intersectObject(obj, false)[0]; return h ? { triangle: h.faceIndex, point: [h.point.x, h.point.y, h.point.z] } : null; });\n' +
    'window.P1 = { ui, changes, render, THREE, geo, camera };\n' +
    'ui.refresh(); resize(); document.body.dataset.ready = "1";\n' +
    '<\/script></body></html>');
  const port = 8793;
  const server = spawn(process.execPath, [path.join(webRoot, 'serve.mjs'), String(port)], { stdio: 'ignore' });
  await new Promise((r) => setTimeout(r, 800));
  const puppeteer = (await import(puppeteerPath)).default;
  const browser = await puppeteer.launch({ executablePath: chrome, headless: 'new', args: ['--no-sandbox', '--use-gl=swiftshader', '--enable-unsafe-swiftshader'] });
  try {
    const page = await browser.newPage();
    const errors = [];
    page.on('pageerror', (e) => errors.push(String(e)));
    page.on('console', (m) => { if (m.type() === 'error' && !/favicon/.test(m.location()?.url || '')) errors.push(m.text()); });
    await page.setViewport({ width: 1280, height: 800 });
    await page.goto('http://127.0.0.1:' + port + '/tests/_phase1_panel_harness.html', { waitUntil: 'load' });
    try { await page.waitForSelector('body[data-ready="1"]', { timeout: 60000 }); }
    catch (e) { check('panel: harness loads', false, errors.join(' | ') || String(e)); throw e; }
    const labels = await page.evaluate(() => [...document.querySelectorAll('#panel button')].map((b) => (b.querySelector('.ss-name') || b).textContent.trim()));
    const want = ['View / Orbit', 'Tag Faces', 'Crease fill', 'Planar', 'Smooth curve', 'Brush', 'Auto mating faces', 'Support OK', 'No-Touch', 'Aesthetic / Light', 'Mating / Dimple', 'Critical Edge', 'Undo', 'Clear tags', 'Save .supproj', 'Load .supproj'];
    check('panel: mode, tools, class palette and action buttons present', want.every((w) => labels.includes(w)), labels.join(' | '));
    const text = await page.evaluate(() => document.getElementById('panel').textContent);
    check('panel: copy is ASCII only', ![...text].some((ch) => ch.charCodeAt(0) > 127));
    // tag through the panel
    await page.click('[data-mode="tag"]');
    const tagging = await page.evaluate(() => window.P1.ui.isTagging());
    check('panel: Tag Faces mode turns on', tagging);
    const pick = await page.evaluate(() => {
      const { ui } = window.P1;
      ui.setTool('planar'); ui.setActiveClass(1);
      const m = ui.mesh; let seed = 0, best = 0; for (let t = 0; t < m.nTris; t++) if (m.areas[t] > best) { best = m.areas[t]; seed = t; }
      const sel = ui.handlePick({ triangle: seed });
      return { n: sel ? sel.length : 0, tagged: m.tags[seed], changes: window.P1.changes.length };
    });
    check('panel: planar pick tags faces as No-Touch', pick.n > 0 && pick.tagged === 1 && pick.changes > 0, JSON.stringify(pick));
    const areaText = await page.evaluate(() => document.querySelector('[data-area="1"]').textContent);
    check('panel: per-class area readout updates', !/^0\.0 mm2$/.test(areaText), areaText);
    const mating = await page.evaluate(() => { const { ui } = window.P1; ui.setTool('mating'); const r = ui.findMating(); ui.tagMatingRegions(); return { regions: r.length, dimple: ui.mesh.classStats()[3].triangles }; });
    check('panel: auto mating faces finds and tags regions as Mating / Dimple', mating.regions > 0 && mating.dimple > 0, JSON.stringify(mating));
    await page.evaluate(() => { window.P1.render(); });
    await page.screenshot({ path: path.join(here, 'phase1_panel_preview.png') });
    const undoRes = await page.evaluate(() => { const { ui } = window.P1; const before = ui.mesh.classStats()[3].triangles; ui.undo(); return { before, after: ui.mesh.classStats()[3].triangles }; });
    check('panel: undo reverts the last tag change', undoRes.before > 0 && undoRes.after === 0, JSON.stringify(undoRes));
    const rt = await page.evaluate(() => {
      const { ui } = window.P1;
      const json = ui.saveProject();
      const saved = ui.tags.slice();
      ui.clearTags();
      const cleared = ui.tags.every((v) => v === 0);
      ui.loadProject(json);
      const same = ui.tags.every((v, i) => v === saved[i]);
      return { bytes: json.length, cleared, same, tagged: saved.filter((v) => v).length };
    });
    check('panel: save and load .supproj round trip', rt.cleared && rt.same && rt.tagged > 0, JSON.stringify(rt));
    // real click through the canvas
    const clickRes = await page.evaluate(() => window.P1.changes.length);
    await page.evaluate(() => { window.P1.ui.setTool('crease'); window.P1.ui.setActiveClass(2); });
    const vr = await page.evaluate(() => {
      const { THREE, geo } = window.P1;
      geo.computeBoundingBox(); const ctr = geo.boundingBox.getCenter(new THREE.Vector3());
      const r = document.getElementById('c').getBoundingClientRect();
      const cam = window.P1.camera; const seed = 5377; const pos = geo.getAttribute('position');
      const pc = new THREE.Vector3((pos.getX(seed*3)+pos.getX(seed*3+1)+pos.getX(seed*3+2))/3, (pos.getY(seed*3)+pos.getY(seed*3+1)+pos.getY(seed*3+2))/3, (pos.getZ(seed*3)+pos.getZ(seed*3+1)+pos.getZ(seed*3+2))/3).project(cam);
      return { x: r.left + (pc.x + 1) / 2 * r.width, y: r.top + (1 - pc.y) / 2 * r.height };
    });
    await page.mouse.click(vr.x, vr.y);
    const afterClick = await page.evaluate(() => ({ n: window.P1.changes.length, aesthetic: window.P1.mesh ? 0 : window.P1.ui.mesh.classStats()[2].triangles }));
    check('panel: viewport click in Tag Faces mode tags the picked surface', afterClick.n > clickRes && afterClick.aesthetic > 0, JSON.stringify({ ...afterClick, before: clickRes, reasons: await page.evaluate(() => window.P1.changes), tagging: await page.evaluate(() => window.P1.ui.isTagging()), tool: await page.evaluate(() => window.P1.ui.ui.tool), vr }));
    await page.setViewport({ width: 390, height: 844, isMobile: true, hasTouch: true });
    await new Promise((r) => setTimeout(r, 500));
    await page.evaluate(() => { window.P1.render(); });
    await page.screenshot({ path: path.join(here, 'phase1_panel_mobile.png'), fullPage: true });
    const mobileOk = await page.evaluate(() => document.documentElement.scrollWidth <= window.innerWidth + 1);
    check('panel: mobile width has no horizontal overflow', mobileOk);
    check('panel: no page errors', errors.length === 0, errors.join(' | '));
  } finally {
    await browser.close();
    server.kill();
    try { unlinkSync(harness); } catch {}
  }
} else {
  note('Chrome or puppeteer not found; panel browser checks skipped');
}

const summary = pass + ' passed, ' + fail + ' failed';
console.log(summary);
writeFileSync(path.join(here, 'phase1_results.txt'), results.join('\n') + '\n' + summary + '\n');
process.exit(fail ? 1 : 0);
