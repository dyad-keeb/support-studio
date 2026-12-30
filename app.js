// app.js - Support Studio: viewer, plate, transforms, slicing, export, surface tagging (Phase 1), peel risk (Phase 2), support generation (Phase 3).
// Printer frame: origin at the front-left LCD corner, +X right, +Y back (vat hinge), Z up. Units mm.
import * as THREE from 'three';
import { OrbitControls } from './vendor/three/controls/OrbitControls.js';
import { PRINTERS, LCD_MM, DEFAULT_PRINTER_ID, PRINTER_PIXEL_PITCH_MM } from './presets.js';
import { preferredFaceAngleDeg } from './engine/face_angle.js';
import { saveSession, loadSession, clearSession } from './session.js';
import { parseSTL, writeBinarySTL, boundsOf, transformPositions, createSliceRunner } from './slicer.js';
import { buildSelectionMesh, rleEncodeTags, rleDecodeTags } from './selection_engine.js';
import { createSelectionUI, applyTagColorsToGeometry } from './selection_ui.js';
import { createPeelUI, MARGIN_COLORS } from './peel_ui.js';
import { createSupportUI } from './support_ui.js';
import { build3MF, buildReadinessSummary } from './engine/threemf_exporter.js';
import { carveSubflushDimples } from './engine/subflush_dimple.js';
import { createTouchupSession, deleteTip, addTip, cycleTipGrade, undoTouchup, resetTouchup, rebuildTouchup, touchupStatusText } from './engine/support_touchup.js';
import { calibrationStore } from './calibration_store.js';
import { toPeelSimParams } from './engine/calibration_profile.js';
import { createAutoPoseUI } from './autopose_ui.js';
import { createPlateLayoutUI } from './plate_ui.js';
import { createMonteCarloUI } from './mc_ui.js';
import { selfHealZBands } from './engine/confidence_optimizer.js';
import { subsampleForAnalysis, subsamplePairForAnalysis } from './engine/mesh_subsample.js';
import { detectMeshLocalMinima } from './engine/slice_tips.js';

const $ = (id) => document.getElementById(id);
const DEG = Math.PI / 180;

const COLORS = {
  background: 0xd9d9dc,
  part: 0xf3f2ef,
  support: 0xe8863a,
  overhang: 0xc8553d,
  plate: 0xc9c9cd,
  lcd: 0xd2d2d6,
  slice: 0x2f6fb5,
};

// ---------------------------------------------------------------- state
const state = {
  printer: PRINTERS.find((p) => p.id === DEFAULT_PRINTER_ID),
  objects: [],          // { id, name, role: 'part'|'support', positions, mesh, base: Matrix4 (load placement), user: {rot:[x,y,z] deg, offset:[x,y,z] mm} }
  selected: null,
  layerHeight: 0.05,
  overhangAngleDeg: 45,
  slice: null,
  sliceLayer: 0,
  sliceMs: 0,
  sliceVersion: 0,
  peelRisk: null,       // Phase 2 hook: Float32Array per layer
};
let nextId = 1;

// ---------------------------------------------------------------- plate geometry
// The printable area is the LCD. For the Saturn 4 Ultra the LCD (218.88 x 122.88) sits centered in the measured
// 233 x 142 mm film window. Other presets only give the window, so their LCD is estimated with the same offsets.
function plateDims(p) {
  const lcd = LCD_MM[p.id];
  if (lcd) return { lcdLong: lcd.long, lcdShort: lcd.short, winLong: p.L_long_mm, winShort: p.L_short_mm, lcdKnown: true };
  return { lcdLong: p.L_long_mm - 14.12, lcdShort: p.L_short_mm - 19.12, winLong: p.L_long_mm, winShort: p.L_short_mm, lcdKnown: false };
}

// ---------------------------------------------------------------- three.js scene
const viewport = $('viewport');
const renderer = new THREE.WebGLRenderer({ canvas: $('view3d'), antialias: true, preserveDrawingBuffer: true });
const isMobileViewport = () => window.matchMedia('(max-width: 860px)').matches || /iPhone|iPad|iPod|Android/i.test(navigator.userAgent || '') || (navigator.platform === 'MacIntel' && navigator.maxTouchPoints > 1);
const maxPixelRatio = () => (isMobileViewport() ? 1.5 : 2);
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, maxPixelRatio()));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.05;
renderer.outputColorSpace = THREE.SRGBColorSpace;

const scene = new THREE.Scene();
scene.background = new THREE.Color(COLORS.background);
let camera = new THREE.PerspectiveCamera(32, 1, 1, 5000);
camera.up.set(0, 0, 1);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = false;
controls.touches = { ONE: THREE.TOUCH.ROTATE, TWO: THREE.TOUCH.DOLLY_PAN };
renderer.domElement.style.touchAction = 'none';

scene.add(new THREE.HemisphereLight(0xffffff, 0xb8b8bc, 1.1));
const key = new THREE.DirectionalLight(0xffffff, 2.2);
key.position.set(-160, -220, 320);
key.castShadow = true;
key.shadow.mapSize.set(2048, 2048);
key.shadow.camera.near = 10; key.shadow.camera.far = 1200;
key.shadow.camera.left = -220; key.shadow.camera.right = 220; key.shadow.camera.top = 220; key.shadow.camera.bottom = -220;
key.shadow.bias = -0.0004;
key.shadow.radius = 6;
scene.add(key);
const fill = new THREE.DirectionalLight(0xffffff, 0.6);
fill.position.set(240, 120, 180);
scene.add(fill);

const plateGroup = new THREE.Group();
scene.add(plateGroup);
const modelGroup = new THREE.Group();
scene.add(modelGroup);

const partMat = new THREE.MeshStandardMaterial({ color: COLORS.part, roughness: 0.62, metalness: 0.0, vertexColors: true });
const supportMat = new THREE.MeshStandardMaterial({ color: COLORS.support, roughness: 0.55, metalness: 0.0 });

// slice plane + slice lines
const slicePlane = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ color: 0x6f9fd8, transparent: true, opacity: 0.13, side: THREE.DoubleSide, depthWrite: false }));
slicePlane.visible = false;
scene.add(slicePlane);
const sliceLines = new THREE.LineSegments(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: COLORS.slice, depthTest: false, transparent: true, opacity: 0.95 }));
sliceLines.renderOrder = 5;
sliceLines.visible = false;
scene.add(sliceLines);

// ---------------------------------------------------------------- vertex-color overlay manager
// Overhangs (Pose), surface tags (Tag) and the peel stress heatmap (Peel) all write per-vertex colors on the part.
// Exactly one mode paints at a time; 'plain' restores the studio white part. Supports always stay warm orange.
const overlay = { mode: 'overhangs', tagPreview: null, peel: null, peelZ: null, confidence: null, confidenceOn: false };
const OVERLAY_LABEL = { overhangs: 'Overhang faces', tags: 'Surface tags', peel: 'Peel stress', confidence: '', plain: '' };

function lin(hex) { return new THREE.Color(hex); }
const PEEL_BAND = { pass: lin(MARGIN_COLORS.pass), warn: lin(MARGIN_COLORS.warn), stop: lin(MARGIN_COLORS.stop) };
function peelBandOf(m) { return !Number.isFinite(m) ? null : m >= 3 ? 'pass' : m >= 1 ? 'warn' : 'stop'; }

function fillFlat(col, n, c) { for (let v = 0; v < n; v++) { col[v * 3] = c.r; col[v * 3 + 1] = c.g; col[v * 3 + 2] = c.b; } }

function paintOverhangs(o, col) {
  const base = lin(o.role === 'support' ? COLORS.support : COLORS.part);
  const over = lin(COLORS.overhang);
  const showOver = $('showOverhang').checked && o.role === 'part' && o.overhangMask;
  const n = o.positions.length / 3;
  for (let v = 0; v < n; v++) {
    const c = showOver && o.overhangMask[Math.floor(v / 3)] ? over : base;
    col[v * 3] = c.r; col[v * 3 + 1] = c.g; col[v * 3 + 2] = c.b;
  }
}

// Peel stress on the part: each vertex takes the margin color of nearby support contacts. Contacts close to the
// scrubbed Z weigh more, so scrubbing the timeline moves the colored band up and down the part.
// Contacts are binned on a 2D grid so each vertex only checks contacts within reach (fast on 450k-face parts).
function contactGrid(c, cell) {
  if (c._grid && c._grid.cell === cell) return c._grid;
  const map = new Map();
  const key = (ix, iy) => ix * 100003 + iy;
  for (let k = 0; k < c.count; k++) {
    const ix = Math.floor(c.longMm[k] / cell), iy = Math.floor(c.shortMm[k] / cell), kk = key(ix, iy);
    if (!map.has(kk)) map.set(kk, []);
    map.get(kk).push(k);
  }
  const g = { cell, map, key };
  try { Object.defineProperty(c, '_grid', { value: g, writable: true, configurable: true }); } catch (e) { /* ignore */ }
  return g;
}

function paintPeelPart(o, col) {
  const base = lin(COLORS.part);
  const n = o.positions.length / 3;
  fillFlat(col, n, base);
  const res = overlay.peel;
  const c = res && res.contacts;
  if (!c || !c.count) return;
  const wp = worldPositions(o);
  const zSel = overlay.peelZ === null ? NaN : overlay.peelZ;
  const reach = 7, zReach = 6, r2 = reach * reach;
  const g = contactGrid(c, reach);
  const cl = c.longMm, cs = c.shortMm, cz = c.zMm, cm = c.margin;
  // one color per triangle (from its centroid), written to its three vertices
  for (let t = 0; t + 2 < n; t += 3) {
    const i0 = t * 3, i1 = i0 + 3, i2 = i0 + 6;
    const x = (wp[i0] + wp[i1] + wp[i2]) / 3, y = (wp[i0 + 1] + wp[i1 + 1] + wp[i2 + 1]) / 3, z = (wp[i0 + 2] + wp[i1 + 2] + wp[i2 + 2]) / 3;
    const ix = Math.floor(x / reach), iy = Math.floor(y / reach);
    let bestW = 0, bestC = -1;
    for (let dx = -1; dx <= 1; dx++) for (let dy = -1; dy <= 1; dy++) {
      const list = g.map.get((ix + dx) * 100003 + iy + dy);
      if (list === undefined) continue;
      for (let q = 0; q < list.length; q++) {
        const k = list[q];
        const ddx = x - cl[k], ddy = y - cs[k], dz = z - cz[k];
        const d2 = ddx * ddx + ddy * ddy + 0.64 * dz * dz;
        if (d2 >= r2) continue;
        let w = 1 - Math.sqrt(d2) / reach;
        if (zSel === zSel) { const a = Math.abs(cz[k] - zSel); w *= 0.25 + 0.75 * (a < zReach ? 1 - a / zReach : 0); }
        if (w > bestW) { bestW = w; bestC = k; }
      }
    }
    if (bestC < 0) continue;
    const m = cm[bestC];
    if (!Number.isFinite(m)) continue;
    const tc = m >= 3 ? PEEL_BAND.pass : m >= 1 ? PEEL_BAND.warn : PEEL_BAND.stop;
    const a = bestW * 0.9;
    const rr = base.r + (tc.r - base.r) * a, gg = base.g + (tc.g - base.g) * a, bb = base.b + (tc.b - base.b) * a;
    col[i0] = rr; col[i0 + 1] = gg; col[i0 + 2] = bb;
    col[i1] = rr; col[i1 + 1] = gg; col[i1 + 2] = bb;
    col[i2] = rr; col[i2 + 1] = gg; col[i2 + 2] = bb;
  }
}

// Confidence heatmap: each part triangle takes the Monte Carlo survival color at its height.
const CONF_COLORS = { high: lin(0x3b9a62), mid: lin(0xd89a2b), low: lin(0xd96a2b), crit: lin(0xc93b3b) };
function confProbAtZ(prof, z) {
  if (z <= prof[0].zMm) return prof[0].successProb;
  const last = prof[prof.length - 1];
  if (z >= last.zMm) return last.successProb;
  for (let i = 1; i < prof.length; i++) {
    if (z <= prof[i].zMm) {
      const a = prof[i - 1], b = prof[i];
      const t = b.zMm > a.zMm ? (z - a.zMm) / (b.zMm - a.zMm) : 0;
      return a.successProb + (b.successProb - a.successProb) * t;
    }
  }
  return last.successProb;
}
function paintConfidencePart(o, col) {
  const prof = (overlay.confidence || []).filter((e) => e && Number.isFinite(e.zMm) && Number.isFinite(e.successProb)).slice().sort((a, b) => a.zMm - b.zMm);
  const n = o.positions.length / 3;
  if (!prof.length) { fillFlat(col, n, lin(COLORS.part)); return; }
  const wp = worldPositions(o);
  for (let t = 0; t + 2 < n; t += 3) {
    const i0 = t * 3;
    const z = (wp[i0 + 2] + wp[i0 + 5] + wp[i0 + 8]) / 3;
    const p = confProbAtZ(prof, z);
    const c = p >= 0.9 ? CONF_COLORS.high : p >= 0.7 ? CONF_COLORS.mid : p >= 0.4 ? CONF_COLORS.low : CONF_COLORS.crit;
    for (let k = 0; k < 3; k++) { col[i0 + k * 3] = c.r; col[i0 + k * 3 + 1] = c.g; col[i0 + k * 3 + 2] = c.b; }
  }
}

function setBaseColors(o) {
  const geo = o.mesh.geometry;
  const n = o.positions.length / 3;
  o.mesh.material = o.role === 'support' ? supportMat : partMat;
  const mode = overlay.mode;
  if (mode === 'tags' && o.role === 'part' && o === tagTarget()) {
    applyTagColorsToGeometry(geo, currentTags(o), { preview: overlay.tagPreview });
    return;
  }
  let col = geo.getAttribute('color');
  if (!col || col.count !== n || !(col.array instanceof Float32Array)) { col = new THREE.BufferAttribute(new Float32Array(n * 3), 3); geo.setAttribute('color', col); }
  const arr = col.array;
  if (o.role === 'support') fillFlat(arr, n, lin(COLORS.support));
  else if (mode === 'overhangs') paintOverhangs(o, arr);
  else if (mode === 'peel') paintPeelPart(o, arr);
  else if (mode === 'confidence') paintConfidencePart(o, arr);
  else fillFlat(arr, n, lin(COLORS.part));
  col.needsUpdate = true;
}

function applyOverlay() {
  for (const o of state.objects) setBaseColors(o);
  const label = OVERLAY_LABEL[overlay.mode] || '';
  const tag = $('overlayTag');
  if (tag) {
    if (overlay.mode === 'confidence' && state.objects.length) {
      tag.innerHTML = '<span class="conflegend"><span>Confidence:</span>' +
        '<i style="background:#3b9a62"></i><span>&gt;=90%</span>' +
        '<i style="background:#d89a2b"></i><span>70-89%</span>' +
        '<i style="background:#d96a2b"></i><span>40-69%</span>' +
        '<i style="background:#c93b3b"></i><span>&lt;40%</span></span>';
      tag.hidden = false;
    } else {
      tag.textContent = label;
      tag.hidden = !label || !state.objects.length;
    }
  }
  const st = $('overlayStatus');
  if (st) st.textContent = label ? 'Showing: ' + label.toLowerCase() + '. Each tab shows its own colors.' : 'Plain studio colors.';
  requestRender();
}

function setOverlayMode(mode) { overlay.mode = mode; applyOverlay(); }

function overlayModeForTab(tab) {
  if (tab === 'pose') return 'overhangs';
  if (tab === 'tag') return 'tags';
  if (tab === 'peel') return confidenceOverlayActive() ? 'confidence' : peelUI && peelUI.result && peelUI.elements.heatChk.checked ? 'peel' : 'plain';
  return 'plain';
}

function buildPlate() {
  while (plateGroup.children.length) { const c = plateGroup.children.pop(); c.geometry?.dispose(); }
  const d = plateDims(state.printer);
  const cx = d.lcdLong / 2, cy = d.lcdShort / 2;
  // film window outline
  const wx0 = cx - d.winLong / 2, wx1 = cx + d.winLong / 2, wy0 = cy - d.winShort / 2, wy1 = cy + d.winShort / 2;
  const winPts = [wx0, wy0, 0, wx1, wy0, 0, wx1, wy0, 0, wx1, wy1, 0, wx1, wy1, 0, wx0, wy1, 0, wx0, wy1, 0, wx0, wy0, 0].map((v, i) => (i % 3 === 2 ? -0.05 : v));
  const winGeo = new THREE.BufferGeometry();
  winGeo.setAttribute('position', new THREE.Float32BufferAttribute(winPts, 3));
  plateGroup.add(new THREE.LineSegments(winGeo, new THREE.LineBasicMaterial({ color: 0xa9a9ae })));
  // ground under the window
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(d.winLong, d.winShort), new THREE.MeshStandardMaterial({ color: 0xd4d4d8, roughness: 0.95 }));
  ground.position.set(cx, cy, -0.12);
  ground.receiveShadow = true;
  plateGroup.add(ground);
  // LCD / build plate
  const plate = new THREE.Mesh(new THREE.BoxGeometry(d.lcdLong, d.lcdShort, 2), new THREE.MeshStandardMaterial({ color: COLORS.plate, roughness: 0.55, metalness: 0.25 }));
  plate.position.set(cx, cy, -1.0);
  plate.receiveShadow = true;
  plateGroup.add(plate);
  const edge = new THREE.LineSegments(new THREE.EdgesGeometry(plate.geometry), new THREE.LineBasicMaterial({ color: 0x9c9ca1 }));
  edge.position.copy(plate.position);
  plateGroup.add(edge);
  // grid on the plate, 10 mm
  const gpts = [];
  for (let x = 0; x <= d.lcdLong + 1e-6; x += 10) gpts.push(x, 0, 0.02, x, d.lcdShort, 0.02);
  for (let y = 0; y <= d.lcdShort + 1e-6; y += 10) gpts.push(0, y, 0.02, d.lcdLong, y, 0.02);
  const gg = new THREE.BufferGeometry();
  gg.setAttribute('position', new THREE.Float32BufferAttribute(gpts, 3));
  const gridLines = new THREE.LineSegments(gg, new THREE.LineBasicMaterial({ color: 0xbdbdc2 }));
  gridLines.name = 'plateGrid';
  plateGroup.add(gridLines);
  // front marker: the front edge is the side away from the vat hinge
  updatePlateInfo(d);
  slicePlane.scale.set(d.winLong, d.winShort, 1);
  slicePlane.position.set(cx, cy, 0);
}

function updatePlateInfo(d) {
  const p = state.printer;
  $('plateInfo').innerHTML = [
    ['Printer', p.name],
    ['Vat window L_long', d.winLong + ' mm'],
    ['Vat window L_short', d.winShort + ' mm'],
    ['Build plate (LCD)', d.lcdLong.toFixed(2) + ' x ' + d.lcdShort.toFixed(2) + ' mm' + (d.lcdKnown ? '' : ' (estimated)')],
    ['Wall height', p.wall_mm + ' mm'],
    ['Film', String(p.film || '').toUpperCase()],
  ].map(([k, v]) => '<div><dt>' + k + '</dt><dd>' + v + '</dd></div>').join('');
  $('viewLabel').textContent = p.name + '. +Y is the back, by the vat hinge.';
}

function defaultCamera() {
  const d = plateDims(state.printer);
  const cx = d.lcdLong / 2, cy = d.lcdShort / 2;
  controls.target.set(cx, cy, 22);
  // 3/4 view from the front left, slightly above
  camera.position.set(cx - 190, cy - 300, 210);
  camera.updateProjectionMatrix();
  controls.update();
}

let renderQueued = false;
let renderCount = 0;
function requestRender() {
  if (renderQueued) return;
  if (typeof document !== 'undefined' && document.visibilityState === 'hidden') return;
  renderQueued = true;
  requestAnimationFrame(() => {
    renderQueued = false;
    if (document.visibilityState === 'hidden') return;
    renderCount++;
    renderer.render(scene, camera);
  });
}
document.addEventListener('visibilitychange', () => { if (document.visibilityState === 'visible') requestRender(); });
controls.addEventListener('change', requestRender);

function resize() {
  const w = viewport.clientWidth, h = viewport.clientHeight;
  renderer.setSize(w, h, false);
  camera.aspect = w / Math.max(1, h);
  camera.updateProjectionMatrix();
  drawSlice2D(); drawChart();
  requestRender();
}
window.addEventListener('resize', resize);

// ---------------------------------------------------------------- objects
// A file counts as supports only by a clear suffix: name_support.stl, name-supports.stl, support.stl, supports.stl.
// Broad substrings (for example "support" in the middle of a part name) never decide the role.
function isSupportFilename(name) {
  const base = String(name || '').replace(/\.stl$/i, '').trim();
  return /^(.*[_-])?supports?$/i.test(base);
}
// With no part on the plate, any opened STL is the part, whatever its name. Only once a part is loaded can a
// later file with a support suffix join as supports.
function roleForUpload(name) {
  const hasPart = state.objects.some((o) => o.role === 'part');
  return hasPart && isSupportFilename(name) ? 'support' : 'part';
}

// Scale is per local axis about the object's own center (UI Stage 3).
function userScale(u) { const s = u && u.scale; return s ? [s[0] || 1, s[1] || 1, s[2] || 1] : [1, 1, 1]; }

function worldMatrix(o) {
  const u = o.user;
  // user rotation about the object's own center, then offset
  const c = o.center;
  const R = new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(u.rot[0] * DEG, u.rot[1] * DEG, u.rot[2] * DEG, 'XYZ'));
  const sc = userScale(u);
  const S = new THREE.Matrix4().makeScale(sc[0], sc[1], sc[2]);
  const T1 = new THREE.Matrix4().makeTranslation(c.x, c.y, c.z);
  const T0 = new THREE.Matrix4().makeTranslation(-c.x, -c.y, -c.z);
  const Off = new THREE.Matrix4().makeTranslation(u.offset[0], u.offset[1], u.offset[2]);
  const m = new THREE.Matrix4().multiply(Off).multiply(T1).multiply(R).multiply(S).multiply(T0).multiply(o.base);
  // Supports carried along with their part (plate XY shift and yaw about Z) get that planar motion on the left.
  if (o.follow) m.premultiply(o.follow);
  return m;
}

function worldPositions(o) {
  if (o.followChunks && o.followChunks.length) return transformPositions(chunkFollowPositions(o), worldMatrix(o).elements);
  return transformPositions(o.positions, worldMatrix(o).elements);
}
// Merged multi-part supports: each part's chunk rides that part's own planar motion.
function chunkFollowPositions(o) {
  const src = o.positions;
  const out = src.slice();
  for (const ch of o.followChunks) {
    if (!ch.matrix || isIdentityMatrix(ch.matrix)) continue;
    const end = Math.min(src.length, ch.start + ch.count);
    const piece = transformPositions(src.subarray(ch.start, end), ch.matrix.elements);
    out.set(piece, ch.start);
  }
  return out;
}
function refreshChunkGeometry(o) {
  const pos = chunkFollowPositions(o);
  const attr = o.mesh.geometry.getAttribute('position');
  if (!attr || attr.array.length !== pos.length) {
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    geo.computeVertexNormals();
    o.mesh.geometry.dispose();
    o.mesh.geometry = geo;
    setBaseColors(o);
  } else {
    attr.array.set(pos);
    attr.needsUpdate = true;
    o.mesh.geometry.computeVertexNormals();
    o.mesh.geometry.computeBoundingSphere();
  }
}

function worldBounds(o) { return boundsOf(worldPositions(o)); }

let syncingSupportFollow = false;
function applyTransform(o) {
  o.mesh.matrixAutoUpdate = false;
  o.mesh.matrix.copy(worldMatrix(o));
  o.mesh.updateMatrixWorld(true);
  o.mesh.visible = objectShown(o);
  // Every part pose change funnels through here, so supports follow the part in the same frame.
  if (!syncingSupportFollow && o.role !== 'support' && typeof syncSupportFollow === 'function') syncSupportFollow();
}

// ---------------------------------------------------------------- supports follow their part
// Generated (and imported) supports live in the plate frame they were built or placed in. When their part
// slides in X/Y or yaws about Z, the same planar rigid motion is applied to the supports, so they stay
// attached and their rafts stay on the plate. Lift (Z) and tilt are not followed: the supports stay on the
// plate and the solve is marked out of date, as before. The motion is always recomputed from the anchor
// pose recorded when the supports were built, never accumulated, so repeated moves and re-solves cannot
// double-apply it.
const supportFollow = { anchorPart: null, anchorMatrix: null, anchorQuat: null, anchorPivot: null };

function recordSupportAnchor(part) {
  if (!part) { supportFollow.anchorPart = null; supportFollow.anchorMatrix = null; supportFollow.anchorQuat = null; supportFollow.anchorPivot = null; return; }
  supportFollow.anchorPart = part;
  supportFollow.anchorMatrix = worldMatrix(part).clone();
  supportFollow.anchorQuat = objectOrientationSafe(part);
  supportFollow.anchorPivot = worldPivotSafe(part);
}
function objectOrientationSafe(o) {
  try { return objectOrientation(o); } catch (e) { return new THREE.Quaternion(); }
}
function worldPivotSafe(o) {
  return new THREE.Vector3(o.center.x + o.user.offset[0], o.center.y + o.user.offset[1], o.center.z + o.user.offset[2]);
}
// Twist of a rotation about the world Z axis (swing-twist decomposition).
function twistAboutZ(q) {
  const n = Math.hypot(q.z, q.w);
  if (n < 1e-9) return new THREE.Quaternion();
  return new THREE.Quaternion(0, 0, q.z / n, q.w / n);
}
// Planar motion that takes the anchor pose to the part's current pose: yaw about Z around the anchor
// pivot, then the pivot's XY shift. Z shift is dropped so rafts stay on the plate.
function planarFollowMatrix(part, anchorQuat, anchorPivot) {
  const qNow = objectOrientationSafe(part);
  const rel = qNow.clone().multiply(anchorQuat.clone().invert());
  const twist = twistAboutZ(rel);
  const pn = worldPivotSafe(part);
  const m = new THREE.Matrix4().makeTranslation(pn.x, pn.y, anchorPivot.z);
  m.multiply(new THREE.Matrix4().makeRotationFromQuaternion(twist));
  m.multiply(new THREE.Matrix4().makeTranslation(-anchorPivot.x, -anchorPivot.y, -anchorPivot.z));
  return m;
}
function isIdentityMatrix(m) {
  if (!m) return true;
  const e = m.elements, I = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
  for (let i = 0; i < 16; i++) if (Math.abs(e[i] - I[i]) > 1e-9) return false;
  return true;
}
function sameMatrix(a, b, tol = 1e-9) {
  if (!a && !b) return true;
  if (!a || !b) return isIdentityMatrix(a || b);
  for (let i = 0; i < 16; i++) if (Math.abs(a.elements[i] - b.elements[i]) > tol) return false;
  return true;
}
// Nearest part to a loose (imported) support, by XY bounds gap.
function nearestPartFor(sup) {
  const parts = state.objects.filter((o) => o.role !== 'support');
  if (!parts.length) return null;
  const sb = worldBounds(sup);
  let best = null, bestD = Infinity;
  for (const p of parts) {
    const pb = worldBounds(p);
    const dx = Math.max(0, pb.min[0] - sb.max[0], sb.min[0] - pb.max[0]);
    const dy = Math.max(0, pb.min[1] - sb.max[1], sb.min[1] - pb.max[1]);
    const d = Math.hypot(dx, dy);
    if (d < bestD) { bestD = d; best = p; }
  }
  return best;
}

// A duplicated support keeps the placement it is shown at: bake its follow into the copy.
function bakeFollowIntoCopy(src, copy) {
  if (!src || !copy || !src.follow) return;
  copy.follow = src.follow.clone();
  const baked = worldPositions(copy);
  copy.follow = null;
  copy.positions = baked;
  copy.base = new THREE.Matrix4();
  copy.user = { rot: [0, 0, 0], offset: [0, 0, 0], scale: [1, 1, 1] };
  const bb = boundsOf(baked);
  copy.center = new THREE.Vector3((bb.min[0] + bb.max[0]) / 2, (bb.min[1] + bb.max[1]) / 2, (bb.min[2] + bb.max[2]) / 2);
  copy.mesh.geometry.setAttribute('position', new THREE.BufferAttribute(baked.slice(), 3));
  copy.mesh.geometry.computeVertexNormals();
  copy.geomEdited = true;
  copy.followOwner = null;
}
function bindLooseSupports() {
  for (const s of state.objects) {
    if (s.role !== 'support' || s.generated) continue;
    if (s.followOwner && state.objects.includes(s.followOwner) && s.followOwner.role !== 'support') continue;
    const owner = nearestPartFor(s);
    s.followOwner = owner;
    if (owner) {
      s.anchorQuat = objectOrientationSafe(owner);
      s.anchorPivot = worldPivotSafe(owner);
      s.anchorMatrix = worldMatrix(owner).clone();
    }
  }
}
function setFollow(o, m) {
  const next = m && !isIdentityMatrix(m) ? m : null;
  if (sameMatrix(o.follow, next)) return false;
  o.follow = next ? next.clone() : null;
  return true;
}
function syncSupportFollow() {
  if (syncingSupportFollow) return;
  syncingSupportFollow = true;
  try {
    let changed = false;
    const genSup = generated.support;
    if (genSup && state.objects.includes(genSup) && genSup.followChunks && genSup.followChunks.length) {
      let dirty = false;
      for (const ch of genSup.followChunks) {
        const owner = ch.part;
        const m = owner && state.objects.includes(owner) && ch.anchorQuat ? planarFollowMatrix(owner, ch.anchorQuat, ch.anchorPivot) : null;
        const next = m && !isIdentityMatrix(m) ? m : null;
        if (!sameMatrix(ch.matrix, next)) { ch.matrix = next ? next.clone() : null; dirty = true; }
      }
      if (genSup.follow) { genSup.follow = null; dirty = true; }
      // Always rewrite the displayed vertices from the canonical mesh so undo, touch-up, and re-slice
      // cannot leave a chunk at its generation-frame coordinates.
      refreshChunkGeometry(genSup);
      if (dirty) changed = true;
    } else if (genSup && state.objects.includes(genSup)) {
      const part = generated.part;
      let m = null;
      if (part && state.objects.includes(part) && supportFollow.anchorPart === part && supportFollow.anchorQuat) {
        m = planarFollowMatrix(part, supportFollow.anchorQuat, supportFollow.anchorPivot);
      }
      if (setFollow(genSup, m)) changed = true;
    }
    bindLooseSupports();
    for (const s of state.objects) {
      if (s.role !== 'support' || s.generated) continue;
      const owner = s.followOwner;
      const m = owner && s.anchorQuat ? planarFollowMatrix(owner, s.anchorQuat, s.anchorPivot) : null;
      if (setFollow(s, m)) changed = true;
    }
    for (const s of state.objects) {
      if (s.role !== 'support') continue;
      s.mesh.matrixAutoUpdate = false;
      s.mesh.matrix.copy(worldMatrix(s));
      s.mesh.updateMatrixWorld(true);
    }
    syncFollowOverlays();
    if (changed) requestRender();
  } finally { syncingSupportFollow = false; }
}
// Overlay markers stored in the generation frame ride the same planar motion as the generated supports.
function generatedFollowMatrix() {
  const s = generated.support;
  return s && state.objects.includes(s) && s.follow ? s.follow : null;
}
function applyGroupFollow(group, m) {
  if (!group) return;
  group.matrixAutoUpdate = false;
  if (m) group.matrix.copy(m); else group.matrix.identity();
  group.matrixWorldNeedsUpdate = true;
  group.updateMatrixWorld(true);
}
function syncFollowOverlays() {
  const m = generatedFollowMatrix();
  applyGroupFollow(dimpleGroup, m);
  for (const child of scene.children) if (child.name === 'peelHeatmapOverlay') applyGroupFollow(child, m);
  try {
   if (problemOverlayGroup) {
    for (const c of problemOverlayGroup.children) {
      if (c.userData.kind !== 'weakContact') continue;
      if (!c.userData.basePos) c.userData.basePos = c.position.clone();
      c.position.copy(c.userData.basePos);
      if (m) c.position.applyMatrix4(m);
    }
   }
  } catch (e) { /* overlay not initialized yet */ }
}

// Stage 2 view state lives below; these defaults apply until it is initialized.
function objectShown(o) {
  if (o.hidden) return false;
  if (o.role === 'support' && (!$('showSupports').checked || viewState.supportVis === 'tips')) return false;
  return true;
}
const viewState = { supportVis: 'opaque', supportOpacity: 0.3, xray: false };

function addObject(name, positions, opts = {}) {
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(positions.slice(), 3));
  geo.computeVertexNormals();
  const role = opts.role || roleFor(name);
  const mesh = new THREE.Mesh(geo, role === 'support' ? supportMat : partMat);
  mesh.castShadow = true; mesh.receiveShadow = true;
  const o = {
    id: nextId++, name, role, positions, mesh,
    base: opts.base ? opts.base.clone() : new THREE.Matrix4(),
    user: opts.user ? JSON.parse(JSON.stringify(opts.user)) : { rot: [0, 0, 0], offset: [0, 0, 0] },
    triangles: positions.length / 9,
  };
  const b = boundsOf(transformPositions(positions, o.base.elements));
  o.center = new THREE.Vector3((b.min[0] + b.max[0]) / 2, (b.min[1] + b.max[1]) / 2, (b.min[2] + b.max[2]) / 2);
  mesh.userData.objectId = o.id;
  o.sourceKey = opts.sourceKey || ('src' + o.id);
  modelGroup.add(mesh);
  state.objects.push(o);
  applyTransform(o);
  setBaseColors(o);
  return o;
}

let loadFiles = (...args) => loadFilesOrig(...args);
async function loadFilesOrig(files, { keepPose = true, triggerAutoRun = false } = {}) {
  cancelAutoRun();
  const loaded = [];
  for (const f of files) {
    const buf = await f.arrayBuffer();
    try {
      const { positions, triangles } = parseSTL(buf);
      if (!triangles) throw new Error('no triangles');
      const o = addObject(f.name, positions, { role: roleForUpload(f.name) });
      o.source = buf;
      loaded.push(o);
    } catch (e) {
      setStatus('Could not read ' + f.name + ': ' + e.message, true);
    }
  }
  if (!loaded.length) return;
  if (!keepPose) for (const o of loaded) dropToPlate(o);
  select(loaded[0].id);
  refreshList();
  onObjectsChanged();
  scheduleSlice();
  scheduleSave();
  if (triggerAutoRun && isAutoRunEnabled()) {
    const firstPart = loaded.find((o) => o.role === 'part');
    if (firstPart) scheduleAutoWorkflow(firstPart);
  }
}

async function loadSample() {
  clearAll(false);
  const names = [['samples/ripple_case_right_D45_part.stl', 'part'], ['samples/ripple_case_right_D45_supports.stl', 'support']];
  let first = null;
  for (const [url, role] of names) {
    const buf = await (await fetch(url)).arrayBuffer();
    const { positions } = parseSTL(buf);
    const o = addObject(url.split('/').pop(), positions, { role });
    o.source = buf;
    first = first || o;
  }
  select(first.id);
  refreshList();
  defaultCamera();
  onObjectsChanged();
  scheduleSlice();
  scheduleSave();
}

function clearAll(reslice = true) {
  cancelAutoRun();
  for (const o of state.objects) { modelGroup.remove(o.mesh); o.mesh.geometry.dispose(); }
  state.objects = [];
  state.selected = null;
  state.slice = null;
  refreshList();
  if (reslice) updateSliceUI();
  onObjectsChanged();
  requestRender();
  scheduleSave();
}

function selected() { return state.objects.find((o) => o.id === state.selected) || null; }

function select(id) {
  state.selected = id;
  refreshList();
  syncTransformInputs();
  if (selectionUI) syncTagTarget();
}

function refreshList() {
  const ul = $('objList');
  if (!state.objects.length) ul.innerHTML = '<li class="empty">No model loaded. Drop an STL on the view, or use Load sample.</li>';
  else ul.innerHTML = state.objects.map((o) => '<li data-id="' + o.id + '" class="' + (o.id === state.selected ? 'sel' : '') + '"><span class="dot" style="background:' + (o.role === 'support' ? '#e8863a' : '#d9d8d3') + '"></span><span class="nm" title="' + escapeHtml(o.name) + '">' + escapeHtml(o.name) + '</span><span class="tri">' + o.triangles.toLocaleString('en-US') + ' tri</span><button type="button" class="rolebtn' + (o.role === 'support' ? ' support' : '') + '" data-role-id="' + o.id + '" title="Switch between part and support" aria-label="' + escapeHtml(o.name) + ' is a ' + (o.role === 'support' ? 'support' : 'part') + '. Click to switch.">' + (o.role === 'support' ? 'Support' : 'Part') + '</button></li>').join('');
  const has = state.objects.length > 0, sel = !!selected();
  for (const id of ['dupBtn', 'delBtn']) $(id).disabled = !sel;
  for (const id of ['clearBtn', 'exportBtn', 'export3mfBtn', 'dropBtn', 'centerBtn', 'resetBtn']) $(id).disabled = !has;
  requestRender();
}

function escapeHtml(s) { return s.replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c])); }

function syncTransformInputs() {
  const o = selected();
  const u = o ? o.user : { rot: [0, 0, 0], offset: [0, 0, 0] };
  ['rotX', 'rotY', 'rotZ'].forEach((id, i) => { $(id).value = +u.rot[i].toFixed(3); $(id).disabled = !o; });
  ['posX', 'posY', 'posZ'].forEach((id, i) => { $(id).value = +u.offset[i].toFixed(3); $(id).disabled = !o; });
}

function readTransformInputs() {
  const o = selected();
  if (!o) return;
  o.user.rot = ['rotX', 'rotY', 'rotZ'].map((id) => parseFloat($(id).value) || 0);
  o.user.offset = ['posX', 'posY', 'posZ'].map((id) => parseFloat($(id).value) || 0);
  applyTransform(o);
  scheduleSlice();
  scheduleSave();
}

function dropToPlate(o) {
  const b = worldBounds(o);
  o.user.offset[2] -= b.min[2];
  applyTransform(o);
}

function centerOnPlate(o) {
  const d = plateDims(state.printer);
  const b = worldBounds(o);
  o.user.offset[0] += d.lcdLong / 2 - (b.min[0] + b.max[0]) / 2;
  o.user.offset[1] += d.lcdShort / 2 - (b.min[1] + b.max[1]) / 2;
  applyTransform(o);
}

function duplicateSelected() {
  const o = selected();
  if (!o) return;
  // duplicate the selected object, and if it is a part, its supports loaded with it stay separate; place to the right if it fits
  const b = worldBounds(o);
  const d = plateDims(state.printer);
  const width = b.max[0] - b.min[0];
  let dx = width + 8;
  if (b.max[0] + dx > d.lcdLong && b.min[0] - dx >= 0) dx = -dx;
  const copy = addObject(o.name.replace(/\.stl$/i, '') + ' copy.stl', o.positions.slice(), { role: o.role, base: o.base, user: o.user, sourceKey: o.sourceKey });
  copy.source = o.source;
  if (o.faceTags) copy.faceTags = o.faceTags.slice();
  bakeFollowIntoCopy(o, copy);
  copy.user.offset[0] += dx;
  applyTransform(copy);
  select(copy.id);
  onObjectsChanged();
  scheduleSlice();
}

// ---------------------------------------------------------------- slicing
const runner = createSliceRunner(new URL('./slicer_worker.js', import.meta.url));
let sliceTimer = null;
let sliceRunning = false;
let sliceStale = false;

// While a re-slice is pending or running, hide the old 3D slice outline and blank the
// island counts so a stale outline from the previous pose is never shown as current.
function markSliceStale() {
  if (sliceStale) return;
  sliceStale = true;
  slicePlane.visible = false;
  sliceLines.visible = false;
  $('layerIslands').textContent = '-';
  for (const row of $('summary').children) {
    const dt = row.querySelector('dt');
    if (dt && dt.textContent === 'Islands above plate') { const dd = row.querySelector('dd'); if (dd) dd.textContent = '-'; }
  }
  requestRender();
}

function scheduleSlice() {
  clearTimeout(sliceTimer);
  if (state.objects.length && state.slice) markSliceStale();
  sliceTimer = setTimeout(() => { sliceTimer = null; runSlice(); }, 120);
}

// Resolves once no slice is scheduled or running (used by the auto workflow before it reports done).
async function waitForSliceIdle() {
  for (let guard = 0; guard < 2000; guard++) {
    if (sliceTimer) { await new Promise((r) => setTimeout(r, 40)); continue; }
    if (sliceRunning) { await new Promise((r) => setTimeout(r, 40)); continue; }
    return;
  }
}

function combinedWorldPositions() {
  const objs = state.objects.filter((o) => !(o.role === 'support' && !$('showSupports').checked));
  const n = objs.reduce((a, o) => a + o.positions.length, 0);
  const out = new Float32Array(n);
  const ranges = [];
  let off = 0;
  for (const o of objs) {
    out.set(worldPositions(o), off);
    ranges.push({ o, start: off / 9, count: o.positions.length / 9 });
    off += o.positions.length;
  }
  return { positions: out, ranges };
}

let sliceRunCount = 0;
async function runSlice() {
  sliceRunCount++;
  sliceRunning = true;
  try {
    await runSliceInner();
  } finally {
    sliceRunCount--;
    sliceRunning = sliceRunCount > 0;
  }
}

async function runSliceInner() {
  const version = ++state.sliceVersion;
  if (!state.objects.length) { state.slice = null; sliceStale = false; updateSliceUI(); return; }
  setStatus('Slicing...');
  const { positions, ranges } = combinedWorldPositions();
  const t0 = performance.now();
  let res;
  try {
    res = await runner.run(positions, { layerHeight: state.layerHeight, overhangAngleDeg: state.overhangAngleDeg, gridMm: 0.15 });
  } catch (e) { setStatus('Slicing failed: ' + e.message, true); return; }
  if (version !== state.sliceVersion) return;
  sliceStale = false;
  state.sliceMs = performance.now() - t0;
  state.slice = res;
  for (const o of state.objects) o.overhangMask = null;
  for (const r of ranges) r.o.overhangMask = res.overhangMask.subarray(r.start, r.start + r.count);
  applyOverlay();
  state.sliceLayer = Math.min(state.sliceLayer, Math.max(0, res.nLayers - 1));
  const slider = $('layerSlider');
  slider.max = Math.max(0, res.nLayers - 1);
  slider.value = state.sliceLayer;
  slider.disabled = res.nLayers === 0;
  setStatus(res.nLayers + ' layers at ' + state.layerHeight + ' mm, sliced in ' + Math.round(state.sliceMs) + ' ms' + (runner.threaded ? '' : ' (main thread)'));
  updateSliceUI();
  hooks.onSlice.forEach((fn) => { try { fn(res); } catch (e) { console.error(e); } });
}

function setStatus(msg, err = false) { const s = $('sliceStatus'); s.textContent = msg; s.classList.toggle('err', err); if (err) { const sf = $('sfStatus'); if (sf) { sf.textContent = msg; sf.classList.remove('muted'); } } }

function layerZ(i) { const s = state.slice; return s.zBase + (i + 0.5) * s.layerHeight; }

function updateSliceUI() {
  const s = state.slice;
  if (!s || !s.nLayers) {
    $('layerIdx').textContent = '-'; $('layerCount').textContent = '-'; $('layerZ').textContent = '-';
    $('layerArea').textContent = '-'; $('layerRegions').textContent = '-'; $('layerIslands').textContent = '-';
    $('summary').innerHTML = '';
    slicePlane.visible = sliceLines.visible = false;
    if (!state.objects.length) setStatus('Load a model to slice it.');
    drawSlice2D(); drawChart(); requestRender();
    return;
  }
  const i = state.sliceLayer;
  $('layerCount').textContent = s.nLayers;
  $('layerIdx').textContent = i + 1;
  $('layerZ').textContent = layerZ(i).toFixed(3);
  $('layerArea').textContent = s.area[i].toFixed(1);
  $('layerRegions').textContent = s.regions[i];
  $('layerIslands').textContent = s.islands[i];
  const sm = s.summary;
  const items = [
    ['Triangles', sm.triangles.toLocaleString('en-US')],
    ['Height', s.zTop.toFixed(2) + ' mm'],
    ['Peak area', sm.peakArea_mm2.toFixed(1) + ' mm2 at z ' + sm.peakAreaZ_mm.toFixed(2)],
    ['Islands above plate', sm.islandsAbovePlate],
    ['Overhang faces', sm.overhangFaces.toLocaleString('en-US') + ' (' + sm.overhangArea_mm2.toFixed(0) + ' mm2)'],
    ['Slice time', Math.round(state.sliceMs) + ' ms'],
  ];
  $('summary').innerHTML = items.map(([k, v]) => '<div><dt>' + k + '</dt><dd>' + v + '</dd></div>').join('');
  updateSliceOverlay(i);
  drawSlice2D(); drawChart(); requestRender();
}

function updateSliceOverlay(i) {
  const s = state.slice;
  const z = layerZ(i);
  slicePlane.position.z = z;
  slicePlane.visible = true;
  const a = s.segOffsets[i] * 4, b = s.segOffsets[i + 1] * 4;
  const n = (b - a) / 4;
  const pos = new Float32Array(n * 6);
  for (let k = 0; k < n; k++) {
    const o = a + k * 4;
    pos[k * 6] = s.segments[o]; pos[k * 6 + 1] = s.segments[o + 1]; pos[k * 6 + 2] = z + 0.03;
    pos[k * 6 + 3] = s.segments[o + 2]; pos[k * 6 + 4] = s.segments[o + 3]; pos[k * 6 + 5] = z + 0.03;
  }
  sliceLines.geometry.dispose();
  sliceLines.geometry = new THREE.BufferGeometry();
  sliceLines.geometry.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  sliceLines.visible = true;
}

function fitCanvas(c) {
  const r = c.getBoundingClientRect();
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  c.width = Math.max(1, Math.round(r.width * dpr));
  c.height = Math.max(1, Math.round(r.height * dpr));
  const ctx = c.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w: r.width, h: r.height };
}

function drawSlice2D() {
  const { ctx, w, h } = fitCanvas($('slice2d'));
  ctx.clearRect(0, 0, w, h);
  const d = plateDims(state.printer);
  const m = 10;
  const sc = Math.min((w - 2 * m) / d.lcdLong, (h - 2 * m) / d.lcdShort);
  const ox = (w - d.lcdLong * sc) / 2, oy = (h - d.lcdShort * sc) / 2;
  const X = (x) => ox + x * sc, Y = (y) => h - oy - y * sc;
  ctx.strokeStyle = '#c7c7cc'; ctx.lineWidth = 1;
  ctx.strokeRect(X(0), Y(d.lcdShort), d.lcdLong * sc, d.lcdShort * sc);
  ctx.fillStyle = '#8e8e93'; ctx.font = '10px ' + getComputedStyle(document.body).fontFamily;
  ctx.fillText('back', X(0) + 3, Y(d.lcdShort) + 10);
  ctx.fillText('front', X(0) + 3, Y(0) - 3);
  const s = state.slice;
  if (!s || !s.nLayers) return;
  const i = state.sliceLayer;
  const a = s.segOffsets[i] * 4, b = s.segOffsets[i + 1] * 4;
  ctx.strokeStyle = '#2f6fb5'; ctx.lineWidth = 1;
  ctx.beginPath();
  for (let o = a; o < b; o += 4) { ctx.moveTo(X(s.segments[o]), Y(s.segments[o + 1])); ctx.lineTo(X(s.segments[o + 2]), Y(s.segments[o + 3])); }
  ctx.stroke();
  for (const isl of s.islandList) {
    if (isl.layer !== i) continue;
    ctx.strokeStyle = '#c8553d'; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.arc(X(isl.x), Y(isl.y), 6, 0, Math.PI * 2); ctx.stroke();
  }
}

function drawChart() {
  const { ctx, w, h } = fitCanvas($('areaChart'));
  ctx.clearRect(0, 0, w, h);
  const s = state.slice;
  const ml = 46, mr = 10, mt = 8, mb = 22;
  const pw = w - ml - mr, ph = h - mt - mb;
  ctx.font = '10px ' + getComputedStyle(document.body).fontFamily;
  if (!s || !s.nLayers) { ctx.fillStyle = '#8e8e93'; ctx.fillText('No slice yet', ml, mt + 14); return; }
  const zMax = Math.max(s.zTop, 1);
  let aMax = 0; for (let i = 0; i < s.nLayers; i++) aMax = Math.max(aMax, s.area[i]);
  const step = niceStep(aMax / 3);
  const aTop = Math.max(step, Math.ceil(aMax / step) * step);
  const X = (z) => ml + (z / zMax) * pw, Y = (a) => mt + ph - (a / aTop) * ph;
  ctx.strokeStyle = '#e5e5ea'; ctx.fillStyle = '#8e8e93'; ctx.lineWidth = 1;
  for (let a = 0; a <= aTop + 1e-9; a += step) {
    const y = Y(a); ctx.beginPath(); ctx.moveTo(ml, y); ctx.lineTo(ml + pw, y); ctx.stroke();
    ctx.textAlign = 'right'; ctx.fillText(String(Math.round(a)), ml - 5, y + 3);
  }
  const zStep = niceStep(zMax / 6);
  ctx.textAlign = 'center';
  for (let z = 0; z <= zMax + 1e-9; z += zStep) { ctx.fillText(String(+z.toFixed(2)), X(z), mt + ph + 14); }
  ctx.textAlign = 'left'; ctx.fillText('mm2', 4, mt + 8);
  // area curve
  ctx.strokeStyle = '#3a3a3c'; ctx.lineWidth = 1.2;
  ctx.beginPath();
  for (let i = 0; i < s.nLayers; i++) { const x = X(layerZ(i)), y = Y(s.area[i]); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); }
  ctx.stroke();
  // islands
  ctx.fillStyle = '#c8553d';
  for (const isl of s.islandList) { if (isl.layer === 0) continue; ctx.beginPath(); ctx.arc(X(isl.z + s.layerHeight / 2), Y(0) - 4, 2.5, 0, Math.PI * 2); ctx.fill(); }
  // Phase 2 hook: peel risk timeline drawn on the same height axis
  if (state.peelRisk) {
    ctx.strokeStyle = '#b25000'; ctx.lineWidth = 1.2; ctx.beginPath();
    for (let i = 0; i < Math.min(s.nLayers, state.peelRisk.length); i++) { const x = X(layerZ(i)), y = mt + ph - state.peelRisk[i] * ph; if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); }
    ctx.stroke();
  }
  // current layer
  const cx = X(layerZ(state.sliceLayer));
  ctx.strokeStyle = '#0071e3'; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(cx, mt); ctx.lineTo(cx, mt + ph); ctx.stroke();
}

function niceStep(v) {
  const p = Math.pow(10, Math.floor(Math.log10(Math.max(v, 1e-9))));
  const f = v / p;
  return (f <= 1 ? 1 : f <= 2 ? 2 : f <= 5 ? 5 : 10) * p;
}

// ---------------------------------------------------------------- export
function effectivePartWorldPositions(o) {
  if (o.role === 'part' && generated.dimpledWorld && generated.part === o) {
    if (generated.poseKey === poseKeyOf(o)) return generated.dimpledWorld;
    // Part slid or yawed since the solve: carry the carved dimples along with the same planar motion.
    const m = generatedFollowMatrix();
    if (m && supportFollow.anchorMatrix && supportFollow.anchorPart === o) {
      const full = worldMatrix(o).clone().multiply(supportFollow.anchorMatrix.clone().invert());
      let same = true;
      for (let i = 0; i < 16; i++) if (Math.abs(full.elements[i] - m.elements[i]) > 1e-4) { same = false; break; }
      if (same) return transformPositions(generated.dimpledWorld, m.elements);
    }
  }
  return worldPositions(o);
}

function showExportToast(text) {
  let t = document.getElementById('exportToast');
  if (!t) {
    t = document.createElement('div');
    t.id = 'exportToast';
    t.className = 'exporttoast';
    t.setAttribute('role', 'status');
    document.body.appendChild(t);
  }
  t.textContent = text;
  t.classList.add('show');
  clearTimeout(showExportToast.timer);
  showExportToast.timer = setTimeout(() => t.classList.remove('show'), 2200);
}
function exportSTL() {
  const objs = state.objects.filter((o) => !(o.role === 'support' && !$('showSupports').checked));
  if (!objs.length) return null;
  const parts = objs.map(effectivePartWorldPositions);
  const n = parts.reduce((a, p) => a + p.length, 0);
  const all = new Float32Array(n);
  let off = 0;
  for (const p of parts) { all.set(p, off); off += p.length; }
  const buf = writeBinarySTL(all, 'Support Studio export');
  const blob = new Blob([buf], { type: 'model/stl' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = 'support_studio_export.stl';
  showExportToast('STL exported');
  document.body.appendChild(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 2000);
  return buf;
}

// Visible plate objects as separate named 3MF objects, world transforms baked in.
// The supported part uses its dimpled geometry when dimples were carved.
function plateExportObjects() {
  const showSup = $('showSupports').checked;
  const objs = state.objects.filter((o) => !(o.role === 'support' && !showSup));
  const parts = objs.filter((o) => o.role !== 'support');
  const out = [];
  let pi = 0, si = 0;
  const supCount = objs.length - parts.length;
  for (const o of objs) {
    const positions = effectivePartWorldPositions(o);
    if (!positions || !positions.length) continue;
    if (o.role === 'support') {
      si++;
      out.push({ name: supCount > 1 ? 'Supports ' + si : 'Supports', role: 'support', positions });
    } else {
      pi++;
      const base = String(o.name || '').replace(/\.stl$/i, '').trim();
      out.push({ name: base || (parts.length > 1 ? 'Part ' + pi : 'Part'), role: 'part', positions });
    }
  }
  return out;
}

function downloadBytes(bytes, name, type) {
  const blob = new Blob([bytes], { type });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = name;
  document.body.appendChild(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 2000);
}

function export3MF() {
  const objects = plateExportObjects();
  if (!objects.length) return null;
  const out = build3MF(objects, { title: 'Support Studio plate' });
  downloadBytes(out.bytes, 'support_studio_plate.3mf', 'model/3mf');
  showExportToast('3MF exported');
  return out;
}

function currentPlateBounds() {
  const d = plateDims(state.printer);
  return { minX: 0, maxX: d.lcdLong, minY: 0, maxY: d.lcdShort };
}

function currentStiffnessReport() {
  const ok = generated.result && generated.support && state.objects.includes(generated.support);
  if (!ok) return null;
  return generated.result.stiffnessReport || generated.result.stiffnessRefinement || generated.result.stats || null;
}

function readinessSummary() {
  if (!state.objects.length) return null;
  const objects = plateExportObjects();
  if (!objects.length) return null;
  const peel = typeof peelUI !== 'undefined' && peelUI && peelUI.result ? peelUI.result : null;
  return buildReadinessSummary({ objects, peelResult: peel, stiffnessReport: currentStiffnessReport(), plateBounds: currentPlateBounds() });
}

function updateReadinessUI() {
  const sum = readinessSummary();
  const el = $('exportReady');
  if (el) {
    el.hidden = !sum;
    el.textContent = sum ? sum.line + (sum.clearanceIssues.length ? ' (' + sum.clearanceIssues[0] + ')' : '') : '';
  }
  if (supportUI && supportUI.updateReadiness) supportUI.updateReadiness();
}


// ---------------------------------------------------------------- session checkpoint (IndexedDB)
let saveTimer = null, restoring = false, saveCount = 0;
function scheduleSave() {
  if (restoring) return;
  clearTimeout(saveTimer);
  saveTimer = setTimeout(saveNow, 400);
}
async function saveNow() {
  clearTimeout(saveTimer);
  if (restoring) return false;
  const sources = {};
  const objects = state.objects.map((o) => {
    if (o.source && !sources[o.sourceKey]) sources[o.sourceKey] = o.source;
    return { name: o.name, role: o.role, sourceKey: o.sourceKey, hasSource: !!o.source && !o.geomEdited, positions: o.source && !o.geomEdited ? null : (o.followChunks && o.followChunks.length ? chunkFollowPositions(o).buffer : o.positions.slice().buffer), base: Array.from(o.base.elements), user: o.user, geomEdited: Boolean(o.geomEdited), follow: o.follow ? Array.from(o.follow.elements) : null, chunkFollows: o.followChunks ? o.followChunks.map((ch) => ({ start: ch.start, count: ch.count, matrix: ch.matrix ? Array.from(ch.matrix.elements) : null })) : null };
  });
  const snap = {
    version: 1, savedAt: Date.now(), printerId: state.printer.id, layerHeight: state.layerHeight,
    overhangAngleDeg: state.overhangAngleDeg, showSupports: $('showSupports').checked, showOverhang: $('showOverhang').checked,
    sliceLayer: state.sliceLayer, selectedIndex: state.objects.findIndex((o) => o.id === state.selected),
    objects, sources,
    tags: state.objects.map((o, i) => { const t = o === tagTarget() && selectionUI && selectionUI.mesh && selectionUI.mesh.positions === o.positions ? selectionUI.mesh.tags : o.faceTags; return t && t.some((v) => v) ? { index: i, nTris: t.length, runs: rleEncodeTags(t) } : null; }).filter(Boolean),
    camera: { position: camera.position.toArray(), target: controls.target.toArray() },
  };
  try { await saveSession(snap); saveCount++; state.lastSavedAt = snap.savedAt; return true; }
  catch (e) { console.warn('Session save failed', e); return false; }
}
async function restoreSession() {
  let snap = null;
  try { snap = await loadSession(); } catch (e) { return false; }
  if (!snap || snap.version !== 1) return false;
  restoring = true;
  try {
    const pr = PRINTERS.find((p) => p.id === snap.printerId);
    if (pr) { state.printer = pr; $('printerSel').value = pr.id; buildPlate(); }
    state.layerHeight = snap.layerHeight || 0.05; $('layerH').value = state.layerHeight;
    syncFaceAngleUI();
    state.overhangAngleDeg = snap.overhangAngleDeg || 45; $('overhangAng').value = state.overhangAngleDeg;
    $('showSupports').checked = snap.showSupports !== false;
    $('showOverhang').checked = snap.showOverhang !== false;
    state.sliceLayer = snap.sliceLayer || 0;
    const parsed = {};
    let first = null;
    for (const so of snap.objects || []) {
      let positions;
      if (so.hasSource && snap.sources && snap.sources[so.sourceKey]) {
        if (!parsed[so.sourceKey]) parsed[so.sourceKey] = parseSTL(snap.sources[so.sourceKey]).positions;
        positions = parsed[so.sourceKey];
      } else if (so.positions) positions = new Float32Array(so.positions);
      else continue;
      const o = addObject(so.name, positions, { role: so.role, base: new THREE.Matrix4().fromArray(so.base), user: so.user, sourceKey: so.sourceKey });
      if (so.follow && so.follow.length === 16) {
        // Bake the saved follow into the mesh so a reload shows the supports where they were, then track from there.
        o.follow = new THREE.Matrix4().fromArray(so.follow);
        const baked = worldPositions(o);
        o.follow = null;
        o.positions = baked;
        o.base = new THREE.Matrix4();
        o.user = { rot: [0, 0, 0], offset: [0, 0, 0], scale: [1, 1, 1] };
        const bb = boundsOf(baked);
        o.center = new THREE.Vector3((bb.min[0] + bb.max[0]) / 2, (bb.min[1] + bb.max[1]) / 2, (bb.min[2] + bb.max[2]) / 2);
        o.mesh.geometry.setAttribute('position', new THREE.BufferAttribute(baked.slice(), 3));
        o.mesh.geometry.computeVertexNormals();
        o.geomEdited = true;
        applyTransform(o);
      }
      if (so.hasSource) o.source = snap.sources[so.sourceKey];
      if (so.geomEdited) o.geomEdited = true;
      const tg = (snap.tags || []).find((q) => q.index === state.objects.length - 1);
      if (tg && tg.nTris === o.triangles) { try { o.faceTags = rleDecodeTags(tg.runs, tg.nTris); } catch (e) { o.faceTags = null; } }
      first = first || o;
    }
    // Sessions saved before the role fix may hold a lone part stored as supports; with no part, treat them as parts.
    if (state.objects.length && !state.objects.some((o) => o.role === 'part')) {
      for (const o of state.objects) { o.role = 'part'; applyTransform(o); setBaseColors(o); }
    }
    if (state.objects.length) select(state.objects[Math.max(0, snap.selectedIndex)]?.id ?? first.id);
    refreshList();
    if (snap.camera) { camera.position.fromArray(snap.camera.position); controls.target.fromArray(snap.camera.target); controls.update(); }
    else defaultCamera();
    if (state.objects.length) scheduleSlice();
    state.restored = state.objects.length > 0;
    onObjectsChanged();
  } finally { restoring = false; }
  return state.objects.length > 0;
}
window.addEventListener('pagehide', () => { saveNow(); });
document.addEventListener('visibilitychange', () => { if (document.visibilityState === 'hidden') saveNow(); });

// ---------------------------------------------------------------- Phase 2 hooks
// Phase 2 (peel engine) plugs in here:
//  - hooks.onSlice: called with the slice result after every re-slice (segments, area, islands per layer)
//  - hooks.setPeelRisk(risk01): Float32Array of 0..1 risk per layer, drawn on the area chart
//  - hooks.heatmap: set(objectId, rgbPerVertex) / clear() for the 3D stress map
//  - hooks.getScene(): world-space triangles of every object, plate dims, printer preset
const hooks = {
  onSlice: [],
  setPeelRisk(risk) { state.peelRisk = risk; drawChart(); },
  heatmap: {
    set(objectId, colors) {
      // Supports keep their warm orange; the part carries the stress colors, painted by the overlay manager.
      if (currentTab === 'peel' && peelUI && peelUI.result) { overlay.peel = peelUI.result; setOverlayMode('peel'); }
    },
    clear() {
      overlay.peel = peelUI ? peelUI.result : null;
      if (currentTab === 'peel') setOverlayMode(peelUI && peelUI.result && peelUI.elements.heatChk.checked ? 'peel' : 'plain');
      else applyOverlay();
    },
  },
  getScene() {
    return {
      printer: state.printer, plate: plateDims(state.printer), layerHeight: state.layerHeight,
      objects: state.objects.map((o) => ({ id: o.id, name: o.name, role: o.role, positions: worldPositions(o) })),
      slice: state.slice,
    };
  },
};

// Analysis copy of a mesh for the engines and workers. Meshes above 1M triangles are thinned with a uniform
// stride (about 180k triangles, bounding-box extremes kept). The viewport and STL export keep full resolution.
const analysisInfo = { subsampled: false, sourceTriCount: 0, triCount: 0 };
function noteAnalysis(r) {
  if (r.subsampled) { analysisInfo.subsampled = true; analysisInfo.sourceTriCount = r.sourceTriCount; analysisInfo.triCount = r.triCount; }
}
function analysisCopy(positions, tags = null) {
  const r = subsampleForAnalysis(positions, tags);
  noteAnalysis(r);
  return { positions: r.positions, tags: r.tags };
}
function analysisPositions(positions) { return analysisCopy(positions).positions; }

// ---------------------------------------------------------------- Phase 3: support generation
let supportUI = null;
const generated = { part: null, result: null, poseKey: null, support: null, dimpledWorld: null, dimpleCarveInfo: null };
const dimpleGroup = new THREE.Group();
scene.add(dimpleGroup);
const dimpleMat = new THREE.MeshStandardMaterial({ color: 0x5b7fa6, roughness: 0.5 });

// Flagged part stiffness-jump Z-bands: subtle translucent amber slabs around the part bounds.
const stiffnessJumpGroup = new THREE.Group();
stiffnessJumpGroup.name = 'stiffnessJumps';
scene.add(stiffnessJumpGroup);
let showStiffnessJumps = true;
function clearStiffnessJumpOverlay() {
  for (const c of stiffnessJumpGroup.children.slice()) {
    stiffnessJumpGroup.remove(c);
    c.traverse((n) => {
      if (n.geometry) n.geometry.dispose();
      if (n.material) n.material.dispose();
    });
  }
}
function stiffnessJumpBandsOf(res) {
  if (!res) return [];
  const rep = res.stiffnessReport || res.stiffnessRefinement;
  let bands = rep && Array.isArray(rep.partDiscontinuities) ? rep.partDiscontinuities : null;
  if ((!bands || !bands.length) && Array.isArray(res.partDiscontinuities) && res.partDiscontinuities.length) bands = res.partDiscontinuities;
  // Worker results carry the flagged bands in stats; rebuild them so every view counts the same jumps.
  if ((!bands || !bands.length) && res.stats && Array.isArray(res.stats.partDiscontinuityBandsMm) && res.stats.partDiscontinuityBandsMm.length) {
    bands = res.stats.partDiscontinuityBandsMm.map((b) => (Array.isArray(b)
      ? { zLoMm: Number(b[0]), zHiMm: Number(b[1]), zMidMm: (Number(b[0]) + Number(b[1])) / 2, severity: 'medium' }
      : b));
  }
  bands = bands || [];
  return bands.filter((b) => b && Number.isFinite(Number(b.zLoMm)) && Number.isFinite(Number(b.zHiMm)))
    .map((b) => ({ ...b, zLoMm: Number(b.zLoMm), zHiMm: Number(b.zHiMm) }));
}
function updateStiffnessJumpOverlay() {
  clearStiffnessJumpOverlay();
  syncStiffnessJumpVisibility();
  const part = generated.part;
  if (!showStiffnessJumps || !generated.result || !part || !state.objects.includes(part)) return 0;
  if (generated.support && !state.objects.includes(generated.support)) return 0;
  const bands = stiffnessJumpBandsOf(generated.result);
  if (!bands.length) return 0;
  const b = worldBounds(part);
  const pad = 1.5;
  const sx = Math.max(1, b.max[0] - b.min[0]) + pad * 2;
  const sy = Math.max(1, b.max[1] - b.min[1]) + pad * 2;
  const cx = (b.min[0] + b.max[0]) / 2, cy = (b.min[1] + b.max[1]) / 2;
  for (const band of bands) {
    const zLo = Math.min(band.zLoMm, band.zHiMm), zHi = Math.max(band.zLoMm, band.zHiMm);
    const h = Math.max(0.3, zHi - zLo);
    const zMid = (zLo + zHi) / 2;
    const color = band.severity === 'high' ? 0xd98c7a : 0xd9a866;
    const slab = new THREE.Mesh(
      new THREE.BoxGeometry(sx, sy, h),
      new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.14, depthWrite: false, side: THREE.DoubleSide }),
    );
    slab.position.set(cx, cy, zMid);
    slab.renderOrder = 2;
    const edges = new THREE.LineSegments(
      new THREE.EdgesGeometry(slab.geometry),
      new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.55, depthWrite: false }),
    );
    slab.add(edges);
    stiffnessJumpGroup.add(slab);
  }
  return bands.length;
}

function poseKeyOf(o) {
  return Array.from(worldMatrix(o).elements).map((v) => v.toFixed(4)).join(',');
}

// Film window in the LCD frame (the window extends past the LCD on each side).
function filmWindowBounds() {
  const d = plateDims(state.printer);
  const cx = d.lcdLong / 2, cy = d.lcdShort / 2;
  return { minX: cx - d.winLong / 2, maxX: cx + d.winLong / 2, minY: cy - d.winShort / 2, maxY: cy + d.winShort / 2 };
}

function supportInput() {
  const o = tagTarget();
  if (!o) return null;
  syncTagTarget();
  const tags = currentTags(o);
  return {
    part: o,
    ...analysisCopy(worldPositions(o), tags && tags.length === o.triangles ? tags : null),
    poseKey: poseKeyOf(o),
    plateBounds: filmWindowBounds(),
    overhangAngleDeg: state.overhangAngleDeg,
    hasGeneratedSupports: Boolean(generated.support && state.objects.includes(generated.support)),
  };
}

function clearDimpleMarkers() {
  for (const c of dimpleGroup.children.slice()) { dimpleGroup.remove(c); c.geometry.dispose(); }
}

function showDimpleMarkers(visible) {
  clearDimpleMarkers();
  if (visible && generated.result && generated.part && state.objects.includes(generated.part)) {
    for (const d of generated.result.dimples || []) {
      const m = new THREE.Mesh(new THREE.SphereGeometry(Math.max(0.5, d.radiusMm * 1.3), 12, 8), dimpleMat);
      m.position.set(d.x, d.y, d.z);
      dimpleGroup.add(m);
    }
  }
  requestRender();
}

function installGeneratedSupports(res, inp) {
  // Replace every existing support object with the newly generated one (already in the world frame).
  for (const o of state.objects.filter((q) => q.role === 'support')) { modelGroup.remove(o.mesh); o.mesh.geometry.dispose(); }
  const keepSelected = selected() && selected().role !== 'support' ? selected().id : inp.part.id;
  state.objects = state.objects.filter((q) => q.role !== 'support');
  const sup = addObject('generated_supports.stl', res.positions.slice(), { role: 'support' });
  sup.generated = true;
  sup.follow = null;
  generated.part = inp.part;
  generated.result = res;
  generated.poseKey = inp.poseKey;
  generated.support = sup;
  recordSupportAnchor(inp.part);
  generated.dimpledWorld = null;
  generated.dimpleCarveInfo = null;
  if (res.dimples && res.dimples.length > 0) {
    const wp = worldPositions(inp.part);
    const fullTags = currentTags(inp.part);
    const carved = carveSubflushDimples(wp, res.dimples, fullTags && fullTags.length === inp.part.triangles ? fullTags : null);
    if (carved.carvedCount > 0) {
      generated.dimpledWorld = carved.positions;
    }
    generated.dimpleCarveInfo = {
      plannedCount: res.dimples.length,
      carvedCount: carved.carvedCount,
      skippedCount: carved.skippedCount,
      originalTriCount: carved.originalTriCount,
      outputTriCount: carved.outputTriCount,
      runtimeMs: carved.runtimeMs,
    };
  }
  state.generatedPeelContacts = res.peelContacts;
  select(keepSelected);
  refreshList();
  $('showSupports').checked = true;
  applyTransform(sup);
  syncSupportFollow();
  showDimpleMarkers(supportUI && supportUI.elements.dimChk.checked);
  updateStiffnessJumpOverlay();
  scheduleSlice();
  scheduleSave();
  applyOverlay();
  beginTouchupSession(res);
}

// ---------------------------------------------------------------- Stage 5: surgical support touch-up
let touchupSession = null;
let touchupMode = 'off';
const touchupMarkerGroup = new THREE.Group();
touchupMarkerGroup.name = 'touchupMarkers';
scene.add(touchupMarkerGroup);
const touchupMats = {
  light: new THREE.MeshBasicMaterial({ color: 0xd7c4a3, depthTest: false, transparent: true, opacity: 0.92 }),
  medium: new THREE.MeshBasicMaterial({ color: 0xc9844a, depthTest: false, transparent: true, opacity: 0.92 }),
  heavy: new THREE.MeshBasicMaterial({ color: 0xa85a3a, depthTest: false, transparent: true, opacity: 0.92 }),
};

function clearTouchupMarkers() {
  for (const c of touchupMarkerGroup.children.slice()) {
    touchupMarkerGroup.remove(c);
    c.geometry.dispose();
  }
}

function supportWorldPoint(tip) {
  const p = new THREE.Vector3(tip.contactX ?? tip.x, tip.contactY ?? tip.y, tip.contactZ ?? tip.z);
  const sup = generated.support;
  if (sup && sup.mesh) p.applyMatrix4(sup.mesh.matrixWorld);
  return p;
}

function refreshTouchupMarkers() {
  clearTouchupMarkers();
  const active = touchupMode !== 'off' && touchupSession && generated.support && state.objects.includes(generated.support);
  if (!active) { requestRender(); return; }
  const tips = touchupSession.current.tips || [];
  tips.forEach((tip, index) => {
    const grade = tip.tipGrade === 'light' || tip.tipGrade === 'heavy' ? tip.tipGrade : 'medium';
    const m = new THREE.Mesh(new THREE.SphereGeometry(0.72, 12, 8), touchupMats[grade]);
    m.position.copy(supportWorldPoint(tip));
    m.renderOrder = 5;
    m.userData.tipIndex = index;
    touchupMarkerGroup.add(m);
  });
  requestRender();
}

function beginTouchupSession(res) {
  touchupSession = null;
  if (res && res.touchupSnapshot && generated.part) {
    try { touchupSession = createTouchupSession({ positions: worldPositions(generated.part) }, res); }
    catch (err) { touchupSession = null; }
  }
  if (supportUI && supportUI.setTouchupStatus) supportUI.setTouchupStatus(touchupSession ? touchupStatusText(touchupSession) : '+0 added, -0 deleted, 0 regraded');
  refreshTouchupMarkers();
}

function applyTouchupResult(res, opts = {}) {
  if (!res || !generated.support || !state.objects.includes(generated.support)) return;
  const sup = generated.support;
  sup.positions = res.positions;
  sup.triangles = res.positions.length / 9;
  sup.mesh.geometry.dispose();
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(res.positions.slice(), 3));
  geo.computeVertexNormals();
  sup.mesh.geometry = geo;
  if (generated.result) {
    generated.result.positions = res.positions;
    generated.result.peelContacts = res.peelContacts;
    generated.result.triCount = res.triCount;
    generated.result.stats = { ...(generated.result.stats || {}), ...(res.stats || {}) };
  }
  state.generatedPeelContacts = res.peelContacts;
  if (sup.followChunks && sup.followChunks.length) syncSupportFollow();
  if (supportUI && supportUI.setTouchupStatus && touchupSession) supportUI.setTouchupStatus(touchupStatusText(touchupSession));
  refreshTouchupMarkers();
  try { markSummaryStale(); } catch (e) { /* not initialized */ }
  // During a brush stroke, skip list, slice, and readiness refreshes until the stroke ends.
  if (opts.light) { requestRender(); return; }
  refreshList();
  scheduleSlice();
  scheduleSave();
  updateReadinessUI();
  requestRender();
}

function setTouchupMode(mode) {
  touchupMode = mode || 'off';
  renderer.domElement.style.cursor = touchupMode === 'off' ? '' : 'crosshair';
  refreshTouchupMarkers();
}

function nearestTipMarker(ndc, rect) {
  if (!touchupMarkerGroup.children.length) return null;
  const hits = ray.intersectObjects(touchupMarkerGroup.children, false);
  if (hits.length) return hits[0].object.userData.tipIndex;
  let best = null, bestPx = 16;
  const v = new THREE.Vector3();
  for (const m of touchupMarkerGroup.children) {
    v.copy(m.position).project(camera);
    const px = (v.x - ndc.x) * 0.5 * rect.width;
    const py = (v.y - ndc.y) * 0.5 * rect.height;
    const d = Math.hypot(px, py);
    if (v.z < 1 && d < bestPx) { bestPx = d; best = m.userData.tipIndex; }
  }
  return best;
}

function handleTouchupClick(e, ndc, rect) {
  if (!touchupSession || touchupMode === 'off') return false;
  if (touchupMode === 'delete' || touchupMode === 'grade') {
    const idx = nearestTipMarker(ndc, rect);
    if (idx == null) return true;
    const res = touchupMode === 'delete' ? deleteTip(touchupSession, idx) : cycleTipGrade(touchupSession, idx, touchGradePinned ? touchGrade : undefined);
    applyTouchupResult(res);
    return true;
  }
  if (touchupMode === 'add') {
    const parts = state.objects.filter((o) => o.role !== 'support' && o.mesh.visible).map((o) => o.mesh);
    const hit = ray.intersectObjects(parts, false)[0];
    if (!hit || !hit.face) return true;
    const n = hit.face.normal.clone().transformDirection(hit.object.matrixWorld);
    addTip(touchupSession, { x: hit.point.x, y: hit.point.y, z: hit.point.z, nx: n.x, ny: n.y, nz: n.z, tipGrade: touchGrade });
    applyTouchupResult(touchupSession.current);
    return true;
  }
  return false;
}

function exportMeshes() {
  const sups = state.objects.filter((o) => o.role === 'support');
  const parts = state.objects.filter((o) => o.role !== 'support').map(effectivePartWorldPositions);
  let supports = null;
  if (sups.length) {
    const arrs = sups.map(worldPositions);
    supports = new Float32Array(arrs.reduce((a, p) => a + p.length, 0));
    let off = 0;
    for (const p of arrs) { supports.set(p, off); off += p.length; }
  }
  return { supports, parts };
}

async function runPeelOnGenerated() {
  setTab('peel');
  if (!peelUI) return null;
  const useKnown = generated.support && state.objects.includes(generated.support) && generated.part && state.objects.includes(generated.part)
    && poseKeyOf(generated.part) === generated.poseKey && generated.result && generated.result.peelContacts && generated.result.peelContacts.length;
  return peelUI.run(useKnown ? { contacts: generated.result.peelContacts } : {});
}

supportUI = createSupportUI({
  containerEl: $('supportHost'),
  getInput: supportInput,
  onGenerated: installGeneratedSupports,
  onRunPeel: runPeelOnGenerated,
  getExportMeshes: exportMeshes,
  onDimplePreview: showDimpleMarkers,
  onStiffnessJumpsToggle: (on) => { showStiffnessJumps = Boolean(on); updateStiffnessJumpOverlay(); syncStiffnessJumpVisibility(); requestRender(); },
  getCalibration: () => calibrationStore.get(),
  getReadiness: () => readinessSummary(),
  onTouchupMode: (mode) => { setTouchupMode(mode); syncToolFromTouchMode(mode); },
  onTouchupUndo: () => { if (!touchupSession) return; const tb = touchEdits(), ts = touchupSession; applyTouchupResult(undoTouchup(touchupSession)); recordTouch('Undo touch-up', tb, ts); syncStudioChrome(); },
  onTouchupReset: () => { if (!touchupSession) return; const tb = touchEdits(), ts = touchupSession; applyTouchupResult(resetTouchup(touchupSession)); recordTouch('Reset touch-up', tb, ts); syncStudioChrome(); },
  onSupportAllMinima: () => supportAllMinima(),
});

// ---------------------------------------------------------------- Phase 4: shared calibration + Auto-Pose
function baseFramePositions(o) { return transformPositions(o.positions, o.base.elements); }

function autoPoseInput() {
  const o = tagTarget();
  if (!o) return null;
  syncTagTarget();
  const tags = currentTags(o);
  const d = plateDims(state.printer);
  return {
    part: o,
    // Auto-Pose works from the loaded (base) orientation, so its rotation and offset map straight onto the Pose inputs.
    ...analysisCopy(baseFramePositions(o), tags && tags.length === o.triangles ? tags : null),
    // Surface intent tags (Aesthetic, No-Touch / No-Support, Dimple allowed) drive Auto-Pose cosmetic protection.
    plateBounds: { minX: 0, maxX: d.lcdLong, minY: 0, maxY: d.lcdShort },
    ...faceAngleOptions(),
  };
}

// Auto-Pose composes rotations as Rz * Ry * Rx; the viewer composes the Pose inputs in 'XYZ' Euler order.
// Convert so the applied orientation matches transformPartPositions() exactly.
function appEulerFromAutoPose(rx, ry, rz) {
  const D = Math.PI / 180;
  const ax = rx * D, ay = ry * D, az = rz * D;
  const cx = Math.cos(ax), sx = Math.sin(ax), cy = Math.cos(ay), sy = Math.sin(ay), cz = Math.cos(az), sz = Math.sin(az);
  const m = new THREE.Matrix4().set(
    cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx, 0,
    sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx, 0,
    -sy, cy * sx, cy * cx, 0,
    0, 0, 0, 1);
  const e = new THREE.Euler().setFromRotationMatrix(m, 'XYZ');
  const clean = (v) => { const d = v / D; return Math.abs(d) < 1e-6 ? 0 : +d.toFixed(4); };
  return [clean(e.x), clean(e.y), clean(e.z)];
}

function applyAutoPose(rec) {
  if (!history.applying && !autoPoseRecording) {
    autoPoseRecording = true;
    try { return recordScene('Auto-Pose', () => applyAutoPose(rec)); } finally { autoPoseRecording = false; }
  }
  const o = tagTarget();
  if (!o || !rec) return false;
  const r = rec.rotationDeg || {}, off = rec.offsetMm || {};
  o.user.rot = appEulerFromAutoPose(Number(r.rx) || 0, Number(r.ry) || 0, Number(r.rz) || 0);
  o.user.offset = [Number(off.x) || 0, Number(off.y) || 0, 0];
  applyTransform(o);
  // offsetMm.z is the absolute height of the lowest point above the plate.
  const targetZ = Number.isFinite(Number(off.z)) ? Number(off.z) : 0;
  o.user.offset[2] = targetZ - worldBounds(o).min[2];
  applyTransform(o);
  // Supports built for the previous pose no longer fit, so remove them; generate again for the new pose.
  const oldSups = state.objects.filter((q) => q.role === 'support');
  for (const q of oldSups) { modelGroup.remove(q.mesh); q.mesh.geometry.dispose(); }
  if (oldSups.length) state.objects = state.objects.filter((q) => q.role !== 'support');
  generated.part = null; generated.result = null; generated.poseKey = null; generated.support = null; touchupSession = null; touchupMode = "off"; clearTouchupMarkers(); generated.dimpledWorld = null; generated.dimpleCarveInfo = null;
  state.generatedPeelContacts = null;
  clearDimpleMarkers();
  updateStiffnessJumpOverlay();
  select(o.id);
  syncTransformInputs();
  refreshList();
  onObjectsChanged();
  scheduleSlice();
  scheduleSave();
  if (supportUI) supportUI.refresh();
  requestRender();
  return true;
}

const autoPoseUI = createAutoPoseUI({
  containerEl: $('autoPoseAnchor'),
  getInput: autoPoseInput,
  getCalibration: () => calibrationStore.get(),
  onApplyPose: applyAutoPose,
  formatRotation: (rot) => appEulerFromAutoPose(Number(rot.rx) || 0, Number(rot.ry) || 0, Number(rot.rz) || 0),
});

function editCalibration() {
  setTab('peel');
  const sec = document.getElementById('calibrationSection');
  if (sec) sec.scrollIntoView({ block: 'start' });
}

function syncCalibrationPills() {
  const custom = calibrationStore.state === 'custom';
  const text = custom ? 'Custom override' : 'Assumed baseline';
  for (const b of document.querySelectorAll('.calpill')) {
    if (b.tagName === 'BUTTON') { b.textContent = 'Calibration: ' + text; b.title = 'Edit calibration in the Peel tab'; }
    b.classList.toggle('custom', custom);
  }
}
for (const b of document.querySelectorAll('button.calpill[data-act="editCal"]')) b.onclick = editCalibration;
calibrationStore.subscribe(() => { syncCalibrationPills(); if (supportUI) supportUI.refresh(); });
syncCalibrationPills();

// ---------------------------------------------------------------- wiring
// Preferred face angle: atan(layer height / smaller pixel pitch) for the printer chosen in the top bar.
function faceAnglePixelConfirmed() {
  const id = state.printer && state.printer.id;
  return Boolean(PRINTER_PIXEL_PITCH_MM[id]);
}
function faceAnglePrinterId() {
  const id = state.printer && state.printer.id;
  return PRINTER_PIXEL_PITCH_MM[id] ? id : DEFAULT_PRINTER_ID;
}
function faceAngleOptions() {
  return { printerId: faceAnglePrinterId(), layerHeightMm: state.layerHeight };
}
function syncFaceAngleUI() {
  const out = $('sfFaceAngleVal');
  if (out) out.textContent = preferredFaceAngleDeg(faceAnglePrinterId(), state.layerHeight).toFixed(1) + ' deg';
  const note = $('sfFaceAngleNote');
  if (note) note.hidden = faceAnglePixelConfirmed();
}
function fillPrinters() {
  const sel = $('printerSel');
  const groups = new Map();
  for (const p of PRINTERS) { if (!groups.has(p.group)) groups.set(p.group, []); groups.get(p.group).push(p); }
  for (const [g, ps] of groups) {
    const og = document.createElement('optgroup'); og.label = g;
    for (const p of ps) { const op = document.createElement('option'); op.value = p.id; op.textContent = p.name; og.appendChild(op); }
    sel.appendChild(og);
  }
  sel.value = DEFAULT_PRINTER_ID;
  syncFaceAngleUI();
  sel.onchange = () => {
    state.printer = PRINTERS.find((p) => p.id === sel.value) || state.printer;
    syncFaceAngleUI();
    buildPlate(); defaultCamera(); drawSlice2D(); requestRender(); scheduleSave();
    updateReadinessUI();
  };
}

$('objList').addEventListener('click', (e) => {
  const rb = e.target.closest('button[data-role-id]');
  if (rb) { toggleRole(+rb.dataset.roleId); return; }
  const li = e.target.closest('li[data-id]'); if (li) select(+li.dataset.id);
});

// Flip one object between part (white) and support (orange), then refresh every panel that depends on roles.
function toggleRole(id) {
  cancelAutoRun();
  const o = state.objects.find((q) => q.id === id);
  if (!o) return;
  o.role = o.role === 'support' ? 'part' : 'support';
  if (generated.support === o || generated.part === o) {
    generated.part = null; generated.result = null; generated.poseKey = null; generated.support = null; touchupSession = null; touchupMode = "off"; clearTouchupMarkers();
    state.generatedPeelContacts = null;
  }
  if (o.role === 'support' && taggedPart === o) taggedPart = null;
  applyTransform(o);
  setBaseColors(o);
  refreshList();
  syncTransformInputs();
  onObjectsChanged();
  scheduleSlice();
  scheduleSave();
  requestRender();
}
$('fileIn').addEventListener('change', async (e) => { const fs = [...e.target.files]; try { if (fs.length) await loadFiles(fs, { triggerAutoRun: 'file', replaceExisting: true }); } finally { e.target.value = ''; } });
$('sampleBtn').onclick = () => loadSample();
$('exportBtn').onclick = () => exportSTL();
$('clearBtn').onclick = () => clearAll();
$('delBtn').onclick = () => { removeSelectedObject(); };
$('dupBtn').onclick = () => { duplicateSelected(); scheduleSave(); };
$('dropBtn').onclick = () => { for (const o of state.objects) dropToPlate(o); syncTransformInputs(); scheduleSlice(); scheduleSave(); };
$('centerBtn').onclick = () => { const o = selected(); if (!o) return; centerOnPlate(o); syncTransformInputs(); scheduleSlice(); scheduleSave(); };
$('resetBtn').onclick = () => { const o = selected(); if (!o) return; o.user = { rot: [0, 0, 0], offset: [0, 0, 0] }; applyTransform(o); syncTransformInputs(); scheduleSlice(); scheduleSave(); };
for (const id of ['rotX', 'rotY', 'rotZ', 'posX', 'posY', 'posZ']) $(id).addEventListener('change', () => { readTransformInputs(); try { markSummaryStale(); } catch (e) { /* not initialized */ } });
$('layerH').addEventListener('change', () => { state.layerHeight = Math.max(0.01, parseFloat($('layerH').value) || 0.05); syncFaceAngleUI(); scheduleSlice(); scheduleSave(); });
$('overhangAng').addEventListener('change', () => { state.overhangAngleDeg = Math.min(89, Math.max(1, parseFloat($('overhangAng').value) || 45)); scheduleSlice(); scheduleSave(); });
$('showOverhang').onchange = () => { applyOverlay(); scheduleSave(); };
$('showSupports').onchange = () => { for (const o of state.objects) applyTransform(o); scheduleSlice(); scheduleSave(); updateReadinessUI(); };
$('layerSlider').addEventListener('input', () => { state.sliceLayer = +$('layerSlider').value; updateSliceUI(); scheduleSave(); });

// drag and drop
let dragDepth = 0;
window.addEventListener('dragenter', (e) => { e.preventDefault(); dragDepth++; $('dropMsg').hidden = false; });
window.addEventListener('dragover', (e) => { e.preventDefault(); });
window.addEventListener('dragleave', (e) => { e.preventDefault(); if (--dragDepth <= 0) { dragDepth = 0; $('dropMsg').hidden = true; } });
window.addEventListener('drop', (e) => {
  e.preventDefault(); dragDepth = 0; $('dropMsg').hidden = true;
  const files = [...(e.dataTransfer?.files || [])].filter((f) => /\.(stl|obj|3mf)$/i.test(f.name));
  if (files.length) loadFiles(files, { triggerAutoRun: true, replaceExisting: true });
});

// click to select in the viewport
const ray = new THREE.Raycaster();
let downAt = null;
renderer.domElement.addEventListener('pointerdown', (e) => { downAt = [e.clientX, e.clientY]; });
renderer.domElement.addEventListener('pointerup', (e) => {
  if (taggingActive()) return;
  if (!downAt || Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) > 4) return;
  const r = renderer.domElement.getBoundingClientRect();
  const ndc = new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
  ray.setFromCamera(ndc, camera);
  if (touchupMode !== 'off') {
    const tb = touchEdits(), ts = touchupSession;
    const handled = handleTouchupClick(e, ndc, r);
    if (handled) { recordTouch('Touch-up', tb, ts); syncStudioChrome(); return; }
  }
  const hit = ray.intersectObjects(modelGroup.children.filter((m) => m.visible), false)[0];
  if (hit) select(hit.object.userData.objectId);
});

fillPrinters();
buildPlate();
resize();
defaultCamera();
syncTransformInputs();
updateSliceUI();
restoreSession().then((ok) => {
  if (ok) setStatus('Restored your last session.');
  autoPoseUI.refresh();
  document.body.dataset.ready = '1';
});


// ---------------------------------------------------------------- tabs (inspector on desktop, stacked panel on phones)
let currentTab = 'pose';
let selectionUI = null;
let peelUI = null;
const TAB_IDS = { pose: 'tabPose', tag: 'tabTag', supports: 'tabSupports', peel: 'tabPeel', export: 'tabExport' };

function setTab(tab) {
  if (!TAB_IDS[tab]) return;
  currentTab = tab;
  for (const b of document.querySelectorAll('#tabs .tab')) b.setAttribute('aria-selected', String(b.dataset.tab === tab));
  for (const [k, id] of Object.entries(TAB_IDS)) $(id).hidden = k !== tab;
  $('peelTimelineHost').hidden = tab !== 'peel';
  if (tab !== 'tag') controls.enabled = true;
  if (tab === 'tag' && selectionUI) { const t = tagTarget(); if (t) ensureAdjacency(t); selectionUI.refresh(); applyPendingTags(); }
  if (tab === 'peel' && peelUI) { peelUI.redraw(); overlay.peel = peelUI.result; }
  if (tab === 'supports' && supportUI) supportUI.refresh();
  setOverlayMode(overlayModeForTab(tab));
  drawSlice2D(); drawChart();
  requestRender();
}
$('tabs').addEventListener('click', (e) => { const b = e.target.closest('.tab'); if (b) setTab(b.dataset.tab); });

// ---------------------------------------------------------------- Phase 1: surface tagging
// Tags are per triangle of the part in its own frame, so they survive any pose change.
let taggedPart = null;
const adjacency = { lastMs: 0, builds: 0 };

function tagTarget() {
  const sel = selected();
  if (sel && sel.role === 'part') return sel;
  if (taggedPart && state.objects.includes(taggedPart)) return taggedPart;
  return state.objects.find((o) => o.role === 'part') || null;
}

function ensureAdjacency(o) {
  if (!o || o.role !== 'part') return null;
  if (o.selMesh && o.selMesh.positions === o.positions) return o.selMesh;
  const t0 = performance.now();
  o.selMesh = buildSelectionMesh(o.positions);
  adjacency.lastMs = performance.now() - t0;
  adjacency.builds++;
  return o.selMesh;
}

function currentTags(o) {
  if (selectionUI && selectionUI.mesh && selectionUI.mesh.positions === o.positions) return selectionUI.mesh.tags;
  return o.faceTags || null;
}

// Tags restored from the session wait on the object until the selection panel builds its mesh for that part.
function applyPendingTags() {
  const o = tagTarget();
  if (!o || !selectionUI || !selectionUI.mesh || selectionUI.mesh.positions !== o.positions) return;
  if (o.faceTags && o.faceTags.length === selectionUI.mesh.nTris && o.faceTags !== selectionUI.mesh.tags) {
    const uiHasTags = selectionUI.mesh.tags.some((v) => v);
    if (!uiHasTags) { selectionUI.mesh.setTags(o.faceTags); selectionUI.refresh(); }
  }
  o.faceTags = selectionUI.mesh.tags;
}

// Adjacency (and the selection panel mesh) is only built while the Tag tab is open, or for meshes up to 1M
// triangles. A multi-million-triangle part therefore opens without a main-thread adjacency build.
const LAZY_ADJACENCY_ABOVE_TRIS = 1000000;
function adjacencyWanted(o) {
  if (currentTab === 'tag') return true;
  if (o && o.triangles > LAZY_ADJACENCY_ABOVE_TRIS) return false;
  if (selectionUI && selectionUI.mesh) return true;
  return true;
}

function syncTagTarget() {
  const o = tagTarget();
  if (o !== taggedPart) {
    if (taggedPart && selectionUI && selectionUI.mesh && selectionUI.mesh.positions === taggedPart.positions) taggedPart.faceTags = selectionUI.mesh.tags.slice();
    taggedPart = o;
  }
  const wantAdj = adjacencyWanted(o);
  if (o && wantAdj) ensureAdjacency(o);
  const lbl = $('tagTarget');
  if (lbl) lbl.textContent = o ? 'Tagging ' + o.name + ' (' + o.triangles.toLocaleString('en-US') + ' faces).' : 'Load a part to tag its surfaces.';
  for (const id of ['saveProjBtn', 'loadProjBtn']) $(id).disabled = !o;
    $('exportBtn2').disabled = !state.objects.length;
  $('export3mfBtn').disabled = !state.objects.length;
  updateReadinessUI();
  updateExportTagInfo();
  if (selectionUI && wantAdj) { selectionUI.refresh(); applyPendingTags(); }
  if (currentTab === 'tag') applyOverlay();
}

function updateExportTagInfo() {
  const dl = $('exportTagInfo');
  if (!dl) return;
  const o = tagTarget();
  const tags = o ? currentTags(o) : null;
  const rows = [];
  if (!o) rows.push(['Tagged part', 'none']);
  else {
    rows.push(['Tagged part', o.name]);
    const names = ['Support OK', 'No-Touch', 'Aesthetic / Light', 'Mating / Dimple', 'Critical Edge'];
    const counts = [0, 0, 0, 0, 0];
    if (tags) for (const v of tags) counts[v]++;
    for (let c = 1; c < 5; c++) rows.push([names[c], counts[c].toLocaleString('en-US') + ' faces']);
  }
  dl.innerHTML = rows.map(([k, v]) => '<div><dt>' + escapeHtml(String(k)) + '</dt><dd>' + escapeHtml(String(v)) + '</dd></div>').join('');
}

selectionUI = createSelectionUI({
  containerEl: $('tagHost'),
  getActiveMesh: () => {
    const o = tagTarget();
    if (!o) return null;
    return { positions: o.positions, geometry: o.mesh.geometry, matrix: worldMatrix(o).elements, key: o.id, name: o.name };
  },
  onTagsChanged: (tags) => {
    const o = tagTarget();
    if (o) o.faceTags = tags.slice();
    queueMicrotask(() => noteTagChange());
    overlay.tagPreview = null;
    if (currentTab === 'tag') applyOverlay();
    updateExportTagInfo();
    scheduleSave();
  },
});

// The panel previews mating regions by writing tag colors itself; route that through the overlay manager.
{
  const origRefresh = selectionUI.refresh;
  selectionUI.refresh = (...a) => { const r = origRefresh.apply(selectionUI, a); if (currentTab === 'tag') applyOverlay(); return r; };
}

$('saveProjBtn').onclick = () => { syncTagTarget(); selectionUI.saveProject(); };
$('loadProjBtn').onclick = () => { $('tagHost').querySelector('[data-el="file"]').click(); };
$('exportBtn2').onclick = () => exportSTL();
$('export3mfBtn').onclick = () => export3MF();

// Viewport picking for tagging. The part is raycast in world space; the hit point goes back to the part frame.
const tagRay = new THREE.Raycaster();
function pickPartFromEvent(ev) {
  const o = tagTarget();
  if (!o) return null;
  const r = renderer.domElement.getBoundingClientRect();
  const ndc = new THREE.Vector2(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1);
  tagRay.setFromCamera(ndc, camera);
  const hit = tagRay.intersectObject(o.mesh, false)[0];
  if (!hit || hit.faceIndex == null) return null;
  const lp = o.mesh.worldToLocal(hit.point.clone());
  return { triangle: hit.faceIndex, point: [lp.x, lp.y, lp.z], object: o };
}

function taggingActive() { return currentTab === 'tag' && selectionUI && selectionUI.isTagging(); }

// Capture-phase pointer routing: while a tagging tool is active, left mouse drag and one-finger touch paint or
// select faces and OrbitControls stays off. Right drag, middle drag and two-finger touch still orbit and pan.
const touchIds = new Set();
let tagPointer = null;
const canvasEl = renderer.domElement;
canvasEl.addEventListener('pointerdown', (e) => {
  if (e.pointerType === 'touch') touchIds.add(e.pointerId);
  if (!taggingActive()) return;
  if (touchIds.size > 1) { tagPointer = null; controls.enabled = true; return; }
  if (e.pointerType !== 'touch' && e.button !== 0) return;
  controls.enabled = false;
  tagPointer = e.pointerId;
  try { canvasEl.setPointerCapture(e.pointerId); } catch (err) { /* ignore */ }
  const hit = pickPartFromEvent(e);
  if (hit) selectionUI.handlePick({ triangle: hit.triangle, point: hit.point, erase: e.altKey });
  e.stopPropagation();
}, true);
canvasEl.addEventListener('pointermove', (e) => {
  if (tagPointer === null || e.pointerId !== tagPointer || !taggingActive()) return;
  e.stopPropagation();
  if (selectionUI.ui.tool !== 'brush') return;
  if (e.pointerType !== 'touch' && !(e.buttons & 1)) return;
  const hit = pickPartFromEvent(e);
  if (hit) selectionUI.handleBrush({ triangle: hit.triangle, point: hit.point, erase: e.altKey });
}, true);
function endTagPointer(e) {
  if (e.pointerType === 'touch') touchIds.delete(e.pointerId);
  if (tagPointer !== null && e.pointerId === tagPointer) { tagPointer = null; e.stopPropagation(); }
  if (!touchIds.size) controls.enabled = true;
}
canvasEl.addEventListener('pointerup', endTagPointer, true);
canvasEl.addEventListener('pointercancel', endTagPointer, true);
canvasEl.addEventListener('contextmenu', (e) => { if (taggingActive()) e.preventDefault(); });

// Mode switch inside the panel updates the cursor hint.
$('tagHost').addEventListener('click', () => { canvasEl.style.cursor = taggingActive() ? 'crosshair' : ''; });

// ---------------------------------------------------------------- Phase 2: peel risk
function currentGeneratedPeelContacts() {
  const ok = generated.support && state.objects.includes(generated.support) && generated.part && state.objects.includes(generated.part)
    && poseKeyOf(generated.part) === generated.poseKey && generated.result && Array.isArray(generated.result.peelContacts) && generated.result.peelContacts.length;
  return ok ? generated.result.peelContacts : null;
}

peelUI = createPeelUI({
  // Use the generated support plan contacts (exact tip/neck sizes, directional arm sections, transition K_t)
  // whenever the generated supports still match the current pose; imported raw support STLs fall back to mesh extraction.
  getPlanContacts: () => currentGeneratedPeelContacts(),
  containerEl: $('peelHost'),
  timelineEl: $('peelTimelineHost'),
  scene,
  getState: () => hooks.getScene(),
  onSelectZ: (z) => {
    overlay.peelZ = z;
    peelUI.setActiveZ(z);
    // move the slice plane to the scrubbed height
    const s = state.slice;
    if (s && s.nLayers) {
      const i = Math.max(0, Math.min(s.nLayers - 1, Math.round((z - s.zBase) / s.layerHeight - 0.5)));
      state.sliceLayer = i; $('layerSlider').value = i; updateSliceUI();
    }
    if (currentTab === 'peel' && overlay.mode === 'peel') applyOverlay();
  },
  hooks: {
    setPeelRisk: (r) => hooks.setPeelRisk(r),
    heatmap: {
      set() { /* supports keep warm orange; the part heatmap is painted by the overlay manager */ },
      clear() { if (currentTab === 'peel' && !(peelUI && peelUI.result && peelUI.elements.heatChk.checked)) setOverlayMode('plain'); },
      skipSupportColors: true,
    },
  },
  onResult: (res) => {
    overlay.peel = res;
    overlay.peelZ = res.worstLayerZMm;
    peelUI.setActiveZ(res.worstLayerZMm);
    state.lastPeelMs = res.totalMs;
    updateReadinessUI();
    if (currentTab === 'peel') setOverlayMode(peelUI.elements.heatChk.checked ? 'peel' : 'plain');
  },
  requestRender: () => {
    if (currentTab === 'peel' && peelUI) {
      overlay.peel = peelUI.result;
      setOverlayMode(overlayModeForTab('peel'));
    } else requestRender();
  },
  calibration: calibrationStore,
});
peelUI.elements.heatChk.addEventListener('change', () => {
  if (peelUI.elements.heatChk.checked && overlay.confidenceOn && mcReady) {
    overlay.confidenceOn = false;
    mcUI.setHeatmapChecked(false);
  }
  if (currentTab === 'peel') setOverlayMode(overlayModeForTab('peel'));
});

function confidenceOverlayActive() {
  return Boolean(overlay.confidenceOn && overlay.confidence && overlay.confidence.length && mcReady && mcUI.heatmapChecked);
}

// objects changed: adjacency, tag target, stale peel result
function onObjectsChanged() {
  if (overlay.peel && !state.objects.length) overlay.peel = null;
  if (!state.objects.some((o) => o.generated)) clearDimpleMarkers();
  updateStiffnessJumpOverlay();
  if (supportUI) supportUI.refresh();
  if (typeof autoPoseUI !== 'undefined' && autoPoseUI) autoPoseUI.refresh();
  updateReadinessUI();
  if (typeof plateUI !== 'undefined' && plateUI) plateUI.refresh();
  syncTagTarget();
  applyOverlay();
}

let mcReady = false;
// ---------------------------------------------------------------- Phase 5: plate layout & Monte Carlo confidence
const plateUI = createPlateLayoutUI({
  containerEl: $('plateLayoutAnchor'),
  getInput: () => {
    const parts = state.objects.filter((o) => o.role === 'part');
    const d = plateDims(state.printer);
    return {
      parts: parts.map((o) => ({ id: o.id, name: o.name, positions: analysisPositions(worldPositions(o)) })),
      vatConfig: { L_long_mm: d.winLong, L_short_mm: d.winShort, lcdLongMm: d.lcdLong, lcdShortMm: d.lcdShort },
      calibration: calibrationStore.get(),
    };
  },
  onExport3MF: () => export3MF(),
  onApplyOffsets: (offsets) => recordScene('Balance plate', () => {
    const lock = plateUI && plateUI.lockRotation;
    const rots = lock ? state.objects.map((o) => [o, o.user.rot.slice()]) : [];
    applyPlateOffsets(offsets);
    // Lock rotation: keep each part's chosen orientation even if a layout result carries a turn.
    for (const [o, rot] of rots) { o.user.rot = rot.slice(); applyTransform(o); }
  }),
});
function applyPlateOffsets(offsets) {
    for (const off of offsets || []) {
      const o = state.objects.find((q) => q.id === off.id);
      if (!o) continue;
      o.user.offset[0] += Number(off.dx) || 0;
      o.user.offset[1] += Number(off.dy) || 0;
      applyTransform(o);
    }
    // Supports stay with their parts: the planar follow keeps each support set under its own part.
    syncSupportFollow();
    syncTransformInputs();
    scheduleSlice();
    scheduleSave();
    requestRender();
}

const mcUI = createMonteCarloUI({
  containerEl: $('mcHost'),
  formatRotation: (rot) => appEulerFromAutoPose(Number(rot.rx) || 0, Number(rot.ry) || 0, Number(rot.rz) || 0),
  getOptimizeInput: () => {
    const target = tagTarget() || state.objects.find((o) => o.role === 'part');
    if (!target) return null;
    syncTagTarget();
    const tags = currentTags(target);
    const d = plateDims(state.printer);
    const pair = subsamplePairForAnalysis(baseFramePositions(target), worldPositions(target), tags && tags.length === target.triangles ? tags : null);
    noteAnalysis(pair);
    return {
      basePositions: pair.primary,
      worldPositions: pair.secondary,
      faceTags: pair.tags,
      calibration: calibrationStore.get(),
      vat: { L_long_mm: d.winLong, L_short_mm: d.winShort, lcd_long_mm: d.lcdLong, lcd_short_mm: d.lcdShort },
      plateBounds: { minX: 0, maxX: d.lcdLong, minY: 0, maxY: d.lcdShort },
      overhangAngleDeg: state.overhangAngleDeg,
      ...faceAngleOptions(),
      // Carry the Supports panel choices (Notched blades, Part type, Subflush dimples, sizes) into the optimizer / auto-run.
      ...(supportUI && typeof supportUI.readOptions === 'function' ? supportUI.readOptions() : {}),
    };
  },
  onOptimized: async (res, meta) => {
    const sig = meta && meta.signal;
    const ok = () => !(sig && sig.aborted);
    if (!res || !ok()) return;
    if (res.allowOrientationChange && res.winningPose && !res.winningPose.keepCurrent) {
      applyAutoPose(res.winningPose);
    }
    if (res.winningSupports && res.winningSupports.positions && res.winningSupports.positions.length >= 9) {
      const inp = supportInput();
      if (inp && ok()) installGeneratedSupports(res.winningSupports, inp);
    }
    if (!ok()) return;
    if (peelUI) {
      try {
        await peelUI.run({ contacts: res.winningSupports?.peelContacts || state.generatedPeelContacts || undefined, signal: sig });
      } catch {}
    }
  },
  onResult: (res, info) => {
    overlay.confidence = res && Array.isArray(res.confidenceByZ) ? res.confidenceByZ : null;
    overlay.confidenceOn = Boolean(info && info.showHeatmap);
    if (overlay.confidenceOn && peelUI && peelUI.elements.heatChk.checked && !info.restored) {
      peelUI.elements.heatChk.checked = false;
      peelUI.elements.heatChk.dispatchEvent(new Event('change'));
    }
    if (currentTab === 'peel') setOverlayMode(overlayModeForTab('peel'));
  },
  onHeatmapToggle: (on) => {
    overlay.confidenceOn = Boolean(on);
    if (on && peelUI && peelUI.elements.heatChk.checked) {
      peelUI.elements.heatChk.checked = false;
      peelUI.elements.heatChk.dispatchEvent(new Event('change'));
    }
    if (currentTab === 'peel') setOverlayMode(overlayModeForTab('peel'));
    else applyOverlay();
  },
  getInput: () => {
    const parts = state.objects.filter((o) => o.role === 'part');
    const target = tagTarget() || parts[0];
    if (!target) return null;
    const sups = state.objects.filter((o) => o.role === 'support');
    const d = plateDims(state.printer);
    let supPos = null;
    if (sups.length) {
      const arrs = sups.map((s) => analysisPositions(worldPositions(s)));
      supPos = new Float32Array(arrs.reduce((a, p) => a + p.length, 0));
      let off = 0;
      for (const wp of arrs) { supPos.set(wp, off); off += wp.length; }
    }
    const neighborPositions = parts.filter((p) => p.id !== target.id).map((p) => analysisPositions(worldPositions(p)));
    return {
      partPositions: analysisPositions(worldPositions(target)),
      supportPositions: supPos,
      neighborPositions,
      contacts: currentGeneratedPeelContacts(),
      printability: generated.result?.printability || null,
      supportGate: generated.result?.gate || null,
      calibration: calibrationStore.get(),
      vat: { L_long_mm: d.winLong, L_short_mm: d.winShort, lcd_long_mm: d.lcdLong, lcd_short_mm: d.lcdShort },
    };
  },
});
mcReady = true;

// ---- Drop-and-go full automatic workflow (Orient -> Support -> Peel & Confidence -> Iterate to target)
const AUTO_RUN_KEY = 'supportStudio.autoRunOnDrop';
let autoRunId = 0;
let autoRunActive = false;
let autoRunTimer = null;
let autoRunLastSummary = null;
let autoRunController = null;

// Stop any in-flight auto-run compute: abort the signal and terminate the workers so late
// results can never change the pose or supports after Cancel.
function stopAutoRunWork() {
  if (autoRunController) { try { autoRunController.abort(); } catch {} autoRunController = null; }
  try { if (autoPoseUI && autoPoseUI.cancel) autoPoseUI.cancel(); } catch {}
  try { if (supportUI && supportUI.cancel) supportUI.cancel(); } catch {}
  try { if (peelUI && peelUI.cancelRun) peelUI.cancelRun(); } catch {}
  try { if (mcUI && mcUI.cancelRun) mcUI.cancelRun(); } catch {}
}

function isAutoRunEnabled() {
  // Simple Mode waits for the Solve button, so loading models never starts the workflow by itself.
  if (document.body.classList.contains('simple-mode')) return false;
  const chk = $('autoRunDropChk');
  return chk ? Boolean(chk.checked) : true;
}

(function initAutoRunToggle() {
  const chk = $('autoRunDropChk');
  if (!chk) return;
  try {
    const saved = localStorage.getItem(AUTO_RUN_KEY);
    if (saved === '0' || saved === 'false') chk.checked = false;
    else chk.checked = true;
  } catch {}
  chk.addEventListener('change', () => {
    try { localStorage.setItem(AUTO_RUN_KEY, chk.checked ? '1' : '0'); } catch {}
    if (!chk.checked) cancelAutoRun();
  });
})();

function setAutoRunBanner({ visible = true, tone = '', title = 'Auto workflow', detail = '', pct = 0, btnText = 'Cancel' } = {}) {
  const banner = $('autoRunBanner');
  if (!banner) return;
  banner.hidden = !visible;
  banner.className = 'autorun-banner' + (tone ? ' ' + tone : '');
  const tEl = $('autoRunTitle'); if (tEl) tEl.textContent = title;
  const dEl = $('autoRunDetail'); if (dEl) dEl.textContent = detail;
  const fEl = $('autoRunFill'); if (fEl && pct !== null && Number.isFinite(Number(pct))) fEl.style.width = Math.max(0, Math.min(100, Number(pct))) + '%';
  const bEl = $('autoRunCancelBtn'); if (bEl) bEl.textContent = btnText;
  if (typeof simpleMirrorBanner === 'function') simpleMirrorBanner({ visible, tone, title, detail, pct });
}

function cancelAutoRun(hide = true) {
  autoRunId++;
  autoRunActive = false;
  stopAutoRunWork();
  if (autoRunTimer) { clearTimeout(autoRunTimer); autoRunTimer = null; }
  if (hide) setAutoRunBanner({ visible: false });
}

if ($('autoRunCancelBtn')) {
  $('autoRunCancelBtn').addEventListener('click', () => cancelAutoRun(true));
}

function scheduleAutoWorkflow(partObj) {
  stopAutoRunWork();
  const myId = ++autoRunId;
  if (autoRunTimer) { clearTimeout(autoRunTimer); autoRunTimer = null; }
  autoRunTimer = setTimeout(() => {
    autoRunTimer = null;
    if (myId !== autoRunId) return;
    runAutoWorkflow(partObj, myId);
  }, 60);
}

function densityModeNow() {
  try {
    const o = supportUI && typeof supportUI.readOptions === 'function' ? supportUI.readOptions() : {};
    const mode = String(o.densityMode || 'auto');
    const sp = Number(o.tipSpacingMm);
    if (Number.isFinite(sp) && sp > 0) {
      const preset = mode === 'light' ? 7.5 : mode === 'heavy' ? 4.0 : null;
      if (preset === null || Math.abs(sp - preset) > 0.05) return 'custom';
    }
    return mode;
  } catch (e) { return 'auto'; }
}
function densityLabel(d) {
  const s = String(d || '');
  return s ? s[0].toUpperCase() + s.slice(1) : '';
}
function densityChoiceFromResult(optRes) {
  if (optRes && optRes.chosenDensity) {
    return {
      chosen: optRes.chosenDensity,
      auto: Boolean(optRes.autoDensity),
      trials: Array.isArray(optRes.densityTrials) ? optRes.densityTrials.map((t) => ({ density: t.density, overallPct: t.overallPct, weakestLayerPct: t.weakestLayerPct, islands: t.islands, gate: t.gate, secs: t.secs })) : null,
      stopReason: optRes.densityStopReason || null,
    };
  }
  const mode = densityModeNow();
  return { chosen: mode === 'auto' ? 'balanced' : mode, auto: false, trials: null, stopReason: null };
}
function densityText(choice) {
  if (!choice || !choice.chosen) return '';
  if (choice.chosen === 'custom') return 'Density: custom tip spacing';
  return 'Density: ' + densityLabel(choice.chosen) + (choice.auto ? ' (auto)' : '');
}

async function runAutoWorkflow(partObj, runIdOverride = null) {
  const runId = runIdOverride !== null ? runIdOverride : ++autoRunId;
  const part = partObj || tagTarget() || state.objects.find((o) => o.role === 'part');
  if (!part || !state.objects.includes(part) || part.role !== 'part') return null;

  autoRunActive = true;
  autoRunLastSummary = null;
  if (autoRunController) { try { autoRunController.abort(); } catch {} }
  const controller = new AbortController();
  autoRunController = controller;
  const signal = controller.signal;
  const alive = () => !signal.aborted && runId === autoRunId && state.objects.includes(part) && part.role === 'part';

  try {
    // 1. Orient
    setAutoRunBanner({
      visible: true, title: 'Auto workflow (1/5)',
      detail: 'Orienting ' + part.name + '...', pct: 12, btnText: 'Cancel',
    });
    const apRes = await autoPoseUI.find({ signal });
    if (!alive()) return null;
    if (apRes && apRes.recommendations && apRes.recommendations.length > 0) {
      applyAutoPose(apRes.recommendations[0]);
    }
    if (!alive()) return null;

    // Auto density: the optimizer tries each density itself, so skip the separate first
    // support build, peel check, and confidence run that it would replace anyway.
    const autoDensityFirst = densityModeNow() === 'auto';
    let peelRes = null, mcRes = null;
    const targetConf = Number(mcUI.elements?.optTarget?.value ?? document.querySelector('#mcHost [data-el="optTarget"]')?.value) || 0.90;
    let gateVerdict = 'PASS', printableOk = true, initProb = 0;
    if (!autoDensityFirst) {
    // 2. Generate printable supports
    setAutoRunBanner({
      visible: true, title: 'Auto workflow (2/5)',
      detail: 'Generating printable supports (>= 45 deg braces and branches)...', pct: 38, btnText: 'Cancel',
    });
    supportUI.setMode('topo');
    await supportUI.generate({ signal });
    if (!alive()) return null;

    // 3. Simulate peel & print confidence
    setAutoRunBanner({
      visible: true, title: 'Auto workflow (3/5)',
      detail: 'Simulating peel forces and print confidence...', pct: 62, btnText: 'Cancel',
    });
    peelRes = await peelUI.run({ signal });
    if (!alive()) return null;
    mcRes = await mcUI.run({ trialCount: 120, signal });
    if (!alive()) return null;

    gateVerdict = generated.result?.gate?.verdict || 'PASS';
    printableOk = generated.result?.printability ? generated.result.printability.printable : true;
    initProb = mcRes ? Number(mcRes.successProbability || 0) : 0;
    }
    const initPassed = !autoDensityFirst && initProb >= targetConf && peelRes && peelRes.verdict === 'PASS' && gateVerdict !== 'STOP' && printableOk;

    let finalPeel = peelRes;
    let finalMc = mcRes;
    let optRes = null;
    let healRes = null;

    // 3b. Z-band support self-healing: reinforce only the failing or low-margin Z-bands and re-verify.
    const initMargin = peelRes && Number.isFinite(Number(peelRes.minMargin)) ? Number(peelRes.minMargin) : null;
    if (!autoDensityFirst && !initPassed && generated.result && generated.part === part) {
      setAutoRunBanner({
        visible: true, title: 'Auto workflow (4/5)',
        detail: 'Self-healing weak support Z-bands (min capability ratio ' + (initMargin !== null ? initMargin.toFixed(2) + 'x' : '-') + ')...', pct: 70, btnText: 'Cancel',
      });
      try {
        const sinp = supportInput();
        if (sinp && sinp.part === part) {
          const healOpts = supportUI && typeof supportUI.readOptions === 'function' ? supportUI.readOptions() : {};
          await new Promise((resolve) => setTimeout(resolve, 0));
          healRes = selfHealZBands({
            positions: sinp.positions,
            tags: sinp.tags,
            options: { ...healOpts, plateBounds: sinp.plateBounds, overhangAngleDeg: sinp.overhangAngleDeg },
            targetMargin: 1.0,
            maxPasses: 3,
            trialCount: 40,
            // Same calibrated vat and resin the Peel and Monte Carlo tabs use.
            ...(() => { try { const cp = toPeelSimParams(calibrationStore.get()); return { vat: cp.vat, resin: cp.resin }; } catch { return {}; } })(),
          });
          if (!alive()) return null;
          if (healRes && healRes.improved && healRes.supports) {
            installGeneratedSupports(healRes.supports, sinp);
            finalPeel = (await peelUI.run({ signal })) || finalPeel;
            if (!alive()) return null;
            finalMc = (await mcUI.run({ trialCount: 120, signal })) || finalMc;
            if (!alive()) return null;
          }
        }
      } catch (healErr) {
        healRes = null;
      }
    }
    const healedProb = finalMc ? Number(finalMc.successProbability || 0) : 0;
    const healedGate = generated.result?.gate?.verdict || 'PASS';
    const healedPrintable = generated.result?.printability ? generated.result.printability.printable : true;
    const healedPassed = Boolean(healRes && healRes.improved) && healedProb >= targetConf && finalPeel && finalPeel.verdict === 'PASS' && healedGate !== 'STOP' && healedPrintable;

    // 4. Iterate orientation & supports until target confidence + printable gate pass.
    // Auto density always runs the optimizer, which tries Light, Balanced, and Heavy and keeps
    // the density with the highest verified confidence (lighter on ties).
    const autoDensity = densityModeNow() === 'auto';
    if (autoDensity || (!initPassed && !healedPassed)) {
      setAutoRunBanner({
        visible: true, title: 'Auto workflow (5/5)',
        detail: 'Iterating orientation and supports toward ' + Math.round(targetConf * 100) + '% confidence...', pct: 76, btnText: 'Cancel',
      });
      const baselinePassed = autoDensity && (initPassed || healedPassed);
      const beforeOpt = baselinePassed ? { scene: captureScene(), mc: finalMc, peel: finalPeel, prob: initPassed ? initProb : healedProb } : null;
      optRes = await mcUI.optimize({
        signal,
        targetConfidence: targetConf,
        maxIterations: Number(mcUI.elements?.optPasses?.value ?? document.querySelector('#mcHost [data-el="optPasses"]')?.value) || 5,
        allowOrientationChange: true,
        onProgress: (info) => {
          if (!alive()) return;
          const p = info && Number.isFinite(Number(info.pct)) && info.pct !== null
            ? 74 + Math.round((Number(info.pct) / 100) * 24)
            : null;
          setAutoRunBanner({
            visible: true, title: 'Auto workflow (5/5)',
            detail: info?.detail || 'Optimizing to target confidence...', pct: p, btnText: 'Cancel',
          });
        },
      });
      if (!alive()) return null;
      finalMc = optRes?.monteCarlo || mcUI.result || finalMc;
      finalPeel = peelUI.result || finalPeel;
      // Keep the earlier passing result if the density search did not beat its confidence.
      if (beforeOpt && (!optRes || Number(finalMc?.successProbability || 0) < beforeOpt.prob - 1e-9)) {
        restoreScene(beforeOpt.scene);
        finalMc = beforeOpt.mc;
        finalPeel = (await peelUI.run({ signal })) || beforeOpt.peel;
        if (!alive()) return null;
        optRes = null;
      }
    }

    if (!alive()) return null;
    // Wait for the final slice so the outline and island count match the final pose.
    if (sliceTimer || sliceRunning || sliceStale) {
      setAutoRunBanner({
        visible: true, title: 'Auto workflow',
        detail: 'Updating slice...', pct: 98, btnText: 'Cancel',
      });
    }
    await waitForSliceIdle();
    if (!alive()) return null;
    setTab('peel');
    const finalPct = Math.round(finalMc?.successPct ?? ((finalMc?.successProbability || 0) * 100));
    const finalVerdict = finalPeel?.verdict || 'PASS';
    const finalGate = generated.result?.gate?.verdict || 'PASS';
    // Settled island count from the finished slice; any island above the plate blocks Ready to print.
    const islandsAbove = state.slice && state.slice.summary ? Number(state.slice.summary.islandsAbovePlate) || 0 : 0;
    const ready = finalPct >= Math.round(targetConf * 100) && finalVerdict === 'PASS' && finalGate !== 'STOP' && islandsAbove === 0;

    const healSummary = healRes ? {
      passes: healRes.healingPasses,
      beforeMinMargin: healRes.baseline.minMargin,
      afterMinMargin: healRes.healed.minMargin,
      beforePassRate: healRes.baseline.passRate,
      afterPassRate: healRes.healed.passRate,
      resinDeltaPct: healRes.improved ? healRes.resinDeltaPct : 0,
      improved: healRes.improved,
      stopReason: healRes.stopReason,
    } : null;
    const healText = healSummary
      ? ' | Z-band heal ' + healSummary.passes + (healSummary.passes === 1 ? ' pass' : ' passes') + ': min capability ratio ' + healSummary.beforeMinMargin.toFixed(2) + 'x -> ' + healSummary.afterMinMargin.toFixed(2) + 'x, resin ' + (healSummary.resinDeltaPct >= 0 ? '+' : '') + healSummary.resinDeltaPct.toFixed(1) + '%'
      : '';

    autoRunLastSummary = {
      completed: true,
      ready,
      confidencePct: finalPct,
      peelVerdict: finalVerdict,
      gateVerdict: finalGate,
      optimized: Boolean(optRes),
      density: optRes ? densityChoiceFromResult(optRes) : (autoDensity && (initPassed || healedPassed) ? { chosen: 'balanced', auto: true, trials: null, stopReason: 'kept the earlier passing result' } : densityChoiceFromResult(null)),
      zBandHeal: healSummary,
      islandsAbovePlate: islandsAbove,
    };

    setAutoRunBanner({
      visible: true,
      tone: ready ? 'done' : 'warn',
      title: ready ? 'Ready to print' : 'Auto workflow complete',
      detail: 'Confidence ' + finalPct + '% | Peel ' + finalVerdict + ' | Support gate ' + finalGate + ((() => { let n = islandsAbove; try { n = s4Uncovered().length; } catch (e) { /* keep slice count */ } return n > 0 ? ' | ' + n + (n === 1 ? ' island without support' : ' islands without support') : ''; })()) + healText,
      pct: 100,
      btnText: 'Dismiss',
    });
    return autoRunLastSummary;
  } catch (e) {
    if (runId === autoRunId) {
      setAutoRunBanner({
        visible: true, tone: 'err', title: 'Auto workflow stopped',
        detail: String(e && e.message || e), pct: 100, btnText: 'Dismiss',
      });
    }
    return null;
  } finally {
    if (runId === autoRunId) autoRunActive = false;
  }
}

// Test and Phase 2 interface
window.SupportStudio = {
  state, hooks,
  loadSample, loadFiles, exportSTL, export3MF, plateExportObjects, readinessSummary, runSlice, duplicateSelected,
  dropToPlate: () => { for (const o of state.objects) dropToPlate(o); syncTransformInputs(); scheduleSlice(); },
  centerSelected: () => { const o = selected(); if (o) { centerOnPlate(o); syncTransformInputs(); scheduleSlice(); } },
  setLayer(i) { state.sliceLayer = Math.max(0, Math.min(i, (state.slice?.nLayers || 1) - 1)); $('layerSlider').value = state.sliceLayer; updateSliceUI(); },
  worldBounds: () => state.objects.map((o) => ({ name: o.name, role: o.role, ...worldBounds(o) })),
  getDimpleExportInfo: () => ({ active: Boolean(generated.dimpledWorld), info: generated.dimpleCarveInfo, dimples: generated.result?.dimples || [] }),
  clearDimpledPart: () => { generated.dimpledWorld = null; generated.dimpleCarveInfo = null; return true; },
  effectivePartWorldPositions: (id) => { const o = id ? state.objects.find((q) => q.id === id) : tagTarget(); return o ? effectivePartWorldPositions(o) : null; },
  originalPartWorldPositions: (id) => { const o = id ? state.objects.find((q) => q.id === id) : tagTarget(); return o ? worldPositions(o) : null; },
  parseSTL, writeBinarySTL,
  ready: true,
  saveNow, restoreSession, clearSession,
  setTab, get tab() { return currentTab; },
  overlay, adjacency, ensureAdjacency,
  get selectionUI() { return selectionUI; },
  get peelUI() { return peelUI; },
  get supportUI() { return supportUI; },
  generated, runPeelOnGenerated, exportMeshes,
  autoRun: {
    get active() { return autoRunActive; },
    get enabled() { return isAutoRunEnabled(); },
    setEnabled(v) { const c = $('autoRunDropChk'); if (c) { c.checked = Boolean(v); c.dispatchEvent(new Event('change')); } },
    get lastSummary() { return autoRunLastSummary; },
    cancel: () => cancelAutoRun(true),
    run: (p) => runAutoWorkflow(p),
  },
  calibrationStore, autoPoseUI, applyAutoPose, autoPoseInput, baseFramePositions,
  plateUI, mcUI, overlayMode: () => overlay.mode,
  tagTarget, syncTagTarget, applyOverlay, pickPartFromEvent, resetView: defaultCamera,
};

// ---------------------------------------------------------------- resizable desktop sections
// Sidebar width (--sidebar-w) and 3D view height (--viewport-h) drag with the splitter bars and persist locally.
const splitLayout = document.querySelector('.layout');
const splitStage = document.querySelector('.stage');
const SIDEBAR_MIN = 280, SIDEBAR_MAX = 560, SIDEBAR_DEFAULT = 330;
const VIEWPORT_MIN = 220;
const splitStore = {
  get(k) { try { const v = localStorage.getItem(k); return v == null ? null : Number(v); } catch (e) { return null; } },
  set(k, v) { try { if (v == null) localStorage.removeItem(k); else localStorage.setItem(k, String(Math.round(v))); } catch (e) { /* private mode */ } },
};
function clampSidebar(w) {
  const max = Math.max(SIDEBAR_MIN, Math.min(SIDEBAR_MAX, window.innerWidth - 360));
  return Math.round(Math.min(max, Math.max(SIDEBAR_MIN, w)));
}
function viewportMax() {
  const r = splitStage.getBoundingClientRect();
  return Math.max(VIEWPORT_MIN, r.height - 140);
}
function clampViewport(h) { return Math.round(Math.min(viewportMax(), Math.max(VIEWPORT_MIN, h))); }
function setSidebarWidth(w, save = true) {
  const v = clampSidebar(w);
  splitLayout.style.setProperty('--sidebar-w', v + 'px');
  if (save) splitStore.set('ss.sidebarW', v);
  resize();
  return v;
}
function setViewportHeight(h, save = true) {
  if (h == null) {
    splitStage.classList.remove('split');
    splitStage.style.removeProperty('--viewport-h');
    if (save) splitStore.set('ss.viewportH', null);
  } else {
    const v = clampViewport(h);
    splitStage.classList.add('split');
    splitStage.style.setProperty('--viewport-h', v + 'px');
    if (save) splitStore.set('ss.viewportH', v);
  }
  resize();
}
const dragState = { start: 0, pos: 0 };
function initSplitters() {
  const savedW = splitStore.get('ss.sidebarW');
  if (Number.isFinite(savedW) && savedW > 0) setSidebarWidth(savedW, false);
  const savedH = splitStore.get('ss.viewportH');
  if (Number.isFinite(savedH) && savedH > 0) setViewportHeight(savedH, false);

  const side = $('splitSidebar'), view = $('splitViewport');
  function drag(el, axis, onMove, onEnd) {
    if (!el) return;
    el.addEventListener('pointerdown', (e) => {
      if (e.button !== 0 || window.innerWidth <= 900) return;
      e.preventDefault();
      dragState.start = axis === 'col' ? document.querySelector('.side').getBoundingClientRect().width : viewport.getBoundingClientRect().height;
      dragState.pos = axis === 'col' ? e.clientX : e.clientY;
      el.setPointerCapture(e.pointerId);
      el.classList.add('dragging');
      document.body.classList.add(axis === 'col' ? 'resizing-col' : 'resizing-row');
      const move = (ev) => onMove(ev);
      const up = () => {
        el.classList.remove('dragging');
        document.body.classList.remove('resizing-col', 'resizing-row');
        el.removeEventListener('pointermove', move);
        el.removeEventListener('pointerup', up);
        el.removeEventListener('pointercancel', up);
        onEnd();
        resize();
      };
      el.addEventListener('pointermove', move);
      el.addEventListener('pointerup', up);
      el.addEventListener('pointercancel', up);
    });
  }
  drag(side, 'col', (ev) => {
    setSidebarWidth(dragState.start - (ev.clientX - dragState.pos), false);
  }, () => setSidebarWidth(document.querySelector('.side').getBoundingClientRect().width, true));
  drag(view, 'row', (ev) => {
    setViewportHeight(dragState.start + (ev.clientY - dragState.pos), false);
  }, () => setViewportHeight(viewport.getBoundingClientRect().height, true));

  if (side) side.addEventListener('dblclick', () => setSidebarWidth(SIDEBAR_DEFAULT, true));
  if (view) view.addEventListener('dblclick', () => setViewportHeight(null, true));
  window.addEventListener('resize', () => {
    if (window.innerWidth <= 900) return;
    const curW = parseFloat(splitLayout.style.getPropertyValue('--sidebar-w'));
    if (Number.isFinite(curW)) setSidebarWidth(curW, false);
    if (splitStage.classList.contains('split')) {
      const curH = parseFloat(splitStage.style.getPropertyValue('--viewport-h'));
      if (Number.isFinite(curH)) setViewportHeight(curH, false);
    }
  });
}
initSplitters();

// ---------------------------------------------------------------- UI Stage 1: studio shell, tools, keyboard shortcuts, global undo history
let touchGrade = 'medium';
let touchGradePinned = false;
let studioTool = 'select';
let autoPoseRecording = false;
let optPoseBefore = null;
const history = { undo: [], redo: [], limit: 40, applying: false };

function cloneUser(u) { return { rot: u.rot.slice(), offset: u.offset.slice(), scale: userScale(u) }; }
function sameUser(a, b) { const sa = userScale(a), sb = userScale(b); return a.rot.every((v, i) => v === b.rot[i]) && a.offset.every((v, i) => v === b.offset[i]) && sa.every((v, i) => v === sb[i]); }

// Full scene snapshot: object membership and order, poses, roles, generated supports and the touch-up session.
function captureScene() {
  return {
    objects: state.objects.slice(),
    data: state.objects.map((o) => ({ o, user: cloneUser(o.user), role: o.role, positions: o.positions, geomEdited: Boolean(o.geomEdited) })),
    selected: state.selected,
    generated: { part: generated.part, result: generated.result, poseKey: generated.poseKey, support: generated.support,
      dimpledWorld: generated.dimpledWorld, dimpleCarveInfo: generated.dimpleCarveInfo,
      resultPositions: generated.result ? generated.result.positions : null,
      resultPeel: generated.result ? generated.result.peelContacts : null },
    touchupSession,
    peelContacts: state.generatedPeelContacts,
  };
}

function sceneSignature(s) {
  return s.data.map((d) => d.o.id + ':' + d.role + ':' + d.user.rot.join(',') + ':' + d.user.offset.join(',') + ':' + userScale(d.user).join(',') + ':' + d.positions.length + ':' + (d.geomEdited ? 1 : 0)).join('|')
    + '#' + s.selected + '#' + (s.generated.support ? s.generated.support.id : '-') + '#' + (s.touchupSession ? s.touchupSession.edits.length : -1);
}

function restoreScene(s) {
  for (const o of state.objects) if (!s.objects.includes(o)) modelGroup.remove(o.mesh);
  for (const d of s.data) {
    const o = d.o;
    o.user = cloneUser(d.user);
    if (o.role !== d.role) { o.role = d.role; o.mesh.material = o.role === 'support' ? supportMat : partMat; }
    o.geomEdited = Boolean(d.geomEdited);
    if (o.positions !== d.positions) {
      o.positions = d.positions;
      o.triangles = d.positions.length / 9;
      o.mesh.geometry.dispose();
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(d.positions.slice(), 3));
      geo.computeVertexNormals();
      o.mesh.geometry = geo;
      setBaseColors(o);
    }
    if (!modelGroup.children.includes(o.mesh)) modelGroup.add(o.mesh);
    applyTransform(o);
  }
  state.objects = s.objects.slice();
  state.selected = s.selected != null && state.objects.some((o) => o.id === s.selected) ? s.selected : (state.objects[0]?.id ?? null);
  generated.part = s.generated.part; generated.result = s.generated.result; generated.poseKey = s.generated.poseKey;
  generated.support = s.generated.support; generated.dimpledWorld = s.generated.dimpledWorld; generated.dimpleCarveInfo = s.generated.dimpleCarveInfo;
  if (generated.result && s.generated.resultPositions) {
    generated.result.positions = s.generated.resultPositions;
    generated.result.peelContacts = s.generated.resultPeel;
  }
  touchupSession = s.touchupSession;
  state.generatedPeelContacts = s.peelContacts;
  if (generated.support && !state.objects.includes(generated.support)) { generated.support = null; }
  syncSupportFollow();
  refreshList();
  syncTransformInputs();
  onObjectsChanged();
  if (supportUI && supportUI.setTouchupStatus) supportUI.setTouchupStatus(touchupSession ? touchupStatusText(touchupSession) : '+0 added, -0 deleted, 0 regraded');
  refreshTouchupMarkers();
  scheduleSlice();
  scheduleSave();
  requestRender();
}

function pushHistory(entry) {
  if (history.applying) return;
  history.undo.push(entry);
  if (history.undo.length > history.limit) history.undo.shift();
  history.redo = [];
  syncHistoryButtons();
}

// Run a scene-changing action and record it when anything actually changed.
function recordScene(label, fn) {
  if (history.applying) return fn();
  const before = captureScene();
  const out = fn();
  const after = captureScene();
  if (sceneSignature(before) !== sceneSignature(after)) {
    pushHistory({ label, undo: () => restoreScene(before), redo: () => restoreScene(after) });
  }
  return out;
}

function syncHistoryButtons() {
  const u = $('undoBtn'), r = $('redoBtn');
  if (u) u.disabled = history.undo.length === 0;
  if (r) r.disabled = history.redo.length === 0;
}

function undoGlobal() {
  const e = history.undo.pop();
  if (!e) return false;
  history.applying = true;
  try { e.undo(); } finally { history.applying = false; }
  history.redo.push(e);
  syncHistoryButtons();
  syncStudioChrome();
  return true;
}

function redoGlobal() {
  const e = history.redo.pop();
  if (!e) return false;
  history.applying = true;
  try { e.redo(); } finally { history.applying = false; }
  history.undo.push(e);
  syncHistoryButtons();
  syncStudioChrome();
  return true;
}

// Surface tags: snapshot the tag array before and after each change reported by the selection panel.
const tagMemo = new Map();
function tagsOf(o) {
  const t = o ? currentTags(o) : null;
  return t ? Uint8Array.from(t) : (o ? new Uint8Array(o.triangles) : null);
}
function sameTags(a, b) {
  if (!a || !b || a.length !== b.length) return false;
  for (let i = 0; i < a.length; i++) if (a[i] !== b[i]) return false;
  return true;
}
function applyTagsTo(o, tags) {
  o.faceTags = tags.slice();
  if (selectionUI && selectionUI.mesh && selectionUI.mesh.positions === o.positions) {
    selectionUI.mesh.setTags(tags);
    selectionUI.refresh();
  }
  tagMemo.set(o.id, tags.slice());
  if (currentTab === 'tag') applyOverlay();
  updateExportTagInfo();
  scheduleSave();
}
function noteTagChange() {
  try { markSummaryStale(); } catch (e) { /* not initialized */ }
  const o = tagTarget();
  if (!o) return;
  const now = tagsOf(o);
  const prev = tagMemo.has(o.id) ? tagMemo.get(o.id) : new Uint8Array(o.triangles);
  tagMemo.set(o.id, now.slice());
  if (history.applying || !prev || sameTags(prev, now)) return;
  const before = prev.slice(), after = now.slice();
  pushHistory({ label: 'Tag surfaces', undo: () => applyTagsTo(o, before), redo: () => applyTagsTo(o, after) });
}

// Support touch-up: snapshot the session edit list around each edit.
function touchEdits() { return touchupSession ? touchupSession.edits.slice() : null; }
function applyTouchEdits(session, edits) {
  if (!session || session !== touchupSession) return;
  session.edits = edits.slice();
  session.undoStack = [];
  applyTouchupResult(rebuildTouchup(session));
}
function recordTouch(label, before, session) {
  if (history.applying || !session || !before) return;
  const after = session.edits.slice();
  if (after.length === before.length && after.every((e, i) => e === before[i])) return;
  pushHistory({ label, undo: () => applyTouchEdits(session, before), redo: () => applyTouchEdits(session, after) });
}

function removeSelectedObject() {
  if (typeof selectionObjects === 'function' && selectionObjects().length > 1) { deleteSelection(); return; }
  const o = selected();
  if (!o) return;
  recordScene('Delete object', () => {
    modelGroup.remove(o.mesh);
    state.objects = state.objects.filter((q) => q !== o);
    if (generated.support === o) { generated.support = null; generated.result = null; touchupSession = null; state.generatedPeelContacts = null; }
    state.selected = state.objects[0]?.id ?? null;
    refreshList(); syncTransformInputs(); onObjectsChanged(); scheduleSlice(); scheduleSave();
  });
  syncStudioChrome();
}

// ---- tools
const TOOL_LABEL = { select: 'Select', move: 'Move', rotate: 'Rotate', scale: 'Scale', mirror: 'Mirror', tag: 'Tag Faces', add: 'Add Support', delete: 'Delete Support', grade: 'Cycle Grade' };
function supportsExist() { return state.objects.some((o) => o.role === 'support'); }

function setStudioTool(tool) {
  if (!TOOL_LABEL[tool]) return;
  if ((tool === 'add' || tool === 'delete' || tool === 'grade') && !supportsExist()) tool = 'select';
  studioTool = tool;
  const bar = $('optionsBar');
  if (bar) bar.dataset.tool = tool;
  const name = $('optToolName');
  if (name) name.textContent = TOOL_LABEL[tool];
  const group = tool === 'add' || tool === 'delete' || tool === 'grade' ? 'touch' : tool;
  for (const g of document.querySelectorAll('#optionsBar .optgroup')) g.hidden = g.dataset.for !== group;
  for (const b of document.querySelectorAll('#toolRail .railbtn[data-tool]')) b.setAttribute('aria-pressed', String(b.dataset.tool === tool));

  const touch = tool === 'add' || tool === 'delete' || tool === 'grade';
  if (supportUI && supportUI.setTouchMode) supportUI.setTouchMode(touch ? tool : 'off');
  else setTouchupMode(touch ? tool : 'off');

  if (tool === 'tag') {
    setInspectorOpen(true);
    setTab('tag');
    if (selectionUI) selectionUI.setMode('tag');
  } else if (selectionUI && selectionUI.isTagging()) {
    selectionUI.setMode('view');
  }
  if ((tool === 'move' || tool === 'rotate') && currentTab !== 'pose') setTab('pose');
  canvasEl.style.cursor = touch || tool === 'tag' ? 'crosshair' : '';
  syncStudioChrome();
}

function setInspectorOpen(open) {
  document.body.classList.toggle('inspector-off', !open);
  for (const id of ['inspectorToggleBtn']) { const b = $(id); if (b) b.setAttribute('aria-pressed', String(open)); }
  try { localStorage.setItem('ss.inspectorOff', open ? '0' : '1'); } catch (e) { /* private mode */ }
  resize();
}
function inspectorOpen() { return !document.body.classList.contains('inspector-off'); }

// Mobile bottom sheet: the grabber at the top of the inspector drags to resize and dismisses when pulled down.
{
  const handle = $('sheetHandle');
  const side = document.querySelector('.panel.side');
  const sheetMq = window.matchMedia('(max-width: 860px)');
  let sd = null;
  const vh = () => window.innerHeight || document.documentElement.clientHeight;
  const setSheetH = (px) => {
    side.style.setProperty('--sheet-h', Math.round(px) + 'px');
    handle.setAttribute('aria-valuenow', String(Math.round((px / vh()) * 100)));
  };
  const clearSheetH = () => { side.style.removeProperty('--sheet-h'); handle.setAttribute('aria-valuenow', '52'); };
  if (handle && side) {
    handle.addEventListener('pointerdown', (e) => {
      if (!sheetMq.matches || (e.pointerType === 'mouse' && e.button !== 0) || !inspectorOpen()) return;
      sd = { id: e.pointerId, y0: e.clientY, h0: side.getBoundingClientRect().height, lastY: e.clientY, lastT: performance.now(), vy: 0, moved: false };
      side.classList.add('sheet-dragging');
      try { handle.setPointerCapture(e.pointerId); } catch (err) { /* ignore */ }
      e.preventDefault();
    });
    handle.addEventListener('pointermove', (e) => {
      if (!sd || e.pointerId !== sd.id) return;
      const dy = e.clientY - sd.y0;
      if (Math.abs(dy) > 3) sd.moved = true;
      const now = performance.now();
      const dt = now - sd.lastT;
      if (dt > 8) { sd.vy = (e.clientY - sd.lastY) / dt; sd.lastY = e.clientY; sd.lastT = now; }
      // follow the finger, allowing the sheet to shrink below the resting minimum while dismissing
      setSheetH(Math.max(40, Math.min(vh() * 0.9, sd.h0 - dy)));
      e.preventDefault();
    });
    const finish = (e, cancelled) => {
      if (!sd || e.pointerId !== sd.id) return;
      const d = sd; sd = null;
      side.classList.remove('sheet-dragging');
      try { handle.releasePointerCapture(e.pointerId); } catch (err) { /* ignore */ }
      if (cancelled || !d.moved) { if (d.moved) setSheetH(d.h0); return; }
      const H = vh();
      const h = side.getBoundingClientRect().height;
      const pulled = e.clientY - d.y0;
      const flickDown = d.vy > 0.5 && pulled > 30;
      if (h < H * 0.26 || flickDown || (pulled > 120 && h < H * 0.4)) {
        setInspectorOpen(false);
        clearSheetH();
        return;
      }
      const snaps = [0.35, 0.52, 0.86].map((f) => f * H);
      let best = snaps[0];
      for (const sn of snaps) if (Math.abs(sn - h) < Math.abs(best - h)) best = sn;
      setSheetH(Math.min(H * 0.88, best));
    };
    handle.addEventListener('pointerup', (e) => finish(e, false));
    handle.addEventListener('pointercancel', (e) => finish(e, true));
    handle.addEventListener('keydown', (e) => {
      if (!sheetMq.matches) return;
      const H = vh();
      const h = side.getBoundingClientRect().height;
      const snaps = [0.35, 0.52, 0.86].map((f) => f * H);
      if (e.key === 'ArrowUp') { setSheetH(snaps.find((sn) => sn > h + 4) ?? snaps[2]); e.preventDefault(); }
      else if (e.key === 'ArrowDown') {
        const lower = snaps.filter((sn) => sn < h - 4).pop();
        if (lower === undefined) { setInspectorOpen(false); clearSheetH(); }
        else setSheetH(lower);
        e.preventDefault();
      }
    });
    const baseSetInspectorOpen = setInspectorOpen;
    setInspectorOpen = (open) => { baseSetInspectorOpen(open); if (!open && sheetMq.matches) { sd = null; side.classList.remove('sheet-dragging'); clearSheetH(); } };
  }
}

function setDrawerOpen(open) {
  document.body.classList.toggle('drawer-open', open);
  const d = $('analysisDrawer');
  if (d) d.hidden = !open;
  const b = $('drawerToggleBtn');
  if (b) b.setAttribute('aria-expanded', String(open));
  for (const id of ['layersToggleBtn', 'railLayersBtn']) { const x = $(id); if (x) x.setAttribute('aria-pressed', String(open)); }
  resize();
  requestAnimationFrame(() => { resize(); drawSlice2D(); drawChart(); if (peelUI && currentTab === 'peel') peelUI.redraw(); });
}
function drawerOpen() { return document.body.classList.contains('drawer-open'); }

function syncStudioChrome() {
  const o = selected();
  const has = state.objects.length > 0;
  const nm = $('optSelName');
  if (nm) nm.textContent = o ? o.name : (has ? 'No object selected' : 'No model loaded');
  for (const b of document.querySelectorAll('#optionsBar [data-cmd="dup"], #optionsBar [data-cmd="del"], #optionsBar [data-cmd="center"], #optionsBar [data-cmd="reset"]')) b.disabled = !o;
  for (const b of document.querySelectorAll('#optionsBar [data-cmd="drop"], #optionsBar [data-rot90]')) b.disabled = !has;
  const u = o ? o.user : { rot: [0, 0, 0], offset: [0, 0, 0] };
  [['optPosX', u.offset[0]], ['optPosY', u.offset[1]], ['optPosZ', u.offset[2]], ['optRotX', u.rot[0]], ['optRotY', u.rot[1]], ['optRotZ', u.rot[2]]].forEach(([id, v]) => {
    const el = $(id); if (!el) return;
    if (document.activeElement !== el) el.value = +Number(v).toFixed(3);
    el.disabled = !o;
  });
  const ar = $('optAutoRunChk'), src = $('autoRunDropChk');
  if (ar && src) ar.checked = src.checked;
  const sup = supportsExist();
  for (const b of document.querySelectorAll('#toolRail .railbtn[data-tool="add"], #toolRail .railbtn[data-tool="delete"], #toolRail .railbtn[data-tool="grade"]')) b.disabled = !sup;
  const tc = $('optTouchCount');
  if (tc) tc.textContent = touchupSession ? touchupStatusText(touchupSession) : (sup ? 'Generate supports to touch up tips' : 'No supports yet');
  for (const b of document.querySelectorAll('#optGrades .optpill')) b.setAttribute('aria-pressed', String(b.dataset.grade === touchGrade));
  if (selectionUI && selectionUI.ui) {
    for (const b of document.querySelectorAll('#optTagClasses .optpill')) b.setAttribute('aria-pressed', String(Number(b.dataset.optclass) === selectionUI.ui.activeClass));
    const tt = $('optTagTool'); if (tt) tt.value = selectionUI.ui.tool;
  }
  const set = (id, from) => { const a = $(id), b = $(from); if (a && b) a.textContent = b.textContent; };
  set('stLayer', 'layerIdx'); set('stLayerCount', 'layerCount'); set('stLayerZ', 'layerZ'); set('stLayerIslands', 'layerIslands');
  const rd = $('stReady'), er = $('exportReady');
  if (rd && er) rd.textContent = er.hidden ? '' : er.textContent;
  syncHistoryButtons();
}

function writeOptTransform() {
  const o = selected();
  if (!o) return;
  const map = { rotX: 'optRotX', rotY: 'optRotY', rotZ: 'optRotZ', posX: 'optPosX', posY: 'optPosY', posZ: 'optPosZ' };
  for (const [dst, src] of Object.entries(map)) $(dst).value = $(src).value;
  const prev = optPoseBefore;
  readTransformInputs();
  const next = cloneUser(o.user);
  if (prev && prev.o === o && !sameUser(prev.user, next)) {
    const pu = prev.user;
    pushHistory({
      label: 'Transform',
      undo: () => { o.user = cloneUser(pu); applyTransform(o); syncTransformInputs(); scheduleSlice(); scheduleSave(); },
      redo: () => { o.user = cloneUser(next); applyTransform(o); syncTransformInputs(); scheduleSlice(); scheduleSave(); },
    });
  }
  optPoseBefore = { o, user: next };
  syncStudioChrome();
}

function initStudioShell() {
  // Inspector and drawer state
  let inspOff = false;
  try { inspOff = localStorage.getItem('ss.inspectorOff') === '1'; } catch (e) { /* private mode */ }
  setInspectorOpen(!inspOff);
  setDrawerOpen(false);

  $('toolRail').addEventListener('click', (e) => {
    const b = e.target.closest('.railbtn[data-tool]');
    if (b && !b.disabled) setStudioTool(b.dataset.tool);
  });
  $('railLayersBtn').onclick = () => setDrawerOpen(!drawerOpen());
  $('layersToggleBtn').onclick = () => setDrawerOpen(!drawerOpen());
  $('drawerToggleBtn').onclick = () => setDrawerOpen(!drawerOpen());
  $('drawerBar').addEventListener('click', (e) => { if (!e.target.closest('button')) setDrawerOpen(!drawerOpen()); });
  $('inspectorToggleBtn').onclick = () => setInspectorOpen(!inspectorOpen());
  $('inspectorCloseBtn').onclick = () => setInspectorOpen(false);
  $('undoBtn').onclick = () => undoGlobal();
  $('redoBtn').onclick = () => redoGlobal();

  $('optionsBar').addEventListener('click', (e) => {
    const cmd = e.target.closest('[data-cmd]');
    if (cmd && !cmd.disabled) {
      const c = cmd.dataset.cmd;
      if (c === 'drop') $('dropBtn').click();
      else if (c === 'center') $('centerBtn').click();
      else if (c === 'dup') $('dupBtn').click();
      else if (c === 'del') removeSelectedObject();
      else if (c === 'reset') $('resetBtn').click();
      else if (c === 'tagUndo') { if (selectionUI) selectionUI.undo(); }
      else if (c === 'touchUndo') undoGlobal();
      else if (c === 'touchReset') {
        if (touchupSession) {
          const before = touchEdits(), s = touchupSession;
          applyTouchupResult(resetTouchup(touchupSession));
          recordTouch('Reset touch-up', before, s);
        }
      }
      syncStudioChrome();
      return;
    }
    const r90 = e.target.closest('[data-rot90]');
    if (r90 && !r90.disabled) {
      const o = selected() || state.objects[0];
      if (!o) return;
      if (!selected()) select(o.id);
      recordScene('Rotate', () => {
        const i = +r90.dataset.rot90;
        o.user.rot[i] = ((o.user.rot[i] + 90 + 180) % 360) - 180;
        applyTransform(o); syncTransformInputs(); scheduleSlice(); scheduleSave();
      });
      syncStudioChrome();
      return;
    }
    const cls = e.target.closest('[data-optclass]');
    if (cls && selectionUI) { selectionUI.setActiveClass(Number(cls.dataset.optclass)); syncStudioChrome(); return; }
    const gr = e.target.closest('[data-grade]');
    if (gr) { touchGrade = gr.dataset.grade; touchGradePinned = true; syncStudioChrome(); }
  });
  for (const id of ['optPosX', 'optPosY', 'optPosZ', 'optRotX', 'optRotY', 'optRotZ']) {
    $(id).addEventListener('focus', () => { const o = selected(); optPoseBefore = o ? { o, user: cloneUser(o.user) } : null; });
    $(id).addEventListener('change', writeOptTransform);
  }
  $('optTagTool').addEventListener('change', () => { if (selectionUI) selectionUI.setTool($('optTagTool').value); syncStudioChrome(); });
  $('optAutoRunChk').addEventListener('change', () => {
    const src = $('autoRunDropChk');
    src.checked = $('optAutoRunChk').checked;
    src.dispatchEvent(new Event('change'));
  });
  $('autoRunDropChk').addEventListener('change', () => syncStudioChrome());

  // Record scene changes from the existing buttons and inputs.
  const sceneButtons = { dupBtn: 'Duplicate', dropBtn: 'Drop to plate', centerBtn: 'Center', resetBtn: 'Reset pose', clearBtn: 'Clear all' };
  for (const [id, label] of Object.entries(sceneButtons)) {
    const el = $(id);
    const orig = el.onclick;
    el.onclick = (ev) => { recordScene(label, () => orig && orig.call(el, ev)); syncStudioChrome(); };
  }
  for (const id of ['rotX', 'rotY', 'rotZ', 'posX', 'posY', 'posZ']) {
    $(id).addEventListener('change', () => syncStudioChrome());
  }
  // Transform inputs: capture the pose before the edit commits.
  const pendingPose = new Map();
  for (const id of ['rotX', 'rotY', 'rotZ', 'posX', 'posY', 'posZ']) {
    const el = $(id);
    el.addEventListener('focus', () => { const o = selected(); if (o) pendingPose.set(o.id, cloneUser(o.user)); });
  }

  window.addEventListener('keydown', (e) => {
    const t = e.target;
    const typing = t && (t.tagName === 'INPUT' || t.tagName === 'TEXTAREA' || t.tagName === 'SELECT' || t.isContentEditable);
    const mod = e.ctrlKey || e.metaKey;
    if (mod && !e.altKey && (e.key === 'z' || e.key === 'Z' || e.key === 'y' || e.key === 'Y')) {
      if (typing) return;
      e.preventDefault();
      if (e.key === 'y' || e.key === 'Y' || e.shiftKey) redoGlobal(); else undoGlobal();
      return;
    }
    if (typing || mod || e.altKey) return;
    if (e.key === 'Tab') { e.preventDefault(); setInspectorOpen(!inspectorOpen()); return; }
    if (e.key === 'Delete' || e.key === 'Backspace') {
      if (!selected()) return;
      e.preventDefault();
      removeSelectedObject();
      return;
    }
    const k = e.key.length === 1 ? e.key.toLowerCase() : e.key;
    const toolKeys = { v: 'select', t: 'move', r: 'rotate', s: 'scale', m: 'mirror', g: 'tag', a: 'add', d: 'delete', c: 'grade' };
    if (toolKeys[k]) { e.preventDefault(); setStudioTool(toolKeys[k]); return; }
    if (k === 'l') { e.preventDefault(); setDrawerOpen(!drawerOpen()); }
  });

  if (typeof ResizeObserver !== 'undefined') {
    const ro = new ResizeObserver(() => resize());
    ro.observe(viewport);
  }
  setStudioTool('select');
  syncStudioChrome();
}

// Hook pose edits from the inspector inputs into history (change fires after the value is committed).
{
  const before = new WeakMap();
  for (const id of ['rotX', 'rotY', 'rotZ', 'posX', 'posY', 'posZ']) {
    const el = $(id);
    el.addEventListener('focus', () => { const o = selected(); if (o) before.set(el, { o, user: cloneUser(o.user) }); });
    el.addEventListener('change', () => {
      const b = before.get(el);
      const o = selected();
      if (!b || !o || b.o !== o || history.applying) { if (o) before.set(el, { o, user: cloneUser(o.user) }); return; }
      const prev = b.user, next = cloneUser(o.user);
      if (sameUser(prev, next)) return;
      pushHistory({
        label: 'Transform',
        undo: () => { o.user = cloneUser(prev); applyTransform(o); syncTransformInputs(); scheduleSlice(); scheduleSave(); },
        redo: () => { o.user = cloneUser(next); applyTransform(o); syncTransformInputs(); scheduleSlice(); scheduleSave(); },
      });
      before.set(el, { o, user: next });
    });
  }
}

function syncToolFromTouchMode(mode) {
  if (mode === 'add' || mode === 'delete' || mode === 'grade') {
    if (studioTool !== mode) setStudioTool(mode);
  } else if (studioTool === 'add' || studioTool === 'delete' || studioTool === 'grade') {
    setStudioTool('select');
  }
}

// Keep the contextual bar and status readout current after list, slice, and readiness updates.
{
  const origRefreshList = refreshList;
  refreshList = function () { const r = origRefreshList.apply(this, arguments); syncStudioChrome(); return r; };
  const origSync = syncTransformInputs;
  syncTransformInputs = function () { const r = origSync.apply(this, arguments); syncStudioChrome(); return r; };
  const origSlice = updateSliceUI;
  updateSliceUI = function () { const r = origSlice.apply(this, arguments); syncStudioChrome(); return r; };
  const origReady = updateReadinessUI;
  updateReadinessUI = function () { const r = origReady.apply(this, arguments); syncStudioChrome(); return r; };
}

initStudioShell();

// ---------------------------------------------------------------- UI Stage 2: viewport controls
// Camera presets, orthographic toggle, fit, view cube, live X/Y/Z section cut, support visibility,
// X-ray part mode, and per-object visibility.
const perspCamera = camera;
const orthoCamera = new THREE.OrthographicCamera(-1, 1, 1, -1, -5000, 10000);
orthoCamera.up.set(0, 0, 1);
let orthoOn = false;

function viewAspect() { return viewport.clientWidth / Math.max(1, viewport.clientHeight); }

// Match the orthographic frustum to the perspective view so the framed scale stays the same.
function syncOrthoFrustum() {
  const dist = Math.max(1, orthoCamera.position.distanceTo(controls.target));
  const halfH = dist * Math.tan(perspCamera.fov * DEG / 2);
  const halfW = halfH * viewAspect();
  orthoCamera.left = -halfW; orthoCamera.right = halfW;
  orthoCamera.top = halfH; orthoCamera.bottom = -halfH;
  orthoCamera.updateProjectionMatrix();
}

function setOrtho(on) {
  on = Boolean(on);
  if (on !== orthoOn) {
    if (on) {
      orthoCamera.position.copy(perspCamera.position);
      orthoCamera.quaternion.copy(perspCamera.quaternion);
      orthoCamera.zoom = 1;
      syncOrthoFrustum();
      camera = orthoCamera;
    } else {
      // Fold the orthographic zoom back into a perspective distance with the same framed scale.
      const dir = orthoCamera.position.clone().sub(controls.target);
      const dist = Math.max(1, dir.length() / Math.max(1e-6, orthoCamera.zoom));
      perspCamera.position.copy(controls.target).add(dir.normalize().multiplyScalar(dist));
      perspCamera.quaternion.copy(orthoCamera.quaternion);
      camera = perspCamera;
    }
    orthoOn = on;
    controls.object = camera;
  }
  camera.aspect = viewAspect();
  camera.updateProjectionMatrix();
  controls.update();
  const b = $('projToggle');
  if (b) { b.textContent = orthoOn ? 'Ortho' : 'Persp'; b.setAttribute('aria-pressed', orthoOn ? 'true' : 'false'); }
  updateViewCube();
  requestRender();
}

const VIEW_DIRS = {
  front: [0, -1, 0], back: [0, 1, 0], left: [-1, 0, 0], right: [1, 0, 0], top: [0, 0, 1], bottom: [0, 0, -1],
};
const VIEW_UP = { top: [0, 1, 0], bottom: [0, -1, 0] };
let camTween = null;

function tweenCamera(toPos, toUp, ms = 260) {
  camTween = null;
  const fromPos = camera.position.clone();
  const target = controls.target.clone();
  const v0 = fromPos.clone().sub(target), v1 = toPos.clone().sub(target);
  const r0 = v0.length(), r1 = v1.length();
  const d0 = v0.clone().normalize(), d1 = v1.clone().normalize();
  const q0 = camera.quaternion.clone();
  const upFrom = camera.up.clone();
  const upTo = toUp.clone();
  const endCam = camera;
  const probe = new THREE.PerspectiveCamera();
  probe.up.copy(upTo);
  probe.position.copy(toPos);
  probe.lookAt(target);
  const q1 = probe.quaternion.clone();
  const start = performance.now();
  const token = {};
  camTween = token;
  const step = () => {
    if (camTween !== token) return;
    const t = Math.min(1, (performance.now() - start) / ms);
    const e = t < 0.5 ? 2 * t * t : 1 - Math.pow(-2 * t + 2, 2) / 2;
    const d = d0.clone().lerp(d1, e);
    if (d.lengthSq() < 1e-8) d.copy(d1);
    d.normalize();
    endCam.up.copy(upFrom).lerp(upTo, e).normalize();
    endCam.position.copy(target).add(d.multiplyScalar(r0 + (r1 - r0) * e));
    endCam.quaternion.slerpQuaternions(q0, q1, e);
    if (orthoOn) syncOrthoFrustum();
    updateViewCube();
    renderCount++; renderer.render(scene, camera);
    if (t < 1) requestAnimationFrame(step);
    else { camTween = null; endCam.up.copy(upTo); controls.update(); requestRender(); }
  };
  requestAnimationFrame(step);
  setTimeout(() => { if (camTween === token) step(); }, ms + 40);
}

function setStandardView(name, animate = true) {
  const dir = VIEW_DIRS[name];
  if (!dir) return;
  const dist = Math.max(1, camera.position.distanceTo(controls.target));
  const toPos = controls.target.clone().add(new THREE.Vector3(...dir).multiplyScalar(dist));
  const toUp = new THREE.Vector3(...(VIEW_UP[name] || [0, 0, 1]));
  if (animate) tweenCamera(toPos, toUp);
  else { camTween = null; camera.up.copy(toUp); camera.position.copy(toPos); camera.lookAt(controls.target); controls.update(); updateViewCube(); requestRender(); }
  viewport.dataset.view = name;
}

function resetView() {
  camTween = null;
  camera.up.set(0, 0, 1);
  defaultCamera();
  if (orthoOn) { orthoCamera.zoom = 1; syncOrthoFrustum(); }
  viewport.dataset.view = 'default';
  updateViewCube();
  requestRender();
}

function fitView() {
  const sel = selected();
  let objs = sel && objectShown(sel) ? [sel] : state.objects.filter(objectShown);
  if (!objs.length) objs = state.objects;
  const box = new THREE.Box3();
  for (const o of objs) {
    const b = worldBounds(o);
    box.expandByPoint(new THREE.Vector3(...b.min));
    box.expandByPoint(new THREE.Vector3(...b.max));
  }
  if (box.isEmpty()) { resetView(); return; }
  camTween = null;
  const center = box.getCenter(new THREE.Vector3());
  const radius = Math.max(2, box.getSize(new THREE.Vector3()).length() / 2);
  const dir = camera.position.clone().sub(controls.target);
  if (dir.lengthSq() < 1e-8) dir.set(-190, -300, 188);
  dir.normalize();
  const vfov = perspCamera.fov * DEG;
  const hfov = 2 * Math.atan(Math.tan(vfov / 2) * viewAspect());
  const dist = radius / Math.sin(Math.min(vfov, hfov) / 2) * 1.08;
  controls.target.copy(center);
  if (orthoOn) {
    orthoCamera.zoom = 1;
    orthoCamera.position.copy(center).add(dir.multiplyScalar(dist));
    syncOrthoFrustum();
  } else {
    camera.position.copy(center).add(dir.multiplyScalar(dist));
  }
  controls.update();
  updateViewCube();
  requestRender();
}

// View cube: small 2D canvas that projects a labeled cube with the main camera orientation.
// Each face normal points along the direction the camera sits in for that standard view.
const CUBE_FACES = [
  { view: 'front', label: 'Front', n: [0, -1, 0], u: [1, 0, 0], v: [0, 0, 1] },
  { view: 'back', label: 'Back', n: [0, 1, 0], u: [-1, 0, 0], v: [0, 0, 1] },
  { view: 'right', label: 'Right', n: [1, 0, 0], u: [0, 1, 0], v: [0, 0, 1] },
  { view: 'left', label: 'Left', n: [-1, 0, 0], u: [0, -1, 0], v: [0, 0, 1] },
  { view: 'top', label: 'Top', n: [0, 0, 1], u: [1, 0, 0], v: [0, 1, 0] },
  { view: 'bottom', label: 'Bottom', n: [0, 0, -1], u: [1, 0, 0], v: [0, -1, 0] },
];
let cubeHover = null;
const cubePolys = [];
function updateViewCube() {
  const cv = $('viewCube');
  if (!cv || !cv.getContext) return;
  const ctx = cv.getContext('2d');
  const W = cv.width, H = cv.height, S = W / 72;
  ctx.setTransform(1, 0, 0, 1, 0, 0);
  ctx.clearRect(0, 0, W, H);
  camera.updateMatrixWorld();
  const e = camera.matrixWorldInverse.elements;
  // world -> camera space (x right, y up, z toward viewer)
  const toCam = (p) => [
    e[0] * p[0] + e[4] * p[1] + e[8] * p[2],
    e[1] * p[0] + e[5] * p[1] + e[9] * p[2],
    e[2] * p[0] + e[6] * p[1] + e[10] * p[2],
  ];
  const scale = 17 * S;
  const proj = (p) => { const c = toCam(p); return [W / 2 + c[0] * scale, H / 2 - c[1] * scale, c[2]]; };
  const faces = [];
  for (const f of CUBE_FACES) {
    const nc = toCam(f.n);
    if (nc[2] <= 0.02) continue;
    const corner = (su, sv) => [0, 1, 2].map((i) => f.n[i] + su * f.u[i] + sv * f.v[i]);
    const pts3 = [corner(-1, -1), corner(1, -1), corner(1, 1), corner(-1, 1)];
    faces.push({ f, depth: nc[2], pts: pts3.map(proj), center: proj(f.n), uEnd: proj([0, 1, 2].map((i) => f.n[i] + f.u[i])), vEnd: proj([0, 1, 2].map((i) => f.n[i] + f.v[i])) });
  }
  faces.sort((a, b) => a.depth - b.depth);
  cubePolys.length = 0;
  for (const fc of faces) {
    ctx.beginPath();
    fc.pts.forEach((p, i) => (i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])));
    ctx.closePath();
    const shade = 0.55 + 0.45 * fc.depth;
    const g = Math.round(236 + 14 * shade);
    ctx.fillStyle = cubeHover === fc.f.view ? '#dfe7f2' : 'rgb(' + g + ',' + g + ',' + Math.min(255, g + 2) + ')';
    ctx.fill();
    ctx.lineWidth = 1 * S;
    ctx.strokeStyle = 'rgba(0,0,0,0.16)';
    ctx.stroke();
    // label in the face plane
    const ux = fc.uEnd[0] - fc.center[0], uy = fc.uEnd[1] - fc.center[1];
    const vx = fc.vEnd[0] - fc.center[0], vy = fc.vEnd[1] - fc.center[1];
    ctx.save();
    ctx.clip();
    ctx.transform(ux / scale, uy / scale, -vx / scale, -vy / scale, fc.center[0], fc.center[1]);
    ctx.fillStyle = cubeHover === fc.f.view ? '#1d1d1f' : '#4a4a4f';
    ctx.font = '600 ' + (8.5 * S).toFixed(1) + 'px -apple-system, system-ui, sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(fc.f.label, 0, 0);
    ctx.restore();
    cubePolys.push({ view: fc.f.view, pts: fc.pts.map((p) => [p[0] / S, p[1] / S]) });
  }
}
function cubeFaceAt(ev) {
  const cv = $('viewCube');
  const r = cv.getBoundingClientRect();
  const x = (ev.clientX - r.left) * (72 / r.width), y = (ev.clientY - r.top) * (72 / r.height);
  const inside = (pts) => {
    let c = false;
    for (let i = 0, j = pts.length - 1; i < pts.length; j = i++) {
      const [xi, yi] = pts[i], [xj, yj] = pts[j];
      if ((yi > y) !== (yj > y) && x < ((xj - xi) * (y - yi)) / (yj - yi) + xi) c = !c;
    }
    return c;
  };
  for (let i = cubePolys.length - 1; i >= 0; i--) if (inside(cubePolys[i].pts)) return cubePolys[i].view;
  return null;
}
controls.addEventListener('change', () => { if (orthoOn) syncOrthoFrustum(); updateViewCube(); });

// ---------------------------------------------------------------- live section cut
const section = { enabled: false, axis: 'z', flip: false, t: { x: 1, y: 1, z: 1 }, plane: new THREE.Plane(new THREE.Vector3(0, 0, -1), 0), syncing: false };
const AXIS_INDEX = { x: 0, y: 1, z: 2 };
renderer.localClippingEnabled = true;

const sectionHelper = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ color: 0x6f9fd8, transparent: true, opacity: 0.08, side: THREE.DoubleSide, depthWrite: false }));
sectionHelper.visible = false;
sectionHelper.renderOrder = 4;
scene.add(sectionHelper);

function sectionBounds() {
  const i = AXIS_INDEX[section.axis];
  let lo = Infinity, hi = -Infinity;
  for (const o of state.objects) {
    const b = worldBounds(o);
    lo = Math.min(lo, b.min[i]); hi = Math.max(hi, b.max[i]);
  }
  if (!Number.isFinite(lo)) {
    const d = plateDims(state.printer);
    lo = 0; hi = i === 0 ? d.lcdLong : i === 1 ? d.lcdShort : 60;
  }
  const pad = Math.max(0.5, (hi - lo) * 0.01);
  return { lo: lo - pad, hi: hi + pad };
}

function sectionValue() {
  const { lo, hi } = sectionBounds();
  return lo + section.t[section.axis] * (hi - lo);
}

function applyClippingToMaterials() {
  const planes = section.enabled ? [section.plane] : null;
  scene.traverse((n) => {
    if (n === sectionHelper || !n.material) return;
    const mats = Array.isArray(n.material) ? n.material : [n.material];
    for (const m of mats) {
      if (m.clippingPlanes !== planes) { m.clippingPlanes = planes; m.needsUpdate = true; }
    }
  });
}

function updateSection(opts = {}) {
  const i = AXIS_INDEX[section.axis];
  const v = sectionValue();
  const n = new THREE.Vector3();
  // Default keeps the low side (below the cut on Z); flip keeps the high side.
  n.setComponent(i, section.flip ? 1 : -1);
  section.plane.normal.copy(n);
  section.plane.constant = section.flip ? -v : v;
  applyClippingToMaterials();
  // helper plane
  const d = plateDims(state.printer);
  let zLo = 0, zHi = 40;
  for (const o of state.objects) { const b = worldBounds(o); zLo = Math.min(zLo, b.min[2]); zHi = Math.max(zHi, b.max[2]); }
  sectionHelper.visible = false; // the cut itself shows the section; no extra plane over the plate
  if (section.axis === 'z') {
    sectionHelper.rotation.set(0, 0, 0);
    sectionHelper.scale.set(d.winLong, d.winShort, 1);
    sectionHelper.position.set(d.lcdLong / 2, d.lcdShort / 2, v);
  } else if (section.axis === 'x') {
    sectionHelper.rotation.set(0, Math.PI / 2, 0);
    sectionHelper.scale.set(d.winShort, Math.max(10, zHi - zLo + 6), 1);
    sectionHelper.position.set(v, d.lcdShort / 2, (zLo + zHi) / 2);
  } else {
    sectionHelper.rotation.set(Math.PI / 2, 0, 0);
    sectionHelper.scale.set(d.winLong, Math.max(10, zHi - zLo + 6), 1);
    sectionHelper.position.set(d.lcdLong / 2, v, (zLo + zHi) / 2);
  }
  // UI
  const dock = $('sectionDock');
  if (dock) {
    dock.dataset.axis = section.axis;
    dock.classList.toggle('on', section.enabled);
    for (const b of dock.querySelectorAll('[data-secaxis]')) b.setAttribute('aria-pressed', b.dataset.secaxis === section.axis ? 'true' : 'false');
    $('sectionFlipBtn').setAttribute('aria-pressed', section.flip ? 'true' : 'false');
    $('sectionEyeBtn').setAttribute('aria-pressed', section.enabled ? 'true' : 'false');
    $('sectionEyeBtn').title = section.enabled ? 'Hide section cut (keeps position)' : 'Show section cut';
    const sl = $('sectionSlider');
    sl.value = Math.round(section.t[section.axis] * 1000);
    $('sectionReadout').textContent = section.axis.toUpperCase() + ' ' + v.toFixed(1);
  }
  const chk = $('viewSectionChk');
  if (chk) chk.checked = section.enabled;
  // Z section follows the layer slider both ways while the cut is on.
  if (section.enabled && section.axis === 'z' && opts.fromLayer !== true && state.slice && state.slice.nLayers && opts.syncLayer) {
    let best = 0, bestD = Infinity;
    for (let k = 0; k < state.slice.nLayers; k++) { const dd = Math.abs(layerZ(k) - v); if (dd < bestD) { bestD = dd; best = k; } }
    if (best !== state.sliceLayer) {
      section.syncing = true;
      state.sliceLayer = best;
      $('layerSlider').value = best;
      updateSliceUI();
      section.syncing = false;
    }
  }
  requestRender();
}

function setSectionEnabled(on) { section.enabled = Boolean(on); updateSection(); }
function setSectionAxis(axis) {
  if (!AXIS_INDEX.hasOwnProperty(axis)) return;
  section.axis = axis;
  updateSection();
}

function syncSectionFromLayer() {
  if (section.syncing || !section.enabled || section.axis !== 'z' || !state.slice || !state.slice.nLayers) return;
  const { lo, hi } = sectionBounds();
  const z = layerZ(state.sliceLayer);
  section.t.z = Math.max(0, Math.min(1, (z - lo) / Math.max(1e-6, hi - lo)));
  updateSection({ fromLayer: true });
}

function stepLayer(delta) {
  if (!state.slice || !state.slice.nLayers) return;
  state.sliceLayer = Math.max(0, Math.min(state.slice.nLayers - 1, state.sliceLayer + delta));
  $('layerSlider').value = state.sliceLayer;
  updateSliceUI();
  scheduleSave();
}

// ---------------------------------------------------------------- support visibility, X-ray, overlays
const viewTipGroup = new THREE.Group();
viewTipGroup.name = 'viewTips';
scene.add(viewTipGroup);
const viewTipMat = new THREE.MeshBasicMaterial({ color: 0xc9702f, depthTest: false, transparent: true, opacity: 0.95 });

function clearViewTips() {
  for (const c of viewTipGroup.children.slice()) { viewTipGroup.remove(c); c.geometry.dispose(); }
}

// Contact points for Tips Only: generated touch-up tips when available, otherwise the top of each
// support column estimated from the support mesh (highest vertex in each small XY cell, above the plate).
function supportTipPoints() {
  const pts = [];
  if (touchupSession && generated.support && state.objects.includes(generated.support)) {
    for (const tip of touchupSession.current.tips || []) pts.push(supportWorldPoint(tip));
    if (pts.length) return pts;
  }
  const cell = 2.5;
  for (const o of state.objects) {
    if (o.role !== 'support' || o.hidden) continue;
    const wp = worldPositions(o);
    const best = new Map();
    for (let k = 0; k < wp.length; k += 3) {
      const x = wp[k], y = wp[k + 1], z = wp[k + 2];
      if (z < 0.6) continue;
      const key = Math.floor(x / cell) + ',' + Math.floor(y / cell);
      const cur = best.get(key);
      if (!cur || z > cur.z) best.set(key, { x, y, z });
    }
    // Merge neighboring cells that belong to the same contact.
    const cells = [...best.values()].sort((a, b) => b.z - a.z);
    const kept = [];
    for (const c of cells) {
      if (kept.some((q) => Math.hypot(q.x - c.x, q.y - c.y) < cell * 1.6 && Math.abs(q.z - c.z) < 3)) continue;
      kept.push(c);
    }
    for (const c of kept) pts.push(new THREE.Vector3(c.x, c.y, c.z));
  }
  return pts;
}

function refreshViewTips() {
  clearViewTips();
  const tipsOnly = viewState.supportVis === 'tips' && $('showSupports').checked;
  viewTipGroup.visible = tipsOnly;
  if (!tipsOnly) { requestRender(); return; }
  for (const p of supportTipPoints()) {
    const m = new THREE.Mesh(new THREE.SphereGeometry(0.8, 12, 8), viewTipMat);
    m.position.copy(p);
    m.renderOrder = 6;
    viewTipGroup.add(m);
  }
  applyClippingToMaterials();
  requestRender();
}

function setSupportVisibility(mode) {
  if (!['opaque', 'transparent', 'tips'].includes(mode)) return;
  viewState.supportVis = mode;
  applySupportAppearance();
}

function setSupportOpacity(v) {
  viewState.supportOpacity = Math.max(0.05, Math.min(0.95, Number(v) || 0.3));
  applySupportAppearance();
}

function setXray(on) {
  viewState.xray = Boolean(on);
  applySupportAppearance();
}

function applySupportAppearance() {
  const mode = viewState.supportVis;
  const transparent = mode === 'transparent';
  if (supportMat.transparent !== transparent) { supportMat.transparent = transparent; supportMat.needsUpdate = true; }
  supportMat.opacity = transparent ? viewState.supportOpacity : 1;
  supportMat.depthWrite = !transparent;
  const xr = viewState.xray;
  if (partMat.transparent !== xr) { partMat.transparent = xr; partMat.needsUpdate = true; }
  partMat.opacity = xr ? 0.38 : 1;
  partMat.depthWrite = !xr;
  for (const o of state.objects) o.mesh.visible = objectShown(o);
  for (const seg of [$('supportVisSeg'), $('supportVisSegMenu')]) {
    if (!seg) continue;
    for (const b of seg.querySelectorAll('[data-supvis]')) b.setAttribute('aria-pressed', b.dataset.supvis === mode ? 'true' : 'false');
  }
  for (const id of ['supportOpacityWrap', 'supportOpacityMenuRow']) if ($(id)) $(id).hidden = !transparent;
  for (const id of ['supportOpacity', 'supportOpacityMenu']) if ($(id)) $(id).value = viewState.supportOpacity;
  if ($('xrayBtn')) $('xrayBtn').setAttribute('aria-pressed', xr ? 'true' : 'false');
  if ($('viewXrayChk')) $('viewXrayChk').checked = xr;
  refreshViewTips();
  refreshObjectListMarks();
  requestRender();
}

function setPlateGrid(on) {
  const g = plateGroup.getObjectByName('plateGrid');
  if (g) g.visible = Boolean(on);
  requestRender();
}

// ---------------------------------------------------------------- object visibility
function refreshObjectListMarks() {
  for (const li of document.querySelectorAll('#objList li[data-id]')) {
    const o = state.objects.find((q) => q.id === +li.dataset.id);
    if (!o) continue;
    li.classList.toggle('hiddenobj', Boolean(o.hidden));
    const b = li.querySelector('.eyebtn');
    if (b) {
      b.setAttribute('aria-pressed', o.hidden ? 'false' : 'true');
      b.title = o.hidden ? 'Show' : 'Hide';
    }
  }
}

const EYE_ON = '<svg viewBox="0 0 20 20" aria-hidden="true"><path d="M2.5 10s2.8-5 7.5-5 7.5 5 7.5 5-2.8 5-7.5 5-7.5-5-7.5-5z"/><circle cx="10" cy="10" r="2.2"/></svg>';
const EYE_OFF = '<svg viewBox="0 0 20 20" aria-hidden="true"><path d="M3 3l14 14"/><path d="M8.2 5.3A8 8 0 0 1 10 5c4.7 0 7.5 5 7.5 5a13 13 0 0 1-2.3 2.8M5.4 6.6A12.6 12.6 0 0 0 2.5 10s2.8 5 7.5 5c1 0 1.9-.2 2.7-.5"/></svg>';

function decorateObjectList() {
  for (const li of document.querySelectorAll('#objList li[data-id]')) {
    const o = state.objects.find((q) => q.id === +li.dataset.id);
    if (!o || li.querySelector('.eyebtn')) continue;
    const b = document.createElement('button');
    b.type = 'button';
    b.className = 'eyebtn';
    b.dataset.eyeId = o.id;
    b.setAttribute('aria-label', (o.hidden ? 'Show ' : 'Hide ') + o.name);
    b.innerHTML = o.hidden ? EYE_OFF : EYE_ON;
    li.appendChild(b);
  }
  refreshObjectListMarks();
}

function applyObjectVisibility() {
  for (const o of state.objects) o.mesh.visible = objectShown(o);
  for (const li of document.querySelectorAll('#objList li[data-id]')) {
    const o = state.objects.find((q) => q.id === +li.dataset.id);
    const b = li && li.querySelector('.eyebtn');
    if (o && b) b.innerHTML = o.hidden ? EYE_OFF : EYE_ON;
  }
  refreshObjectListMarks();
  refreshViewTips();
  requestRender();
}

function setObjectHidden(id, hidden) {
  const o = state.objects.find((q) => q.id === id);
  if (!o) return;
  o.hidden = Boolean(hidden);
  applyObjectVisibility();
}
function hideOtherObjects(id) {
  for (const o of state.objects) o.hidden = o.id !== id;
  applyObjectVisibility();
}
function showAllObjects() {
  for (const o of state.objects) o.hidden = false;
  applyObjectVisibility();
}

let objMenuId = null;
function openObjMenu(id, x, y) {
  const menu = $('objMenu');
  objMenuId = id;
  menu.hidden = false;
  const r = menu.getBoundingClientRect();
  menu.style.left = Math.min(x, window.innerWidth - r.width - 6) + 'px';
  menu.style.top = Math.min(y, window.innerHeight - r.height - 6) + 'px';
}
function closeObjMenu() { const m = $('objMenu'); if (m) m.hidden = true; objMenuId = null; }

// ---------------------------------------------------------------- wiring
function initViewportStage2() {
  $('projToggle').onclick = () => setOrtho(!orthoOn);
  $('fitViewBtn').onclick = () => fitView();
  $('viewCube').addEventListener('click', (e) => {
    const v = cubeFaceAt(e);
    if (v) setStandardView(v);
  });
  $('viewCube').addEventListener('mousemove', (e) => {
    const v = cubeFaceAt(e);
    if (v !== cubeHover) { cubeHover = v; updateViewCube(); }
  });
  $('viewCube').addEventListener('mouseleave', () => { if (cubeHover) { cubeHover = null; updateViewCube(); } });
  $('viewCubeWrap').addEventListener('click', (e) => {
    const b = e.target.closest('.vcbtns [data-view]');
    if (b) setStandardView(b.dataset.view);
  });

  $('sectionDock').querySelector('.secaxes').addEventListener('click', (e) => {
    const b = e.target.closest('[data-secaxis]');
    if (!b) return;
    setSectionAxis(b.dataset.secaxis);
    if (!section.enabled) setSectionEnabled(true);
  });
  $('sectionSlider').addEventListener('input', () => {
    section.t[section.axis] = +$('sectionSlider').value / 1000;
    if (!section.enabled) section.enabled = true;
    updateSection({ syncLayer: true });
  });
  $('sectionFlipBtn').onclick = () => { section.flip = !section.flip; updateSection(); };
  $('sectionEyeBtn').onclick = () => setSectionEnabled(!section.enabled);
  $('viewSectionChk').onchange = () => setSectionEnabled($('viewSectionChk').checked);

  for (const seg of [$('supportVisSeg'), $('supportVisSegMenu')]) {
    seg.addEventListener('click', (e) => {
      const b = e.target.closest('[data-supvis]');
      if (b) setSupportVisibility(b.dataset.supvis);
    });
  }
  for (const id of ['supportOpacity', 'supportOpacityMenu']) $(id).addEventListener('input', () => setSupportOpacity($(id).value));
  $('xrayBtn').onclick = () => setXray(!viewState.xray);
  $('viewXrayChk').onchange = () => setXray($('viewXrayChk').checked);
  $('viewGridChk').onchange = () => setPlateGrid($('viewGridChk').checked);
  $('viewOverhangChk').onchange = () => {
    const c = $('showOverhang');
    c.checked = $('viewOverhangChk').checked;
    c.dispatchEvent(new Event('change'));
  };
  $('showOverhang').addEventListener('change', () => { $('viewOverhangChk').checked = $('showOverhang').checked; });
  $('viewJumpsChk').onchange = () => { showStiffnessJumps = $('viewJumpsChk').checked; updateStiffnessJumpOverlay(); syncStiffnessJumpVisibility(); requestRender(); };

  const menuBtn = $('viewMenuBtn');
  menuBtn.onclick = (e) => {
    e.stopPropagation();
    const m = $('viewMenu');
    m.hidden = !m.hidden;
    menuBtn.setAttribute('aria-expanded', m.hidden ? 'false' : 'true');
  };
  document.addEventListener('pointerdown', (e) => {
    if (!e.target.closest('#viewMenu') && !e.target.closest('#viewMenuBtn')) {
      $('viewMenu').hidden = true;
      menuBtn.setAttribute('aria-expanded', 'false');
    }
    if (!e.target.closest('#objMenu')) closeObjMenu();
  });

  $('objList').addEventListener('click', (e) => {
    const b = e.target.closest('.eyebtn');
    if (!b) return;
    e.stopPropagation();
    const o = state.objects.find((q) => q.id === +b.dataset.eyeId);
    if (o) setObjectHidden(o.id, !o.hidden);
  }, true);
  $('objList').addEventListener('contextmenu', (e) => {
    const li = e.target.closest('li[data-id]');
    if (!li) return;
    e.preventDefault();
    select(+li.dataset.id);
    openObjMenu(+li.dataset.id, e.clientX, e.clientY);
  });
  $('objMenu').addEventListener('click', (e) => {
    const b = e.target.closest('[data-objact]');
    if (!b || objMenuId == null) return;
    const id = objMenuId;
    const act = b.dataset.objact;
    closeObjMenu();
    if (act === 'show') setObjectHidden(id, false);
    else if (act === 'hide') setObjectHidden(id, true);
    else if (act === 'solo') hideOtherObjects(id);
    else if (act === 'all') showAllObjects();
  });

  window.addEventListener('keydown', (e) => {
    const t = e.target;
    const typing = t && (t.tagName === 'INPUT' || t.tagName === 'TEXTAREA' || t.tagName === 'SELECT' || t.isContentEditable);
    if (typing || e.ctrlKey || e.metaKey || e.altKey) return;
    if (e.key === 'Escape') { closeObjMenu(); $('viewMenu').hidden = true; return; }
    const views = { 1: 'front', 2: 'back', 3: 'left', 4: 'right', 5: 'top', 6: 'bottom' };
    if (views[e.key]) { e.preventDefault(); setStandardView(views[e.key]); return; }
    if (e.key === '0') { e.preventDefault(); setOrtho(!orthoOn); return; }
    if (e.key === 'f' || e.key === 'F') { e.preventDefault(); fitView(); return; }
    if (e.key === 'Home') { e.preventDefault(); resetView(); return; }
    if (e.key === 'ArrowUp' || e.key === 'ArrowDown') {
      if (!state.slice || !state.slice.nLayers) return;
      e.preventDefault();
      stepLayer(e.key === 'ArrowUp' ? 1 : -1);
    }
  });

  // Keep derived view state current after list, slice, and support updates.
  const origRefresh = refreshList;
  refreshList = function () { const r = origRefresh.apply(this, arguments); decorateObjectList(); applyClippingToMaterials(); refreshViewTips(); return r; };
  const origSliceUI = updateSliceUI;
  updateSliceUI = function () { const r = origSliceUI.apply(this, arguments); syncSectionFromLayer(); return r; };
  const origResize = resize;
  resize = function () { const r = origResize.apply(this, arguments); if (orthoOn) syncOrthoFrustum(); return r; };
  const origPlate = buildPlate;
  buildPlate = function () { const r = origPlate.apply(this, arguments); const c = $('viewGridChk'); if (c) setPlateGrid(c.checked); return r; };

  decorateObjectList();
  applySupportAppearance();
  updateSection();
  updateViewCube();

  Object.assign(window.SupportStudio, {
    view: {
      get camera() { return camera; },
      perspCamera, orthoCamera,
      isOrtho: () => orthoOn,
      setOrtho, setStandardView, fitView, resetView,
      controls,
      section: () => ({ enabled: section.enabled, axis: section.axis, flip: section.flip, t: section.t[section.axis], slider: +$('sectionSlider').value, normal: section.plane.normal.toArray(), constant: section.plane.constant, value: sectionValue(), clipping: (partMat.clippingPlanes || []).length }),
      setSectionEnabled, setSectionAxis,
      supportVis: () => viewState.supportVis,
      supportOpacity: () => supportMat.opacity,
      supportTransparent: () => supportMat.transparent,
      xray: () => viewState.xray,
      partOpacity: () => partMat.opacity,
      partTransparent: () => partMat.transparent,
      objects: () => state.objects.map((o) => ({ id: o.id, name: o.name, role: o.role, hidden: Boolean(o.hidden), visible: o.mesh.visible })),
      viewTips: () => ({ visible: viewTipGroup.visible, count: viewTipGroup.children.length }),
      touchupMarkers: () => touchupMarkerGroup.children.length,
      renderer,
      scene,
      cubeFaces: () => cubePolys.map((p) => ({ view: p.view, cx: p.pts.reduce((a, q) => a + q[0], 0) / p.pts.length, cy: p.pts.reduce((a, q) => a + q[1], 0) / p.pts.length })),
    },
  });
}

initViewportStage2();

// ---------------------------------------------------------------- UI Stage 3: 3D transform gizmos, drag on plate, lay flat, scale, mirror, multi-select, array
const stage3 = {
  multi: new Set(),
  snap: false,
  shift: false,
  layFlat: false,
  keepLift: false,
  gizmo: null,
  helper: null,
  proxy: new THREE.Object3D(),
  drag: null,
  plateDrag: null,
  hoverFace: null,
  edgeCache: new WeakMap(),
};
scene.add(stage3.proxy);

function ensureScale(o) { if (o && !o.user.scale) o.user.scale = [1, 1, 1]; if (o) return o.user.scale; return [1, 1, 1]; }
function selectionIds() {
  const ids = [...stage3.multi].filter((id) => state.objects.some((o) => o.id === id));
  if (state.selected != null && !ids.includes(state.selected) && state.objects.some((o) => o.id === state.selected)) ids.push(state.selected);
  return ids;
}
function selectionObjects() { return selectionIds().map((id) => state.objects.find((o) => o.id === id)).filter(Boolean); }
function markMultiList() {
  const ids = new Set(selectionIds());
  for (const li of document.querySelectorAll('#objList li[data-id]')) {
    const id = +li.dataset.id;
    li.classList.toggle('multi', ids.has(id) && id !== state.selected && ids.size > 1);
  }
}
function toggleMulti(id) {
  if (state.selected == null) { select(id); return; }
  if (!stage3.multi.has(state.selected)) stage3.multi.add(state.selected);
  if (stage3.multi.has(id) && id !== state.selected) stage3.multi.delete(id);
  else if (id !== state.selected) stage3.multi.add(id);
  else if (stage3.multi.size > 1) {
    stage3.multi.delete(id);
    state.selected = [...stage3.multi][0];
  }
  refreshList();
  syncTransformInputs();
  syncStudioChrome();
}

const origSelectS3 = select;
select = function (id) {
  stage3.multi = new Set(id == null ? [] : [id]);
  const r = origSelectS3.apply(this, arguments);
  markMultiList();
  return r;
};

function plateCenterXY() { const d = plateDims(state.printer); return [d.lcdLong / 2, d.lcdShort / 2]; }
function plateCoords(o) {
  const b = worldBounds(o);
  const c = plateCenterXY();
  return [(b.min[0] + b.max[0]) / 2 - c[0], (b.min[1] + b.max[1]) / 2 - c[1], b.min[2]];
}
function setPlateCoord(o, axis, value) {
  const cur = plateCoords(o);
  const delta = value - cur[axis];
  if (!Number.isFinite(delta)) return;
  o.user.offset[axis] += delta;
  applyTransform(o);
}
function worldPivot(o) { return new THREE.Vector3(o.center.x + o.user.offset[0], o.center.y + o.user.offset[1], o.center.z + o.user.offset[2]); }

function linear3(m) {
  const e = m.elements;
  return new THREE.Matrix3().set(e[0], e[4], e[8], e[1], e[5], e[9], e[2], e[6], e[10]);
}
function objectOrientation(o) {
  // rotation part of the world transform (scale removed)
  const L = linear3(worldMatrix(o));
  const sc = userScale(o.user);
  const m = new THREE.Matrix4().setFromMatrix3(L);
  const e = m.elements;
  for (let c = 0; c < 3; c++) { const s = sc[c] || 1; e[c * 4] /= s; e[c * 4 + 1] /= s; e[c * 4 + 2] /= s; }
  const q = new THREE.Quaternion();
  const p = new THREE.Vector3(), s = new THREE.Vector3();
  m.decompose(p, q, s);
  return q;
}
function rotateObjectWorld(o, q, pivot) {
  const R = new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(o.user.rot[0] * DEG, o.user.rot[1] * DEG, o.user.rot[2] * DEG, 'XYZ'));
  const Q = new THREE.Matrix4().makeRotationFromQuaternion(q);
  const baseLin = new THREE.Matrix4().setFromMatrix3(linear3(o.base));
  // world linear = R * S * baseLin ; new world linear = Q * old
  const Rn = new THREE.Matrix4().multiplyMatrices(Q, R).multiply(baseLin);
  const baseInv = baseLin.clone().invert();
  Rn.multiply(baseInv);
  const eul = new THREE.Euler().setFromRotationMatrix(Rn, 'XYZ');
  const oldPivot = worldPivot(o);
  o.user.rot = [eul.x / DEG, eul.y / DEG, eul.z / DEG];
  if (pivot) {
    const np = oldPivot.clone().sub(pivot).applyQuaternion(q).add(pivot);
    o.user.offset[0] += np.x - oldPivot.x;
    o.user.offset[1] += np.y - oldPivot.y;
    o.user.offset[2] += np.z - oldPivot.z;
  }
  applyTransform(o);
}

function afterTransformChange() {
  syncTransformInputs();
  scheduleSlice();
  scheduleSave();
  syncStudioChrome();
  updateGizmo();
  requestRender();
}

// ---- gizmo
function snapActive() { return stage3.snap || stage3.shift; }
function applySnapSettings() {
  const g = stage3.gizmo;
  if (!g) return;
  const on = snapActive();
  g.setTranslationSnap(on ? 1 : null);
  g.setRotationSnap(on ? 15 * DEG : null);
  g.setScaleSnap(on ? 0.05 : null);
}
function gizmoModeForTool() {
  return studioTool === 'move' ? 'translate' : studioTool === 'rotate' ? 'rotate' : studioTool === 'scale' ? 'scale' : null;
}
function updateGizmo() {
  const g = stage3.gizmo;
  if (!g) return;
  const mode = gizmoModeForTool();
  const o = selected();
  if (stage3.drag) return;
  if (!mode || !o || stage3.layFlat || !objectShown(o)) {
    if (g.object) g.detach();
    stage3.helper.visible = false;
    requestRender();
    return;
  }
  g.setMode(mode);
  g.camera = camera;
  const p = worldPivot(o);
  stage3.proxy.position.copy(p);
  stage3.proxy.quaternion.identity();
  stage3.proxy.scale.set(1, 1, 1);
  if (mode === 'scale') stage3.proxy.quaternion.copy(objectOrientation(o));
  stage3.proxy.updateMatrixWorld(true);
  if (g.object !== stage3.proxy) g.attach(stage3.proxy);
  stage3.helper.visible = true;
  applySnapSettings();
  requestRender();
}

function initGizmo(TransformControls) {
  const g = new TransformControls(camera, renderer.domElement);
  g.setSpace('world');
  g.setSize(0.85);
  stage3.gizmo = g;
  stage3.helper = g.getHelper();
  stage3.helper.visible = false;
  scene.add(stage3.helper);
  const origRender = renderer.render.bind(renderer);
  renderer.render = (s, c) => {
    g.camera = camera;
    if (section.enabled && stage3.helper) stage3.helper.traverse((n) => {
      const mats = n.material ? (Array.isArray(n.material) ? n.material : [n.material]) : [];
      for (const m of mats) if (m.clippingPlanes) { m.clippingPlanes = null; }
    });
    origRender(s, c);
  };
  g.addEventListener('dragging-changed', (e) => {
    controls.enabled = !e.value;
    if (e.value) beginGizmoDrag();
    else endGizmoDrag();
  });
  g.addEventListener('objectChange', () => { if (stage3.drag) applyGizmoDrag(); });
  updateGizmo();
}

function beginGizmoDrag() {
  const o = selected();
  if (!o) return;
  const objs = selectionObjects();
  stage3.drag = {
    mode: stage3.gizmo.mode,
    before: captureScene(),
    startPos: stage3.proxy.position.clone(),
    startQuat: stage3.proxy.quaternion.clone(),
    users: objs.map((q) => ({ o: q, user: cloneUser(q.user), pivot: worldPivot(q) })),
    pivot: worldPivot(o),
  };
  // record start users after ensuring scale arrays exist
  for (const u of stage3.drag.users) ensureScale(u.o);
  stage3.drag.users = objs.map((q) => ({ o: q, user: cloneUser(q.user), pivot: worldPivot(q) }));
}
function applyGizmoDrag() {
  const d = stage3.drag;
  if (!d) return;
  for (const u of d.users) { u.o.user = cloneUser(u.user); ensureScale(u.o); }
  if (d.mode === 'translate') {
    const delta = stage3.proxy.position.clone().sub(d.startPos);
    for (const u of d.users) {
      u.o.user.offset[0] += delta.x; u.o.user.offset[1] += delta.y; u.o.user.offset[2] += delta.z;
      applyTransform(u.o);
    }
  } else if (d.mode === 'rotate') {
    const q = stage3.proxy.quaternion.clone().multiply(d.startQuat.clone().invert());
    const multi = d.users.length > 1;
    let pivot = d.pivot;
    if (multi) pivot = selectionCenter(d.users.map((u) => u.o));
    for (const u of d.users) { applyTransform(u.o); rotateObjectWorld(u.o, q, multi ? pivot : null); }
  } else if (d.mode === 'scale') {
    let f = [stage3.proxy.scale.x, stage3.proxy.scale.y, stage3.proxy.scale.z];
    const uni = $('scaleUniformChk') && $('scaleUniformChk').checked;
    if (uni) {
      const changed = f.map((v, i) => Math.abs(v - 1) > 1e-6 ? v : null).filter((v) => v != null);
      const k = changed.length ? changed.reduce((a, b) => a * b, 1) ** (1 / changed.length) : 1;
      // the uniform handle changes all three equally; axis handles change one
      f = [k, k, k];
    }
    for (const u of d.users) {
      const s0 = userScale(u.user);
      u.o.user.scale = [0, 1, 2].map((i) => Math.max(0.01, s0[i] * (Number.isFinite(f[i]) && f[i] > 0 ? f[i] : 1)));
      applyTransform(u.o);
    }
  }
  syncTransformInputs();
  syncStudioChrome();
  requestRender();
}
function endGizmoDrag() {
  const d = stage3.drag;
  stage3.drag = null;
  if (!d) return;
  const after = captureScene();
  if (sceneSignature(d.before) !== sceneSignature(after)) {
    const label = d.mode === 'translate' ? 'Move' : d.mode === 'rotate' ? 'Rotate' : 'Scale';
    pushHistory({ label, undo: () => restoreScene(d.before), redo: () => restoreScene(after) });
  }
  afterTransformChange();
}
function selectionCenter(objs) {
  const box = new THREE.Box3();
  for (const o of objs) { const b = worldBounds(o); box.expandByPoint(new THREE.Vector3(...b.min)); box.expandByPoint(new THREE.Vector3(...b.max)); }
  return box.getCenter(new THREE.Vector3());
}

// ---- picking helpers
function eventNdc(e) {
  const r = renderer.domElement.getBoundingClientRect();
  return { rect: r, ndc: new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1) };
}
function pickPartHit(e) {
  const { ndc } = eventNdc(e);
  ray.setFromCamera(ndc, camera);
  return ray.intersectObjects(modelGroup.children.filter((m) => m.visible), false)[0] || null;
}
function gizmoHot() { return stage3.gizmo && stage3.helper.visible && stage3.gizmo.axis !== null; }

// ---- drag on plate
const platePlane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
function planePoint(e) {
  const { ndc } = eventNdc(e);
  ray.setFromCamera(ndc, camera);
  const p = new THREE.Vector3();
  return ray.ray.intersectPlane(platePlane, p) ? p : null;
}
canvasEl.addEventListener('pointerdown', (e) => {
  if (e.button !== 0 || taggingActive() || touchupMode !== 'off') return;
  if (stage3.layFlat) return;
  if (!(studioTool === 'select' || studioTool === 'move')) return;
  // Touch: one finger always orbits and two fingers always pinch/pan. The model only moves on touch
  // through the Move tool gizmo handles, never by dragging the model body.
  if (e.pointerType === 'touch' || (e.pointerType !== 'mouse' && e.pointerType !== 'pen' && matchMedia('(pointer: coarse)').matches)) return;
  if (gizmoHot()) { controls.enabled = false; return; }
  const hit = pickPartHit(e);
  if (!hit) return;
  const id = hit.object.userData.objectId;
  if (e.shiftKey) return;
  if (id !== state.selected && !selectionIds().includes(id)) select(id);
  const p = planePoint(e);
  if (!p) return;
  const objs = selectionObjects();
  stage3.plateDrag = { x: e.clientX, y: e.clientY, start: p, moved: false, before: captureScene(), users: objs.map((o) => ({ o, off: o.user.offset.slice() })), pointerId: e.pointerId };
  controls.enabled = false;
}, true);
canvasEl.addEventListener('pointermove', (e) => {
  const d = stage3.plateDrag;
  if (d) {
    if (!d.moved && Math.hypot(e.clientX - d.x, e.clientY - d.y) < 4) return;
    const p = planePoint(e);
    if (!p) return;
    d.moved = true;
    let dx = p.x - d.start.x, dy = p.y - d.start.y;
    if (snapActive()) { dx = Math.round(dx); dy = Math.round(dy); }
    for (const u of d.users) { u.o.user.offset[0] = u.off[0] + dx; u.o.user.offset[1] = u.off[1] + dy; applyTransform(u.o); }
    syncTransformInputs();
    syncStudioChrome();
    updateGizmo();
    requestRender();
    return;
  }
  if (stage3.layFlat) updateLayFlatHover(e);
});
function endPlateDrag() {
  const d = stage3.plateDrag;
  stage3.plateDrag = null;
  controls.enabled = true;
  if (!d || !d.moved) return;
  const after = captureScene();
  if (sceneSignature(d.before) !== sceneSignature(after)) pushHistory({ label: 'Move', undo: () => restoreScene(d.before), redo: () => restoreScene(after) });
  afterTransformChange();
}
canvasEl.addEventListener('pointerup', endPlateDrag);
canvasEl.addEventListener('pointercancel', endPlateDrag);
window.addEventListener('pointerup', () => { if (!stage3.gizmo || !stage3.gizmo.dragging) controls.enabled = true; });

// shift-click multi-select in the viewport (runs before the existing click-select handler)
canvasEl.addEventListener('pointerup', (e) => {
  if (!e.shiftKey || taggingActive() || touchupMode !== 'off' || stage3.layFlat) return;
  if (!downAt || Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) > 4) return;
  const hit = pickPartHit(e);
  if (!hit) return;
  e.stopImmediatePropagation();
  toggleMulti(hit.object.userData.objectId);
}, true);
$('objList').addEventListener('click', (e) => {
  if (!e.shiftKey) return;
  if (e.target.closest('button')) return;
  const li = e.target.closest('li[data-id]');
  if (!li) return;
  e.stopImmediatePropagation();
  toggleMulti(+li.dataset.id);
}, true);

// ---- lay flat
const faceHi = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshBasicMaterial({ color: 0x2f7de1, transparent: true, opacity: 0.55, side: THREE.DoubleSide, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }));
faceHi.visible = false;
faceHi.renderOrder = 5;
scene.add(faceHi);

function edgeAdjacency(o) {
  let adj = stage3.edgeCache.get(o.positions);
  if (adj) return adj;
  const pos = o.positions, n = pos.length / 9;
  const map = new Map();
  const key = (i) => Math.round(pos[i] * 1000) + ',' + Math.round(pos[i + 1] * 1000) + ',' + Math.round(pos[i + 2] * 1000);
  for (let t = 0; t < n; t++) {
    const k = [key(t * 9), key(t * 9 + 3), key(t * 9 + 6)];
    for (let e = 0; e < 3; e++) {
      const a = k[e], b = k[(e + 1) % 3];
      const ek = a < b ? a + '|' + b : b + '|' + a;
      if (!map.has(ek)) map.set(ek, []);
      map.get(ek).push(t);
    }
  }
  adj = Array.from({ length: n }, () => []);
  for (const list of map.values()) for (const a of list) for (const b of list) if (a !== b) adj[a].push(b);
  stage3.edgeCache.set(o.positions, adj);
  return adj;
}
function triNormalLocal(pos, t, out) {
  const a = new THREE.Vector3(pos[t * 9], pos[t * 9 + 1], pos[t * 9 + 2]);
  const b = new THREE.Vector3(pos[t * 9 + 3], pos[t * 9 + 4], pos[t * 9 + 5]);
  const c = new THREE.Vector3(pos[t * 9 + 6], pos[t * 9 + 7], pos[t * 9 + 8]);
  return out.crossVectors(b.sub(a), c.sub(a)).normalize();
}
function coplanarRegion(o, t0) {
  const adj = edgeAdjacency(o);
  const pos = o.positions;
  const n0 = triNormalLocal(pos, t0, new THREE.Vector3());
  const seen = new Set([t0]);
  const stack = [t0];
  const cosTol = Math.cos(1 * DEG);
  while (stack.length) {
    const t = stack.pop();
    for (const q of adj[t]) {
      if (seen.has(q)) continue;
      const nq = triNormalLocal(pos, q, new THREE.Vector3());
      if (nq.dot(n0) >= cosTol) { seen.add(q); stack.push(q); }
    }
  }
  return [...seen];
}
// World-space triangle normal, flipped to face the camera when a view ray direction is given
// (the visible side of the clicked face).
function worldNormalOfTri(o, t, rayDir) {
  const n = triNormalLocal(o.positions, t, new THREE.Vector3());
  const nm = new THREE.Matrix3().getNormalMatrix(worldMatrix(o));
  n.applyMatrix3(nm).normalize();
  if (rayDir && n.dot(rayDir) > 0) n.negate();
  return n;
}
function showFaceRegion(o, tris) {
  const wp = worldPositions(o);
  const arr = new Float32Array(tris.length * 9);
  tris.forEach((t, i) => arr.set(wp.subarray(t * 9, t * 9 + 9), i * 9));
  faceHi.geometry.dispose();
  faceHi.geometry = new THREE.BufferGeometry();
  faceHi.geometry.setAttribute('position', new THREE.BufferAttribute(arr, 3));
  faceHi.visible = true;
  requestRender();
}
function updateLayFlatHover(e) {
  const hit = pickPartHit(e);
  if (!hit || hit.faceIndex == null) { if (faceHi.visible) { faceHi.visible = false; requestRender(); } stage3.hoverFace = null; return; }
  const o = state.objects.find((q) => q.id === hit.object.userData.objectId);
  if (!o) return;
  stage3.hoverFace = { o, tri: hit.faceIndex, normal: hit.face ? hit.face.normal.clone() : null };
  showFaceRegion(o, coplanarRegion(o, hit.faceIndex));
}
function setLayFlat(on) {
  stage3.layFlat = Boolean(on) && Boolean(selected());
  if (stage3.layFlat && studioTool !== 'move' && studioTool !== 'rotate') setStudioTool('rotate');
  for (const b of document.querySelectorAll('.layflatbtn')) b.setAttribute('aria-pressed', String(stage3.layFlat));
  canvasEl.style.cursor = stage3.layFlat ? 'crosshair' : canvasEl.style.cursor;
  if (!stage3.layFlat) { faceHi.visible = false; stage3.hoverFace = null; }
  const vl = $('viewLabel');
  if (vl) vl.dataset.layflat = stage3.layFlat ? '1' : '0';
  updateGizmo();
  requestRender();
}
// ---- double-click / double-tap sets the orbit pivot to the clicked point
const orbitPivot = { lastTap: null, pointers: new Set(), multi: false, anim: null, marker: null, markerTimer: null, touchUndo: null };
const pivotRay = new THREE.Raycaster();
function pivotHitPoint(clientX, clientY) {
  const r = renderer.domElement.getBoundingClientRect();
  const ndc = new THREE.Vector2(((clientX - r.left) / r.width) * 2 - 1, -((clientY - r.top) / r.height) * 2 + 1);
  pivotRay.setFromCamera(ndc, camera);
  const meshes = modelGroup.children.filter((m) => m.visible && m.isMesh);
  const hit = pivotRay.intersectObjects(meshes, false)[0];
  if (hit) return hit.point.clone();
  const plateMeshes = plateGroup.children.filter((m) => m.isMesh && m.visible);
  const ph = pivotRay.intersectObjects(plateMeshes, false)[0];
  if (ph) return ph.point.clone();
  const p = new THREE.Vector3();
  return pivotRay.ray.intersectPlane(platePlane, p) ? p.clone() : null;
}
function showPivotMarker(p) {
  if (orbitPivot.marker) {
    scene.remove(orbitPivot.marker);
    orbitPivot.marker.traverse((n) => { if (n.geometry) n.geometry.dispose(); if (n.material) n.material.dispose(); });
    orbitPivot.marker = null;
  }
  const g = new THREE.Group();
  const dist = Math.max(1, camera.position.distanceTo(p));
  const size = dist * 0.018;
  const ring = new THREE.Mesh(new THREE.RingGeometry(size * 0.72, size, 40), new THREE.MeshBasicMaterial({ color: 0x3a3a3e, transparent: true, opacity: 0.75, side: THREE.DoubleSide, depthTest: false }));
  const dot = new THREE.Mesh(new THREE.SphereGeometry(size * 0.22, 12, 8), new THREE.MeshBasicMaterial({ color: 0x3a3a3e, transparent: true, opacity: 0.85, depthTest: false }));
  ring.quaternion.copy(camera.quaternion);
  g.add(ring, dot);
  g.position.copy(p);
  g.renderOrder = 30;
  scene.add(g);
  orbitPivot.marker = g;
  const start = performance.now();
  const token = {};
  orbitPivot.markerTimer = token;
  const step = () => {
    if (orbitPivot.markerTimer !== token || orbitPivot.marker !== g) return;
    const t = (performance.now() - start) / 600;
    if (t >= 1) {
      scene.remove(g);
      g.traverse((n) => { if (n.geometry) n.geometry.dispose(); if (n.material) n.material.dispose(); });
      orbitPivot.marker = null;
      requestRender();
      return;
    }
    const o = t < 0.5 ? 0.85 : 0.85 * (1 - (t - 0.5) / 0.5);
    ring.material.opacity = o * 0.88;
    dot.material.opacity = o;
    ring.quaternion.copy(camera.quaternion);
    requestRender();
    requestAnimationFrame(step);
  };
  requestAnimationFrame(step);
}
function setOrbitPivot(p) {
  if (!p) return;
  const fromTarget = controls.target.clone();
  const fromPos = camera.position.clone();
  const delta = p.clone().sub(fromTarget);
  const toPos = fromPos.clone().add(delta);
  const token = {};
  orbitPivot.anim = token;
  camTween = null;
  const start = performance.now();
  const ms = 320;
  const step = () => {
    if (orbitPivot.anim !== token) return;
    const t = Math.min(1, (performance.now() - start) / ms);
    const e = t < 0.5 ? 2 * t * t : 1 - Math.pow(-2 * t + 2, 2) / 2;
    controls.target.lerpVectors(fromTarget, p, e);
    camera.position.lerpVectors(fromPos, toPos, e);
    camera.lookAt(controls.target);
    if (orthoOn && typeof syncOrthoFrustum === 'function') syncOrthoFrustum();
    updateViewCube();
    requestRender();
    if (t < 1) requestAnimationFrame(step);
    else { orbitPivot.anim = null; controls.update(); requestRender(); }
  };
  requestAnimationFrame(step);
  showPivotMarker(p);
}
function orbitToolConsumesClicks() {
  return taggingActive() || touchupMode !== 'off' || Boolean(stage3.layFlat);
}
function handleOrbitDoubleTap(clientX, clientY) {
  if (taggingActive() || stage3.layFlat) return false;
  if (touchupMode !== 'off') {
    // Undo whatever the first tap of this double-tap did so no tip is added or removed.
    const u = orbitPivot.touchUndo;
    if (u && touchupSession && u.session === touchupSession) {
      try { applyTouchEdits(touchupSession, u.before); } catch (e) { /* ignore */ }
    }
    orbitPivot.touchUndo = null;
    return false;
  }
  const p = pivotHitPoint(clientX, clientY);
  if (!p) return false;
  setOrbitPivot(p);
  return true;
}
renderer.domElement.addEventListener('pointerdown', (e) => {
  orbitPivot.pointers.add(e.pointerId);
  if (orbitPivot.pointers.size > 1) { orbitPivot.multi = true; orbitPivot.lastTap = null; }
  else orbitPivot.multi = false;
  orbitPivot.anim = null;
  // Snapshot touch-up edits before this tap so a double-tap can undo the first tap.
  const lt = orbitPivot.lastTap;
  const secondOfDouble = lt && performance.now() - lt.t <= 320 && Math.hypot(e.clientX - lt.x, e.clientY - lt.y) <= 28;
  if (!secondOfDouble && orbitPivot.pointers.size === 1 && touchupMode !== 'off' && touchupSession) orbitPivot.touchUndo = { session: touchupSession, before: touchEdits() };
});
renderer.domElement.addEventListener('pointercancel', (e) => { orbitPivot.pointers.delete(e.pointerId); orbitPivot.lastTap = null; });
renderer.domElement.addEventListener('pointerup', (e) => {
  orbitPivot.pointers.delete(e.pointerId);
  if (orbitPivot.multi) { if (orbitPivot.pointers.size === 0) orbitPivot.multi = false; orbitPivot.lastTap = null; return; }
  if (e.button !== undefined && e.button !== 0 && e.pointerType === 'mouse') return;
  if (!downAt || Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) > 6) { orbitPivot.lastTap = null; return; }
  if (stage3.gizmo && stage3.gizmo.dragging) { orbitPivot.lastTap = null; return; }
  const now = performance.now();
  const last = orbitPivot.lastTap;
  if (last && now - last.t <= 320 && Math.hypot(e.clientX - last.x, e.clientY - last.y) <= 28) {
    orbitPivot.lastTap = null;
    handleOrbitDoubleTap(e.clientX, e.clientY);
    return;
  }
  orbitPivot.lastTap = { t: now, x: e.clientX, y: e.clientY };
}, false);

function layFlatOnFace(o, tri, hitNormal) {
  const n = worldNormalOfTri(o, tri, hitNormal);
  stage3.lastLay = { tri, n: n.toArray(), id: o.id };
  const q = new THREE.Quaternion().setFromUnitVectors(n, new THREE.Vector3(0, 0, -1));
  recordScene('Lay flat', () => {
    rotateObjectWorld(o, q, null);
    if (!stage3.keepLift) dropToPlate(o);
    syncTransformInputs(); scheduleSlice(); scheduleSave();
  });
  setLayFlat(false);
  afterTransformChange();
}
canvasEl.addEventListener('pointerup', (e) => {
  if (!stage3.layFlat) return;
  if (!downAt || Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) > 4) return;
  const hit = pickPartHit(e);
  if (!hit || hit.faceIndex == null) return;
  const o = state.objects.find((q) => q.id === hit.object.userData.objectId);
  if (!o) return;
  e.stopImmediatePropagation();
  layFlatOnFace(o, hit.faceIndex, ray.ray.direction.clone());
}, true);

// ---- scale
function localSize(o) {
  // size of the object along its own axes (base frame), times current scale
  const b = boundsOf(transformPositions(o.positions, o.base.elements));
  const s = ensureScale(o);
  return [0, 1, 2].map((i) => (b.max[i] - b.min[i]) * s[i]);
}
function setObjectScale(o, s) {
  ensureScale(o);
  o.user.scale = s.map((v) => Math.max(0.01, v));
  applyTransform(o);
}
function syncScaleInputs() {
  const o = selected();
  const s = o ? ensureScale(o) : [1, 1, 1];
  const size = o ? localSize(o) : [0, 0, 0];
  const pct = $('scalePct');
  if (pct && document.activeElement !== pct) pct.value = +(s[0] * 100).toFixed(2);
  ['scaleSizeX', 'scaleSizeY', 'scaleSizeZ'].forEach((id, i) => { const el = $(id); if (el && document.activeElement !== el) el.value = +size[i].toFixed(3); if (el) el.disabled = !o; });
  if (pct) pct.disabled = !o;
  const rb = $('scaleResetBtn'); if (rb) rb.disabled = !o;
}
function commitScale(fn, label = 'Scale') {
  const o = selected();
  if (!o) return;
  recordScene(label, () => { fn(o); syncTransformInputs(); scheduleSlice(); scheduleSave(); });
  afterTransformChange();
}

// ---- mirror (bake into positions so winding and sessions stay consistent)
function replacePositions(o, positions) {
  o.positions = positions;
  o.triangles = positions.length / 9;
  o.mesh.geometry.dispose();
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(positions.slice(), 3));
  geo.computeVertexNormals();
  o.mesh.geometry = geo;
  setBaseColors(o);
}
function mirrorObject(o, axis) {
  const W = worldMatrix(o);
  const wp = worldPositions(o);
  const b = boundsOf(wp);
  const c = (b.min[axis] + b.max[axis]) / 2;
  const out = new Float32Array(wp.length);
  for (let i = 0; i < wp.length; i += 3) { out[i] = wp[i]; out[i + 1] = wp[i + 1]; out[i + 2] = wp[i + 2]; out[i + axis] = 2 * c - wp[i + axis]; }
  // flip winding: swap vertices 1 and 2
  for (let t = 0; t < out.length; t += 9) {
    for (let k = 0; k < 3; k++) { const tmp = out[t + 3 + k]; out[t + 3 + k] = out[t + 6 + k]; out[t + 6 + k] = tmp; }
  }
  const inv = W.clone().invert();
  const local = transformPositions(out, inv.elements);
  replacePositions(o, local);
  o.geomEdited = true;
  if (generated.part === o || generated.support === o) {
    generated.dimpledWorld = null; generated.dimpleCarveInfo = null;
  }
  applyTransform(o);
}
function signedVolume(pos) {
  let v = 0;
  for (let t = 0; t < pos.length; t += 9) {
    const ax = pos[t], ay = pos[t + 1], az = pos[t + 2];
    const bx = pos[t + 3], by = pos[t + 4], bz = pos[t + 5];
    const cx = pos[t + 6], cy = pos[t + 7], cz = pos[t + 8];
    v += ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
  }
  return v / 6;
}

// ---- duplicate array
function duplicateArray(count, gap) {
  const src = selectionObjects();
  if (!src.length) return 0;
  count = Math.max(1, Math.min(50, Math.round(count) || 1));
  gap = Math.max(0, Number(gap) || 0);
  const d = plateDims(state.printer);
  // group bounds
  const gb = { min: [Infinity, Infinity, Infinity], max: [-Infinity, -Infinity, -Infinity] };
  for (const o of src) { const b = worldBounds(o); for (let i = 0; i < 3; i++) { gb.min[i] = Math.min(gb.min[i], b.min[i]); gb.max[i] = Math.max(gb.max[i], b.max[i]); } }
  const w = gb.max[0] - gb.min[0], h = gb.max[1] - gb.min[1];
  const stepX = w + gap, stepY = h + gap;
  const placed = state.objects.map((o) => worldBounds(o));
  const overlaps = (b) => placed.some((p) => b.min[0] < p.max[0] + gap - 1e-6 && b.max[0] > p.min[0] - gap + 1e-6 && b.min[1] < p.max[1] + gap - 1e-6 && b.max[1] > p.min[1] - gap + 1e-6);
  const candidates = [];
  const cols = Math.max(1, Math.floor((d.lcdLong + gap) / stepX));
  const rows = Math.max(1, Math.floor((d.lcdShort + gap) / stepY));
  for (let r = -rows; r <= rows; r++) for (let c = -cols; c <= cols; c++) {
    if (!r && !c) continue;
    candidates.push([c * stepX, r * stepY]);
  }
  candidates.sort((a, b) => (Math.hypot(a[0], a[1]) - Math.hypot(b[0], b[1])) || (b[1] - a[1]) || (a[0] - b[0]));
  const slots = [];
  let made = 0;
  const newIds = [];
  recordScene('Duplicate array', () => {
    for (const [dx, dy] of candidates) {
      if (made >= count) break;
      const nb = { min: [gb.min[0] + dx, gb.min[1] + dy, gb.min[2]], max: [gb.max[0] + dx, gb.max[1] + dy, gb.max[2]] };
      if (nb.min[0] < 0 || nb.max[0] > d.lcdLong || nb.min[1] < 0 || nb.max[1] > d.lcdShort) continue;
      if (overlaps(nb)) continue;
      slots.push([dx, dy]);
      for (const o of src) {
        const copy = addObject(o.name.replace(/\.stl$/i, '') + ' copy.stl', o.positions.slice(), { role: o.role, base: o.base, user: cloneUser(o.user), sourceKey: o.sourceKey });
        copy.source = o.source;
        copy.geomEdited = o.geomEdited;
        bakeFollowIntoCopy(o, copy);
        if (o.faceTags) copy.faceTags = o.faceTags.slice();
        copy.user.offset[0] += dx;
        copy.user.offset[1] += dy;
        applyTransform(copy);
        newIds.push(copy.id);
      }
      placed.push(nb);
      made++;
    }
    // If the plate has no free spot left, keep going in a row to the right of everything so copies never overlap.
    if (made < count) {
      let right = -Infinity;
      for (const p of placed) right = Math.max(right, p.max[0]);
      let dx = right + gap - gb.min[0];
      while (made < count) {
        for (const o of src) {
          const copy = addObject(o.name.replace(/\.stl$/i, '') + ' copy.stl', o.positions.slice(), { role: o.role, base: o.base, user: cloneUser(o.user), sourceKey: o.sourceKey });
          copy.source = o.source;
          copy.geomEdited = o.geomEdited;
          bakeFollowIntoCopy(o, copy);
          if (o.faceTags) copy.faceTags = o.faceTags.slice();
          copy.user.offset[0] += dx;
          applyTransform(copy);
        }
        dx += stepX;
        made++;
      }
    }
    refreshList(); onObjectsChanged(); scheduleSlice(); scheduleSave();
  });
  syncStudioChrome();
  return made;
}

function deleteSelection() {
  const objs = selectionObjects();
  if (objs.length <= 1) { removeSelectedObject(); return; }
  recordScene('Delete objects', () => {
    for (const o of objs) {
      modelGroup.remove(o.mesh);
      if (generated.support === o) { generated.support = null; generated.result = null; touchupSession = null; state.generatedPeelContacts = null; }
    }
    state.objects = state.objects.filter((q) => !objs.includes(q));
    state.selected = state.objects[0]?.id ?? null;
    stage3.multi = new Set(state.selected == null ? [] : [state.selected]);
    refreshList(); syncTransformInputs(); onObjectsChanged(); scheduleSlice(); scheduleSave();
  });
  syncStudioChrome();
}

function initStage3() {
  // contextual bar wiring
  for (const c of document.querySelectorAll('.snapChk')) c.addEventListener('change', () => {
    stage3.snap = c.checked;
    for (const x of document.querySelectorAll('.snapChk')) x.checked = stage3.snap;
    applySnapSettings();
  });
  for (const c of document.querySelectorAll('.keepLiftChk')) c.addEventListener('change', () => {
    stage3.keepLift = c.checked;
    for (const x of document.querySelectorAll('.keepLiftChk')) x.checked = stage3.keepLift;
  });
  const plateIds = { selPlateX: 0, selPlateY: 1, selPlateZ: 2, platePosX: 0, platePosY: 1, platePosZ: 2 };
  const plateBefore = new WeakMap();
  for (const [id, axis] of Object.entries(plateIds)) {
    const el = $(id);
    if (!el) continue;
    el.addEventListener('focus', () => { plateBefore.set(el, captureScene()); });
    el.addEventListener('change', () => {
      const o = selected();
      if (!o) return;
      const v = parseFloat(el.value);
      if (!Number.isFinite(v)) return;
      const before = plateBefore.get(el) || captureScene();
      const objs = selectionObjects();
      const cur = plateCoords(o)[axis];
      if (Math.abs(v - cur) < 1e-3) return;
      for (const q of objs) { q.user.offset[axis] += v - cur; applyTransform(q); }
      const after = captureScene();
      if (sceneSignature(before) !== sceneSignature(after)) pushHistory({ label: 'Move', undo: () => restoreScene(before), redo: () => restoreScene(after) });
      plateBefore.set(el, after);
      afterTransformChange();
    });
  }
  $('scalePct').addEventListener('change', () => {
    const v = parseFloat($('scalePct').value);
    if (!(v > 0)) return;
    commitScale((o) => {
      const s0 = ensureScale(o);
      const k = v / 100;
      if ($('scaleUniformChk').checked) setObjectScale(o, [k, k, k]);
      else setObjectScale(o, [k, s0[1] * k / (s0[0] || 1), s0[2] * k / (s0[0] || 1)]);
    });
  });
  ['scaleSizeX', 'scaleSizeY', 'scaleSizeZ'].forEach((id, i) => {
    $(id).addEventListener('change', () => {
      const v = parseFloat($(id).value);
      if (!(v > 0)) return;
      commitScale((o) => {
        const size = localSize(o);
        const s0 = ensureScale(o).slice();
        if (!(size[i] > 0)) return;
        const k = v / size[i];
        if ($('scaleUniformChk').checked) setObjectScale(o, s0.map((x) => x * k));
        else { s0[i] *= k; setObjectScale(o, s0); }
      });
    });
  });
  $('scaleResetBtn').addEventListener('click', () => commitScale((o) => setObjectScale(o, [1, 1, 1]), 'Reset scale'));
  $('optionsBar').addEventListener('click', (e) => {
    const f = e.target.closest('[data-flip]');
    if (f && !f.disabled) {
      const axis = +f.dataset.flip;
      const objs = selectionObjects();
      if (!objs.length) return;
      recordScene('Mirror', () => { for (const o of objs) mirrorObject(o, axis); scheduleSlice(); scheduleSave(); onObjectsChanged(); });
      afterTransformChange();
      return;
    }
    const lf = e.target.closest('[data-cmd="layflat"]');
    if (lf) { setLayFlat(!stage3.layFlat); return; }
  });
  $('arrayBtn').addEventListener('click', (e) => {
    e.stopPropagation();
    const pop = $('arrayPop');
    pop.hidden = !pop.hidden;
    $('arrayBtn').setAttribute('aria-expanded', String(!pop.hidden));
  });
  $('arrayApply').addEventListener('click', () => {
    duplicateArray(parseFloat($('arrayCount').value), parseFloat($('arrayGap').value));
    $('arrayPop').hidden = true;
    $('arrayBtn').setAttribute('aria-expanded', 'false');
  });
  document.addEventListener('click', (e) => {
    const pop = $('arrayPop');
    if (!pop.hidden && !e.target.closest('.arraywrap')) { pop.hidden = true; $('arrayBtn').setAttribute('aria-expanded', 'false'); }
  });

  window.addEventListener('keydown', (e) => {
    if (e.key === 'Shift') { stage3.shift = true; applySnapSettings(); }
    const t = e.target;
    const typing = t && (t.tagName === 'INPUT' || t.tagName === 'TEXTAREA' || t.tagName === 'SELECT' || t.isContentEditable);
    if (typing || e.ctrlKey || e.metaKey || e.altKey) return;
    if (e.key === 'Escape' && stage3.layFlat) { setLayFlat(false); return; }
    if ((e.key === 'b' || e.key === 'B') && selected()) { e.preventDefault(); setLayFlat(!stage3.layFlat); }
  });
  window.addEventListener('keyup', (e) => { if (e.key === 'Shift') { stage3.shift = false; applySnapSettings(); } });

  // multi-aware delete and drop/center
  const origRemove = removeSelectedObject;
  // Delete key calls removeSelectedObject by name, so reassigning the binding works for later calls only if it is a let/function declaration.
  void origRemove;

  const origSync = syncStudioChrome;
  syncStudioChrome = function () {
    const r = origSync.apply(this, arguments);
    const o = selected();
    const ids = selectionIds();
    const nm = $('optSelName');
    if (nm && ids.length > 1) nm.textContent = ids.length + ' selected';
    for (const pre of ['selPlate', 'platePos']) {
      const vals = o ? plateCoords(o) : [0, 0, 0];
      ['X', 'Y', 'Z'].forEach((ax, i) => { const el = $(pre + ax); if (!el) return; if (document.activeElement !== el) el.value = +vals[i].toFixed(3); el.disabled = !o; });
    }
    syncScaleInputs();
    for (const b of document.querySelectorAll('[data-flip]')) b.disabled = !o;
    const ab = $('arrayBtn'); if (ab) ab.disabled = !o;
    for (const b of document.querySelectorAll('.layflatbtn')) { b.disabled = !o; b.setAttribute('aria-pressed', String(stage3.layFlat)); }
    markMultiList();
    updateGizmo();
    return r;
  };
  const origTool = setStudioTool;
  setStudioTool = function (tool) {
    if (stage3.layFlat && tool !== 'move' && tool !== 'rotate') { stage3.layFlat = false; faceHi.visible = false; }
    const r = origTool.apply(this, arguments);
    updateGizmo();
    return r;
  };
  const origRefresh = refreshList;
  refreshList = function () { const r = origRefresh.apply(this, arguments); markMultiList(); return r; };

  import('./vendor/three/controls/TransformControls.js').then((m) => initGizmo(m.TransformControls)).catch((e) => console.error('Transform gizmo failed', e));

  Object.assign(window.SupportStudio, {
    stage3: {
      tool: () => studioTool,
      gizmo: () => ({ visible: Boolean(stage3.helper && stage3.helper.visible), mode: stage3.gizmo ? stage3.gizmo.mode : null, attached: Boolean(stage3.gizmo && stage3.gizmo.object), translationSnap: stage3.gizmo ? stage3.gizmo.translationSnap : null, rotationSnap: stage3.gizmo ? stage3.gizmo.rotationSnap : null, scaleSnap: stage3.gizmo ? stage3.gizmo.scaleSnap : null }),
      selection: () => selectionIds(),
      plateCoords: () => { const o = selected(); return o ? plateCoords(o) : null; },
      layFlat: () => stage3.layFlat, lastLay: () => stage3.lastLay || null,
      scale: (id) => { const o = id ? state.objects.find((q) => q.id === id) : selected(); return o ? ensureScale(o).slice() : null; },
      localSize: () => { const o = selected(); return o ? localSize(o) : null; },
      signedVolume: (id) => { const o = id ? state.objects.find((q) => q.id === id) : selected(); return o ? signedVolume(worldPositions(o)) : null; },
      worldNormalOfTri: (tri) => { const o = selected(); return o ? worldNormalOfTri(o, tri, null).toArray() : null; },
      faceNormalTowardCamera: (tri) => {
        const o = selected();
        if (!o) return null;
        const wp = worldPositions(o);
        const c = new THREE.Vector3((wp[tri * 9] + wp[tri * 9 + 3] + wp[tri * 9 + 6]) / 3, (wp[tri * 9 + 1] + wp[tri * 9 + 4] + wp[tri * 9 + 7]) / 3, (wp[tri * 9 + 2] + wp[tri * 9 + 5] + wp[tri * 9 + 8]) / 3);
        const n = worldNormalOfTri(o, tri, null);
        if (n.dot(camera.position.clone().sub(c)) < 0) n.negate();
        return { normal: n.toArray(), point: c.toArray(), region: coplanarRegion(o, tri).length };
      },
      projectWorld: (p) => {
        const v = new THREE.Vector3(p[0], p[1], p[2]).project(camera);
        const r = renderer.domElement.getBoundingClientRect();
        return [r.left + (v.x + 1) / 2 * r.width, r.top + (1 - v.y) / 2 * r.height];
      },
      triangles: () => { const o = selected(); return o ? o.triangles : 0; },
      setLayFlat,
      lockRotation: () => plateUI.lockRotation,
      duplicateArray,
      historyDepth: () => history.undo.length,
    },
  });
  syncStudioChrome();
}
initStage3();

// ---------------------------------------------------------------- UI Stage 4: support and surface editing ergonomics
// Touchpoint brush, Support All Minima, click-to-fly risk flags with + Tip, and the top-bar print readiness chip.
const stage4 = {
  brush: false,
  spacing: 3.0,
  stroke: null,
  consumedClick: false,
  minima: [],
  minimaNote: '',
  pulse: null,
  lastFly: null,
  flyCount: 0,
};

function s4PartObjects() { return state.objects.filter((o) => o.role !== 'support' && o.mesh.visible); }
function s4GeneratedActive() { return Boolean(generated.support && state.objects.includes(generated.support) && generated.result); }
function s4TouchupReady() { return Boolean(touchupSession && s4GeneratedActive()); }

function s4TipPoints() {
  if (!s4TouchupReady()) return [];
  return (touchupSession.current.tips || []).map((t) => { const p = supportWorldPoint(t); return { x: p.x, y: p.y, z: p.z, added: Boolean(t.added) }; });
}

// Closest point on the part surface to p (world frame), with the face normal.
function s4ClosestOnPart(p) {
  let best = null, bestD = Infinity;
  const a = new THREE.Vector3(), b = new THREE.Vector3(), c = new THREE.Vector3(), q = new THREE.Vector3(), tri = new THREE.Triangle();
  for (const o of state.objects.filter((x) => x.role !== 'support')) {
    const wp = worldPositions(o);
    for (let i = 0; i < wp.length; i += 9) {
      a.set(wp[i], wp[i + 1], wp[i + 2]); b.set(wp[i + 3], wp[i + 4], wp[i + 5]); c.set(wp[i + 6], wp[i + 7], wp[i + 8]);
      tri.set(a, b, c);
      tri.closestPointToPoint(p, q);
      const d = q.distanceToSquared(p);
      if (d < bestD) {
        bestD = d;
        const n = tri.getNormal(new THREE.Vector3()).transformDirection(o.mesh.matrixWorld);
        best = { point: q.clone(), normal: n, dist: Math.sqrt(d) };
      }
    }
  }
  return best;
}

// Local Z-minima of the part mesh: vertices no higher than any welded neighbor.
let s4MeshMinCache = { key: null, list: [] };
function s4MeshMinima() {
  const key = state.objects.filter((x) => x.role !== 'support').map((o) => o.id + ':' + o.positions.length + ':' + poseKeyOf(o)).join('|');
  if (s4MeshMinCache.key === key) return s4MeshMinCache.list;
  const list = s4MeshMinimaCompute();
  s4MeshMinCache = { key, list };
  return list;
}
function s4MeshMinimaCompute() {
  const out = [];
  for (const o of state.objects.filter((x) => x.role !== 'support')) {
    const wp = worldPositions(o);
    const nTris = Math.floor(wp.length / 9);
    if (nTris < 1) continue;
    let zMin = Infinity;
    for (let i = 2; i < wp.length; i += 3) if (wp[i] < zMin) zMin = wp[i];
    if (!Number.isFinite(zMin)) continue;
    // Reuse the engine's welded plateau/normal-aware local-minimum detector (0.005 mm weld,
    // equal-Z plateau BFS, downward-normal filter) so curved descending edges and upward-facing
    // concave pocket floors are not flagged as floating islands.
    const mins = detectMeshLocalMinima(
      { positions: wp, tags: null, nTris, bounds: { minZ: zMin } },
      { minSliceSupportZMm: zMin + 0.45 }
    );
    for (const m of mins) out.push({ x: m.mx, y: m.my, z: m.mz, source: 'mesh', area: 0 });
  }
  // Merge minima that sit within 1.5 mm of each other.
  const merged = [];
  for (const m of out) if (!merged.some((q) => Math.hypot(q.x - m.x, q.y - m.y, q.z - m.z) < 1.5)) merged.push(m);
  return merged;
}

const S4_COVER_MM = 2.8;
// A minimum counts as covered when support geometry (a tip, blade tooth, or arm) comes within
// S4_COVER_MM of it, or when a touch-up tip was added within that distance.
const S4_CELL = 3.0;
let s4CoverCache = { key: null, grid: null };
function s4SupportCoverGrid() {
  const sups = state.objects.filter((o) => o.role === 'support');
  const key = sups.map((o) => o.id + ':' + o.positions.length + ':' + poseKeyOf(o)).join('|') + '#' + (touchupSession ? touchupSession.edits.length : -1);
  if (s4CoverCache.key === key) return s4CoverCache.grid;
  const grid = new Map();
  for (const o of sups) {
    const wp = worldPositions(o);
    for (let i = 0; i < wp.length; i += 3) {
      const k = Math.floor(wp[i] / S4_CELL) + ',' + Math.floor(wp[i + 1] / S4_CELL) + ',' + Math.floor(wp[i + 2] / S4_CELL);
      let arr = grid.get(k);
      if (!arr) { arr = []; grid.set(k, arr); }
      arr.push(wp[i], wp[i + 1], wp[i + 2]);
    }
  }
  s4CoverCache = { key, grid };
  return grid;
}
function s4Covered(m, tips) {
  if (tips.some((t) => t.added && Math.hypot(t.x - m.x, t.y - m.y, t.z - m.z) <= S4_COVER_MM + 0.8)) return true;
  const grid = s4SupportCoverGrid();
  const cx = Math.floor(m.x / S4_CELL), cy = Math.floor(m.y / S4_CELL), cz = Math.floor(m.z / S4_CELL);
  const r2 = S4_COVER_MM * S4_COVER_MM;
  for (let dx = -1; dx <= 1; dx++) for (let dy = -1; dy <= 1; dy++) for (let dz = -1; dz <= 1; dz++) {
    const arr = grid.get((cx + dx) + ',' + (cy + dy) + ',' + (cz + dz));
    if (!arr) continue;
    for (let i = 0; i < arr.length; i += 3) {
      const ex = arr[i] - m.x, ey = arr[i + 1] - m.y, ez = arr[i + 2] - m.z;
      if (ex * ex + ey * ey + ez * ez <= r2) return true;
    }
  }
  return false;
}

// Minima / islands from the latest slice, plus mesh minima when supports were generated. Each gets a covered flag.
function s4ComputeMinima() {
  const list = [];
  const s = state.slice;
  if (s && Array.isArray(s.islandList)) {
    for (const isl of s.islandList) {
      if (!(isl.layer > 0) || isl.on_plate) continue;
      list.push({ x: isl.x, y: isl.y, z: isl.z + (s.layerHeight || 0) * 0.5, source: 'island', area: isl.area_mm2 || 0 });
    }
  }
  if (s4GeneratedActive()) {
    for (const m of s4MeshMinima()) {
      if (!list.some((q) => Math.hypot(q.x - m.x, q.y - m.y) < 1.5 && Math.abs(q.z - m.z) < 1.5)) list.push(m);
    }
  }
  const tips = s4TipPoints();
  for (const m of list) m.covered = s4GeneratedActive() ? s4Covered(m, tips) : false;
  list.sort((a, b) => a.z - b.z);
  stage4.minima = list;
  return list;
}
function s4Uncovered() { return s4ComputeMinima().filter((m) => !m.covered); }

function s4JumpBands() {
  if (!s4GeneratedActive()) return [];
  return stiffnessJumpBandsOf(generated.result).slice().sort((a, b) => {
    const rank = { high: 0, medium: 1, low: 2 };
    return (rank[a.severity] ?? 3) - (rank[b.severity] ?? 3) || a.zLoMm - b.zLoMm;
  });
}

function s4LowPeelLayers() {
  const res = peelUI && peelUI.result;
  if (!res || !Array.isArray(res.timeline)) return [];
  const rows = res.timeline.filter((t) => Number.isFinite(Number(t.minMargin)) && Number(t.minMargin) < 3 && Number(t.minMargin) < 90)
    .map((t) => ({ z: Number(t.zMm), margin: Number(t.minMargin) }));
  rows.sort((a, b) => a.margin - b.margin);
  // Keep distinct heights.
  const out = [];
  for (const r of rows) { if (!out.some((q) => Math.abs(q.z - r.z) < 0.5)) out.push(r); if (out.length >= 6) break; }
  return out;
}

function s4PartCenter() {
  const parts = state.objects.filter((o) => o.role !== 'support');
  if (!parts.length) return { x: 0, y: 0 };
  let mnx = Infinity, mny = Infinity, mxx = -Infinity, mxy = -Infinity;
  for (const o of parts) { const b = worldBounds(o); mnx = Math.min(mnx, b.min[0]); mxx = Math.max(mxx, b.max[0]); mny = Math.min(mny, b.min[1]); mxy = Math.max(mxy, b.max[1]); }
  return { x: (mnx + mxx) / 2, y: (mny + mxy) / 2 };
}

// ---- fly camera and pulse marker
const s4PulseGroup = new THREE.Group();
s4PulseGroup.name = 'riskPulse';
scene.add(s4PulseGroup);

function s4ShowPulse(p) {
  for (const c of s4PulseGroup.children.slice()) { s4PulseGroup.remove(c); c.geometry.dispose(); c.material.dispose(); }
  const ring = new THREE.Mesh(new THREE.RingGeometry(1.6, 2.2, 40), new THREE.MeshBasicMaterial({ color: 0x2f7de1, transparent: true, opacity: 0.9, side: THREE.DoubleSide, depthTest: false }));
  ring.position.set(p.x, p.y, p.z);
  ring.renderOrder = 20;
  const dot = new THREE.Mesh(new THREE.SphereGeometry(0.55, 12, 8), new THREE.MeshBasicMaterial({ color: 0x2f7de1, transparent: true, opacity: 0.9, depthTest: false }));
  dot.position.copy(ring.position);
  dot.renderOrder = 20;
  s4PulseGroup.add(ring, dot);
  const start = performance.now();
  const token = {};
  stage4.pulse = token;
  const step = () => {
    if (stage4.pulse !== token) return;
    const t = (performance.now() - start) / 1800;
    if (t >= 1) {
      for (const c of s4PulseGroup.children.slice()) { s4PulseGroup.remove(c); c.geometry.dispose(); c.material.dispose(); }
      stage4.pulse = null;
      requestRender();
      return;
    }
    const k = 1 + 0.45 * Math.abs(Math.sin(t * Math.PI * 3));
    ring.scale.setScalar(k);
    ring.material.opacity = 0.9 * (1 - t * 0.6);
    ring.quaternion.copy(camera.quaternion);
    renderCount++; renderer.render(scene, camera);
    requestAnimationFrame(step);
  };
  requestAnimationFrame(step);
}

function s4JumpLayerToZ(z) {
  const s = state.slice;
  if (!s || !s.nLayers) return;
  let best = 0, bd = Infinity;
  for (let k = 0; k < s.nLayers; k++) { const d = Math.abs(layerZ(k) - z); if (d < bd) { bd = d; best = k; } }
  state.sliceLayer = best;
  $('layerSlider').value = best;
  updateSliceUI();
  if (section.enabled && section.axis === 'z') syncSectionFromLayer();
}

function flyToFeature(p, label) {
  if (!p || ![p.x, p.y, p.z].every(Number.isFinite)) return false;
  const dest = new THREE.Vector3(p.x, p.y, p.z);
  const fromTarget = controls.target.clone();
  const fromPos = camera.position.clone();
  const offset = fromPos.clone().sub(fromTarget);
  const dist = offset.length();
  let want = Math.min(dist, 90);
  const fb = partsBoundsAll();
  if (fb) {
    const radius = 0.5 * Math.hypot(fb.max[0] - fb.min[0], fb.max[1] - fb.min[1], fb.max[2] - fb.min[2]);
    const vf = camera.fov * Math.PI / 180;
    const asp = Math.max(0.2, camera.aspect || 1);
    const hf = 2 * Math.atan(Math.tan(vf / 2) * asp);
    let fit = Math.max(radius / Math.tan(vf / 2), radius / Math.tan(hf / 2)) * 1.35;
    if (window.matchMedia('(max-width: 860px)').matches) fit *= 1.15;
    let far = 0;
    for (const x of [fb.min[0], fb.max[0]]) for (const y of [fb.min[1], fb.max[1]]) for (const z of [fb.min[2], fb.max[2]]) far = Math.max(far, Math.hypot(x - p.x, y - p.y, z - p.z));
    want = Math.max(fit, far * 1.45, Math.min(dist, fit * 1.6));
  }
  const toPos = dest.clone().add(offset.normalize().multiplyScalar(Math.max(30, want)));
  const fromUp = camera.up.clone();
  const toUp = Math.abs(fromUp.z) < 0.5 ? new THREE.Vector3(0, 0, 1) : fromUp.clone();
  camTween = null;
  const q0 = camera.quaternion.clone();
  const probe = new THREE.PerspectiveCamera();
  probe.up.copy(toUp);
  probe.position.copy(toPos);
  probe.lookAt(dest);
  const q1 = probe.quaternion.clone();
  const start = performance.now();
  const token = {};
  camTween = token;
  const ms = 420;
  const step = () => {
    if (camTween !== token) return;
    const t = Math.min(1, (performance.now() - start) / ms);
    const e = t < 0.5 ? 2 * t * t : 1 - Math.pow(-2 * t + 2, 2) / 2;
    controls.target.lerpVectors(fromTarget, dest, e);
    camera.position.lerpVectors(fromPos, toPos, e);
    camera.up.copy(fromUp).lerp(toUp, e).normalize();
    camera.quaternion.slerpQuaternions(q0, q1, e);
    if (orthoOn && typeof syncOrthoFrustum === 'function') syncOrthoFrustum();
    updateViewCube();
    renderCount++; renderer.render(scene, camera);
    if (t < 1) requestAnimationFrame(step);
    else { camTween = null; camera.up.copy(toUp); controls.update(); requestRender(); }
  };
  requestAnimationFrame(step);
  // Finish on time even when animation frames are slow (software rendering, busy machines).
  setTimeout(() => { if (camTween === token) step(); }, ms + 40);
  s4JumpLayerToZ(p.z);
  s4ShowPulse(p);
  stage4.lastFly = { x: p.x, y: p.y, z: p.z, label: label || '' };
  stage4.flyCount++;
  return true;
}

// ---- adding tips at minima
function s4AddTipAtMinimum(m) {
  if (!s4TouchupReady()) return { ok: false, reason: 'Generate supports to touch up tips' };
  const p = new THREE.Vector3(m.x, m.y, m.z);
  const near = s4ClosestOnPart(p);
  const pt = near && near.dist < 3 ? near.point : p;
  const n = near && near.dist < 3 ? near.normal : new THREE.Vector3(0, 0, -1);
  addTip(touchupSession, { x: pt.x, y: pt.y, z: pt.z, nx: n.x, ny: n.y, nz: n.z, tipGrade: touchGrade });
  return { ok: true, point: [pt.x, pt.y, pt.z] };
}

function s4SetMinimaNote(text) {
  stage4.minimaNote = text || '';
  const a = $('minimaNote'); if (a) a.textContent = stage4.minimaNote;
  const b = document.querySelector('#supportHost [data-el="minimaNote"]'); if (b) b.textContent = stage4.minimaNote;
}

function supportAllMinima() {
  if (!s4TouchupReady()) { s4SetMinimaNote('Generate supports to touch up tips'); return { added: 0, ready: false }; }
  const un = s4Uncovered();
  if (!un.length) { s4SetMinimaNote('0 uncovered minima'); return { added: 0, ready: true, uncovered: 0 }; }
  const before = touchEdits(), sess = touchupSession;
  let added = 0;
  for (const m of un) { if (s4AddTipAtMinimum(m).ok) added++; }
  applyTouchupResult(touchupSession.current);
  recordTouch('Support all minima', before, sess);
  s4SetMinimaNote('Added ' + added + (added === 1 ? ' tip' : ' tips') + ' at ' + un.length + ' uncovered ' + (un.length === 1 ? 'minimum' : 'minima'));
  syncStudioChrome();
  renderRiskLists();
  return { added, ready: true, uncovered: un.length };
}

function s4AddTipFromFlag(index) {
  const m = stage4.minima[index];
  if (!m) return false;
  const before = touchEdits(), sess = touchupSession;
  const r = s4AddTipAtMinimum(m);
  if (!r.ok) { s4SetMinimaNote(r.reason); return false; }
  applyTouchupResult(touchupSession.current);
  recordTouch('Add tip at minimum', before, sess);
  flyToFeature(m, 'minimum');
  syncStudioChrome();
  renderRiskLists();
  return true;
}

// ---- risk lists
function s4Esc(s) { return String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c])); }
function s4Fmt(v, d = 1) { return Number(v).toFixed(d); }

function s4RiskItem(kind, idx, text, sev, tip) {
  return '<li class="riskitem"><button type="button" class="riskfly" data-risk="' + kind + '" data-idx="' + idx + '" data-sev="' + sev + '" title="Fly to this spot"><i class="rk-dot" aria-hidden="true"></i><span class="rk-text">' + s4Esc(text) + '</span></button>'
    + (tip ? '<button type="button" class="risktip" data-risktip="' + idx + '" title="Add tip here">+ Tip</button>' : '') + '</li>';
}

function s4RiskSections(which) {
  const mins = s4ComputeMinima();
  const bands = s4JumpBands();
  const peel = s4LowPeelLayers();
  const parts = [];
  const canTip = s4TouchupReady();
  if (which !== 'peel' || mins.length) {
    let h = '<section class="risksec"><h2>Islands and minima</h2>';
    if (!state.objects.length) h += '<p class="riskempty">Load a part to check for islands.</p>';
    else if (!mins.length) h += '<p class="riskempty">No islands or minima found.</p>';
    else {
      h += '<ul class="risklist">' + mins.slice(0, 12).map((m) => {
        const i = mins.indexOf(m);
        const label = (m.source === 'island' ? 'Island' : 'Minimum') + ' at Z ' + s4Fmt(m.z) + ' mm' + (s4GeneratedActive() ? (m.covered ? ', covered' : ', uncovered') : '');
        return s4RiskItem('min', i, label, m.covered ? 'ok' : 'island', canTip);
      }).join('') + '</ul>';
      if (mins.length > 12) h += '<p class="riskempty">' + (mins.length - 12) + ' more not shown.</p>';
    }
    parts.push(h + '</section>');
  }
  if (which === 'peel' || peel.length) {
    let h = '<section class="risksec"><h2>Low capability ratio layers</h2>';
    if (!(peelUI && peelUI.result)) h += '<p class="riskempty">Run the peel check to list low capability ratio layers.</p>';
    else if (!peel.length) h += '<p class="riskempty">No layers under 3.0x.</p>';
    else h += '<ul class="risklist">' + peel.map((r, i) => s4RiskItem('peel', i, 'Z ' + s4Fmt(r.z) + ' mm, capability ratio ' + s4Fmt(r.margin, 2) + 'x', r.margin < 1 ? 'high' : 'medium', false)).join('') + '</ul>';
    parts.push(h + '</section>');
  }
  if (which !== 'peel' || bands.length) {
    let h = '<section class="risksec"><h2>Stiffness jumps</h2>';
    if (!s4GeneratedActive()) h += '<p class="riskempty">Generate supports to check stiffness jumps.</p>';
    else if (!bands.length) h += '<p class="riskempty">No stiffness jumps flagged.</p>';
    else h += '<ul class="risklist">' + bands.slice(0, 8).map((b, i) => s4RiskItem('jump', i, 'Z ' + s4Fmt(Math.min(b.zLoMm, b.zHiMm)) + ' to ' + s4Fmt(Math.max(b.zLoMm, b.zHiMm)) + ' mm, ' + (b.severity || 'low'), b.severity || 'low', false)).join('') + '</ul>';
    parts.push(h + '</section>');
  }
  return parts.join('');
}

let s4RenderQueued = false;
function renderRiskLists() {
  if (s4RenderQueued) return;
  s4RenderQueued = true;
  setTimeout(() => {
    s4RenderQueued = false;
    const a = $('supportRiskHost'); if (a) a.innerHTML = state.objects.length ? s4RiskSections('supports') : '';
    const b = $('peelRiskHost'); if (b) b.innerHTML = state.objects.length ? s4RiskSections('peel') : '';
    const c = $('drawerRiskHost'); if (c) c.innerHTML = state.objects.length ? '<div class="riskcols">' + s4RiskSections('drawer') + '</div>' : '';
    updateReadyChip();
  }, 0);
}

function s4FlyRisk(kind, idx) {
  const c = s4PartCenter();
  if (kind === 'min') {
    const m = stage4.minima[idx];
    if (m) return flyToFeature(m, 'minimum');
  } else if (kind === 'jump') {
    const b = s4JumpBands()[idx];
    if (b) { const z = Number.isFinite(b.zMidMm) ? b.zMidMm : (b.zLoMm + b.zHiMm) / 2; return flyToFeature({ x: c.x, y: c.y, z }, 'stiffness jump'); }
  } else if (kind === 'peel') {
    const r = s4LowPeelLayers()[idx];
    if (r) return flyToFeature({ x: c.x, y: c.y, z: r.z }, 'peel layer');
  }
  return false;
}

// ---- print readiness chip
function computePrintReadiness() {
  const parts = state.objects.filter((o) => o.role !== 'support');
  if (!parts.length) return { state: 'none', text: 'No part', rows: [], count: 0 };
  const sum = readinessSummary();
  const fits = sum ? Boolean(sum.fitsPlate) : true;
  const gen = s4GeneratedActive();
  const mins = s4ComputeMinima();
  const uncovered = gen ? mins.filter((m) => !m.covered).length : mins.length;
  const peel = peelUI && peelUI.result ? peelUI.result : null;
  const margin = peel && Number.isFinite(Number(peel.minMargin)) ? Number(peel.minMargin) : null;
  const bands = s4JumpBands();
  const high = bands.filter((b) => b.severity === 'high').length;
  const rows = [];
  rows.push({ id: 'fits', label: 'Fits build plate', state: fits ? 'ok' : 'action', value: fits ? 'Yes' : ((sum && sum.clearanceIssues[0]) || 'No') });
  rows.push({ id: 'supports', label: 'Supports generated', state: gen ? 'ok' : 'review', value: gen ? 'Yes' : 'Not yet' });
  rows.push({ id: 'minima', label: 'Unsupported minima', state: uncovered === 0 ? 'ok' : (gen ? 'action' : 'review'), value: String(uncovered) });
  rows.push({ id: 'peel', label: 'Capability ratio', state: margin === null ? 'none' : margin < 1 ? 'action' : margin < 3 ? 'review' : 'ok', value: margin === null ? 'Not run' : margin.toFixed(2) + 'x' });
  rows.push({ id: 'jumps', label: 'Stiffness jumps', state: high ? 'review' : 'ok', value: bands.length ? bands.length + (high ? ' (' + high + ' high)' : '') : '0' });
  const action = rows.some((r) => r.state === 'action');
  const review = rows.filter((r) => r.state === 'review').length;
  const st = action ? 'action' : review ? 'review' : 'ready';
  const text = st === 'action' ? 'Action needed' : st === 'review' ? 'Review (' + review + ')' : 'Ready';
  return { state: st, text, rows, count: review, fits, uncovered, margin, high, generated: gen };
}

let preSolveImport = false;
let resetSimpleSolveExternal = null;
function updateReadyChip() {
  const chip = $('readyChip');
  if (!chip) return;
  const r = computePrintReadiness();
  // Before the first solve, a freshly imported model has no supports yet and auto-pose has not run,
  // so do not flag it as needing action.
  if (preSolveImport && !r.generated && r.state !== 'none') {
    chip.dataset.state = 'ready';
    $('readyChipText').textContent = 'Ready to solve';
    const pop0 = $('readyPop');
    if (pop0 && !pop0.hidden) renderReadyPop(r);
    return;
  }
  chip.dataset.state = r.state;
  $('readyChipText').textContent = r.text;
  const pop = $('readyPop');
  if (pop && !pop.hidden) renderReadyPop(r);
}

function renderReadyPop(r) {
  const pop = $('readyPop');
  if (!pop) return;
  r = r || computePrintReadiness();
  if (!r.rows.length) { pop.innerHTML = '<h3>Print readiness</h3><p class="riskempty" style="padding:4px 8px">Load a part to check print readiness.</p>'; return; }
  pop.innerHTML = '<h3>Print readiness</h3>' + r.rows.map((row) => '<button type="button" class="readyrow" data-ready="' + row.id + '" data-state="' + row.state + '"><i class="rr-dot" aria-hidden="true"></i><span class="rr-label">' + s4Esc(row.label) + '</span><span class="rr-val">' + s4Esc(row.value) + '</span></button>').join('');
}

function setReadyPopOpen(open) {
  const pop = $('readyPop'), chip = $('readyChip');
  if (!pop) return;
  pop.hidden = !open;
  chip.setAttribute('aria-expanded', String(Boolean(open)));
  if (open) renderReadyPop();
}

function s4OpenInspectorTab(tab) {
  setInspectorOpen(true);
  // These rows point at detailed tabs, so reveal Advanced settings when Simple Mode is showing.
  if (document.body.classList.contains('simple-mode') && window.SupportStudio.simple) window.SupportStudio.simple.setAdvanced(true);
  setTab(tab);
}

function s4ReadyRowClick(id) {
  setReadyPopOpen(false);
  const c = s4PartCenter();
  if (id === 'fits') { s4OpenInspectorTab('pose'); return; }
  if (id === 'supports') { s4OpenInspectorTab('supports'); return; }
  if (id === 'minima') {
    s4OpenInspectorTab('supports');
    const mins = s4ComputeMinima();
    const worst = mins.find((m) => !m.covered) || mins[0];
    if (worst) flyToFeature(worst, 'minimum');
    return;
  }
  if (id === 'peel') {
    s4OpenInspectorTab('peel');
    const res = peelUI && peelUI.result;
    if (res && Number.isFinite(Number(res.worstLayerZMm))) flyToFeature({ x: c.x, y: c.y, z: Number(res.worstLayerZMm) }, 'peel layer');
    return;
  }
  if (id === 'jumps') {
    s4OpenInspectorTab('supports');
    const b = s4JumpBands()[0];
    if (b) { const z = Number.isFinite(b.zMidMm) ? b.zMidMm : (b.zLoMm + b.zHiMm) / 2; flyToFeature({ x: c.x, y: c.y, z }, 'stiffness jump'); }
  }
}

// ---- brush
function s4BrushActive() { return stage4.brush && studioTool === 'add' && touchupMode === 'add' && s4TouchupReady(); }
function s4BrushSpacing() {
  const v = Number($('touchBrushSpacing') && $('touchBrushSpacing').value);
  return Number.isFinite(v) && v >= 0.5 ? v : 3.0;
}
// Uniform grid over the part triangles (world frame) so brush moves can pick the surface quickly
// on large meshes, where the default linear raycast costs tens of milliseconds.
let s4GridCache = { key: null, grid: null };
function s4PartGrid() {
  const parts = s4PartObjects();
  const key = parts.map((o) => o.id + ':' + o.positions.length + ':' + poseKeyOf(o)).join('|');
  if (s4GridCache.key === key) return s4GridCache.grid;
  const tris = [];
  for (const o of parts) { const wp = worldPositions(o); for (let i = 0; i < wp.length; i += 9) tris.push(wp.subarray ? wp.subarray(i, i + 9) : wp.slice(i, i + 9)); }
  const mn = [Infinity, Infinity, Infinity], mx = [-Infinity, -Infinity, -Infinity];
  for (const t of tris) for (let k = 0; k < 9; k++) { const a = k % 3; if (t[k] < mn[a]) mn[a] = t[k]; if (t[k] > mx[a]) mx[a] = t[k]; }
  const span = Math.max(mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2], 1);
  const cell = Math.max(1.0, span / 48);
  const dims = [0, 1, 2].map((a) => Math.max(1, Math.ceil((mx[a] - mn[a]) / cell) + 1));
  const cells = new Map();
  tris.forEach((t, ti) => {
    const lo = [0, 1, 2].map((a) => Math.floor((Math.min(t[a], t[3 + a], t[6 + a]) - mn[a]) / cell));
    const hi = [0, 1, 2].map((a) => Math.floor((Math.max(t[a], t[3 + a], t[6 + a]) - mn[a]) / cell));
    for (let x = lo[0]; x <= hi[0]; x++) for (let y = lo[1]; y <= hi[1]; y++) for (let z = lo[2]; z <= hi[2]; z++) {
      const k = x + dims[0] * (y + dims[1] * z);
      let arr = cells.get(k);
      if (!arr) { arr = []; cells.set(k, arr); }
      arr.push(ti);
    }
  });
  const grid = { tris, mn, cell, dims, cells, stamp: new Int32Array(tris.length), visit: 0 };
  s4GridCache = { key, grid };
  return grid;
}
function s4GridRaycast(origin, dir) {
  const g = s4PartGrid();
  if (!g || !g.tris.length) return null;
  g.visit++;
  const o = [origin.x, origin.y, origin.z], d = [dir.x, dir.y, dir.z];
  // Clip ray to grid bounds.
  let tmin = 0, tmax = Infinity;
  for (let a = 0; a < 3; a++) {
    const lo = g.mn[a], hi = g.mn[a] + g.dims[a] * g.cell;
    if (Math.abs(d[a]) < 1e-12) { if (o[a] < lo || o[a] > hi) return null; continue; }
    let t0 = (lo - o[a]) / d[a], t1 = (hi - o[a]) / d[a];
    if (t0 > t1) { const tmp = t0; t0 = t1; t1 = tmp; }
    tmin = Math.max(tmin, t0); tmax = Math.min(tmax, t1);
    if (tmin > tmax) return null;
  }
  const p = [0, 1, 2].map((a) => o[a] + d[a] * (tmin + 1e-7));
  const c = [0, 1, 2].map((a) => Math.min(g.dims[a] - 1, Math.max(0, Math.floor((p[a] - g.mn[a]) / g.cell))));
  const step = d.map((v) => (v > 0 ? 1 : v < 0 ? -1 : 0));
  const tDelta = [0, 1, 2].map((a) => (step[a] === 0 ? Infinity : Math.abs(g.cell / d[a])));
  const tMax = [0, 1, 2].map((a) => {
    if (step[a] === 0) return Infinity;
    const boundary = g.mn[a] + (c[a] + (step[a] > 0 ? 1 : 0)) * g.cell;
    return tmin + (boundary - p[a]) / d[a];
  });
  const A = new THREE.Vector3(), B = new THREE.Vector3(), C = new THREE.Vector3(), out = new THREE.Vector3();
  let best = null, bestT = Infinity;
  let guard = 0;
  while (guard++ < 4096) {
    const arr = g.cells.get(c[0] + g.dims[0] * (c[1] + g.dims[1] * c[2]));
    const cellExit = Math.min(tMax[0], tMax[1], tMax[2]);
    if (arr) {
      for (const ti of arr) {
        if (g.stamp[ti] === g.visit) continue;
        g.stamp[ti] = g.visit;
        const t = g.tris[ti];
        A.set(t[0], t[1], t[2]); B.set(t[3], t[4], t[5]); C.set(t[6], t[7], t[8]);
        const hp = ray.ray.intersectTriangle(A, B, C, false, out);
        if (!hp) continue;
        const dist = hp.distanceTo(origin);
        if (dist < bestT) { bestT = dist; best = { point: hp.clone(), a: A.clone(), b: B.clone(), c: C.clone() }; }
      }
    }
    if (best && bestT <= cellExit + 1e-6) break;
    if (cellExit > tmax) break;
    const axis = tMax[0] < tMax[1] ? (tMax[0] < tMax[2] ? 0 : 2) : (tMax[1] < tMax[2] ? 1 : 2);
    c[axis] += step[axis];
    if (c[axis] < 0 || c[axis] >= g.dims[axis]) break;
    tMax[axis] += tDelta[axis];
  }
  if (!best) return null;
  const n = new THREE.Vector3().crossVectors(best.b.clone().sub(best.a), best.c.clone().sub(best.a)).normalize();
  return { p: best.point, n };
}
function s4PartHitFromEvent(e) {
  const { ndc } = eventNdc(e);
  ray.setFromCamera(ndc, camera);
  return s4GridRaycast(ray.ray.origin, ray.ray.direction);
}
function s4BrushPlace(hit) {
  const st = stage4.stroke;
  if (st.last && st.last.distanceTo(hit.p) < s4BrushSpacing()) return false;
  addTip(touchupSession, { x: hit.p.x, y: hit.p.y, z: hit.p.z, nx: hit.n.x, ny: hit.n.y, nz: hit.n.z, tipGrade: touchGrade });
  st.last = hit.p.clone();
  st.count++;
  // Show the new touchpoint right away; the support mesh is rebuilt once when the stroke ends.
  refreshTouchupMarkers();
  if (supportUI && supportUI.setTouchupStatus) supportUI.setTouchupStatus(touchupStatusText(touchupSession));
  const tc = $('optTouchCount');
  if (tc) tc.textContent = touchupStatusText(touchupSession);
  return true;
}

function initStage4() {
  canvasEl.addEventListener('pointerdown', (e) => {
    stage4.consumedClick = false;
    if (e.button !== 0 || !s4BrushActive()) return;
    const hit = s4PartHitFromEvent(e);
    if (!hit) return;
    controls.enabled = false;
    stage4.stroke = { before: touchEdits(), session: touchupSession, last: null, count: 0, t0: performance.now(), computeMs: 0, pointerId: e.pointerId };
    s4PartGrid();
    try { canvasEl.setPointerCapture(e.pointerId); } catch (err) { /* ignore */ }
    s4BrushPlace(hit);
    stage4.consumedClick = true;
    stage4.stroke.computeMs += performance.now() - stage4.stroke.t0;
    e.stopPropagation();
  }, true);
  canvasEl.addEventListener('pointermove', (e) => {
    const st = stage4.stroke;
    if (!st || e.pointerId !== st.pointerId) return;
    e.stopPropagation();
    if (!(e.buttons & 1)) return;
    const tm = performance.now();
    const hit = s4PartHitFromEvent(e);
    if (hit) s4BrushPlace(hit);
    st.computeMs += performance.now() - tm;
  }, true);
  const endStroke = (e) => {
    const st = stage4.stroke;
    if (!st) return;
    stage4.stroke = null;
    controls.enabled = true;
    const te = performance.now();
    if (st.count && st.session === touchupSession) {
      // Rebuild the support mesh and refresh lists on the next task so the stroke itself stays responsive.
      const sess = touchupSession;
      setTimeout(() => { if (sess === touchupSession) { applyTouchupResult(sess.current); syncStudioChrome(); } }, 0);
    }
    st.ms = performance.now() - st.t0;
    st.computeMs += performance.now() - te;
    stage4.lastStroke = { count: st.count, ms: st.ms, computeMs: st.computeMs };
    recordTouch('Brush touchpoints', st.before, st.session);
    syncStudioChrome();
    renderRiskLists();
  };
  canvasEl.addEventListener('pointerup', endStroke, true);
  canvasEl.addEventListener('pointercancel', endStroke, true);
  // A brush stroke already placed its tips on pointerdown; do not add a second tip on the click.
  canvasEl.addEventListener('pointerup', (e) => {
    if (!stage4.consumedClick) return;
    stage4.consumedClick = false;
    e.stopImmediatePropagation();
  }, true);

  const brushBtn = $('touchBrushBtn');
  if (brushBtn) brushBtn.addEventListener('click', () => {
    stage4.brush = !stage4.brush;
    brushBtn.setAttribute('aria-pressed', String(stage4.brush));
    if (stage4.brush) setTimeout(() => { try { s4PartGrid(); } catch (err) { /* ignore */ } }, 0);
  });
  const sp = $('touchBrushSpacing');
  if (sp) sp.addEventListener('change', () => { stage4.spacing = s4BrushSpacing(); sp.value = String(stage4.spacing); });
  const allBtn = $('supportAllMinimaBtn');
  if (allBtn) allBtn.addEventListener('click', () => supportAllMinima());

  const chip = $('readyChip');
  if (chip) chip.addEventListener('click', (e) => { e.stopPropagation(); setReadyPopOpen($('readyPop').hidden); });
  const pop = $('readyPop');
  if (pop) pop.addEventListener('click', (e) => {
    const row = e.target.closest('[data-ready]');
    if (row) s4ReadyRowClick(row.dataset.ready);
  });
  document.addEventListener('pointerdown', (e) => {
    if (!pop || pop.hidden) return;
    if (e.target.closest('#readyPop') || e.target.closest('#readyChip')) return;
    setReadyPopOpen(false);
  });
  document.addEventListener('keydown', (e) => { if (e.key === 'Escape' && pop && !pop.hidden) setReadyPopOpen(false); });

  document.addEventListener('click', (e) => {
    const tip = e.target.closest('[data-risktip]');
    if (tip) { s4AddTipFromFlag(Number(tip.dataset.risktip)); return; }
    const fly = e.target.closest('[data-risk]');
    if (fly) s4FlyRisk(fly.dataset.risk, Number(fly.dataset.idx));
  });

  // Refresh lists and chip after slice, list, and readiness changes.
  const origSlice = updateSliceUI;
  updateSliceUI = function () { const r = origSlice.apply(this, arguments); renderRiskLists(); return r; };
  const origReady = updateReadinessUI;
  updateReadinessUI = function () { const r = origReady.apply(this, arguments); renderRiskLists(); return r; };
  renderRiskLists();

  Object.assign(window.SupportStudio, {
    stage4: {
      brush: () => stage4.brush,
      spacing: () => s4BrushSpacing(),
      lastStroke: () => stage4.lastStroke || null,
      minima: () => s4ComputeMinima().map((m) => ({ ...m })),
      uncovered: () => s4Uncovered().length,
      supportAllMinima,
      readiness: () => computePrintReadiness(),
      fly: (kind, idx) => s4FlyRisk(kind, idx),
      lastFly: () => stage4.lastFly,
      flyCount: () => stage4.flyCount,
      camera: () => ({ target: controls.target.toArray(), position: camera.position.toArray() }),
      tips: () => (s4TouchupReady() ? (touchupSession.current.tips || []).length : null),
      addedTips: () => (s4TouchupReady() ? (touchupSession.current.tips || []).filter((t) => t.added).map((t) => supportWorldPoint(t).toArray()) : []),
      touchupReady: () => s4TouchupReady(),
      tool: () => studioTool,
      pulseVisible: () => s4PulseGroup.children.length > 0,
      projectWorld: (p) => {
        const v = new THREE.Vector3(p[0], p[1], p[2]).project(camera);
        const r = renderer.domElement.getBoundingClientRect();
        return [r.left + (v.x + 1) / 2 * r.width, r.top + (1 - v.y) / 2 * r.height, v.z];
      },
      layer: () => state.sliceLayer,
    },
  });
}
initStage4();

// ---------------------------------------------------------------- UI Stage 5: studio menus, shortcut sheet, one-click prep, mobile sheet
function parseOBJ(buf) {
  const text = new TextDecoder().decode(buf);
  const verts = [];
  const out = [];
  const idx = (tok) => {
    const n = parseInt(tok.split('/')[0], 10);
    if (!Number.isFinite(n) || n === 0) return -1;
    return n > 0 ? n - 1 : verts.length / 3 + n;
  };
  for (const raw of text.split(/\r?\n/)) {
    const line = raw.trim();
    if (line.startsWith('v ')) {
      const p = line.slice(2).trim().split(/\s+/).map(Number);
      verts.push(p[0] || 0, p[1] || 0, p[2] || 0);
    } else if (line.startsWith('f ')) {
      const ids = line.slice(2).trim().split(/\s+/).map(idx).filter((i) => i >= 0 && (i * 3 + 2) < verts.length);
      for (let k = 1; k + 1 < ids.length; k++) {
        for (const i of [ids[0], ids[k], ids[k + 1]]) out.push(verts[i * 3], verts[i * 3 + 1], verts[i * 3 + 2]);
      }
    }
  }
  const positions = new Float32Array(out);
  return { positions, triangles: positions.length / 9 };
}

function looksLikeOBJ(name, buf) {
  if (/\.obj$/i.test(name || '')) return true;
  const head = new TextDecoder().decode(new Uint8Array(buf, 0, Math.min(buf.byteLength, 512)));
  return /^\s*(#|v\s|o\s|mtllib\s)/m.test(head) && /\nf\s/.test(new TextDecoder().decode(new Uint8Array(buf, 0, Math.min(buf.byteLength, 65536))));
}

{
  const origLoadFiles = loadFilesOrig;
  loadFiles = async function (files, opts) {
    const list = [...files];
    const objs = [], stls = [], tmfs = [];
    for (const f of list) {
      const buf = await f.arrayBuffer();
      if (/\.3mf$/i.test(f.name) || is3mfBuffer(buf)) { tmfs.push({ f, buf }); continue; }
      (looksLikeOBJ(f.name, buf) ? objs : stls).push({ f, buf });
    }
    const rest = objs.length + tmfs.length > 0;
    if (stls.length) await origLoadFiles(stls.map((x) => x.f), rest ? { ...(opts || {}), triggerAutoRun: false } : opts);
    if (tmfs.length) {
      cancelAutoRun();
      const loaded3 = [];
      for (const { f, buf } of tmfs) {
        try {
          const meshes = await parse3MF(buf);
          if (!meshes.length) throw new Error('no mesh objects');
          for (const m of meshes) {
            const o = addObject(meshes.length > 1 ? f.name.replace(/\.3mf$/i, '') + ' - ' + m.name : f.name, m.positions, { role: roleForUpload(m.name || f.name) });
            o.source = null;
            loaded3.push(o);
          }
        } catch (e) {
          setStatus('Could not read ' + f.name + ': ' + e.message, true);
        }
      }
      if (loaded3.length) {
        for (const o of loaded3) dropToPlate(o);
        select(loaded3[0].id);
        refreshList();
        onObjectsChanged();
        scheduleSlice();
        scheduleSave();
      }
    }
    if (!objs.length) {
      if (tmfs.length && opts && opts.triggerAutoRun && isAutoRunEnabled()) {
        const fp = state.objects.find((o) => o.role === 'part');
        if (fp) scheduleAutoWorkflow(fp);
      }
      return;
    }
    cancelAutoRun();
    const loaded = [];
    for (const { f, buf } of objs) {
      try {
        const { positions, triangles } = parseOBJ(buf);
        if (!triangles) throw new Error('no triangles');
        const o = addObject(f.name, positions, { role: roleForUpload(f.name) });
        o.source = buf;
        loaded.push(o);
      } catch (e) {
        setStatus('Could not read ' + f.name + ': ' + e.message, true);
      }
    }
    if (!loaded.length) return;
    select(loaded[0].id);
    refreshList();
    onObjectsChanged();
    scheduleSlice();
    scheduleSave();
    if (opts && opts.triggerAutoRun && isAutoRunEnabled()) scheduleAutoWorkflow(loaded.find((o) => o.role === 'part') || loaded[0]);
  };
  const wrappedLoad = loadFiles;
  let loadCountBefore = 0;
  loadFiles = async function (files, opts) {
    // Top-bar Open and drag and drop start a new plate: drop the old part and its generated supports.
    if (opts && opts.replaceExisting && state.objects.length) {
      try { clearAll(false); } catch (e) { /* ignore */ }
      try { if (typeof resetSimpleSolveExternal === 'function') resetSimpleSolveExternal(); } catch (e) { /* not initialized */ }
    }
    loadCountBefore = state.objects.length;
    const r = await wrappedLoad(files, opts);
    // Any newly loaded model (top-bar Open, drag and drop, + Add models) clears the previous solve's Summary and overlays.
    if (state.objects.length !== loadCountBefore || (opts && opts.replaceExisting)) {
      try { if (typeof resetPostSolve === 'function') resetPostSolve(); } catch (e) { /* not initialized */ }
      try { if (typeof resetSimpleSolveExternal === 'function') resetSimpleSolveExternal(); } catch (e) { /* not initialized */ }
      // Fresh import: put the new model on the plate and frame it, so it is not small and off to one side.
      try {
        const parts = state.objects.filter((o) => o.role === 'part');
        if (parts.length === 1) { dropToPlate(parts[0]); centerOnPlate(parts[0]); }
        else for (const o of parts) dropToPlate(o);
        if (parts.length) { defaultCamera(); fitView(); }
        preSolveImport = true;
        updateReadyChip();
      } catch (e) { /* ignore */ }
    }
    return r;
  };
}

function initStage5() {
  const MENUS = ['file', 'edit', 'view', 'help'];
  let openMenu = null;
  let hoverSwitched = null;
  const isMobile = () => window.matchMedia('(max-width: 860px)').matches;
  const hasObjects = () => state.objects.length > 0;
  const hasSel = () => Boolean(selected());

  function closeMenus() {
    for (const m of MENUS) { const el = $('menu_' + m); if (el) el.hidden = true; }
    for (const b of document.querySelectorAll('.menubtn')) b.setAttribute('aria-expanded', 'false');
    openMenu = null;
  }

  function menuEnabled(act) {
    const o = selected();
    switch (act) {
      case 'open': case 'sample': case 'shortcuts': case 'about':
      case 'front': case 'back': case 'left': case 'right': case 'top': case 'bottom':
      case 'ortho': case 'fit': case 'home': case 'layers': case 'inspector':
      case 'supOpaque': case 'supTransparent': case 'supTips': case 'xray': case 'section':
        return true;
      case 'undo': return !$('undoBtn').disabled;
      case 'redo': return !$('redoBtn').disabled;
      case 'openProj': return !$('loadProjBtn').disabled;
      case 'saveProj': return !$('saveProjBtn').disabled;
      case 'export3mf': case 'exportCombined': case 'exportPartSup': case 'clear': case 'prep': return hasObjects();
      case 'dup': case 'array': case 'mirrorX': case 'mirrorY': case 'mirrorZ': case 'layflat': return Boolean(o);
      default: return true;
    }
  }

  function syncMenuChecks() {
    const set = (act, on) => { const b = document.querySelector('[data-menuact="' + act + '"]'); if (b) b.setAttribute('aria-checked', String(Boolean(on))); };
    set('supOpaque', viewState.supportVis === 'opaque');
    set('supTransparent', viewState.supportVis === 'transparent');
    set('supTips', viewState.supportVis === 'tips');
    set('xray', viewState.xray);
    set('section', section.enabled);
    set('layers', drawerOpen());
    set('inspector', inspectorOpen());
    set('ortho', orthoOn);
    const ob = document.querySelector('[data-menuact="ortho"] span');
    if (ob) ob.textContent = orthoOn ? 'Perspective' : 'Orthographic';
  }

  function showMenu(name, anchor) {
    closeMenus();
    const el = $('menu_' + name);
    if (!el) return;
    for (const b of el.querySelectorAll('[data-menuact]')) b.disabled = !menuEnabled(b.dataset.menuact);
    syncMenuChecks();
    el.hidden = false;
    for (const sb of document.querySelectorAll('[data-menuswitch]')) sb.setAttribute('aria-selected', String(sb.dataset.menuswitch === name));
    const r = anchor.getBoundingClientRect();
    const w = el.offsetWidth;
    let left = Math.min(r.left, window.innerWidth - w - 8);
    el.style.left = Math.max(6, left) + 'px';
    el.style.top = (r.bottom + 4) + 'px';
    anchor.setAttribute('aria-expanded', 'true');
    openMenu = name;
  }

  const bar = $('menuBar');
  bar.addEventListener('click', (e) => {
    const b = e.target.closest('[data-menu]');
    if (!b) return;
    // A hover that just switched to this menu should not be undone by the click that follows it.
    if (openMenu === b.dataset.menu && hoverSwitched !== b.dataset.menu) closeMenus(); else showMenu(b.dataset.menu, b);
    hoverSwitched = null;
  });
  bar.addEventListener('pointerover', (e) => {
    const b = e.target.closest('[data-menu]');
    if (b && openMenu && openMenu !== b.dataset.menu) { showMenu(b.dataset.menu, b); hoverSwitched = b.dataset.menu; }
  });
  bar.addEventListener('pointerleave', () => { hoverSwitched = null; });
  $('mobileMenuBtn').addEventListener('click', () => {
    if (openMenu) closeMenus(); else showMenu('file', $('mobileMenuBtn'));
  });
  // On mobile the single Menu button lists all four menus as a switcher row.
  document.addEventListener('click', (e) => {
    const sw = e.target.closest('[data-menuswitch]');
    if (sw) {
      const anchor = isMobile() ? $('mobileMenuBtn') : document.querySelector('.menubtn[data-menu="' + sw.dataset.menuswitch + '"]');
      showMenu(sw.dataset.menuswitch, anchor);
      return;
    }
    if (!openMenu) return;
    if (e.target.closest('.appmenu') || e.target.closest('.menubar') || e.target.closest('#mobileMenuBtn')) return;
    closeMenus();
  });

  function downloadSTL(positions, name) {
    const buf = writeBinarySTL(positions, 'Support Studio export');
    const blob = new Blob([buf], { type: 'model/stl' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = name;
    document.body.appendChild(a); a.click(); a.remove();
    setTimeout(() => URL.revokeObjectURL(a.href), 2000);
  }
  function merged(arrs) {
    const list = arrs.filter((p) => p && p.length);
    const all = new Float32Array(list.reduce((a, p) => a + p.length, 0));
    let off = 0;
    for (const p of list) { all.set(p, off); off += p.length; }
    return all;
  }

  let prepRunning = false;
  async function oneClickPrep() {
    if (prepRunning) return null;
    const part = (selected() && selected().role === 'part') ? selected() : (state.objects.find((o) => o.role === 'part') || null);
    if (!part) return null;
    prepRunning = true;
    try {
      const rot = (part.user && part.user.rot) || [0, 0, 0];
      const posed = rot.some((v) => Math.abs(Number(v) || 0) > 0.01) || Boolean(part.posedByUser);
      setAutoRunBanner({ visible: true, title: 'One-Click Prep', detail: posed ? 'Keeping the current orientation, dropping and centering...' : 'Finding the best pose...', pct: 15, btnText: 'Cancel' });
      if (posed) {
        dropToPlate(part);
        centerOnPlate(part);
      } else {
        const apRes = await autoPoseUI.find({});
        if (apRes && apRes.recommendations && apRes.recommendations.length > 0) applyAutoPose(apRes.recommendations[0]);
        else { dropToPlate(part); centerOnPlate(part); }
      }
      syncTransformInputs();
      setAutoRunBanner({ visible: true, title: 'One-Click Prep', detail: 'Generating supports...', pct: 55, btnText: 'Cancel' });
      supportUI.setMode('topo');
      await supportUI.generate({});
      scheduleSlice();
      scheduleSave();
      setAutoRunBanner({ visible: true, tone: 'done', title: 'One-Click Prep', detail: 'Pose and supports are ready.', pct: 100, btnText: 'Dismiss' });
      renderRiskLists();
      return true;
    } catch (e) {
      setAutoRunBanner({ visible: true, tone: 'err', title: 'One-Click Prep', detail: 'Could not finish: ' + (e && e.message ? e.message : e), pct: 100, btnText: 'Dismiss' });
      return false;
    } finally {
      prepRunning = false;
    }
  }

  function runMenuAction(act) {
    switch (act) {
      case 'open': $('fileIn').click(); break;
      case 'sample': $('sampleBtn').click(); break;
      case 'openProj': $('loadProjBtn').click(); break;
      case 'saveProj': $('saveProjBtn').click(); break;
      case 'export3mf': export3MF(); break;
      case 'exportCombined': {
        const m = exportMeshes();
        const all = merged([...(m.parts || []), m.supports]);
        if (all.length) downloadSTL(all, 'support_studio_combined.stl');
        break;
      }
      case 'exportPartSup': {
        const m = exportMeshes();
        const parts = merged(m.parts || []);
        if (parts.length) downloadSTL(parts, 'support_studio_part.stl');
        if (m.supports && m.supports.length) setTimeout(() => downloadSTL(m.supports, 'support_studio_supports.stl'), 350);
        break;
      }
      case 'undo': undoGlobal(); break;
      case 'redo': redoGlobal(); break;
      case 'dup': duplicateSelected(); break;
      case 'array': {
        setStudioTool('select');
        if (!inspectorOpen() && !isMobile()) setInspectorOpen(true);
        const btn = $('arrayBtn');
        if (btn && !btn.disabled) btn.click();
        break;
      }
      case 'mirrorX': case 'mirrorY': case 'mirrorZ': {
        const axis = { mirrorX: 0, mirrorY: 1, mirrorZ: 2 }[act];
        const objs = selectionObjects();
        if (!objs.length) break;
        recordScene('Mirror', () => { for (const o of objs) mirrorObject(o, axis); scheduleSlice(); scheduleSave(); onObjectsChanged(); });
        afterTransformChange();
        break;
      }
      case 'layflat': if (selected()) setLayFlat(!stage3.layFlat); break;
      case 'prep': oneClickPrep(); break;
      case 'clear': $('clearBtn').click(); break;
      case 'front': case 'back': case 'left': case 'right': case 'top': case 'bottom': setStandardView(act); break;
      case 'ortho': setOrtho(!orthoOn); break;
      case 'fit': fitView(); break;
      case 'home': resetView(); break;
      case 'supOpaque': setSupportVisibility('opaque'); break;
      case 'supTransparent': setSupportVisibility('transparent'); break;
      case 'supTips': setSupportVisibility('tips'); break;
      case 'xray': setXray(!viewState.xray); { const c = $('viewXrayChk'); if (c) c.checked = viewState.xray; } break;
      case 'section': setSectionEnabled(!section.enabled); { const c = $('viewSectionChk'); if (c) c.checked = section.enabled; } break;
      case 'layers': setDrawerOpen(!drawerOpen()); break;
      case 'inspector': setInspectorOpen(!inspectorOpen()); break;
      case 'shortcuts': setShortcutModal(true); break;
      case 'about': setAboutModal(true); break;
    }
  }

  $('appMenus').addEventListener('click', (e) => {
    const b = e.target.closest('[data-menuact]');
    if (!b || b.disabled) return;
    closeMenus();
    runMenuAction(b.dataset.menuact);
  });

  // ---- shortcut sheet
  const SHORTCUTS = [
    ['Tools', [['V', 'Select'], ['T', 'Move'], ['R', 'Rotate'], ['S', 'Scale'], ['M', 'Mirror'], ['G', 'Tag faces'], ['A', 'Add support tip'], ['D', 'Delete support tip'], ['C', 'Cycle tip grade']]],
    ['Transform', [['B', 'Lay flat (click a face)'], ['Shift', 'Snap while dragging a gizmo'], ['Shift+Click', 'Add to selection'], ['Delete', 'Delete selected object'], ['Esc', 'Cancel lay flat or close menus']]],
    ['Camera & View', [['1', 'Front'], ['2', 'Back'], ['3', 'Left'], ['4', 'Right'], ['5', 'Top'], ['6', 'Bottom'], ['0', 'Perspective / orthographic'], ['F', 'Fit to view'], ['Home', 'Reset camera'], ['Up / Down', 'Step layer'], ['L', 'Layers and analysis drawer'], ['Tab', 'Show or hide inspector']]],
    ['History', [['Ctrl+Z', 'Undo'], ['Ctrl+Shift+Z', 'Redo'], ['Ctrl+Y', 'Redo']]],
    ['Help', [['?', 'Keyboard shortcuts']]],
  ];
  function buildShortcutGrid() {
    const g = $('shortcutGrid');
    if (!g || g.childElementCount) return;
    g.innerHTML = SHORTCUTS.map(([title, rows]) => '<section class="shortcutgroup"><h3>' + title + '</h3>' +
      rows.map(([k, label]) => '<div class="shortcutrow"><span>' + label + '</span><kbd>' + k + '</kbd></div>').join('') + '</section>').join('');
  }
  function setShortcutModal(open) {
    buildShortcutGrid();
    if (open) closeMenus();
    $('shortcutModal').hidden = !open;
  }
  function setAboutModal(open) { $('aboutModal').hidden = !open; }
  $('shortcutCloseBtn').addEventListener('click', () => setShortcutModal(false));
  $('aboutCloseBtn').addEventListener('click', () => setAboutModal(false));
  for (const id of ['shortcutModal', 'aboutModal']) {
    $(id).addEventListener('click', (e) => { if (e.target === $(id)) $(id).hidden = true; });
  }

  window.addEventListener('keydown', (e) => {
    const t = e.target;
    const typing = t && (t.tagName === 'INPUT' || t.tagName === 'TEXTAREA' || t.tagName === 'SELECT' || t.isContentEditable);
    if (e.key === 'Escape') {
      if (!$('shortcutModal').hidden) { setShortcutModal(false); return; }
      if (!$('aboutModal').hidden) { setAboutModal(false); return; }
      if (openMenu) { closeMenus(); return; }
    }
    if (typing || e.ctrlKey || e.metaKey || e.altKey) return;
    if (e.key === '?') {
      e.preventDefault();
      setShortcutModal($('shortcutModal').hidden);
    }
  });

  // Track manual orientation so One-Click Prep keeps a pose the user set.
  for (const id of ['rotX', 'rotY', 'rotZ']) {
    $(id).addEventListener('change', () => { const o = selected(); if (o) o.posedByUser = true; });
  }

  // Mobile: inspector starts closed so the 3D part is visible first.
  const mq = window.matchMedia('(max-width: 860px)');
  let wasMobile = mq.matches;
  if (wasMobile) {
    document.body.classList.add('inspector-off');
    for (const id of ['inspectorToggleBtn']) { const b = $(id); if (b) b.setAttribute('aria-pressed', 'false'); }
  }
  const onMq = () => {
    if (mq.matches === wasMobile) return;
    wasMobile = mq.matches;
    if (mq.matches) document.body.classList.add('inspector-off');
    else {
      let off = false;
      try { off = localStorage.getItem('ss.inspectorOff') === '1'; } catch (e) { off = false; }
      document.body.classList.toggle('inspector-off', off);
    }
    for (const id of ['inspectorToggleBtn']) { const b = $(id); if (b) b.setAttribute('aria-pressed', String(inspectorOpen())); }
    closeMenus();
    resize();
  };
  if (mq.addEventListener) mq.addEventListener('change', onMq); else mq.addListener(onMq);

  // Printer select opens nothing by itself; calibration pills already jump to the single Calibration section.
  const psel = $('printerSel');
  if (psel) psel.title = 'Printer';

  Object.assign(window.SupportStudio, {
    stage5: {
      openMenu: () => openMenu,
      oneClickPrep,
      shortcutsOpen: () => !$('shortcutModal').hidden,
      jumpBands: () => s4JumpBands().map((b) => ({ zLoMm: b.zLoMm, zHiMm: b.zHiMm, severity: b.severity })),
      mobile: isMobile,
    },
  });
  resize();
}
initStage5();

// ---------------------------------------------------------------- 3MF import (zip stored or deflate)
function is3mfBuffer(buf) {
  if (!buf || buf.byteLength < 4) return false;
  const u = new Uint8Array(buf, 0, 4);
  return u[0] === 0x50 && u[1] === 0x4b && u[2] === 0x03 && u[3] === 0x04;
}

async function inflateRaw(bytes) {
  if (typeof DecompressionStream !== 'function') throw new Error('this browser cannot unpack compressed 3MF files');
  const ds = new DecompressionStream('deflate-raw');
  const stream = new Blob([bytes]).stream().pipeThrough(ds);
  return new Uint8Array(await new Response(stream).arrayBuffer());
}

async function unzipEntries(buf) {
  const u8 = new Uint8Array(buf);
  const dv = new DataView(buf);
  let eocd = -1;
  for (let i = u8.length - 22; i >= Math.max(0, u8.length - 65557); i--) {
    if (dv.getUint32(i, true) === 0x06054b50) { eocd = i; break; }
  }
  if (eocd < 0) throw new Error('not a zip archive');
  const count = dv.getUint16(eocd + 10, true);
  let p = dv.getUint32(eocd + 16, true);
  const out = {};
  const dec = new TextDecoder();
  for (let n = 0; n < count; n++) {
    if (dv.getUint32(p, true) !== 0x02014b50) break;
    const method = dv.getUint16(p + 10, true);
    const csize = dv.getUint32(p + 20, true);
    const nlen = dv.getUint16(p + 28, true);
    const xlen = dv.getUint16(p + 30, true);
    const clen = dv.getUint16(p + 32, true);
    const lho = dv.getUint32(p + 42, true);
    const name = dec.decode(u8.subarray(p + 46, p + 46 + nlen));
    const lnlen = dv.getUint16(lho + 26, true);
    const lxlen = dv.getUint16(lho + 28, true);
    const start = lho + 30 + lnlen + lxlen;
    const data = u8.subarray(start, start + csize);
    if (method === 0) out[name] = data;
    else if (method === 8) out[name] = await inflateRaw(data);
    p += 46 + nlen + xlen + clen;
  }
  return out;
}

function parse3mfTransform(str) {
  if (!str) return null;
  const v = str.trim().split(/\s+/).map(Number);
  return v.length === 12 && v.every(Number.isFinite) ? v : null;
}

// 3MF matrices are row-vector form: [x y z 1] * M.
function apply3mfTransform(x, y, z, m) {
  if (!m) return [x, y, z];
  return [
    x * m[0] + y * m[3] + z * m[6] + m[9],
    x * m[1] + y * m[4] + z * m[7] + m[10],
    x * m[2] + y * m[5] + z * m[8] + m[11],
  ];
}

function mul3mf(a, b) {
  // apply a first, then b
  if (!a) return b;
  if (!b) return a;
  const A = [[a[0], a[1], a[2], 0], [a[3], a[4], a[5], 0], [a[6], a[7], a[8], 0], [a[9], a[10], a[11], 1]];
  const B = [[b[0], b[1], b[2], 0], [b[3], b[4], b[5], 0], [b[6], b[7], b[8], 0], [b[9], b[10], b[11], 1]];
  const R = A.map((row, i) => [0, 1, 2, 3].map((j) => row.reduce((s, v, k) => s + v * B[k][j], 0)));
  return [R[0][0], R[0][1], R[0][2], R[1][0], R[1][1], R[1][2], R[2][0], R[2][1], R[2][2], R[3][0], R[3][1], R[3][2]];
}

async function parse3MF(buf) {
  const entries = await unzipEntries(buf);
  const dec = new TextDecoder();
  const names = Object.keys(entries);
  const modelName = names.find((n) => /^3D\/.*\.model$/i.test(n)) || names.find((n) => /\.model$/i.test(n));
  if (!modelName) throw new Error('no 3D model inside');
  const doc = new DOMParser().parseFromString(dec.decode(entries[modelName]), 'application/xml');
  const unitScale = { micron: 0.001, millimeter: 1, centimeter: 10, inch: 25.4, foot: 304.8, meter: 1000 }[(doc.documentElement.getAttribute('unit') || 'millimeter').toLowerCase()] || 1;
  const objects = new Map();
  for (const ob of doc.getElementsByTagName('object')) {
    const id = ob.getAttribute('id');
    const name = ob.getAttribute('name') || ('Object ' + id);
    const meshEl = [...ob.children].find((c) => c.localName === 'mesh');
    const compEl = [...ob.children].find((c) => c.localName === 'components');
    const rec = { name, tris: null, comps: [] };
    if (meshEl) {
      const verts = [];
      for (const v of meshEl.getElementsByTagName('vertex')) verts.push(+v.getAttribute('x'), +v.getAttribute('y'), +v.getAttribute('z'));
      const tris = [];
      for (const t of meshEl.getElementsByTagName('triangle')) {
        for (const k of ['v1', 'v2', 'v3']) {
          const i = +t.getAttribute(k);
          tris.push(verts[i * 3], verts[i * 3 + 1], verts[i * 3 + 2]);
        }
      }
      rec.tris = tris;
    }
    if (compEl) {
      for (const c of compEl.children) if (c.localName === 'component') rec.comps.push({ id: c.getAttribute('objectid'), m: parse3mfTransform(c.getAttribute('transform')) });
    }
    objects.set(id, rec);
  }
  const collect = (id, m, depth, out) => {
    const rec = objects.get(id);
    if (!rec || depth > 8) return;
    if (rec.tris) {
      for (let k = 0; k + 2 < rec.tris.length; k += 3) {
        const q = apply3mfTransform(rec.tris[k], rec.tris[k + 1], rec.tris[k + 2], m);
        out.push(q[0] * unitScale, q[1] * unitScale, q[2] * unitScale);
      }
    }
    for (const c of rec.comps) collect(c.id, mul3mf(c.m, m), depth + 1, out);
  };
  const meshes = [];
  const items = [...doc.getElementsByTagName('item')];
  for (const it of items) {
    const id = it.getAttribute('objectid');
    const out = [];
    collect(id, parse3mfTransform(it.getAttribute('transform')), 0, out);
    if (out.length >= 9) meshes.push({ name: (objects.get(id) && objects.get(id).name) || 'Object', positions: new Float32Array(out) });
  }
  if (!meshes.length) {
    for (const [id, rec] of objects) {
      const out = [];
      collect(id, null, 0, out);
      if (out.length >= 9) meshes.push({ name: rec.name, positions: new Float32Array(out) });
    }
  }
  return meshes;
}

// ---------------------------------------------------------------- Simple Mode: 3-step right inspector (Models, Solver, Solve)
var simpleMirrorBanner = null;


// ---------------------------------------------------------------- solve summary, layer confidence heatmap, problem overlay
const problemOverlayGroup = new THREE.Group();
problemOverlayGroup.name = 'problemOverlay';
problemOverlayGroup.visible = false;
scene.add(problemOverlayGroup);
// Stiffness jumps stay on the scene root so their own View-menu toggle works pre-solve and with Problems off.
if (stiffnessJumpGroup.parent !== scene) scene.add(stiffnessJumpGroup);
function syncStiffnessJumpVisibility() {
  stiffnessJumpGroup.visible = Boolean(showStiffnessJumps || (postSolve.solved && problemOverlayGroup.visible));
}
function markSummaryStale() {
  if (!postSolve.solved || postSolve.stale) return;
  postSolve.stale = true;
  if (postSolve.summaryOpen) renderSolveSummary();
  const st = $('ssStale'); if (st) st.hidden = false;
}
const postSolve = { solved: false, summaryOpen: false, heatmapOn: false, problemsOn: false, profile: null, data: null, overlaysShownOnce: false, heatManual: null, probManual: null, stale: false, targetPct: null, prevSolved: false };
const supportHeatMat = supportMat.clone();
supportHeatMat.vertexColors = true;
supportHeatMat.color.set(0xffffff);

function syncSupportHeatMaterial() {
  supportHeatMat.transparent = supportMat.transparent;
  supportHeatMat.opacity = supportMat.opacity;
  supportHeatMat.depthWrite = supportMat.depthWrite;
  supportHeatMat.side = supportMat.side;
}

// Layer success probability p(z) in [0, 1].
// Uses the Monte Carlo per-layer survival probability when it carries information. When every layer
// failed every trial (flat 0%), falls back to a smooth curve from the per-layer peel margin so weak
// bands still stand out from the rest.
function marginToProb(m) {
  if (!Number.isFinite(m)) return 1;
  if (m >= 90) return 1; // unloaded / capped layers
  const x = Math.max(0, m);
  return 1 / (1 + Math.exp(-2.2 * (x - 1.0)));
}
function buildLayerConfidenceProfile() {
  const mc = mcUI && mcUI.result;
  const cbz = mc && Array.isArray(mc.confidenceByZ) ? mc.confidenceByZ.filter((e) => e && Number.isFinite(e.zMm) && Number.isFinite(e.successProb)) : [];
  const peel = peelUI && peelUI.result;
  const tl = peel && Array.isArray(peel.timeline) ? peel.timeline.filter((t) => Number.isFinite(Number(t.zMm))) : [];
  const marginProf = tl.map((t) => ({ zMm: Number(t.zMm), successProb: marginToProb(Number(t.minMargin)), margin: Number(t.minMargin), mode: t.dominantMode })).sort((a, b) => a.zMm - b.zMm);
  if (cbz.length) {
    const sorted = cbz.slice().sort((a, b) => a.zMm - b.zMm);
    const informative = sorted.some((e) => e.successProb > 0.0005);
    if (informative || !marginProf.length) {
      // Use the peel timeline's minimum margin per layer (mean margin hides the weakest spot in a layer).
      const nearMargin = (z) => {
        if (!marginProf.length) return null;
        let best = marginProf[0];
        for (const m of marginProf) if (Math.abs(m.zMm - z) < Math.abs(best.zMm - z)) best = m;
        return Math.abs(best.zMm - z) <= 1.0 ? best.margin : null;
      };
      return { source: 'monteCarlo', prof: sorted.map((e) => { const pm = nearMargin(e.zMm); return { zMm: e.zMm, successProb: Math.max(0, Math.min(1, e.successProb)), margin: pm !== null ? pm : e.meanMargin, mode: e.dominantMode }; }) };
    }
    // Blend: keep MC ordering but let the margin curve show relative weakness.
    return { source: 'margin', prof: marginProf };
  }
  if (marginProf.length) return { source: 'margin', prof: marginProf };
  return null;
}
function layerProbAt(prof, z) {
  if (!prof || !prof.length) return 1;
  if (z <= prof[0].zMm) return prof[0].successProb;
  const last = prof[prof.length - 1];
  if (z >= last.zMm) return last.successProb;
  for (let i = 1; i < prof.length; i++) {
    if (z <= prof[i].zMm) {
      const a = prof[i - 1], b = prof[i];
      const t = b.zMm > a.zMm ? (z - a.zMm) / (b.zMm - a.zMm) : 0;
      return a.successProb + (b.successProb - a.successProb) * t;
    }
  }
  return last.successProb;
}
const HEAT_STOPS = [
  [0.0, lin(0xe5484d)],
  [0.45, lin(0xf08a3c)],
  [0.65, lin(0xf5a623)],
  [0.80, lin(0x8fbf4a)],
  [0.90, lin(0x2ea043)],
  [1.0, lin(0x34c759)],
];
const _heatC = new THREE.Color();
function heatColor(p) {
  p = Math.max(0, Math.min(1, p));
  for (let i = 1; i < HEAT_STOPS.length; i++) {
    if (p <= HEAT_STOPS[i][0]) {
      const [p0, c0] = HEAT_STOPS[i - 1], [p1, c1] = HEAT_STOPS[i];
      const t = p1 > p0 ? (p - p0) / (p1 - p0) : 0;
      _heatC.copy(c0).lerp(c1, t);
      return _heatC;
    }
  }
  return HEAT_STOPS[HEAT_STOPS.length - 1][1];
}
// Peel-margin color score: < 1.0x red, 1.0-3.0x orange to yellow-green, >= 3.0x green.
function marginHeatScore(m) {
  if (!Number.isFinite(m) || m >= 90) return 1;
  if (m < 1) return Math.max(0, m) * 0.3;
  if (m < 3) return 0.45 + ((m - 1) / 2) * 0.35;
  return 0.9 + Math.min(1, (m - 3) / 1.5) * 0.1;
}
function layerMarginAt(prof, z) {
  if (!prof || !prof.length) return null;
  const val = (e) => (Number.isFinite(e.margin) ? e.margin : null);
  if (z <= prof[0].zMm) return val(prof[0]);
  const last = prof[prof.length - 1];
  if (z >= last.zMm) return val(last);
  for (let i = 1; i < prof.length; i++) {
    if (z <= prof[i].zMm) {
      const a = val(prof[i - 1]), b = val(prof[i]);
      if (a === null) return b;
      if (b === null) return a;
      const t = prof[i].zMm > prof[i - 1].zMm ? (z - prof[i - 1].zMm) / (prof[i].zMm - prof[i - 1].zMm) : 0;
      return a + (b - a) * t;
    }
  }
  return val(last);
}
// Blend survival probability with peel margin, taking the more cautious of the two.
function layerHeatValueAt(prof, z) {
  const p = layerProbAt(prof, z);
  const m = layerMarginAt(prof, z);
  if (m === null) return p;
  return Math.min(p, marginHeatScore(m));
}
function paintLayerHeat(o, col) {
  const prof = postSolve.profile && postSolve.profile.prof;
  const n = o.positions.length / 3;
  const wp = worldPositions(o);
  for (let v = 0; v < n; v++) {
    const c = heatColor(layerHeatValueAt(prof, wp[v * 3 + 2]));
    col[v * 3] = c.r; col[v * 3 + 1] = c.g; col[v * 3 + 2] = c.b;
  }
}
function layerHeatActive() { return Boolean(postSolve.heatmapOn && postSolve.profile && postSolve.profile.prof.length); }

// Wrap the overlay painter so the post-solve layer heatmap takes priority on parts and supports.
{
  const origSetBaseColors = setBaseColors;
  setBaseColors = function (o) {
    if (!layerHeatActive()) {
      if (o.role === 'support' && o.mesh.material === supportHeatMat) o.mesh.material = supportMat;
      return origSetBaseColors(o);
    }
    const geo = o.mesh.geometry;
    const n = o.positions.length / 3;
    let col = geo.getAttribute('color');
    if (!col || col.count !== n || !(col.array instanceof Float32Array)) { col = new THREE.BufferAttribute(new Float32Array(n * 3), 3); geo.setAttribute('color', col); }
    if (o.role === 'support') { syncSupportHeatMaterial(); o.mesh.material = supportHeatMat; }
    else o.mesh.material = partMat;
    paintLayerHeat(o, col.array);
    col.needsUpdate = true;
  };
  const origApplyOverlay = applyOverlay;
  applyOverlay = function () {
    const r = origApplyOverlay.apply(this, arguments);
    const lg = $('layerLegend');
    if (lg) lg.hidden = !layerHeatActive() || !state.objects.length;
    const ot = $('overlayTag');
    if (ot && layerHeatActive()) ot.hidden = true;
    return r;
  };
}

function setLayerHeatmap(on, manual = false) {
  postSolve.heatmapOn = Boolean(on) && Boolean(postSolve.profile);
  if (manual && postSolve.solved) postSolve.heatManual = Boolean(on);
  syncPostSolveToggles();
  applyOverlay();
}

// ---- problem overlay
function clearProblemMarkers() {
  for (const c of problemOverlayGroup.children.slice()) {
    if (c === stiffnessJumpGroup) continue;
    problemOverlayGroup.remove(c);
    c.traverse((n) => { if (n.geometry) n.geometry.dispose(); if (n.material) n.material.dispose(); });
  }
}
function partsBoundsAll() {
  const objs = state.objects.filter((o) => !o.hidden || true);
  if (!objs.length) return null;
  const b = { min: [Infinity, Infinity, Infinity], max: [-Infinity, -Infinity, -Infinity] };
  for (const o of objs) { const wb = worldBounds(o); for (let k = 0; k < 3; k++) { b.min[k] = Math.min(b.min[k], wb.min[k]); b.max[k] = Math.max(b.max[k], wb.max[k]); } }
  return b;
}
function weakLayerBands() {
  const prof = postSolve.profile && postSolve.profile.prof;
  if (!prof || !prof.length) return [];
  const weak = prof.filter((e) => e.successProb < 0.65);
  if (!weak.length) return [];
  const bands = [];
  let cur = null;
  const step = prof.length > 1 ? Math.max(0.05, (prof[prof.length - 1].zMm - prof[0].zMm) / (prof.length - 1)) : 0.5;
  for (const e of weak) {
    if (cur && e.zMm - cur.zHi <= step * 1.6) { cur.zHi = e.zMm; cur.minP = Math.min(cur.minP, e.successProb); if (Number.isFinite(e.margin)) cur.minMargin = Math.min(cur.minMargin, e.margin); }
    else { cur = { zLo: e.zMm, zHi: e.zMm, minP: e.successProb, minMargin: Number.isFinite(e.margin) ? e.margin : null, mode: e.mode || null }; bands.push(cur); }
    if (cur && e.successProb <= cur.minP + 1e-9 && e.mode) cur.mode = e.mode;
  }
  for (const b of bands) { b.zLo -= step * 0.5; b.zHi += step * 0.5; }
  bands.sort((a, b) => a.minP - b.minP);
  return bands.slice(0, 6).sort((a, b) => a.zLo - b.zLo);
}
function weakContacts() {
  const res = peelUI && peelUI.result;
  const c = res && res.contacts;
  if (!c || !c.count) return [];
  const out = [];
  for (let k = 0; k < c.count; k++) {
    const m = Number(c.margin[k]);
    if (Number.isFinite(m) && m < 3.0) out.push({ x: c.longMm[k], y: c.shortMm[k], z: c.zMm[k], margin: m });
  }
  out.sort((a, b) => a.margin - b.margin);
  return out;
}
function rebuildProblemOverlay() {
  clearProblemMarkers();
  if (!postSolve.solved) return;
  const b = partsBoundsAll();
  if (!b) return;
  const pad = 2.0;
  const sx = Math.max(1, b.max[0] - b.min[0]) + pad * 2, sy = Math.max(1, b.max[1] - b.min[1]) + pad * 2;
  const cx = (b.min[0] + b.max[0]) / 2, cy = (b.min[1] + b.max[1]) / 2;
  // 1. weak layer bands
  for (const band of weakLayerBands()) {
    const h = Math.max(0.4, band.zHi - band.zLo);
    const color = band.minP < 0.4 ? 0xe5484d : 0xf5a623;
    const slab = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, h), new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.06, depthWrite: false, side: THREE.DoubleSide }));
    slab.position.set(cx, cy, (band.zLo + band.zHi) / 2);
    slab.renderOrder = 3;
    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(slab.geometry), new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.4, depthWrite: false }));
    slab.add(edges);
    slab.userData.kind = 'weakBand';
    problemOverlayGroup.add(slab);
  }
  // 2. uncovered islands
  let mins = [];
  try { mins = s4Uncovered(); } catch { mins = []; }
  for (const m of mins.slice().sort((a, b) => (b.area || 0) - (a.area || 0)).slice(0, 24)) {
    const ring = new THREE.Mesh(new THREE.TorusGeometry(2.2, 0.32, 8, 32), new THREE.MeshBasicMaterial({ color: 0xe5484d, depthTest: false, transparent: true, opacity: 0.95 }));
    ring.position.set(m.x, m.y, m.z);
    ring.renderOrder = 8;
    const dot = new THREE.Mesh(new THREE.SphereGeometry(0.6, 12, 8), new THREE.MeshBasicMaterial({ color: 0xe5484d, depthTest: false }));
    dot.renderOrder = 8;
    ring.add(dot);
    ring.userData.kind = 'island';
    problemOverlayGroup.add(ring);
  }
  // 4. weak support contacts
  const wc = weakContacts();
  if (wc.length) {
    const geo = new THREE.SphereGeometry(0.55, 10, 8);
    const mat = new THREE.MeshBasicMaterial({ color: 0xe5484d, transparent: true, opacity: 0.85, depthWrite: false });
    const matAmber = new THREE.MeshBasicMaterial({ color: 0xf5a623, transparent: true, opacity: 0.85, depthWrite: false });
    for (const p of wc.slice(0, 80)) {
      const s = new THREE.Mesh(geo, p.margin < 2.0 ? mat : matAmber);
      s.position.set(p.x, p.y, p.z);
      s.renderOrder = 4;
      s.userData.kind = 'weakContact';
      problemOverlayGroup.add(s);
    }
  }
  updateStiffnessJumpOverlay();
  syncFollowOverlays();
  requestRender();
}
function setProblemOverlay(on, manual = false) {
  postSolve.problemsOn = Boolean(on) && postSolve.solved;
  if (manual && postSolve.solved) postSolve.probManual = Boolean(on);
  problemOverlayGroup.visible = postSolve.problemsOn;
  syncStiffnessJumpVisibility();
  syncPostSolveToggles();
  requestRender();
}
function syncPostSolveToggles() {
  const show = postSolve.solved;
  for (const id of ['postSolveSep', 'heatmapToggleBtn', 'problemsToggleBtn']) { const el = $(id); if (el) el.hidden = !show; }
  const hb = $('heatmapToggleBtn'), pb = $('problemsToggleBtn');
  if (hb) hb.setAttribute('aria-pressed', String(postSolve.heatmapOn));
  if (pb) pb.setAttribute('aria-pressed', String(postSolve.problemsOn));
  const hc = $('ssHeatChk'), pc = $('ssProbChk');
  if (hc) hc.checked = postSolve.heatmapOn;
  if (pc) pc.checked = postSolve.problemsOn;
}

// ---- summary data
function plainModeLabel(mode) {
  const m = String(mode || '');
  if (!m || m === 'none') return '';
  if (m === 'neck_bending' || m === 'neck_buckle') return 'neck buckle';
  if (m === 'hinge_rocking' || m === 'hinge_rock') return 'hinge rocking';
  if (m === 'tip_tear') return 'tip pull';
  if (m === 'tip_deflection') return 'tip deflection';
  if (m === 'rim_peel_snap') return 'rim peel snap';
  if (m === 'blade_line_force') return 'blade line force';
  if (m === 'base_adhesion') return 'base adhesion';
  if (m === 'unsupported_island') return 'unsupported island';
  return m.replace(/_/g, ' ');
}
function fmtZ(z) { return (Math.round(z * 10) / 10).toFixed(1); }
function computeSolveSummary() {
  const ready = readinessSummary();
  const sum = autoRunLastSummary || {};
  const liveTargetPct = Math.round((Number(document.querySelector('#mcHost [data-el="optTarget"]')?.value) || 0.9) * 100);
  const targetPct = postSolve.stale && Number.isFinite(postSolve.targetPct) ? postSolve.targetPct : liveTargetPct;
  const mc = mcUI && mcUI.result;
  const confPct = Number.isFinite(sum.confidencePct) ? sum.confidencePct : Math.round(((mc && mc.successProbability) || 0) * 100);
  const peel = peelUI && peelUI.result;
  const minMargin = peel && Number.isFinite(Number(peel.minMargin)) ? Number(peel.minMargin) : (ready && ready.minPeelMargin);
  let mins = [];
  try { mins = s4ComputeMinima(); } catch { mins = []; }
  const totalIsl = mins.length;
  const uncovered = mins.filter((m) => !m.covered);
  const jumps = stiffnessJumpBandsOf(generated.result);
  const fits = ready ? ready.fitsPlate : true;
  const prof = postSolve.profile && postSolve.profile.prof ? postSolve.profile.prof : [];
  const passLayers = prof.filter((e) => e.successProb >= 0.9).length;
  const passLayerPct = prof.length ? Math.round((passLayers / prof.length) * 100) : null;
  const bands = weakLayerBands();

  const clamp = (v) => Math.max(0, Math.min(1, v));
  const confScore = clamp(confPct / 100);
  const marginScore = minMargin === null || minMargin === undefined ? 0.5 : clamp(minMargin / 3);
  const islandScore = totalIsl ? (totalIsl - uncovered.length) / totalIsl : 1;
  const plateScore = fits ? 1 : 0;
  const jumpScore = 1 / (1 + 0.5 * jumps.length);
  const layerScore = passLayerPct === null ? confScore : passLayerPct / 100;
  const score = Math.round(100 * (0.35 * confScore + 0.2 * marginScore + 0.15 * islandScore + 0.1 * plateScore + 0.05 * jumpScore + 0.15 * layerScore));

  const tips = (() => { try { if (touchupSession && touchupSession.current && touchupSession.current.tips) return touchupSession.current.tips.length; } catch {} const r = generated.result; return r && Array.isArray(r.peelContacts) ? r.peelContacts.length : null; })();

  const good = [], bad = [];
  const c = s4PartCenter();
  if (fits) good.push({ text: 'Fits the build plate' });
  else bad.push({ text: 'Does not fit build plate' + (ready && ready.clearanceIssues.length ? ' (' + ready.clearanceIssues[0] + ')' : ''), hint: 'Use Center or re-solve so auto-pose places it on the plate' });
  if (totalIsl === 0) good.push({ text: 'No unsupported islands' });
  else if (!uncovered.length) good.push({ text: 'All islands supported (' + totalIsl + '/' + totalIsl + ')' });
  else {
    const zs = [...new Set(uncovered.map((m) => fmtZ(m.z)))].slice(0, 3).map((z) => z + ' mm').join(', ') + (new Set(uncovered.map((m) => fmtZ(m.z))).size > 3 ? ' and higher' : '');
    bad.push({ text: (totalIsl - uncovered.length) + ' of ' + totalIsl + ' islands are supported, ' + uncovered.length + ' without support near ' + zs, hint: 'Use Add Support on the marked islands, or re-solve with Heavy density', at: { x: uncovered[0].x, y: uncovered[0].y, z: uncovered[0].z } });
  }
  if (minMargin !== null && minMargin !== undefined) {
    if (minMargin >= 3) good.push({ text: 'Capability ratio is healthy (lowest ' + minMargin.toFixed(2) + 'x)' });
    else if (minMargin >= 2) good.push({ text: 'Capability ratio stays above 2x (lowest ' + minMargin.toFixed(2) + 'x)' });
  }
  if (passLayerPct !== null && confPct >= targetPct) {
    if (passLayerPct >= 90) good.push({ text: passLayerPct + '% of layers at 90% or higher confidence' });
  }
  for (const bnd of bands.slice().sort((a, b) => a.minP - b.minP).slice(0, 3)) {
    const zTxt = bnd.zHi - bnd.zLo < 0.6 ? 'Z ' + fmtZ((bnd.zLo + bnd.zHi) / 2) + ' mm' : 'Z ' + fmtZ(bnd.zLo) + '-' + fmtZ(bnd.zHi) + ' mm';
    const mTxt = bnd.minMargin !== null && Number.isFinite(bnd.minMargin) && bnd.minMargin < 90 ? ', ' + bnd.minMargin.toFixed(2) + 'x capability ratio' : '';
    const modeTxt = plainModeLabel(bnd.mode);
    const pctTxt = Math.round(bnd.minP * 100) + '% survival';
    bad.push({ text: 'Weak layers ' + zTxt.replace(/^Z /, 'at ').replace(/(\d)-(?=-?\d)/, '$1 to ') + ': ' + pctTxt + (modeTxt ? ', ' + modeTxt : '') + mTxt, hint: 'Re-solve with more passes or Heavy density, or add supports in this band with Add Support', at: { x: c.x, y: c.y, z: (bnd.zLo + bnd.zHi) / 2 } });
  }
  if (minMargin !== null && minMargin !== undefined && minMargin < 3 && !bands.length) {
    const wz = peel && Number.isFinite(Number(peel.worstLayerZMm)) ? Number(peel.worstLayerZMm) : null;
    bad.push({ text: 'Low capability ratio (min ' + minMargin.toFixed(2) + 'x)' + (wz !== null ? ' at Z ' + fmtZ(wz) + ' mm' : ''), at: wz !== null ? { x: c.x, y: c.y, z: wz } : null });
  }
  const wc = weakContacts();
  if (wc.length) {
    const nLow = wc.filter((w) => w.margin < 2.0).length, nMid = wc.length - nLow;
    const parts = [];
    if (nLow) parts.push(nLow + ' below 2.0x');
    if (nMid) parts.push(nMid + ' between 2.0x and 3.0x');
    bad.push({ text: wc.length + (wc.length === 1 ? ' weak contact' : ' weak contacts') + ' below 3.0x capability ratio (lowest ' + wc[0].margin.toFixed(2) + 'x)', hint: 'Re-solve with Heavy density or add nearby supports with Add Support', at: { x: wc[0].x, y: wc[0].y, z: wc[0].z } });
  }
  const jumpZ = (j) => Number.isFinite(j.zMidMm) ? j.zMidMm : (j.zLoMm + j.zHiMm) / 2;
  const jumpsInWeak = jumps.filter((j) => bands.some((b) => jumpZ(j) >= b.zLo - 1 && jumpZ(j) <= b.zHi + 1));
  if (jumpsInWeak.length) {
    const j = jumpsInWeak[0];
    bad.push({ text: jumpsInWeak.length + (jumpsInWeak.length === 1 ? ' sharp change in cross-section' : ' sharp changes in cross-section') + ' inside a weak layer band', hint: 'Check the supports around this height, or re-solve with more passes', at: { x: c.x, y: c.y, z: jumpZ(j) } });
  } else if (jumps.length) {
    good.push({ text: jumps.length + (jumps.length === 1 ? ' sharp change in cross-section' : ' sharp changes in cross-section') + ' in the part, away from weak layers' });
  } else if (generated.result) good.push({ text: 'No sharp changes in cross-section' });
  if (confPct >= targetPct) good.push({ text: 'Confidence ' + confPct + '% meets ' + targetPct + '% target' });
  else bad.push({ text: 'Confidence ' + confPct + '% below ' + targetPct + '% target', hint: 'Re-solve with more passes, or try Heavy density' });
  const gate = sum.gateVerdict || (generated.result && generated.result.gate && generated.result.gate.verdict);
  if (gate === 'STOP') {
    const g = generated.result && generated.result.gate;
    const fails = g && Array.isArray(g.checks) ? g.checks.filter((k) => k.status === 'STOP').map((k) => String(k.detail || k.id || '').replace(/\(s\)/g, 's')) : [];
    bad.push({ text: 'Support check did not pass' + (fails.length ? ': ' + fails.slice(0, 2).join('; ') : ''), hint: 'Re-solve, or fix the flagged supports with the touch-up tools' });
  }
  else if (gate) if (String(gate).toUpperCase() === 'PASS') good.push({ text: 'Support check passed' });

  let verdict, tone;
  const stop = gate === 'STOP' || sum.peelVerdict === 'STOP';
  const clean = !bad.length && uncovered.length === 0 && !stop;
  if (clean && confPct >= targetPct && ((sum.ready && score >= 75) || score >= 80)) { verdict = 'Ready to print'; tone = 'good'; }
  else if (score >= 50) { verdict = 'Review recommended'; tone = 'warn'; }
  else { verdict = 'Needs work'; tone = 'bad'; }
  const weakestPct = prof.length ? Math.round(Math.min(...prof.map((e) => e.successProb)) * 100) : null;
  return { score, verdict, tone, confPct, weakestPct, targetPct, tips, density: sum.density || null, good, bad, minMargin, uncovered: uncovered.length, totalIsl, jumps: jumps.length, fits, stale: postSolve.stale };
}
function renderSolveSummary() {
  const d = computeSolveSummary();
  postSolve.data = d;
  $('ssScoreNum').textContent = String(d.score);
  $('ssScoreBadge').dataset.tone = d.tone;
  $('ssVerdict').textContent = d.verdict;
  const weakestTxt = Number.isFinite(d.weakestPct) ? 'Weakest layer ' + d.weakestPct + '%' : '';
  const densTxt = densityText(d.density);
  $('ssMeta').textContent = 'Print confidence ' + d.confPct + '%' + (weakestTxt ? ' | ' + weakestTxt : '') + (d.tips !== null ? '\n' + d.tips + ' support tips' : '') + (densTxt ? (d.tips !== null ? ', ' : '\n') + densTxt : '');
  $('ssGood').innerHTML = d.good.length ? d.good.map((g) => '<li>' + escapeHtml(g.text) + '</li>').join('') : '<li class="ssnone">Nothing stood out.</li>';
  $('ssBad').innerHTML = d.bad.length ? d.bad.map((b, i) => '<li>' + (b.at ? '<button type="button" data-ssbad="' + i + '">' + escapeHtml(b.text) + '</button>' : escapeHtml(b.text)) + (b.hint ? '<span class="sshint">' + escapeHtml(b.hint) + '</span>' : '') + '</li>').join('') : '<li class="ssnone">No issues flagged.</li>';
  const st = $('ssStale');
  if (st) st.hidden = !postSolve.stale;
  syncPostSolveToggles();
  return d;
}
function showSolveSummary(open) {
  postSolve.summaryOpen = Boolean(open) && postSolve.solved;
  const ss = $('solveSummary');
  if (ss) ss.hidden = !postSolve.summaryOpen;
  document.body.classList.toggle('summary-open', postSolve.summaryOpen);
  const link = $('sfSummaryLinkRow');
  if (link) link.hidden = !(postSolve.solved && !postSolve.summaryOpen);
  if (postSolve.summaryOpen) renderSolveSummary();
  const sb = $('sheetBody'); if (sb) sb.scrollTop = 0;
  resize();
}
function onSolveFinished() {
  if (!generated.support || !state.objects.includes(generated.support)) return;
  postSolve.solved = true;
  postSolve.stale = false;
  preSolveImport = false;
  postSolve.targetPct = Math.round((Number(document.querySelector('#mcHost [data-el="optTarget"]')?.value) || 0.9) * 100);
  postSolve.profile = buildLayerConfidenceProfile();
  if (!postSolve.overlaysShownOnce) {
    postSolve.heatmapOn = Boolean(postSolve.profile);
    postSolve.problemsOn = true;
    postSolve.overlaysShownOnce = true;
  } else {
    postSolve.heatmapOn = postSolve.heatManual === null ? Boolean(postSolve.profile) : (postSolve.heatManual && Boolean(postSolve.profile));
    postSolve.problemsOn = postSolve.probManual === null ? true : postSolve.probManual;
  }
  rebuildProblemOverlay();
  problemOverlayGroup.visible = postSolve.problemsOn;
  syncStiffnessJumpVisibility();
  applyOverlay();
  syncPostSolveToggles();
  showSolveSummary(true);
  try { framePostSolveView(); } catch (e) { console.error(e); }
  // The mobile sheet animates to its final height after the Summary opens; frame again once it settles.
  setTimeout(() => { try { if (postSolve.solved) framePostSolveView(); } catch (e) { /* ignore */ } }, 320);
}
// Frame all parts and supports after a solve. On mobile the bottom sheet covers the lower part of the
// canvas, so fit to the visible strip above the sheet and shift the view up into it.
function framePostSolveView() {
  const b = partsBoundsAll();
  if (!b) return;
  camTween = null;
  const center = new THREE.Vector3((b.min[0] + b.max[0]) / 2, (b.min[1] + b.max[1]) / 2, (b.min[2] + b.max[2]) / 2);
  const radius = Math.max(2, 0.5 * Math.hypot(b.max[0] - b.min[0], b.max[1] - b.min[1], b.max[2] - b.min[2]));
  const dir = camera.position.clone().sub(controls.target);
  if (dir.lengthSq() < 1e-8) dir.set(-190, -300, 188);
  dir.normalize();
  const w = viewport.clientWidth, h = viewport.clientHeight;
  const mobile = window.matchMedia('(max-width: 860px)').matches;
  let sheet = 0;
  if (mobile && inspectorOpen()) { const side = document.querySelector('.panel.side'); if (side) sheet = Math.min(h * 0.8, side.getBoundingClientRect().height); }
  const visH = Math.max(h * 0.2, h - sheet);
  const vfov = perspCamera.fov * DEG;
  const aspect = w / Math.max(1, h);
  const hfov = 2 * Math.atan(Math.tan(vfov / 2) * aspect);
  const visVfov = 2 * Math.atan(Math.tan(vfov / 2) * (visH / Math.max(1, h)));
  const dist = radius / Math.sin(Math.min(visVfov, hfov) / 2) * 1.12;
  controls.target.copy(center);
  camera.position.copy(center).add(dir.multiplyScalar(dist));
  if (sheet > 0) camera.setViewOffset(w, h, 0, sheet / 2, w, h);
  else if (camera.view && camera.view.enabled) camera.clearViewOffset();
  camera.updateProjectionMatrix();
  if (orthoOn && typeof syncOrthoFrustum === 'function') syncOrthoFrustum();
  controls.update();
  updateViewCube();
  requestRender();
}

function resetPostSolve() {
  postSolve.solved = false;
  postSolve.overlaysShownOnce = false;
  postSolve.heatManual = null;
  postSolve.probManual = null;
  postSolve.stale = false;
  if (camera.view && camera.view.enabled) { camera.clearViewOffset(); camera.updateProjectionMatrix(); }
  postSolve.profile = null;
  postSolve.heatmapOn = false;
  postSolve.problemsOn = false;
  problemOverlayGroup.visible = false;
  syncStiffnessJumpVisibility();
  clearProblemMarkers();
  showSolveSummary(false);
  syncPostSolveToggles();
  applyOverlay();
}
function initSolveSummary() {
  if (!$('solveSummary')) return;
  $('ssBackBtn').addEventListener('click', () => showSolveSummary(false));
  $('sfViewSummaryBtn').addEventListener('click', () => showSolveSummary(true));
  $('ssExportStlBtn').addEventListener('click', () => exportSTL());
  $('ssExport3mfBtn').addEventListener('click', () => export3MF());
  $('heatmapToggleBtn').addEventListener('click', () => setLayerHeatmap(!postSolve.heatmapOn, true));
  $('problemsToggleBtn').addEventListener('click', () => setProblemOverlay(!postSolve.problemsOn, true));
  $('ssHeatChk').addEventListener('change', (e) => setLayerHeatmap(e.target.checked, true));
  $('ssProbChk').addEventListener('change', (e) => setProblemOverlay(e.target.checked, true));
  const rbMain = $('ssResolveMainBtn');
  if (rbMain) rbMain.addEventListener('click', () => { const b = $('sfSolveBtn'); showSolveSummary(false); if (b && !b.disabled) b.click(); });
  const rb = $('ssResolveBtn');
  if (rb) rb.addEventListener('click', () => { const b = $('sfSolveBtn'); showSolveSummary(false); if (b && !b.disabled) b.click(); });
  const staleSel = '#sfPasses, #sfConfidence, #mcHost [data-el="optTarget"], #mcHost [data-el="optPasses"], #supportHost [data-el="tipSpacing"], #supportHost [data-el="densityMode"]';
  const markStale = (e) => {
    const t = e.target;
    if (!t || !t.matches || !t.matches(staleSel) || !postSolve.solved || postSolve.stale) return;
    postSolve.stale = true;
    if (postSolve.summaryOpen) renderSolveSummary();
    const st = $('ssStale'); if (st) st.hidden = false;
  };
  document.addEventListener('input', markStale);
  document.addEventListener('change', markStale);
  $('ssBad').addEventListener('click', (e) => {
    const b = e.target.closest('[data-ssbad]');
    if (!b || !postSolve.data) return;
    const item = postSolve.data.bad[+b.dataset.ssbad];
    if (item && item.at) flyToFeature(item.at, 'problem');
  });
  Object.assign(window.SupportStudio, {
    solveSummary: {
      get open() { return postSolve.summaryOpen; },
      get solved() { return postSolve.solved; },
      data: () => postSolve.data,
      profile: () => postSolve.profile,
      show: (v) => showSolveSummary(v),
      setHeatmap: (v) => setLayerHeatmap(v),
      setProblems: (v) => setProblemOverlay(v),
      get heatmapOn() { return layerHeatActive(); },
      get problemsOn() { return problemOverlayGroup.visible; },
      problemOverlayGroup,
      refresh: () => { postSolve.profile = buildLayerConfidenceProfile(); rebuildProblemOverlay(); renderSolveSummary(); applyOverlay(); },
    },
  });
}

function initSimpleWorkflow() {
  const toggle = $('advancedSettingsToggle');
  if (!toggle) return;
  const DENSITY_SPACING = { light: 7.5, heavy: 4.0 };
  const optTarget = () => document.querySelector('#mcHost [data-el="optTarget"]');
  const optPasses = () => document.querySelector('#mcHost [data-el="optPasses"]');
  const tipSpacing = () => document.querySelector('#supportHost [data-el="tipSpacing"]');

  function ensureOption(sel, value, text) {
    if (!sel) return;
    const v = String(value);
    if ([...sel.options].some((o) => o.value === v)) return;
    const o = document.createElement('option');
    o.value = v; o.textContent = text;
    const after = [...sel.options].find((q) => Number(q.value) > Number(v));
    if (after) sel.insertBefore(o, after); else sel.appendChild(o);
  }

  // ---- mode
  function setAdvanced(on) {
    toggle.checked = Boolean(on);
    document.body.classList.toggle('simple-mode', !on);
    if (!on) refreshSimpleModels();
    resize();
  }
  toggle.addEventListener('change', () => setAdvanced(toggle.checked));

  // ---- step 1: models
  const EYE_ON_S = EYE_ON, EYE_OFF_S = EYE_OFF;
  const X_SVG = '<svg viewBox="0 0 20 20" aria-hidden="true"><path d="M6 6l8 8M14 6l-8 8"/></svg>';
  function refreshSimpleModels() {
    const ul = $('sfModelList');
    if (!ul) return;
    ul.innerHTML = state.objects.map((o) => '<li data-id="' + o.id + '" class="' + (o.id === state.selected ? 'sel ' : '') + (o.hidden ? 'hiddenobj' : '') + '">' +
      '<span class="dot" style="background:' + (o.role === 'support' ? '#e8863a' : '#c7c7cc') + '"></span>' +
      '<span class="nm" title="' + escapeHtml(o.name) + '">' + escapeHtml(o.name) + '</span>' +
      (o.role === 'support' ? '<span class="role">Support</span>' : '') +
      '<button type="button" class="sfeye" data-sfeye="' + o.id + '" aria-pressed="' + (o.hidden ? 'false' : 'true') + '" title="' + (o.hidden ? 'Show' : 'Hide') + '" aria-label="' + (o.hidden ? 'Show ' : 'Hide ') + escapeHtml(o.name) + '">' + (o.hidden ? EYE_OFF_S : EYE_ON_S) + '</button>' +
      '<button type="button" class="sfremove" data-sfremove="' + o.id + '" title="Remove" aria-label="Remove ' + escapeHtml(o.name) + '">' + X_SVG + '</button>' +
      '</li>').join('');
    const has = state.objects.length > 0;
    $('sfClearBtn').hidden = !has;
    if (!simpleRunning) {
      $('sfSolveBtn').disabled = !state.objects.some((o) => o.role === 'part');
      if (!simpleSolved) setSimpleStatus(has ? 'Ready to solve.' : 'Ready. Add a model to begin.', { muted: !has });
    }
  }
  {
    const orig = refreshList;
    refreshList = function () { const r = orig.apply(this, arguments); refreshSimpleModels(); return r; };
  }
  $('sfModelList').addEventListener('click', (e) => {
    const eye = e.target.closest('[data-sfeye]');
    if (eye) { const o = state.objects.find((q) => q.id === +eye.dataset.sfeye); if (o) setObjectHidden(o.id, !o.hidden); refreshSimpleModels(); return; }
    const rm = e.target.closest('[data-sfremove]');
    if (rm) { removeObjectById(+rm.dataset.sfremove); return; }
    const li = e.target.closest('li[data-id]');
    if (li) select(+li.dataset.id);
  });
  function removeObjectById(id) {
    const o = state.objects.find((q) => q.id === id);
    if (!o) return;
    cancelAutoRun();
    recordScene('Delete object', () => {
      modelGroup.remove(o.mesh);
      o.mesh.geometry.dispose();
      state.objects = state.objects.filter((q) => q !== o);
      if (generated.support === o) { generated.support = null; generated.result = null; touchupSession = null; state.generatedPeelContacts = null; }
      if (state.selected === id || !state.objects.some((q) => q.id === state.selected)) state.selected = state.objects[0]?.id ?? null;
      refreshList(); syncTransformInputs(); onObjectsChanged(); scheduleSlice(); scheduleSave();
    });
    if (!state.objects.length) resetSimpleSolve();
    syncStudioChrome();
  }
  $('sfClearBtn').addEventListener('click', () => { clearAll(); resetSimpleSolve(); });
  $('sfFileIn').addEventListener('change', async (e) => { const fs = [...e.target.files]; try { if (fs.length) { resetSimpleSolve(true); await loadFiles(fs, { triggerAutoRun: false }); } } finally { e.target.value = ''; } });

  // ---- step 2: solver sliders, two-way synced with the advanced controls
  function syncSlidersFromAdvanced() {
    const p = optPasses(), c = optTarget(), t = tipSpacing();
    if (p) { $('sfPasses').value = String(Math.max(1, Math.min(20, Number(p.value) || 5))); }
    if (c) { $('sfConfidence').value = String(Math.round((Number(c.value) || 0.9) * 100)); }
    updateSliderLabels();
  }
  function updateSliderLabels() {
    $('sfPassesVal').textContent = $('sfPasses').value;
    $('sfConfidenceVal').textContent = $('sfConfidence').value + '%';
  }
  $('sfPasses').addEventListener('input', () => {
    const p = optPasses();
    if (p) { ensureOption(p, $('sfPasses').value, $('sfPasses').value); p.value = $('sfPasses').value; p.dispatchEvent(new Event('change', { bubbles: true })); }
    updateSliderLabels();
  });
  $('sfConfidence').addEventListener('input', () => {
    const c = optTarget();
    if (c) { const v = (Number($('sfConfidence').value) / 100).toFixed(2); ensureOption(c, v, $('sfConfidence').value + '%'); c.value = v; c.dispatchEvent(new Event('change', { bubbles: true })); }
    updateSliderLabels();
  });
  // Advanced support density override (Auto, Light, Balanced, Heavy) and the tip spacing override.
  const densitySel = () => document.querySelector('#supportHost [data-el="densityMode"]');
  {
    const dsel = densitySel();
    if (dsel) dsel.addEventListener('change', () => {
      const t = tipSpacing();
      if (!t) return;
      const sp = DENSITY_SPACING[dsel.value];
      t.value = sp ? sp.toFixed(1) : '';
    });
  }
  document.addEventListener('change', (e) => {
    const t = e.target;
    if (!t || !t.matches || !t.matches('#supportHost [data-el="tipSpacing"]')) return;
    const dsel = densitySel();
    if (!dsel) return;
    const v = parseFloat(t.value);
    if (!Number.isFinite(v) || v <= 0) { if (dsel.value === 'light' || dsel.value === 'heavy') dsel.value = 'auto'; }
    else if (Math.abs(v - 7.5) < 0.05) dsel.value = 'light';
    else if (Math.abs(v - 4.0) < 0.05) dsel.value = 'heavy';
  });
  document.addEventListener('change', (e) => {
    const t = e.target;
    if (t && t.matches && t.matches('#mcHost [data-el="optTarget"], #mcHost [data-el="optPasses"], #supportHost [data-el="tipSpacing"]')) syncSlidersFromAdvanced();
  });
  document.addEventListener('input', (e) => {
    const t = e.target;
    if (t && t.matches && t.matches('#supportHost [data-el="tipSpacing"]')) syncSlidersFromAdvanced();
  });

  // ---- step 3: solve, progress, status
  let simpleRunning = false;
  let simpleSolved = false;
  let simpleSolveId = 0;
  let simplePct = 0;
  function setSimpleStatus(text, { muted = false } = {}) {
    const el = $('sfStatus');
    el.textContent = text;
    el.classList.toggle('muted', muted);
  }
  function setSimpleProgress(pct, stateName) {
    simplePct = Math.max(0, Math.min(100, Math.round(pct)));
    $('sfProgressFill').style.width = simplePct + '%';
    const bar = $('sfProgress');
    bar.setAttribute('aria-valuenow', String(simplePct));
    if (stateName) bar.dataset.state = stateName;
    $('sfProgressPct').textContent = simplePct > 0 ? simplePct + '%' : '';
  }
  function resetSimpleSolve(keepStatus = false) {
    simpleSolved = false;
    try { resetPostSolve(); } catch (e) { /* not initialized */ }
    $('sfExportRow').hidden = true;
    setSimpleProgress(0, 'idle');
    if (!keepStatus) setSimpleStatus(state.objects.length ? 'Ready to solve.' : 'Ready. Add a model to begin.', { muted: !state.objects.length });
  }
  function setSimpleRunning(on) {
    simpleRunning = on;
    $('sfSolveBtn').disabled = on || !state.objects.some((o) => o.role === 'part');
    $('sfSolveBtn').textContent = on ? 'Solving...' : 'Solve';
    $('sfCancelBtn').hidden = !on;
    for (const id of ['sfPasses', 'sfConfidence']) $(id).disabled = on;
  }
  function humanizeDetail(detail, title) {
    let d = String(detail || '').replace(/(\.\.\.|\.)\s*$/, '');
    d = d.replace(/\s*\(>= 45 deg braces and branches\)/, '');
    d = d.replace(/ \| /g, ', ').replace(/ -> /g, ' to ');
    if (!d) d = String(title || 'Working');
    return d;
  }
  simpleMirrorBanner = ({ visible, tone, title, detail, pct }) => {
    if (!simpleRunning || !visible) return;
    if (/cancel/i.test(title || '')) return;
    if (pct !== null && Number.isFinite(Number(pct))) setSimpleProgress(Math.max(simplePct, Math.min(97, Number(pct))), 'running');
    setSimpleStatus(humanizeDetail(detail, title) + '...');
  };

  function supportTipCount() {
    try { if (touchupSession && touchupSession.current && touchupSession.current.tips) return touchupSession.current.tips.length; } catch {}
    const r = generated.result;
    if (r && Array.isArray(r.peelContacts)) return r.peelContacts.length;
    return null;
  }

  function mergeSupportMeshes(chunks, contacts, chunkParts) {
    const sup = generated.support;
    if (!sup || chunks.length < 2) return;
    const total = chunks.reduce((a, c) => a + c.length, 0);
    const all = new Float32Array(total);
    let off = 0;
    for (const c of chunks) { all.set(c, off); off += c.length; }
    sup.positions = all;
    sup.triangles = all.length / 9;
    sup.source = null;
    sup.geomEdited = true;
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(all.slice(), 3));
    geo.computeVertexNormals();
    sup.mesh.geometry.dispose();
    sup.mesh.geometry = geo;
    setBaseColors(sup);
    sup.follow = null;
    sup.followChunks = [];
    let start = 0;
    for (let k = 0; k < chunks.length; k++) {
      const owner = chunkParts && chunkParts[k];
      sup.followChunks.push({ start, count: chunks[k].length, part: owner || null, anchorQuat: owner ? objectOrientationSafe(owner) : null, anchorPivot: owner ? worldPivotSafe(owner) : null, matrix: null });
      start += chunks[k].length;
    }
    applyTransform(sup);
    syncSupportFollow();
    if (generated.result) generated.result = { ...generated.result, peelContacts: contacts };
    state.generatedPeelContacts = contacts;
  }

  async function runSimpleSolve() {
    if (simpleRunning) return null;
    const parts = state.objects.filter((o) => o.role === 'part');
    if (!parts.length) { setSimpleStatus('Add a model to begin.', { muted: true }); return null; }
    const myId = ++simpleSolveId;
    cancelAutoRun(false);
    simpleSolved = false;
    $('sfExportRow').hidden = true;
    try {
      postSolve.prevSolved = Boolean(postSolve.solved);
      // Hide the previous result while solving so View summary cannot open a stale Summary.
      postSolve.solved = false;
      showSolveSummary(false);
      const link = $('sfSummaryLinkRow'); if (link) link.hidden = true;
      syncPostSolveToggles();
    } catch (e) { /* not initialized */ }
    setSimpleRunning(true);
    if (window.matchMedia('(max-width: 860px)').matches) { try { $('sfProgress').scrollIntoView({ block: 'center', behavior: 'smooth' }); } catch (e) { /* ignore */ } }
    setSimpleProgress(2, 'running');
    setSimpleStatus('Starting solve...');
    const alive = () => myId === simpleSolveId;
    const t0 = performance.now();
    let solveWakeLock = null;
    let solveWasHidden = false;
    const acquireSolveWakeLock = async () => {
      try {
        if (navigator.wakeLock && document.visibilityState === 'visible') {
          solveWakeLock = await navigator.wakeLock.request('screen');
        }
      } catch {}
    };
    const onSolveVisibility = () => {
      if (document.visibilityState === 'hidden') solveWasHidden = true;
      else if (alive()) acquireSolveWakeLock();
    };
    document.addEventListener('visibilitychange', onSolveVisibility);
    acquireSolveWakeLock();
    try {
      let summary = null;
      if (parts.length === 1) {
        select(parts[0].id);
        summary = await runAutoWorkflow(parts[0]);
      } else {
        // Multiple models: orient each part, lay the plate out, support each part, then check peel and confidence.
        const chunks = [], contacts = [];
        let i = 0;
        for (const part of parts) {
          if (!alive()) return null;
          i++;
          select(part.id);
          setSimpleProgress(4 + (i - 1) * (20 / parts.length), 'running');
          setSimpleStatus('Orienting ' + part.name + ' (' + i + ' of ' + parts.length + ')...');
          const apRes = await autoPoseUI.find({});
          if (!alive()) return null;
          if (apRes && apRes.recommendations && apRes.recommendations.length > 0) applyAutoPose(apRes.recommendations[0]);
        }
        setSimpleProgress(26, 'running');
        setSimpleStatus('Laying out ' + parts.length + ' models on the plate...');
        try { await plateUI.balance(); } catch {}
        if (!alive()) return null;
        i = 0;
        const chunkParts = [];
        for (const part of parts) {
          if (!alive()) return null;
          i++;
          select(part.id);
          setSimpleProgress(30 + (i - 1) * (30 / parts.length), 'running');
          setSimpleStatus('Generating supports for ' + part.name + ' (' + i + ' of ' + parts.length + ')...');
          supportUI.setMode('topo');
          const res = await supportUI.generate({});
          if (!alive()) return null;
          if (res && generated.support) {
            chunks.push(generated.support.positions.slice());
            chunkParts.push(part);
            if (Array.isArray(res.peelContacts)) contacts.push(...res.peelContacts);
          }
        }
        mergeSupportMeshes(chunks, contacts, chunkParts);
        refreshList();
        setSimpleProgress(64, 'running');
        setSimpleStatus('Simulating peel forces and print confidence...');
        const peelRes = await peelUI.run({});
        if (!alive()) return null;
        const mcRes = await mcUI.run({ trialCount: 120 });
        if (!alive()) return null;
        await waitForSliceIdle();
        if (!alive()) return null;
        const targetConf = Number(optTarget() && optTarget().value) || 0.9;
        const pct = Math.round(mcRes?.successPct ?? ((mcRes?.successProbability || 0) * 100));
        const verdict = peelRes?.verdict || 'PASS';
        const gate = generated.result?.gate?.verdict || 'PASS';
        const islandsAbove = state.slice && state.slice.summary ? Number(state.slice.summary.islandsAbovePlate) || 0 : 0;
        summary = { completed: true, ready: pct >= Math.round(targetConf * 100) && verdict === 'PASS' && gate !== 'STOP' && islandsAbove === 0, confidencePct: pct, peelVerdict: verdict, gateVerdict: gate, islandsAbovePlate: islandsAbove, multi: true };
        autoRunLastSummary = summary;
      }
      if (!alive()) return null;
      if (!summary) {
        setSimpleRunning(false);
        setSimpleProgress(simplePct, 'warn');
        setSimpleStatus(solveWasHidden ? 'The browser paused or stopped the solve in the background. Tap Solve to try again.' : 'Solve stopped before finishing.');
        return null;
      }
      const tips = supportTipCount();
      const secs = ((performance.now() - t0) / 1000).toFixed(1);
      const ready = summary.ready;
      setSimpleProgress(100, ready ? 'done' : 'warn');
      const bits = ['Solved: ' + summary.confidencePct + '% confidence'];
      if (tips !== null) bits.push(tips + (tips === 1 ? ' tip' : ' tips'));
      const densTxt = densityText(summary.density);
      if (densTxt) bits.push(densTxt);
      let uncIsl = summary.islandsAbovePlate;
      try { uncIsl = s4Uncovered().length; } catch (e) { /* keep slice count */ }
      if (!ready) bits.push(uncIsl > 0 ? uncIsl + (uncIsl === 1 ? ' island to review' : ' islands to review') : 'needs review');
      setSimpleStatus(bits.join(', ') + '.');
      $('sfStatus').title = 'Peel ' + summary.peelVerdict + ', support gate ' + summary.gateVerdict + ', ' + secs + ' s';
      simpleSolved = true;
      $('sfExportRow').hidden = false;
      try { onSolveFinished(); } catch (e) { console.error(e); }
      updateReadinessUI();
      if (typeof renderReadyChip === 'function') { try { renderReadyChip(); } catch {} }
      return summary;
    } catch (e) {
      if (alive()) {
        setSimpleProgress(simplePct, 'err');
        const msg = solveWasHidden
          ? 'The browser stopped the solve in the background. Tap Solve to try again.'
          : 'Solve failed: ' + String((e && e.message) || e);
        setSimpleStatus(msg);
      }
      return null;
    } finally {
      document.removeEventListener('visibilitychange', onSolveVisibility);
      if (solveWakeLock) { try { solveWakeLock.release(); } catch {} solveWakeLock = null; }
      if (alive()) setSimpleRunning(false);
    }
  }
  resetSimpleSolveExternal = () => resetSimpleSolve();
  function cancelSimpleSolve() {
    simpleSolveId++;
    cancelAutoRun(true);
    try { supportUI.cancel(); } catch {}
    setSimpleRunning(false);
    setSimpleProgress(0, 'idle');
    setSimpleStatus('Solve canceled.');
    // If the previous supports are still in the scene, bring back the previous Summary.
    try {
      if (postSolve.prevSolved && generated.support && state.objects.includes(generated.support)) {
        postSolve.solved = true;
        simpleSolved = true;
        $('sfExportRow').hidden = false;
        syncPostSolveToggles();
        const link = $('sfSummaryLinkRow'); if (link) link.hidden = false;
      }
    } catch (e) { /* not initialized */ }
  }
  $('sfSolveBtn').addEventListener('click', () => runSimpleSolve());
  $('sfCancelBtn').addEventListener('click', () => cancelSimpleSolve());
  $('sfExportStlBtn').addEventListener('click', () => exportSTL());
  $('sfExport3mfBtn').addEventListener('click', () => export3MF());

  // Model changes after a solve make the result stale.
  {
    const origChanged = onObjectsChanged;
    onObjectsChanged = function () {
      const r = origChanged.apply(this, arguments);
      if (!simpleRunning && simpleSolved && !(generated.support && state.objects.includes(generated.support))) resetSimpleSolve();
      return r;
    };
  }

  // Readiness rows that point at a detailed tab open Advanced settings on that tab.
  // (Handled by wrapping setTab calls from the readiness popover only.)

  syncSlidersFromAdvanced();
  refreshSimpleModels();
  setSimpleProgress(0, 'idle');

  Object.assign(window.SupportStudio, {
    simple: {
      get advanced() { return toggle.checked; },
      setAdvanced,
      solve: () => runSimpleSolve(),
      cancel: () => cancelSimpleSolve(),
      get running() { return simpleRunning; },
      get solved() { return simpleSolved; },
      status: () => $('sfStatus').textContent,
      progress: () => simplePct,
      parse3MF,
    },
  });
}

initSimpleWorkflow();
initSolveSummary();

// Read-only view state for automated checks (orbit pivot and render count).
window.__ssView = {
  target: () => controls.target.toArray(),
  camera: () => camera.position.toArray(),
  renders: () => renderCount,
  pixelRatio: () => renderer.getPixelRatio(),
  project: (x, y, z) => {
    const v = new THREE.Vector3(x, y, z).project(camera);
    const r = renderer.domElement.getBoundingClientRect();
    return { x: r.left + (v.x + 1) / 2 * r.width, y: r.top + (1 - v.y) / 2 * r.height, visible: v.z < 1 };
  },
  animating: () => Boolean(orbitPivot.anim || orbitPivot.marker || camTween),
};
