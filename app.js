// app.js - Support Studio: viewer, plate, transforms, slicing, export, surface tagging (Phase 1), peel risk (Phase 2), support generation (Phase 3).
// Printer frame: origin at the front-left LCD corner, +X right, +Y back (vat hinge), Z up. Units mm.
import * as THREE from 'three';
import { OrbitControls } from './vendor/three/controls/OrbitControls.js';
import { PRINTERS, LCD_MM, DEFAULT_PRINTER_ID } from './presets.js';
import { saveSession, loadSession, clearSession } from './session.js';
import { parseSTL, writeBinarySTL, boundsOf, transformPositions, createSliceRunner } from './slicer.js';
import { buildSelectionMesh, rleEncodeTags, rleDecodeTags } from './selection_engine.js';
import { createSelectionUI, applyTagColorsToGeometry } from './selection_ui.js';
import { createPeelUI, MARGIN_COLORS } from './peel_ui.js';
import { createSupportUI } from './support_ui.js';
import { build3MF, buildReadinessSummary } from './engine/threemf_exporter.js';
import { carveSubflushDimples } from './engine/subflush_dimple.js';
import { createTouchupSession, deleteTip, addTip, cycleTipGrade, undoTouchup, resetTouchup, touchupStatusText } from './engine/support_touchup.js';
import { calibrationStore } from './calibration_store.js';
import { toPeelSimParams } from './engine/calibration_profile.js';
import { createAutoPoseUI } from './autopose_ui.js';
import { createPlateLayoutUI } from './plate_ui.js';
import { createMonteCarloUI } from './mc_ui.js';
import { selfHealZBands } from './engine/confidence_optimizer.js';
import { subsampleForAnalysis, subsamplePairForAnalysis } from './engine/mesh_subsample.js';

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
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.05;
renderer.outputColorSpace = THREE.SRGBColorSpace;

const scene = new THREE.Scene();
scene.background = new THREE.Color(COLORS.background);
const camera = new THREE.PerspectiveCamera(32, 1, 1, 5000);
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
  plateGroup.add(new THREE.LineSegments(gg, new THREE.LineBasicMaterial({ color: 0xbdbdc2 })));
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
function requestRender() {
  if (renderQueued) return;
  renderQueued = true;
  requestAnimationFrame(() => { renderQueued = false; renderer.render(scene, camera); });
}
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

function worldMatrix(o) {
  const u = o.user;
  // user rotation about the object's own center, then offset
  const c = o.center;
  const R = new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(u.rot[0] * DEG, u.rot[1] * DEG, u.rot[2] * DEG, 'XYZ'));
  const T1 = new THREE.Matrix4().makeTranslation(c.x, c.y, c.z);
  const T0 = new THREE.Matrix4().makeTranslation(-c.x, -c.y, -c.z);
  const Off = new THREE.Matrix4().makeTranslation(u.offset[0], u.offset[1], u.offset[2]);
  return new THREE.Matrix4().multiply(Off).multiply(T1).multiply(R).multiply(T0).multiply(o.base);
}

function worldPositions(o) { return transformPositions(o.positions, worldMatrix(o).elements); }

function worldBounds(o) { return boundsOf(worldPositions(o)); }

function applyTransform(o) {
  o.mesh.matrixAutoUpdate = false;
  o.mesh.matrix.copy(worldMatrix(o));
  o.mesh.updateMatrixWorld(true);
  o.mesh.visible = !(o.role === 'support' && !$('showSupports').checked);
}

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

async function loadFiles(files, { keepPose = true, triggerAutoRun = false } = {}) {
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

function setStatus(msg, err = false) { const s = $('sliceStatus'); s.textContent = msg; s.classList.toggle('err', err); }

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
  if (o.role === 'part' && generated.dimpledWorld && generated.part === o && generated.poseKey === poseKeyOf(o)) {
    return generated.dimpledWorld;
  }
  return worldPositions(o);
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
    return { name: o.name, role: o.role, sourceKey: o.sourceKey, hasSource: !!o.source, positions: o.source ? null : o.positions.slice().buffer, base: Array.from(o.base.elements), user: o.user };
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
      if (so.hasSource) o.source = snap.sources[so.sourceKey];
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
  const rep = res && (res.stiffnessReport || res.stiffnessRefinement);
  const bands = rep && Array.isArray(rep.partDiscontinuities) ? rep.partDiscontinuities : [];
  return bands.filter((b) => b && Number.isFinite(b.zLoMm) && Number.isFinite(b.zHiMm));
}
function updateStiffnessJumpOverlay() {
  clearStiffnessJumpOverlay();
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
  generated.part = inp.part;
  generated.result = res;
  generated.poseKey = inp.poseKey;
  generated.support = sup;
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

function applyTouchupResult(res) {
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
  if (supportUI && supportUI.setTouchupStatus && touchupSession) supportUI.setTouchupStatus(touchupStatusText(touchupSession));
  refreshTouchupMarkers();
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
    const res = touchupMode === 'delete' ? deleteTip(touchupSession, idx) : cycleTipGrade(touchupSession, idx);
    applyTouchupResult(res);
    return true;
  }
  if (touchupMode === 'add') {
    const parts = state.objects.filter((o) => o.role !== 'support' && o.mesh.visible).map((o) => o.mesh);
    const hit = ray.intersectObjects(parts, false)[0];
    if (!hit || !hit.face) return true;
    const n = hit.face.normal.clone().transformDirection(hit.object.matrixWorld);
    addTip(touchupSession, { x: hit.point.x, y: hit.point.y, z: hit.point.z, nx: n.x, ny: n.y, nz: n.z });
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
  onStiffnessJumpsToggle: (on) => { showStiffnessJumps = Boolean(on); updateStiffnessJumpOverlay(); requestRender(); },
  getCalibration: () => calibrationStore.get(),
  getReadiness: () => readinessSummary(),
  onTouchupMode: (mode) => setTouchupMode(mode),
  onTouchupUndo: () => { if (touchupSession) applyTouchupResult(undoTouchup(touchupSession)); },
  onTouchupReset: () => { if (touchupSession) applyTouchupResult(resetTouchup(touchupSession)); },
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
  sel.onchange = () => {
    state.printer = PRINTERS.find((p) => p.id === sel.value) || state.printer;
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
$('fileIn').addEventListener('change', (e) => { loadFiles([...e.target.files], { triggerAutoRun: 'file' }); e.target.value = ''; });
$('sampleBtn').onclick = () => loadSample();
$('exportBtn').onclick = () => exportSTL();
$('clearBtn').onclick = () => clearAll();
$('delBtn').onclick = () => {
  const o = selected(); if (!o) return;
  modelGroup.remove(o.mesh); o.mesh.geometry.dispose();
  state.objects = state.objects.filter((q) => q !== o);
  state.selected = state.objects[0]?.id ?? null;
  refreshList(); syncTransformInputs(); onObjectsChanged(); scheduleSlice(); scheduleSave();
};
$('dupBtn').onclick = () => { duplicateSelected(); scheduleSave(); };
$('dropBtn').onclick = () => { for (const o of state.objects) dropToPlate(o); syncTransformInputs(); scheduleSlice(); scheduleSave(); };
$('centerBtn').onclick = () => { const o = selected(); if (!o) return; centerOnPlate(o); syncTransformInputs(); scheduleSlice(); scheduleSave(); };
$('resetBtn').onclick = () => { const o = selected(); if (!o) return; o.user = { rot: [0, 0, 0], offset: [0, 0, 0] }; applyTransform(o); syncTransformInputs(); scheduleSlice(); scheduleSave(); };
for (const id of ['rotX', 'rotY', 'rotZ', 'posX', 'posY', 'posZ']) $(id).addEventListener('change', readTransformInputs);
$('layerH').addEventListener('change', () => { state.layerHeight = Math.max(0.01, parseFloat($('layerH').value) || 0.05); scheduleSlice(); scheduleSave(); });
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
  const files = [...(e.dataTransfer?.files || [])].filter((f) => /\.stl$/i.test(f.name));
  if (files.length) loadFiles(files, { triggerAutoRun: true });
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
  if (touchupMode !== 'off' && handleTouchupClick(e, ndc, r)) return;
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
  onApplyOffsets: (offsets) => {
    for (const off of offsets || []) {
      const o = state.objects.find((q) => q.id === off.id);
      if (!o) continue;
      o.user.offset[0] += Number(off.dx) || 0;
      o.user.offset[1] += Number(off.dy) || 0;
      applyTransform(o);
    }
    const oldSups = state.objects.filter((q) => q.role === 'support');
    for (const q of oldSups) { modelGroup.remove(q.mesh); q.mesh.geometry.dispose(); }
    if (oldSups.length) {
      state.objects = state.objects.filter((q) => q.role !== 'support');
      clearDimpleMarkers();
      if (state.selected && !state.objects.some((q) => q.id === state.selected)) state.selected = state.objects[0]?.id || null;
      refreshList();
      onObjectsChanged();
    }
    syncTransformInputs();
    scheduleSlice();
    scheduleSave();
    requestRender();
  },
});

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
  const fEl = $('autoRunFill'); if (fEl) fEl.style.width = Math.max(0, Math.min(100, pct)) + '%';
  const bEl = $('autoRunCancelBtn'); if (bEl) bEl.textContent = btnText;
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
    const peelRes = await peelUI.run({ signal });
    if (!alive()) return null;
    const mcRes = await mcUI.run({ trialCount: 120, signal });
    if (!alive()) return null;

    const targetConf = Number(mcUI.elements?.optTarget?.value) || 0.90;
    const gateVerdict = generated.result?.gate?.verdict || 'PASS';
    const printableOk = generated.result?.printability ? generated.result.printability.printable : true;
    const initProb = mcRes ? Number(mcRes.successProbability || 0) : 0;
    const initPassed = initProb >= targetConf && peelRes && peelRes.verdict === 'PASS' && gateVerdict !== 'STOP' && printableOk;

    let finalPeel = peelRes;
    let finalMc = mcRes;
    let optRes = null;
    let healRes = null;

    // 3b. Z-band support self-healing: reinforce only the failing or low-margin Z-bands and re-verify.
    const initMargin = peelRes && Number.isFinite(Number(peelRes.minMargin)) ? Number(peelRes.minMargin) : null;
    if (!initPassed && generated.result && generated.part === part) {
      setAutoRunBanner({
        visible: true, title: 'Auto workflow (4/5)',
        detail: 'Self-healing weak support Z-bands (min margin ' + (initMargin !== null ? initMargin.toFixed(2) + 'x' : '-') + ')...', pct: 70, btnText: 'Cancel',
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

    // 4. Iterate orientation & supports until target confidence + printable gate pass
    if (!initPassed && !healedPassed) {
      setAutoRunBanner({
        visible: true, title: 'Auto workflow (5/5)',
        detail: 'Iterating orientation and supports toward ' + Math.round(targetConf * 100) + '% confidence...', pct: 76, btnText: 'Cancel',
      });
      optRes = await mcUI.optimize({
        signal,
        targetConfidence: targetConf,
        maxIterations: Number(mcUI.elements?.optPasses?.value) || 5,
        allowOrientationChange: true,
        onProgress: (info) => {
          if (!alive()) return;
          const p = 74 + Math.round(((info?.pct || 0) / 100) * 24);
          setAutoRunBanner({
            visible: true, title: 'Auto workflow (5/5)',
            detail: info?.detail || 'Optimizing to target confidence...', pct: p, btnText: 'Cancel',
          });
        },
      });
      if (!alive()) return null;
      finalMc = optRes?.monteCarlo || mcUI.result || finalMc;
      finalPeel = peelUI.result || finalPeel;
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
      ? ' | Z-band heal ' + healSummary.passes + (healSummary.passes === 1 ? ' pass' : ' passes') + ': min margin ' + healSummary.beforeMinMargin.toFixed(2) + 'x -> ' + healSummary.afterMinMargin.toFixed(2) + 'x, resin ' + (healSummary.resinDeltaPct >= 0 ? '+' : '') + healSummary.resinDeltaPct.toFixed(1) + '%'
      : '';

    autoRunLastSummary = {
      completed: true,
      ready,
      confidencePct: finalPct,
      peelVerdict: finalVerdict,
      gateVerdict: finalGate,
      optimized: Boolean(optRes),
      zBandHeal: healSummary,
      islandsAbovePlate: islandsAbove,
    };

    setAutoRunBanner({
      visible: true,
      tone: ready ? 'done' : 'warn',
      title: ready ? 'Ready to print' : 'Auto workflow complete',
      detail: 'Confidence ' + finalPct + '% | Peel ' + finalVerdict + ' | Support gate ' + finalGate + (islandsAbove > 0 ? ' | ' + islandsAbove + (islandsAbove === 1 ? ' island' : ' islands') : '') + healText,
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
const SIDEBAR_MIN = 280, SIDEBAR_MAX = 560, SIDEBAR_DEFAULT = 360;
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
    setSidebarWidth(dragState.start + (ev.clientX - dragState.pos), false);
  }, () => setSidebarWidth(document.querySelector('.side').getBoundingClientRect().width, true));
  drag(view, 'row', (ev) => {
    setViewportHeight(dragState.start + (ev.clientY - dragState.pos), false);
  }, () => setViewportHeight(viewport.getBoundingClientRect().height, true));

  if (side) side.addEventListener('dblclick', () => setSidebarWidth(360, true));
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
