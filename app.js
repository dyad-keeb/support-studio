// app.js - Support Studio Phase 0: viewer, plate, transforms, slicing, export.
// Printer frame: origin at the front-left LCD corner, +X right, +Y back (vat hinge), Z up. Units mm.
import * as THREE from 'three';
import { OrbitControls } from './vendor/three/controls/OrbitControls.js';
import { PRINTERS, LCD_MM, DEFAULT_PRINTER_ID } from './presets.js';
import { saveSession, loadSession, clearSession } from './session.js';
import { parseSTL, writeBinarySTL, boundsOf, transformPositions, createSliceRunner } from './slicer.js';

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

// Phase 2 hook: 3D heatmap overlay. colors is a Float32Array of rgb per vertex (same order as the object's positions).
const heatmap = {
  set(objectId, colors) {
    const o = state.objects.find((q) => q.id === objectId);
    if (!o) return;
    o.mesh.geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
    o.heatmap = true;
    requestRender();
  },
  clear() {
    for (const o of state.objects) { setBaseColors(o); o.heatmap = false; }
    requestRender();
  },
};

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
function roleFor(name) { return /support|raft/i.test(name) ? 'support' : 'part'; }

function setBaseColors(o) {
  const n = o.positions.length / 3;
  const col = new Float32Array(n * 3);
  const base = new THREE.Color(o.role === 'support' ? COLORS.support : COLORS.part);
  const over = new THREE.Color(COLORS.overhang);
  const showOver = $('showOverhang').checked && o.role === 'part' && o.overhangMask;
  for (let v = 0; v < n; v++) {
    const c = showOver && o.overhangMask[Math.floor(v / 3)] ? over : base;
    col[v * 3] = c.r; col[v * 3 + 1] = c.g; col[v * 3 + 2] = c.b;
  }
  o.mesh.geometry.setAttribute('color', new THREE.BufferAttribute(col, 3));
  o.mesh.material = o.role === 'support' ? supportMat : partMat;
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

async function loadFiles(files, { keepPose = true } = {}) {
  const loaded = [];
  for (const f of files) {
    const buf = await f.arrayBuffer();
    try {
      const { positions, triangles } = parseSTL(buf);
      if (!triangles) throw new Error('no triangles');
      const o = addObject(f.name, positions);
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
  scheduleSlice();
  scheduleSave();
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
  scheduleSlice();
  scheduleSave();
}

function clearAll(reslice = true) {
  for (const o of state.objects) { modelGroup.remove(o.mesh); o.mesh.geometry.dispose(); }
  state.objects = [];
  state.selected = null;
  state.slice = null;
  refreshList();
  if (reslice) updateSliceUI();
  requestRender();
  scheduleSave();
}

function selected() { return state.objects.find((o) => o.id === state.selected) || null; }

function select(id) {
  state.selected = id;
  refreshList();
  syncTransformInputs();
}

function refreshList() {
  const ul = $('objList');
  if (!state.objects.length) ul.innerHTML = '<li class="empty">No model loaded. Drop an STL on the view, or use Load sample.</li>';
  else ul.innerHTML = state.objects.map((o) => '<li data-id="' + o.id + '" class="' + (o.id === state.selected ? 'sel' : '') + '"><span class="dot" style="background:' + (o.role === 'support' ? '#e8863a' : '#d9d8d3') + '"></span><span class="nm">' + escapeHtml(o.name) + '</span><span class="tri">' + o.triangles.toLocaleString('en-US') + ' tri</span></li>').join('');
  const has = state.objects.length > 0, sel = !!selected();
  for (const id of ['dupBtn', 'delBtn']) $(id).disabled = !sel;
  for (const id of ['clearBtn', 'exportBtn', 'dropBtn', 'centerBtn', 'resetBtn']) $(id).disabled = !has;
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
  const copy = addObject(o.name.replace(/\.stl$/i, '') + ' copy.stl', o.positions, { role: o.role, base: o.base, user: o.user, sourceKey: o.sourceKey });
  copy.source = o.source;
  copy.user.offset[0] += dx;
  applyTransform(copy);
  select(copy.id);
  scheduleSlice();
}

// ---------------------------------------------------------------- slicing
const runner = createSliceRunner(new URL('./slicer_worker.js', import.meta.url));
let sliceTimer = null;
function scheduleSlice() {
  clearTimeout(sliceTimer);
  sliceTimer = setTimeout(runSlice, 120);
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

async function runSlice() {
  const version = ++state.sliceVersion;
  if (!state.objects.length) { state.slice = null; updateSliceUI(); return; }
  setStatus('Slicing...');
  const { positions, ranges } = combinedWorldPositions();
  const t0 = performance.now();
  let res;
  try {
    res = await runner.run(positions, { layerHeight: state.layerHeight, overhangAngleDeg: state.overhangAngleDeg, gridMm: 0.15 });
  } catch (e) { setStatus('Slicing failed: ' + e.message, true); return; }
  if (version !== state.sliceVersion) return;
  state.sliceMs = performance.now() - t0;
  state.slice = res;
  for (const o of state.objects) o.overhangMask = null;
  for (const r of ranges) r.o.overhangMask = res.overhangMask.subarray(r.start, r.start + r.count);
  for (const o of state.objects) if (!o.heatmap) setBaseColors(o);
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
function exportSTL() {
  const objs = state.objects.filter((o) => !(o.role === 'support' && !$('showSupports').checked));
  if (!objs.length) return null;
  const parts = objs.map(worldPositions);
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
      first = first || o;
    }
    if (state.objects.length) select(state.objects[Math.max(0, snap.selectedIndex)]?.id ?? first.id);
    refreshList();
    if (snap.camera) { camera.position.fromArray(snap.camera.position); controls.target.fromArray(snap.camera.target); controls.update(); }
    else defaultCamera();
    if (state.objects.length) scheduleSlice();
    state.restored = state.objects.length > 0;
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
  heatmap,
  getScene() {
    return {
      printer: state.printer, plate: plateDims(state.printer), layerHeight: state.layerHeight,
      objects: state.objects.map((o) => ({ id: o.id, name: o.name, role: o.role, positions: worldPositions(o) })),
      slice: state.slice,
    };
  },
};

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
  };
}

$('objList').addEventListener('click', (e) => { const li = e.target.closest('li[data-id]'); if (li) select(+li.dataset.id); });
$('fileIn').addEventListener('change', (e) => { loadFiles([...e.target.files]); e.target.value = ''; });
$('sampleBtn').onclick = () => loadSample();
$('exportBtn').onclick = () => exportSTL();
$('clearBtn').onclick = () => clearAll();
$('delBtn').onclick = () => {
  const o = selected(); if (!o) return;
  modelGroup.remove(o.mesh); o.mesh.geometry.dispose();
  state.objects = state.objects.filter((q) => q !== o);
  state.selected = state.objects[0]?.id ?? null;
  refreshList(); syncTransformInputs(); scheduleSlice(); scheduleSave();
};
$('dupBtn').onclick = () => { duplicateSelected(); scheduleSave(); };
$('dropBtn').onclick = () => { for (const o of state.objects) dropToPlate(o); syncTransformInputs(); scheduleSlice(); scheduleSave(); };
$('centerBtn').onclick = () => { const o = selected(); if (!o) return; centerOnPlate(o); syncTransformInputs(); scheduleSlice(); scheduleSave(); };
$('resetBtn').onclick = () => { const o = selected(); if (!o) return; o.user = { rot: [0, 0, 0], offset: [0, 0, 0] }; applyTransform(o); syncTransformInputs(); scheduleSlice(); scheduleSave(); };
for (const id of ['rotX', 'rotY', 'rotZ', 'posX', 'posY', 'posZ']) $(id).addEventListener('change', readTransformInputs);
$('layerH').addEventListener('change', () => { state.layerHeight = Math.max(0.01, parseFloat($('layerH').value) || 0.05); scheduleSlice(); scheduleSave(); });
$('overhangAng').addEventListener('change', () => { state.overhangAngleDeg = Math.min(89, Math.max(1, parseFloat($('overhangAng').value) || 45)); scheduleSlice(); scheduleSave(); });
$('showOverhang').onchange = () => { for (const o of state.objects) if (!o.heatmap) setBaseColors(o); requestRender(); scheduleSave(); };
$('showSupports').onchange = () => { for (const o of state.objects) applyTransform(o); scheduleSlice(); scheduleSave(); };
$('layerSlider').addEventListener('input', () => { state.sliceLayer = +$('layerSlider').value; updateSliceUI(); scheduleSave(); });

// drag and drop
let dragDepth = 0;
window.addEventListener('dragenter', (e) => { e.preventDefault(); dragDepth++; $('dropMsg').hidden = false; });
window.addEventListener('dragover', (e) => { e.preventDefault(); });
window.addEventListener('dragleave', (e) => { e.preventDefault(); if (--dragDepth <= 0) { dragDepth = 0; $('dropMsg').hidden = true; } });
window.addEventListener('drop', (e) => {
  e.preventDefault(); dragDepth = 0; $('dropMsg').hidden = true;
  const files = [...(e.dataTransfer?.files || [])].filter((f) => /\.stl$/i.test(f.name));
  if (files.length) loadFiles(files);
});

// click to select in the viewport
const ray = new THREE.Raycaster();
let downAt = null;
renderer.domElement.addEventListener('pointerdown', (e) => { downAt = [e.clientX, e.clientY]; });
renderer.domElement.addEventListener('pointerup', (e) => {
  if (!downAt || Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) > 4) return;
  const r = renderer.domElement.getBoundingClientRect();
  const ndc = new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
  ray.setFromCamera(ndc, camera);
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
  document.body.dataset.ready = '1';
});

// Test and Phase 2 interface
window.SupportStudio = {
  state, hooks,
  loadSample, loadFiles, exportSTL, runSlice, duplicateSelected,
  dropToPlate: () => { for (const o of state.objects) dropToPlate(o); syncTransformInputs(); scheduleSlice(); },
  centerSelected: () => { const o = selected(); if (o) { centerOnPlate(o); syncTransformInputs(); scheduleSlice(); } },
  setLayer(i) { state.sliceLayer = Math.max(0, Math.min(i, (state.slice?.nLayers || 1) - 1)); $('layerSlider').value = state.sliceLayer; updateSliceUI(); },
  worldBounds: () => state.objects.map((o) => ({ name: o.name, role: o.role, ...worldBounds(o) })),
  parseSTL, writeBinarySTL,
  ready: true,
  saveNow, restoreSession, clearSession,
};
