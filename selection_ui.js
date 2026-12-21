// selection_ui.js - Phase 1 sidebar panel for smart mesh selection and surface tagging.
// Exports:
//   createSelectionUI({ containerEl, getActiveMesh, onTagsChanged, download }) -> controller
//   applyTagColorsToGeometry(geometry, faceTags, options)
//   TAG_COLORS, SELECTION_UI_CSS
//
// getActiveMesh() returns the part being tagged, or null:
//   { positions, geometry?, matrix?, key?, name?, meta? }
//   positions: Float32Array triangle soup in the object's own frame (9 numbers per triangle), as in app.js.
//   geometry:  the object's non-indexed THREE.BufferGeometry (optional; needed for the color overlay).
//   matrix:    column-major 4x4 world matrix (optional; used so "down" follows the current pose).
//   key:       any value that changes when a different mesh is loaded (optional; defaults to positions).
//   meta:      extra project data written into the .supproj file (printer, pose, ...).
// onTagsChanged(faceTags, info) is called after every tag change with the Uint8Array of per-triangle classes.
//
// The panel does not listen to the viewport by itself. The host forwards clicks and drags while tagging:
//   controller.handlePick({ triangle, point, erase })   click on the model (point in mesh coordinates)
//   controller.handleBrush({ triangle, point, erase })  drag sample while painting with the Brush tool
//   controller.isTagging()                              true while the mode is Tag Faces
// or calls controller.attachViewport(canvas, pickFromEvent) to wire pointer events.

import {
  SelectionMesh, SURFACE_CLASSES, exportSupproj, importSupproj,
} from './selection_engine.js';

// sRGB display colors for the palette and overlay.
export const TAG_COLORS = Object.freeze({
  0: '#f3f2ef', // Support OK: studio white
  1: '#c97b72', // No-Touch: muted clay red
  2: '#d9b46a', // Aesthetic / Light: muted sand
  3: '#7d9fc4', // Mating / Dimple: muted blue
  4: '#9a8fbf', // Critical Edge: muted lavender
});
const PREVIEW_COLOR = '#5b8fc9';

export const SELECTION_UI_CSS = [
'.ss-sel{font:14px/1.45 -apple-system,BlinkMacSystemFont,"SF Pro Display","SF Pro Text",system-ui,sans-serif;color:#1d1d1f;font-variant-numeric:tabular-nums}',
'.ss-sel *{box-sizing:border-box}',
'.ss-sel h2{font-size:12px;font-weight:600;color:#6e6e73;margin:0 0 8px;letter-spacing:.01em}',
'.ss-sel .ss-group{padding:12px 0;border-bottom:1px solid rgba(0,0,0,.08)}',
'.ss-sel .ss-group:last-child{border-bottom:0}',
'.ss-sel .ss-seg{display:grid;grid-auto-flow:column;grid-auto-columns:1fr;gap:2px;padding:2px;background:#ececef;border-radius:9px}',
'.ss-sel .ss-seg button{border:0;background:transparent;border-radius:7px;min-height:28px;font:inherit;font-size:13px;color:#1d1d1f;cursor:pointer;padding:3px 8px}',
'.ss-sel .ss-seg button[aria-pressed=true]{background:#fff;box-shadow:0 1px 3px rgba(0,0,0,.12),0 0 0 .5px rgba(0,0,0,.04);font-weight:500}',
'.ss-sel .ss-tools{display:flex;flex-wrap:wrap;gap:6px;margin-top:8px}',
'.ss-sel .ss-chip{border:0;background:#ececef;border-radius:8px;min-height:28px;padding:3px 10px;font:inherit;font-size:12px;color:#1d1d1f;cursor:pointer}',
'.ss-sel .ss-chip[aria-pressed=true]{background:#1d1d1f;color:#fff}',
'.ss-sel label.ss-slider{display:grid;grid-template-columns:1fr auto;gap:2px 8px;font-size:12px;color:#6e6e73;margin-top:10px}',
'.ss-sel label.ss-slider output{color:#1d1d1f}',
'.ss-sel label.ss-slider input{grid-column:1/-1}',
'.ss-sel input[type=range]{-webkit-appearance:none;appearance:none;width:100%;background:transparent;height:24px;margin:0}',
'.ss-sel input[type=range]::-webkit-slider-runnable-track{height:4px;border-radius:2px;background:#d2d2d7}',
'.ss-sel input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:20px;height:20px;border-radius:50%;background:#fff;margin-top:-8px;box-shadow:0 1px 4px rgba(0,0,0,.25),0 0 0 .5px rgba(0,0,0,.08)}',
'.ss-sel .ss-check{display:flex;align-items:center;gap:6px;font-size:13px;margin-top:8px;color:#1d1d1f}',
'.ss-sel .ss-check input{accent-color:#0071e3;margin:0}',
'.ss-sel select{appearance:none;-webkit-appearance:none;background:#fff;border:1px solid #d2d2d7;border-radius:8px;padding:4px 8px;min-height:28px;font:inherit;font-size:12px}',
'.ss-sel .ss-palette{display:grid;gap:2px;margin:0;padding:0;list-style:none}',
'.ss-sel .ss-palette button{display:flex;align-items:center;gap:8px;width:100%;border:0;background:transparent;border-radius:8px;padding:6px 8px;font:inherit;font-size:13px;color:#1d1d1f;cursor:pointer;text-align:left}',
'.ss-sel .ss-palette button[aria-pressed=true]{background:#eef4fc}',
'.ss-sel .ss-swatch{width:12px;height:12px;border-radius:50%;flex:none;box-shadow:inset 0 0 0 1px rgba(0,0,0,.12)}',
'.ss-sel .ss-palette .ss-name{flex:1}',
'.ss-sel .ss-palette .ss-area{color:#6e6e73;font-size:12px}',
'.ss-sel .ss-actions{display:grid;grid-template-columns:1fr 1fr;gap:6px}',
'.ss-sel .ss-btn{display:inline-flex;align-items:center;justify-content:center;min-height:32px;border-radius:9px;cursor:pointer;font:inherit;font-weight:500;font-size:13px;padding:5px 12px;border:0;background:#ececef;color:#1d1d1f;white-space:nowrap}',
'.ss-sel .ss-btn:hover{background:#e3e3e7}',
'.ss-sel .ss-btn:disabled{opacity:.45;cursor:default}',
'.ss-sel .ss-status{font-size:12px;color:#6e6e73;margin:8px 0 0}',
'.ss-sel .ss-status.ss-err{color:#c92a2a}',
'.ss-sel .ss-regions{list-style:none;margin:8px 0 0;padding:0;display:grid;gap:2px;font-size:12px}',
'.ss-sel .ss-regions li{display:flex;align-items:center;gap:8px;padding:4px 8px;border-radius:8px;background:#f5f5f7}',
'.ss-sel .ss-regions li span{flex:1}',
'.ss-sel .ss-regions button{border:0;background:transparent;color:#0071e3;font:inherit;font-size:12px;cursor:pointer;padding:2px 4px}',
'.ss-sel [hidden]{display:none!important}',
'@media (max-width:860px){',
'.ss-sel .ss-btn,.ss-sel .ss-chip,.ss-sel .ss-seg button{min-height:40px}',
'.ss-sel input[type=range]{height:36px}',
'.ss-sel .ss-palette button{padding:10px 8px}',
'}',
].join('\n');

function hexToRgb(hex) { const v = parseInt(hex.slice(1), 16); return [(v >> 16) & 255, (v >> 8) & 255, v & 255].map((c) => c / 255); }
function srgbToLinear(c) { return c <= 0.04045 ? c / 12.92 : Math.pow((c + 0.055) / 1.055, 2.4); }
const linearCache = new Map();
function linearRgb(hex) {
  if (!linearCache.has(hex)) linearCache.set(hex, hexToRgb(hex).map(srgbToLinear));
  return linearCache.get(hex);
}

// Tint tagged triangles with their class color. Untagged (support_ok) triangles keep the studio white.
// geometry: non-indexed BufferGeometry whose position attribute is in triangle order (3 vertices per triangle).
// options:
//   preview: triangle indices to highlight as the current selection (optional)
//   baseColor: sRGB hex for untagged faces (default studio white #f3f2ef)
//   strength: 0..1 mix of the class color over the base (default 0.85)
// Colors are written in the linear working color space, matching THREE.Color.
export function applyTagColorsToGeometry(geometry, faceTags, options = {}) {
  const pos = geometry.getAttribute('position');
  if (!pos) throw new Error('Geometry has no position attribute');
  const nVerts = pos.count;
  const nTris = Math.floor(nVerts / 3);
  if (faceTags && faceTags.length !== nTris) throw new Error('Tag count does not match the triangle count');
  let color = geometry.getAttribute('color');
  if (!color || color.count !== nVerts || !(color.array instanceof Float32Array)) {
    const arr = new Float32Array(nVerts * 3);
    const Attr = color && typeof color.constructor === 'function' && color.constructor.name !== 'Object' ? color.constructor : pos.constructor;
    if (typeof Attr === 'function' && Attr.name !== 'Object') geometry.setAttribute('color', new Attr(arr, 3));
    else geometry.setAttribute('color', { array: arr, itemSize: 3, needsUpdate: true });
    color = geometry.getAttribute('color');
  }
  const out = color.array;
  const base = linearRgb(options.baseColor || TAG_COLORS[0]);
  const strength = options.strength ?? 0.85;
  const palette = [0, 1, 2, 3, 4].map((id) => {
    if (id === 0) return base;
    const c = linearRgb(TAG_COLORS[id]);
    return [0, 1, 2].map((k) => base[k] + (c[k] - base[k]) * strength);
  });
  for (let t = 0; t < nTris; t++) {
    const c = palette[faceTags ? faceTags[t] : 0] || base;
    for (let k = 0; k < 3; k++) { const o = (t * 3 + k) * 3; out[o] = c[0]; out[o + 1] = c[1]; out[o + 2] = c[2]; }
  }
  if (options.preview && options.preview.length) {
    const pc = linearRgb(PREVIEW_COLOR);
    for (const t of options.preview) {
      if (!(t >= 0 && t < nTris)) continue;
      const tag = faceTags ? faceTags[t] : 0;
      const from = tag ? palette[tag] : base;
      const w = tag ? 0.4 : 0.45;
      for (let k = 0; k < 3; k++) {
        const o = (t * 3 + k) * 3;
        out[o] = from[0] + (pc[0] - from[0]) * w; out[o + 1] = from[1] + (pc[1] - from[1]) * w; out[o + 2] = from[2] + (pc[2] - from[2]) * w;
      }
    }
  }
  color.needsUpdate = true;
  return color;
}

const TOOLS = [
  { id: 'crease', label: 'Crease fill' },
  { id: 'planar', label: 'Planar' },
  { id: 'smooth', label: 'Smooth curve' },
  { id: 'brush', label: 'Brush' },
  { id: 'mating', label: 'Auto mating faces' },
];

function fmtArea(a) {
  if (a >= 100) return Math.round(a).toLocaleString('en-US') + ' mm2';
  return a.toFixed(1) + ' mm2';
}
const fmtN = (n) => n.toLocaleString('en-US');

export function createSelectionUI({ containerEl, getActiveMesh, onTagsChanged, download } = {}) {
  if (!containerEl) throw new Error('containerEl is required');
  const doc = containerEl.ownerDocument;
  if (!doc.getElementById('ss-sel-style')) {
    const st = doc.createElement('style');
    st.id = 'ss-sel-style';
    st.textContent = SELECTION_UI_CSS;
    doc.head.appendChild(st);
  }

  const ui = {
    mode: 'view',
    tool: 'crease',
    creaseAngleDeg: 30,
    planarTolDeg: 3,
    planarDistMm: 0.05,
    smoothConeDeg: 25,
    brushRadiusMm: 3,
    brushCrossSharp: false,
    matingAngleDeg: 50,
    matingMinAreaMm2: 50,
    mirror: false,
    mirrorAxis: 'x',
    activeClass: 1,
    erase: false,
  };
  let mesh = null;
  let meshKey = null;
  let active = null;
  let undoStack = [];
  let preview = null;
  let matingRegions = [];
  const listeners = [];

  containerEl.classList.add('ss-sel');
  containerEl.innerHTML = [
    '<div class="ss-group">',
    '<h2>Surface tagging</h2>',
    '<div class="ss-seg" role="group" aria-label="Mode">',
    '<button type="button" data-mode="view" aria-pressed="true">View / Orbit</button>',
    '<button type="button" data-mode="tag" aria-pressed="false">Tag Faces</button>',
    '</div>',
    '<p class="ss-status" data-el="modeHint">Orbit and select objects as usual.</p>',
    '</div>',
    '<div class="ss-group">',
    '<h2>Selection tool</h2>',
    '<div class="ss-tools" role="group" aria-label="Selection tool">',
    TOOLS.map((t) => '<button type="button" class="ss-chip" data-tool="' + t.id + '" aria-pressed="' + (t.id === 'crease') + '">' + t.label + '</button>').join(''),
    '</div>',
    '<label class="ss-slider" data-for="crease">Crease angle <output data-el="creaseOut">30 deg</output><input type="range" data-in="creaseAngleDeg" min="1" max="90" step="1" value="30"></label>',
    '<label class="ss-slider" data-for="smooth" hidden>Cone angle <output data-el="smoothOut">25 deg</output><input type="range" data-in="smoothConeDeg" min="1" max="90" step="1" value="25"></label>',
    '<label class="ss-slider" data-for="brush" hidden>Brush radius <output data-el="brushOut">3.0 mm</output><input type="range" data-in="brushRadiusMm" min="0.5" max="20" step="0.5" value="3"></label>',
    '<label class="ss-check" data-for="brush" hidden><input type="checkbox" data-in="brushCrossSharp"> Cross sharp edges</label>',
    '<div data-for="mating" hidden>',
    '<label class="ss-slider">Max angle from straight down <output data-el="matingOut">50 deg</output><input type="range" data-in="matingAngleDeg" min="5" max="80" step="1" value="50"></label>',
    '<label class="ss-slider">Smallest region <output data-el="matingAreaOut">50 mm2</output><input type="range" data-in="matingMinAreaMm2" min="5" max="500" step="5" value="50"></label>',
    '<div class="ss-actions" style="margin-top:8px"><button type="button" class="ss-btn" data-act="findMating">Find mating faces</button><button type="button" class="ss-btn" data-act="tagMating" disabled>Tag all as Mating</button></div>',
    '<ul class="ss-regions" data-el="regions"></ul>',
    '</div>',
    '<div class="ss-check"><label class="ss-check" style="margin:0"><input type="checkbox" data-in="mirror"> Mirror selection</label><select data-in="mirrorAxis" aria-label="Mirror axis"><option value="x">across X</option><option value="y">across Y</option><option value="z">across Z</option></select></div>',
    '<p class="ss-status" data-el="mirrorInfo"></p>',
    '</div>',
    '<div class="ss-group">',
    '<h2>Surface class</h2>',
    '<ul class="ss-palette" role="group" aria-label="Surface class">',
    SURFACE_CLASSES.map((c) => '<li><button type="button" data-class="' + c.id + '" aria-pressed="' + (c.id === 1) + '"><span class="ss-swatch" style="background:' + TAG_COLORS[c.id] + '"></span><span class="ss-name">' + c.label + '</span><span class="ss-area" data-area="' + c.id + '">0.0 mm2</span></button></li>').join(''),
    '</ul>',
    '<label class="ss-check"><input type="checkbox" data-in="erase"> Erase (set back to Support OK)</label>',
    '</div>',
    '<div class="ss-group">',
    '<div class="ss-actions">',
    '<button type="button" class="ss-btn" data-act="undo" disabled>Undo</button>',
    '<button type="button" class="ss-btn" data-act="clear">Clear tags</button>',
    '<button type="button" class="ss-btn" data-act="save">Save .supproj</button>',
    '<button type="button" class="ss-btn" data-act="load">Load .supproj</button>',
    '</div>',
    '<input type="file" data-el="file" accept=".supproj,application/json" hidden>',
    '<p class="ss-status" data-el="status">Load a model to tag faces.</p>',
    '</div>',
  ].join('');

  const q = (sel) => containerEl.querySelector(sel);
  const el = (name) => containerEl.querySelector('[data-el="' + name + '"]');
  const on = (target, type, fn) => { target.addEventListener(type, fn); listeners.push(() => target.removeEventListener(type, fn)); };

  function setStatus(text, err = false) { const s = el('status'); s.textContent = text; s.classList.toggle('ss-err', !!err); }

  function syncMesh() {
    const a = getActiveMesh ? getActiveMesh() : null;
    const sameMesh = a && mesh && a.positions === mesh.positions;
    active = a;
    if (!a || !a.positions) { mesh = null; meshKey = null; return null; }
    if (!sameMesh) {
      mesh = new SelectionMesh(a.positions);
      undoStack = [];
      preview = null;
      matingRegions = [];
    }
    meshKey = a.key ?? a.positions;
    return mesh;
  }

  function worldMatrix() { return active && active.matrix ? active.matrix : null; }

  function refreshOverlay() {
    if (active && active.geometry && mesh) applyTagColorsToGeometry(active.geometry, mesh.tags, { preview });
  }

  function refreshStats() {
    const stats = mesh ? mesh.classStats(worldMatrix()) : SURFACE_CLASSES.map((c) => ({ ...c, area_mm2: 0 }));
    for (const s of stats) q('[data-area="' + s.id + '"]').textContent = fmtArea(s.area_mm2);
  }

  function changed(reason, change) {
    refreshStats();
    refreshOverlay();
    q('[data-act="undo"]').disabled = undoStack.length === 0;
    if (onTagsChanged && mesh) onTagsChanged(mesh.tags, { reason, change, stats: mesh.classStats(worldMatrix()), mesh });
  }

  function pushUndo(change) {
    if (!change || !change.indices.length) return false;
    undoStack.push(change);
    if (undoStack.length > 100) undoStack.shift();
    return true;
  }

  function withMirror(tris) {
    if (!ui.mirror || !tris.length) return tris;
    const res = mesh.applyMirrorSelection(tris, ui.mirrorAxis);
    el('mirrorInfo').textContent = res.unmatched ? fmtN(res.unmatched) + ' faces had no mirror match.' : '';
    return res;
  }

  function selectForTool(triangle, point) {
    switch (ui.tool) {
      case 'planar': return mesh.selectPlanarRegion(triangle, ui.planarTolDeg, ui.planarDistMm);
      case 'smooth': return mesh.selectByNormalCluster(triangle, ui.smoothConeDeg);
      case 'brush': {
        const p = point || [mesh.centroids[triangle * 3], mesh.centroids[triangle * 3 + 1], mesh.centroids[triangle * 3 + 2]];
        return mesh.selectInSphere(p, ui.brushRadiusMm, { seedTri: triangle, crossSharpEdges: ui.brushCrossSharp });
      }
      default: return mesh.selectByCreaseAngle(triangle, ui.creaseAngleDeg);
    }
  }

  function applyToSelection(tris, erase, reason) {
    const sel = withMirror(tris);
    preview = null;
    const change = mesh.applyClass(sel, erase ? 0 : ui.activeClass, erase ? 'erase' : 'replace');
    pushUndo(change);
    const label = erase ? 'Support OK' : SURFACE_CLASSES[ui.activeClass].label;
    setStatus(fmtN(sel.length) + ' faces selected, ' + fmtN(change.indices.length) + ' set to ' + label + '.');
    changed(reason, change);
    return sel;
  }

  // Click on the model while tagging. triangle: hit triangle index. point: hit point in mesh coordinates.
  function handlePick({ triangle, point = null, erase = false } = {}) {
    if (!syncMesh()) { setStatus('Load a model to tag faces.', true); return null; }
    if (ui.mode !== 'tag') return null;
    if (!(triangle >= 0 && triangle < mesh.nTris)) return null;
    if (ui.tool === 'mating') {
      const region = matingRegions.find((r) => r.triangles.includes(triangle));
      if (!region) { setStatus('Use Find mating faces, then click a highlighted region to tag it.'); return null; }
      return applyToSelection(region.triangles, erase || ui.erase, 'mating');
    }
    return applyToSelection(selectForTool(triangle, point), erase || ui.erase, ui.tool);
  }

  function handleBrush(sample = {}) { return handlePick(sample); }

  function findMating() {
    if (!syncMesh()) { setStatus('Load a model to tag faces.', true); return []; }
    const t0 = performance.now();
    matingRegions = mesh.detectMatingFaces(ui.matingAngleDeg, ui.matingMinAreaMm2, { matrix: worldMatrix() });
    const all = [];
    for (const r of matingRegions) for (const t of r.triangles) all.push(t);
    preview = Uint32Array.from(all).sort();
    el('regions').innerHTML = matingRegions.map((r, i) => '<li><span>Region ' + (i + 1) + ': ' + fmtArea(r.area_mm2) + ', ' + Math.round(r.angleFromDownDeg) + ' deg from down</span><button type="button" data-region="' + i + '">Tag</button></li>').join('');
    q('[data-act="tagMating"]').disabled = matingRegions.length === 0;
    const ms = Math.round(performance.now() - t0);
    setStatus(matingRegions.length ? 'Found ' + matingRegions.length + ' downward planar ' + (matingRegions.length === 1 ? 'region' : 'regions') + ' in ' + ms + ' ms.' : 'No downward planar regions found. Try a larger angle.');
    refreshOverlay();
    return matingRegions;
  }

  function tagRegions(regions) {
    const all = [];
    for (const r of regions) for (const t of r.triangles) all.push(t);
    const change = mesh.applyClass(all, 3, 'replace');
    pushUndo(change);
    preview = null;
    setStatus(fmtN(change.indices.length) + ' faces set to Mating / Dimple.');
    changed('mating', change);
  }

  function saveProject(extraMeta = {}) {
    if (!syncMesh()) { setStatus('Load a model to save a project.', true); return null; }
    const meta = { ...(active.meta || {}), ...extraMeta };
    delete meta.fileName;
    const objects = Array.isArray(meta.objects) && meta.objects.length
      ? meta.objects.map((o, i) => (i === 0 ? { ...o, triangles: mesh.nTris } : o))
      : [{ name: active.name || 'part', role: 'part', triangles: mesh.nTris }];
    const json = exportSupproj({ ...meta, objects }, [mesh.tags]);
    const name = (extraMeta.fileName || (active.name || 'project').replace(/\.stl$/i, '')) + '.supproj';
    if (download !== false) {
      if (typeof download === 'function') download(json, name);
      else if (typeof Blob !== 'undefined' && typeof URL !== 'undefined' && URL.createObjectURL) {
        const url = URL.createObjectURL(new Blob([json], { type: 'application/json' }));
        const a = doc.createElement('a');
        a.href = url; a.download = name; doc.body.appendChild(a); a.click(); a.remove();
        setTimeout(() => URL.revokeObjectURL(url), 2000);
      }
    }
    setStatus('Saved ' + name + ' (' + (json.length / 1024).toFixed(1) + ' KB).');
    return json;
  }

  function loadProject(jsonOrBytes) {
    if (!syncMesh()) { setStatus('Load the model first, then load its project file.', true); return null; }
    try {
      const proj = importSupproj(jsonOrBytes);
      const tags = proj.faceTags[0];
      if (!tags || tags.length !== mesh.nTris) throw new Error('Project has ' + (tags ? tags.length : 0) + ' faces, model has ' + mesh.nTris);
      const before = mesh.tags.slice();
      const idx = [];
      for (let t = 0; t < mesh.nTris; t++) if (before[t] !== tags[t]) idx.push(t);
      pushUndo({ indices: Uint32Array.from(idx), before: Uint8Array.from(idx, (t) => before[t]) });
      mesh.setTags(tags);
      preview = null;
      setStatus('Project loaded.');
      changed('load', null);
      return proj;
    } catch (e) {
      setStatus('Could not load project: ' + e.message, true);
      return null;
    }
  }

  on(containerEl, 'click', (ev) => {
    const b = ev.target.closest('button');
    if (!b || !containerEl.contains(b)) return;
    if (b.dataset.mode) { setMode(b.dataset.mode); return; }
    if (b.dataset.tool) { setTool(b.dataset.tool); return; }
    if (b.dataset.class != null) { setActiveClass(Number(b.dataset.class)); return; }
    if (b.dataset.region != null) { const r = matingRegions[Number(b.dataset.region)]; if (r && mesh) tagRegions([r]); return; }
    switch (b.dataset.act) {
      case 'findMating': findMating(); break;
      case 'tagMating': if (mesh && matingRegions.length) tagRegions(matingRegions); break;
      case 'undo': undo(); break;
      case 'clear': clearTags(); break;
      case 'save': saveProject(); break;
      case 'load': el('file').click(); break;
    }
  });
  on(containerEl, 'input', (ev) => {
    const k = ev.target.dataset ? ev.target.dataset.in : null;
    if (!k) return;
    if (ev.target.type === 'checkbox') ui[k] = ev.target.checked;
    else if (ev.target.tagName === 'SELECT') ui[k] = ev.target.value;
    else ui[k] = Number(ev.target.value);
    el('creaseOut').textContent = ui.creaseAngleDeg + ' deg';
    el('smoothOut').textContent = ui.smoothConeDeg + ' deg';
    el('brushOut').textContent = ui.brushRadiusMm.toFixed(1) + ' mm';
    el('matingOut').textContent = ui.matingAngleDeg + ' deg';
    el('matingAreaOut').textContent = ui.matingMinAreaMm2 + ' mm2';
    if (k === 'mirror' || k === 'mirrorAxis') {
      if (ui.mirror && syncMesh()) {
        const s = mesh.detectSymmetryPlane(ui.mirrorAxis);
        el('mirrorInfo').textContent = s.symmetric
          ? 'Symmetry plane at ' + ui.mirrorAxis + ' = ' + s.center.toFixed(2) + ' mm.'
          : 'No clear ' + ui.mirrorAxis + ' symmetry found (' + Math.round(s.score * 100) + ' percent match).';
      } else el('mirrorInfo').textContent = '';
    }
  });
  on(el('file'), 'change', async (ev) => {
    const f = ev.target.files && ev.target.files[0];
    if (!f) return;
    loadProject(new Uint8Array(await f.arrayBuffer()));
    ev.target.value = '';
  });

  function setMode(mode) {
    ui.mode = mode === 'tag' ? 'tag' : 'view';
    for (const b of containerEl.querySelectorAll('[data-mode]')) b.setAttribute('aria-pressed', String(b.dataset.mode === ui.mode));
    el('modeHint').textContent = ui.mode === 'tag' ? 'Click or drag on the model to tag faces.' : 'Orbit and select objects as usual.';
    if (ui.mode === 'view' && preview) { preview = null; refreshOverlay(); }
  }
  function setTool(tool) {
    if (!TOOLS.some((t) => t.id === tool)) return;
    ui.tool = tool;
    for (const b of containerEl.querySelectorAll('[data-tool]')) b.setAttribute('aria-pressed', String(b.dataset.tool === tool));
    for (const g of containerEl.querySelectorAll('[data-for]')) g.hidden = g.dataset.for !== tool;
  }
  function setActiveClass(id) {
    ui.activeClass = id;
    for (const b of containerEl.querySelectorAll('[data-class]')) b.setAttribute('aria-pressed', String(Number(b.dataset.class) === id));
  }
  function undo() {
    if (!syncMesh() || !undoStack.length) return false;
    const change = undoStack.pop();
    mesh.restoreChange(change);
    preview = null;
    setStatus('Undid the last tag change.');
    changed('undo', change);
    return true;
  }
  function clearTags() {
    if (!syncMesh()) return;
    const change = mesh.clearTags();
    pushUndo(change);
    preview = null;
    setStatus(change.indices.length ? 'Cleared all tags.' : 'No tags to clear.');
    changed('clear', change);
  }

  setTool('crease');

  return {
    ui,
    refresh() {
      syncMesh(); refreshStats(); refreshOverlay();
      q('[data-act="undo"]').disabled = undoStack.length === 0;
      if (mesh) setStatus(fmtN(mesh.nTris) + ' faces ready to tag.');
      return mesh;
    },
    get mesh() { return mesh; },
    get tags() { return mesh ? mesh.tags : null; },
    isTagging: () => ui.mode === 'tag',
    setMode, setTool, setActiveClass,
    handlePick, handleBrush,
    findMating,
    tagMatingRegions: () => { if (mesh && matingRegions.length) tagRegions(matingRegions); },
    get matingRegions() { return matingRegions; },
    undo, clearTags,
    saveProject, loadProject,
    applyOverlay: () => { syncMesh(); refreshOverlay(); },
    // Optional: wire pointer events on the viewport canvas. pickFromEvent(event) returns
    // { triangle, point } or null (triangle: hit face index, point: hit point in mesh coordinates).
    attachViewport(canvas, pickFromEvent) {
      let stroking = false;
      const down = (ev) => {
        if (ui.mode !== 'tag') return;
        const hit = pickFromEvent(ev);
        if (!hit) return;
        stroking = ui.tool === 'brush';
        handlePick({ triangle: hit.triangle, point: hit.point, erase: ev.altKey || ev.button === 2 });
      };
      const move = (ev) => {
        if (!stroking || ui.mode !== 'tag' || !(ev.buttons & 1)) return;
        const hit = pickFromEvent(ev);
        if (hit) handleBrush({ triangle: hit.triangle, point: hit.point, erase: ev.altKey });
      };
      const up = () => { stroking = false; };
      canvas.addEventListener('pointerdown', down);
      canvas.addEventListener('pointermove', move);
      canvas.addEventListener('pointerup', up);
      canvas.addEventListener('pointercancel', up);
      const detach = () => { canvas.removeEventListener('pointerdown', down); canvas.removeEventListener('pointermove', move); canvas.removeEventListener('pointerup', up); canvas.removeEventListener('pointercancel', up); };
      listeners.push(detach);
      return detach;
    },
    destroy() { for (const off of listeners) off(); containerEl.innerHTML = ''; },
  };
}
