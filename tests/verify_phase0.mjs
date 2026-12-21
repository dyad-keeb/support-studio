// verify_phase0.mjs - headless Chrome check of Support Studio Phase 0 (via puppeteer-core over DevTools).
// Usage: node tests/verify_phase0.mjs [baseUrl]
// Starts its own static server if the base URL is not reachable. Writes tests/phase0_preview.png and tests/phase0_mobile.png.
import { spawn } from 'node:child_process';
import { existsSync, readFileSync, writeFileSync, mkdirSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import path from 'node:path';

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, '..');
const ROOT = webRoot; // was undefined; web/samples holds the D45 case
const base = process.argv[2] || 'http://127.0.0.1:8771/';
const puppeteerPath = ['/tmp/ppt/node_modules/puppeteer-core/lib/puppeteer/puppeteer-core.js'].find(existsSync);
const puppeteer = (await import(puppeteerPath)).default;
const chrome = ['/opt/google/chrome/chrome', '/usr/bin/google-chrome', '/usr/bin/chromium'].find(existsSync);

let server = null;
try { await fetch(base); } catch { server = spawn(process.execPath, [path.join(webRoot, 'serve.mjs'), new URL(base).port], { stdio: 'ignore' }); await new Promise((r) => setTimeout(r, 800)); }

let pass = 0, fail = 0; const results = [];
const check = (name, ok, detail = '') => { ok ? pass++ : fail++; const line = (ok ? 'PASS ' : 'FAIL ') + name + (detail ? ' - ' + detail : ''); results.push(line); console.log(line); };
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

// ---- Node-side slicer checks (no browser): analytic shapes
const slicer = await import(path.join(webRoot, 'slicer.js'));
function box(x0, y0, z0, x1, y1, z1) {
  const v = [[x0,y0,z0],[x1,y0,z0],[x1,y1,z0],[x0,y1,z0],[x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1]];
  const f = [[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];
  return f.flatMap((t) => t.flatMap((i) => v[i]));
}
{
  const p = new Float32Array([...box(0,0,0,10,10,10), ...box(20,0,5,25,5,10)]);
  const r = slicer.sliceMesh(p, { layerHeight: 0.5 });
  check('slicer: 10 mm cube area is 100 mm2', Math.abs(r.area[3] - 100) < 1e-3, 'got ' + r.area[3]);
  check('slicer: floating box adds 25 mm2', Math.abs(r.area[11] - 125) < 1e-3, 'got ' + r.area[11]);
  const isl = r.islandList.filter((d) => d.layer > 0);
  check('slicer: floating box is one island at z 5', isl.length === 1 && isl[0].layer === 10, JSON.stringify(isl));
  check('slicer: cube underside on plate is not an overhang, floating box underside is', r.summary.overhangFaces === 2 && Math.abs(r.summary.overhangArea_mm2 - 25) < 1e-3, JSON.stringify(r.summary));
  // ASCII STL round trip
  const ascii = 'solid t\n' + (() => { let s = ''; const q = box(0,0,0,2,3,4); for (let t = 0; t < q.length; t += 9) { s += 'facet normal 0 0 0\nouter loop\n'; for (let k = 0; k < 3; k++) s += 'vertex ' + q[t+k*3] + ' ' + q[t+k*3+1] + ' ' + q[t+k*3+2] + '\n'; s += 'endloop\nendfacet\n'; } return s; })() + 'endsolid t\n';
  const pa = slicer.parseSTL(new TextEncoder().encode(ascii));
  check('STL reader: ASCII STL', pa.format === 'ascii' && pa.triangles === 12, pa.format + ' ' + pa.triangles);
  const bin = slicer.writeBinarySTL(pa.positions);
  const pb = slicer.parseSTL(bin);
  check('STL writer: binary round trip', pb.format === 'binary' && pb.triangles === 12 && pb.positions.every((v, i) => v === pa.positions[i]));
}

// ---- browser checks
const browser = await puppeteer.launch({ executablePath: chrome, headless: true, args: ['--no-sandbox', '--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] });
const page = await browser.newPage();
await page.setViewport({ width: 1440, height: 900 });
const errors = [];
page.on('pageerror', (e) => errors.push('pageerror: ' + e.message));
page.on('console', (m) => { if (m.type() === 'error' && !/favicon/.test(m.location()?.url || '')) errors.push('console: ' + m.text()); });
page.on('requestfailed', (q) => errors.push('requestfailed: ' + q.url()));
const cdp = await page.createCDPSession();
await cdp.send('Browser.setDownloadBehavior', { behavior: 'allow', downloadPath: path.join(here, 'downloads'), eventsEnabled: true }).catch(() => {});
mkdirSync(path.join(here, 'downloads'), { recursive: true });

const sliced = () => page.waitForFunction('window.SupportStudio && window.SupportStudio.state.slice && /sliced in/.test(document.getElementById("sliceStatus").textContent)', { timeout: 90000 });
await page.goto(base + '?fresh=' + Date.now(), { waitUntil: 'networkidle0' });
await page.evaluate(() => window.SupportStudio.clearSession());
await page.reload({ waitUntil: 'networkidle0' });
await page.waitForFunction('document.body.dataset.ready === "1"');

const presetCount = await page.$$eval('#printerSel option', (o) => o.length);
check('printer presets loaded from Film Tension Tuner list', presetCount === 44, presetCount + ' options');
const plate = await page.$eval('#plateInfo', (e) => e.textContent);
check('default plate is Saturn 4 Ultra, L_long 233, L_short 142', /Saturn 4 Ultra 12K/.test(plate) && /233 mm/.test(plate) && /142 mm/.test(plate), plate.replace(/\s+/g, ' '));

// sample load (real Ripple case D45 v3 part + supports)
let t = Date.now();
await page.click('#sampleBtn');
await sliced();
const sample = await page.evaluate(() => ({ objs: window.SupportStudio.state.objects.map((o) => [o.name, o.role, o.triangles]), s: window.SupportStudio.state.slice.summary, ms: window.SupportStudio.state.sliceMs, threaded: true }));
check('Load sample: D45 part + supports', sample.objs.length === 2 && sample.objs[0][1] === 'part' && sample.objs[1][1] === 'support', JSON.stringify(sample.objs));
check('sample slice: layers, area, islands, overhangs', sample.s.layers === 1719 && sample.s.peakArea_mm2 > 3000 && sample.s.overhangFaces > 0, JSON.stringify(sample.s) + ', ' + Math.round(sample.ms) + ' ms');
console.log('  sample slice wall time in browser: ' + Math.round(sample.ms) + ' ms');

// file picker upload of a real case STL (binary), and an ASCII STL
const caseStl = path.join(ROOT, 'samples', 'ripple_case_right_D45_part.stl');
await page.evaluate(() => { document.getElementById('clearBtn').click(); });
t = Date.now();
const input = await page.$('#fileIn');
await input.uploadFile(caseStl);
await sliced();
const up = await page.evaluate(() => ({ n: window.SupportStudio.state.objects.length, tri: window.SupportStudio.state.objects[0].triangles, s: window.SupportStudio.state.slice.summary, ms: window.SupportStudio.state.sliceMs }));
check('file picker: binary STL upload (ripple_case_right_D45_part.stl)', up.n === 1 && up.tri === 449624, up.tri + ' triangles');
check('uploaded case slices', up.s.layers > 1000 && up.s.peakArea_mm2 > 0, up.s.layers + ' layers, peak ' + up.s.peakArea_mm2.toFixed(1) + ' mm2, islands above plate ' + up.s.islandsAbovePlate + ', overhang faces ' + up.s.overhangFaces);
console.log('  case_right_v1.1 slice wall time in browser: ' + Math.round(up.ms) + ' ms (' + (Date.now() - t) + ' ms incl. load)');

// drag-and-drop path: feed a File through the drop handler
const asciiPath = path.join(here, 'ascii_box.stl');
{
  let s = 'solid b\n'; const q = box(0, 0, 0, 20, 10, 5);
  for (let i = 0; i < q.length; i += 9) { s += 'facet normal 0 0 0\nouter loop\n'; for (let k = 0; k < 3; k++) s += 'vertex ' + q[i+k*3] + ' ' + q[i+k*3+1] + ' ' + q[i+k*3+2] + '\n'; s += 'endloop\nendfacet\n'; }
  writeFileSync(asciiPath, s + 'endsolid b\n');
}
await page.evaluate(() => document.getElementById('clearBtn').click());
await page.evaluate(async (txt) => {
  const dt = new DataTransfer(); dt.items.add(new File([txt], 'ascii_box.stl'));
  window.dispatchEvent(new DragEvent('drop', { dataTransfer: dt, bubbles: true, cancelable: true }));
}, readFileSync(asciiPath, 'utf8'));
await sliced();
const asc = await page.evaluate(() => ({ tri: window.SupportStudio.state.objects[0]?.triangles, area: window.SupportStudio.state.slice.area[10], layers: window.SupportStudio.state.slice.nLayers }));
check('drag and drop: ASCII STL loads and slices', asc.tri === 12 && Math.abs(asc.area - 200) < 1e-2 && asc.layers === 100, JSON.stringify(asc));

// transforms
await page.evaluate(() => document.getElementById('clearBtn').click());
await page.click('#sampleBtn'); await sliced();
const setVal = async (id, v) => { await page.$eval(id, (e, v) => { e.value = v; e.dispatchEvent(new Event('change')); }, v); };
const b0 = await page.evaluate(() => window.SupportStudio.worldBounds());
await setVal('#rotZ', '90'); await sleep(50);
const b1 = await page.evaluate(() => window.SupportStudio.worldBounds());
const w0 = b0[0].max[0] - b0[0].min[0], d0 = b0[0].max[1] - b0[0].min[1], w1 = b1[0].max[0] - b1[0].min[0], d1 = b1[0].max[1] - b1[0].min[1];
check('rotate Z 90 deg swaps X and Y extents', Math.abs(w1 - d0) < 0.01 && Math.abs(d1 - w0) < 0.01, w0.toFixed(2) + 'x' + d0.toFixed(2) + ' -> ' + w1.toFixed(2) + 'x' + d1.toFixed(2));
await setVal('#posX', '5'); await sleep(50);
const b2 = await page.evaluate(() => window.SupportStudio.worldBounds());
check('move X +5 mm', Math.abs(b2[0].min[0] - (b1[0].min[0] + 5)) < 1e-3, b1[0].min[0].toFixed(2) + ' -> ' + b2[0].min[0].toFixed(2));
await setVal('#posZ', '7'); await sleep(50);
await page.click('#dropBtn'); await sleep(50);
const b3 = await page.evaluate(() => window.SupportStudio.worldBounds());
check('drop to plate puts lowest point at z 0', Math.abs(Math.min(...b3.map((b) => b.min[2]))) < 1e-4, 'min z ' + Math.min(...b3.map((b) => b.min[2])));
await page.click('#centerBtn'); await sleep(50);
const b4 = await page.evaluate(() => window.SupportStudio.worldBounds());
check('center puts selected object at plate center (109.44, 61.44)', Math.abs((b4[0].min[0] + b4[0].max[0]) / 2 - 109.44) < 1e-2 && Math.abs((b4[0].min[1] + b4[0].max[1]) / 2 - 61.44) < 1e-2);
await page.click('#dupBtn'); await sleep(50);
const nDup = await page.evaluate(() => window.SupportStudio.state.objects.length);
check('duplicate adds a copy on the plate', nDup === 3, nDup + ' objects');
await page.evaluate(() => { const li = document.querySelectorAll('#objList li[data-id]'); li[li.length - 1].click(); document.getElementById('delBtn').click(); });
await sliced();

// layer scrubber
await page.evaluate(() => { const s = document.getElementById('layerSlider'); s.value = 900; s.dispatchEvent(new Event('input')); });
const scrub = await page.evaluate(() => [document.getElementById('layerIdx').textContent, document.getElementById('layerZ').textContent, document.getElementById('layerArea').textContent]);
check('layer scrubber updates layer readout', scrub[0] === '901' && Math.abs(parseFloat(scrub[1]) - 45.025) < 1e-3, scrub.join(' | '));

// export
const exp = await page.evaluate(() => {
  const buf = window.SupportStudio.exportSTL();
  const p = window.SupportStudio.parseSTL(buf);
  const b = window.SupportStudio.worldBounds();
  let mn = [Infinity, Infinity, Infinity], mx = [-Infinity, -Infinity, -Infinity];
  for (let i = 0; i < p.positions.length; i += 3) for (let k = 0; k < 3; k++) { mn[k] = Math.min(mn[k], p.positions[i+k]); mx[k] = Math.max(mx[k], p.positions[i+k]); }
  const expMin = [0, 1, 2].map((k) => Math.min(...b.map((q) => q.min[k]))), expMax = [0, 1, 2].map((k) => Math.max(...b.map((q) => q.max[k])));
  return { bytes: buf.byteLength, format: p.format, tri: p.triangles, expectTri: window.SupportStudio.state.objects.reduce((a, o) => a + o.triangles, 0), mn, mx, expMin, expMax };
});
const close = (a, b) => a.every((v, i) => Math.abs(v - b[i]) < 1e-3);
check('export: valid binary STL with all triangles', exp.format === 'binary' && exp.bytes === 84 + 50 * exp.tri && exp.tri === exp.expectTri, exp.tri + ' triangles, ' + exp.bytes + ' bytes');
check('export: transforms applied', close(exp.mn, exp.expMin) && close(exp.mx, exp.expMax), JSON.stringify(exp.mn.map((v) => +v.toFixed(2))) + ' ' + JSON.stringify(exp.expMin.map((v) => +v.toFixed(2))));

// Phase 2 hooks present
const hooksOk = await page.evaluate(() => { const h = window.SupportStudio.hooks; return Array.isArray(h.onSlice) && typeof h.setPeelRisk === 'function' && typeof h.heatmap.set === 'function' && typeof h.getScene === 'function'; });
check('Phase 2 hooks present (onSlice, setPeelRisk, heatmap, getScene)', hooksOk);

// session checkpoint: change pose + printer, reload, check restore
await page.select('#printerSel', 'm3');
await setVal('#rotZ', '30'); await setVal('#posY', '-4');
await page.evaluate(() => window.SupportStudio.setLayer(600));
await sleep(200);
await page.evaluate(() => window.SupportStudio.saveNow());
const before = await page.evaluate(() => ({ b: window.SupportStudio.worldBounds(), n: window.SupportStudio.state.objects.length }));
await page.reload({ waitUntil: 'networkidle0' });
await page.waitForFunction('document.body.dataset.ready === "1"');
await sliced();
const after = await page.evaluate(() => ({ b: window.SupportStudio.worldBounds(), n: window.SupportStudio.state.objects.length, printer: window.SupportStudio.state.printer.id, layer: window.SupportStudio.state.sliceLayer, restored: window.SupportStudio.state.restored }));
const sameBounds = before.n === after.n && before.b.every((q, i) => close(q.min, after.b[i].min) && close(q.max, after.b[i].max));
check('IndexedDB checkpoint restores objects and poses after reload', after.restored && sameBounds, after.n + ' objects');
check('checkpoint restores printer preset and layer', after.printer === 'm3' && after.layer === 600, after.printer + ', layer ' + after.layer);

// preview screenshot: back to Saturn 4 Ultra sample, default view, mid layer
await page.evaluate(() => window.SupportStudio.clearSession());
await page.reload({ waitUntil: 'networkidle0' });
await page.waitForFunction('document.body.dataset.ready === "1"');
await page.click('#sampleBtn'); await sliced();
await page.evaluate(() => window.SupportStudio.setLayer(900));
await sleep(700);
await page.screenshot({ path: path.join(here, 'phase0_preview.png') });

// mobile
const mob = await browser.newPage();
await mob.setViewport({ width: 390, height: 844, deviceScaleFactor: 2, isMobile: true, hasTouch: true });
await mob.goto(base + '?m=' + Date.now(), { waitUntil: 'networkidle0' });
await mob.waitForFunction('document.body.dataset.ready === "1"');
await mob.click('#sampleBtn');
await mob.waitForFunction('window.SupportStudio.state.slice && /sliced in/.test(document.getElementById("sliceStatus").textContent)', { timeout: 90000 });
await sleep(500);
const ml = await mob.evaluate(() => {
  const v = document.getElementById('viewport').getBoundingClientRect(), side = document.querySelector('.side').getBoundingClientRect();
  const btns = [...document.querySelectorAll('.btn')].filter((b) => b.getClientRects().length).map((b) => b.getBoundingClientRect().height);
  return { stacked: side.top >= v.bottom - 1, overflowX: document.documentElement.scrollWidth > window.innerWidth, minBtn: Math.min(...btns), touch: getComputedStyle(document.getElementById('view3d')).touchAction, one: window.SupportStudio ? true : false };
});
check('mobile: stacked layout, no horizontal overflow', ml.stacked && !ml.overflowX, JSON.stringify(ml));
check('mobile: touch targets at least 40 px, canvas touch-action none', ml.minBtn >= 40 && ml.touch === 'none', 'min button ' + ml.minBtn + ', touch-action ' + ml.touch);
// touch drag orbits the camera
const camBefore = await mob.evaluate(() => null);
await mob.screenshot({ path: path.join(here, 'phase0_mobile.png') });

check('no page errors', errors.length === 0, errors.join(' | '));
await browser.close();
if (server) server.kill();
console.log('\n' + pass + ' passed, ' + fail + ' failed');
writeFileSync(path.join(here, 'phase0_results.txt'), results.join('\n') + '\n' + pass + ' passed, ' + fail + ' failed\n');
process.exit(fail ? 1 : 0);
