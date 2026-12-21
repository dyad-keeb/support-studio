// verify_peel_ui.mjs - checks the Phase 2 peel worker pipeline and peel UI module.
// Usage: node tests/verify_peel_ui.mjs
// Node checks: worker pipeline on the D45 sample, Film Tension Tuner JSON parsing, timeline data,
// margin color mapping. Browser checks: loads a temporary harness page (tests/_peel_ui_harness.html,
// removed afterwards) in headless Chrome, runs the sim in a real module Web Worker, clicks the
// timeline, toggles the heatmap, and saves tests/peel_ui_preview.png and tests/peel_ui_mobile.png.
import { spawn } from 'node:child_process';
import { existsSync, readFileSync, writeFileSync, unlinkSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import path from 'node:path';

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, '..');
let pass = 0, fail = 0;
const results = [];
const check = (name, ok, detail = '') => {
  ok ? pass++ : fail++;
  const line = (ok ? 'PASS ' : 'FAIL ') + name + (detail ? ' - ' + detail : '');
  results.push(line);
  console.log(line);
};
const ab = (p) => { const b = readFileSync(p); return b.buffer.slice(b.byteOffset, b.byteOffset + b.byteLength); };

// ------------------------------------------------------------ Node: worker pipeline
const W = await import(path.join(webRoot, 'peel_worker.js'));
const UI = await import(path.join(webRoot, 'peel_ui.js'));
const E = await import(path.join(webRoot, 'engine/index.js'));

check('peel_worker.js imports in Node without attaching a worker listener', typeof W.runPeelJob === 'function');

const partBuf = ab(path.join(webRoot, 'samples/ripple_case_right_D45_part.stl'));
const supBuf = ab(path.join(webRoot, 'samples/ripple_case_right_D45_supports.stl'));
const aged = W.runPeelJob({ part: partBuf, supports: supBuf, vat: E.AGED_S4U_113K_VAT, resin: {} });
console.log('  D45 sample, aged 113k film:', aged.verdict, 'risk', aged.riskScore, 'minMargin', aged.minMargin + 'x', aged.dominantFailureMode, '@ z', aged.worstLayerZMm, 'mm, engine', aged.runtimeMs, 'ms, total', aged.totalMs, 'ms,', aged.contacts.count, 'contacts, arch', aged.architecture.kind);
check('sample D45 reproduces the Phase 2 calibration verdict (STOP)', aged.verdict === 'STOP', aged.verdict);
check('sample D45 min margin matches calibration (0.885x)', Math.abs(aged.minMargin - 0.885) < 0.01, String(aged.minMargin));
check('sample D45 dominant mode rim_peel_snap at z 64 mm', aged.dominantFailureMode === 'rim_peel_snap' && aged.worstLayerZMm === 64, aged.dominantFailureMode + ' @ ' + aged.worstLayerZMm);
check('result has timeline, contact envelopes, worst-layer membrane grid',
  aged.timeline.length === 18 && aged.contacts.margin instanceof Float32Array && aged.contacts.longMm instanceof Float32Array &&
  aged.worstLayerField && aged.worstLayerField.nodalPeakForce instanceof Float32Array,
  aged.timeline.length + ' timeline rows, ' + aged.contacts.count + ' contacts, grid ' + (aged.worstLayerField ? aged.worstLayerField.nLong + 'x' + aged.worstLayerField.nShort : 'none'));

const partPos = E.parseBinarySTL(partBuf).verts, supPos = E.parseBinarySTL(supBuf).verts;
const tri = W.runPeelJob({ part: partPos, supports: supPos, vat: E.AGED_S4U_113K_VAT });
check('triangle array input matches STL buffer input', tri.verdict === aged.verdict && tri.minMargin === aged.minMargin && tri.contacts.count === aged.contacts.count);

const ident = W.runPeelJob({ part: partBuf, supports: supBuf, pose: [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1], vat: E.AGED_S4U_113K_VAT });
check('identity pose matrix leaves the result unchanged', ident.minMargin === aged.minMargin && ident.worstLayerZMm === aged.worstLayerZMm);
const moved = W.runPeelJob({ part: partBuf, supports: supBuf, pose: { rotDeg: [0, 0, 0], offsetMm: [-40, -20, 0] }, vat: E.AGED_S4U_113K_VAT });
check('pose offset moves the part and changes the peel result', moved.input.partBounds.longMin < aged.input.partBounds.longMin - 39 && moved.minMargin !== aged.minMargin,
  'minMargin ' + aged.minMargin + ' -> ' + moved.minMargin + ', worst z ' + moved.worstLayerZMm);

const nominal = W.runPeelJob({ part: partBuf, supports: supBuf, vat: { ...E.AGED_S4U_113K_VAT, T_short_N_per_mm: 0.52, alpha: 0.75, T_long_N_per_mm: undefined } });
console.log('  D45 sample, nominal film:', nominal.verdict, 'minMargin', nominal.minMargin + 'x', nominal.dominantFailureMode, '@ z', nominal.worstLayerZMm, 'mm');
check('nominal tension preset runs and returns a verdict', ['PASS', 'WARN', 'STOP'].includes(nominal.verdict));

const bleed = W.runPeelJob({ part: partBuf, supports: supBuf, vat: E.AGED_S4U_113K_VAT, resin: { lateralBleedMm: 0.05 } });
check('lateral bleed input is accepted and passed through', bleed.resin.lateralBleedMm === 0.05 && Number.isFinite(bleed.minMargin), 'minMargin ' + bleed.minMargin);

let threw = false;
try { W.runPeelJob({ supports: supBuf }); } catch (e) { threw = /part/i.test(e.message); }
check('missing part gives a clear error', threw);

// ------------------------------------------------------------ Node: Film Tension Tuner JSON
const entry = {
  schema: 'film-tension-community/1', id: 'example-entry', printer_id: 's4u', vat_type: 'tilting',
  L_long_mm: 233, L_short_mm: 142, T_long_N_per_mm: 0.4937, T_short_N_per_mm: 0.4215, alpha: 1.1712, film_cycles: 113000,
};
const p1 = UI.parseFilmTensionTunerJSON(JSON.stringify(entry, null, 2));
check('parses Film Tension Tuner Copy data entry', Math.abs(p1.T_short_N_per_mm - 0.4215) < 1e-9 && Math.abs(p1.alpha - 1.1712) < 1e-9, JSON.stringify(p1));
const p2 = UI.parseFilmTensionTunerJSON(JSON.stringify({ T_short_N_per_mm: 0.5, T_long_N_per_mm: 0.4 }));
check('derives alpha from T_long / T_short when alpha is missing', Math.abs(p2.alpha - 0.8) < 1e-9, String(p2.alpha));
const p3 = UI.parseFilmTensionTunerJSON(JSON.stringify({ T_short: 0.52, alpha: 0.75 }));
check('accepts short keys T_short and alpha', p3.T_short_N_per_mm === 0.52 && p3.alpha === 0.75);
const p4 = UI.parseFilmTensionTunerJSON(JSON.stringify({ entries: [{ ...entry, T_short_N_per_mm: 0.3, submitted_at: '2026-12-01' }, { ...entry, submitted_at: '2026-12-21' }] }));
check('dataset with entries picks the most recent entry', Math.abs(p4.T_short_N_per_mm - 0.4215) < 1e-9);
let bad = 0;
for (const s of ['', 'not json', '{}', '{"foo": 1}']) { try { UI.parseFilmTensionTunerJSON(s); } catch { bad++; } }
check('rejects empty, invalid, and tension-free JSON', bad === 4, bad + ' of 4 rejected');

// ------------------------------------------------------------ Node: timeline + colors
const series = UI.buildTimelineData(aged);
check('timeline data has one point per sampled layer', series.z.length === aged.timeline.length && series.risk.length === series.z.length && series.margin.length === series.z.length);
check('timeline worst index is the minimum-margin layer', series.z[series.worstIndex] === aged.worstLayerZMm, 'z ' + series.z[series.worstIndex]);
check('margin color mapping: green >= 3.0x, amber 1.0-3.0x, red < 1.0x',
  UI.marginColor(3.0) === UI.MARGIN_COLORS.pass && UI.marginColor(4.2) === UI.MARGIN_COLORS.pass &&
  UI.marginColor(2.99) === UI.MARGIN_COLORS.warn && UI.marginColor(1.0) === UI.MARGIN_COLORS.warn &&
  UI.marginColor(0.99) === UI.MARGIN_COLORS.stop && UI.marginColor(0) === UI.MARGIN_COLORS.stop,
  [UI.marginColor(3), UI.marginColor(1.5), UI.marginColor(0.5)].join(' '));
const fakeSlice = { nLayers: 1719, zBase: 0, layerHeight: 0.05 };
const rpl = UI.riskPerSliceLayer(aged, fakeSlice);
check('risk mapped onto slice layers is 0..1', rpl instanceof Float32Array && rpl.length === 1719 && rpl.every((v) => v >= 0 && v <= 1));
const cols = UI.supportHeatmapColors(supPos, aged.contacts);
check('support heatmap vertex colors are rgb in 0..1', cols.length === supPos.length && cols.every((v) => v >= 0 && v <= 1));
const overlay = UI.buildHeatmapOverlay(aged);
const names = overlay.children.map((c) => c.name);
check('overlay group has contact markers and worst-layer band', names.some((n) => n.startsWith('peelContacts_')) && names.includes('peelWorstLayerBand'), names.join(', '));
UI.disposeObject3D(overlay);
// ------------------------------------------------------------ Browser harness (tests/_peel_ui_harness.html)
const puppeteerPath = ['/tmp/ppt/node_modules/puppeteer-core/lib/puppeteer/puppeteer-core.js'].find(existsSync);
const chrome = ['/opt/google/chrome/chrome', '/usr/bin/google-chrome', '/usr/bin/chromium'].find(existsSync);
if (puppeteerPath && chrome) {
  const port = 8793;
  const base = 'http://127.0.0.1:' + port + '/tests/';
  const server = spawn(process.execPath, [path.join(webRoot, 'serve.mjs'), String(port)], { stdio: 'ignore' });
  await new Promise((r) => setTimeout(r, 800));
  const puppeteer = (await import(puppeteerPath)).default;
  const browser = await puppeteer.launch({ executablePath: chrome, headless: 'new', args: ['--no-sandbox', '--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  try {
    const page = await browser.newPage();
    const errors = [];
    page.on('pageerror', (e) => errors.push(String(e)));
    page.on('console', (m) => { if (m.type() === 'error' && !/favicon/.test((m.location() && m.location().url) || '')) errors.push(m.text()); });
    await page.setViewport({ width: 1280, height: 860 });
    await page.goto(base + '_peel_ui_harness.html', { waitUntil: 'networkidle0' });
    await page.waitForFunction('window.harnessReady === true', { timeout: 20000 });

    const ui = await page.evaluate(() => ({
      buttons: [...document.querySelectorAll('.peelui button')].map((b) => b.textContent),
      labels: [...document.querySelectorAll('.peelui label')].map((l) => l.childNodes[0].textContent.trim()),
    }));
    check('panel renders tension presets, inputs, paste button, run button',
      ui.buttons.includes('Nominal 0.52 / 0.75') && ui.buttons.includes('Aged 113k 0.42 / 1.17') && ui.buttons.includes('Paste Film Tension Tuner JSON') && ui.buttons.includes('Run peel sim') &&
      ['T_short (N/mm)', 'alpha (T_long / T_short)', 'Normal exposure (s)', 'Green modulus (MPa)', 'Tip tear strength (MPa)', 'Lateral bleed (mm)'].every((l) => ui.labels.includes(l)),
      ui.labels.join(' | '));

    const t0 = Date.now();
    await page.evaluate(() => window.peel.run());
    const wall = Date.now() - t0;
    const res = await page.evaluate(() => {
      const r = window.peel.result;
      const ov = window.harness.scene.getObjectByName('peelHeatmapOverlay');
      return r && { verdict: r.verdict, minMargin: r.minMargin, totalMs: r.totalMs,
        badge: document.querySelector('.peelui .badge').textContent, dd: [...document.querySelectorAll('.peelui dd')].map((d) => d.textContent),
        overlay: ov ? ov.children.map((c) => c.name) : null,
        peelRisk: window.harness.peelRisk.length };
    });
    check('Run peel sim in the browser module worker matches Node', res && res.verdict === aged.verdict && res.minMargin === aged.minMargin, res ? res.verdict + ' ' + res.minMargin + 'x, ' + res.totalMs + ' ms worker total, ' + wall + ' ms wall' : 'no result');
    check('verdict readout shows verdict, min margin, mode, worst Z, runtime', res && res.badge === 'STOP' && /x$/.test(res.dd[0]) && res.dd[1] === 'Rim peel snap' && /mm$/.test(res.dd[2]) && /ms$/.test(res.dd[4]), res ? res.dd.join(' | ') : '');
    check('heatmap overlay added to the scene', res && res.overlay && res.overlay.includes('peelWorstLayerBand'), res && res.overlay ? res.overlay.join(', ') : 'none');
    check('hooks.setPeelRisk called with per-layer risk', res && res.peelRisk === 1);

    const box = await (await page.$('.peeltimeline canvas')).boundingBox();
    await page.mouse.click(box.x + box.width * 0.55, box.y + box.height * 0.5);
    await page.mouse.move(box.x + box.width * 0.55, box.y + box.height * 0.5);
    await page.mouse.down();
    await page.mouse.move(box.x + box.width * 0.3, box.y + box.height * 0.5, { steps: 5 });
    await page.mouse.up();
    const sel = await page.evaluate(() => window.harness.selected);
    check('timeline click and drag call onSelectZ with sampled Z heights', sel.length >= 2 && sel.every((z) => aged.timeline.some((t) => t.zMm === z)), JSON.stringify(sel));

    const pasted = await page.evaluate(() => {
      window.peel.applyFilmTensionTunerJSON(JSON.stringify({ T_short_N_per_mm: 0.52, alpha: 0.75 }));
      const ins = [...document.querySelectorAll('.peelui input[type=number]')].map((i) => i.value);
      const pressed = [...document.querySelectorAll('.peelui .seg button')].map((b) => b.textContent + ':' + b.getAttribute('aria-pressed'));
      return { ins, pressed };
    });
    check('pasted Film Tension Tuner JSON fills T_short and alpha and selects the matching preset', pasted.ins[0] === '0.52' && pasted.ins[1] === '0.75' && pasted.pressed[0].endsWith('true'), pasted.pressed.join(' '));

    await page.evaluate(() => window.peel.run());
    const nom = await page.evaluate(() => ({ v: window.peel.result.verdict, m: window.peel.result.minMargin }));
    check('rerun with nominal tension matches Node', nom.v === nominal.verdict && nom.m === nominal.minMargin, nom.v + ' ' + nom.m + 'x');

    await page.evaluate(() => { document.querySelector('.peelui .seg button[data-preset=aged113k]').click(); return window.peel.run(); });
    await page.evaluate(() => window.peel.setActiveZ(64));
    await page.evaluate(() => window.harness.render());
    await page.screenshot({ path: path.join(here, 'peel_ui_preview.png') });

    await page.evaluate(() => window.peel.updateHeatmapOverlay(window.peel.result, false));
    const hidden = await page.evaluate(() => !window.harness.scene.getObjectByName('peelHeatmapOverlay'));
    await page.evaluate(() => window.peel.updateHeatmapOverlay(window.peel.result, true));
    const shown = await page.evaluate(() => Boolean(window.harness.scene.getObjectByName('peelHeatmapOverlay')));
    check('heatmap toggle hides and restores the overlay', hidden && shown);
    await page.evaluate(() => window.peel.dispose());
    const gone = await page.evaluate(() => !window.harness.scene.getObjectByName('peelHeatmapOverlay') && !document.querySelector('.peelui'));
    check('dispose removes the overlay and panel', gone);

    const mp = await browser.newPage();
    mp.on('pageerror', (e) => errors.push('mobile: ' + String(e)));
    await mp.setViewport({ width: 390, height: 844, isMobile: true, hasTouch: true, deviceScaleFactor: 2 });
    await mp.goto(base + '_peel_ui_harness.html', { waitUntil: 'networkidle0' });
    await mp.waitForFunction('window.harnessReady === true', { timeout: 20000 });
    await mp.evaluate(() => window.peel.run());
    const mob = await mp.evaluate(() => ({ overflowX: document.documentElement.scrollWidth > window.innerWidth, verdict: window.peel.result.verdict }));
    await mp.screenshot({ path: path.join(here, 'peel_ui_mobile.png'), fullPage: true });
    check('mobile: no horizontal overflow, sim runs', !mob.overflowX && mob.verdict === aged.verdict, JSON.stringify(mob));

    check('no page errors', errors.length === 0, errors.join(' | '));
  } finally {
    await browser.close();
    server.kill();
  }
} else {
  console.log('  (browser checks skipped: headless Chrome or puppeteer-core not found)');
}

writeFileSync(path.join(here, 'peel_ui_results.txt'), results.join('\n') + '\n' + pass + ' passed, ' + fail + ' failed\n');
console.log('\n' + pass + ' passed, ' + fail + ' failed');
process.exit(fail ? 1 : 0);
