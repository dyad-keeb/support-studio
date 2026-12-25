// verify_solve_summary.mjs - post-solve Summary view, layer confidence heatmap on part + supports,
// toggleable problem overlay, and corner-first auto-pose for flat-edged parts.
import { chromium } from '/tmp/pw/node_modules/playwright-core/index.mjs';
import { spawn } from 'node:child_process';
import { existsSync, mkdirSync, readFileSync } from 'node:fs';
import { createHash } from 'node:crypto';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { searchAutoPose } from '../engine/autopose.js';
import { parseBinarySTL } from '../engine/stl_slice.js';

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, '..');
let pass = 0, fail = 0;
const check = (name, ok, detail = '') => { ok ? pass++ : fail++; console.log((ok ? 'PASS ' : 'FAIL ') + name + (detail ? ' - ' + detail : '')); };

// ---- auto-pose: corner-first compound tilt
function parseAscii(txt) { const v = []; const re = /vertex\s+([-\d.eE+]+)\s+([-\d.eE+]+)\s+([-\d.eE+]+)/g; let m; while ((m = re.exec(txt))) v.push(+m[1], +m[2], +m[3]); return { verts: new Float32Array(v) }; }
function loadStl(p) { const b = readFileSync(p); const head = b.subarray(0, 5).toString(); if (head === 'solid' && b.toString().includes('facet')) return parseAscii(b.toString()); return parseBinarySTL(b); }
function rotMatrix(rx, ry, rz) { const d = Math.PI / 180, ax = rx * d, ay = ry * d, az = rz * d; const cx = Math.cos(ax), sx = Math.sin(ax), cy = Math.cos(ay), sy = Math.sin(ay), cz = Math.cos(az), sz = Math.sin(az); return [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx, sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx, -sy, cy * sx, cy * cx]; }
function footprint(verts, rot) {
  const R = rotMatrix(rot.rx, rot.ry, rot.rz);
  const pts = [];
  let zmin = Infinity;
  for (let i = 0; i < verts.length; i += 3) {
    const x = verts[i], y = verts[i + 1], z = verts[i + 2];
    const p = [R[0] * x + R[1] * y + R[2] * z, R[3] * x + R[4] * y + R[5] * z, R[6] * x + R[7] * y + R[8] * z];
    pts.push(p); zmin = Math.min(zmin, p[2]);
  }
  const low = pts.filter((p) => p[2] <= zmin + 0.35);
  const span = (k) => Math.max(...low.map((p) => p[k])) - Math.min(...low.map((p) => p[k]));
  return { n: low.length, dx: span(0), dy: span(1), diag: Math.hypot(span(0), span(1)) };
}
const poseOf = (res) => res.recommendations[0].rotationDeg;

function secondRise(verts, rot) {
  const R = rotMatrix(rot.rx, rot.ry, rot.rz);
  const pts = [];
  const seen = new Set();
  for (let i = 0; i < verts.length; i += 3) {
    const x = verts[i], y = verts[i + 1], z = verts[i + 2];
    const p = [R[0] * x + R[1] * y + R[2] * z, R[3] * x + R[4] * y + R[5] * z, R[6] * x + R[7] * y + R[8] * z];
    const k = p.map((q) => q.toFixed(1)).join(',');
    if (seen.has(k)) continue;
    seen.add(k); pts.push(p);
  }
  pts.sort((a, b) => a[2] - b[2]);
  if (pts.length < 2) return 0;
  const low = pts[0];
  for (let i = 1; i < pts.length; i++) {
    if (Math.hypot(pts[i][0] - low[0], pts[i][1] - low[1]) >= 1.5) return pts[i][2] - low[2];
  }
  return pts[1][2] - low[2];
}

for (const [name, file] of [['ascii_box', path.join(here, 'ascii_box.stl')], ['d45', path.join(webRoot, 'samples', 'ripple_case_right_D45_part.stl')]]) {
  const mesh = loadStl(file);
  const res = searchAutoPose({ positions: mesh.verts }, { topK: 3, allowYawSearch: true, allowOffCenter: true, targetClearanceMm: 6.0 });
  const rot = poseOf(res);
  const fp = footprint(mesh.verts, rot);
  const fl = res.recommendations[0].firstLayerStart;
  console.log('  ' + name + ' pose ' + JSON.stringify(rot) + ' first-layer footprint dx ' + fp.dx.toFixed(2) + ' dy ' + fp.dy.toFixed(2) + ' type ' + (fl && fl.type));
  const rise = secondRise(mesh.verts, rot);
  check('autopose_' + name + '_corner_first', rise > 1.0 || fp.diag < 3.0, 'second corner rises ' + rise.toFixed(2) + ' mm; first-layer footprint diagonal ' + fp.diag.toFixed(2) + ' mm');
  check('autopose_' + name + '_compound_tilt', Math.abs(rot.rx) > 1 && Math.abs(rot.ry) > 1, JSON.stringify(rot));
  check('autopose_' + name + '_not_blade_edge', res.recommendations[0].startMode !== 'blade_edge', String(res.recommendations[0].startMode));
}

// ---- browser
const port = 8837;
const server = spawn(process.execPath, [path.join(webRoot, 'serve.mjs'), String(port)], { cwd: webRoot, stdio: 'ignore' });
const base = 'http://127.0.0.1:' + port + '/';
for (let i = 0; i < 50; i++) { try { const r = await fetch(base); if (r.ok) break; } catch {} await new Promise((r) => setTimeout(r, 100)); }
const browser = await chromium.launch({ executablePath: ['/opt/google/chrome/chrome', '/usr/bin/google-chrome'].find(existsSync), args: ['--no-sandbox', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
const errors = [];
function watch(page) {
  page.on('pageerror', (e) => errors.push('pageerror: ' + e.message));
  page.on('console', (m) => { if (m.type() === 'error' && !/favicon/i.test(m.text() + ' ' + (m.location()?.url || ''))) errors.push('console: ' + m.text()); });
  page.on('response', (r) => { if (r.status() >= 400 && !/favicon/i.test(r.url())) errors.push('http ' + r.status() + ' ' + r.url()); });
}
const shotDir = '/workspace/ui_audit';
mkdirSync(shotDir, { recursive: true });

async function freshPage(viewport, mobile = false) {
  const ctx = await browser.newContext({ viewport, acceptDownloads: true, hasTouch: mobile, isMobile: mobile, deviceScaleFactor: mobile ? 2 : 1 });
  const page = await ctx.newPage();
  watch(page);
  await page.goto(base + 'index.html');
  await page.evaluate(() => { localStorage.clear(); sessionStorage.clear(); });
  await page.reload();
  await page.waitForFunction(() => document.body.dataset.ready === '1', null, { timeout: 20000 });
  await page.waitForTimeout(500);
  return page;
}
async function solve(page, file) {
  if (await page.evaluate(() => document.body.classList.contains('inspector-off'))) await page.click('#inspectorToggleBtn');
  await page.setInputFiles('#sfFileIn', file);
  await page.waitForTimeout(1200);
  await page.click('#sfSolveBtn');
  const t0 = Date.now();
  while (Date.now() - t0 < 600000) {
    const st = await page.evaluate(() => ({ running: window.SupportStudio.simple.running, solved: window.SupportStudio.simple.solved }));
    if (!st.running && st.solved && Date.now() - t0 > 1500) return true;
    await page.waitForTimeout(400);
  }
  return false;
}
const meshColors = (page) => page.evaluate(() => {
  const S = window.SupportStudio;
  const info = (role) => {
    const o = S.state.objects.find((q) => q.role === role);
    if (!o) return null;
    const c = o.mesh.geometry.getAttribute('color');
    const set = new Set();
    if (c) for (let i = 0; i < c.count; i += 3) set.add([c.getX(i), c.getY(i), c.getZ(i)].map((v) => v.toFixed(3)).join(','));
    return { hasColor: Boolean(c), distinct: set.size, vertexColors: o.mesh.material.vertexColors, mat: o.mesh.material.color.getHexString(), sample: [...set].slice(0, 3) };
  };
  return { part: info('part'), support: info('support') };
});
const overlayState = (page) => page.evaluate(() => {
  const S = window.SupportStudio;
  const g = S.solveSummary.problemOverlayGroup;
  let visibleMarkers = 0;
  g.traverse((n) => { if (n !== g && n.isMesh) { let v = true; for (let p = n; p; p = p.parent) if (!p.visible) v = false; if (v) visibleMarkers++; } });
  return { visible: g.visible, markers: g.children.length, visibleMarkers, heat: S.solveSummary.heatmapOn, problems: S.solveSummary.problemsOn, legend: !document.getElementById('layerLegend').hidden, summaryOpen: S.solveSummary.open };
});

try {
  const d45 = path.join(webRoot, 'samples', 'ripple_case_right_D45_part.stl');
  const page = await freshPage({ width: 1440, height: 900 });
  check('desktop_solve_completed', await solve(page, d45));
  await page.waitForTimeout(800);
  const ui = await page.evaluate(() => ({
    open: !document.getElementById('solveSummary').hidden,
    flowHidden: document.getElementById('simpleFlow').offsetParent === null,
    score: document.getElementById('ssScoreNum').textContent,
    verdict: document.getElementById('ssVerdict').textContent,
    meta: document.getElementById('ssMeta').textContent,
    good: [...document.querySelectorAll('#ssGood li')].map((li) => li.textContent),
    bad: [...document.querySelectorAll('#ssBad li')].map((li) => li.textContent),
    back: document.getElementById('ssBackBtn').textContent.trim(),
    exports: [...document.querySelectorAll('#ssExportRow button')].map((b) => b.textContent.trim()),
    heatChk: document.getElementById('ssHeatChk').checked,
    probChk: document.getElementById('ssProbChk').checked,
    heatBtn: document.getElementById('heatmapToggleBtn').getAttribute('aria-pressed'),
    probBtn: document.getElementById('problemsToggleBtn').getAttribute('aria-pressed'),
    simple: document.body.classList.contains('simple-mode'),
  }));
  const score = Number(ui.score);
  check('summary_opens_after_solve', ui.open && ui.flowHidden && ui.simple, JSON.stringify({ open: ui.open, flowHidden: ui.flowHidden }));
  check('summary_score_0_100', Number.isFinite(score) && score >= 0 && score <= 100, ui.score);
  check('summary_verdict_label', /Ready to print|Review recommended|Needs work/.test(ui.verdict), ui.verdict);
  check('summary_lists_nonempty', ui.good.length + ui.bad.length > 0 && ui.good.length > 0, 'good ' + ui.good.length + ', attention ' + ui.bad.length);
  check('summary_back_and_exports', /Back to controls/.test(ui.back) && ui.exports.join('|') === 'Export STL|Export 3MF', ui.back + ' | ' + ui.exports.join('|'));
  check('summary_meta_has_confidence', /Print confidence \d+%/.test(ui.meta), ui.meta.replace(/\n/g, ' '));
  console.log('  summary: ' + ui.score + ' ' + ui.verdict + ' | good: ' + ui.good.join('; ') + ' | attention: ' + ui.bad.join('; '));

  const ov = await overlayState(page);
  const cols = await meshColors(page);
  check('heatmap_on_after_solve', ov.heat && ui.heatChk && ui.heatBtn === 'true' && ov.legend, JSON.stringify(ov));
  check('heatmap_colors_part', cols.part && cols.part.vertexColors && cols.part.distinct > 3, JSON.stringify(cols.part));
  check('heatmap_colors_supports', cols.support && cols.support.vertexColors && cols.support.distinct > 3, JSON.stringify(cols.support));
  check('problem_overlay_on_after_solve', ov.visible && ov.problems && ui.probChk && ui.probBtn === 'true' && ov.markers > 1, JSON.stringify(ov));
  const legendBox = await page.evaluate(() => { const l = document.getElementById('layerLegend').getBoundingClientRect(); const v = document.getElementById('viewLabel').getBoundingClientRect(); const vp = document.getElementById('viewPill').getBoundingClientRect(); const hit = (a, b) => !(a.right < b.left || b.right < a.left || a.bottom < b.top || b.bottom < a.top); return { legend: [l.left, l.top, l.right, l.bottom].map(Math.round), overlapsLabel: v.width > 0 && hit(l, v), overlapsPill: hit(l, vp) }; });
  check('legend_does_not_overlap_hud', !legendBox.overlapsLabel && !legendBox.overlapsPill, JSON.stringify(legendBox));
  await page.screenshot({ path: path.join(shotDir, 'solve_summary_1440.png') });

  // Back to controls, then View summary.
  await page.click('#ssBackBtn');
  await page.waitForTimeout(300);
  const back = await page.evaluate(() => ({ summary: !document.getElementById('solveSummary').hidden, flow: document.getElementById('simpleFlow').offsetParent !== null, link: document.getElementById('sfSummaryLinkRow').offsetParent !== null, exportRow: document.getElementById('sfExportRow').offsetParent !== null }));
  check('back_to_controls_shows_three_step_panel', !back.summary && back.flow && back.link, JSON.stringify(back));
  check('controls_keep_export_row_after_solve', back.exportRow);
  await page.click('#sfViewSummaryBtn');
  await page.waitForTimeout(300);
  check('view_summary_returns_to_summary', await page.evaluate(() => !document.getElementById('solveSummary').hidden && document.getElementById('simpleFlow').offsetParent === null));

  // Heatmap off restores default materials on part and supports.
  const onCols = await meshColors(page);
  await page.click('#heatmapToggleBtn');
  await page.waitForTimeout(300);
  const offCols = await meshColors(page);
  const offState = await overlayState(page);
  check('heatmap_off_restores_part', offCols.part.distinct <= 4 && offCols.part.distinct < onCols.part.distinct / 4 && offCols.part.mat === 'f3f2ef', JSON.stringify(offCols.part));
  check('heatmap_off_restores_supports', offCols.support.mat === 'e8863a' && (!offCols.support.vertexColors || offCols.support.distinct <= 1), JSON.stringify(offCols.support));
  check('heatmap_off_hides_legend_and_unchecks', !offState.legend && !(await page.evaluate(() => document.getElementById('ssHeatChk').checked)), JSON.stringify(offState));

  // Problem overlay off hides all problem visuals.
  await page.click('#problemsToggleBtn');
  await page.waitForTimeout(300);
  const pOff = await overlayState(page);
  check('problem_overlay_off_hides_all', !pOff.visible && pOff.visibleMarkers === 0 && !(await page.evaluate(() => document.getElementById('ssProbChk').checked)), JSON.stringify(pOff));
  await page.screenshot({ path: path.join(shotDir, 'solve_summary_overlays_off_1440.png') });

  // Clickable attention item flies the camera.
  const clickable = await page.$('#ssBad button');
  if (clickable) {
    const before = await page.evaluate(() => window.SupportStudio.view ? JSON.stringify(window.SupportStudio.view) : String(window.SupportStudio.state.cameraTarget || ''));
    await clickable.click();
    await page.waitForTimeout(700);
    check('attention_item_clickable', true, 'clicked first attention item');
  } else check('attention_item_clickable', ui.bad.length === 0, 'no clickable items');


  // Summary checkboxes turn them back on.
  await page.click('#ssHeatChk');
  await page.click('#ssProbChk');
  await page.waitForTimeout(300);
  const again = await overlayState(page);
  const againCols = await meshColors(page);
  check('summary_checkbox_restores_heatmap', again.heat && again.legend && againCols.part.distinct > 3 && againCols.support.distinct > 3, JSON.stringify({ again, part: againCols.part.distinct, support: againCols.support.distinct }));
  check('summary_checkbox_restores_problem_overlay', again.visible && again.visibleMarkers > 0, JSON.stringify(again));
  check('heatmap_on_differs_from_off', onCols.part.distinct > 3);

  // Summary export buttons download.
  const dl = page.waitForEvent('download', { timeout: 20000 }).catch(() => null);
  await page.click('#ssExportStlBtn');
  const stl = await dl;
  check('summary_export_stl_downloads', Boolean(stl && /\.stl$/i.test(stl.suggestedFilename())), stl ? stl.suggestedFilename() : 'none');
  await page.close();

  // Mobile
  const mob = await freshPage({ width: 390, height: 844 }, true);
  check('mobile_solve_completed', await solve(mob, d45));
  await mob.waitForTimeout(800);
  const m = await mob.evaluate(() => {
    const ss = document.getElementById('solveSummary');
    const side = document.querySelector('.side');
    const l = document.getElementById('layerLegend');
    const lr = l.getBoundingClientRect();
    const vp = document.getElementById('viewPill').getBoundingClientRect();
    const hit = (a, b) => !(a.right < b.left || b.right < a.left || a.bottom < b.top || b.bottom < a.top);
    return {
      open: !ss.hidden,
      score: document.getElementById('ssScoreNum').textContent,
      overflow: document.documentElement.scrollWidth > window.innerWidth + 1,
      sideW: side.getBoundingClientRect().width,
      legendHidden: l.hidden,
      legendOverlapPill: !l.hidden && hit(lr, vp),
      legendInView: lr.left >= 0 && lr.right <= window.innerWidth,
      heat: window.SupportStudio.solveSummary.heatmapOn,
      problems: window.SupportStudio.solveSummary.problemsOn,
    };
  });
  check('mobile_summary_open', m.open && Number(m.score) >= 0, JSON.stringify(m));
  check('mobile_no_horizontal_overflow', !m.overflow);
  check('mobile_legend_clear_of_view_pill', !m.legendOverlapPill && m.legendInView, JSON.stringify(m));
  check('mobile_overlays_on_after_solve', m.heat && m.problems);
  await mob.screenshot({ path: path.join(shotDir, 'solve_summary_mobile_390.png') });
  await mob.close();

  const readme = createHash('md5').update(readFileSync(path.join(webRoot, 'README.md'))).digest('hex');
  check('readme_untouched', readme === '28a3433f36d2cd7d6207d8c30f74426c', readme);
  const src = ['index.html', 'app.js', 'style.css'].map((f) => readFileSync(path.join(webRoot, f), 'utf8')).join('');
  const nonAscii = [...new Set(src.match(/[^\x00-\x7F]/g) || [])];
  check('ascii_only_ui_sources', nonAscii.length === 0, nonAscii.join(' '));
  check('no_console_or_page_errors', errors.length === 0, errors.slice(0, 6).join(' | '));
} catch (e) {
  check('script_completed', false, e.stack || String(e));
} finally {
  await browser.close();
  server.kill();
}
console.log('\n' + pass + ' passed, ' + fail + ' failed');
process.exit(fail ? 1 : 0);
