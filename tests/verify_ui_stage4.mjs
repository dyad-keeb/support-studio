// verify_ui_stage4.mjs - UI Stage 4: touchpoint brush, Support All Minima, click-to-fly risk flags, print readiness chip.
// Headless Chrome against the local server.
import { chromium } from '/tmp/pw/node_modules/playwright-core/index.mjs';
import { spawn } from 'node:child_process';
import { existsSync, mkdirSync, readFileSync, readdirSync } from 'node:fs';
import { createHash } from 'node:crypto';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, '..');
const t0 = Date.now();
let pass = 0, fail = 0;
const check = (name, ok, detail = '') => { ok ? pass++ : fail++; console.log((ok ? 'PASS ' : 'FAIL ') + name + (detail ? ' - ' + detail : '')); };

const port = 8798;
const server = spawn(process.execPath, [path.join(webRoot, 'serve.mjs'), String(port)], { cwd: webRoot, stdio: 'ignore' });
const base = 'http://127.0.0.1:' + port + '/';
for (let i = 0; i < 50; i++) { try { const r = await fetch(base); if (r.ok) break; } catch {} await new Promise((r) => setTimeout(r, 100)); }

const browser = await chromium.launch({ executablePath: ['/opt/google/chrome/chrome', '/usr/bin/google-chrome'].find(existsSync), args: ['--no-sandbox', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
const errors = [];
page.on('pageerror', (e) => errors.push('pageerror: ' + e.message));
page.on('console', (m) => { if (m.type() === 'error' && !/favicon/i.test(m.text() + ' ' + (m.location()?.url || ''))) errors.push('console: ' + m.text()); });
page.on('response', (r) => { if (r.status() >= 400 && !/favicon/i.test(r.url())) errors.push('http ' + r.status() + ' ' + r.url()); });

const s4 = (fn, arg) => page.evaluate(fn, arg);
const tips = () => s4(() => window.SupportStudio.stage4.tips());
const readiness = () => s4(() => window.SupportStudio.stage4.readiness());
const blur = () => page.evaluate(() => document.activeElement && document.activeElement.blur());
const shotDir = '/workspace/ui_audit';

try {
  mkdirSync(shotDir, { recursive: true });
  await page.goto(base + 'index.html');
  await page.evaluate(() => { const t = document.getElementById('advancedSettingsToggle'); if (t && !t.checked) { t.checked = true; t.dispatchEvent(new Event('change', { bubbles: true })); } }); // advanced tabs live behind Advanced settings now
  await page.waitForFunction(() => document.body.dataset.ready === '1', null, { timeout: 15000 }).catch(() => {});
  await page.waitForTimeout(500);

  // 1. Readiness chip with no part
  check('readiness_chip_renders', await page.isVisible('#readyChip'));
  const r0 = await readiness();
  check('readiness_chip_neutral_without_part', r0.state === 'none' && (await page.getAttribute('#readyChip', 'data-state')) === 'none', JSON.stringify(r0.text));

  await page.click('#sampleBtn');
  await page.waitForFunction(() => document.querySelectorAll('#objList li[data-id]').length >= 2, null, { timeout: 15000 });
  await page.waitForFunction(() => window.SupportStudio.state.slice && window.SupportStudio.state.slice.nLayers > 0, null, { timeout: 60000 });
  await page.waitForTimeout(1200);
  const r1 = await readiness();
  const chip1 = await page.textContent('#readyChipText');
  check('readiness_chip_reflects_loaded_part', ['ready', 'review', 'action'].includes(r1.state) && chip1.trim() === r1.text, r1.state + ' "' + chip1.trim() + '"');

  await page.click('#readyChip');
  await page.waitForTimeout(200);
  const popOpen = await page.isVisible('#readyPop');
  const rowIds = await page.$$eval('#readyPop [data-ready]', (els) => els.map((e) => e.dataset.ready));
  const popOnTop = await page.evaluate(() => { const p = document.getElementById('readyPop'); const r = p.getBoundingClientRect(); const hit = document.elementFromPoint(r.right - 20, r.top + r.height / 2); return Boolean(hit && hit.closest('#readyPop')); });
  check('readiness_popover_not_covered_by_inspector', popOnTop);
  check('readiness_chip_opens_checklist_popover', popOpen && ['fits', 'supports', 'minima', 'peel', 'jumps'].every((k) => rowIds.includes(k)), rowIds.join(','));

  // Generate supports on D45
  await page.keyboard.press('Escape');
  await page.click('[data-tab="supports"]');
  const tg = Date.now();
  await page.click('#supportHost [data-act="generate"]');
  await page.waitForFunction(() => window.SupportStudio.stage4.touchupReady(), null, { timeout: 240000 });
  console.log('generate ms ' + (Date.now() - tg));
  await page.waitForTimeout(3000);
  const r2 = await readiness();
  check('readiness_updates_after_supports_generated', r2.generated === true && r2.rows.find((x) => x.id === 'supports').state === 'ok', r2.state + ' "' + r2.text + '", uncovered ' + r2.uncovered);

  // Popover row navigation
  await page.click('#readyChip');
  await page.waitForTimeout(200);
  await page.click('[data-tab="pose"]').catch(() => {});
  await page.click('#readyChip').catch(() => {});
  if (!(await page.isVisible('#readyPop'))) await page.click('#readyChip');
  await page.click('#readyPop [data-ready="supports"]');
  await page.waitForTimeout(300);
  const supportsTab = await page.getAttribute('[data-tab="supports"]', 'aria-selected');
  check('popover_supports_row_opens_supports_tab', supportsTab === 'true' && !(await page.isVisible('#readyPop')), 'aria-selected ' + supportsTab);

  await page.click('#readyChip');
  await page.waitForTimeout(200);
  const flyBefore = await s4(() => window.SupportStudio.stage4.flyCount());
  const camBefore = await s4(() => window.SupportStudio.stage4.camera());
  await page.click('#readyPop [data-ready="minima"]');
  await page.waitForTimeout(700);
  const flyAfter = await s4(() => window.SupportStudio.stage4.flyCount());
  const nMin = (await s4(() => window.SupportStudio.stage4.minima())).length;
  check('popover_minima_row_navigates_cleanly', nMin === 0 ? (await page.getAttribute('[data-tab="supports"]', 'aria-selected')) === 'true' : flyAfter === flyBefore + 1, 'minima ' + nMin + ', flies ' + flyBefore + ' -> ' + flyAfter);

  // 2. Add mode bar: grade pills, brush, spacing, Support All Minima, counter, undo, reset
  await blur();
  await page.keyboard.press('a');
  await page.waitForTimeout(300);
  const tool = await s4(() => window.SupportStudio.stage4.tool());
  const grades = await page.$$eval('#optGrades .optpill', (els) => els.map((e) => e.textContent.trim()));
  check('add_mode_bar_has_grade_pills', tool === 'add' && grades.join('/') === 'Light/Medium/Heavy', tool + ' ' + grades.join('/'));
  check('add_mode_bar_has_brush_and_spacing', (await page.isVisible('#touchBrushBtn')) && (await page.isVisible('#touchBrushSpacing')) && Number(await page.inputValue('#touchBrushSpacing')) === 3, 'spacing ' + (await page.inputValue('#touchBrushSpacing')));
  check('add_mode_bar_has_support_all_minima_and_counter', (await page.isVisible('#supportAllMinimaBtn')) && (await page.isVisible('#optionsBar [data-cmd="touchUndo"]')) && (await page.isVisible('#optionsBar [data-cmd="touchReset"]')) && (await page.isVisible('#optTouchCount')));
  check('supports_inspector_has_support_all_minima', (await page.$('#supportHost [data-act="allMinima"]')) !== null);

  await page.click('#optGrades .optpill[data-grade="heavy"]');
  const heavyOn = await page.getAttribute('#optGrades .optpill[data-grade="heavy"]', 'aria-pressed');
  await page.click('#optGrades .optpill[data-grade="medium"]');
  check('grade_pills_switch_active_grade', heavyOn === 'true');

  // Brush stroke
  await page.click('#touchBrushBtn');
  check('brush_toggle_turns_on', (await page.getAttribute('#touchBrushBtn', 'aria-pressed')) === 'true' && (await s4(() => window.SupportStudio.stage4.brush())) === true);

  // Find a screen path across downward-facing part surface: scan pixels for part hits by projecting part vertices.
  const pathPts = await page.evaluate(() => {
    const S = window.SupportStudio;
    const part = S.state.objects.find((o) => o.role !== 'support');
    const wp = S.originalPartWorldPositions(part.id);
    const cam = S.stage4.camera();
    const cands = [];
    for (let i = 0; i < wp.length; i += 9) {
      const ax = wp[i], ay = wp[i + 1], az = wp[i + 2], bx = wp[i + 3], by = wp[i + 4], bz = wp[i + 5], cx = wp[i + 6], cy = wp[i + 7], cz = wp[i + 8];
      const ux = bx - ax, uy = by - ay, uz = bz - az, vx = cx - ax, vy = cy - ay, vz = cz - az;
      const nz = ux * vy - uy * vx;
      if (nz >= -1e-9) continue; // downward faces only
      const p = [(ax + bx + cx) / 3, (ay + by + cy) / 3, (az + bz + cz) / 3];
      const s = S.stage4.projectWorld(p);
      cands.push({ p, s });
    }
    return { n: cands.length, cam };
  });
  // Use ray picks from the page: sample a horizontal band of pixels and keep those hitting the part from below.
  const stroke = await page.evaluate(async () => {
    const S = window.SupportStudio;
    const cv = document.getElementById('view3d');
    const r = cv.getBoundingClientRect();
    return { rect: [r.left, r.top, r.width, r.height] };
  });
  // Probe candidate points by projecting downward face centroids and checking the pixel is inside the canvas.
  const pts = await page.evaluate(() => {
    const S = window.SupportStudio;
    const part = S.state.objects.find((o) => o.role !== 'support');
    const wp = S.originalPartWorldPositions(part.id);
    const cv = document.getElementById('view3d').getBoundingClientRect();
    const out = [];
    for (let i = 0; i < wp.length; i += 9) {
      const ax = wp[i], ay = wp[i + 1], az = wp[i + 2], bx = wp[i + 3], by = wp[i + 4], bz = wp[i + 5], cx = wp[i + 6], cy = wp[i + 7], cz = wp[i + 8];
      const nz = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
      if (nz >= -1e-9) continue;
      const p = [(ax + bx + cx) / 3, (ay + by + cy) / 3, (az + bz + cz) / 3];
      const s = S.stage4.projectWorld(p);
      if (s[2] > 1) continue;
      if (s[0] < cv.left + 20 || s[0] > cv.right - 20 || s[1] < cv.top + 20 || s[1] > cv.bottom - 20) continue;
      out.push({ p, s });
    }
    return out;
  });
  void pathPts; void stroke;
  // Choose a start point and an end point about 120-220 px away on screen, then drag between them.
  let start = null, end = null;
  outer: for (let i = 0; i < pts.length; i += 7) {
    for (let j = 0; j < pts.length; j += 5) {
      const d = Math.hypot(pts[i].s[0] - pts[j].s[0], pts[i].s[1] - pts[j].s[1]);
      const dmm = Math.hypot(pts[i].p[0] - pts[j].p[0], pts[i].p[1] - pts[j].p[1], pts[i].p[2] - pts[j].p[2]);
      if (d > 110 && d < 240 && dmm > 10) { start = pts[i]; end = pts[j]; break outer; }
    }
  }
  check('brush_path_found_on_part', Boolean(start && end), pts.length + ' downward face samples');
  const tips0 = await tips();
  const depth0 = await s4(() => window.SupportStudio.stage3.historyDepth());
  if (start && end) {
    await page.mouse.move(start.s[0], start.s[1]);
    await page.mouse.down();
    const steps = 24;
    for (let k = 1; k <= steps; k++) await page.mouse.move(start.s[0] + (end.s[0] - start.s[0]) * k / steps, start.s[1] + (end.s[1] - start.s[1]) * k / steps);
    await page.mouse.up();
  }
  await page.waitForTimeout(300);
  const tips1 = await tips();
  const lastStroke = await s4(() => window.SupportStudio.stage4.lastStroke());
  const depth1 = await s4(() => window.SupportStudio.stage3.historyDepth());
  const added = await s4(() => window.SupportStudio.stage4.addedTips());
  let minGap = Infinity;
  for (let i = 0; i < added.length; i++) for (let j = i + 1; j < added.length; j++) minGap = Math.min(minGap, Math.hypot(added[i][0] - added[j][0], added[i][1] - added[j][1], added[i][2] - added[j][2]));
  check('brush_drag_places_multiple_spaced_touchpoints', tips1 - tips0 >= 2 && (added.length < 2 || minGap >= 3.0 - 1e-6), 'tips ' + tips0 + ' -> ' + tips1 + ', stroke ' + JSON.stringify(lastStroke) + ', min gap ' + (Number.isFinite(minGap) ? minGap.toFixed(2) : 'n/a'));
  check('brush_drag_places_touchpoints_under_200ms', Boolean(lastStroke) && lastStroke.computeMs < 200, lastStroke ? 'compute ' + lastStroke.computeMs.toFixed(1) + ' ms, wall ' + lastStroke.ms.toFixed(1) + ' ms for ' + lastStroke.count + ' tips' : 'no stroke');
  check('brush_stroke_is_one_undo_step', depth1 === depth0 + 1, 'history ' + depth0 + ' -> ' + depth1);
  await page.screenshot({ path: path.join(shotDir, 'stage4_touchup_brush.png') });
  await blur();
  await page.keyboard.press('Control+z');
  await page.waitForTimeout(400);
  const tips2 = await tips();
  check('brush_stroke_undo_ctrl_z', tips2 === tips0, 'tips ' + tips1 + ' -> ' + tips2);
  await page.keyboard.press('Control+Shift+z');
  await page.waitForTimeout(400);
  const tips3 = await tips();
  check('brush_stroke_redo_ctrl_shift_z', tips3 === tips1, 'tips -> ' + tips3);
  await page.keyboard.press('Control+z');
  await page.waitForTimeout(400);

  // Single click in brush mode places exactly one tip
  if (start) {
    const b0 = await tips();
    await page.mouse.click(start.s[0], start.s[1]);
    await page.waitForTimeout(300);
    const b1 = await tips();
    check('brush_single_click_places_one_tip', b1 - b0 === 1, 'tips ' + b0 + ' -> ' + b1);
    if (b1 !== b0) { await blur(); await page.keyboard.press('Control+z'); await page.waitForTimeout(300); }
  }
  await page.click('#touchBrushBtn');

  // 3. Support All Minima
  const m0 = await tips();
  const un0 = await s4(() => window.SupportStudio.stage4.uncovered());
  const tm = Date.now();
  await page.click('#supportAllMinimaBtn');
  await page.waitForTimeout(500);
  const m1 = await tips();
  const un1 = await s4(() => window.SupportStudio.stage4.uncovered());
  const note = (await page.textContent('#minimaNote')).trim();
  check('support_all_minima_runs_cleanly', un0 === 0 ? (m1 === m0 && /0 uncovered minima/.test(note)) : (m1 - m0 === un0 && un1 === 0), 'uncovered ' + un0 + ' -> ' + un1 + ', tips ' + m0 + ' -> ' + m1 + ', note "' + note + '", ' + (Date.now() - tm) + ' ms');
  if (m1 !== m0) {
    await blur();
    await page.keyboard.press('Control+z');
    await page.waitForTimeout(400);
    check('support_all_minima_undo', (await tips()) === m0, 'tips -> ' + (await tips()));
  } else {
    await page.click('#supportHost [data-act="allMinima"]');
    await page.waitForTimeout(300);
    const note2 = (await page.evaluate(() => document.querySelector('#supportHost [data-el="minimaNote"]').textContent)).trim();
    check('support_all_minima_inspector_button_reports_cleanly', /0 uncovered minima/.test(note2) && (await tips()) === m0, '"' + note2 + '"');
  }

  // 4. Click-to-fly on risk flags
  await page.click('[data-tab="supports"]');
  await page.waitForTimeout(400);
  let flySel = '#supportRiskHost [data-risk="jump"]';
  let kind = 'stiffness jump';
  if (!(await page.$(flySel))) { flySel = '#supportRiskHost [data-risk="min"]'; kind = 'island/minimum'; }
  const hasFlag = Boolean(await page.$(flySel));
  check('risk_flag_listed_in_supports_inspector', hasFlag, kind);
  if (hasFlag) {
    const target = await page.$eval(flySel, (b) => ({ kind: b.dataset.risk, idx: Number(b.dataset.idx) }));
    const expectZ = await page.evaluate((tg) => {
      const S = window.SupportStudio;
      if (tg.kind === 'min') return S.stage4.minima()[tg.idx].z;
      return null;
    }, target);
    const layer0 = await s4(() => window.SupportStudio.stage4.layer());
    const fc0 = await s4(() => window.SupportStudio.stage4.flyCount());
    await page.click(flySel);
    await page.waitForTimeout(800);
    const cam = await s4(() => window.SupportStudio.stage4.camera());
    const lf = await s4(() => window.SupportStudio.stage4.lastFly());
    const fc1 = await s4(() => window.SupportStudio.stage4.flyCount());
    const zOk = Math.abs(cam.target[2] - lf.z) < 0.05 && (expectZ === null || Math.abs(lf.z - expectZ) < 0.05);
    check('click_to_fly_moves_camera_target_to_feature_z', fc1 === fc0 + 1 && zOk, kind + ', target z ' + cam.target[2].toFixed(2) + ', feature z ' + lf.z.toFixed(2) + ', layer ' + layer0 + ' -> ' + (await s4(() => window.SupportStudio.stage4.layer())));
  }
  const tipBtn = await page.$('#supportRiskHost [data-risktip]');
  if (tipBtn) {
    const t0tips = await tips();
    await tipBtn.click();
    await page.waitForTimeout(700);
    const t1tips = await tips();
    check('inline_plus_tip_adds_touchpoint', t1tips === t0tips + 1, 'tips ' + t0tips + ' -> ' + t1tips);
    await blur();
    await page.keyboard.press('Control+z');
    await page.waitForTimeout(300);
    check('inline_plus_tip_undo', (await tips()) === t0tips);
  } else {
    check('inline_plus_tip_adds_touchpoint', false, 'no + Tip button found');
  }
  check('drawer_and_peel_risk_lists_render', (await page.$('#drawerRiskHost .risksec')) !== null && (await page.$('#peelRiskHost .risksec')) !== null);

  // Screenshot: Add bar with brush controls, chip, open popover
  await blur();
  await page.keyboard.press('a');
  await page.waitForTimeout(200);
  await page.click('#readyChip');
  await page.waitForTimeout(300);
  await page.screenshot({ path: path.join(shotDir, 'stage4_after_1440.png') });
  await page.keyboard.press('Escape');

  check('no_runtime_errors', errors.length === 0, errors.slice(0, 4).join(' | '));
  const md5 = createHash('md5').update(readFileSync(path.join(webRoot, 'README.md'))).digest('hex');
  check('readme_untouched', md5 === '28a3433f36d2cd7d6207d8c30f74426c', md5);
  const files = ['index.html', 'app.js', 'style.css', 'support_ui.js', 'peel_ui.js'];
  const nonAscii = [];
  for (const f of files) { const txt = readFileSync(path.join(webRoot, f), 'utf8'); const m = txt.match(/[^\x00-\x7F]/g); if (m) nonAscii.push(f + ':' + m.slice(0, 3).join('')); }
  check('ascii_only_ui_and_code', nonAscii.length === 0, nonAscii.join(' '));
} catch (e) {
  check('suite_completed', false, e.stack || e.message);
} finally {
  await browser.close();
  server.kill();
}
console.log(pass + '/' + (pass + fail) + ' passed in ' + ((Date.now() - t0) / 1000).toFixed(1) + ' s');
process.exit(fail ? 1 : 0);
