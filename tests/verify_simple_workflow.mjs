// verify_simple_workflow.mjs - Simple Mode 3-step right inspector (Models, Solver, Solve) with Advanced settings behind a checkbox.
import { chromium } from '/tmp/pw/node_modules/playwright-core/index.mjs';
import { spawn } from 'node:child_process';
import { existsSync, mkdirSync, readFileSync } from 'node:fs';
import { createHash } from 'node:crypto';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, '..');
let pass = 0, fail = 0;
const check = (name, ok, detail = '') => { ok ? pass++ : fail++; console.log((ok ? 'PASS ' : 'FAIL ') + name + (detail ? ' - ' + detail : '')); };

const port = 8831;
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
const d45 = path.join(webRoot, 'samples', 'ripple_case_right_D45_part.stl');
const box = path.join(here, 'ascii_box.stl');
const ready = (page) => page.waitForFunction(() => document.body.dataset.ready === '1', null, { timeout: 20000 });
const vis = (page, sel) => page.evaluate((s) => { const e = document.querySelector(s); return Boolean(e && e.offsetParent !== null && getComputedStyle(e).visibility !== 'hidden'); }, sel);

async function waitSolved(page, log, timeout = 420000) {
  const t0 = Date.now();
  let last = '';
  while (Date.now() - t0 < timeout) {
    const st = await page.evaluate(() => ({ s: window.SupportStudio.simple.status(), p: window.SupportStudio.simple.progress(), r: window.SupportStudio.simple.running, solved: window.SupportStudio.simple.solved }));
    const key = st.p + '|' + st.s;
    if (key !== last) { last = key; log.push(st); }
    if (!st.r && Date.now() - t0 > 1000) return st;
    await page.waitForTimeout(250);
  }
  return null;
}

try {
  mkdirSync(shotDir, { recursive: true });
  const page = await browser.newPage({ viewport: { width: 1440, height: 900 }, acceptDownloads: true });
  watch(page);
  await page.goto(base + 'index.html');
  await ready(page);
  await page.waitForTimeout(600);

  // 1. Default: Simple Mode
  const dflt = await page.evaluate(() => ({
    checked: document.getElementById('advancedSettingsToggle').checked,
    simple: document.body.classList.contains('simple-mode'),
    heads: [...document.querySelectorAll('#simpleFlow .sfhead h2')].map((h) => h.textContent.trim()),
    status: document.getElementById('sfStatus').textContent,
    solveDisabled: document.getElementById('sfSolveBtn').disabled,
    bar: Boolean(document.getElementById('sfProgress') && document.getElementById('sfProgress').offsetParent),
    sliders: ['sfPasses', 'sfConfidence'].map((id) => document.getElementById(id).type),
    densityInSimple: Boolean(document.getElementById('sfDensity')) || [...document.querySelectorAll('#sfSolver label')].some((l) => /density/i.test(l.textContent)),
    densityMode: (() => { const d = document.querySelector('#supportHost [data-el="densityMode"]'); return d ? { value: d.value, options: [...d.options].map((o) => o.value) } : null; })(),
  }));
  check('default_advanced_unchecked', dflt.checked === false && dflt.simple, JSON.stringify(dflt));
  check('default_shows_three_steps', (await vis(page, '#simpleFlow')) && JSON.stringify(dflt.heads) === JSON.stringify(['1. Models', '2. Solver', '3. Solve']), dflt.heads.join(' | '));
  const tabsShown = [];
  for (const s of ['#tabs', '#tabPose', '#tabTag', '#tabSupports', '#tabPeel', '#tabExport', '#autoRunBanner']) if (await vis(page, s)) tabsShown.push(s);
  check('default_hides_detailed_tabs', tabsShown.length === 0, tabsShown.join(' '));
  check('default_progress_bar_and_status_visible', dflt.bar && (await vis(page, '#sfStatus')) && dflt.status === 'Ready. Add a model to begin.', dflt.status);
  check('default_solve_disabled_until_model', dflt.solveDisabled === true);
  check('solver_has_passes_and_confidence_sliders', dflt.sliders.every((t) => t === 'range'), dflt.sliders.join(','));
  check('simple_solver_has_no_density_input', dflt.densityInSimple === false, JSON.stringify(dflt.densityInSimple));
  check('advanced_density_defaults_to_auto', Boolean(dflt.densityMode) && dflt.densityMode.value === 'auto' && dflt.densityMode.options.join(',') === 'auto,light,balanced,heavy', JSON.stringify(dflt.densityMode));
  check('add_models_button_visible', await vis(page, '#sfAddLabel'));
  await page.screenshot({ path: path.join(shotDir, 'simple_workflow_1440.png') });

  // 2. Two-way sync
  await page.evaluate(() => { const s = document.getElementById('sfPasses'); s.value = '7'; s.dispatchEvent(new Event('input', { bubbles: true })); });
  const p1 = await page.evaluate(() => ({ adv: document.querySelector('#mcHost [data-el="optPasses"]').value, label: document.getElementById('sfPassesVal').textContent }));
  check('passes_slider_updates_advanced_max_passes', p1.adv === '7' && p1.label === '7', JSON.stringify(p1));
  await page.evaluate(() => { const s = document.querySelector('#mcHost [data-el="optPasses"]'); s.value = '12'; s.dispatchEvent(new Event('change', { bubbles: true })); });
  const p2 = await page.evaluate(() => ({ s: document.getElementById('sfPasses').value, label: document.getElementById('sfPassesVal').textContent }));
  check('advanced_max_passes_updates_slider', p2.s === '12' && p2.label === '12', JSON.stringify(p2));

  await page.evaluate(() => { const s = document.getElementById('sfConfidence'); s.value = '95'; s.dispatchEvent(new Event('input', { bubbles: true })); });
  const c1 = await page.evaluate(() => ({ adv: document.querySelector('#mcHost [data-el="optTarget"]').value, label: document.getElementById('sfConfidenceVal').textContent }));
  check('confidence_slider_updates_advanced_target', Math.abs(Number(c1.adv) - 0.95) < 1e-9 && c1.label === '95%', JSON.stringify(c1));
  await page.evaluate(() => { const s = document.getElementById('sfConfidence'); s.value = '85'; s.dispatchEvent(new Event('input', { bubbles: true })); });
  const c2 = await page.evaluate(() => ({ adv: document.querySelector('#mcHost [data-el="optTarget"]').value, label: document.getElementById('sfConfidenceVal').textContent }));
  check('confidence_slider_supports_in_between_targets', Math.abs(Number(c2.adv) - 0.85) < 1e-9 && c2.label === '85%', JSON.stringify(c2));
  await page.evaluate(() => { const s = document.querySelector('#mcHost [data-el="optTarget"]'); s.value = '0.80'; s.dispatchEvent(new Event('change', { bubbles: true })); });
  const c3 = await page.evaluate(() => ({ s: document.getElementById('sfConfidence').value, label: document.getElementById('sfConfidenceVal').textContent }));
  check('advanced_target_updates_confidence_slider', c3.s === '80' && c3.label === '80%', JSON.stringify(c3));

  const setDensity = (v) => page.evaluate((val) => { const d = document.querySelector('#supportHost [data-el="densityMode"]'); d.value = val; d.dispatchEvent(new Event('change', { bubbles: true })); }, v);
  const readDensity = () => page.evaluate(() => { const o = window.SupportStudio.supportUI.readOptions(); return { mode: o.densityMode, spacing: document.querySelector('#supportHost [data-el="tipSpacing"]').value, opt: o.tipSpacingMm, simpleDensity: Boolean(document.getElementById('sfDensity')) }; });
  await setDensity('heavy');
  const d1 = await readDensity();
  check('advanced_density_heavy_sets_tip_spacing', Number(d1.spacing) === 4 && d1.opt === 4 && d1.mode === 'heavy', JSON.stringify(d1));
  await setDensity('light');
  const d2 = await readDensity();
  check('advanced_density_light_sets_wider_tip_spacing', Number(d2.spacing) === 7.5 && d2.opt === 7.5 && d2.mode === 'light', JSON.stringify(d2));
  await setDensity('balanced');
  const d3 = await readDensity();
  check('advanced_density_balanced_uses_default_spacing', d3.spacing === '' && d3.opt === undefined && d3.mode === 'balanced', JSON.stringify(d3));
  await setDensity('auto');
  const d4 = await readDensity();
  check('advanced_density_auto_clears_tip_spacing', d4.spacing === '' && d4.opt === undefined && d4.mode === 'auto', JSON.stringify(d4));
  await page.evaluate(() => { const t = document.querySelector('#supportHost [data-el="tipSpacing"]'); t.value = '5.2'; t.dispatchEvent(new Event('change', { bubbles: true })); });
  const d5 = await readDensity();
  check('advanced_tip_spacing_override_kept_with_auto', d5.opt === 5.2 && d5.mode === 'auto', JSON.stringify(d5));
  await page.evaluate(() => { const t = document.querySelector('#supportHost [data-el="tipSpacing"]'); t.value = ''; t.dispatchEvent(new Event('change', { bubbles: true })); });
  const d6 = await readDensity();
  check('clearing_tip_spacing_returns_to_auto', d6.opt === undefined && d6.mode === 'auto', JSON.stringify(d6));

  // reset solver defaults for the solve
  await page.evaluate(() => {
    const p = document.getElementById('sfPasses'); p.value = '5'; p.dispatchEvent(new Event('input', { bubbles: true }));
    const c = document.getElementById('sfConfidence'); c.value = '90'; c.dispatchEvent(new Event('input', { bubbles: true }));
  });

  // 3. Load models (no auto-run in Simple Mode), list controls
  await page.setInputFiles('#sfFileIn', box);
  await page.waitForFunction(() => window.SupportStudio.state.objects.length >= 1, null, { timeout: 15000 });
  await page.waitForTimeout(800);
  const loaded = await page.evaluate(() => ({ n: window.SupportStudio.state.objects.length, rows: document.querySelectorAll('#sfModelList li[data-id]').length, status: document.getElementById('sfStatus').textContent, autorun: window.SupportStudio.autoRun.active, banner: document.getElementById('autoRunBanner').hidden, solveDisabled: document.getElementById('sfSolveBtn').disabled }));
  check('add_models_loads_file_without_autorun', loaded.n === 1 && loaded.rows === 1 && !loaded.autorun && loaded.status === 'Ready to solve.' && !loaded.solveDisabled, JSON.stringify(loaded));
  await page.click('#sfModelList li[data-id] .sfeye');
  const eye = await page.evaluate(() => ({ hidden: window.SupportStudio.state.objects[0].hidden, visible: window.SupportStudio.state.objects[0].mesh.visible }));
  check('model_list_eye_toggles_visibility', eye.hidden === true && eye.visible === false, JSON.stringify(eye));
  await page.click('#sfModelList li[data-id] .sfeye');
  await page.setInputFiles('#sfFileIn', d45);
  await page.waitForFunction(() => window.SupportStudio.state.objects.length >= 2, null, { timeout: 20000 });
  await page.waitForTimeout(500);
  const two = await page.evaluate(() => ({ rows: document.querySelectorAll('#sfModelList li[data-id]').length, autorun: window.SupportStudio.autoRun.active }));
  check('second_model_added_to_list', two.rows === 2 && !two.autorun, JSON.stringify(two));
  await page.click('#sfModelList li[data-id] >> nth=0');
  const selSync = await page.evaluate(() => ({ sel: window.SupportStudio.state.selected, row: Number(document.querySelector('#sfModelList li.sel')?.dataset.id), advSel: Number(document.querySelector('#objList li.sel')?.dataset.id) }));
  check('model_list_click_selects_and_syncs', selSync.row === selSync.sel && selSync.advSel === selSync.sel, JSON.stringify(selSync));
  const boxId = await page.evaluate(() => window.SupportStudio.state.objects.find((o) => o.name === 'ascii_box.stl').id);
  await page.click('#sfModelList li[data-id="' + boxId + '"] .sfremove');
  await page.waitForTimeout(300);
  const removed = await page.evaluate(() => ({ names: window.SupportStudio.state.objects.map((o) => o.name), rows: document.querySelectorAll('#sfModelList li[data-id]').length, advRows: document.querySelectorAll('#objList li[data-id]').length }));
  check('model_list_remove_button', removed.names.length === 1 && /D45/.test(removed.names[0]) && removed.rows === 1 && removed.advRows === 1, JSON.stringify(removed));

  // 4. Left-rail tools stay in Simple Mode
  await page.click('.railbtn[data-tool="move"]');
  await page.waitForTimeout(300);
  const toolA = await page.evaluate(() => ({ simple: document.body.classList.contains('simple-mode'), tool: document.getElementById('optionsBar').dataset.tool }));
  check('move_tool_keeps_simple_mode', toolA.simple && toolA.tool === 'move', JSON.stringify(toolA));
  await page.keyboard.press('g');
  await page.waitForTimeout(300);
  const toolG = await page.evaluate(() => ({ simple: document.body.classList.contains('simple-mode'), tool: document.getElementById('optionsBar').dataset.tool }));
  check('tag_tool_keeps_simple_mode', toolG.simple && toolG.tool === 'tag', JSON.stringify(toolG));
  await page.keyboard.press('v');

  // 5. Solve D45 with live progress
  await page.evaluate(() => { const s = document.getElementById('sfPasses'); s.value = '4'; s.dispatchEvent(new Event('input', { bubbles: true })); });
  const log = [];
  await page.click('#sfSolveBtn');
  await page.waitForTimeout(400);
  const runningUi = await page.evaluate(() => ({ text: document.getElementById('sfSolveBtn').textContent, cancel: !document.getElementById('sfCancelBtn').hidden }));
  check('solve_shows_running_state_and_cancel', /Solving/.test(runningUi.text) && runningUi.cancel, JSON.stringify(runningUi));
  const end = await waitSolved(page, log);
  const pcts = log.map((l) => l.p);
  const monotonic = pcts.every((p, i) => i === 0 || p >= pcts[i - 1]);
  const distinct = new Set(pcts).size;
  console.log('progress log: ' + log.map((l) => l.p + '% ' + l.s).join(' || '));
  check('solve_completed', Boolean(end && end.solved), end ? end.s : 'timeout');
  const sumOpen = await page.evaluate(() => ({
    open: window.SupportStudio.solveSummary.open,
    stl: (() => { const e = document.getElementById('ssExportStlBtn'); return Boolean(e && e.offsetParent !== null); })(),
    tmf: (() => { const e = document.getElementById('ssExport3mfBtn'); return Boolean(e && e.offsetParent !== null); })(),
  }));
  check('summary_auto_opens_after_solve', sumOpen.open && sumOpen.stl && sumOpen.tmf, JSON.stringify(sumOpen));
  await page.evaluate(() => { const b = document.getElementById('ssBackBtn'); if (b && b.offsetParent) b.click(); });
  await page.waitForTimeout(300);
  check('progress_updates_live_and_monotonic', distinct >= 4 && monotonic && pcts[pcts.length - 1] === 100, 'distinct ' + distinct + ', monotonic ' + monotonic + ', last ' + pcts[pcts.length - 1]);
  check('status_messages_change_during_solve', new Set(log.map((l) => l.s)).size >= 3, [...new Set(log.map((l) => l.s))].join(' | '));
  const passesSeen = log.some((l) => /Pass \d+\/4/.test(l.s));
  const summary = await page.evaluate(() => window.SupportStudio.autoRun.lastSummary);
  check('passes_slider_drives_optimizer_pass_limit', passesSeen || !(summary && summary.optimized), 'optimized ' + (summary && summary.optimized) + ', saw Pass n/4 ' + passesSeen);
  const post = await page.evaluate(() => ({
    status: document.getElementById('sfStatus').textContent,
    exportVisible: document.getElementById('sfExportRow').offsetParent !== null,
    chip: document.getElementById('readyChipText').textContent,
    supports: window.SupportStudio.state.objects.filter((o) => o.role === 'support').length,
    generated: Boolean(window.SupportStudio.generated.support && window.SupportStudio.state.objects.includes(window.SupportStudio.generated.support)),
    pct: document.getElementById('sfProgressPct').textContent,
    simple: document.body.classList.contains('simple-mode'),
    statusLines: Math.round(document.getElementById('sfStatus').getBoundingClientRect().height / parseFloat(getComputedStyle(document.getElementById('sfStatus')).lineHeight)),
  }));
  check('post_solve_status_reports_confidence', /^Solved: \d+(\.\d+)?% confidence/.test(post.status) && post.pct === '100%', post.status + ' (' + post.pct + ')');
  check('post_solve_status_reports_chosen_density', /Density: (Light|Balanced|Heavy) \(auto\)/.test(post.status), post.status);
  check('auto_density_progress_mentions_density_trial', log.some((l) => /Auto density: trying (Light|Balanced|Heavy)/.test(l.s)), [...new Set(log.map((l) => l.s))].filter((x) => /density/i.test(x)).join(' | '));
  const densSummary = await page.evaluate(() => ({ meta: document.getElementById('ssMeta').textContent, density: (window.SupportStudio.autoRun.lastSummary || {}).density || null }));
  check('summary_reports_chosen_density', /Density: (Light|Balanced|Heavy) \(auto\)/.test(densSummary.meta) && Boolean(densSummary.density && densSummary.density.auto), JSON.stringify(densSummary));
  check('post_solve_export_row_available', post.exportVisible);
  check('post_solve_supports_generated', post.generated && post.supports >= 1, JSON.stringify(post));
  check('post_solve_readiness_chip_updated', post.chip && post.chip !== 'No part', post.chip);
  check('solve_keeps_simple_mode', post.simple);
  await page.screenshot({ path: path.join(shotDir, 'simple_workflow_solved_1440.png') });
  await page.click('.railbtn[data-tool="add"]');
  await page.waitForTimeout(300);
  const toolAdd = await page.evaluate(() => ({ simple: document.body.classList.contains('simple-mode'), tool: document.getElementById('optionsBar').dataset.tool, flow: document.getElementById('simpleFlow').offsetParent !== null }));
  check('touchup_tool_keeps_simple_mode', toolAdd.simple && toolAdd.tool === 'add' && toolAdd.flow, JSON.stringify(toolAdd));
  await page.keyboard.press('v');

  const dl1 = page.waitForEvent('download', { timeout: 20000 }).catch(() => null);
  await page.click('#sfExportStlBtn');
  const stl = await dl1;
  check('simple_export_stl_downloads', Boolean(stl && /\.stl$/i.test(stl.suggestedFilename())), stl ? stl.suggestedFilename() : 'none');
  const dl2 = page.waitForEvent('download', { timeout: 20000 }).catch(() => null);
  await page.click('#sfExport3mfBtn');
  const tmf = await dl2;
  let tmfPath = null;
  if (tmf) { tmfPath = path.join(here, 'downloads', 'simple_roundtrip.3mf'); await tmf.saveAs(tmfPath); }
  check('simple_export_3mf_downloads', Boolean(tmf && /\.3mf$/i.test(tmf.suggestedFilename())), tmf ? tmf.suggestedFilename() : 'none');

  // 6. Advanced settings toggle
  await page.click('#advancedSettingsToggle');
  await page.waitForTimeout(400);
  const adv = await page.evaluate(() => ({
    simple: document.body.classList.contains('simple-mode'),
    tabs: [...document.querySelectorAll('#tabs .tab')].filter((t) => t.offsetParent !== null).map((t) => t.textContent.trim()),
    pane: [...document.querySelectorAll('.side .tabpane')].some((e) => e.offsetParent !== null),
    banner: document.getElementById('autoRunBanner').offsetParent !== null,
    flow: document.getElementById('simpleFlow').offsetParent !== null,
    toggleVisible: document.getElementById('advancedSettingsToggle').offsetParent !== null,
    passes: document.querySelector('#mcHost [data-el="optPasses"]').value,
  }));
  check('advanced_checked_reveals_all_tabs', !adv.simple && adv.tabs.length === 5 && adv.pane && !adv.flow, JSON.stringify(adv));
  check('advanced_checkbox_stays_visible', adv.toggleVisible);
  check('advanced_keeps_synced_passes', adv.passes === '4', adv.passes);
  for (const t of ['tag', 'supports', 'peel', 'export', 'pose']) {
    await page.click('#tabs .tab[data-tab="' + t + '"]');
    await page.waitForTimeout(150);
  }
  const panesOk = await page.evaluate(() => ['tagHost', 'supportHost', 'peelHost', 'mcHost'].every((id) => document.getElementById(id) && document.getElementById(id).children.length > 0));
  check('advanced_tabs_switch_and_have_controls', panesOk);
  await page.screenshot({ path: path.join(shotDir, 'simple_workflow_advanced_1440.png') });
  await page.click('#advancedSettingsToggle');
  await page.waitForTimeout(300);
  const back = await page.evaluate(() => ({ simple: document.body.classList.contains('simple-mode'), flow: document.getElementById('simpleFlow').offsetParent !== null, tabs: document.getElementById('tabs').offsetParent !== null, passes: document.getElementById('sfPasses').value }));
  check('unchecking_returns_to_simple_mode', back.simple && back.flow && !back.tabs && back.passes === '4', JSON.stringify(back));

  // 7. 3MF import round trip
  if (tmfPath) {
    await page.click('#sfClearBtn');
    await page.waitForTimeout(300);
    await page.setInputFiles('#sfFileIn', tmfPath);
    await page.waitForFunction(() => window.SupportStudio.state.objects.length >= 1, null, { timeout: 20000 }).catch(() => {});
    await page.waitForTimeout(500);
    const imp = await page.evaluate(() => window.SupportStudio.state.objects.map((o) => ({ name: o.name, role: o.role, tris: o.triangles })));
    check('3mf_import_loads_objects', imp.length >= 1 && imp.every((o) => o.tris > 0), JSON.stringify(imp));
  }

  // 8. Multiple models solve
  await page.evaluate(() => document.getElementById('sfClearBtn').click());
  await page.waitForTimeout(300);
  await page.setInputFiles('#sfFileIn', [box, d45]);
  await page.waitForFunction(() => window.SupportStudio.state.objects.filter((o) => o.role === 'part').length >= 2, null, { timeout: 20000 });
  const mlog = [];
  await page.click('#sfSolveBtn');
  const mend = await waitSolved(page, mlog);
  console.log('multi progress log: ' + mlog.map((l) => l.p + '% ' + l.s).join(' || '));
  const multi = await page.evaluate(() => {
    const sup = window.SupportStudio.state.objects.filter((o) => o.role === 'support');
    const parts = window.SupportStudio.state.objects.filter((o) => o.role === 'part');
    return { status: window.SupportStudio.simple.status(), solved: window.SupportStudio.simple.solved, sups: sup.map((s) => s.triangles), parts: parts.map((p) => p.name) };
  });
  check('multi_model_solve_completes', Boolean(mend && multi.solved) && /^Solved:/.test(multi.status), JSON.stringify(multi));
  check('multi_model_progress_mentions_layout_and_each_part', mlog.some((l) => /Laying out/.test(l.s)) && mlog.filter((l) => /Generating supports for/.test(l.s)).length >= 2, '');

  // 9. Cancel
  await page.evaluate(() => document.getElementById('sfClearBtn').click());
  await page.waitForTimeout(300);
  await page.setInputFiles('#sfFileIn', d45);
  await page.waitForFunction(() => window.SupportStudio.state.objects.length >= 1, null, { timeout: 20000 });
  await page.click('#sfSolveBtn');
  await page.waitForTimeout(1500);
  await page.click('#sfCancelBtn');
  await page.waitForTimeout(1500);
  const canc = await page.evaluate(() => ({ status: window.SupportStudio.simple.status(), running: window.SupportStudio.simple.running, autorun: window.SupportStudio.autoRun.active, p: window.SupportStudio.simple.progress() }));
  await page.waitForTimeout(8000);
  const canc2 = await page.evaluate(() => ({ status: window.SupportStudio.simple.status(), running: window.SupportStudio.simple.running }));
  check('cancel_stops_solve', !canc.running && !canc.autorun && /canceled/.test(canc.status) && !canc2.running && /canceled/.test(canc2.status), JSON.stringify(canc) + ' later ' + JSON.stringify(canc2));

  // 10. Mobile
  const mob = await browser.newPage({ viewport: { width: 390, height: 844 }, isMobile: true, hasTouch: true });
  watch(mob);
  await mob.goto(base + 'index.html');
  await ready(mob);
  await mob.waitForTimeout(600);
  await mob.click('#inspectorToggleBtn');
  await mob.waitForTimeout(600);
  const m = await mob.evaluate(() => ({
    simple: document.body.classList.contains('simple-mode'),
    heads: [...document.querySelectorAll('#simpleFlow .sfhead h2')].filter((h) => h.offsetParent !== null).map((h) => h.textContent.trim()),
    tabs: document.getElementById('tabs').offsetParent !== null,
    bar: document.getElementById('sfProgress').offsetParent !== null,
    toggle: document.getElementById('advancedSettingsToggle').offsetParent !== null,
    sideW: document.querySelector('.side').getBoundingClientRect().width,
    overflow: document.querySelector('.side').scrollWidth > document.querySelector('.side').clientWidth + 1,
  }));
  check('mobile_sheet_shows_three_step_simple_mode', m.simple && m.heads.length === 3 && !m.tabs && m.bar && m.toggle && !m.overflow, JSON.stringify(m));
  await mob.screenshot({ path: path.join(shotDir, 'simple_workflow_mobile_390.png') });
  await mob.click('#advancedSettingsToggle');
  await mob.waitForTimeout(300);
  check('mobile_advanced_toggle_reveals_tabs', await mob.evaluate(() => document.getElementById('tabs').offsetParent !== null));
  await mob.close();

  check('no_runtime_errors', errors.length === 0, errors.slice(0, 5).join(' | '));
  const md5 = createHash('md5').update(readFileSync(path.join(webRoot, 'README.md'))).digest('hex');
  check('readme_untouched', md5 === '28a3433f36d2cd7d6207d8c30f74426c', md5);
  const nonAscii = [];
  for (const f of ['index.html', 'app.js', 'style.css', 'support_ui.js', 'support_worker.js']) { const txt = readFileSync(path.join(webRoot, f), 'utf8'); const mm = txt.match(/[^\x00-\x7F]/g); if (mm) nonAscii.push(f + ':' + mm.slice(0, 3).join('')); }
  check('ascii_only_ui_and_code', nonAscii.length === 0, nonAscii.join(' '));
} catch (e) {
  check('suite_completed', false, e.stack || e.message);
} finally {
  await browser.close();
  server.kill();
}
console.log('RESULT ' + pass + '/' + (pass + fail) + ' passed');
process.exit(fail ? 1 : 0);
