// verify_ui_stage5.mjs - UI Stage 5: studio menus, shortcut sheet, stiffness-jump sync, mobile viewport-first layout.
// Headless Chrome against the local server.
import { chromium } from '/tmp/pw/node_modules/playwright-core/index.mjs';
import { spawn } from 'node:child_process';
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { createHash } from 'node:crypto';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, '..');
const t0 = Date.now();
let pass = 0, fail = 0;
const check = (name, ok, detail = '') => { ok ? pass++ : fail++; console.log((ok ? 'PASS ' : 'FAIL ') + name + (detail ? ' - ' + detail : '')); };

const port = 8821;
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
const page = await browser.newPage({ viewport: { width: 1440, height: 900 }, acceptDownloads: true });
watch(page);
const shotDir = '/workspace/ui_audit';
const menuOpen = (name) => page.evaluate((n) => !document.getElementById('menu_' + n).hidden, name);
const visibleMenus = () => page.evaluate(() => ['file', 'edit', 'view', 'help'].filter((n) => !document.getElementById('menu_' + n).hidden));

try {
  mkdirSync(shotDir, { recursive: true });
  await page.goto(base + 'index.html');
  await page.evaluate(() => { const t = document.getElementById('advancedSettingsToggle'); if (t && !t.checked) { t.checked = true; t.dispatchEvent(new Event('change', { bubbles: true })); } }); // advanced tabs live behind Advanced settings now
  await page.waitForFunction(() => document.body.dataset.ready === '1', null, { timeout: 15000 }).catch(() => {});
  await page.waitForTimeout(500);

  // 1. Menu strip
  const labels = await page.$$eval('#menuBar .menubtn', (els) => els.map((e) => e.textContent.trim()));
  check('menu_strip_has_file_edit_view_help', labels.join(',') === 'File,Edit,View,Help', labels.join(','));
  const beside = await page.evaluate(() => { const b = document.querySelector('.brand').getBoundingClientRect(); const m = document.getElementById('menuBar').getBoundingClientRect(); const t = document.querySelector('.topbar').getBoundingClientRect(); return m.left >= b.right - 1 && Math.abs((m.top + m.height / 2) - (t.top + t.height / 2)) < 6 && t.height <= 44; });
  check('menu_strip_sits_beside_title_in_topbar', beside);

  await page.click('#menuBar [data-menu="file"]');
  const fileItems = await page.$$eval('#menu_file [data-menuact] span', (els) => els.map((e) => e.textContent.trim()));
  check('file_menu_opens_with_expected_items', (await menuOpen('file')) && ['Open STL/OBJ...', 'Load Sample', 'Open Project (.supproj)...', 'Save Project (.supproj)', 'Export .3MF', 'Export Combined STL', 'Export Part + Supports STL'].every((x) => fileItems.includes(x)), fileItems.join(' | '));
  await page.keyboard.press('Escape');
  check('escape_closes_file_menu', (await visibleMenus()).length === 0);
  await page.click('#menuBar [data-menu="edit"]');
  const editItems = await page.$$eval('#menu_edit [data-menuact] span', (els) => els.map((e) => e.textContent.trim()));
  check('edit_menu_opens_with_expected_items', (await menuOpen('edit')) && ['Undo', 'Redo', 'Duplicate', 'Duplicate Array...', 'Mirror X', 'Mirror Y', 'Mirror Z', 'Lay Flat', 'One-Click Prep', 'Clear Plate'].every((x) => editItems.includes(x)), editItems.join(' | '));
  await page.mouse.click(720, 500);
  check('click_outside_closes_edit_menu', (await visibleMenus()).length === 0);
  await page.click('#menuBar [data-menu="view"]');
  await page.hover('#menuBar [data-menu="help"]');
  check('hover_switches_open_menu', (await visibleMenus()).join(',') === 'help', (await visibleMenus()).join(','));
  await page.keyboard.press('Escape');

  // Load sample
  await page.click('#sampleBtn');
  await page.waitForFunction(() => document.querySelectorAll('#objList li[data-id]').length >= 2, null, { timeout: 15000 });
  await page.waitForFunction(() => window.SupportStudio.state.slice && window.SupportStudio.state.slice.nLayers > 0, null, { timeout: 60000 });
  await page.waitForTimeout(800);

  // View > Front
  await page.keyboard.press('Home');
  await page.waitForTimeout(300);
  const camBefore = await page.evaluate(() => window.SupportStudio.view.camera.position.toArray());
  await page.click('#menuBar [data-menu="view"]');
  console.log('DBG view open', await menuOpen('view'), JSON.stringify(await page.$eval('#menu_view [data-menuact="front"]', e => { const r = e.getBoundingClientRect(); const h = document.elementFromPoint(r.x + r.width/2, r.y + r.height/2); return [r.x, r.y, r.width, r.height, h && (h.id || h.className || h.tagName)]; })));
  await page.click('#menu_view [data-menuact="front"]');
  console.log('DBG after front', await page.evaluate(() => document.getElementById('viewport').dataset.view), await visibleMenus());
  await page.waitForTimeout(500);
  const camFront = await page.evaluate(() => window.SupportStudio.view.camera.position.toArray());
  const tgt = await page.evaluate(() => window.SupportStudio.view.controls.target.toArray());
  const frontView = await page.evaluate(() => document.getElementById('viewport').dataset.view);
  const frontOk = frontView === 'front';
  check('view_menu_front_sets_front_camera', frontOk && (await visibleMenus()).length === 0, 'cam ' + camFront.map((v) => v.toFixed(1)).join(',') + ' target ' + tgt.map((v) => v.toFixed(1)).join(',') + ' before ' + camBefore.map((v) => v.toFixed(1)).join(','));

  // View > supports tips only, then back to opaque
  await page.click('#menuBar [data-menu="view"]');
  await page.click('#menu_view [data-menuact="supTips"]');
  const tipsMode = await page.evaluate(() => window.SupportStudio.view.supportVis());
  await page.click('#menuBar [data-menu="view"]');
  await page.click('#menu_view [data-menuact="supOpaque"]');
  check('view_menu_support_visibility_modes', tipsMode === 'tips' && (await page.evaluate(() => window.SupportStudio.view.supportVis())) === 'opaque', tipsMode);

  // Edit > Mirror X
  const partId = await page.evaluate(() => window.SupportStudio.state.objects.find((o) => o.role === 'part').id);
  const posHash = (id) => page.evaluate((id) => { const o = window.SupportStudio.state.objects.find((q) => q.id === id); let h = 0; for (let i = 0; i < o.positions.length; i++) h = (h * 31 + Math.round(o.positions[i] * 1000)) % 2147483647; return h; }, id);
  const mir0 = await posHash(partId);
  await page.evaluate((id) => { const li = document.querySelector('#objList li[data-id="' + id + '"]'); if (li) li.click(); }, partId);
  await page.waitForTimeout(200);
  await page.click('#menuBar [data-menu="edit"]');
  await page.click('#menu_edit [data-menuact="mirrorX"]');
  await page.waitForTimeout(400);
  const mir1 = await posHash(partId);
  check('edit_menu_mirror_x_changes_part', mir0 !== mir1, mir0 + ' -> ' + mir1);
  await page.keyboard.press('Control+z');
  await page.waitForTimeout(400);
  const mir2 = await posHash(partId);
  check('edit_menu_mirror_x_is_undoable', mir2 === mir0);

  // File menu screenshot with menu open
  await page.keyboard.press('Home');
  await page.click('#menuBar [data-menu="file"]');
  await page.waitForTimeout(200);
  await page.screenshot({ path: path.join(shotDir, 'stage5_after_1440.png') });

  // OBJ open through the file input
  const obj = 'o cube\nv 0 0 0\nv 10 0 0\nv 10 10 0\nv 0 10 0\nv 0 0 10\nv 10 0 10\nv 10 10 10\nv 0 10 10\nf 1 3 2\nf 1 4 3\nf 5 6 7\nf 5 7 8\nf 1 2 6\nf 1 6 5\nf 2 3 7\nf 2 7 6\nf 3 4 8\nf 3 8 7\nf 4 1 5\nf 4 5 8\n';
  const objPath = '/tmp/stage5_cube.obj';
  writeFileSync(objPath, obj);
  const n0 = await page.evaluate(() => window.SupportStudio.state.objects.length);
  await page.setInputFiles('#fileIn', objPath);
  await page.waitForTimeout(1500);
  const n1 = await page.evaluate(() => window.SupportStudio.state.objects.length);
  const objTris = await page.evaluate(() => { const o = window.SupportStudio.state.objects[window.SupportStudio.state.objects.length - 1]; return o ? o.positions.length / 9 : 0; });
  check('open_obj_file_loads_mesh', n1 === n0 + 1 && objTris === 12, 'objects ' + n0 + ' -> ' + n1 + ', triangles ' + objTris);

  // 2. Shortcut sheet (fresh sample so the sheet is shown over a clean studio)
  await page.evaluate(() => document.getElementById('sampleBtn').click());
  await page.waitForFunction(() => document.querySelectorAll('#objList li[data-id]').length >= 2, null, { timeout: 15000 });
  await page.waitForTimeout(2500);
  await page.keyboard.press('Home');
  await page.evaluate(() => document.activeElement && document.activeElement.blur());
  await page.keyboard.press('?');
  await page.waitForTimeout(200);
  const groups = await page.$$eval('#shortcutGrid .shortcutgroup h3', (els) => els.map((e) => e.textContent.trim()));
  const rows = await page.$$eval('#shortcutGrid .shortcutrow', (els) => els.length);
  check('question_mark_opens_shortcut_sheet', await page.isVisible('#shortcutModal'), groups.join(','));
  check('shortcut_sheet_grouped', ['Tools', 'Transform', 'Camera & View', 'History'].every((g) => groups.includes(g)) && rows >= 20, groups.join(',') + ', rows ' + rows);
  await page.screenshot({ path: path.join(shotDir, 'stage5_shortcuts_modal.png') });
  await page.keyboard.press('Escape');
  check('escape_closes_shortcut_sheet', !(await page.isVisible('#shortcutModal')));
  console.log('DBG before help', await page.evaluate(() => document.activeElement.tagName + '#' + document.activeElement.id), await visibleMenus());
  await page.click('#menuBar [data-menu="help"]');
  console.log('DBG after help click', await visibleMenus(), await page.evaluate(() => { const r = document.querySelector('#menuBar [data-menu="help"]').getBoundingClientRect(); const h = document.elementFromPoint(r.x + r.width/2, r.y + r.height/2); return h && (h.id || h.className || h.tagName); }));
  await page.click('#menu_help [data-menuact="shortcuts"]');
  check('help_menu_opens_shortcut_sheet', await page.isVisible('#shortcutModal'));
  await page.keyboard.press('?');
  check('question_mark_toggles_shortcut_sheet_closed', !(await page.isVisible('#shortcutModal')));
  await page.keyboard.press('?');
  await page.mouse.click(20, 880);
  check('backdrop_click_closes_shortcut_sheet', !(await page.isVisible('#shortcutModal')));
  await page.click('#menuBar [data-menu="help"]');
  await page.click('#menu_help [data-menuact="about"]');
  const aboutOpen = await page.isVisible('#aboutModal');
  await page.keyboard.press('Escape');
  check('help_menu_about_opens_and_escape_closes', aboutOpen && !(await page.isVisible('#aboutModal')));
  await page.click('#selPlateX').catch(() => {});
  await page.keyboard.type('?');
  const typed = await page.isVisible('#shortcutModal');
  await page.evaluate(() => document.activeElement && document.activeElement.blur());
  check('question_mark_ignored_while_typing', !typed);

  // 3. Stiffness jump sync on generated D45
  await page.evaluate(() => document.getElementById('sampleBtn').click());
  await page.waitForFunction(() => document.querySelectorAll('#objList li[data-id]').length >= 2, null, { timeout: 15000 });
  await page.waitForTimeout(1500);
  await page.click('[data-tab="supports"]');
  await page.click('#supportHost [data-act="generate"]');
  await page.waitForFunction(() => window.SupportStudio.generated && window.SupportStudio.generated.result && window.SupportStudio.generated.support && window.SupportStudio.state.objects.includes(window.SupportStudio.generated.support), null, { timeout: 180000 });
  await page.waitForTimeout(2500);
  const statsText = await page.evaluate(() => { const dts = [...document.querySelectorAll('#supportHost dt')]; const dds = [...document.querySelectorAll('#supportHost dd')]; const i = dts.findIndex((d) => /Part stiffness jumps/.test(d.textContent)); return i >= 0 ? dds[i].textContent.trim() : ''; });
  const statsCount = parseInt(statsText, 10) || 0;
  await page.click('#readyChip');
  await page.waitForTimeout(300);
  const popVal = await page.$eval('#readyPop [data-ready="jumps"] .rr-val', (e) => e.textContent.trim());
  const popCount = parseInt(popVal, 10) || 0;
  await page.keyboard.press('Escape');
  await page.click('[data-tab="supports"]');
  await page.waitForTimeout(400);
  const jumpRows = await page.$$eval('#supportRiskHost [data-risk="jump"]', (els) => els.map((e) => e.textContent.trim()));
  const drawerTxt = await page.evaluate(() => document.querySelector('.drawerbar').textContent);
  check('stiffness_stats_report_two_or_more_jumps', statsCount >= 2, statsText);
  check('readiness_popover_jump_count_matches_stats', popCount === statsCount && popCount >= 2, 'popover "' + popVal + '", stats "' + statsText + '", drawer "' + drawerTxt.replace(/\s+/g, ' ').trim() + '"');
  check('stiffness_jump_list_matches_stats', jumpRows.length === statsCount && jumpRows.some((t) => /7(\.0)? to 15/.test(t)) && jumpRows.some((t) => /74(\.0)? to 85/.test(t)), jumpRows.join(' | '));
  if (jumpRows.length) {
    const fc0 = await page.evaluate(() => window.SupportStudio.stage4.flyCount());
    await page.click('#supportRiskHost [data-risk="jump"]');
    await page.waitForTimeout(900);
    const fc1 = await page.evaluate(() => window.SupportStudio.stage4.flyCount());
    const cam = await page.evaluate(() => window.SupportStudio.stage4.camera());
    const lf = await page.evaluate(() => window.SupportStudio.stage4.lastFly());
    const inBand = lf && ((lf.z >= 6 && lf.z <= 16) || (lf.z >= 73 && lf.z <= 86));
    check('click_stiffness_jump_row_flies_to_band', fc1 === fc0 + 1 && Math.abs(cam.target[2] - lf.z) < 0.05 && inBand, 'target z ' + cam.target[2].toFixed(2) + ', fly z ' + (lf ? lf.z.toFixed(2) : 'none'));
  } else {
    check('click_stiffness_jump_row_flies_to_band', false, 'no rows');
  }

  // One-Click Prep on a fresh sample keeps things working
  await page.evaluate(() => document.getElementById('sampleBtn').click());
  await page.waitForFunction(() => document.querySelectorAll('#objList li[data-id]').length >= 2, null, { timeout: 15000 });
  await page.waitForTimeout(1500);
  await page.click('#menuBar [data-menu="edit"]');
  await page.click('#menu_edit [data-menuact="prep"]');
  await page.waitForFunction(() => { const b = document.getElementById('autoRunBanner'); return b && !b.hidden && /ready|Could not/.test(b.textContent); }, null, { timeout: 240000 }).catch(() => {});
  const prep = await page.evaluate(() => ({ banner: document.getElementById('autoRunBanner').textContent.replace(/\s+/g, ' ').trim(), gen: Boolean(window.SupportStudio.generated && window.SupportStudio.generated.support && window.SupportStudio.state.objects.includes(window.SupportStudio.generated.support)), jumps: window.SupportStudio.stage5.jumpBands().length }));
  check('one_click_prep_generates_supports', prep.gen && /ready/.test(prep.banner), prep.banner + ', jumps ' + prep.jumps);

  // Export menu entries produce downloads
  const dl = page.waitForEvent('download', { timeout: 15000 }).catch(() => null);
  await page.click('#menuBar [data-menu="file"]');
  await page.click('#menu_file [data-menuact="exportCombined"]');
  const d1 = await dl;
  check('file_menu_export_combined_stl_downloads', Boolean(d1) && /combined\.stl$/.test(d1.suggestedFilename()), d1 ? d1.suggestedFilename() : 'no download');
  const dl2 = page.waitForEvent('download', { timeout: 15000 }).catch(() => null);
  await page.click('#menuBar [data-menu="file"]');
  await page.click('#menu_file [data-menuact="export3mf"]');
  const d2 = await dl2;
  check('file_menu_export_3mf_downloads', Boolean(d2) && /\.3mf$/.test(d2.suggestedFilename()), d2 ? d2.suggestedFilename() : 'no download');
  const tucked = await page.evaluate(() => { const d = document.querySelector('#supportHost details.supmoreexports'); return d ? { found: true, open: d.open, has: Boolean(d.querySelector('[data-act="exportAll"]')) } : { found: false }; });
  check('supports_panel_exports_tucked_in_details', tucked.found && !tucked.open && tucked.has, JSON.stringify(tucked));

  // 4. Mobile
  const mob = await browser.newPage({ viewport: { width: 390, height: 844 }, isMobile: true, hasTouch: true });
  watch(mob);
  await mob.goto(base + 'index.html');
  await mob.evaluate(() => { const t = document.getElementById('advancedSettingsToggle'); if (t && !t.checked) { t.checked = true; t.dispatchEvent(new Event('change', { bubbles: true })); } }); // advanced tabs live behind Advanced settings now
  await mob.waitForFunction(() => document.body.dataset.ready === '1', null, { timeout: 15000 }).catch(() => {});
  await mob.evaluate(() => document.getElementById('sampleBtn').click());
  await mob.waitForFunction(() => document.querySelectorAll('#objList li[data-id]').length >= 2, null, { timeout: 15000 });
  await mob.waitForTimeout(3500);
  const mm = await mob.evaluate(() => {
    const r = (s) => { const e = document.querySelector(s); const b = e.getBoundingClientRect(); return { x: b.x, y: b.y, w: b.width, h: b.height, bottom: b.bottom }; };
    const side = document.querySelector('.side');
    const cs = getComputedStyle(side);
    return { top: r('.topbar'), vp: r('#viewport'), side: r('.side'), sideTransform: cs.transform, inspectorOff: document.body.classList.contains('inspector-off'), scrollH: document.documentElement.scrollHeight, menuBtn: r('#mobileMenuBtn'), title: r('.title'), titleText: document.querySelector('.title').textContent };
  });
  check('mobile_topbar_compact', mm.top.h <= 96, 'topbar ' + mm.top.h.toFixed(0) + ' px');
  check('mobile_viewport_dominant', mm.vp.h >= 0.45 * 844 && mm.vp.y < 844 * 0.4, 'viewport y ' + mm.vp.y.toFixed(0) + ', h ' + mm.vp.h.toFixed(0) + ' (' + (100 * mm.vp.h / 844).toFixed(1) + '%)');
  check('mobile_inspector_collapsed_by_default', mm.inspectorOff && mm.side.y >= 840, 'side y ' + mm.side.y.toFixed(0) + ', transform ' + mm.sideTransform);
  await mob.screenshot({ path: path.join(shotDir, 'stage5_mobile_390.png') });
  await mob.click('#inspectorToggleBtn');
  await mob.waitForTimeout(600);
  const sheet = await mob.evaluate(() => { const b = document.querySelector('.side').getBoundingClientRect(); return { y: b.y, bottom: b.bottom, off: document.body.classList.contains('inspector-off'), radius: getComputedStyle(document.querySelector('.side')).borderTopLeftRadius }; });
  check('mobile_inspector_opens_as_bottom_sheet', !sheet.off && sheet.y > 150 && sheet.y < 844 && sheet.bottom >= 840, 'sheet y ' + sheet.y.toFixed(0) + ', bottom ' + sheet.bottom.toFixed(0));
  await mob.screenshot({ path: path.join(shotDir, 'stage5_mobile_sheet.png') });
  await mob.click('#inspectorToggleBtn');
  await mob.waitForTimeout(600);
  const closed = await mob.evaluate(() => document.querySelector('.side').getBoundingClientRect().y);
  check('mobile_inspector_closes_again', closed >= 840, 'side y ' + closed.toFixed(0));
  await mob.click('#mobileMenuBtn');
  const mobMenu = await mob.evaluate(() => ({ file: !document.getElementById('menu_file').hidden, sw: getComputedStyle(document.querySelector('#menu_file .mobilemenuswitch')).display }));
  await mob.click('#menu_file [data-menuswitch="view"]');
  const mobView = await mob.evaluate(() => !document.getElementById('menu_view').hidden && document.getElementById('menu_file').hidden);
  await mob.keyboard.press('Escape');
  check('mobile_menu_button_opens_menus_and_switches', mobMenu.file && mobMenu.sw !== 'none' && mobView, JSON.stringify(mobMenu) + ', view ' + mobView);

  check('no_runtime_errors', errors.length === 0, errors.slice(0, 5).join(' | '));
  const md5 = createHash('md5').update(readFileSync(path.join(webRoot, 'README.md'))).digest('hex');
  check('readme_untouched', md5 === '28a3433f36d2cd7d6207d8c30f74426c', md5);
  const files = ['index.html', 'app.js', 'style.css', 'support_ui.js', 'support_worker.js'];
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
