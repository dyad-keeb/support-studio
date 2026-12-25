// verify_ui_stage1.mjs - UI Stage 1: studio shell, contextual options bar, shortcuts, global undo history.
// Headless Chrome against the local server. Target < 20 s.
import { chromium } from '/tmp/pw/node_modules/playwright-core/index.mjs';
import { spawn } from 'node:child_process';
import { existsSync, mkdirSync, readFileSync } from 'node:fs';
import { createHash } from 'node:crypto';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, '..');
const t0 = Date.now();
let pass = 0, fail = 0;
const check = (name, ok, detail = '') => { ok ? pass++ : fail++; console.log((ok ? 'PASS ' : 'FAIL ') + name + (detail ? ' - ' + detail : '')); };

const port = 8793;
const server = spawn(process.execPath, [path.join(webRoot, 'serve.mjs'), String(port)], { cwd: webRoot, stdio: 'ignore' });
const base = 'http://127.0.0.1:' + port + '/';
for (let i = 0; i < 50; i++) { try { const r = await fetch(base); if (r.ok) break; } catch {} await new Promise((r) => setTimeout(r, 100)); }

const browser = await chromium.launch({ executablePath: ['/opt/google/chrome/chrome', '/usr/bin/google-chrome'].find(existsSync), args: ['--no-sandbox', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
const errors = [];
page.on('pageerror', (e) => errors.push('pageerror: ' + e.message));
page.on('console', (m) => { if (m.type() === 'error' && !/favicon/i.test(m.text() + ' ' + (m.location()?.url || ''))) errors.push('console: ' + m.text()); });
page.on('response', (r) => { if (r.status() >= 400 && !/favicon/i.test(r.url())) errors.push('http ' + r.status() + ' ' + r.url()); });

try {
  console.log('t launch', Date.now() - t0);
  await page.goto(base + 'index.html');
  await page.waitForFunction(() => document.body.dataset.ready === '1', null, { timeout: 15000 }).catch(() => {});
  await page.click('#sampleBtn');
  await page.waitForFunction(() => document.querySelectorAll('#objList li[data-id]').length >= 2, null, { timeout: 15000 });
  await page.waitForTimeout(800);

  const canvasPct = () => page.evaluate(() => { const r = document.getElementById('view3d').getBoundingClientRect(); return r.width * r.height / (window.innerWidth * window.innerHeight) * 100; });
  console.log('t loaded', Date.now() - t0);
  const pctDefault = await canvasPct();
  check('canvas_area_default_at_least_70pct', pctDefault >= 70, pctDefault.toFixed(1) + '%');
  const drawerClosed = await page.evaluate(() => !document.body.classList.contains('drawer-open') && document.getElementById('analysisDrawer').getBoundingClientRect().height === 0);
  check('bottom_drawer_collapsed_by_default', drawerClosed);

  const rail = await page.locator('#toolRail').boundingBox();
  const side = await page.locator('.side').boundingBox();
  check('tool_rail_on_left', rail && rail.x < 60, rail ? 'x ' + rail.x + ', w ' + rail.width : 'missing');
  check('inspector_on_right', side && side.x > 1000, side ? 'x ' + side.x + ', w ' + side.width : 'missing');

  const optState = () => page.evaluate(() => ({ tool: document.getElementById('optionsBar').dataset.tool, text: document.getElementById('optionsBar').innerText.replace(/\s+/g, ' ').trim() }));
  const seen = {};
  for (const [k, tool, needle] of [['v', 'select', 'Duplicate'], ['t', 'move', 'Drop to plate'], ['r', 'rotate', 'RX'], ['g', 'tag', 'Aesthetic']]) {
    await page.keyboard.press(k);
    await page.waitForTimeout(60);
    const s = await optState();
    seen[k] = s;
    check('options_bar_updates_for_' + k.toUpperCase(), s.tool === tool && s.text.includes(needle), s.tool + ': ' + s.text.slice(0, 80));
  }
  await page.keyboard.press('v');

  await page.keyboard.press('l');
  await page.waitForTimeout(60);
  const openH = await page.evaluate(() => document.getElementById('analysisDrawer').getBoundingClientRect().height);
  await page.keyboard.press('l');
  await page.waitForTimeout(60);
  const closedH = await page.evaluate(() => document.getElementById('analysisDrawer').getBoundingClientRect().height);
  check('L_toggles_bottom_drawer', openH > 100 && closedH === 0, 'open ' + Math.round(openH) + ' px, closed ' + Math.round(closedH) + ' px');

  const bodyText = await page.evaluate(() => document.body.innerText);
  check('local_preview_label_removed', !/Local preview/i.test(bodyText) && !(await page.$('.phase')));
  const apText = await page.evaluate(() => document.getElementById('autoPoseAnchor').innerText);
  check('autopose_hint_not_stale_after_load', !/Load a part to search for poses/.test(apText), apText.replace(/\s+/g, ' ').slice(-60));

  const snap = () => page.evaluate(() => ({
    n: document.querySelectorAll('#objList li[data-id]').length,
    rot: ['rotX', 'rotY', 'rotZ'].map((i) => document.getElementById(i).value).join(','),
    pos: ['posX', 'posY', 'posZ'].map((i) => document.getElementById(i).value).join(','),
    undoDisabled: document.getElementById('undoBtn').disabled,
    redoDisabled: document.getElementById('redoBtn').disabled,
  }));
  check('undo_redo_disabled_when_empty', (await snap()).undoDisabled && (await snap()).redoDisabled);

  // Pose change through the Move options bar
  await page.keyboard.press('r');
  const before = await snap();
  await page.click('[data-rot90="2"]');
  await page.waitForTimeout(80);
  const rotated = await snap();
  check('rotate_90_changes_pose', rotated.rot !== before.rot && !rotated.undoDisabled, before.rot + ' -> ' + rotated.rot);
  await page.keyboard.press('Control+z');
  await page.waitForTimeout(80);
  const undone = await snap();
  check('ctrl_z_undoes_pose_change', undone.rot === before.rot && undone.redoDisabled === false, undone.rot);
  await page.keyboard.press('Control+Shift+z');
  await page.waitForTimeout(80);
  const redone = await snap();
  check('ctrl_shift_z_redoes_pose_change', redone.rot === rotated.rot, redone.rot);
  await page.keyboard.press('Control+z');
  await page.waitForTimeout(80);

  // Move via options input
  await page.keyboard.press('t');
  await page.fill('#optPosX', '5');
  await page.press('#optPosX', 'Enter');
  await page.locator('#optPosX').evaluate((el) => el.dispatchEvent(new Event('change')));
  await page.evaluate(() => document.activeElement && document.activeElement.blur());
  await page.waitForTimeout(80);
  const moved = await snap();
  await page.keyboard.press('Control+z');
  await page.waitForTimeout(80);
  const moveUndone = await snap();
  check('move_input_undo', moved.pos.startsWith('5,') && moveUndone.pos === before.pos, moved.pos + ' -> ' + moveUndone.pos);

  // Typing in an input must not trigger tool shortcuts
  await page.focus('#optPosY');
  await page.keyboard.type('v');
  const toolWhileTyping = await page.evaluate(() => document.getElementById('optionsBar').dataset.tool);
  await page.fill('#optPosY', '0');
  await page.evaluate(() => document.activeElement && document.activeElement.blur());
  check('shortcuts_ignored_while_typing', toolWhileTyping === 'move', toolWhileTyping);

  // Duplicate and delete
  await page.keyboard.press('v');
  const n0 = (await snap()).n;
  await page.click('#optionsBar [data-cmd="dup"]');
  await page.waitForTimeout(80);
  const nDup = (await snap()).n;
  await page.keyboard.press('Control+z');
  await page.waitForTimeout(80);
  const nDupUndo = (await snap()).n;
  await page.keyboard.press('Control+Shift+z');
  await page.waitForTimeout(80);
  const nDupRedo = (await snap()).n;
  check('duplicate_undo_redo', nDup === n0 + 1 && nDupUndo === n0 && nDupRedo === n0 + 1, [n0, nDup, nDupUndo, nDupRedo].join(' -> '));
  await page.keyboard.press('Delete');
  await page.waitForTimeout(80);
  const nDel = (await snap()).n;
  await page.keyboard.press('Control+z');
  await page.waitForTimeout(80);
  const nDelUndo = (await snap()).n;
  await page.keyboard.press('Control+y');
  await page.waitForTimeout(80);
  const nDelRedo = (await snap()).n;
  check('delete_key_undo_redo', nDel === n0 && nDelUndo === n0 + 1 && nDelRedo === n0, [nDupRedo, nDel, nDelUndo, nDelRedo].join(' -> '));
  await page.keyboard.press('Control+z');
  await page.waitForTimeout(80);

  // Shortcuts for support tools and scale/mirror options
  const tools = {};
  for (const k of ['a', 'd', 'c', 's', 'm']) { await page.keyboard.press(k); tools[k] = (await optState()).tool; }
  check('support_and_stage3_tool_shortcuts', tools.a === 'add' && tools.d === 'delete' && tools.c === 'grade' && tools.s === 'scale' && tools.m === 'mirror', JSON.stringify(tools));
  await page.keyboard.press('v');

  // Screenshots
  mkdirSync('/workspace/ui_audit', { recursive: true });
  await page.waitForTimeout(200);
  await page.screenshot({ path: '/workspace/ui_audit/stage1_after_1440.png' });
  await page.keyboard.press('l');
  await page.waitForTimeout(700);
  await page.screenshot({ path: '/workspace/ui_audit/stage1_drawer_open.png' });
  await page.keyboard.press('l');
  await page.waitForTimeout(60);

  await page.keyboard.press('Tab');
  await page.waitForTimeout(200);
  const pctOff = await canvasPct();
  const sideHidden = await page.evaluate(() => document.querySelector('.side').getBoundingClientRect().width === 0);
  check('tab_collapses_inspector', sideHidden);
  check('canvas_area_inspector_collapsed_at_least_88pct', pctOff >= 88, pctOff.toFixed(1) + '%');
  await page.screenshot({ path: '/workspace/ui_audit/stage1_inspector_off_1440.png' });

  check('no_runtime_errors', errors.length === 0, errors.slice(0, 4).join(' | '));

  const md5 = createHash('md5').update(readFileSync(path.join(webRoot, 'README.md'))).digest('hex');
  check('readme_untouched', md5 === '28a3433f36d2cd7d6207d8c30f74426c', md5);
  const files = ['index.html', 'style.css', 'app.js', 'autopose_ui.js'].map((f) => readFileSync(path.join(webRoot, f), 'utf8')).join('');
  const nonAscii = [...files].filter((c) => c.charCodeAt(0) > 127);
  check('ascii_only_ui_and_code', nonAscii.length === 0, nonAscii.slice(0, 5).join(''));
  console.log('AREA default ' + pctDefault.toFixed(1) + '% inspector collapsed ' + pctOff.toFixed(1) + '%');
} catch (e) {
  check('suite_completed', false, e.message);
} finally {
  await browser.close();
  server.kill();
}
console.log('\n' + pass + '/' + (pass + fail) + ' passed in ' + ((Date.now() - t0) / 1000).toFixed(1) + ' s');
process.exit(fail ? 1 : 0);
