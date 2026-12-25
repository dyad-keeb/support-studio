// verify_mobile_ux.mjs - mobile orbit without moving the model, one Inspector toggle, draggable sticky sheet grabber.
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

const port = 8847;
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
const box = path.join(webRoot, 'samples', 'ripple_case_right_D45_part.stl');
const ready = (page) => page.waitForFunction(() => document.body.dataset.ready === '1', null, { timeout: 20000 });
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

async function inspectorToggles(page) {
  return page.evaluate(() => {
    const vis = (e) => { const r = e.getBoundingClientRect(); const cs = getComputedStyle(e); return r.width > 0 && r.height > 0 && cs.visibility !== 'hidden' && cs.display !== 'none' && Number(cs.opacity) !== 0; };
    const out = [];
    for (const b of document.querySelectorAll('button, [role="button"]')) {
      const label = ((b.textContent || '') + ' ' + (b.getAttribute('aria-label') || '') + ' ' + (b.title || '')).toLowerCase();
      if (!label.includes('inspector')) continue;
      if (!vis(b)) continue;
      // a close-only chevron inside the open sheet does not activate/open the inspector
      if (b.id === 'inspectorCloseBtn') continue;
      out.push(b.id || b.className);
    }
    return { ids: out, rail: Boolean(document.getElementById('railInspectorBtn')) };
  });
}

async function touchDrag(cdp, x0, y0, x1, y1, steps = 12, holdMs = 16) {
  await cdp.send('Input.dispatchTouchEvent', { type: 'touchStart', touchPoints: [{ x: x0, y: y0, id: 1 }] });
  for (let i = 1; i <= steps; i++) {
    const t = i / steps;
    await cdp.send('Input.dispatchTouchEvent', { type: 'touchMove', touchPoints: [{ x: x0 + (x1 - x0) * t, y: y0 + (y1 - y0) * t, id: 1 }] });
    await sleep(holdMs);
  }
  await cdp.send('Input.dispatchTouchEvent', { type: 'touchEnd', touchPoints: [] });
  await sleep(350);
}

const pose = (page) => page.evaluate(() => {
  const o = window.SupportStudio.state.objects[0];
  return { off: o ? o.user.offset.slice() : null, rot: o ? o.user.rot.slice() : null, cam: window.SupportStudio.stage4.camera(), tool: window.SupportStudio.stage4.tool() };
});
const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);

try {
  mkdirSync(shotDir, { recursive: true });

  // Desktop: exactly one visible Inspector toggle
  const desk = await browser.newPage({ viewport: { width: 1440, height: 900 } });
  watch(desk);
  await desk.goto(base + 'index.html');
  await ready(desk);
  await desk.waitForTimeout(500);
  const dt = await inspectorToggles(desk);
  check('desktop_one_inspector_toggle', dt.ids.length === 1 && dt.ids[0] === 'inspectorToggleBtn' && !dt.rail, JSON.stringify(dt));
  await desk.click('#inspectorToggleBtn');
  await desk.waitForTimeout(300);
  const dOff = await desk.evaluate(() => ({ off: document.body.classList.contains('inspector-off'), pressed: document.getElementById('inspectorToggleBtn').getAttribute('aria-pressed'), handle: getComputedStyle(document.getElementById('sheetHandle')).display }));
  await desk.click('#inspectorToggleBtn');
  await desk.waitForTimeout(300);
  const dOn = await desk.evaluate(() => ({ off: document.body.classList.contains('inspector-off'), pressed: document.getElementById('inspectorToggleBtn').getAttribute('aria-pressed'), sideW: document.querySelector('.side').getBoundingClientRect().width, bodyDisplay: getComputedStyle(document.getElementById('sheetBody')).display }));
  check('desktop_inspector_button_toggles_and_handle_hidden', dOff.off && dOff.pressed === 'false' && dOff.handle === 'none' && !dOn.off && dOn.pressed === 'true' && dOn.sideW > 200 && dOn.bodyDisplay === 'contents', JSON.stringify({ dOff, dOn }));
  await desk.close();

  // Mobile
  const mob = await browser.newPage({ viewport: { width: 390, height: 844 }, isMobile: true, hasTouch: true, deviceScaleFactor: 2 });
  watch(mob);
  const cdp = await mob.context().newCDPSession(mob);
  await mob.goto(base + 'index.html');
  await ready(mob);
  await mob.waitForTimeout(600);

  const mt = await inspectorToggles(mob);
  check('mobile_one_inspector_toggle_when_closed', mt.ids.length === 1 && mt.ids[0] === 'inspectorToggleBtn' && !mt.rail, JSON.stringify(mt));

  await mob.setInputFiles('#sfFileIn', box);
  await mob.waitForFunction(() => window.SupportStudio.state.objects.length > 0, null, { timeout: 20000 });
  await mob.waitForTimeout(1200);

  // Find a screen point on the model
  const pt = await mob.evaluate(() => {
    const c = document.querySelector('canvas');
    const r = c.getBoundingClientRect();
    const pick = window.SupportStudio.pickPartFromEvent;
    const cx = r.left + r.width / 2, cy = r.top + r.height / 2;
    if (pick({ clientX: cx, clientY: cy })) return { x: cx, y: cy };
    for (let y = r.top + 10; y < r.bottom - 10; y += 6) for (let x = r.left + 10; x < r.right - 10; x += 6) if (pick({ clientX: x, clientY: y })) return { x, y };
    return null;
  });
  check('model_point_found_on_canvas', Boolean(pt), JSON.stringify(pt));

  const p0 = await pose(mob);
  check('select_tool_active_by_default', p0.tool === 'select', p0.tool);
  await touchDrag(cdp, pt.x, pt.y, pt.x + 70, pt.y + 45);
  const p1 = await pose(mob);
  const moved = p0.off && p1.off ? Math.max(...p0.off.map((v, i) => Math.abs(v - p1.off[i]))) : NaN;
  const camMoved = dist(p0.cam.position, p1.cam.position);
  check('touch_drag_on_model_in_select_moves_model_0mm', moved === 0, 'max offset change ' + moved.toFixed(3) + ' mm, before ' + JSON.stringify(p0.off) + ' after ' + JSON.stringify(p1.off));
  check('touch_drag_on_model_in_select_orbits_camera', camMoved > 1, 'camera moved ' + camMoved.toFixed(2));

  // Tap still selects (no crash), and Move tool body drag also does not move the model on touch
  await mob.click('#toolRail [data-tool="move"]');
  await mob.waitForTimeout(400);
  const m0 = await pose(mob);
  const pt2 = await mob.evaluate(() => {
    const c = document.querySelector('canvas'); const r = c.getBoundingClientRect();
    return { x: r.left + r.width / 2, y: r.top + r.height / 2 };
  });
  // drag starting on the model but away from gizmo center handles: use a point on the model offset from center
  await touchDrag(cdp, pt.x - 30, pt.y + 10, pt.x + 30, pt.y + 40);
  const m1 = await pose(mob);
  const movedM = Math.max(...m0.off.map((v, i) => Math.abs(v - m1.off[i])));
  check('touch_drag_on_model_body_in_move_moves_model_0mm', movedM === 0, 'tool ' + m1.tool + ', max offset change ' + movedM.toFixed(3) + ' mm, camera moved ' + dist(m0.cam.position, m1.cam.position).toFixed(2));
  await mob.click('#toolRail [data-tool="select"]');
  await mob.waitForTimeout(300);

  // Two-finger pinch should not move the model either
  const t0 = await pose(mob);
  await cdp.send('Input.dispatchTouchEvent', { type: 'touchStart', touchPoints: [{ x: pt.x - 20, y: pt.y, id: 1 }, { x: pt.x + 20, y: pt.y, id: 2 }] });
  for (let i = 1; i <= 8; i++) await cdp.send('Input.dispatchTouchEvent', { type: 'touchMove', touchPoints: [{ x: pt.x - 20 - i * 5, y: pt.y + i * 2, id: 1 }, { x: pt.x + 20 + i * 5, y: pt.y + i * 2, id: 2 }] });
  await cdp.send('Input.dispatchTouchEvent', { type: 'touchEnd', touchPoints: [] });
  await sleep(400);
  const t1 = await pose(mob);
  const movedT = Math.max(...t0.off.map((v, i) => Math.abs(v - t1.off[i])));
  check('two_finger_pinch_moves_model_0mm', movedT === 0, 'max offset change ' + movedT.toFixed(3) + ' mm');

  // Open inspector sheet
  await mob.click('#inspectorToggleBtn');
  await mob.waitForTimeout(600);
  const mt2 = await inspectorToggles(mob);
  check('mobile_one_inspector_toggle_when_open', mt2.ids.length === 1 && mt2.ids[0] === 'inspectorToggleBtn', JSON.stringify(mt2));
  const s0 = await mob.evaluate(() => {
    const side = document.querySelector('.side').getBoundingClientRect();
    const h = document.getElementById('sheetHandle').getBoundingClientRect();
    return { sideY: side.y, sideH: side.height, handleY: h.y, handleH: h.height, off: document.body.classList.contains('inspector-off'), pressed: document.getElementById('inspectorToggleBtn').getAttribute('aria-pressed') };
  });
  check('mobile_sheet_opens_with_handle', !s0.off && s0.pressed === 'true' && s0.handleH >= 24 && Math.abs(s0.handleY - s0.sideY) < 3, JSON.stringify(s0));
  await mob.screenshot({ path: path.join(shotDir, 'mobile_ux_sheet_half_390.png') });

  // Scroll inspector content to the bottom; handle must stay put
  await mob.evaluate(() => { document.getElementById('advancedSettingsToggle').click(); });
  await mob.waitForTimeout(300);
  const scr = await mob.evaluate(async () => {
    const body = document.getElementById('sheetBody');
    const before = document.getElementById('sheetHandle').getBoundingClientRect().y;
    body.scrollTop = body.scrollHeight;
    await new Promise((r) => setTimeout(r, 300));
    const after = document.getElementById('sheetHandle').getBoundingClientRect().y;
    return { before, after, scrollTop: body.scrollTop, scrollable: body.scrollHeight > body.clientHeight + 5, sideScroll: document.querySelector('.side').scrollTop };
  });
  check('sheet_handle_static_while_inspector_scrolls', scr.scrollable && scr.scrollTop > 20 && Math.abs(scr.after - scr.before) < 0.5 && scr.sideScroll === 0, JSON.stringify(scr));
  await mob.evaluate(() => { document.getElementById('sheetBody').scrollTop = 0; document.getElementById('advancedSettingsToggle').click(); });
  await mob.waitForTimeout(300);

  const handleCenter = async () => mob.evaluate(() => { const h = document.getElementById('sheetHandle').getBoundingClientRect(); return { x: h.x + h.width / 2, y: h.y + h.height / 2 }; });
  const sheetH = () => mob.evaluate(() => document.querySelector('.side').getBoundingClientRect().height);

  // Drag handle up -> taller
  let hc = await handleCenter();
  const hBeforeUp = await sheetH();
  await touchDrag(cdp, hc.x, hc.y, hc.x, hc.y - 200, 14, 30);
  const hAfterUp = await sheetH();
  check('drag_handle_up_increases_sheet_height', hAfterUp > hBeforeUp + 100, hBeforeUp.toFixed(0) + ' -> ' + hAfterUp.toFixed(0));
  await mob.screenshot({ path: path.join(shotDir, 'mobile_ux_sheet_tall_390.png') });

  // Drag handle down moderately -> shorter, still open
  hc = await handleCenter();
  await touchDrag(cdp, hc.x, hc.y, hc.x, hc.y + 220, 14, 40);
  const hAfterDown = await sheetH();
  const stillOpen = await mob.evaluate(() => !document.body.classList.contains('inspector-off'));
  check('drag_handle_down_reduces_sheet_height', stillOpen && hAfterDown < hAfterUp - 100, hAfterUp.toFixed(0) + ' -> ' + hAfterDown.toFixed(0) + ', open ' + stillOpen);

  // Drag handle down to the bottom -> dismiss
  hc = await handleCenter();
  await touchDrag(cdp, hc.x, hc.y, hc.x, 840, 16, 40);
  await mob.waitForTimeout(400);
  const dis = await mob.evaluate(() => {
    const side = document.querySelector('.side').getBoundingClientRect();
    return { off: document.body.classList.contains('inspector-off'), pressed: document.getElementById('inspectorToggleBtn').getAttribute('aria-pressed'), sideY: side.y };
  });
  check('drag_handle_to_bottom_dismisses_sheet', dis.off && dis.pressed === 'false' && dis.sideY >= 840, JSON.stringify(dis));
  await mob.screenshot({ path: path.join(shotDir, 'mobile_ux_dismissed_390.png') });

  // Reopen returns to default height and the top button still closes it
  await mob.click('#inspectorToggleBtn');
  await mob.waitForTimeout(600);
  const re = await mob.evaluate(() => ({ off: document.body.classList.contains('inspector-off'), h: document.querySelector('.side').getBoundingClientRect().height }));
  check('reopen_after_dismiss_restores_default_height', !re.off && Math.abs(re.h - s0.sideH) < 2, JSON.stringify(re));
  await mob.click('#inspectorToggleBtn');
  await mob.waitForTimeout(500);
  check('top_inspector_button_closes_sheet', await mob.evaluate(() => document.body.classList.contains('inspector-off')));

  const overflow = await mob.evaluate(() => document.documentElement.scrollWidth > window.innerWidth);
  check('mobile_no_horizontal_overflow', !overflow);

  check('no_runtime_errors', errors.length === 0, errors.slice(0, 5).join(' | '));
  const md5 = createHash('md5').update(readFileSync(path.join(webRoot, 'README.md'))).digest('hex');
  check('readme_untouched', md5 === '28a3433f36d2cd7d6207d8c30f74426c', md5);
  const asciiBad = ['app.js', 'index.html', 'style.css'].filter((f) => /[^\x00-\x7F]/.test(readFileSync(path.join(webRoot, f), 'utf8')));
  check('ascii_only_sources', asciiBad.length === 0, asciiBad.join(','));
} catch (e) {
  check('script_completed', false, e.stack || String(e));
} finally {
  await browser.close();
  server.kill();
}
console.log('\n' + pass + ' passed, ' + fail + ' failed');
process.exit(fail ? 1 : 0);
