// verify_ui_stage2.mjs - UI Stage 2: camera presets, view cube, section cut, support visibility, X-ray, object visibility.
// Headless Chrome against the local server.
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

const port = 8796;
const server = spawn(process.execPath, [path.join(webRoot, 'serve.mjs'), String(port)], { cwd: webRoot, stdio: 'ignore' });
const base = 'http://127.0.0.1:' + port + '/';
for (let i = 0; i < 50; i++) { try { const r = await fetch(base); if (r.ok) break; } catch {} await new Promise((r) => setTimeout(r, 100)); }

const browser = await chromium.launch({ executablePath: ['/opt/google/chrome/chrome', '/usr/bin/google-chrome'].find(existsSync), args: ['--no-sandbox', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
const errors = [];
page.on('pageerror', (e) => errors.push('pageerror: ' + e.message));
page.on('console', (m) => { if (m.type() === 'error' && !/favicon/i.test(m.text() + ' ' + (m.location()?.url || ''))) errors.push('console: ' + m.text()); });
page.on('response', (r) => { if (r.status() >= 400 && !/favicon/i.test(r.url())) errors.push('http ' + r.status() + ' ' + r.url()); });

const camInfo = () => page.evaluate(() => {
  const v = window.SupportStudio.view;
  const c = v.camera, t = v.controls.target;
  const d = [c.position.x - t.x, c.position.y - t.y, c.position.z - t.z];
  const len = Math.hypot(...d);
  return { ortho: v.isOrtho(), type: c.isOrthographicCamera ? 'ortho' : 'persp', dir: d.map((x) => x / len), dist: len, pos: c.position.toArray(), target: t.toArray(), up: c.up.toArray() };
});
const secInfo = () => page.evaluate(() => window.SupportStudio.view.section());
const near = (a, b, eps = 0.02) => Math.abs(a - b) <= eps;
const dirClose = (d, e) => d.every((x, i) => Math.abs(x - e[i]) < 0.03);

try {
  await page.goto(base + 'index.html');
  await page.evaluate(() => { const t = document.getElementById('advancedSettingsToggle'); if (t && !t.checked) { t.checked = true; t.dispatchEvent(new Event('change', { bubbles: true })); } }); // advanced tabs live behind Advanced settings now
  await page.waitForFunction(() => document.body.dataset.ready === '1', null, { timeout: 15000 }).catch(() => {});
  await page.click('#sampleBtn');
  await page.waitForFunction(() => document.querySelectorAll('#objList li[data-id]').length >= 2, null, { timeout: 15000 });
  await page.waitForFunction(() => window.SupportStudio.state.slice && window.SupportStudio.state.slice.nLayers > 0, null, { timeout: 30000 });
  await page.waitForTimeout(600);

  // 1. Printer label
  const pr = await page.evaluate(() => {
    const sel = document.getElementById('printerSel');
    const lab = sel.closest('label');
    const span = lab && lab.querySelector('.sr-only');
    const bar = document.querySelector('.topbar').getBoundingClientRect();
    const sr = sel.getBoundingClientRect();
    const spanR = span ? span.getBoundingClientRect() : null;
    return { aria: sel.getAttribute('aria-label'), labelTop: lab.getBoundingClientRect().top, spanW: spanR ? spanR.width : null, selMid: sr.top + sr.height / 2, barMid: bar.top + bar.height / 2 };
  });
  check('printer_label_not_clipped', pr.labelTop >= 0 && pr.aria === 'Printer' && (pr.spanW === null || pr.spanW <= 1), JSON.stringify(pr));
  check('printer_select_centered_in_topbar', Math.abs(pr.selMid - pr.barMid) <= 2, 'select mid ' + pr.selMid.toFixed(1) + ', bar mid ' + pr.barMid.toFixed(1));

  // 2. Camera presets
  const want = { 1: [0, -1, 0], 2: [0, 1, 0], 3: [-1, 0, 0], 4: [1, 0, 0], 5: [0, 0, 1], 6: [0, 0, -1] };
  const names = { 1: 'front', 2: 'back', 3: 'left', 4: 'right', 5: 'top', 6: 'bottom' };
  const home = await camInfo();
  for (const k of ['1', '2', '3', '4', '5', '6']) {
    await page.keyboard.press(k);
    await page.waitForTimeout(1600);
    const c = await camInfo();
    check('preset_' + k + '_' + names[k], dirClose(c.dir, want[k]) && near(c.dist, home.dist, 1) && c.target.every((x, i) => near(x, home.target[i], 0.01)), 'dir ' + c.dir.map((x) => x.toFixed(2)).join(','));
  }
  await page.keyboard.press('Home');
  await page.waitForTimeout(300);
  const reset = await camInfo();
  check('home_resets_default_view', reset.pos.every((x, i) => near(x, home.pos[i], 0.01)) && reset.up[2] > 0.99, reset.pos.map((x) => x.toFixed(1)).join(','));

  // typing guard
  await page.keyboard.press('t');
  await page.focus('#optPosX');
  await page.keyboard.press('1');
  await page.waitForTimeout(400);
  const typed = await camInfo();
  check('preset_keys_ignored_while_typing', dirClose(typed.dir, home.dir), typed.dir.map((x) => x.toFixed(2)).join(','));
  await page.evaluate(() => document.activeElement.blur());
  await page.keyboard.press('v');

  // ortho toggle
  await page.keyboard.press('0');
  await page.waitForTimeout(200);
  const ortho = await camInfo();
  const pill = await page.textContent('#projToggle');
  check('0_switches_to_orthographic', ortho.ortho && ortho.type === 'ortho' && pill.trim() === 'Ortho', pill.trim());
  check('ortho_keeps_target_and_position', ortho.target.every((x, i) => near(x, home.target[i], 0.01)) && ortho.pos.every((x, i) => near(x, home.pos[i], 0.01)));
  // raycast selection still works in ortho: click the canvas center area is not required; check raycaster path by clicking an object row instead
  await page.keyboard.press('0');
  await page.waitForTimeout(200);
  const persp = await camInfo();
  check('0_switches_back_to_perspective', !persp.ortho && persp.type === 'persp' && persp.pos.every((x, i) => near(x, home.pos[i], 0.5)), persp.pos.map((x) => x.toFixed(1)).join(','));

  // fit
  await page.keyboard.press('f');
  await page.waitForTimeout(200);
  const fit = await camInfo();
  check('f_fits_camera', Math.abs(fit.dist - home.dist) > 5 || fit.target.some((x, i) => Math.abs(x - home.target[i]) > 1), 'dist ' + home.dist.toFixed(1) + ' -> ' + fit.dist.toFixed(1));
  await page.keyboard.press('Home');
  await page.waitForTimeout(200);

  // view cube click: go to front, then click cube center (front face)
  await page.keyboard.press('Home');
  await page.waitForTimeout(400);
  const cube = await page.locator('#viewCube').boundingBox();
  check('viewcube_present_72px', cube && Math.round(cube.width) === 72 && Math.round(cube.height) === 72 && cube.x > 1000, cube ? Math.round(cube.width) + 'x' + Math.round(cube.height) + ' at x ' + Math.round(cube.x) : 'missing');
  const faceClick = async (name) => {
    const faces = await page.evaluate(() => window.SupportStudio.view.cubeFaces());
    const f = faces.find((q) => q.view === name);
    if (!f) return null;
    await page.mouse.click(cube.x + f.cx * (cube.width / 72), cube.y + f.cy * (cube.height / 72));
    await page.waitForTimeout(1600);
    return camInfo();
  };
  const cubeCam = await faceClick('front');
  check('viewcube_face_click_changes_view', cubeCam && dirClose(cubeCam.dir, [0, -1, 0]), cubeCam ? 'dir ' + cubeCam.dir.map((x) => x.toFixed(2)).join(',') : 'front face not visible');
  await page.keyboard.press('Home');
  await page.waitForTimeout(400);
  const cubeTop = await faceClick('top');
  check('viewcube_top_face_click', cubeTop && dirClose(cubeTop.dir, [0, 0, 1]), cubeTop ? 'dir ' + cubeTop.dir.map((x) => x.toFixed(2)).join(',') : 'top face not visible');
  await page.keyboard.press('Home');
  await page.waitForTimeout(400);
  const cubeLeft = await faceClick('left');
  check('viewcube_left_face_click', cubeLeft && dirClose(cubeLeft.dir, [-1, 0, 0]), cubeLeft ? 'dir ' + cubeLeft.dir.map((x) => x.toFixed(2)).join(',') : 'left face not visible');
  await page.keyboard.press('Home');
  await page.waitForTimeout(200);

  // 3. Section
  let s = await secInfo();
  check('section_off_by_default', !s.enabled && s.clipping === 0 && s.axis === 'z');
  await page.click('#sectionEyeBtn');
  await page.waitForTimeout(150);
  s = await secInfo();
  check('section_eye_enables_clipping_plane', s.enabled && s.clipping === 1, JSON.stringify({ enabled: s.enabled, clipping: s.clipping }));
  const setSlider = async (val) => { await page.evaluate((v) => { const el = document.getElementById('sectionSlider'); el.value = v; el.dispatchEvent(new Event('input')); }, val); await page.waitForTimeout(150); };
  await setSlider(500);
  s = await secInfo();
  const layerMid = await page.evaluate(() => window.SupportStudio.state.sliceLayer);
  check('z_section_slider_moves_plane', s.axis === 'z' && s.slider === 500 && near(s.normal[2], -1) && s.constant > 0, 'value ' + s.value.toFixed(2));
  check('z_section_syncs_layer_slider', Math.abs(layerMid - 859) < 30, 'layer ' + layerMid);
  const zNormal = s.normal.slice(), zConst = s.constant;
  await page.click('[data-secaxis=x]');
  await page.waitForTimeout(150);
  s = await secInfo();
  check('switch_axis_z_to_x', s.axis === 'x' && Math.abs(s.normal[0]) > 0.99 && Math.abs(s.normal[2]) < 0.01, 'normal ' + s.normal.join(','));
  await setSlider(450);
  const xBefore = await secInfo();
  await page.click('[data-secaxis=y]');
  await page.waitForTimeout(150);
  s = await secInfo();
  check('switch_axis_x_to_y', s.axis === 'y' && Math.abs(s.normal[1]) > 0.99 && Math.abs(s.normal[0]) < 0.01, 'normal ' + s.normal.join(','));
  await page.click('[data-secaxis=x]');
  await page.waitForTimeout(150);
  s = await secInfo();
  check('axis_x_restores_its_slider', s.slider === 450, 'slider ' + s.slider);
  const nBefore = s.normal.slice(), cBefore = s.constant;
  await page.click('#sectionFlipBtn');
  await page.waitForTimeout(150);
  s = await secInfo();
  check('flip_negates_plane_normal', s.flip && s.normal.every((x, i) => near(x, -nBefore[i])) && near(s.constant, -cBefore, 1e-6), 'normal ' + nBefore.join(',') + ' -> ' + s.normal.join(','));
  await page.click('#sectionFlipBtn');
  await page.waitForTimeout(100);
  const beforeEye = await secInfo();
  await page.click('#sectionEyeBtn');
  await page.waitForTimeout(150);
  s = await secInfo();
  check('eye_disables_clipping_keeps_slider', !s.enabled && s.clipping === 0 && s.slider === beforeEye.slider, 'slider ' + beforeEye.slider + ' -> ' + s.slider);
  await page.click('#sectionEyeBtn');
  await page.waitForTimeout(150);
  s = await secInfo();
  check('eye_reenables_at_same_value', s.enabled && s.clipping === 1 && s.slider === beforeEye.slider && near(s.value, beforeEye.value, 1e-6), 'slider ' + s.slider);

  // section stays active while orbiting
  const vp = await page.locator('#view3d').boundingBox();
  await page.mouse.move(vp.x + vp.width * 0.45, vp.y + vp.height * 0.55);
  await page.mouse.down();
  await page.mouse.move(vp.x + vp.width * 0.45 + 60, vp.y + vp.height * 0.55 + 20, { steps: 6 });
  await page.mouse.up();
  await page.waitForTimeout(200);
  s = await secInfo();
  check('section_stays_active_while_orbiting', s.enabled && s.clipping === 1);
  await page.keyboard.press('Home');

  // arrows step layers and move Z section
  await page.click('[data-secaxis=z]');
  await page.waitForTimeout(100);
  const l0 = await page.evaluate(() => window.SupportStudio.state.sliceLayer);
  const s0 = await secInfo();
  await page.keyboard.press('ArrowUp');
  await page.keyboard.press('ArrowUp');
  await page.keyboard.press('ArrowUp');
  await page.waitForTimeout(200);
  const l1 = await page.evaluate(() => window.SupportStudio.state.sliceLayer);
  const s1 = await secInfo();
  check('arrow_keys_step_layers_and_section', l1 === l0 + 3 && s1.value > s0.value, 'layer ' + l0 + ' -> ' + l1 + ', cut ' + s0.value.toFixed(2) + ' -> ' + s1.value.toFixed(2));
  await page.evaluate(() => window.SupportStudio.setLayer(300));
  await page.waitForTimeout(150);
  const s2 = await secInfo();
  check('layer_slider_moves_z_section', s2.value < s1.value, 'cut ' + s2.value.toFixed(2));

  // screenshots: default-looking stage2 view
  await page.click('#sectionEyeBtn');
  await page.keyboard.press('Home');
  await page.evaluate(() => window.SupportStudio.setLayer(0));
  await page.waitForTimeout(300);
  mkdirSync('/workspace/ui_audit', { recursive: true });
  await page.screenshot({ path: '/workspace/ui_audit/stage2_after_1440.png' });

  // 4. Support visibility
  const sup = () => page.evaluate(() => { const v = window.SupportStudio.view; return { mode: v.supportVis(), opacity: v.supportOpacity(), transparent: v.supportTransparent(), objs: v.objects(), tips: v.viewTips() }; });
  await page.click('#supportVisSeg [data-supvis=transparent]');
  await page.waitForTimeout(150);
  let sv = await sup();
  check('supports_transparent_opacity_below_1', sv.mode === 'transparent' && sv.transparent && sv.opacity < 1 && sv.objs.find((o) => o.role === 'support').visible, 'opacity ' + sv.opacity);
  const opVisible = await page.evaluate(() => !document.getElementById('supportOpacityWrap').hidden);
  check('opacity_slider_shown_in_transparent', opVisible);
  await page.keyboard.press('a');
  await page.waitForTimeout(100);
  sv = await sup();
  check('support_visibility_persists_across_tools', sv.mode === 'transparent');
  await page.keyboard.press('v');
  await page.click('#supportVisSeg [data-supvis=tips]');
  await page.waitForTimeout(300);
  sv = await sup();
  check('tips_only_hides_support_mesh', sv.mode === 'tips' && !sv.objs.find((o) => o.role === 'support').visible);
  check('tips_only_keeps_tip_markers_visible', sv.tips.visible && sv.tips.count > 0, 'markers ' + sv.tips.count);
  await page.click('#supportVisSeg [data-supvis=opaque]');
  await page.waitForTimeout(150);
  sv = await sup();
  check('supports_opaque_restored', sv.mode === 'opaque' && !sv.transparent && sv.opacity === 1 && sv.objs.find((o) => o.role === 'support').visible && !sv.tips.visible);

  // X-ray
  const part = () => page.evaluate(() => ({ t: window.SupportStudio.view.partTransparent(), o: window.SupportStudio.view.partOpacity(), x: window.SupportStudio.view.xray() }));
  await page.click('#xrayBtn');
  await page.waitForTimeout(150);
  let px = await part();
  check('xray_makes_part_transparent', px.x && px.t && px.o < 1, 'opacity ' + px.o);

  // section + transparent screenshot
  await page.click('#supportVisSeg [data-supvis=transparent]');
  if (!(await page.evaluate(() => window.SupportStudio.view.xray()))) await page.click('#xrayBtn');
  await page.click('[data-secaxis=z]');
  if (!(await page.evaluate(() => window.SupportStudio.view.section().enabled))) await page.click('#sectionEyeBtn');
  await page.evaluate(() => window.SupportStudio.setLayer(860));
  await page.keyboard.press('Home');
  await page.waitForTimeout(300);
  check('screenshot_section_active', (await secInfo()).enabled && (await page.evaluate(() => window.SupportStudio.view.xray())));
  await page.waitForTimeout(300);
  await page.screenshot({ path: '/workspace/ui_audit/stage2_section_xray.png' });
  await page.click('#sectionEyeBtn');
  await page.click('#supportVisSeg [data-supvis=opaque]');

  // 5. Object visibility
  const objs = () => page.evaluate(() => window.SupportStudio.view.objects());
  const ids = (await objs()).map((o) => o.id);
  await page.click('#objList li[data-id="' + ids[1] + '"] .eyebtn');
  await page.waitForTimeout(100);
  let ob = await objs();
  check('eye_toggle_hides_object', ob[1].hidden && !ob[1].visible && ob[0].visible);
  await page.click('#objList li[data-id="' + ids[1] + '"] .eyebtn');
  await page.waitForTimeout(100);
  ob = await objs();
  check('eye_toggle_shows_object', !ob[1].hidden && ob[1].visible);
  await page.click('#objList li[data-id="' + ids[0] + '"]', { button: 'right' });
  await page.waitForTimeout(100);
  const menuVisible = await page.evaluate(() => !document.getElementById('objMenu').hidden);
  await page.click('#objMenu [data-objact=solo]');
  await page.waitForTimeout(100);
  ob = await objs();
  check('hide_others_isolates_object', menuVisible && ob[0].visible && ob.slice(1).every((o) => o.hidden && !o.visible));
  await page.click('#objList li[data-id="' + ids[0] + '"]', { button: 'right' });
  await page.waitForTimeout(100);
  await page.click('#objMenu [data-objact=all]');
  await page.waitForTimeout(100);
  ob = await objs();
  check('show_all_restores_objects', ob.every((o) => !o.hidden && o.visible));

  check('no_runtime_errors', errors.length === 0, errors.slice(0, 4).join(' | '));
  const md5 = createHash('md5').update(readFileSync(path.join(webRoot, 'README.md'))).digest('hex');
  check('readme_untouched', md5 === '28a3433f36d2cd7d6207d8c30f74426c', md5);
  const files = ['index.html', 'style.css', 'app.js', 'autopose_ui.js'].map((f) => readFileSync(path.join(webRoot, f), 'utf8')).join('') + readFileSync(fileURLToPath(import.meta.url), 'utf8');
  const nonAscii = [...files].filter((c) => c.charCodeAt(0) > 127);
  check('ascii_only_ui_and_code', nonAscii.length === 0, nonAscii.slice(0, 5).join(''));
} catch (e) {
  check('suite_completed', false, e.stack || e.message);
} finally {
  await browser.close();
  server.kill();
}
console.log('\n' + pass + '/' + (pass + fail) + ' passed in ' + ((Date.now() - t0) / 1000).toFixed(1) + ' s');
process.exit(fail ? 1 : 0);
