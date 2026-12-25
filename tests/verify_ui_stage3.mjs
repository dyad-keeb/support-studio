// verify_ui_stage3.mjs - UI Stage 3: transform gizmos, plate coordinates, lay flat, scale, mirror, multi-select, array, lock rotation.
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

const port = 8797;
const server = spawn(process.execPath, [path.join(webRoot, 'serve.mjs'), String(port)], { cwd: webRoot, stdio: 'ignore' });
const base = 'http://127.0.0.1:' + port + '/';
for (let i = 0; i < 50; i++) { try { const r = await fetch(base); if (r.ok) break; } catch {} await new Promise((r) => setTimeout(r, 100)); }

const browser = await chromium.launch({ executablePath: ['/opt/google/chrome/chrome', '/usr/bin/google-chrome'].find(existsSync), args: ['--no-sandbox', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
const errors = [];
page.on('pageerror', (e) => errors.push('pageerror: ' + e.message));
page.on('console', (m) => { if (m.type() === 'error' && !/favicon/i.test(m.text() + ' ' + (m.location()?.url || ''))) errors.push('console: ' + m.text()); });
page.on('response', (r) => { if (r.status() >= 400 && !/favicon/i.test(r.url())) errors.push('http ' + r.status() + ' ' + r.url()); });

const gizmo = () => page.evaluate(() => window.SupportStudio.stage3.gizmo());
const selUser = () => page.evaluate(() => { const s = window.SupportStudio.state; const o = s.objects.find((q) => q.id === s.selected); return o ? JSON.parse(JSON.stringify(o.user)) : null; });
const partSize = () => page.evaluate(() => { const b = window.SupportStudio.worldBounds().find((w) => w.role === 'part'); return b.min.map((v, i) => b.max[i] - v); });
const blur = () => page.evaluate(() => document.activeElement && document.activeElement.blur());
const undo = async () => { await blur(); await page.keyboard.press('Control+z'); await page.waitForTimeout(200); };
const boundsAll = () => page.evaluate(() => window.SupportStudio.worldBounds().map((w) => ({ name: w.name, role: w.role, min: w.min, max: w.max })));

try {
  await page.goto(base + 'index.html');
  await page.evaluate(() => { const t = document.getElementById('advancedSettingsToggle'); if (t && !t.checked) { t.checked = true; t.dispatchEvent(new Event('change', { bubbles: true })); } }); // advanced tabs live behind Advanced settings now
  await page.waitForFunction(() => document.body.dataset.ready === '1', null, { timeout: 15000 }).catch(() => {});
  await page.click('#sampleBtn');
  await page.waitForFunction(() => document.querySelectorAll('#objList li[data-id]').length >= 2, null, { timeout: 15000 });
  await page.waitForFunction(() => window.SupportStudio.state.slice && window.SupportStudio.state.slice.nLayers > 0, null, { timeout: 30000 });
  await page.waitForFunction(() => window.SupportStudio.stage3 && window.SupportStudio.stage3.gizmo().mode !== undefined, null, { timeout: 10000 });
  await page.waitForTimeout(800);

  // 1. Gizmos
  const gz = {};
  for (const [k, mode] of [['t', 'translate'], ['r', 'rotate'], ['s', 'scale']]) {
    await page.keyboard.press(k);
    await page.waitForTimeout(200);
    gz[k] = await gizmo();
    check(k + '_shows_' + mode + '_gizmo', gz[k].visible === true && gz[k].attached === true && gz[k].mode === mode, JSON.stringify(gz[k]));
  }
  await page.keyboard.press('v');
  await page.waitForTimeout(200);
  const gv = await gizmo();
  check('v_hides_gizmo', gv.visible === false && gv.attached === false, JSON.stringify(gv));
  for (const k of ['g']) { await page.keyboard.press(k); await page.waitForTimeout(150); }
  check('tag_mode_hides_gizmo', (await gizmo()).visible === false);
  await page.keyboard.press('v');

  await page.keyboard.press('t');
  await page.waitForTimeout(150);
  const s0 = await gizmo();
  await page.keyboard.down('Shift');
  const s1 = await gizmo();
  await page.keyboard.up('Shift');
  const s2 = await gizmo();
  await page.check('.optgroup[data-for="move"] .snapChk');
  const s3 = await gizmo();
  await page.uncheck('.optgroup[data-for="move"] .snapChk');
  const s4 = await gizmo();
  check('shift_snap_toggles', s0.translationSnap === null && s1.translationSnap === 1 && Math.abs(s1.rotationSnap - Math.PI / 12) < 1e-9 && s1.scaleSnap === 0.05 && s2.translationSnap === null, JSON.stringify({ s0: s0.translationSnap, shift: s1.translationSnap, released: s2.translationSnap }));
  check('snap_checkbox_toggles', s3.translationSnap === 1 && s4.translationSnap === null, JSON.stringify({ on: s3.translationSnap, off: s4.translationSnap }));

  // Gizmo drag moves the part and records one undo step
  const piv = await page.evaluate(() => { const s = window.SupportStudio.state; const o = s.objects.find((q) => q.id === s.selected); return window.SupportStudio.stage3.projectWorld([o.center.x + o.user.offset[0], o.center.y + o.user.offset[1], o.center.z + o.user.offset[2]]); });
  const depth0 = await page.evaluate(() => window.SupportStudio.stage3.historyDepth());
  const beforeDrag = await selUser();
  // find the X arrow by hovering along the projected +X direction
  const px = await page.evaluate(() => { const s = window.SupportStudio.state; const o = s.objects.find((q) => q.id === s.selected); const p = [o.center.x + o.user.offset[0], o.center.y + o.user.offset[1], o.center.z + o.user.offset[2]]; return [window.SupportStudio.stage3.projectWorld(p), window.SupportStudio.stage3.projectWorld([p[0] + 20, p[1], p[2]])]; });
  const dxs = px[1][0] - px[0][0], dys = px[1][1] - px[0][1];
  const dl = Math.hypot(dxs, dys);
  let dragged = false;
  for (const dist of [45, 55, 65, 75, 35]) {
    const hx = piv[0] + dxs / dl * dist, hy = piv[1] + dys / dl * dist;
    await page.mouse.move(hx, hy);
    await page.waitForTimeout(60);
    await page.mouse.down();
    for (let i = 1; i <= 8; i++) await page.mouse.move(hx + dxs / dl * 40 * i / 8, hy + dys / dl * 40 * i / 8);
    await page.mouse.up();
    await page.waitForTimeout(150);
    const u = await selUser();
    if (Math.abs(u.offset[0] - beforeDrag.offset[0]) > 0.5) { dragged = true; break; }
  }
  const afterDrag = await selUser();
  const depth1 = await page.evaluate(() => window.SupportStudio.stage3.historyDepth());
  await undo();
  const undoDrag = await selUser();
  check('gizmo_x_drag_moves_part_one_undo_step', dragged && depth1 === depth0 + 1 && Math.abs(undoDrag.offset[0] - beforeDrag.offset[0]) < 1e-6, 'dx ' + (afterDrag.offset[0] - beforeDrag.offset[0]).toFixed(2) + ', history ' + depth0 + ' -> ' + depth1);

  // Drag on plate in Select mode
  await page.keyboard.press('v');
  await page.waitForTimeout(150);
  const top = await page.evaluate(() => { const b = window.SupportStudio.worldBounds().find((w) => w.role === 'part'); return window.SupportStudio.stage3.projectWorld([(b.min[0] + b.max[0]) / 2, (b.min[1] + b.max[1]) / 2, b.max[2]]); });
  const pd0 = await selUser();
  await page.mouse.move(top[0] + 80, top[1] + 10);
  await page.mouse.down();
  for (let i = 1; i <= 8; i++) await page.mouse.move(top[0] + 80 + i * 6, top[1] + 10 + i * 2);
  await page.mouse.up();
  await page.waitForTimeout(200);
  const pd1 = await selUser();
  await undo();
  const pd2 = await selUser();
  check('drag_on_plate_moves_part_in_select_mode', (Math.abs(pd1.offset[0] - pd0.offset[0]) > 0.5 || Math.abs(pd1.offset[1] - pd0.offset[1]) > 0.5) && Math.abs(pd2.offset[0] - pd0.offset[0]) < 1e-6 && Math.abs(pd2.offset[1] - pd0.offset[1]) < 1e-6, JSON.stringify(pd1.offset.map((v) => +v.toFixed(2))));

  // 2. Absolute plate coordinates
  await page.keyboard.press('t');
  await page.waitForTimeout(150);
  const pc0 = await page.evaluate(() => window.SupportStudio.stage3.plateCoords());
  const shown = [await page.inputValue('#platePosX'), await page.inputValue('#platePosY'), await page.inputValue('#platePosZ')].map(Number);
  check('plate_coords_shown_live', shown.every((v, i) => Math.abs(v - pc0[i]) < 0.01) && Math.abs(pc0[0]) < 0.01 && Math.abs(pc0[1]) < 0.01, shown.join(','));
  await page.fill('#platePosX', '15');
  await page.locator('#platePosX').evaluate((el) => el.dispatchEvent(new Event('change')));
  await blur();
  await page.fill('#platePosZ', '3');
  await page.locator('#platePosZ').evaluate((el) => el.dispatchEvent(new Event('change')));
  await blur();
  await page.waitForTimeout(150);
  const pc1 = await page.evaluate(() => window.SupportStudio.stage3.plateCoords());
  check('plate_coord_numeric_edit_moves_part', Math.abs(pc1[0] - 15) < 0.01 && Math.abs(pc1[2] - 3) < 0.01, pc1.map((v) => v.toFixed(2)).join(','));
  await undo(); await undo();
  const pc2 = await page.evaluate(() => window.SupportStudio.stage3.plateCoords());
  check('plate_coord_edit_undo', pc2.every((v, i) => Math.abs(v - pc0[i]) < 0.01), pc2.map((v) => v.toFixed(2)).join(','));
  await page.keyboard.press('v');
  check('select_bar_has_plate_coords', await page.isVisible('#selPlateX'));

  // Screenshot with rotate gizmo
  mkdirSync('/workspace/ui_audit', { recursive: true });
  await page.keyboard.press('r');
  await page.waitForTimeout(400);
  await page.screenshot({ path: '/workspace/ui_audit/stage3_after_1440.png' });

  // 3. Lay flat
  const rotBefore = await selUser();
  await page.keyboard.press('b');
  await page.waitForTimeout(150);
  check('b_enters_lay_flat', await page.evaluate(() => window.SupportStudio.stage3.layFlat()));
  const face = await page.evaluate(() => {
    const n = window.SupportStudio.stage3.triangles();
    const wp = window.SupportStudio.originalPartWorldPositions();
    let best = null;
    for (let t = 0; t < n; t++) {
      const ax = wp[t * 9], ay = wp[t * 9 + 1], az = wp[t * 9 + 2], bx = wp[t * 9 + 3], by = wp[t * 9 + 4], bz = wp[t * 9 + 5], cx = wp[t * 9 + 6], cy = wp[t * 9 + 7], cz = wp[t * 9 + 8];
      const ux = bx - ax, uy = by - ay, uz = bz - az, vx = cx - ax, vy = cy - ay, vz = cz - az;
      const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
      const L = Math.hypot(nx, ny, nz);
      if (!(L > 0) || Math.abs(nz / L) > 0.9) continue;
      if (!best || L > best.L) best = { t, L, c: [(ax + bx + cx) / 3, (ay + by + cy) / 3, (az + bz + cz) / 3] };
    }
    return best;
  });
  const fsp = await page.evaluate((p) => window.SupportStudio.stage3.projectWorld(p), face.c);
  await page.mouse.move(fsp[0], fsp[1]);
  await page.waitForTimeout(200);
  await page.mouse.click(fsp[0], fsp[1]);
  await page.waitForTimeout(300);
  const lay = await page.evaluate(() => window.SupportStudio.stage3.lastLay());
  const nAfter = lay ? await page.evaluate((t) => window.SupportStudio.stage3.worldNormalOfTri(t), lay.tri) : null;
  const ang = nAfter ? Math.acos(Math.max(-1, Math.min(1, -nAfter[2]))) * 180 / Math.PI : 999;
  const minz = await page.evaluate(() => window.SupportStudio.worldBounds().find((w) => w.role === 'part').min[2]);
  const rotAfter = await selUser();
  check('lay_flat_face_normal_points_down', lay && ang < 1 && JSON.stringify(rotAfter.rot) !== JSON.stringify(rotBefore.rot), 'angle to -Z ' + ang.toFixed(3) + ' deg, tri ' + (lay && lay.tri));
  check('lay_flat_drops_to_plate', Math.abs(minz) < 1e-3, 'min z ' + minz.toFixed(4));
  check('lay_flat_exits_after_click', !(await page.evaluate(() => window.SupportStudio.stage3.layFlat())));
  await undo();
  const rotUndo = await selUser();
  check('lay_flat_undo_restores_orientation', JSON.stringify(rotUndo.rot) === JSON.stringify(rotBefore.rot) && JSON.stringify(rotUndo.offset) === JSON.stringify(rotBefore.offset), JSON.stringify(rotUndo.rot));

  // 4. Scale
  await page.keyboard.press('s');
  await page.waitForTimeout(200);
  const size0 = await partSize();
  await page.fill('#scalePct', '110');
  await page.locator('#scalePct').evaluate((el) => el.dispatchEvent(new Event('change')));
  await blur();
  await page.waitForTimeout(200);
  const size1 = await partSize();
  const ratio = size1.map((v, i) => v / size0[i]);
  check('scale_110_grows_bounds_10pct', ratio.every((r) => Math.abs(r - 1.1) < 0.005), ratio.map((r) => r.toFixed(4)).join(','));
  const expScale = await page.evaluate(() => {
    const pos = window.SupportStudio.effectivePartWorldPositions();
    const mn = [Infinity, Infinity, Infinity], mx = [-Infinity, -Infinity, -Infinity];
    for (let i = 0; i < pos.length; i += 3) for (let k = 0; k < 3; k++) { mn[k] = Math.min(mn[k], pos[i + k]); mx[k] = Math.max(mx[k], pos[i + k]); }
    return mn.map((v, i) => mx[i] - v);
  });
  check('scale_reaches_export_geometry', expScale.every((v, i) => Math.abs(v / size0[i] - 1.1) < 0.005), expScale.map((v) => v.toFixed(2)).join(','));
  await blur();
  await page.keyboard.press('Home');
  await page.waitForTimeout(400);
  await page.screenshot({ path: '/workspace/ui_audit/stage3_scale_mirror.png' });
  await undo();
  const size2 = await partSize();
  const sc2 = await page.evaluate(() => window.SupportStudio.stage3.scale());
  check('scale_undo_restores_100pct', size2.every((v, i) => Math.abs(v / size0[i] - 1) < 1e-4) && sc2.every((v) => v === 1) && Number(await page.inputValue('#scalePct')) === 100, sc2.join(','));

  // size input
  await page.fill('#scaleSizeX', String(size0[0] * 0.5));
  await page.locator('#scaleSizeX').evaluate((el) => el.dispatchEvent(new Event('change')));
  await blur();
  await page.waitForTimeout(150);
  const sizeHalf = await partSize();
  check('size_input_scales_uniformly_when_locked', Math.abs(sizeHalf[0] / size0[0] - 0.5) < 0.005 && Math.abs(sizeHalf[2] / size0[2] - 0.5) < 0.005, (sizeHalf[0] / size0[0]).toFixed(4));
  await page.click('#scaleResetBtn');
  await page.waitForTimeout(150);
  const sizeReset = await partSize();
  check('reset_scale_restores_size', sizeReset.every((v, i) => Math.abs(v / size0[i] - 1) < 1e-4));

  // 5. Mirror
  await page.keyboard.press('m');
  await page.waitForTimeout(200);
  const vol0 = await page.evaluate(() => window.SupportStudio.stage3.signedVolume());
  const pts0 = await page.evaluate(() => Array.from(window.SupportStudio.originalPartWorldPositions()));
  await page.click('[data-flip="0"]');
  await page.waitForTimeout(250);
  const vol1 = await page.evaluate(() => window.SupportStudio.stage3.signedVolume());
  const pts1 = await page.evaluate(() => Array.from(window.SupportStudio.originalPartWorldPositions()));
  let minx = Infinity, maxx = -Infinity;
  for (let i = 0; i < pts0.length; i += 3) { minx = Math.min(minx, pts0[i]); maxx = Math.max(maxx, pts0[i]); }
  const cx = (minx + maxx) / 2;
  let mirrored = true;
  for (let t = 0; t < pts0.length; t += 9) {
    // winding swapped: new v1 = mirror(old v2), new v2 = mirror(old v1)
    if (Math.abs(pts1[t] - (2 * cx - pts0[t])) > 1e-3) mirrored = false;
    if (Math.abs(pts1[t + 3] - (2 * cx - pts0[t + 6])) > 1e-3) mirrored = false;
  }
  check('flip_x_mirrors_geometry', mirrored && pts1.some((v, i) => Math.abs(v - pts0[i]) > 1));
  check('flip_x_keeps_outward_normals_positive_volume', vol0 > 0 && vol1 > 0 && Math.abs(vol1 - vol0) / vol0 < 1e-4, vol0.toFixed(2) + ' -> ' + vol1.toFixed(2));
  await blur();
  await page.keyboard.press('Home');
  await page.waitForTimeout(400);
  await page.screenshot({ path: '/workspace/ui_audit/stage3_mirror.png' });
  await undo();
  const pts2 = await page.evaluate(() => Array.from(window.SupportStudio.originalPartWorldPositions()));
  check('mirror_undo_restores_original', pts2.length === pts0.length && pts2.every((v, i) => v === pts0[i]));

  // 6. Multi-select and array
  await page.keyboard.press('v');
  await page.waitForTimeout(100);
  await page.locator('#objList li[data-id]').nth(1).click({ modifiers: ['Shift'] });
  await page.waitForTimeout(100);
  const multi = await page.evaluate(() => window.SupportStudio.stage3.selection());
  const label = await page.textContent('#optSelName');
  check('shift_click_multi_select', multi.length === 2 && /2 selected/.test(label), label);
  await page.locator('#objList li[data-id]').nth(0).click();
  await page.waitForTimeout(100);
  check('plain_click_clears_multi_select', (await page.evaluate(() => window.SupportStudio.stage3.selection())).length === 1);

  const n0 = (await boundsAll()).length;
  await page.click('#arrayBtn');
  await page.fill('#arrayCount', '2');
  await page.click('#arrayApply');
  await page.waitForTimeout(300);
  const all = await boundsAll();
  let overlap = false;
  for (let i = 0; i < all.length; i++) for (let j = i + 1; j < all.length; j++) {
    const a = all[i], b = all[j];
    const sep = a.max[0] <= b.min[0] + 1e-6 || b.max[0] <= a.min[0] + 1e-6 || a.max[1] <= b.min[1] + 1e-6 || b.max[1] <= a.min[1] + 1e-6;
    // supports overlap their own part; only compare pairs where at least one is a copy
    if (!sep && (/copy/.test(a.name) || /copy/.test(b.name))) overlap = true;
  }
  check('duplicate_array_count_2_adds_two_copies', all.length === n0 + 2, n0 + ' -> ' + all.length);
  check('duplicate_array_copies_do_not_overlap', !overlap, all.map((b) => b.min[0].toFixed(1) + '-' + b.max[0].toFixed(1)).join(' '));
  await undo();
  check('duplicate_array_undo', (await boundsAll()).length === n0, String((await boundsAll()).length));

  const lock = await page.$('#plateLayoutSection [data-el="lockRot"]');
  check('lock_rotation_checkbox_exists', !!lock && (await page.evaluate(() => window.SupportStudio.stage3.lockRotation())) === false);
  if (lock) {
    await page.check('#plateLayoutSection [data-el="lockRot"]');
    check('lock_rotation_checkbox_honored', (await page.evaluate(() => window.SupportStudio.stage3.lockRotation())) === true);
  }

  check('no_runtime_errors', errors.length === 0, errors.slice(0, 4).join(' | '));
  const md5 = createHash('md5').update(readFileSync(path.join(webRoot, 'README.md'))).digest('hex');
  check('readme_untouched', md5 === '28a3433f36d2cd7d6207d8c30f74426c', md5);
  const files = ['index.html', 'style.css', 'app.js', 'plate_ui.js', 'autopose_ui.js'].map((f) => readFileSync(path.join(webRoot, f), 'utf8')).join('') + readFileSync(fileURLToPath(import.meta.url), 'utf8');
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
