// verify_integrated.mjs - checks the integrated Support Studio app (tabs, Phase 1 tagging, Phase 2 peel UI,
// overlay manager, session tags) in headless Chromium through Playwright, against the real index.html.
// Usage: node tests/verify_integrated.mjs
// Writes tests/integrated_desktop_tags.png, tests/integrated_desktop_peel.png, tests/integrated_mobile.png
// and tests/integrated_results.txt.
import { spawn, execFileSync } from 'node:child_process';
import { existsSync, readFileSync, writeFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import path from 'node:path';

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, '..');
const pwPath = ['/tmp/pw/node_modules/playwright-core/index.js', '/tmp/pw/node_modules/playwright-core/index.mjs'].find(existsSync);
const pw = await import(pwPath);
const chromium = pw.chromium || pw.default.chromium;
const port = 8811;
const base = 'http://127.0.0.1:' + port + '/';
const server = spawn(process.execPath, [path.join(webRoot, 'serve.mjs'), String(port)], { stdio: 'ignore' });
await new Promise((r) => setTimeout(r, 800));

let pass = 0, fail = 0; const results = [];
const check = (name, ok, detail = '') => { ok ? pass++ : fail++; const line = (ok ? 'PASS ' : 'FAIL ') + name + (detail ? ' - ' + detail : ''); results.push(line); console.log(line); };
const note = (line) => { results.push('INFO ' + line); console.log('INFO ' + line); };
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

const readmeBefore = execFileSync('md5sum', [path.join(webRoot, 'README.md')], { encoding: 'utf8' }).split(' ')[0];

const browser = await chromium.launch({ executablePath: ['/opt/google/chrome/chrome', '/usr/bin/google-chrome', '/usr/bin/chromium'].find(existsSync), headless: true, args: ['--no-sandbox', '--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] });
const errors = [];
function watch(page, tag) {
  page.on('pageerror', (e) => errors.push(tag + ' pageerror: ' + e.message));
  page.on('console', (m) => { if (m.type() === 'error' && !/favicon/.test(m.location()?.url || '')) errors.push(tag + ' console: ' + m.text()); });
  page.on('requestfailed', (q) => { if (!/favicon/.test(q.url()) && (q.failure()?.errorText || '') !== 'net::ERR_ABORTED') errors.push(tag + ' requestfailed: ' + q.url()); });
}
const sliced = (page) => page.waitForFunction('window.SupportStudio && window.SupportStudio.state.slice && /sliced in/.test(document.getElementById("sliceStatus").textContent)', null, { timeout: 90000 });
async function fresh(page) {
  await page.goto(base + '?fresh=' + Date.now(), { waitUntil: 'networkidle' });
  await page.evaluate(() => window.SupportStudio.clearSession());
  await page.reload({ waitUntil: 'networkidle' });
  await page.waitForFunction('document.body.dataset.ready === "1"');
}
const colorSig = (page) => page.evaluate(() => {
  const o = window.SupportStudio.tagTarget();
  const c = o.mesh.geometry.getAttribute('color').array;
  let h = 2166136261 >>> 0;
  for (let i = 0; i < c.length; i++) { h ^= Math.round(c[i] * 1000); h = Math.imul(h, 16777619) >>> 0; }
  const distinct = new Set();
  for (let i = 0; i < c.length; i += 3) distinct.add(c[i].toFixed(3) + ',' + c[i + 1].toFixed(3) + ',' + c[i + 2].toFixed(3));
  const sup = window.SupportStudio.state.objects.find((q) => q.role === 'support');
  const sc = sup ? sup.mesh.geometry.getAttribute('color').array : null;
  const supColors = new Set();
  if (sc) for (let i = 0; i < sc.length; i += 3) supColors.add(sc[i].toFixed(3) + ',' + sc[i + 1].toFixed(3) + ',' + sc[i + 2].toFixed(3));
  return { hash: h, distinct: distinct.size, mode: window.SupportStudio.overlay.mode, supportDistinct: supColors.size };
});
const findPartPoint = (page) => page.evaluate(() => {
  const S = window.SupportStudio; const r = document.getElementById('view3d').getBoundingClientRect();
  for (let y = r.top + 30; y < r.bottom - 30; y += 5) for (let x = r.left + 30; x < r.right - 30; x += 5) {
    const h = S.pickPartFromEvent({ clientX: x, clientY: y });
    if (h) return { x, y, tri: h.triangle };
  }
  return null;
});

try {
  // ------------------------------------------------------------ desktop
  const ctx = await browser.newContext({ viewport: { width: 1280, height: 800 } });
  const page = await ctx.newPage();
  watch(page, 'desktop');
  await fresh(page);

  const tabs = await page.$$eval('#tabs .tab', (bs) => bs.map((b) => b.textContent.trim()));
  check('inspector has Pose, Tag, Supports, Peel, Export tabs', JSON.stringify(tabs) === JSON.stringify(['Pose', 'Tag', 'Supports', 'Peel', 'Export']), tabs.join(' | '));
  check('starts on the Pose tab', await page.evaluate(() => window.SupportStudio.tab === 'pose' && !document.getElementById('tabPose').hidden && document.getElementById('tabTag').hidden));

  await page.click('#sampleBtn');
  await sliced(page);
  const adj = await page.evaluate(() => ({ ...window.SupportStudio.adjacency, tris: window.SupportStudio.tagTarget().triangles }));
  check('D45 sample loads and triangle adjacency is built for the part', adj.builds >= 1 && adj.tris === 449624, adj.tris + ' faces, adjacency build ' + adj.lastMs.toFixed(1) + ' ms');
  note('adjacency build on D45 part: ' + adj.lastMs.toFixed(1) + ' ms');
  const poseColors = await colorSig(page);
  check('Pose tab shows overhang colors on the part', poseColors.mode === 'overhangs' && poseColors.distinct >= 2, JSON.stringify(poseColors));

  // ---- Tag tab
  await page.click('#tabs .tab[data-tab="tag"]');
  await sleep(200);
  const tagIdle = await colorSig(page);
  check('Tag tab switches the overlay to surface tags', tagIdle.mode === 'tags', tagIdle.mode);
  await page.click('#tagHost [data-mode="tag"]');
  check('Tag Faces mode turns on', await page.evaluate(() => window.SupportStudio.selectionUI.isTagging()));

  // left drag in Tag Faces mode must not orbit the camera
  const pt = await findPartPoint(page);
  await page.evaluate(() => { window.__cam = null; });
  const camBefore = await page.screenshot({ clip: await page.$eval('#viewport', (e) => { const r = e.getBoundingClientRect(); return { x: r.x, y: r.y, width: r.width, height: r.height }; }) });
  await page.evaluate(() => window.SupportStudio.selectionUI.setTool('brush'));
  // use an empty spot? drag starting on the part
  await page.mouse.move(pt.x, pt.y);
  await page.mouse.down();
  await page.mouse.move(pt.x + 60, pt.y + 25, { steps: 8 });
  await page.mouse.up();
  await sleep(300);
  const camAfter = await page.screenshot({ clip: await page.$eval('#viewport', (e) => { const r = e.getBoundingClientRect(); return { x: r.x, y: r.y, width: r.width, height: r.height }; }) });
  // compare plate outline region at the left edge of the viewport, away from the painted part
  const bgSame = await page.evaluate(async ([a, b]) => {
    const load = (d) => new Promise((res) => { const im = new Image(); im.onload = () => res(im); im.src = 'data:image/png;base64,' + d; });
    const ia = await load(a), ib = await load(b);
    const c = document.createElement('canvas'); c.width = ia.width; c.height = ia.height;
    const g = c.getContext('2d');
    g.drawImage(ia, 0, 0); const da = g.getImageData(0, 0, 120, c.height).data;
    g.drawImage(ib, 0, 0); const db = g.getImageData(0, 0, 120, c.height).data;
    let diff = 0; for (let i = 0; i < da.length; i++) if (Math.abs(da[i] - db[i]) > 8) diff++;
    return diff;
  }, [camBefore.toString('base64'), camAfter.toString('base64')]);
  const brushTagged = await page.evaluate(() => window.SupportStudio.selectionUI.tags.filter((v) => v).length);
  check('brush drag in Tag Faces mode paints faces', brushTagged > 0, brushTagged + ' faces tagged');
  check('left drag in Tag Faces mode does not orbit the camera', bgSame < 50, bgSame + ' changed pixels in the left background strip');

  // right drag still moves the view
  await page.mouse.move(pt.x, pt.y);
  await page.mouse.down({ button: 'right' });
  await page.mouse.move(pt.x + 70, pt.y + 20, { steps: 8 });
  await page.mouse.up({ button: 'right' });
  await sleep(300);
  const camRight = await page.screenshot({ clip: await page.$eval('#viewport', (e) => { const r = e.getBoundingClientRect(); return { x: r.x, y: r.y, width: r.width, height: r.height }; }) });
  check('right drag in Tag Faces mode still moves the view', !camRight.equals(camAfter));
  // reset view by reloading sample
  await page.evaluate(() => window.SupportStudio.loadSample());
  await sliced(page);
  await page.click('#tabs .tab[data-tab="tag"]');

  // smart tag: auto mating faces
  await page.click('#tagHost [data-tool="mating"]');
  await page.click('#tagHost [data-act="findMating"]');
  const regions = await page.evaluate(() => window.SupportStudio.selectionUI.matingRegions.length);
  const beforeTag = await colorSig(page);
  await page.click('#tagHost [data-act="tagMating"]');
  await sleep(300);
  const afterTag = await colorSig(page);
  const stats = await page.$$eval('#tagHost [data-area]', (es) => es.map((e) => e.textContent.trim()));
  const dimple = await page.evaluate(() => window.SupportStudio.selectionUI.mesh.classStats()[3].triangles);
  check('auto mating faces finds regions', regions > 0, regions + ' regions');
  check('tagging mating faces updates the part vertex colors', afterTag.hash !== beforeTag.hash && afterTag.mode === 'tags', beforeTag.hash + ' -> ' + afterTag.hash);
  check('tag stats show the Mating / Dimple area', dimple > 0 && !/^0\.0 mm2$/.test(stats[3]), 'Mating / Dimple ' + stats[3] + ', ' + dimple + ' faces');
  // show the tagged underside: orbit to look from below while in View / Orbit mode
  await page.click('#tagHost [data-mode="view"]');
  await page.mouse.move(640, 250);
  await page.mouse.down();
  await page.mouse.move(640, 520, { steps: 20 });
  await page.mouse.up();
  await sleep(400);
  await page.evaluate(() => { document.querySelector('#tagHost [data-area="3"]').scrollIntoView({ block: 'center' }); });
  await sleep(200);
  await page.screenshot({ path: path.join(here, 'integrated_desktop_tags.png') });

  // session persistence of tags
  await page.evaluate(() => window.SupportStudio.saveNow());
  await page.reload({ waitUntil: 'networkidle' });
  await page.waitForFunction('document.body.dataset.ready === "1"');
  await sliced(page);
  const restored = await page.evaluate(() => { const S = window.SupportStudio; const o = S.tagTarget(); return { stored: o.faceTags ? o.faceTags.filter((v) => v === 3).length : 0, ui: S.selectionUI.tags ? S.selectionUI.mesh.classStats()[3].triangles : 0 }; });
  check('IndexedDB checkpoint restores surface tags after reload', restored.stored === dimple && restored.ui === dimple, JSON.stringify(restored) + ', expected ' + dimple);

  // ---- Peel tab
  await page.click('#tabs .tab[data-tab="peel"]');
  await sleep(300);
  const peelBefore = await colorSig(page);
  check('Peel tab before a run shows plain studio colors', peelBefore.mode === 'plain', peelBefore.mode);
  const archDefault = await page.evaluate(() => window.SupportStudio.peelUI.architecture);
  check('support type defaults to redundant trees', archDefault === 'trees', archDefault);
  await page.click('.peelui .seg button[data-preset="aged113k"]');
  const t0 = Date.now();
  await page.click('.peelui .btn.primary');
  await page.waitForFunction('window.SupportStudio.peelUI.result && !document.querySelector(".peelui .btn.primary").disabled', null, { timeout: 90000 });
  const wall = Date.now() - t0;
  const res = await page.evaluate(() => { const r = window.SupportStudio.peelUI.result; return { verdict: r.verdict, minMargin: r.minMargin, mode: r.dominantFailureMode, z: r.worstLayerZMm, totalMs: r.totalMs, arch: r.architecture && r.architecture.kind, badge: document.querySelector('.peelui .badge').textContent }; });
  check('peel sim in the integrated app: STOP', res.verdict === 'STOP' && res.badge === 'STOP', res.verdict);
  check('peel sim in the integrated app: min margin 0.885x', Math.abs(res.minMargin - 0.885) < 0.0005, res.minMargin.toFixed(4));
  check('peel sim in the integrated app: rim_peel_snap at z = 64 mm', res.mode === 'rim_peel_snap' && Math.abs(res.z - 64) < 1e-6, res.mode + ' at z ' + res.z);
  note('peel sim: worker total ' + Math.round(res.totalMs) + ' ms, wall ' + wall + ' ms, architecture ' + res.arch);
  const readout = await page.$eval('#peelHost', (e) => e.textContent.replace(/\s+/g, ' '));
  check('margin readout shows 0.89x, Rim peel snap, 64.0 mm', /0\.89x/.test(readout) && /Rim peel snap/.test(readout) && /64\.0 mm/.test(readout));
  const peelColors = await colorSig(page);
  check('peel result paints the stress heatmap on the part', peelColors.mode === 'peel' && peelColors.distinct > 3, JSON.stringify(peelColors));
  check('supports stay one warm orange color with the heatmap on', peelColors.supportDistinct === 1, peelColors.supportDistinct + ' support colors');

  // scrub the timeline to z = 64 mm
  const tl = await page.evaluate(() => {
    const c = document.querySelector('#peelTimelineHost .peeltimeline canvas');
    const r = c.getBoundingClientRect();
    const g = c._geom;
    return { x: r.left + g.X(64), y: r.top + r.height / 2, visible: r.width > 0 && r.height > 0 };
  });
  check('peel timeline is visible in the Peel tab', tl.visible);
  await page.mouse.click(tl.x, tl.y);
  await sleep(400);
  const scrubbed = await page.evaluate(() => ({ z: window.SupportStudio.overlay.peelZ, layer: document.getElementById('layerZ').textContent, read: document.querySelector('#peelTimelineHost .tlhead').textContent, mode: window.SupportStudio.overlay.mode }));
  check('scrubbing the timeline to z = 64 mm moves the cursor and the slice plane', Math.abs(scrubbed.z - 64) < 1e-6 && Math.abs(parseFloat(scrubbed.layer) - 64) < 0.1 && /Z 64\.00 mm/.test(scrubbed.read), JSON.stringify(scrubbed));
  check('3D heatmap stays active while scrubbing', scrubbed.mode === 'peel');
  await page.evaluate(() => { window.SupportStudio.resetView(); document.querySelector('.side').scrollTop = 0; });
  await sleep(400);
  await page.screenshot({ path: path.join(here, 'integrated_desktop_peel.png') });

  // overlay manager: tabs never mix color modes
  await page.click('#tabs .tab[data-tab="pose"]'); await sleep(150);
  const mPose = (await colorSig(page)).mode;
  await page.click('#tabs .tab[data-tab="tag"]'); await sleep(150);
  const mTag = (await colorSig(page)).mode;
  await page.click('#tabs .tab[data-tab="export"]'); await sleep(150);
  const ex = await colorSig(page);
  await page.click('#tabs .tab[data-tab="peel"]'); await sleep(150);
  const mPeel = (await colorSig(page)).mode;
  check('switching tabs activates one color mode at a time', mPose === 'overhangs' && mTag === 'tags' && ex.mode === 'plain' && mPeel === 'peel', [mPose, mTag, ex.mode, mPeel].join(' -> '));
  const plainWhite = await page.evaluate(() => { const o = window.SupportStudio.tagTarget(); return o.mesh.geometry.getAttribute('color').array.length > 0; });
  await page.click('#tabs .tab[data-tab="peel"]');
  await page.click('.peelui .chk input');
  await sleep(200);
  const off = await colorSig(page);
  check('turning the heatmap off restores the plain white part', off.mode === 'plain' && off.distinct === 1 && plainWhite, JSON.stringify(off));
  await page.click('.peelui .chk input');

  const deskOverflow = await page.evaluate(() => document.documentElement.scrollWidth > window.innerWidth);
  check('desktop: no horizontal overflow', !deskOverflow);

  // single-stem option runs
  await page.click('.peelui .seg button[data-arch="single_stem"]');
  await page.click('.peelui .btn.primary');
  await page.waitForFunction('window.SupportStudio.peelUI.result && !document.querySelector(".peelui .btn.primary").disabled', null, { timeout: 90000 });
  const single = await page.evaluate(() => { const r = window.SupportStudio.peelUI.result; return { arch: r.architecture.kind, m: r.minMargin, v: r.verdict }; });
  check('single-stem autosupport option runs with the single-stem model', single.arch === 'single_stem', JSON.stringify(single));
  await ctx.close();

  // ------------------------------------------------------------ mobile 390x844
  const mctx = await browser.newContext({ viewport: { width: 390, height: 844 }, deviceScaleFactor: 2, isMobile: true, hasTouch: true });
  const mob = await mctx.newPage();
  watch(mob, 'mobile');
  await fresh(mob);
  await mob.click('#sampleBtn');
  await sliced(mob);
  const mobInfo = {};
  for (const tab of ['pose', 'tag', 'supports', 'peel', 'export']) {
    await mob.click('#tabs .tab[data-tab="' + tab + '"]');
    await sleep(300);
    mobInfo[tab] = await mob.evaluate(() => {
      const wide = [...document.querySelectorAll('body *')].filter((e) => { const r = e.getBoundingClientRect(); return r.width > 0 && (r.right > window.innerWidth + 1 || r.left < -1); }).map((e) => e.tagName + '.' + e.className).slice(0, 5);
      const tabsOk = [...document.querySelectorAll('#tabs .tab')].every((b) => { const r = b.getBoundingClientRect(); return r.height >= 32 && r.width > 40; });
      return { overflow: document.documentElement.scrollWidth > window.innerWidth, wide, tabsOk };
    });
  }
  check('mobile 390 px: no horizontal overflow on any tab', Object.values(mobInfo).every((m) => !m.overflow && m.wide.length === 0), JSON.stringify(mobInfo));
  check('mobile 390 px: tabs are touch sized', Object.values(mobInfo).every((m) => m.tabsOk));
  await mob.click('#tabs .tab[data-tab="tag"]');
  await mob.click('#tagHost [data-mode="tag"]');
  await mob.click('#tagHost [data-tool="mating"]');
  await mob.click('#tagHost [data-act="findMating"]');
  await mob.click('#tagHost [data-act="tagMating"]');
  await sleep(300);
  await mob.evaluate(() => { window.scrollTo(0, 0); });
  await mob.evaluate(() => { const t = document.getElementById('tabs').getBoundingClientRect(); window.scrollTo(0, t.top + window.scrollY - 8); });
  await sleep(300);
  await mob.screenshot({ path: path.join(here, 'integrated_mobile.png') });
  await mctx.close();

  // ------------------------------------------------------------ text and repo checks
  const p2 = await browser.newPage();
  await p2.goto(base, { waitUntil: 'networkidle' });
  await p2.waitForFunction('document.body.dataset.ready === "1"');
  const texts = [];
  for (const tab of ['pose', 'tag', 'supports', 'peel', 'export']) {
    await p2.click('#tabs .tab[data-tab="' + tab + '"]');
    texts.push(await p2.evaluate(() => document.body.innerText));
  }
  const all = texts.join('\n');
  const nonAscii = [...new Set([...all].filter((ch) => ch.charCodeAt(0) > 127))];
  check('UI text is ASCII only', nonAscii.length === 0, nonAscii.join(' '));
  const files = ['index.html', 'app.js', 'style.css', 'session.js', 'selection_engine.js', 'selection_ui.js', 'peel_ui.js', 'peel_worker.js', 'support_ui.js', 'support_worker.js', 'engine/support_generator.js', 'engine/clearance_gate.js'];
  const src = files.map((f) => readFileSync(path.join(webRoot, f), 'utf8')).join('\n');
  const srcNonAscii = [...new Set([...src].filter((ch) => ch.charCodeAt(0) > 127))];
  check('app source files are ASCII only', srcNonAscii.length === 0, srcNonAscii.join(' '));
  const names = /[\w.+-]+@[\w-]+\.[a-z]{2,}/i;
  check('no personal emails in app source or UI', !names.test(src) && !names.test(all));
  await p2.close();
} catch (e) {
  check('integrated test ran to the end', false, String(e && e.stack || e));
} finally {
  await browser.close();
  server.kill();
}
const readmeAfter = execFileSync('md5sum', [path.join(webRoot, 'README.md')], { encoding: 'utf8' }).split(' ')[0];
check('README.md untouched', readmeBefore === readmeAfter, readmeAfter);
check('no uncaught page errors or console errors', errors.length === 0, errors.join(' | '));
const summary = pass + ' passed, ' + fail + ' failed';
console.log(summary);
writeFileSync(path.join(here, 'integrated_results.txt'), results.join('\n') + '\n' + summary + '\n');
process.exit(fail ? 1 : 0);
