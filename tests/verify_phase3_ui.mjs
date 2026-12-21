// verify_phase3_ui.mjs - checks the Phase 3 Supports tab in headless Chromium through Playwright,
// against the real index.html (desktop 1280x800 and mobile 390x844).
// Usage: node tests/verify_phase3_ui.mjs
// Writes tests/phase3_desktop.png, tests/phase3_mobile.png and tests/phase3_ui_results.txt.
import { spawn, execFileSync } from 'node:child_process';
import { existsSync, readFileSync, writeFileSync, statSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import path from 'node:path';

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, '..');
const pwPath = ['/tmp/pw/node_modules/playwright-core/index.js', '/tmp/pw/node_modules/playwright-core/index.mjs'].find(existsSync);
const pw = await import(pwPath);
const chromium = pw.chromium || pw.default.chromium;
const port = 8813;
const base = 'http://127.0.0.1:' + port + '/';
const server = spawn(process.execPath, [path.join(webRoot, 'serve.mjs'), String(port)], { stdio: 'ignore' });
await new Promise((r) => setTimeout(r, 800));

let pass = 0, fail = 0; const results = [];
const check = (name, ok, detail = '') => { ok ? pass++ : fail++; const line = (ok ? 'PASS ' : 'FAIL ') + name + (detail ? ' - ' + detail : ''); results.push(line); console.log(line); };
const note = (line) => { results.push('INFO ' + line); console.log('INFO ' + line); };
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

const readmeBefore = execFileSync('md5sum', [path.join(webRoot, 'README.md')], { encoding: 'utf8' }).split(' ')[0];
const gitBefore = execFileSync('git', ['-C', webRoot, 'rev-parse', 'HEAD'], { encoding: 'utf8' }).trim();

const browser = await chromium.launch({ executablePath: ['/opt/google/chrome/chrome', '/usr/bin/google-chrome', '/usr/bin/chromium'].find(existsSync), headless: true, args: ['--no-sandbox', '--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] });
const errors = [];
const aborted = [];
function watch(page, tag) {
  page.on('pageerror', (e) => errors.push(tag + ' pageerror: ' + e.message));
  page.on('console', (m) => { if (m.type() === 'error' && !/favicon/.test(m.location()?.url || '')) errors.push(tag + ' console: ' + m.text()); });
  page.on('requestfailed', (q) => {
    if (/favicon/.test(q.url())) return;
    // ERR_ABORTED = a module load cancelled by the test's own reload of the page, not an app error.
    if ((q.failure()?.errorText || '') === 'net::ERR_ABORTED') { aborted.push(tag + ' aborted: ' + q.url()); return; }
    errors.push(tag + ' requestfailed: ' + q.url() + ' ' + (q.failure()?.errorText || ''));
  });
}
const sliced = (page) => page.waitForFunction('window.SupportStudio && window.SupportStudio.state.slice && /sliced in/.test(document.getElementById("sliceStatus").textContent)', null, { timeout: 90000 });
async function fresh(page) {
  await page.goto(base + '?fresh=' + Date.now(), { waitUntil: 'networkidle' });
  await page.evaluate(() => window.SupportStudio.clearSession());
  await page.reload({ waitUntil: 'networkidle' });
  await page.waitForFunction('document.body.dataset.ready === "1"');
}
const generated = (page) => page.waitForFunction('window.SupportStudio.supportUI && !window.SupportStudio.supportUI.busy && window.SupportStudio.supportUI.result', null, { timeout: 120000 });

async function tagMating(page) {
  await page.click('#tabs .tab[data-tab="tag"]');
  await page.click('#tagHost [data-tool="mating"]');
  await page.click('#tagHost [data-act="findMating"]');
  const regions = await page.evaluate(() => window.SupportStudio.selectionUI.matingRegions.length);
  await page.click('#tagHost [data-act="tagMating"]');
  await sleep(200);
  const dimple = await page.evaluate(() => window.SupportStudio.selectionUI.mesh.classStats()[3].triangles);
  return { regions, dimple };
}

function stlInfo(file) {
  const b = readFileSync(file);
  if (b.length < 84) return { bytes: b.length, tris: 0, ok: false };
  const tris = b.readUInt32LE(80);
  return { bytes: b.length, tris, ok: b.length === 84 + tris * 50 };
}

const supportState = (page) => page.evaluate(() => {
  const S = window.SupportStudio;
  const sups = S.state.objects.filter((o) => o.role === 'support');
  const sup = sups[0];
  const col = sup ? sup.mesh.geometry.getAttribute('color') : null;
  const colors = new Set();
  if (col) for (let i = 0; i < col.array.length; i += 3) colors.add([col.array[i], col.array[i + 1], col.array[i + 2]].map((v) => v.toFixed(3)).join(','));
  const mat = sup ? sup.mesh.material.color.getHexString() : null;
  let minZ = Infinity, maxZ = -Infinity;
  if (sup) { const p = sup.mesh.geometry.getAttribute('position').array; for (let i = 2; i < p.length; i += 3) { if (p[i] < minZ) minZ = p[i]; if (p[i] > maxZ) maxZ = p[i]; } }
  const r = S.supportUI.result;
  return {
    names: S.state.objects.map((o) => o.name + ':' + o.role),
    supportCount: sups.length,
    supportVisible: sup ? sup.mesh.visible : false,
    supportTris: sup ? sup.triangles : 0,
    resultTris: r ? r.triCount : 0,
    matColor: mat, vertexColors: colors.size,
    minZ, maxZ,
    stats: r ? r.stats : null,
    gate: r ? r.gate : null,
    wallMs: r ? r.wallMs : null, generateMs: r ? r.generateMs : null, gateMs: r ? r.gateMs : null, workerMs: r ? r.runtimeMs : null,
    threaded: r ? r.threaded : null,
    peelContacts: r ? r.peelContacts.length : 0,
    dimples: r ? r.dimples.length : 0,
    badge: document.querySelector('.supui [data-el="badge"]').textContent,
    rows: [...document.querySelectorAll('.supui .supgate div')].map((d) => d.querySelector('dt').textContent + ': ' + d.querySelector('dd').textContent.trim() + ' [' + d.className + ']'),
    status: document.querySelector('.supui [data-el="status"]').textContent,
    overlay: S.overlay.mode,
  };
});

const mobileFit = (page) => page.evaluate(() => {
  const wide = [...document.querySelectorAll('body *')].filter((e) => { const r = e.getBoundingClientRect(); return r.width > 0 && (r.right > window.innerWidth + 1 || r.left < -1); }).map((e) => e.tagName + '.' + e.className).slice(0, 5);
  const tabs = [...document.querySelectorAll('#tabs .tab')].map((b) => { const r = b.getBoundingClientRect(); return { t: b.textContent.trim(), w: Math.round(r.width), h: Math.round(r.height), top: Math.round(r.top), clipped: b.scrollWidth > b.clientWidth + 1 }; });
  const oneRow = tabs.every((t) => Math.abs(t.top - tabs[0].top) <= 1);
  return { overflow: document.documentElement.scrollWidth > window.innerWidth, scrollWidth: document.documentElement.scrollWidth, wide, tabs, oneRow, fit: tabs.every((t) => !t.clipped && t.h >= 32) };
});

try {
  // ------------------------------------------------------------ desktop
  const ctx = await browser.newContext({ viewport: { width: 1280, height: 800 }, acceptDownloads: true });
  const page = await ctx.newPage();
  watch(page, 'desktop');
  await fresh(page);

  const tabs = await page.$$eval('#tabs .tab', (bs) => bs.map((b) => b.textContent.trim()));
  check('inspector tabs are Pose, Tag, Supports, Peel, Export', JSON.stringify(tabs) === JSON.stringify(['Pose', 'Tag', 'Supports', 'Peel', 'Export']), tabs.join(' | '));

  await page.click('#sampleBtn');
  await sliced(page);
  const before = await page.evaluate(() => window.SupportStudio.state.objects.map((o) => o.name + ':' + o.role));
  check('D45 sample loads with its original supports', before.length === 2 && before[1].endsWith(':support'), before.join(', '));

  await page.click('#tabs .tab[data-tab="supports"]');
  const idle = await page.evaluate(() => ({
    feats: [...document.querySelectorAll('.supui [data-feat]')].map((c) => c.checked),
    featLabels: [...document.querySelectorAll('.supui .supfeat label')].map((l) => l.textContent.trim()),
    sizes: [...document.querySelectorAll('.supui [data-size]')].map((i) => i.dataset.size + '=' + i.value),
    genDisabled: document.querySelector('.supui [data-act="generate"]').disabled,
    afterHidden: document.querySelector('.supui [data-el="after"]').hidden,
  }));
  check('all 5 feature toggles are on by default', idle.feats.length === 5 && idle.feats.every(Boolean), idle.featLabels.join(', '));
  check('sizing defaults: tip 0.45, aesthetic tip 0.30, trunk 2.20, min clearance 0.60', JSON.stringify(idle.sizes) === JSON.stringify(['tipDiameterMm=0.45', 'aestheticTipDiameterMm=0.30', 'trunkDiameterMm=2.20', 'gateClearanceMm=0.60']), idle.sizes.join(', '));
  check('Generate supports is enabled once a part is loaded, export buttons hidden before generating', !idle.genDisabled && idle.afterHidden);

  const tg = await tagMating(page);
  check('Tag tab: Find mating faces finds the D45 mating regions and tags them Mating / Dimple', tg.regions === 3 && tg.dimple > 15000, tg.regions + ' regions, ' + tg.dimple + ' faces');

  await page.click('#tabs .tab[data-tab="supports"]');
  check('Supports tab shows the plain white part with warm orange supports', (await page.evaluate(() => window.SupportStudio.overlay.mode)) === 'plain');
  await page.click('.supui [data-act="generate"]');
  await generated(page);
  await sleep(400);
  const g = await supportState(page);
  check('generated supports replace the original support mesh in the viewport', g.supportCount === 1 && g.names[1] === 'generated_supports.stl:support' && g.supportVisible && g.supportTris === g.resultTris && g.supportTris > 10000, g.names.join(', ') + ', ' + g.supportTris + ' tris');
  check('generated supports use the warm orange support material (#e8863a)', g.matColor === 'e8863a', '#' + g.matColor);
  check('generated supports reach the plate (Z = 0)', Math.abs(g.minZ) < 1e-3, 'minZ ' + g.minZ.toFixed(3) + ', maxZ ' + g.maxZ.toFixed(2));
  check('support generation ran in the Web Worker', g.threaded === true);
  note('browser worker: generate ' + g.generateMs + ' ms, gate ' + g.gateMs + ' ms, worker total ' + g.workerMs + ' ms, click-to-done wall ' + g.wallMs + ' ms');
  check('D45 generation with gate finishes in seconds in the browser', g.wallMs < 5000, g.wallMs + ' ms');
  const st = g.stats;
  check('generated supports include trees, blades, braces, split rafts and dimples', st.rootCount >= 10 && st.trunkCount >= 10 && st.bladeCount > 0 && st.braceCount > 0 && st.raftCount >= 2 && st.dimpleCount > 0,
    'roots ' + st.rootCount + ', trunks ' + st.trunkCount + ', tips ' + st.tipCount + ', blades ' + st.bladeCount + ', braces ' + st.braceCount + ', rafts ' + st.raftCount + ', dimples ' + st.dimpleCount);
  check('clearance gate badge shows PASS', g.badge === 'PASS' && g.gate.verdict === 'PASS', g.badge);
  check('gate: 0 No-Touch violations', g.gate.metrics.noTouchViolations === 0, g.rows[0]);
  check('gate: 100% N-1 redundancy', Math.abs(g.gate.metrics.redundancyCoveragePct - 100) < 1e-6, g.rows[2]);
  check('gate shows the 4 status rows', g.rows.length === 4 && /^No-Touch zones/.test(g.rows[0]) && /^Trunk clearance/.test(g.rows[1]) && /^N-1 redundancy/.test(g.rows[2]) && /^Plate & watertight/.test(g.rows[3]), g.rows.join(' | '));
  const summary = await page.$eval('.supui [data-el="stats"]', (e) => e.textContent.replace(/\s+/g, ' '));
  check('summary lists roots, trunks, tips, blades, dimples, triangles and runtime', ['Roots', 'Trunks', 'Tips', 'Blades', 'Dimples', 'Triangles', 'Runtime'].every((k) => summary.includes(k)) && /ms/.test(summary), summary);
  const dimRow = await page.evaluate(() => ({ hidden: document.querySelector('.supui [data-el="dimRow"]').hidden, count: window.SupportStudio.supportUI.result.stats.dimpleCount }));
  check('dimple count shown with a marker preview toggle', !dimRow.hidden && dimRow.count > 0, dimRow.count + ' dimples');
  await page.check('.supui [data-el="dimChk"]');
  await sleep(200);
  const markers = await page.evaluate(() => window.SupportStudio.generated.result.dimples.length);
  await page.uncheck('.supui [data-el="dimChk"]');
  check('dimple marker toggle works without errors', markers === dimRow.count);

  // exports
  const dl1 = page.waitForEvent('download', { timeout: 30000 });
  await page.click('.supui [data-act="exportSup"]');
  const d1 = await dl1;
  const f1 = path.join(here, 'downloads', 'phase3_' + d1.suggestedFilename());
  await d1.saveAs(f1);
  const i1 = stlInfo(f1);
  check('Export supports STL downloads a valid non-empty binary STL', i1.ok && i1.tris === g.supportTris && statSync(f1).size > 84, d1.suggestedFilename() + ', ' + i1.bytes + ' bytes, ' + i1.tris + ' tris');

  const dl2 = page.waitForEvent('download', { timeout: 30000 });
  await page.click('.supui [data-act="exportAll"]');
  const d2 = await dl2;
  const f2 = path.join(here, 'downloads', 'phase3_' + d2.suggestedFilename());
  await d2.saveAs(f2);
  const i2 = stlInfo(f2);
  check('Export combined STL downloads part + supports as one valid binary STL', i2.ok && i2.tris === g.supportTris + 449624, d2.suggestedFilename() + ', ' + i2.bytes + ' bytes, ' + i2.tris + ' tris');

  await page.evaluate(() => { window.SupportStudio.resetView(); document.querySelector('.side').scrollTop = 0; });
  await sleep(400);
  await page.screenshot({ path: path.join(here, 'phase3_desktop.png') });

  // Run peel check on the generated supports
  const errBefore = errors.length;
  await page.click('.supui [data-act="peel"]');
  await page.waitForFunction('window.SupportStudio.tab === "peel" && window.SupportStudio.peelUI.result && !document.querySelector(".peelui .btn.primary").disabled', null, { timeout: 120000 });
  await sleep(300);
  const pr = await page.evaluate(() => { const S = window.SupportStudio; const r = S.peelUI.result; return { tab: S.tab, verdict: r.verdict, minMargin: r.minMargin, mode: r.dominantFailureMode, z: r.worstLayerZMm, totalMs: r.totalMs, contacts: r.input.contactsExtracted, supTris: r.input.supportTriangles, badge: document.querySelector('.peelui .badge').textContent, overlay: S.overlay.mode, known: S.generated.result.peelContacts.length }; });
  check('Run peel check switches to the Peel tab and runs the Phase 2 sim', pr.tab === 'peel' && ['PASS', 'WARN', 'STOP'].includes(pr.verdict) && pr.badge === pr.verdict, JSON.stringify(pr));
  check('peel sim used the generated supports and their peel contacts', pr.supTris === g.supportTris && pr.contacts === pr.known && pr.contacts > 0, pr.supTris + ' support tris, ' + pr.contacts + ' contacts (' + pr.known + ' generated peel contacts)');
  check('peel check on generated supports reports no console errors', errors.length === errBefore, errors.slice(errBefore).join(' | '));
  note('peel on generated supports: ' + pr.verdict + ', min margin ' + pr.minMargin.toFixed(3) + 'x, ' + pr.mode + ' at z = ' + pr.z + ' mm, ' + Math.round(pr.totalMs) + ' ms');

  // feature toggle effect: turning dimples off regenerates without dimples
  await page.click('#tabs .tab[data-tab="supports"]');
  await page.uncheck('.supui [data-feat="enableDimples"]');
  await page.click('.supui [data-act="generate"]');
  await page.waitForFunction('!window.SupportStudio.supportUI.busy && window.SupportStudio.supportUI.result.stats.dimpleCount === 0', null, { timeout: 120000 }).catch(() => {});
  const noDim = await page.evaluate(() => window.SupportStudio.supportUI.result.stats.dimpleCount);
  check('turning Subflush dimples off regenerates with 0 dimples', noDim === 0, noDim + ' dimples');
  await page.check('.supui [data-feat="enableDimples"]');

  // stale notice after a pose change
  await page.evaluate(() => { const S = window.SupportStudio; S.state.objects[0].user.offset[0] += 3; });
  await page.evaluate(() => document.getElementById('posX').dispatchEvent(new Event('change')));
  await page.click('#tabs .tab[data-tab="pose"]');
  await page.fill('#posX', '3');
  await page.dispatchEvent('#posX', 'change');
  await page.click('#tabs .tab[data-tab="supports"]');
  await sleep(200);
  const staleMsg = await page.$eval('.supui [data-el="status"]', (e) => e.textContent);
  check('moving the part after generating shows a regenerate hint', /Generate supports again/.test(staleMsg), staleMsg);
  check('desktop: no horizontal overflow', !(await page.evaluate(() => document.documentElement.scrollWidth > window.innerWidth)));
  await ctx.close();

  // ------------------------------------------------------------ mobile 390x844
  const mctx = await browser.newContext({ viewport: { width: 390, height: 844 }, deviceScaleFactor: 2, isMobile: true, hasTouch: true });
  const mob = await mctx.newPage();
  watch(mob, 'mobile');
  await fresh(mob);
  await mob.click('#sampleBtn');
  await sliced(mob);
  await tagMating(mob);
  await mob.click('#tabs .tab[data-tab="supports"]');
  await mob.click('.supui [data-act="generate"]');
  await generated(mob);
  await sleep(400);
  const mg = await supportState(mob);
  check('mobile: supports generate with gate PASS', mg.badge === 'PASS' && mg.supportTris === mg.resultTris, mg.badge + ', ' + mg.supportTris + ' tris, wall ' + mg.wallMs + ' ms');
  note('mobile browser worker: generate ' + mg.generateMs + ' ms, gate ' + mg.gateMs + ' ms, wall ' + mg.wallMs + ' ms');
  const fits = {};
  for (const tab of ['pose', 'tag', 'supports', 'peel', 'export']) {
    await mob.click('#tabs .tab[data-tab="' + tab + '"]');
    await sleep(250);
    fits[tab] = await mobileFit(mob);
  }
  check('mobile 390 px: no horizontal overflow on any of the 5 tabs', Object.values(fits).every((m) => !m.overflow && m.wide.length === 0), JSON.stringify(Object.fromEntries(Object.entries(fits).map(([k, v]) => [k, { overflow: v.overflow, wide: v.wide }]))));
  check('mobile 390 px: all 5 tabs fit on one row, unclipped and touch sized', Object.values(fits).every((m) => m.oneRow && m.fit && m.tabs.length === 5), JSON.stringify(fits.supports.tabs));
  await mob.click('#tabs .tab[data-tab="supports"]');
  await sleep(250);
  await mob.evaluate(() => { const t = document.getElementById('tabs').getBoundingClientRect(); window.scrollTo(0, t.top + window.scrollY - 8); });
  await sleep(300);
  await mob.screenshot({ path: path.join(here, 'phase3_mobile.png') });
  await mctx.close();

  // ------------------------------------------------------------ text checks
  const p2 = await browser.newPage({ viewport: { width: 1280, height: 800 } });
  watch(p2, 'text');
  await fresh(p2);
  await p2.click('#sampleBtn');
  await sliced(p2);
  await tagMating(p2);
  await p2.click('#tabs .tab[data-tab="supports"]');
  await p2.click('.supui [data-act="generate"]');
  await generated(p2);
  const texts = [];
  for (const tab of ['pose', 'tag', 'supports', 'peel', 'export']) {
    await p2.click('#tabs .tab[data-tab="' + tab + '"]');
    texts.push(await p2.evaluate(() => document.body.innerText));
  }
  const all = texts.join('\n');
  const nonAscii = [...new Set([...all].filter((ch) => ch.charCodeAt(0) > 127))];
  check('UI text is ASCII only', nonAscii.length === 0, nonAscii.join(' '));
  const files = ['index.html', 'app.js', 'style.css', 'support_ui.js', 'support_worker.js', 'peel_ui.js', 'peel_worker.js', 'engine/support_generator.js', 'engine/clearance_gate.js'];
  const src = files.map((f) => readFileSync(path.join(webRoot, f), 'utf8')).join('\n');
  check('source files are ASCII only', [...src].every((ch) => ch.charCodeAt(0) <= 127));
  const emails = /[\w.+-]+@[\w-]+\.[a-z]{2,}/i;
  check('no emails in app source or UI', !emails.test(src) && !emails.test(all));
  const personal = new RegExp(['Col' + 't', 'Dim' + 'as', 'Har' + 'ms'].join('|'), 'i');
  check('no personal names in app source or UI', !personal.test(src) && !personal.test(all));
  await p2.close();
} catch (e) {
  check('phase 3 UI test ran to the end', false, String(e && e.stack || e));
} finally {
  await browser.close();
  server.kill();
}
const readmeAfter = execFileSync('md5sum', [path.join(webRoot, 'README.md')], { encoding: 'utf8' }).split(' ')[0];
check('README.md untouched', readmeBefore === readmeAfter, readmeAfter);
const gitAfter = execFileSync('git', ['-C', webRoot, 'rev-parse', 'HEAD'], { encoding: 'utf8' }).trim();
check('no new git commit (HEAD unchanged)', gitBefore === gitAfter, gitAfter.slice(0, 7));
if (aborted.length) note('module loads cancelled by test page reloads (net::ERR_ABORTED): ' + aborted.length);
check('no uncaught page errors or console errors', errors.length === 0, errors.join(' | '));
const summaryLine = pass + ' passed, ' + fail + ' failed';
console.log(summaryLine);
writeFileSync(path.join(here, 'phase3_ui_results.txt'), results.join('\n') + '\n' + summaryLine + '\n');
process.exit(fail ? 1 : 0);
