// verify_phase4_ui.mjs - checks the Phase 4 UI (shared calibration profile, Auto-Pose in the Pose tab,
// Topo-Opt in the Supports tab) in headless Chromium through Playwright, against the real index.html
// (desktop 1280x800 and mobile 390x844).
// Usage: node tests/verify_phase4_ui.mjs
// Writes tests/phase4_desktop_autopose.png, tests/phase4_desktop_topo.png, tests/phase4_mobile.png
// and tests/phase4_ui_results.txt.
import { spawn, execFileSync } from 'node:child_process';
import { existsSync, readFileSync, writeFileSync, statSync, readdirSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import path from 'node:path';

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, '..');
const pwPath = ['/tmp/pw/node_modules/playwright-core/index.js', '/tmp/pw/node_modules/playwright-core/index.mjs'].find(existsSync);
const pw = await import(pwPath);
const chromium = pw.chromium || pw.default.chromium;
const port = 8817;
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
    if ((q.failure()?.errorText || '') === 'net::ERR_ABORTED') { aborted.push(tag + ' aborted: ' + q.url()); return; }
    errors.push(tag + ' requestfailed: ' + q.url() + ' ' + (q.failure()?.errorText || ''));
  });
}
const sliced = (page) => page.waitForFunction('window.SupportStudio && window.SupportStudio.state.slice && /sliced in/.test(document.getElementById("sliceStatus").textContent)', null, { timeout: 90000 });
async function fresh(page) {
  await page.goto(base + '?fresh=' + Date.now(), { waitUntil: 'networkidle' });
  await page.evaluate(() => { window.SupportStudio.clearSession(); localStorage.removeItem('support_studio.calibration.v1'); });
  await page.reload({ waitUntil: 'networkidle' });
  await page.waitForFunction('document.body.dataset.ready === "1"');
}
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
const mobileFit = (page) => page.evaluate(() => {
  const wide = [...document.querySelectorAll('body *')].filter((e) => { const r = e.getBoundingClientRect(); return r.width > 0 && (r.right > window.innerWidth + 1 || r.left < -1); }).map((e) => e.tagName + '.' + e.className).slice(0, 5);
  const tabs = [...document.querySelectorAll('#tabs .tab')].map((b) => { const r = b.getBoundingClientRect(); return { t: b.textContent.trim(), w: Math.round(r.width), h: Math.round(r.height), top: Math.round(r.top), clipped: b.scrollWidth > b.clientWidth + 1 }; });
  const oneRow = tabs.every((t) => Math.abs(t.top - tabs[0].top) <= 1);
  return { overflow: document.documentElement.scrollWidth > window.innerWidth, scrollWidth: document.documentElement.scrollWidth, wide, tabs, oneRow, fit: tabs.every((t) => !t.clipped && t.h >= 32) };
});
const pills = (page) => page.evaluate(() => [...document.querySelectorAll('.calpill')].map((p) => p.textContent.trim()));

async function runAutoPose(page) {
  await page.click('#tabs .tab[data-tab="pose"]');
  const t0 = Date.now();
  await page.click('.apfind');
  await page.waitForFunction('window.SupportStudio.autoPoseUI && !window.SupportStudio.autoPoseUI.busy && window.SupportStudio.autoPoseUI.result', null, { timeout: 120000 });
  return Date.now() - t0;
}
async function runTopo(page) {
  await page.click('#tabs .tab[data-tab="supports"]');
  await page.click('.supmode button[data-mode="topo"]');
  const t0 = Date.now();
  await page.click('.supui [data-act="generate"]');
  await page.waitForFunction('!window.SupportStudio.supportUI.busy && window.SupportStudio.supportUI.result && window.SupportStudio.supportUI.result.mode === "topo"', null, { timeout: 120000 });
  return Date.now() - t0;
}

try {
  // ------------------------------------------------------------ desktop
  const ctx = await browser.newContext({ viewport: { width: 1280, height: 800 }, acceptDownloads: true });
  const page = await ctx.newPage();
  watch(page, 'desktop');
  await fresh(page);

  const tabs = await page.$$eval('#tabs .tab', (bs) => bs.map((b) => b.textContent.trim()));
  check('inspector tabs are Pose, Tag, Supports, Peel, Export', JSON.stringify(tabs) === JSON.stringify(['Pose', 'Tag', 'Supports', 'Peel', 'Export']), tabs.join(' | '));

  const cal0 = await page.evaluate(() => { const c = window.SupportStudio.calibrationStore; return { state: c.state, status: c.get().status, ts: c.get().T_short, alpha: c.get().alpha }; });
  check('shared calibration starts from the assumed baseline', cal0.state === 'assumed' && cal0.status === 'assumed', JSON.stringify(cal0));
  const p0 = await pills(page);
  check('Pose and Supports show the calibration status badge (Assumed baseline)', p0.length >= 3 && p0.filter((t) => /Assumed baseline/.test(t)).length === p0.length, p0.join(' | '));

  await page.evaluate(() => window.SupportStudio.loadSample());
  await sliced(page);
  const findEnabled = await page.$eval('.apfind', (b) => !b.disabled);
  const toggles = await page.evaluate(() => ({ off: document.querySelector('.apsec [data-el="offCenter"]').checked, yaw: document.querySelector('.apsec [data-el="yaw"]').checked }));
  check('Auto-Pose section: Find best poses enabled after loading, both search toggles on by default', findEnabled && toggles.off && toggles.yaw, JSON.stringify(toggles));

  const apClick = await runAutoPose(page);
  await sleep(300);
  const ap = await page.evaluate(() => {
    const r = window.SupportStudio.autoPoseUI.result;
    return {
      cards: [...document.querySelectorAll('.apcard')].map((c) => c.innerText.replace(/\s+/g, ' ')),
      base: r.baseline.peelMargin, recs: r.recommendations.map((x) => ({ rank: x.rank, label: x.label, m: x.peelMargin, rot: x.rotationDeg, off: x.offsetMm })),
      runtimeMs: r.runtimeMs, wallMs: r.wallMs, threaded: r.threaded, status: document.querySelector('.apsec [data-el="status"]').textContent,
    };
  });
  check('Auto-Pose shows the Top 3 recommended pose cards', ap.cards.length === 3 && ap.recs.length === 3, ap.cards.join(' || '));
  check('Auto-Pose cards show rank, peel margin, rotation, offset, peak area, height and No-Touch overhang',
    ap.cards.every((c) => /^#\d/.test(c) && /\dx/.test(c) && /Rotation \(/.test(c) && /Offset \(/.test(c) && /Peak area/.test(c) && /Height/.test(c) && /No-Touch overhang/.test(c)));
  const bestM = Math.max(...ap.recs.map((r) => r.m));
  check('best recommended pose has a higher peel margin than the loaded baseline', bestM > ap.base, 'baseline ' + ap.base + 'x -> best ' + bestM + 'x');
  check('Auto-Pose ran in the Web Worker', ap.threaded === true);
  check('Auto-Pose finishes in a few seconds in the browser', apClick < 8000, apClick + ' ms click-to-cards');
  note('Auto-Pose: worker ' + ap.runtimeMs + ' ms, worker wall ' + ap.wallMs + ' ms, click-to-cards ' + apClick + ' ms; ' + ap.recs.map((r) => '#' + r.rank + ' ' + r.label + ' ' + r.m + 'x').join(', '));

  // apply pose #1 and compare the viewport geometry with transformPartPositions
  const sliceV0 = await page.evaluate(() => window.SupportStudio.state.sliceVersion);
  await page.click('.apcard[data-rank="1"]');
  await page.waitForFunction('window.SupportStudio.state.sliceVersion > ' + sliceV0 + ' && /sliced in/.test(document.getElementById("sliceStatus").textContent)', null, { timeout: 90000 });
  await sleep(300);
  const applied = await page.evaluate(async () => {
    const S = window.SupportStudio;
    const rec = S.autoPoseUI.result.recommendations[0];
    const { transformPartPositions } = await import('./engine/autopose.js');
    const o = S.tagTarget();
    const want = transformPartPositions(S.baseFramePositions(o), { rotationDeg: rec.rotationDeg, offsetMm: rec.offsetMm });
    const wp = o.mesh.geometry.getAttribute('position').array;
    o.mesh.updateMatrixWorld(true);
    const m = o.mesh.matrixWorld.elements;
    let maxd = 0, minZ = Infinity;
    for (let i = 0; i < wp.length; i += 3) {
      const x = wp[i], y = wp[i + 1], z = wp[i + 2];
      const X = m[0] * x + m[4] * y + m[8] * z + m[12], Y = m[1] * x + m[5] * y + m[9] * z + m[13], Z = m[2] * x + m[6] * y + m[10] * z + m[14];
      maxd = Math.max(maxd, Math.abs(X - want[i]), Math.abs(Y - want[i + 1]), Math.abs(Z - want[i + 2]));
      minZ = Math.min(minZ, Z);
    }
    const v = (id) => document.getElementById(id).value;
    return { maxd, minZ, target: rec.offsetMm.z, inputs: [v('rotX'), v('rotY'), v('rotZ'), v('posX'), v('posY'), v('posZ')], appliedClass: document.querySelector('.apcard[data-rank="1"]').classList.contains('applied'), status: document.querySelector('.apsec [data-el="status"]').textContent, slice: document.getElementById('sliceStatus').textContent };
  });
  check('clicking pose #1 places the part exactly as the Auto-Pose engine specifies', applied.maxd < 1e-3 && Math.abs(applied.minZ - applied.target) < 1e-3, 'max vertex diff ' + applied.maxd.toExponential(2) + ' mm, minZ ' + applied.minZ.toFixed(3));
  const supLeft = await page.evaluate(() => window.SupportStudio.state.objects.filter((q) => q.role === 'support').length);
  check('supports from the previous pose are removed when a recommended pose is applied', supLeft === 0, supLeft + ' support objects left');
  check('Pose inputs update to the applied pose and the card is marked applied', Math.abs(Number(applied.inputs[3]) - ap.recs[0].off.x) < 1e-3 && Math.abs(Number(applied.inputs[4]) - ap.recs[0].off.y) < 1e-3 && applied.appliedClass, applied.inputs.join(', '));
  check('applying a pose triggers a fresh slice', /sliced in/.test(applied.slice), applied.slice);
  note('pose #1 engine rotation (' + [ap.recs[0].rot.rx, ap.recs[0].rot.ry, ap.recs[0].rot.rz].join(', ') + ') shows in the Pose inputs as (' + applied.inputs.slice(0, 3).join(', ') + ') because the viewer composes rotations in XYZ Euler order');
  await page.evaluate(() => { window.SupportStudio.resetView(); document.querySelector('.side').scrollTop = 0; });
  await sleep(400);
  await page.screenshot({ path: path.join(here, 'phase4_desktop_autopose.png') });

  // reset pose, tag mating faces, Topo-Opt
  await page.click('#resetBtn');
  await sliced(page);
  const tg = await tagMating(page);
  check('Tag tab: mating faces tagged Mating / Dimple', tg.regions === 3 && tg.dimple > 15000, tg.regions + ' regions, ' + tg.dimple + ' faces');
  await page.click('#tabs .tab[data-tab="supports"]');
  const modeUI = await page.evaluate(() => ({
    labels: [...document.querySelectorAll('.supmode button')].map((b) => b.textContent.trim()),
    pressed: [...document.querySelectorAll('.supmode button')].map((b) => b.getAttribute('aria-pressed')),
  }));
  check('Supports tab has the Standard / Topo-Opt toggle, Standard selected by default', JSON.stringify(modeUI.labels) === JSON.stringify(['Standard', 'Topo-Opt']) && modeUI.pressed[0] === 'true', JSON.stringify(modeUI));
  await page.click('.supmode button[data-mode="topo"]');
  const topoCtl = await page.evaluate(() => ({
    shown: !document.querySelector('.supui [data-el="topoCtl"]').hidden,
    stdHidden: document.querySelector('.supui .supfeat').hidden,
    rem: document.querySelector('.supui [data-el="rem"]').value, remMin: document.querySelector('.supui [data-el="rem"]').min, remMax: document.querySelector('.supui [data-el="rem"]').max,
    target: document.querySelector('.supui [data-el="targetMargin"]').value,
    n1: document.querySelector('.supui [data-el="n1"]').checked,
    btn: document.querySelector('.supui [data-act="generate"]').textContent,
  }));
  check('Topo-Opt controls: removability 0.75 (0 to 1.5), target margin 2.0x, hard N-1 checked', topoCtl.shown && topoCtl.stdHidden && topoCtl.rem === '0.75' && topoCtl.remMin === '0' && topoCtl.remMax === '1.5' && topoCtl.target === '2.0' && topoCtl.n1, JSON.stringify(topoCtl));
  check('button reads Optimize supports in Topo-Opt mode', topoCtl.btn === 'Optimize supports', topoCtl.btn);

  const topoClick = await runTopo(page);
  await sleep(400);
  const tp = await page.evaluate(() => {
    const S = window.SupportStudio;
    const r = S.supportUI.result;
    const sups = S.state.objects.filter((o) => o.role === 'support');
    return {
      opt: r.optimization, gate: r.gate.verdict, wallMs: r.wallMs, runtimeMs: r.runtimeMs, threaded: r.threaded, stats: r.stats,
      optText: document.querySelector('.supui [data-el="opt"]').innerText.replace(/\s+/g, ' '),
      optHidden: document.querySelector('.supui [data-el="optSec"]').hidden,
      badge: document.querySelector('.supui [data-el="badge"]').textContent,
      names: S.state.objects.map((o) => o.name + ':' + o.role), supportTris: sups[0] ? sups[0].triangles : 0,
      mat: sups[0] ? sups[0].mesh.material.color.getHexString() : null,
      contacts: r.peelContacts.length, cal: r.optimization ? true : false,
      afterHidden: document.querySelector('.supui [data-el="after"]').hidden,
    };
  });
  check('Topo-Opt supports replace the support mesh in the viewport', tp.supportTris > 5000 && tp.supportTris === tp.stats.triCount && tp.names.some((n) => n === 'generated_supports.stl:support'), tp.supportTris + ' tris');
  check('Topo-Opt supports use the warm orange support material (#e8863a)', tp.mat === 'e8863a', '#' + tp.mat);
  check('Topo-Opt ran in the Web Worker', tp.threaded === true);
  check('Topo-Opt finishes in seconds in the browser', topoClick < 8000, topoClick + ' ms');
  const o = tp.opt;
  check('Optimization summary shows volume reduction, struts pruned, N-1 survival, removability and runtime',
    !tp.optHidden && /Volume reduction/.test(tp.optText) && /-\d+\.\d%/.test(tp.optText) && /Struts pruned/.test(tp.optText) && /N-1 survival/.test(tp.optText) && /Removability/.test(tp.optText) && /Runtime/.test(tp.optText), tp.optText);
  check('Topo-Opt reduces support volume', o.volumeReductionPct > 0 && o.finalVolumeMm3 < o.initialVolumeMm3, '-' + o.volumeReductionPct + '%');
  check('Topo-Opt N-1 survival is 100%', Number(o.n1SurvivalPct) === 100, o.n1SurvivalPct + '%');
  check('Topo-Opt removability score is reported', o.removabilityScore > 0 && o.removabilityScore <= 1, String(o.removabilityScore));
  check('clearance gate badge shows PASS for Topo-Opt supports', tp.badge === 'PASS' && tp.gate === 'PASS', tp.badge);
  note('Topo-Opt: worker ' + tp.runtimeMs + ' ms, click-to-done wall ' + tp.wallMs + ' ms; volume ' + o.initialVolumeMm3 + ' -> ' + o.finalVolumeMm3 + ' mm3 (-' + o.volumeReductionPct + '%), struts ' + o.initialStruts + ' -> ' + o.finalStruts + ', removability ' + o.removabilityScore);

  const dl1 = page.waitForEvent('download', { timeout: 30000 });
  await page.click('.supui [data-act="exportSup"]');
  const d1 = await dl1;
  const f1 = path.join(here, 'downloads', 'phase4_' + d1.suggestedFilename());
  await d1.saveAs(f1);
  const i1 = stlInfo(f1);
  check('Export supports STL (Topo-Opt) downloads a valid binary STL', i1.ok && i1.tris === tp.supportTris, i1.bytes + ' bytes, ' + i1.tris + ' tris');
  const dl2 = page.waitForEvent('download', { timeout: 30000 });
  await page.click('.supui [data-act="exportAll"]');
  const d2 = await dl2;
  const f2 = path.join(here, 'downloads', 'phase4_' + d2.suggestedFilename());
  await d2.saveAs(f2);
  const i2 = stlInfo(f2);
  check('Export combined STL (Topo-Opt) downloads part + supports as one valid binary STL', i2.ok && i2.tris === tp.supportTris + 449624, i2.bytes + ' bytes, ' + i2.tris + ' tris');
  await page.evaluate(() => { window.SupportStudio.resetView(); document.querySelector('.side').scrollTop = 0; });
  await sleep(400);
  await page.screenshot({ path: path.join(here, 'phase4_desktop_topo.png') });
  await page.evaluate(() => { document.querySelector('.supui [data-el="optSec"]').scrollIntoView({ block: 'end' }); });
  await sleep(300);
  await page.screenshot({ path: path.join(here, 'phase4_desktop_topo_summary.png') });

  // peel check on Topo-Opt supports, with the shared calibration
  await page.click('.supui [data-act="peel"]');
  await page.waitForFunction('window.SupportStudio.tab === "peel" && window.SupportStudio.peelUI.result && !document.querySelector(".peelui .btn.primary").disabled', null, { timeout: 120000 });
  const pr = await page.evaluate(() => { const S = window.SupportStudio; const r = S.peelUI.result; const inp = S.peelUI.inputs; return { verdict: r.verdict, m: r.minMargin, supTris: r.input.supportTriangles, contacts: r.input.contactsExtracted, known: S.generated.result.peelContacts.length, vat: inp.vat, resin: inp.resin }; });
  check('Run peel check works on Topo-Opt supports', ['PASS', 'WARN', 'STOP'].includes(pr.verdict) && pr.supTris === tp.supportTris && pr.contacts === pr.known && pr.contacts > 0, pr.verdict + ' ' + pr.m.toFixed(3) + 'x, ' + pr.contacts + ' contacts');
  check('Peel sim reads the shared calibration profile (Aged 113k tension)', Math.abs(pr.vat.T_short_N_per_mm - 0.4215) < 1e-6 && Math.abs(pr.vat.alpha - 1.1712) < 1e-6, JSON.stringify({ ts: pr.vat.T_short_N_per_mm, alpha: pr.vat.alpha }));
  const baseMargin = pr.m;

  // calibration override
  const tearInput = page.locator('.peelui label', { hasText: 'Tip tear strength (MPa)' }).locator('input');
  await tearInput.fill('20');
  await tearInput.dispatchEvent('input');
  await sleep(200);
  const ov = await page.evaluate(() => ({ state: window.SupportStudio.calibrationStore.state, tear: window.SupportStudio.calibrationStore.get().tipTearStrengthMPa, pill: document.querySelector('.peelui [data-el="calPill"]').textContent, stored: localStorage.getItem('support_studio.calibration.v1') }));
  const pOv = await pills(page);
  check('editing tip tear strength switches the badge to Custom override', ov.state === 'custom' && ov.tear === 20 && ov.pill === 'Custom override', JSON.stringify(ov).slice(0, 200));
  check('Pose and Supports badges follow the shared profile (Custom override)', pOv.filter((t) => /Custom override/.test(t)).length >= 2, pOv.join(' | '));
  check('custom override is kept in localStorage', Boolean(ov.stored) && /"tipTearStrengthMPa": 20/.test(ov.stored));

  await page.click('.peelui .btn.primary');
  await page.waitForFunction('window.SupportStudio.peelUI.result && !document.querySelector(".peelui .btn.primary").disabled', null, { timeout: 120000 });
  const pr2 = await page.evaluate(() => ({ m: window.SupportStudio.peelUI.result.minMargin, tear: window.SupportStudio.peelUI.inputs.resin.tipTearStrengthMpa }));
  check('Peel sim uses the overridden calibration value', pr2.tear === 20 && pr2.m !== baseMargin, 'tear ' + pr2.tear + ', margin ' + baseMargin.toFixed(3) + 'x -> ' + pr2.m.toFixed(3) + 'x');

  // Auto-Pose and Topo-Opt read the live override too
  await page.reload({ waitUntil: 'networkidle' });
  await page.waitForFunction('document.body.dataset.ready === "1"');
  const persisted = await page.evaluate(() => ({ state: window.SupportStudio.calibrationStore.state, tear: window.SupportStudio.calibrationStore.get().tipTearStrengthMPa }));
  check('calibration override survives a page reload', persisted.state === 'custom' && persisted.tear === 20, JSON.stringify(persisted));
  await sliced(page).catch(() => {});
  await page.click('#tabs .tab[data-tab="peel"]');

  const dl3 = page.waitForEvent('download', { timeout: 30000 });
  await page.click('.peelui [data-act="exportCal"]');
  const d3 = await dl3;
  const f3 = path.join(here, 'downloads', 'phase4_' + d3.suggestedFilename());
  await d3.saveAs(f3);
  const exported = JSON.parse(readFileSync(f3, 'utf8'));
  check('Export calibration JSON downloads the live profile', exported.tipTearStrengthMPa === 20 && exported.status === 'custom', d3.suggestedFilename() + ', tipTearStrengthMPa ' + exported.tipTearStrengthMPa + ', status ' + exported.status);

  await page.click('.peelui [data-act="resetCal"]');
  await sleep(200);
  const rs = await page.evaluate(() => ({ state: window.SupportStudio.calibrationStore.state, tear: window.SupportStudio.calibrationStore.get().tipTearStrengthMPa, pill: document.querySelector('.peelui [data-el="calPill"]').textContent, input: [...document.querySelectorAll('.peelui label')].find((l) => /Tip tear/.test(l.textContent)).querySelector('input').value, stored: localStorage.getItem('support_studio.calibration.v1') }));
  check('Reset to assumed restores the baseline and the badge', rs.state === 'assumed' && rs.tear === 14 && rs.pill === 'Assumed baseline' && Number(rs.input) === 14 && !rs.stored, JSON.stringify(rs));

  // import: full calibration JSON, then Film Tension Tuner JSON
  await page.click('.peelui [data-act="importCal"]');
  await page.fill('.peelui [data-el="importArea"]', JSON.stringify({ normalExposureS: 3.2, greenModulusMPa: 700, adhesionStressMPa: 0.45, peelSpeedMode: 'fast' }));
  await page.click('.peelui [data-act="applyImport"]');
  await sleep(150);
  const im1 = await page.evaluate(() => { const c = window.SupportStudio.calibrationStore.get(); return { state: window.SupportStudio.calibrationStore.state, exp: c.normalExposureS, mod: c.greenModulusMPa, adh: c.adhesionStressMPa, speed: c.peelSpeedMode, sel: document.querySelector('.peelui [data-el="peelSpeed"]').value }; });
  check('Import calibration JSON applies full/partial calibration fields', im1.state === 'custom' && im1.exp === 3.2 && im1.mod === 700 && im1.adh === 0.45 && im1.speed === 'fast' && im1.sel === 'fast', JSON.stringify(im1));
  await page.evaluate(() => { document.querySelector('.peelui [data-el="importArea"]').parentElement.hidden = false; });
  await page.fill('.peelui [data-el="importArea"]', JSON.stringify({ T_short_N_per_mm: 0.5, alpha: 0.8, film_cycles: 50000 }));
  await page.click('.peelui [data-act="applyImport"]');
  await sleep(150);
  const im2 = await page.evaluate(() => { const c = window.SupportStudio.calibrationStore.get(); return { ts: c.T_short, alpha: c.alpha, tl: c.T_long, mod: c.greenModulusMPa, inTs: [...document.querySelectorAll('.peelui input[type=number]')][0].value }; });
  check('Import calibration JSON accepts Film Tension Tuner JSON and keeps other overrides', Math.abs(im2.ts - 0.5) < 1e-9 && Math.abs(im2.alpha - 0.8) < 1e-9 && Math.abs(im2.tl - 0.4) < 1e-3 && im2.mod === 700, JSON.stringify(im2));
  await page.evaluate(() => { document.querySelector('.peelui [data-el="importArea"]').parentElement.hidden = false; });
  await page.fill('.peelui [data-el="importArea"]', '{not json');
  await page.click('.peelui [data-act="applyImport"]');
  await sleep(150);
  const bad = await page.$eval('.peelui [data-el="calNote"]', (e) => e.textContent + '|' + e.classList.contains('err'));
  check('invalid calibration JSON shows a plain error and changes nothing', /Invalid calibration JSON/.test(bad) && /true$/.test(bad), bad);

  // presets
  await page.click('.peelui [data-act="resetCal"]');
  await page.click('.peelui .seg button[data-preset="nominal"]');
  const pn = await page.evaluate(() => { const c = window.SupportStudio.calibrationStore.get(); return { ts: c.T_short, state: window.SupportStudio.calibrationStore.state }; });
  await page.click('.peelui .seg button[data-preset="fast_peel"]');
  const pf = await page.evaluate(() => { const c = window.SupportStudio.calibrationStore.get(); return { ts: c.T_short, speed: c.peelSpeedMode, state: window.SupportStudio.calibrationStore.state }; });
  await page.click('.peelui .seg button[data-preset="aged113k"]');
  const pa = await page.evaluate(() => { const c = window.SupportStudio.calibrationStore.get(); return { ts: c.T_short, speed: c.peelSpeedMode, state: window.SupportStudio.calibrationStore.state }; });
  check('presets Nominal, Fast peel and Aged 113k update the shared profile and stay Assumed baseline', pn.ts === 0.52 && pn.state === 'assumed' && pf.speed === 'fast' && pf.state === 'assumed' && Math.abs(pa.ts - 0.4215) < 1e-9 && pa.speed === 'slow' && pa.state === 'assumed', JSON.stringify({ pn, pf, pa }));

  // badge link jumps to the Peel calibration section
  await page.click('#tabs .tab[data-tab="pose"]');
  await page.click('.apsec [data-act="editCal"]');
  await sleep(200);
  check('calibration badge in the Pose tab links to the Peel calibration section', (await page.evaluate(() => window.SupportStudio.tab)) === 'peel');

  // Auto-Pose and Topo-Opt with an override: confirm the engines receive it
  await tearInput.fill('22');
  await tearInput.dispatchEvent('input');
  await sleep(150);
  await runAutoPose(page);
  const apCal = await page.evaluate(() => { const r = window.SupportStudio.autoPoseUI.result; return { recommendations: r.recommendations.map((x) => ({ m: x.peelMargin })), cal: r.calibrationUsed, status: document.querySelector('.apsec [data-el="status"]').textContent }; });
  const topoOvClick = await runTopo(page);
  const topoOv = await page.evaluate(() => window.SupportStudio.supportUI.result.optimization);
  note('with tip tear override 22 MPa: Auto-Pose best ' + Math.max(...apCal.recommendations.map((r) => r.m)) + 'x (baseline run best ' + bestM + 'x); Topo-Opt volume reduction ' + topoOv.volumeReductionPct + '% (baseline run ' + o.volumeReductionPct + '%), click-to-done ' + topoOvClick + ' ms');
  const topoCal = await page.evaluate(() => window.SupportStudio.supportUI.result.calibrationUsed);
  check('Auto-Pose and Topo-Opt read the live calibration override', apCal.cal && apCal.cal.tipTearStrengthMPa === 22 && topoCal && topoCal.tipTearStrengthMPa === 22, JSON.stringify({ autoPose: apCal.cal, topo: topoCal }));
  await page.evaluate(() => window.SupportStudio.calibrationStore.reset());
  await ctx.close();

  // ------------------------------------------------------------ mobile 390x844
  const mctx = await browser.newContext({ viewport: { width: 390, height: 844 }, deviceScaleFactor: 2, isMobile: true, hasTouch: true, acceptDownloads: true });
  const mob = await mctx.newPage();
  watch(mob, 'mobile');
  await fresh(mob);
  await mob.evaluate(() => window.SupportStudio.loadSample());
  await sliced(mob);
  const mAp = await runAutoPose(mob);
  await tagMating(mob);
  const mTopo = await runTopo(mob);
  await sleep(300);
  const mres = await mob.evaluate(() => ({ cards: document.querySelectorAll('.apcard').length, badge: document.querySelector('.supui [data-el="badge"]').textContent, opt: document.querySelector('.supui [data-el="opt"]').innerText.replace(/\s+/g, ' ') }));
  check('mobile: Auto-Pose cards and Topo-Opt summary render', mres.cards === 3 && mres.badge === 'PASS', mres.cards + ' cards, gate ' + mres.badge + '; ' + mres.opt);
  note('mobile timings: Auto-Pose click-to-cards ' + mAp + ' ms, Topo-Opt click-to-done ' + mTopo + ' ms');
  const fits = {};
  for (const tab of ['pose', 'tag', 'supports', 'peel', 'export']) {
    await mob.click('#tabs .tab[data-tab="' + tab + '"]');
    await sleep(250);
    fits[tab] = await mobileFit(mob);
  }
  check('mobile 390 px: no horizontal overflow on any of the 5 tabs', Object.values(fits).every((m) => !m.overflow && m.wide.length === 0), JSON.stringify(Object.fromEntries(Object.entries(fits).map(([k, v]) => [k, { overflow: v.overflow, wide: v.wide }]))));
  check('mobile 390 px: all 5 tabs fit on one row, unclipped and touch sized', Object.values(fits).every((m) => m.oneRow && m.fit && m.tabs.length === 5), JSON.stringify(fits.supports.tabs));
  const cardFit = await mob.evaluate(() => { const c = [...document.querySelectorAll('.apcard')]; return c.every((e) => e.scrollWidth <= e.clientWidth + 1); });
  check('mobile: Auto-Pose cards are not clipped', cardFit);
  await mob.click('#tabs .tab[data-tab="supports"]');
  await sleep(250);
  await mob.evaluate(() => { const t = document.getElementById('tabs').getBoundingClientRect(); window.scrollTo(0, t.top + window.scrollY - 8); });
  await sleep(300);
  await mob.screenshot({ path: path.join(here, 'phase4_mobile.png'), fullPage: true });
  await mctx.close();

  // ------------------------------------------------------------ text checks
  const p2 = await browser.newPage({ viewport: { width: 1280, height: 800 } });
  watch(p2, 'text');
  await fresh(p2);
  await p2.evaluate(() => window.SupportStudio.loadSample());
  await sliced(p2);
  await runAutoPose(p2);
  await tagMating(p2);
  await runTopo(p2);
  await p2.click('.peelui [data-act="importCal"]').catch(() => {});
  const texts = [];
  for (const tab of ['pose', 'tag', 'supports', 'peel', 'export']) {
    await p2.click('#tabs .tab[data-tab="' + tab + '"]');
    texts.push(await p2.evaluate(() => document.body.innerText));
  }
  const all = texts.join('\n');
  const nonAscii = [...new Set([...all].filter((ch) => ch.charCodeAt(0) > 127))];
  check('UI text is ASCII only', nonAscii.length === 0, nonAscii.join(' '));
  const files = ['index.html', 'app.js', 'style.css', 'session.js', 'calibration_store.js', 'autopose_ui.js', 'phase4_worker.js', 'support_ui.js', 'support_worker.js', 'peel_ui.js', 'peel_worker.js', 'engine/calibration_profile.js', 'engine/autopose.js', 'engine/topo_optimizer.js', 'engine/support_generator.js', 'engine/clearance_gate.js'];
  const src = files.map((f) => readFileSync(path.join(webRoot, f), 'utf8')).join('\n');
  check('source files are ASCII only', [...src].every((ch) => ch.charCodeAt(0) <= 127));
  const emails = /[\w.+-]+@[\w-]+\.[a-z]{2,}/i;
  check('no emails in app source or UI', !emails.test(src) && !emails.test(all));
  await p2.close();
} catch (e) {
  check('phase 4 UI test ran to the end', false, String(e && e.stack || e));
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
writeFileSync(path.join(here, 'phase4_ui_results.txt'), results.join('\n') + '\n' + summaryLine + '\n');
process.exit(fail ? 1 : 0);
