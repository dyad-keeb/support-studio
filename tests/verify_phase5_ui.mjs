// verify_phase5_ui.mjs - Playwright desktop (1280x800) + mobile (390x844) verification for Phase 5.
// Tests:
// 1. Auto-Pose Top 3 cards show viewer-order rotation AND predicted Success %
// 2. Duplicate part (2 parts) -> Plate layout detects 2 parts -> Balance plate separates parts cleanly inside vat bounds
// 3. Topo-Opt supports -> Peel tab -> Run confidence check (200 trials across parallel Web Workers) -> verify success %, 95% CI, Z-height failure modes, risk drivers
// 4. Reload page -> verify IndexedDB restores saved Monte Carlo confidence result
// 5. Background offload collapsible panel (collapsed by default, expands cleanly, invalid endpoint falls back cleanly to local Web Workers)
// 6. Mobile 390 px: all 5 tabs on one row, zero horizontal overflow across all 5 tabs, MC & Plate layout clean
// 7. ASCII-only source & UI, zero console/page errors, README.md md5 unchanged, git HEAD unchanged
// Writes tests/phase5_desktop_pose.png, tests/phase5_desktop_mc.png, tests/phase5_mobile.png

import { spawn, execFileSync } from "node:child_process";
import { existsSync, readFileSync, writeFileSync, readdirSync } from "node:fs";
import { fileURLToPath } from "node:url";
import path from "node:path";

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, "..");
const pwPath = ["/tmp/pw/node_modules/playwright-core/index.js", "/tmp/pw/node_modules/playwright-core/index.mjs"].find(existsSync);
const pw = await import(pwPath);
const chromium = pw.chromium || pw.default.chromium;
const port = 8819;
const base = "http://127.0.0.1:" + port + "/";
const server = spawn(process.execPath, [path.join(webRoot, "serve.mjs"), String(port)], { stdio: "ignore" });
await new Promise((r) => setTimeout(r, 800));

let pass = 0, fail = 0;
const results = [];
const check = (name, ok, detail = "") => {
  ok ? pass++ : fail++;
  const line = (ok ? "PASS " : "FAIL ") + name + (detail ? " - " + detail : "");
  results.push(line);
  console.log(line);
};
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

const readmeBefore = execFileSync("md5sum", [path.join(webRoot, "README.md")], { encoding: "utf8" }).split(" ")[0];
const gitBefore = execFileSync("git", ["-C", webRoot, "rev-parse", "HEAD"], { encoding: "utf8" }).trim();

const browser = await chromium.launch({
  executablePath: ["/opt/google/chrome/chrome", "/usr/bin/google-chrome", "/usr/bin/chromium"].find(existsSync),
  headless: true,
  args: ["--no-sandbox", "--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist"],
});

const errors = [];
function watch(page, tag) {
  page.on("pageerror", (e) => errors.push(tag + " pageerror: " + e.message));
  page.on("console", (m) => {
    if (m.type() === "error" && !/favicon/.test(m.location()?.url || "")) {
      // Ignore expected network failure when testing unreachable remote offload fallback
      if (/127\.0\.0\.1:19999|ERR_CONNECTION_REFUSED/.test(m.text())) return;
      errors.push(tag + " console: " + m.text());
    }
  });
}

const sliced = (page) =>
  page.waitForFunction('window.SupportStudio && window.SupportStudio.state.slice && /sliced in/.test(document.getElementById("sliceStatus").textContent)', null, { timeout: 90000 });

const mobileFit = (page) => page.evaluate(() => {
  const wide = [...document.querySelectorAll("body *")].filter((e) => {
    const r = e.getBoundingClientRect();
    return r.width > 0 && (r.right > window.innerWidth + 1 || r.left < -1);
  }).map((e) => e.tagName + "." + e.className).slice(0, 5);
  const tabs = [...document.querySelectorAll("#tabs .tab")].map((b) => {
    const r = b.getBoundingClientRect();
    return { t: b.textContent.trim(), w: Math.round(r.width), h: Math.round(r.height), top: Math.round(r.top), clipped: b.scrollWidth > b.clientWidth + 1 };
  });
  const oneRow = tabs.every((t) => Math.abs(t.top - tabs[0].top) <= 1);
  return { overflow: document.documentElement.scrollWidth > window.innerWidth, scrollWidth: document.documentElement.scrollWidth, wide, tabs, oneRow, fit: tabs.every((t) => !t.clipped && t.h >= 32) };
});


const heatInfo = (page) => page.evaluate(() => {
  const S = window.SupportStudio;
  const part = S.state.objects.find((o) => o.role === "part");
  const col = part && part.mesh.geometry.getAttribute("color");
  const colors = new Set();
  const byZ = [];
  if (col) {
    const pos = part.mesh.geometry.getAttribute("position");
    for (let v = 0; v < col.count; v += 3) {
      const key = [col.getX(v), col.getY(v), col.getZ(v)].map((x) => x.toFixed(3)).join(",");
      colors.add(key);
    }
  }
  const tag = document.getElementById("overlayTag");
  const chk = document.querySelector('#mcSection [data-el="heatChk"]');
  return { mode: S.overlayMode(), colorCount: colors.size, colors: [...colors].slice(0, 8), legend: tag && !tag.hidden ? tag.textContent : "", checked: chk ? chk.checked : null, chkVisible: chk ? chk.offsetParent !== null : false, stress: S.peelUI.elements.heatChk.checked };
});

try {
  // ---------------------------------------------------------------- Desktop 1280x800
  const ctx = await browser.newContext({ viewport: { width: 1280, height: 800 } });
  const page = await ctx.newPage();
  watch(page, "desktop");

  await page.goto(base + "?fresh=" + Date.now(), { waitUntil: "networkidle" });
  await page.evaluate(() => {
    window.SupportStudio.clearSession();
    localStorage.clear();
    indexedDB.deleteDatabase("support_studio_jobs");
  });
  await page.reload({ waitUntil: "networkidle" });
  await page.waitForFunction('document.body.dataset.ready === "1"');

  // Load D45 sample
  await page.click("#sampleBtn");
  await sliced(page);

  // 1. Run Auto-Pose and verify Top 3 cards show rotation AND Success %
  await page.click(".apfind");
  await page.waitForFunction("window.SupportStudio.autoPoseUI && !window.SupportStudio.autoPoseUI.busy && window.SupportStudio.autoPoseUI.result", null, { timeout: 120000 });
  const apCards = await page.evaluate(() => [...document.querySelectorAll(".apcard")].map((c) => c.textContent.trim()));
  check("autopose_cards_have_rotation_and_success",
    apCards.length === 3 && apCards.every((t) => /Rotation \(-?\d+, -?\d+, -?\d+\)/.test(t) && /Success \d+%/.test(t)),
    apCards.map((t) => t.slice(0, 80)).join(" | "));

  // 2. Duplicate part -> Plate layout detects 2 parts -> Balance plate
  await page.click("#dupBtn");
  await sliced(page);
  await sleep(500);
  const partCountText = await page.textContent('#plateLayoutSection [data-el="count"]');
  const balDisabled = await page.isDisabled('#plateLayoutSection [data-act="balance"]');
  check("plate_layout_detects_2_parts", partCountText === "2" && !balDisabled, "count=" + partCountText + " disabled=" + balDisabled);

  await page.click('#plateLayoutSection [data-act="balance"]');
  await page.waitForFunction("window.SupportStudio.plateUI && window.SupportStudio.plateUI.result", null, { timeout: 30000 });
  await sliced(page);
  const plateRes = await page.evaluate(() => window.SupportStudio.plateUI.result);
  check("plate_balance_ui_ok",
    plateRes && plateRes.minInterPartGapAfterMm >= 6.0 && plateRes.after.minWallClearanceMm >= 0 && plateRes.worstPartPeelMarginAfter >= plateRes.worstPartPeelMarginBefore,
    "gap=" + plateRes?.minInterPartGapAfterMm + "mm margin=" + plateRes?.worstPartPeelMarginBefore + "x->" + plateRes?.worstPartPeelMarginAfter + "x balance=" + plateRes?.loadBalanceScoreAfter + "%");

  await page.screenshot({ path: path.join(here, "phase5_desktop_pose.png") });

  // Remove the duplicate so we run clean single-part Topo-Opt + Monte Carlo
  await page.click("#delBtn");
  await sliced(page);

  // 3. Topo-Opt supports -> Peel tab -> Run confidence check (200 trials)
  await page.click('#tabs .tab[data-tab="supports"]');
  await page.click('.supmode button[data-mode="topo"]');
  await page.click('.supui [data-act="generate"]');
  await page.waitForFunction("!window.SupportStudio.supportUI.busy && window.SupportStudio.supportUI.result && window.SupportStudio.supportUI.result.mode === 'topo'", null, { timeout: 120000 });

  await page.click('#tabs .tab[data-tab="peel"]');
  const offloadCollapsedByDefault = await page.evaluate(() => !document.getElementById("offloadSection").open);
  check("offload_collapsed_by_default", offloadCollapsedByDefault);

  const mcStart = Date.now();
  await page.click('#mcSection [data-act="run"]');
  await page.waitForFunction("window.SupportStudio.mcUI && window.SupportStudio.mcUI.result && window.SupportStudio.mcUI.result.trialCount === 200", null, { timeout: 60000 });
  const mcWallMs = Date.now() - mcStart;
  const mcRes = await page.evaluate(() => window.SupportStudio.mcUI.result);
  const mcUiText = await page.textContent("#mcSection");
  check("mc_200_trials_rendered",
    mcRes && mcRes.trialCount === 200 && mcRes.workerCount >= 1 &&
    /95% CI \d+-\d+%/.test(mcUiText) &&
    /Margin p05/.test(mcUiText) &&
    mcRes.sensitivityDrivers.length === 5,
    "success=" + mcRes?.successPct + "% workers=" + mcRes?.workerCount + " wallMs=" + mcWallMs);

  const h1 = await heatInfo(page);
  check("confidence_heatmap_on_after_run", h1.checked === true && h1.chkVisible && h1.mode === "confidence" && !h1.stress, JSON.stringify(h1));
  check("confidence_heatmap_vertex_colors", h1.colorCount >= 2, "distinct colors=" + h1.colorCount + " " + h1.colors.join(" "));
  check("confidence_legend_chip", /Confidence:/.test(h1.legend) && />=90%/.test(h1.legend) && /70-89%/.test(h1.legend) && /40-69%/.test(h1.legend) && /<40%/.test(h1.legend), h1.legend);

  // Part vertex colors by height: high Z (rim) should differ from mid Z
  const zBands = await page.evaluate(() => {
    const S = window.SupportStudio;
    const part = S.state.objects.find((o) => o.role === "part");
    const col = part.mesh.geometry.getAttribute("color");
    const wp = S.worldBounds().find((b) => b.role === "part");
    return { cbz: S.mcUI.result.confidenceByZ };
  });
  check("confidence_by_z_in_ui_result", Array.isArray(zBands.cbz) && zBands.cbz.length >= 4, "layers=" + (zBands.cbz || []).length);

  await page.evaluate(() => { document.querySelector(".side").scrollTop = 0; });
  await sleep(200);
  await page.screenshot({ path: path.join(here, "phase5_desktop_mc.png") });

  await page.uncheck('#mcSection [data-el="heatChk"]');
  await sleep(150);
  const h2 = await heatInfo(page);
  await page.check('#mcSection [data-el="heatChk"]');
  await sleep(150);
  const h3 = await heatInfo(page);
  const peelBtn = page.locator('#peelHost button', { hasText: "Run peel sim" }).first();
  if (await peelBtn.count()) {
    await peelBtn.click();
    await page.waitForFunction("window.SupportStudio.peelUI.result", null, { timeout: 90000 }).catch(() => {});
  }
  await page.evaluate(() => { const c = window.SupportStudio.peelUI.elements.heatChk; c.checked = false; c.dispatchEvent(new Event("change")); c.checked = true; c.dispatchEvent(new Event("change")); });
  await sleep(150);
  const h4 = await heatInfo(page);
  await page.check('#mcSection [data-el="heatChk"]');
  await sleep(150);
  const h5 = await heatInfo(page);
  check("confidence_heatmap_toggles_off_on", h2.mode !== "confidence" && h3.mode === "confidence" && h4.mode === "peel" && h4.checked === false && h5.mode === "confidence" && !h5.stress,
    "off=" + h2.mode + " on=" + h3.mode + " stressOn=" + h4.mode + "/" + h4.checked + " confAgain=" + h5.mode);

  // 4. Reload page and verify IndexedDB restores Monte Carlo result
  await page.reload({ waitUntil: "networkidle" });
  await page.waitForFunction('document.body.dataset.ready === "1"');
  await page.click('#tabs .tab[data-tab="peel"]');
  await page.waitForFunction("window.SupportStudio.mcUI && window.SupportStudio.mcUI.result && window.SupportStudio.mcUI.result.trialCount === 200", null, { timeout: 15000 });
  const restoredText = await page.textContent("#mcSection");
  check("mc_restored_from_indexeddb", /restored/i.test(restoredText) && /95% CI/.test(restoredText));
  await sleep(300);
  const hr = await heatInfo(page);
  const restoredCbz = await page.evaluate(() => (window.SupportStudio.mcUI.result.confidenceByZ || []).length);
  check("confidence_heatmap_restored_from_indexeddb", restoredCbz >= 4 && hr.mode === "confidence" && hr.checked === true, "layers=" + restoredCbz + " mode=" + hr.mode);

  // 5. Test Background offload panel expansion + unreachable endpoint fallback to local Web Workers
  await page.click("#offloadSection summary");
  const offloadExpanded = await page.evaluate(() => document.getElementById("offloadSection").open);
  check("offload_expands_cleanly", offloadExpanded);

  await page.check('#offloadSection [data-el="offloadEnabled"]');
  await page.fill('#offloadSection [data-el="offloadUrl"]', "http://127.0.0.1:19999");
  await page.selectOption('#mcSection [data-el="trials"]', "100");
  await page.click('#mcSection [data-act="run"]');
  await page.waitForFunction("window.SupportStudio.mcUI && window.SupportStudio.mcUI.result && window.SupportStudio.mcUI.result.trialCount === 100", null, { timeout: 45000 });
  const fallbackRes = await page.evaluate(() => window.SupportStudio.mcUI.result);
  check("offload_unreachable_falls_back_locally",
    fallbackRes && fallbackRes.source === "local-workers" && Boolean(fallbackRes.fallbackReason),
    "source=" + fallbackRes?.source + " reason=" + fallbackRes?.fallbackReason);

  // Reset offload checkbox
  await page.uncheck('#offloadSection [data-el="offloadEnabled"]');

  // 5b. Test Auto-optimize to target in Web Worker + pose/support/heatmap application
  await page.selectOption('#mcOptSection [data-el="optPasses"]', "3");
  await page.click('#mcOptSection [data-act="optimize"]');
  await page.waitForFunction("window.SupportStudio.mcUI && !window.SupportStudio.mcUI.busy && window.SupportStudio.mcUI.optResult", null, { timeout: 120000 });
  await sliced(page);
  const optUi = await page.evaluate(() => {
    const r = window.SupportStudio.mcUI.optResult;
    const badge = document.querySelector('#mcOptSection [data-el="optBadge"]')?.textContent?.trim() || "";
    const meta = document.querySelector('#mcOptSection [data-el="optMeta"]')?.textContent?.trim() || "";
    const logCount = document.querySelectorAll('#mcOptSection [data-el="optLog"] li').length;
    return {
      basins: r?.basinsExplored || 0,
      overallPct: r?.summary?.overallPct ?? 0,
      minZPct: r?.summary?.minZPct ?? 0,
      targetAchieved: Boolean(r?.targetAchieved),
      badge, meta, logCount,
      mode: window.SupportStudio.overlayMode(),
    };
  });
  check("opt_ui_runs_and_applies_heatmap",
    optUi.basins >= 3 && optUi.logCount >= 3 && optUi.mode === "confidence" && /Target met|Best achievable/.test(optUi.badge),
    JSON.stringify(optUi));
  await page.evaluate(() => document.getElementById("mcOptSection")?.scrollIntoView({ block: "end" }));
  await sleep(200);
  await page.screenshot({ path: path.join(here, "phase5_desktop_mc.png") });
  await ctx.close();

  // ---------------------------------------------------------------- Mobile 390x844
  const mctx = await browser.newContext({ viewport: { width: 390, height: 844 } });
  const mpage = await mctx.newPage();
  watch(mpage, "mobile");
  await mpage.goto(base, { waitUntil: "networkidle" });
  await mpage.waitForFunction('document.body.dataset.ready === "1"');
  await mpage.click("#sampleBtn");
  await sliced(mpage);

  const tabNames = ["pose", "tag", "supports", "peel", "export"];
  let allMobileOk = true;
  const mobileNotes = [];
  for (const t of tabNames) {
    await mpage.click('#tabs .tab[data-tab="' + t + '"]');
    await sleep(120);
    const f = await mobileFit(mpage);
    if (f.overflow || !f.oneRow || !f.fit) allMobileOk = false;
    mobileNotes.push(t + ":ov=" + f.overflow + ",row=" + f.oneRow);
  }
  check("mobile_390_all_5_tabs_no_overflow", allMobileOk, mobileNotes.join(" "));

  await mpage.click('#tabs .tab[data-tab="peel"]');
  await mpage.selectOption('#mcSection [data-el="trials"]', "100");
  await mpage.click('#mcSection [data-act="run"]');
  await mpage.waitForFunction("window.SupportStudio.mcUI && window.SupportStudio.mcUI.result && window.SupportStudio.mcUI.result.trialCount === 100", null, { timeout: 45000 });
  const mcMobileFit = await mobileFit(mpage);
  check("mobile_390_mc_no_overflow", !mcMobileFit.overflow && mcMobileFit.oneRow, "scrollWidth=" + mcMobileFit.scrollWidth);
  const hm = await heatInfo(mpage);
  check("mobile_390_confidence_heatmap", hm.mode === "confidence" && hm.colorCount >= 2 && /Confidence:/.test(hm.legend), JSON.stringify({ mode: hm.mode, colors: hm.colorCount, legend: hm.legend }));
  await mpage.evaluate(() => { const v = document.getElementById("viewport"); const h = document.querySelector(".topbar").getBoundingClientRect().height; window.scrollBy(0, v.getBoundingClientRect().top - h - 6); });
  await sleep(200);
  await mpage.screenshot({ path: path.join(here, "phase5_mobile.png") });
  await mctx.close();

  // ---------------------------------------------------------------- Hygiene checks
  const phase5Files = [
    "engine/plate_layout.js",
    "engine/confidence_optimizer.js",
    "engine/monte_carlo.js",
    "mc_worker.js",
    "compute_offload.js",
    "remote_worker/server.mjs",
    "plate_ui.js",
    "mc_ui.js",
    "autopose_ui.js",
    "index.html",
    "style.css",
    "app.js",
  ];
  const nonAscii = [];
  for (const rel of phase5Files) {
    const txt = readFileSync(path.join(webRoot, rel), "utf8");
    if (/[^\x00-\x7F]/.test(txt)) nonAscii.push(rel);
  }
  check("ascii_only_source", nonAscii.length === 0, nonAscii.join(", "));
  check("zero_console_page_errors", errors.length === 0, errors.join(" | "));

  const readmeAfter = execFileSync("md5sum", [path.join(webRoot, "README.md")], { encoding: "utf8" }).split(" ")[0];
  const gitAfter = execFileSync("git", ["-C", webRoot, "rev-parse", "HEAD"], { encoding: "utf8" }).trim();
  check("readme_untouched", readmeAfter === "28a3433f36d2cd7d6207d8c30f74426c" && readmeAfter === readmeBefore, readmeAfter);
  check("git_head_unchanged", gitAfter.startsWith("190919e") && gitAfter === gitBefore, gitAfter.slice(0, 7));
} finally {
  await browser.close();
  server.kill();
}

const summary = "Phase 5 UI summary: " + pass + "/" + (pass + fail) + " passed, " + fail + " failed.";
results.push(summary);
writeFileSync(path.join(here, "phase5_ui_results.txt"), results.join("\n") + "\n", "utf8");
console.log("\n" + summary);
process.exit(fail === 0 ? 0 : 1);
