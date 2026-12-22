// verify_ui_polish.mjs - STL role classification, role toggle, resizable sections, tab fit,
// large-mesh subsampling and raft scraper lip. Desktop 1280x800 + mobile 390x844.
// Writes tests/phase5_desktop_resizable.png and tests/ui_polish_results.txt

import { spawn, execFileSync } from "node:child_process";
import { existsSync, readFileSync, writeFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import path from "node:path";

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, "..");
const pw = await import("/tmp/pw/node_modules/playwright-core/index.js");
const chromium = pw.chromium || pw.default.chromium;
const port = 8827;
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
const note = (s) => { results.push("NOTE " + s); console.log("NOTE " + s); };

const readmeMd5 = () => execFileSync("md5sum", [path.join(webRoot, "README.md")], { encoding: "utf8" }).split(" ")[0];
const gitHead = () => execFileSync("git", ["-C", webRoot, "rev-parse", "--short", "HEAD"], { encoding: "utf8" }).trim();

// ---------------------------------------------------------------- engine checks (Node)
const { subsampleForAnalysis, subsamplePairForAnalysis } = await import(path.join(webRoot, "engine/mesh_subsample.js"));
const { generateSupports } = await import(path.join(webRoot, "engine/support_generator.js"));
const { optimizeSupports } = await import(path.join(webRoot, "engine/topo_optimizer.js"));
const { searchAutoPose } = await import(path.join(webRoot, "engine/autopose.js"));
const { runMonteCarloSim } = await import(path.join(webRoot, "engine/monte_carlo.js"));

function parseSTL(buf) {
  const dv = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
  const n = dv.getUint32(80, true);
  const out = new Float32Array(n * 9);
  let o = 84;
  for (let t = 0; t < n; t++) {
    o += 12;
    for (let k = 0; k < 9; k++) { out[t * 9 + k] = dv.getFloat32(o, true); o += 4; }
    o += 2;
  }
  return out;
}

function bounds(p) {
  const b = [Infinity, -Infinity, Infinity, -Infinity, Infinity, -Infinity];
  for (let i = 0; i < p.length; i += 3) for (let a = 0; a < 3; a++) {
    const v = p[i + a];
    if (v < b[a * 2]) b[a * 2] = v;
    if (v > b[a * 2 + 1]) b[a * 2 + 1] = v;
  }
  return b;
}

// Synthetic micro-textured plate: subdivided box top with small bumps.
function bigMesh(targetTris) {
  const side = Math.ceil(Math.sqrt(targetTris / 4));
  const tris = [];
  const W = 120, D = 80, H = 3;
  const z = (x, y) => H + 0.15 * Math.sin(x * 2.1) * Math.cos(y * 1.7);
  const push = (a, b, c) => tris.push(...a, ...b, ...c);
  for (let i = 0; i < side; i++) for (let j = 0; j < side; j++) {
    const x0 = (i / side) * W, x1 = ((i + 1) / side) * W, y0 = (j / side) * D, y1 = ((j + 1) / side) * D;
    const t00 = [x0, y0, z(x0, y0)], t10 = [x1, y0, z(x1, y0)], t01 = [x0, y1, z(x0, y1)], t11 = [x1, y1, z(x1, y1)];
    push(t00, t10, t11); push(t00, t11, t01);
    const b00 = [x0, y0, 0], b10 = [x1, y0, 0], b01 = [x0, y1, 0], b11 = [x1, y1, 0];
    push(b00, b11, b10); push(b00, b01, b11);
  }
  // sides
  for (let i = 0; i < side; i++) {
    const a0 = (i / side) * W, a1 = ((i + 1) / side) * W, c0 = (i / side) * D, c1 = ((i + 1) / side) * D;
    push([a0, 0, 0], [a1, 0, 0], [a1, 0, z(a1, 0)]); push([a0, 0, 0], [a1, 0, z(a1, 0)], [a0, 0, z(a0, 0)]);
    push([a1, D, 0], [a0, D, 0], [a0, D, z(a0, D)]); push([a1, D, 0], [a0, D, z(a0, D)], [a1, D, z(a1, D)]);
    push([0, c1, 0], [0, c0, 0], [0, c0, z(0, c0)]); push([0, c1, 0], [0, c0, z(0, c0)], [0, c1, z(0, c1)]);
    push([W, c0, 0], [W, c1, 0], [W, c1, z(W, c1)]); push([W, c0, 0], [W, c1, z(W, c1)], [W, c0, z(W, c0)]);
  }
  return new Float32Array(tris);
}

const big = bigMesh(1200000);
const bigN = big.length / 9;
let t0 = Date.now();
const sub = subsampleForAnalysis(big);
const subMs = Date.now() - t0;
const bb = bounds(big), bs = bounds(sub.positions);
check("subsample_large_mesh", sub.subsampled && sub.triCount <= 180010 && sub.triCount > 100000 && bb.every((v, i) => Math.abs(v - bs[i]) < 1e-6),
  bigN.toLocaleString("en-US") + " -> " + sub.triCount.toLocaleString("en-US") + " tris in " + subMs + " ms, bounds exact=" + bb.every((v, i) => Math.abs(v - bs[i]) < 1e-6));
const small = subsampleForAnalysis(big.subarray(0, 9 * 1000));
check("subsample_small_mesh_untouched", !small.subsampled && small.positions.length === 9000);
const tags = new Uint8Array(bigN).map((_, i) => i % 5);
const pair = subsamplePairForAnalysis(big, big, tags);
check("subsample_pair_tags_aligned", pair.tags.length === pair.triCount && pair.primary.length === pair.secondary.length);

try {
  t0 = Date.now();
  const ap = searchAutoPose({ positions: sub.positions, faceTags: null }, {});
  check("autopose_on_subsampled_large_mesh", ap.recommendations && ap.recommendations.length > 0, ap.recommendations.length + " poses in " + (Date.now() - t0) + " ms");
} catch (e) { check("autopose_on_subsampled_large_mesh", false, e.message); }
try {
  t0 = Date.now();
  const mc = runMonteCarloSim({ partPositions: sub.positions, trialCount: 100 });
  check("montecarlo_on_subsampled_large_mesh", Number.isFinite(mc.successPct ?? mc.successRate ?? 0), "success " + (mc.successPct ?? mc.successRate) + " in " + (Date.now() - t0) + " ms");
} catch (e) { check("montecarlo_on_subsampled_large_mesh", false, e.message); }

// ---------------------------------------------------------------- raft scraper lip
function insidePoly(poly, x, y) {
  let c = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const [xi, yi] = poly[i], [xj, yj] = poly[j];
    if ((yi > y) !== (yj > y) && x < ((xj - xi) * (y - yi)) / (yj - yi) + xi) c = !c;
  }
  return c;
}
function distSeg(px, py, ax, ay, bx, by) {
  const dx = bx - ax, dy = by - ay;
  const t = Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy || 1)));
  return Math.hypot(px - ax - t * dx, py - ay - t * dy);
}
// Raft lip: boundary vertices (within 1 mm of the footprint hull edge) at z = 0 must lie on or inside the hull,
// and boundary vertices at z = raft top must lie outside it (outward flare toward +Z).
function raftCheck(label, res) {
  const rafts = res.rafts || [];
  if (!rafts.length) { check(label + "_raft_present", false, "no rafts"); return; }
  const pos = res.positions;
  let maxH = 0, allFlare = true;
  const detail = [];
  for (const rf of rafts) {
    maxH = Math.max(maxH, rf.zTop - rf.zBot);
    const H = rf.hull;
    let botOut = 0, topOut = 0, topN = 0, botN = 0;
    for (let i = 0; i < pos.length; i += 3) {
      const z = pos[i + 2];
      const k = Math.abs(z - rf.zBot) < 1e-4 ? 0 : Math.abs(z - rf.zTop) < 1e-4 ? 1 : -1;
      if (k < 0) continue;
      let d = Infinity;
      for (let e = 0; e < H.length; e++) { const a = H[e], b = H[(e + 1) % H.length]; d = Math.min(d, distSeg(pos[i], pos[i + 1], a[0], a[1], b[0], b[1])); }
      if (d > 1.0) continue;
      const out = !insidePoly(H, pos[i], pos[i + 1]) && d > 0.05;
      if (k === 0) { botN++; if (out) botOut++; } else { topN++; if (out) topOut++; }
    }
    if (!(botN > 0 && topN > 0 && botOut === 0 && topOut === topN)) allFlare = false;
    detail.push("h=" + (rf.zTop - rf.zBot).toFixed(2) + " bottomOutside=" + botOut + "/" + botN + " topOutside=" + topOut + "/" + topN);
  }
  check(label + "_raft_flares_outward_toward_top", allFlare, rafts.length + " rafts: " + detail.join("; "));
  check(label + "_raft_height_le_0.85", maxH <= 0.85 + 1e-6, "max raft height " + maxH.toFixed(2) + " mm");
}
const d45 = parseSTL(readFileSync(path.join(webRoot, "samples/ripple_case_right_D45_part.stl")));
try { raftCheck("support_generator", generateSupports({ positions: d45, tags: null }, {})); } catch (e) { check("support_generator_raft", false, e.message); }
try { raftCheck("topo_optimizer", optimizeSupports({ positions: d45, faceTags: null }, {})); } catch (e) { check("topo_optimizer_raft", false, e.message); }

// ---------------------------------------------------------------- browser
const browser = await chromium.launch({
  executablePath: ["/opt/google/chrome/chrome", "/usr/bin/google-chrome"].find(existsSync),
  headless: true,
  args: ["--no-sandbox", "--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist"],
});
const errors = [];
function watch(page, tag) {
  page.on("pageerror", (e) => errors.push(tag + " pageerror: " + e.message));
  page.on("console", (m) => { if (m.type() === "error" && !/favicon/.test(m.location()?.url || "")) errors.push(tag + " console: " + m.text()); });
}
const ready = (page) => page.waitForFunction("window.SupportStudio && window.SupportStudio.state", null, { timeout: 60000 });
const sliced = (page) => page.waitForFunction('window.SupportStudio.state.slice && /sliced in/.test(document.getElementById("sliceStatus").textContent)', null, { timeout: 120000 });

// binary STL bytes of a small box
function boxSTL(sx = 30, sy = 20, sz = 10) {
  const v = [[0, 0, 0], [sx, 0, 0], [sx, sy, 0], [0, sy, 0], [0, 0, sz], [sx, 0, sz], [sx, sy, sz], [0, sy, sz]];
  const f = [[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]];
  const buf = Buffer.alloc(84 + f.length * 50);
  buf.writeUInt32LE(f.length, 80);
  f.forEach((tri, i) => { let o = 84 + i * 50 + 12; for (const vi of tri) for (let k = 0; k < 3; k++) { buf.writeFloatLE(v[vi][k], o); o += 4; } });
  return buf;
}
function bigSTL(tris) {
  const p = bigMesh(tris);
  const n = p.length / 9;
  const buf = Buffer.alloc(84 + n * 50);
  buf.writeUInt32LE(n, 80);
  for (let i = 0; i < p.length; i++) buf.writeFloatLE(p[i], 84 + Math.floor(i / 9) * 50 + 12 + (i % 9) * 4);
  return buf;
}
const upload = async (page, name, buffer) => {
  if (buffer.length > 45 * 1024 * 1024) {
    const fp = path.join(here, "downloads", name);
    writeFileSync(fp, buffer);
    await page.setInputFiles("#fileIn", fp);
    return;
  }
  await page.setInputFiles("#fileIn", { name, mimeType: "model/stl", buffer });
};
const objInfo = (page) => page.evaluate(() => window.SupportStudio.state.objects.map((o) => ({
  name: o.name, role: o.role, tris: o.triangles,
  color: "#" + o.mesh.material.color.getHexString(),
})));
const findState = (page) => page.evaluate(() => {
  const b = document.querySelector('.apfind');
  return { disabled: b.disabled, status: document.querySelector('.apsec [data-el="status"]').textContent };
});
const clearSession = async (page) => {
  await page.evaluate(() => new Promise((res) => { const r = indexedDB.deleteDatabase("support_studio"); r.onsuccess = r.onerror = r.onblocked = () => res(); }));
};

const ctx = await browser.newContext({ viewport: { width: 1280, height: 800 } });
const page = await ctx.newPage();
watch(page, "desktop");
await page.goto(base);
await ready(page);
await page.evaluate(() => window.SupportStudio.clearAll ? null : null);
await clearSession(page);
await page.evaluate(() => localStorage.clear());
await page.reload();
await ready(page);
await page.waitForTimeout(800);
if (await page.evaluate(() => window.SupportStudio.state.objects.length)) { await page.evaluate(() => document.getElementById("clearBtn").click()); await page.waitForTimeout(300); }

// 1. role classification
// Role checks below are about manual classification, so keep the drop-and-go auto workflow off here.
await page.evaluate(() => window.SupportStudio.autoRun.setEnabled(false));
await upload(page, "grip_mat_support_test.stl", boxSTL());
await page.waitForFunction("window.SupportStudio.state.objects.length === 1");
await page.waitForTimeout(500);
let objs = await objInfo(page);
let fs = await findState(page);
const pill = await page.evaluate(() => { const b = document.querySelector("#objList .rolebtn"); return b ? b.textContent.trim() : null; });
check("upload_support_named_stl_on_empty_plate_is_part", objs[0].role === "part" && objs[0].color !== "#e8863a" && pill === "Part",
  JSON.stringify(objs[0]) + " pill=" + pill);
check("find_best_poses_enabled_after_upload", !fs.disabled, JSON.stringify(fs));

// toggle to support
await page.click("#objList .rolebtn");
await page.waitForTimeout(400);
objs = await objInfo(page);
fs = await findState(page);
check("toggle_part_to_support_turns_orange_and_disables_find", objs[0].role === "support" && objs[0].color === "#e8863a" && fs.disabled, JSON.stringify(objs[0]) + " " + JSON.stringify(fs));
await page.click("#objList .rolebtn");
await page.waitForTimeout(400);
objs = await objInfo(page);
fs = await findState(page);
check("toggle_support_back_to_part_turns_white_and_enables_find", objs[0].role === "part" && objs[0].color !== "#e8863a" && !fs.disabled, JSON.stringify(objs[0]) + " " + JSON.stringify(fs));

// second file with support suffix joins as supports; middle-substring name stays a part
await upload(page, "grip_mat_supports.stl", boxSTL(10, 10, 10));
await page.waitForFunction("window.SupportStudio.state.objects.length === 2");
await upload(page, "grip_mat_support_v2.stl", boxSTL(12, 12, 4));
await page.waitForFunction("window.SupportStudio.state.objects.length === 3");
await page.waitForTimeout(400);
objs = await objInfo(page);
check("support_suffix_after_part_loaded_is_support", objs[1].role === "support", JSON.stringify(objs.map((o) => o.name + ":" + o.role)));
check("support_substring_in_middle_stays_part", objs[2].role === "part", JSON.stringify(objs.map((o) => o.name + ":" + o.role)));
// lone supports-suffixed file on empty plate
await page.evaluate(() => document.getElementById("clearBtn").click());
await page.waitForTimeout(300);
await upload(page, "supports.stl", boxSTL());
await page.waitForFunction("window.SupportStudio.state.objects.length === 1");
await page.waitForTimeout(300);
objs = await objInfo(page);
check("lone_supports_stl_on_empty_plate_is_part", objs[0].role === "part", JSON.stringify(objs[0]));
await page.evaluate(() => document.getElementById("clearBtn").click());
await page.waitForTimeout(300);

// 2. splitters
await page.click("#sampleBtn");
await sliced(page);
const sideW = () => page.evaluate(() => document.querySelector(".side").getBoundingClientRect().width);
const viewH = () => page.evaluate(() => document.getElementById("viewport").getBoundingClientRect().height);
const canvasH = () => page.evaluate(() => { const c = document.getElementById("view3d"); return { h: c.height, ch: c.clientHeight, w: c.width, cw: c.clientWidth }; });
const w0 = await sideW();
check("default_sidebar_width_360", Math.abs(w0 - 360) <= 1, "width " + w0);
const sb = await page.locator("#splitSidebar").boundingBox();
await page.mouse.move(sb.x + sb.width / 2, sb.y + sb.height / 2);
await page.mouse.down();
await page.mouse.move(sb.x + sb.width / 2 + 80, sb.y + sb.height / 2, { steps: 8 });
await page.mouse.up();
await page.waitForTimeout(300);
const w1 = await sideW();
check("drag_splitSidebar_changes_width", Math.abs(w1 - (w0 + 80)) <= 3, w0 + " -> " + w1);
const h0 = await viewH();
const vb = await page.locator("#splitViewport").boundingBox();
await page.mouse.move(vb.x + vb.width / 2, vb.y + vb.height / 2);
await page.mouse.down();
await page.mouse.move(vb.x + vb.width / 2, vb.y + vb.height / 2 - 70, { steps: 8 });
await page.mouse.up();
await page.waitForTimeout(400);
const h1 = await viewH();
const c1 = await canvasH();
check("drag_splitViewport_changes_viewport_height", Math.abs(h1 - (h0 - 70)) <= 3, h0.toFixed(1) + " -> " + h1.toFixed(1));
check("webgl_canvas_follows_viewport_resize", Math.abs(c1.ch - h1) <= 1 && c1.h > 0, JSON.stringify(c1));
await page.reload();
await ready(page);
await page.waitForTimeout(1200);
const w2 = await sideW(), h2 = await viewH();
check("splitter_sizes_persist_across_reload", Math.abs(w2 - w1) <= 1 && Math.abs(h2 - h1) <= 1.5, "sidebar " + w2 + " viewport " + h2.toFixed(1));

// sidebar clipping at default and min widths
async function clipReport() {
  return page.evaluate(() => {
    const side = document.querySelector(".side");
    const sr = side.getBoundingClientRect();
    const out = [];
    for (const tab of ["pose", "tag", "supports", "peel", "export"]) {
      document.querySelector('#tabs .tab[data-tab="' + tab + '"]').click();
      for (const el of side.querySelectorAll("button, select, input, .calpill, .seg, .supbadge, dd")) {
        const r = el.getBoundingClientRect();
        if (r.width <= 0 || !el.getClientRects().length || el.closest("[hidden]")) continue;
        if (r.right > sr.left + side.clientWidth - 16 + 1) out.push(tab + ":" + (el.textContent || el.value || el.tagName).trim().slice(0, 28));
      }
      if (side.scrollWidth > side.clientWidth + 1) out.push(tab + ":sidebar scroll " + side.scrollWidth + ">" + side.clientWidth);
    }
    const peel = document.querySelector(".peelui"), tabs = document.getElementById("tabs");
    return { out, peel: peel.scrollWidth + "/" + peel.clientWidth, tabs: tabs.scrollWidth + "/" + tabs.clientWidth };
  });
}
async function tabFit() {
  return page.evaluate(() => {
    const tabs = [...document.querySelectorAll("#tabs .tab")];
    const clipped = tabs.filter((t) => t.scrollWidth > t.clientWidth).map((t) => t.textContent.trim());
    const rs = tabs.map((t) => t.getBoundingClientRect());
    const overlaps = [];
    for (let i = 1; i < rs.length; i++) if (rs[i].left < rs[i - 1].right - 0.01) overlaps.push(tabs[i].textContent.trim());
    const oneRow = rs.every((r) => Math.abs(r.top - rs[0].top) < 1);
    return { clipped, overlaps, oneRow, widths: tabs.map((t) => t.textContent.trim() + " " + t.scrollWidth + "/" + t.clientWidth).join(", ") };
  });
}
async function setSidebar(w) {
  await page.evaluate((w) => { document.querySelector(".layout").style.setProperty("--sidebar-w", w + "px"); window.dispatchEvent(new Event("resize")); }, w);
  await page.waitForTimeout(300);
}
// reset to defaults
await page.evaluate(() => { localStorage.removeItem("ss.sidebarW"); localStorage.removeItem("ss.viewportH"); });
await page.reload();
await ready(page);
await sliced(page);
await page.waitForTimeout(500);
for (const W of [null, 280]) {
  if (W) await setSidebar(W);
  const label = W ? "min_280" : "default_" + Math.round(await sideW());
  const cr = await clipReport();
  if (!W) check("sidebar_default_no_clipped_controls", cr.out.length === 0, cr.out.slice(0, 6).join(" | ") + " peel " + cr.peel + " tabs " + cr.tabs);
  else note("sidebar " + label + " clipped: " + (cr.out.slice(0, 6).join(" | ") || "none") + " peel " + cr.peel);
  const tf = await tabFit();
  check("tabs_fit_labels_" + label, tf.clipped.length === 0 && tf.overlaps.length === 0 && tf.oneRow, tf.widths);
}
await setSidebar(360);
await page.evaluate(() => { document.querySelector(".layout").style.removeProperty("--sidebar-w"); });
await page.click('#tabs .tab[data-tab="peel"]');
await page.waitForTimeout(400);
await page.screenshot({ path: path.join(here, "phase5_desktop_resizable.png") });

// 3. large mesh in browser
await page.evaluate(() => document.getElementById("clearBtn").click());
await page.waitForTimeout(300);
const bigBuf = bigSTL(5100000);
const adjBefore = await page.evaluate(() => window.SupportStudio.adjacency.builds);
t0 = Date.now();
await upload(page, "grip_mat_microtexture_support_test.stl", bigBuf);
await page.waitForFunction("window.SupportStudio.state.objects.length === 1", null, { timeout: 180000 });
const loadMs = Date.now() - t0;
await sliced(page);
const bigInfo = await page.evaluate(() => ({ objs: window.SupportStudio.state.objects.map((o) => ({ role: o.role, tris: o.triangles })), adj: window.SupportStudio.adjacency.builds, find: document.querySelector(".apfind").disabled }));
check("browser_large_mesh_loads_as_part", bigInfo.objs[0].role === "part" && !bigInfo.find, JSON.stringify(bigInfo) + " load+slice " + loadMs + " ms");
check("browser_large_mesh_adjacency_lazy", bigInfo.adj === adjBefore, "adjacency builds before " + adjBefore + ", after load " + bigInfo.adj);
await page.evaluate(() => document.querySelector('.apfind').click());
await page.waitForFunction("document.querySelectorAll('.apcard').length > 0 || /fail/i.test(document.querySelector('.apsec [data-el=\"status\"]').textContent)", null, { timeout: 180000 });
const apCards = await page.evaluate(() => ({ n: document.querySelectorAll(".apcard").length, s: document.querySelector('.apsec [data-el="status"]').textContent }));
check("browser_large_mesh_autopose", apCards.n > 0, JSON.stringify(apCards));
const fullTris = await page.evaluate(() => window.SupportStudio.state.objects[0].mesh.geometry.getAttribute("position").count / 3);
check("viewport_keeps_full_resolution", fullTris === bigInfo.objs[0].tris && fullTris > 1000000, fullTris + " tris in viewport");
await page.click('#tabs .tab[data-tab="tag"]');
await page.waitForTimeout(1500);
const adjAfter = await page.evaluate(() => window.SupportStudio.adjacency.builds);
check("adjacency_builds_when_tag_tab_opens", adjAfter > adjBefore, "builds " + adjAfter);

// 4. mobile
const mctx = await browser.newContext({ viewport: { width: 390, height: 844 } });
const mp = await mctx.newPage();
watch(mp, "mobile");
await mp.goto(base);
await ready(mp);
await mp.click("#sampleBtn");
await sliced(mp);
let mobOk = true; const mobNotes = [];
for (const tab of ["pose", "tag", "supports", "peel", "export"]) {
  await mp.click('#tabs .tab[data-tab="' + tab + '"]');
  await mp.waitForTimeout(300);
  const r = await mp.evaluate(() => {
    const tabs = [...document.querySelectorAll("#tabs .tab")];
    const rs = tabs.map((t) => t.getBoundingClientRect());
    return {
      overflow: document.documentElement.scrollWidth > window.innerWidth,
      sw: document.documentElement.scrollWidth,
      oneRow: rs.every((x) => Math.abs(x.top - rs[0].top) < 1),
      clipped: tabs.filter((t) => t.scrollWidth > t.clientWidth).map((t) => t.textContent.trim()),
      overlap: rs.some((x, i) => i > 0 && x.left < rs[i - 1].right - 0.01),
      splitHidden: [...document.querySelectorAll(".splitter")].every((s) => getComputedStyle(s).display === "none"),
    };
  });
  if (r.overflow || !r.oneRow || r.clipped.length || r.overlap || !r.splitHidden) mobOk = false;
  mobNotes.push(tab + ":ov=" + r.overflow + "(" + r.sw + ") row=" + r.oneRow + " clip=[" + r.clipped + "] splitHidden=" + r.splitHidden);
}
check("mobile_390_splitters_hidden_tabs_fit_no_overflow", mobOk, mobNotes.join(" "));
await mp.screenshot({ path: path.join(here, "ui_polish_mobile.png"), fullPage: false });

check("no_console_or_page_errors", errors.length === 0, errors.slice(0, 5).join(" | "));
check("readme_untouched", readmeMd5() === "28a3433f36d2cd7d6207d8c30f74426c", readmeMd5());
check("git_head_unchanged", gitHead() === "6a69e4e", gitHead());

results.push("");
results.push("UI polish summary: " + pass + "/" + (pass + fail) + " passed, " + fail + " failed.");
writeFileSync(path.join(here, "ui_polish_results.txt"), results.join("\n") + "\n");
console.log("UI polish summary: " + pass + "/" + (pass + fail) + " passed, " + fail + " failed.");
await browser.close();
server.kill();
process.exit(fail ? 1 : 0);
