// verify_support_printability.mjs -- Support printability (>= 45 deg braces/branches, <= 4 fan-out,
// 0 orphans), printability gate + Monte Carlo rejection, Peel verdict sync, and drop-and-go auto workflow.
// Captures:
//   tests/support_v2_front.png
//   tests/support_v2_closeup.png
//   tests/support_v2_autorun_ui.png

import { spawn, execFileSync } from "node:child_process";
import { existsSync, readFileSync, writeFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import path from "node:path";

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, "..");
const pw = await import("/tmp/pw/node_modules/playwright-core/index.js");
const chromium = pw.chromium || pw.default.chromium;
const port = 8831;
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

const { generateSupports } = await import(path.join(webRoot, "engine/support_generator.js"));
const { optimizeSupports } = await import(path.join(webRoot, "engine/topo_optimizer.js"));
const { runClearanceGate } = await import(path.join(webRoot, "engine/clearance_gate.js"));
const { runMonteCarloSim } = await import(path.join(webRoot, "engine/monte_carlo.js"));
const { analyzeSupportPrintability } = await import(path.join(webRoot, "engine/support_printability.js"));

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

// Tilted elevated box mesh (45x30x12 mm, tilted 30 deg, lifted 10 mm above plate, centered on S4U plate)
function tiltedBoxPositions() {
  const sx = 45, sy = 30, sz = 12;
  const v0 = [
    [-sx/2, -sy/2, 0], [sx/2, -sy/2, 0], [sx/2, sy/2, 0], [-sx/2, sy/2, 0],
    [-sx/2, -sy/2, sz], [sx/2, -sy/2, sz], [sx/2, sy/2, sz], [-sx/2, sy/2, sz],
  ];
  const ang = (30 * Math.PI) / 180;
  const ca = Math.cos(ang), sa = Math.sin(ang);
  const v = v0.map(([x, y, z]) => {
    const rx = x * ca + z * sa + 110;
    const ry = y + 70;
    const rz = -x * sa + z * ca;
    return [rx, ry, rz];
  });
  let minZ = Infinity;
  for (const p of v) if (p[2] < minZ) minZ = p[2];
  for (const p of v) p[2] += (10 - minZ);
  const f = [[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];
  const out = new Float32Array(f.length * 9);
  f.forEach((tri, i) => {
    for (let k = 0; k < 3; k++) {
      out[i*9 + k*3] = v[tri[k]][0];
      out[i*9 + k*3 + 1] = v[tri[k]][1];
      out[i*9 + k*3 + 2] = v[tri[k]][2];
    }
  });
  return out;
}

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
function checkRafts(label, res) {
  const rafts = res.rafts || [];
  let maxH = 0, allFlare = rafts.length > 0;
  const pos = res.positions;
  for (const rf of rafts) {
    maxH = Math.max(maxH, rf.zTop - rf.zBot);
    const H = rf.hull;
    let botOut = 0, topOut = 0, topN = 0, botN = 0;
    for (let i = 0; i < pos.length; i += 3) {
      const z = pos[i + 2];
      const k = Math.abs(z - rf.zBot) < 1e-4 ? 0 : Math.abs(z - rf.zTop) < 1e-4 ? 1 : -1;
      if (k < 0) continue;
      let d = Infinity;
      for (let e = 0; e < H.length; e++) {
        const a = H[e], b = H[(e + 1) % H.length];
        d = Math.min(d, distSeg(pos[i], pos[i + 1], a[0], a[1], b[0], b[1]));
      }
      if (d > 1.0) continue;
      const out = !insidePoly(H, pos[i], pos[i + 1]) && d > 0.05;
      if (k === 0) { botN++; if (out) botOut++; } else { topN++; if (out) topOut++; }
    }
    if (!(botN > 0 && topN > 0 && botOut === 0 && topOut === topN)) allFlare = false;
  }
  check(label + "_raft_height_le_0.85", maxH <= 0.85 + 1e-6, "maxH=" + maxH.toFixed(2) + " mm");
  check(label + "_raft_outward_flare", allFlare, rafts.length + " rafts");
}

function assertPrintability(label, partPos, res, gate) {
  const p = res.printability;
  check(label + "_brace_angle_ge_45", p.minBraceAngleDeg >= 45.0 && p.horizontalBraceCount === 0,
    "minBrace=" + p.minBraceAngleDeg + " deg, horiz=" + p.horizontalBraceCount + ", braces=" + (res.braces?.length || 0));
  check(label + "_branch_angle_ge_45", p.minBranchAngleDeg >= 45.0 && p.shallowBranchCount === 0,
    "minBranch=" + p.minBranchAngleDeg + " deg, shallow=" + p.shallowBranchCount + ", branches=" + (res.branches?.length || 0));
  check(label + "_zero_orphans", p.orphanStrutCount === 0,
    "orphans=" + p.orphanStrutCount + " (trunks=" + p.orphanTrunkCount + ", stubs=" + p.danglingStubCount + ")");
  check(label + "_fanout_le_4", p.maxBranchFanout <= 4, "maxFanout=" + p.maxBranchFanout);
  check(label + "_watertight", gate.metrics.watertight && gate.metrics.openBoundaryEdges === 0,
    "openEdges=" + gate.metrics.openBoundaryEdges);
  check(label + "_gate_printability_pass", gate.checks.find(c => c.id === "printability")?.status === "PASS",
    "verdict=" + gate.verdict);
  checkRafts(label, res);
}

// ---------------------------------------------------------------- 1. Node engine printability checks
const d45Buf = readFileSync(path.join(webRoot, "samples/ripple_case_right_D45_part.stl"));
const d45 = parseSTL(d45Buf);

const d45Std = generateSupports({ positions: d45, tags: null }, {});
const d45StdGate = runClearanceGate({ positions: d45, tags: null }, d45Std, {});
assertPrintability("d45_standard", d45, d45Std, d45StdGate);

const d45Topo = optimizeSupports({ positions: d45, faceTags: null }, {});
assertPrintability("d45_topo", d45, d45Topo, d45Topo.gate);

const tBox = tiltedBoxPositions();
const boxStd = generateSupports({ positions: tBox, tags: null }, {});
const boxStdGate = runClearanceGate({ positions: tBox, tags: null }, boxStd, {});
assertPrintability("box_standard", tBox, boxStd, boxStdGate);

const boxTopo = optimizeSupports({ positions: tBox, faceTags: null }, {});
assertPrintability("box_topo", tBox, boxTopo, boxTopo.gate);

// ---------------------------------------------------------------- 2. Synthetic unprintable rejection
const badHorizSup = {
  ...d45Topo,
  braces: [...d45Topo.braces, { id: 9999, trunkA: 0, trunkB: 1, x0: 10, y0: 10, z0: 15, x1: 25, y1: 10, z1: 15, diameterMm: 1.0 }],
};
const badHorizGate = runClearanceGate({ positions: d45, tags: null }, badHorizSup, {});
const badHorizMc = runMonteCarloSim({ partPositions: d45, supportPositions: d45Topo.positions, contacts: d45Topo.peelContacts, supportGate: badHorizGate, trialCount: 40 });
check("synthetic_horizontal_brace_rejected", badHorizGate.verdict === "STOP" && badHorizMc.successPct === 0 && badHorizMc.printabilityBlocked === true,
  "gate=" + badHorizGate.verdict + " mc=" + badHorizMc.successPct + "%");

const badOrphanSup = {
  ...d45Topo,
  trunks: [...d45Topo.trunks, { id: 9999, rootId: 9999, rootX: 50, rootY: 50, hubX: 50, hubY: 50, hubZ: 30, diameterMm: 2.2, segments: [{ x0: 50, y0: 50, z0: 0.8, x1: 50, y1: 50, z1: 30 }] }],
};
const badOrphanGate = runClearanceGate({ positions: d45, tags: null }, badOrphanSup, {});
const badOrphanMc = runMonteCarloSim({ partPositions: d45, supportPositions: d45Topo.positions, contacts: d45Topo.peelContacts, supportGate: badOrphanGate, trialCount: 40 });
check("synthetic_orphan_trunk_rejected", badOrphanGate.verdict === "STOP" && badOrphanMc.successPct === 0 && badOrphanMc.printabilityBlocked === true,
  "gate=" + badOrphanGate.verdict + " mc=" + badOrphanMc.successPct + "%");

const badShallowBrSup = {
  ...d45Topo,
  branches: [...d45Topo.branches, { id: 9999, trunkId: 0, tipId: d45Topo.tips[0].id, x0: 10, y0: 10, z0: 10, x1: 30, y1: 10, z1: 14, r0: 0.6, r1: 0.45 }],
};
const badShallowGate = runClearanceGate({ positions: d45, tags: null }, badShallowBrSup, {});
const badShallowMc = runMonteCarloSim({ partPositions: d45, supportPositions: d45Topo.positions, contacts: d45Topo.peelContacts, supportGate: badShallowGate, trialCount: 40 });
check("synthetic_shallow_branch_rejected", badShallowGate.verdict === "STOP" && badShallowMc.successPct === 0 && badShallowMc.printabilityBlocked === true,
  "gate=" + badShallowGate.verdict + " mc=" + badShallowMc.successPct + "%");

// ---------------------------------------------------------------- 2b. Standard-mode multi-pose regressions (trunk stubs, window ties)
const THREE = await import(path.join(webRoot, "vendor/three/three.module.js"));
const DEG = Math.PI / 180;
// Rotate about the part center with the app's XYZ Euler order, then lift 5 mm above the plate.
function posePositions(p, rx, ry, rz) {
  const mn = [Infinity, Infinity, Infinity], mx = [-Infinity, -Infinity, -Infinity];
  for (let i = 0; i < p.length; i += 3) for (let k = 0; k < 3; k++) { mn[k] = Math.min(mn[k], p[i + k]); mx[k] = Math.max(mx[k], p[i + k]); }
  const c = mn.map((v, k) => (v + mx[k]) / 2);
  const R = new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(rx * DEG, ry * DEG, rz * DEG, "XYZ"));
  const out = p.slice();
  const v = new THREE.Vector3();
  for (let i = 0; i < p.length; i += 3) {
    v.set(p[i] - c[0], p[i + 1] - c[1], p[i + 2] - c[2]).applyMatrix4(R);
    out[i] = v.x + c[0]; out[i + 1] = v.y + c[1]; out[i + 2] = v.z + c[2];
  }
  let minZ = Infinity;
  for (let i = 2; i < out.length; i += 3) minZ = Math.min(minZ, out[i]);
  for (let i = 2; i < out.length; i += 3) out[i] += 5 - minZ;
  return out;
}
// Independent stub count: trunk top above the highest branch start that sits on the trunk
// (lowest z0 per tip on that trunk, i.e. the trunk-attached segment of elbow branches).
function countTrunkStubs(res) {
  let n = 0;
  for (const tr of res.trunks || []) {
    const top = Math.max(tr.hubZ, ...(tr.segments || []).map((s) => s.z1));
    const byTip = new Map();
    for (const b of res.branches || []) {
      if (b.trunkId !== tr.id) continue;
      const prev = byTip.get(b.tipId);
      if (prev === undefined || b.z0 < prev) byTip.set(b.tipId, b.z0);
    }
    if (!byTip.size) continue;
    const maxAtt = Math.max(...byTip.values());
    if (top - maxAtt > 0.75) n++;
  }
  return n;
}
function tieElevationDeg(t) {
  return Math.atan2(Math.abs(t.z1 - t.z0), Math.hypot(t.x1 - t.x0, t.y1 - t.y0)) / DEG;
}
for (const [rx, ry, rz] of [[60, 15, 0], [20, 20, 30], [15, 0, 0], [15, 20, 45], [210, 0, 90]] ) {
  const label = "std_pose_" + rx + "_" + ry + "_" + rz;
  const p = posePositions(d45, rx, ry, rz);
  const res = generateSupports({ positions: p, tags: null }, {});
  const gate = runClearanceGate({ positions: p, tags: null }, res, {});
  const stubs = countTrunkStubs(res);
  check(label + "_zero_orphan_stubs", stubs === 0 && res.printability.danglingStubCount === 0 && res.printability.orphanStrutCount === 0,
    "stubs=" + stubs + " reported=" + res.printability.danglingStubCount + " orphans=" + res.printability.orphanStrutCount);
  check(label + "_printability_pass", gate.checks.find((c) => c.id === "printability")?.status === "PASS",
    "gate=" + gate.verdict + " printability=" + gate.checks.find((c) => c.id === "printability")?.status);
}
{
  const p = posePositions(d45, 120, 0, 45);
  const res = generateSupports({ positions: p, tags: null }, {});
  const gate = runClearanceGate({ positions: p, tags: null }, res, {});
  const ties = res.windowTies || [];
  const shallow = ties.filter((t) => tieElevationDeg(t) < 45 - 1e-6);
  const st = gate.checks.find((c) => c.id === "printability")?.status;
  check("std_pose_120_0_45_zero_shallow_window_ties", shallow.length === 0,
    "ties=" + ties.length + " shallow=" + shallow.length);
  check("std_pose_120_0_45_printability_pass", st === "PASS" && res.printability.printable === true, "gate=" + gate.verdict + " printability=" + st);
  // If window ties are switched on, shallow ones must be caught by the printability gate.
  const forced = generateSupports({ positions: p, tags: null }, { enableWindowTies: true });
  const forcedShallow = (forced.windowTies || []).filter((t) => tieElevationDeg(t) < 45 - 1e-6);
  const fg = runClearanceGate({ positions: p, tags: null }, forced, {});
  const fst = fg.checks.find((c) => c.id === "printability")?.status;
  check("window_ties_included_in_printability", forcedShallow.length === 0 ? fst === "PASS" : (fst === "STOP" && analyzeSupportPrintability(forced).shallowWindowTieCount === forcedShallow.length),
    "forcedTies=" + (forced.windowTies || []).length + " shallow=" + forcedShallow.length + " printability=" + fst);
}
// Fan-out > 4 must STOP the gate and zero Monte Carlo confidence; 44.95 deg must fail >= 45 deg.
{
  const tr = d45Std.trunks.find((t) => d45Std.branches.some((b) => b.trunkId === t.id));
  const base = d45Std.branches.find((b) => b.trunkId === tr.id);
  const extra = [9001, 9002, 9003, 9004, 9005].map((id) => ({ id, trunkIds: [tr.id] }));
  const fanSup = { ...d45Std, tips: [...d45Std.tips, ...extra], branches: [...d45Std.branches, ...extra.map((t, i) => ({ ...base, id: 8000 + i, tipId: t.id }))] };
  const fg = runClearanceGate({ positions: d45, tags: null }, fanSup, {});
  const fmc = runMonteCarloSim({ partPositions: d45, supportPositions: d45Std.positions, contacts: d45Std.peelContacts, supportGate: fg, trialCount: 40 });
  check("fanout_gt_4_stop_and_zero_confidence", fanSup && fg.checks.find((c) => c.id === "printability")?.status === "STOP" && fg.verdict === "STOP" && fmc.successPct === 0,
    "fanout=" + fg.metrics.maxBranchFanout + " gate=" + fg.verdict + " mc=" + fmc.successPct + "%");
  const a = 44.95 * DEG;
  const shallowSup = { ...d45Std, braces: [...d45Std.braces, { id: 9998, trunkA: d45Std.trunks[0].id, trunkB: d45Std.trunks[1]?.id ?? d45Std.trunks[0].id, x0: 10, y0: 10, z0: 15, x1: 10 + 10 * Math.cos(a), y1: 10, z1: 15 + 10 * Math.sin(a) }] };
  const sg = runClearanceGate({ positions: d45, tags: null }, shallowSup, {});
  check("brace_44_95_deg_rejected", sg.checks.find((c) => c.id === "printability")?.status === "STOP", "gate=" + sg.verdict);
}

// ---------------------------------------------------------------- 3. Browser UI + Auto-run + Screenshots
const browser = await chromium.launch({
  executablePath: ["/opt/google/chrome/chrome", "/usr/bin/google-chrome"].find(existsSync),
  headless: true,
  args: ["--no-sandbox", "--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist"],
});
const errors = [];
const page = await browser.newPage({ viewport: { width: 1280, height: 800 } });
page.on("pageerror", (e) => errors.push("pageerror: " + e.message));
page.on("console", (m) => { if (m.type() === "error" && !/favicon/.test(m.location()?.url || "")) errors.push("console: " + m.text()); });

await page.goto(base, { waitUntil: "domcontentloaded", timeout: 60000 });
await page.waitForFunction("window.SupportStudio && window.SupportStudio.ready", null, { timeout: 60000 });

// 3a. Capture clean front & closeup screenshots of D45 with new printable Topo-Opt supports (without auto-run changing pose)
await page.evaluate(() => window.SupportStudio.autoRun.setEnabled(false));
await page.setInputFiles("#fileIn", path.join(webRoot, "samples/ripple_case_right_D45_part.stl"));
await page.waitForFunction("window.SupportStudio.state.objects.length === 1", null, { timeout: 30000 });
await page.evaluate(async () => {
  window.SupportStudio.setTab("supports");
  window.SupportStudio.supportUI.setMode("topo");
  await window.SupportStudio.supportUI.generate();
});
await page.waitForTimeout(400);

// Front 3/4 view screenshot of viewport
await page.locator("#viewport").screenshot({ path: path.join(here, "support_v2_front.png") });
// Zoom in for close-up of diagonal X-braces, trunk tops, and scraper-lip rafts
await page.evaluate(() => {
  const canvas = document.getElementById("view3d");
  const r = canvas.getBoundingClientRect();
  for (let i = 0; i < 9; i++) {
    canvas.dispatchEvent(new WheelEvent("wheel", { deltaY: -160, clientX: r.left + r.width * 0.5, clientY: r.top + r.height * 0.58, bubbles: true, cancelable: true }));
  }
});
await page.waitForTimeout(350);
await page.locator("#viewport").screenshot({ path: path.join(here, "support_v2_closeup.png") });

// 3b. Test Drop-and-Go Auto Workflow end-to-end
await page.evaluate(async () => {
  localStorage.removeItem("supportStudio.autoRunOnDrop");
  await window.SupportStudio.clearSession();
  window.SupportStudio.setTab("pose");
});
await page.click("#clearBtn");
await page.waitForTimeout(150);
await page.reload({ waitUntil: "domcontentloaded", timeout: 60000 });
await page.waitForFunction("window.SupportStudio && window.SupportStudio.ready", null, { timeout: 60000 });

const defaultEnabled = await page.evaluate(() => document.getElementById("autoRunDropChk").checked && window.SupportStudio.autoRun.enabled);
check("autorun_on_by_default", defaultEnabled);

// Upload D45 part STL -> triggers full drop-and-go workflow automatically
await page.setInputFiles("#fileIn", path.join(webRoot, "samples/ripple_case_right_D45_part.stl"));
await page.waitForFunction("window.SupportStudio.autoRun.lastSummary && window.SupportStudio.autoRun.lastSummary.completed", null, { timeout: 180000 });
await page.waitForTimeout(400);

const autoState = await page.evaluate(() => {
  const peelBadge = document.querySelector("#peelHost .badge")?.textContent?.trim() || "";
  const minMargin = document.querySelector("#peelHost dl dd")?.textContent?.trim() || "";
  const bannerTitle = document.getElementById("autoRunTitle")?.textContent?.trim() || "";
  const bannerDetail = document.getElementById("autoRunDetail")?.textContent?.trim() || "";
  const tab = window.SupportStudio.tab;
  const sum = window.SupportStudio.autoRun.lastSummary;
  const sups = window.SupportStudio.state.objects.filter(o => o.role === "support").length;
  return { peelBadge, minMargin, bannerTitle, bannerDetail, tab, sum, sups };
});

check("autorun_completed_end_to_end", autoState.sum?.completed === true && autoState.sups >= 1 && autoState.tab === "peel",
  JSON.stringify(autoState.sum) + " tab=" + autoState.tab + " sups=" + autoState.sups);
check("peel_verdict_synced_no_stale_stop",
  autoState.peelBadge !== "" && autoState.minMargin !== "-" && !(autoState.peelBadge === "STOP" && autoState.sum?.ready),
  "badge=" + autoState.peelBadge + " minMargin=" + autoState.minMargin + " banner=" + autoState.bannerTitle + " (" + autoState.bannerDetail + ")");

// Wait for the final slice to finish before judging the outline and island count.
await page.waitForFunction("!/Slicing/.test(document.getElementById('sliceStatus').textContent)", null, { timeout: 60000 });
await page.waitForTimeout(300);
const sliceState = await page.evaluate(() => {
  const row = [...document.querySelectorAll("#summary div")].find((d) => d.querySelector("dt")?.textContent === "Islands above plate");
  const parts = window.SupportStudio.state.objects.filter((o) => o.role === "part").map((o) => window.SupportStudio.worldBounds().find((b) => b.name === o.name));
  return {
    status: document.getElementById("sliceStatus").textContent,
    islandsAbove: row ? row.querySelector("dd").textContent.trim() : "missing",
    rot: window.SupportStudio.state.objects.find((o) => o.role === "part")?.user.rot,
  };
});
check("autorun_slice_settled_islands_zero", sliceState.islandsAbove === "0" && !/Slicing/.test(sliceState.status),
  "islandsAbovePlate=" + sliceState.islandsAbove + " status=" + sliceState.status + " rot=" + JSON.stringify(sliceState.rot));
const chartState = await page.evaluate(() => ({
  title: document.querySelector(".peeltimeline .tlhead span")?.textContent?.trim() || "",
  legend: document.querySelector(".peeltimeline .legend")?.textContent?.trim() || "",
}));
check("peel_chart_min_margin_only", chartState.title === "Capability ratio by height" && !/Risk score/.test(chartState.legend), JSON.stringify(chartState));

await page.screenshot({ path: path.join(here, "support_v2_autorun_ui.png"), fullPage: false });

// 3c. Test Cancel aborts auto-run cleanly and never changes pose or supports afterwards
const snapshot = () => page.evaluate(() => {
  const part = window.SupportStudio.state.objects.find((o) => o.role === "part");
  return {
    rot: part ? part.user.rot.slice() : null,
    offset: part ? part.user.offset.slice() : null,
    supports: window.SupportStudio.state.objects.filter((o) => o.role === "support").length,
    supportTris: window.SupportStudio.state.objects.filter((o) => o.role === "support").reduce((a, o) => a + o.triangles, 0),
    objects: window.SupportStudio.state.objects.length,
  };
});
async function cancelDuring(stepLabel, name) {
  await page.evaluate(() => window.SupportStudio.setTab("pose"));
  await page.click("#clearBtn");
  await page.waitForTimeout(150);
  await page.setInputFiles("#fileIn", path.join(webRoot, "samples/ripple_case_right_D45_part.stl"));
  await page.waitForFunction("!document.getElementById('autoRunBanner').hidden && document.getElementById('autoRunTitle').textContent.includes(" + JSON.stringify(stepLabel) + ")", null, { timeout: 180000 });
  // Step 2/4 lasts about 2 s, so cancel soon after entering the step; in 4/4 wait into the optimization passes.
  await page.waitForTimeout(stepLabel === "(2/4)" ? 300 : 6000);
  const titleAtCancel = await page.evaluate(() => document.getElementById("autoRunTitle").textContent + " | " + document.getElementById("autoRunDetail").textContent);
  const before = await snapshot();
  await page.click("#autoRunCancelBtn");
  await page.waitForTimeout(250);
  const justAfter = await page.evaluate(() => ({
    active: window.SupportStudio.autoRun.active,
    bannerHidden: document.getElementById("autoRunBanner").hidden,
  }));
  await page.waitForTimeout(6000);
  const after = await snapshot();
  const same = JSON.stringify(before) === JSON.stringify(after);
  check(name, !justAfter.active && justAfter.bannerHidden && same && titleAtCancel.includes(stepLabel) && (stepLabel !== "(4/4)" || before.supports >= 1),
    "step=" + stepLabel + " atCancel=[" + titleAtCancel + "] " + JSON.stringify(justAfter) + " before=" + JSON.stringify(before) + " after=" + JSON.stringify(after));
}
await cancelDuring("(2/4)", "autorun_cancel_step2_pose_and_supports_unchanged");
await cancelDuring("(4/4)", "autorun_cancel_step4_pose_and_supports_unchanged");

// 3d. Open STL (file picker) runs auto-run for small parts too, same as drag-and-drop
await page.evaluate(() => window.SupportStudio.setTab("pose"));
await page.click("#clearBtn");
await page.waitForTimeout(150);
await page.setInputFiles("#fileIn", path.join(here, "ascii_box.stl"));
let smallStarted = true;
try {
  await page.waitForFunction("!document.getElementById('autoRunBanner').hidden", null, { timeout: 15000 });
} catch { smallStarted = false; }
const smallTris = await page.evaluate(() => window.SupportStudio.state.objects[0]?.triangles);
await page.evaluate(() => window.SupportStudio.autoRun.cancel());
check("open_stl_small_part_starts_autorun", smallStarted, "triangles=" + smallTris);
await page.waitForTimeout(3000);

// 3e. Determinism: two back-to-back identical auto-runs on D45 must match (pose, support tris, confidence, 0 islands)
async function autoRunOnce() {
  await page.evaluate(async () => { localStorage.clear(); await window.SupportStudio.clearSession(); });
  await page.reload({ waitUntil: "domcontentloaded", timeout: 60000 });
  await page.waitForFunction("window.SupportStudio && window.SupportStudio.ready", null, { timeout: 60000 });
  await page.setInputFiles("#fileIn", path.join(webRoot, "samples/ripple_case_right_D45_part.stl"));
  await page.waitForFunction("window.SupportStudio.autoRun.lastSummary && window.SupportStudio.autoRun.lastSummary.completed", null, { timeout: 240000 });
  await page.waitForFunction("!/Slicing/.test(document.getElementById('sliceStatus').textContent)", null, { timeout: 60000 });
  await page.waitForTimeout(300);
  return page.evaluate(() => {
    const S = window.SupportStudio;
    const part = S.state.objects.find((o) => o.role === "part");
    const row = [...document.querySelectorAll("#summary div")].find((d) => d.querySelector("dt")?.textContent === "Islands above plate");
    const sum = S.autoRun.lastSummary;
    return {
      rot: part.user.rot.map((v) => +v.toFixed(3)),
      offset: part.user.offset.map((v) => +v.toFixed(2)),
      supTris: S.state.objects.filter((o) => o.role === "support").reduce((acc, o) => acc + o.triangles, 0),
      confidencePct: sum.confidencePct,
      peelVerdict: sum.peelVerdict,
      ready: sum.ready,
      islands: row ? row.querySelector("dd").textContent.trim() : "?",
      summaryIslands: sum.islandsAbovePlate,
      banner: document.getElementById("autoRunTitle").textContent + " :: " + document.getElementById("autoRunDetail").textContent,
    };
  });
}
const detA = await autoRunOnce();
const detB = await autoRunOnce();
check("autorun_deterministic_back_to_back", JSON.stringify(detA) === JSON.stringify(detB) && detA.islands === "0" && detA.summaryIslands === 0,
  "run1=" + JSON.stringify(detA) + " run2=" + JSON.stringify(detB));
check("autorun_banner_flags_islands_when_present",
  (detA.islands === "0") === !/\| \d+ islands?/.test(detA.banner) && !(detA.summaryIslands > 0 && detA.ready),
  detA.banner);

check("browser_zero_errors", errors.length === 0, errors.join(" | "));

// Verify git HEAD and README.md untouched
const head = execFileSync("git", ["-C", webRoot, "rev-parse", "--short", "HEAD"], { encoding: "utf8" }).trim();
const readmeMd5 = execFileSync("md5sum", [path.join(webRoot, "README.md")], { encoding: "utf8" }).split(" ")[0];
check("git_head_25f2218", head === "25f2218", head);
check("readme_untouched", readmeMd5 === "28a3433f36d2cd7d6207d8c30f74426c", readmeMd5);

await browser.close();
server.kill();

const summary = "SUMMARY: " + pass + " passed, " + fail + " failed";
results.push(summary);
console.log(summary);
writeFileSync(path.join(here, "support_printability_results.txt"), results.join("\n") + "\n");
process.exit(fail === 0 ? 0 : 1);
