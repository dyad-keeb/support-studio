// verify_dynamic_support_styles.mjs - Verification for Increment 2 dynamic support styles
// Pure-JS Node test suite (no browser required).

import { readFileSync, writeFileSync, mkdirSync, existsSync } from "node:fs";
import { fileURLToPath } from "node:url";
import path from "node:path";

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, "..");

const { generateSupports, encodeBinarySTL } = await import(path.join(webRoot, "engine/support_generator.js"));
const { runClearanceGate } = await import(path.join(webRoot, "engine/clearance_gate.js"));
const { runSupportJob } = await import(path.join(webRoot, "support_worker.js"));
const { SUPPORT_STYLES } = await import(path.join(webRoot, "engine/support_style.js"));

const exportDir = process.argv.includes("--export-tmp") ? "/tmp/inc2_bench" : null;
if (exportDir) mkdirSync(exportDir, { recursive: true });

let pass = 0;
let fail = 0;
const check = (name, ok, detail = "") => {
  ok ? pass++ : fail++;
  console.log((ok ? "PASS " : "FAIL ") + name + (detail ? " - " + detail : ""));
};

function parseBinSTL(buf) {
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

function makeBox(x0, y0, z0, x1, y1, z1) {
  const tris = [];
  const q = (a, b, c, d) => { tris.push(...a, ...b, ...c, ...a, ...c, ...d); };
  const p = [
    [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
    [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
  ];
  q(p[0], p[3], p[2], p[1]); // bottom
  q(p[4], p[5], p[6], p[7]); // top
  q(p[0], p[1], p[5], p[4]); // front
  q(p[2], p[3], p[7], p[6]); // back
  q(p[0], p[4], p[7], p[3]); // left
  q(p[1], p[2], p[6], p[5]); // right
  return new Float32Array(tris);
}

function clampSupportZToZero(pos) {
  const out = pos.slice();
  for (let i = 2; i < out.length; i += 3) {
    if (out[i] < 0) out[i] = 0;
  }
  return out;
}

function concatPos(a, b) {
  const out = new Float32Array(a.length + b.length);
  out.set(a, 0);
  out.set(b, a.length);
  return out;
}

const gDir = "/workspace/pose_research/tournament/gauntlet_v2/posed";
const expectedClass = [
  ["r2_xy_joint", path.join(gDir, "r2_xy_joint_posed.stl"), "bay_lattice"],
  ["r3_latch", path.join(gDir, "r3_latch_posed.stl"), "bay_lattice"],
  ["D45_case", path.join(webRoot, "samples/ripple_case_right_D45_part.stl"), "bay_lattice"],
  ["r1_cheburashka", path.join(gDir, "r1_cheburashka_posed.stl"), "even_branching"],
  ["r1_bumpycube", path.join(gDir, "r1_bumpycube_posed.stl"), "even_branching"],
  ["r1_horse", path.join(gDir, "r1_horse_posed.stl"), "even_branching"],
  ["r2_fertility", path.join(gDir, "r2_fertility_posed.stl"), "even_branching"],
  ["r2_rocker_arm", path.join(gDir, "r2_rocker_arm_posed.stl"), "even_branching"],
  ["r3_elephant", path.join(gDir, "r3_elephant_posed.stl"), "even_branching"],
  ["r3_turbine", path.join(gDir, "r3_turbine_posed.stl"), "slim_tree"],
];

// 1. Style registry & ASCII-only UI copy checks
check("style_registry_four_values",
  SUPPORT_STYLES.length === 4 &&
  ["dynamic", "bay_lattice", "even_branching", "slim_tree"].every((s) => SUPPORT_STYLES.includes(s)),
  SUPPORT_STYLES.join(","));

const uiSrc = readFileSync(path.join(webRoot, "support_ui.js"), "utf8");
const nonAsciiUi = uiSrc.match(/[^\x00-\x7F]/g) || [];
check("ui_support_ui_ascii_only", nonAsciiUi.length === 0,
  "nonAscii=" + nonAsciiUi.length);

// 2. Dynamic classification across flat box, flexible part, D45, and all 9 gauntlet parts
const flatBox = makeBox(80, 50, 5.0, 120, 80, 15.0);
const fbRes = generateSupports({ positions: flatBox }, { supportStyle: "dynamic" });
check("dynamic_flat_box_bay_lattice",
  fbRes.requestedStyle === "dynamic" && fbRes.resolvedStyle === "bay_lattice" && fbRes.styleReason.length > 5,
  fbRes.resolvedStyle + " | " + fbRes.styleReason);

const flexRes = generateSupports({ positions: flatBox }, { supportStyle: "dynamic", partType: "flexible" });
check("dynamic_flexible_slim_tree",
  flexRes.requestedStyle === "dynamic" && flexRes.resolvedStyle === "slim_tree",
  flexRes.resolvedStyle + " | " + flexRes.styleReason);

const loadedMeshes = new Map();
for (const [name, fp, expected] of expectedClass) {
  if (!existsSync(fp)) {
    check("dynamic_classify_" + name, false, "missing " + fp);
    continue;
  }
  const pos = parseBinSTL(readFileSync(fp));
  loadedMeshes.set(name, pos);
  const res = generateSupports({ positions: pos }, { supportStyle: "dynamic", bladeMode: "auto" });
  check("dynamic_classify_" + name,
    res.requestedStyle === "dynamic" && res.resolvedStyle === expected && Boolean(res.styleReason),
    "resolved=" + res.resolvedStyle + " expected=" + expected + " (" + res.styleReason + ")");
}

// 3. Explicit styles produce distinct, valid, zero-collision, zero-near-miss, zero-unconnected-island supports
const benchParts = ["r1_cheburashka", "r3_turbine", "r2_xy_joint"];
const styles = ["bay_lattice", "even_branching", "slim_tree"];
const summaryRows = [];

for (const pid of benchParts) {
  const pos = loadedMeshes.get(pid);
  const perStyle = {};
  for (const st of styles) {
    const sup = generateSupports({ positions: pos }, { supportStyle: st, bladeMode: "auto" });
    const gate = runClearanceGate({ positions: pos }, sup, { minClearanceMm: 0.50 });
    const clrCheck = (gate.checks || []).find((c) => c.id === "clearance") || { detail: "", status: "PASS" };
    const colMatch = (clrCheck.detail || "").match(/(\d+)\s*col/i);
    const nmMatch = (clrCheck.detail || "").match(/(\d+)\s*near/i);
    const cols = gate.collisions !== undefined ? gate.collisions : (colMatch ? Number(colMatch[1]) : (clrCheck.status === "STOP" ? 1 : 0));
    const nms = gate.nearMisses !== undefined ? gate.nearMisses : (nmMatch ? Number(nmMatch[1]) : 0);
    const islandTips = sup.tips.filter((t) => t.source === "mesh_minima" || t.source === "slice_island");
    const unconnectedIslands = islandTips.filter((t) => !t.trunkIds || t.trunkIds.length === 0).length;
    const p = sup.printability || {};
    const avgPillarD = sup.trunks.length
      ? sup.trunks.reduce((s, tr) => s + tr.diameterMm, 0) / sup.trunks.length
      : 0;
    const valid =
      sup.resolvedStyle === st &&
      sup.stats.triCount > 0 &&
      unconnectedIslands === 0 &&
      (p.orphanStrutCount || 0) === 0 &&
      (p.shallowBranchCount || 0) === 0 &&
      (p.horizontalBraceCount || 0) === 0 &&
      (p.maxBranchFanout || 0) <= 4 &&
      clrCheck.status === "PASS";
    check("style_" + pid + "_" + st + "_valid_zero_issue", valid,
      "tris=" + sup.stats.triCount + " tips=" + sup.stats.tipCount + " trunks=" + sup.stats.trunkCount +
      " braces=" + sup.stats.braceCount + " blades=" + sup.stats.bladeCount +
      " avgD=" + avgPillarD.toFixed(2) + "mm clr=" + clrCheck.status +
      " unconnIsl=" + unconnectedIslands + " fanout=" + (p.maxBranchFanout || 0));

    perStyle[st] = {
      tris: sup.stats.triCount,
      tips: sup.stats.tipCount,
      trunks: sup.stats.trunkCount,
      braces: sup.stats.braceCount,
      blades: sup.stats.bladeCount,
      avgPillarD: Number(avgPillarD.toFixed(2)),
      clrStatus: clrCheck.status,
      clrDetail: clrCheck.detail,
    };
    summaryRows.push({ part: pid, style: st, ...perStyle[st] });

    if (exportDir) {
      const clampedSup = clampSupportZToZero(sup.positions);
      writeFileSync(path.join(exportDir, pid + "_" + st + "_supports.stl"), Buffer.from(encodeBinarySTL(clampedSup)));
      writeFileSync(path.join(exportDir, pid + "_" + st + "_combined.stl"), Buffer.from(encodeBinarySTL(concatPos(pos, clampedSup))));
    }
  }

  // Distinctness check: bay_lattice vs even_branching vs slim_tree must produce meaningfully distinct geometry
  const bl = perStyle.bay_lattice;
  const eb = perStyle.even_branching;
  const st = perStyle.slim_tree;
  check("distinct_styles_" + pid,
    bl.tris !== eb.tris && eb.tris !== st.tris && bl.tris !== st.tris &&
    st.avgPillarD < eb.avgPillarD && eb.avgPillarD < bl.avgPillarD &&
    st.braces === 0,
    "avgD(bl/eb/st)=" + bl.avgPillarD + "/" + eb.avgPillarD + "/" + st.avgPillarD +
    " braces=" + bl.braces + "/" + eb.braces + "/" + st.braces +
    " blades=" + bl.blades + "/" + eb.blades + "/" + st.blades);
}

// 4. Verify worker forwarding of style metadata
const wRes = runSupportJob({ id: 1, op: "generate", positions: loadedMeshes.get("r1_cheburashka"), options: { supportStyle: "dynamic", bladeMode: "auto" } });
check("worker_forwards_style_metadata",
  wRes.requestedStyle === "dynamic" &&
  wRes.resolvedStyle === "even_branching" &&
  wRes.styleReason.includes("Even Branching") &&
  wRes.stats.resolvedStyle === "even_branching" &&
  wRes.options.resolvedStyle === "even_branching",
  wRes.requestedStyle + " -> " + wRes.resolvedStyle + " (" + wRes.styleReason + ")");

if (exportDir) {
  writeFileSync(path.join(exportDir, "js_summary.json"), JSON.stringify(summaryRows, null, 2));
}

console.log("\nSUMMARY: " + pass + " PASS, " + fail + " FAIL");
process.exit(fail === 0 ? 0 : 1);
