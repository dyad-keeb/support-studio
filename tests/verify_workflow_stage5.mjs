// verify_workflow_stage5.mjs - Stage 5 workflow balance: surgical interactive support touch-up.
// Target < 15 s.

import { readFileSync } from "node:fs";
import { execFileSync } from "node:child_process";
import { fileURLToPath } from "node:url";
import path from "node:path";

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, "..");
const t0 = Date.now();

const { generateSupports } = await import(path.join(webRoot, "engine/support_generator.js"));
const touch = await import(path.join(webRoot, "engine/support_touchup.js"));
const { createTouchupSession, deleteTip, addTip, cycleTipGrade, undoTouchup, resetTouchup } = touch;

let pass = 0;
let fail = 0;
const check = (name, ok, detail = "") => {
  ok ? pass++ : fail++;
  console.log((ok ? "PASS " : "FAIL ") + name + (detail ? " - " + detail : ""));
};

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

function finiteMesh(pos) {
  if (!pos || pos.length % 9 !== 0) return false;
  for (let i = 0; i < pos.length; i++) if (!Number.isFinite(pos[i])) return false;
  return true;
}

const G = "/workspace/pose_research/tournament/gauntlet_v2/posed/";
const latch = parseSTL(readFileSync(G + "r3_latch_posed.stl"));
const horse = parseSTL(readFileSync(G + "r1_horse_posed.stl"));
const d45 = parseSTL(readFileSync(path.join(webRoot, "samples/ripple_case_right_D45_part.stl")));

const latchGen = generateSupports({ positions: latch }, {});
check("snapshot_present", Boolean(latchGen.touchupSnapshot && latchGen.touchupSnapshot.chunks && latchGen.touchupSnapshot.chunks.length),
  "chunks " + (latchGen.touchupSnapshot ? latchGen.touchupSnapshot.chunks.length : 0));

const session = createTouchupSession({ positions: latch }, latchGen);
const baseTips = session.current.tips.length;
const basePeel = session.current.peelContacts.length;
const baseTris = session.current.triCount;
const deleted = latchGen.tips[0];
const del = deleteTip(session, 0);
const stillThere = del.tips.some((t) => t.id === deleted.id);
check("delete_removes_exact_tip", !stillThere && del.tips.length === baseTips - 1,
  "tips " + baseTips + " -> " + del.tips.length + ", removed id " + deleted.id);
check("delete_reduces_peel_contacts_by_1", del.peelContacts.length === basePeel - 1,
  "peel " + basePeel + " -> " + del.peelContacts.length);
check("delete_updates_mesh_triangles", del.triCount < baseTris && del.positions.length === del.triCount * 9 && finiteMesh(del.positions),
  "tris " + baseTris + " -> " + del.triCount);

const undone = undoTouchup(session);
check("undo_restores_previous_tip_and_triangle_counts",
  undone.tips.length === baseTips && undone.triCount === baseTris && undone.peelContacts.length === basePeel,
  "tips " + undone.tips.length + ", tris " + undone.triCount);

const beforeGrade = session.current.tips.map((t) => t.tipGrade);
const startIdx = beforeGrade.findIndex((g) => g === "light");
const gi = startIdx >= 0 ? startIdx : 0;
const startGrade = session.current.tips[gi].tipGrade;
const order = ["light", "medium", "heavy"];
const expect = [];
let g = startGrade;
for (let k = 0; k < 3; k++) {
  g = order[(order.indexOf(g) + 1) % 3];
  expect.push(g);
}
const gradesSeen = [];
const diamsSeen = [];
const peelDiams = [];
for (let k = 0; k < 3; k++) {
  const r = cycleTipGrade(session, gi);
  gradesSeen.push(r.tips[gi].tipGrade);
  diamsSeen.push(r.tips[gi].tipDiameterMm);
  peelDiams.push(r.peelContacts[gi].tipDiameterMm);
}
const diamOf = { light: 0.30, medium: 0.45, heavy: 0.58 };
check("grade_cycles_light_medium_heavy_light",
  gradesSeen.join(">") === expect.join(">") && gradesSeen[2] === startGrade,
  startGrade + " -> " + gradesSeen.join(" -> "));
check("grade_updates_tip_diameter_and_peel_contacts",
  gradesSeen.every((gr, i) => Math.abs(diamsSeen[i] - diamOf[gr]) < 1e-6 && Math.abs(peelDiams[i] - diamOf[gr]) < 1e-6),
  gradesSeen.map((gr, i) => gr + " " + diamsSeen[i] + "/" + peelDiams[i]).join(", "));

resetTouchup(session);
const src = latchGen.tips[2];
const added = addTip(session, {
  x: src.x + 1.6,
  y: src.y + 1.1,
  z: src.z,
  nx: src.nx,
  ny: src.ny,
  nz: src.nz,
  tipGrade: "medium",
});
const newTip = added.tips[added.tips.length - 1];
const newPeel = added.peelContacts[added.tips.length - 1];
const dir = newPeel && newPeel.armSectionDirectional;
const dirOk = dir && [dir.IvMm4, dir.IlMm4, dir.SvMm3, dir.SlMm3, dir.transitionKt].every((v) => Number.isFinite(v) && v > 0)
  && dir.IvMm4 > dir.IlMm4;
check("add_inserts_tip_and_increases_counts",
  added.tips.length === baseTips + 1 && added.peelContacts.length === basePeel + 1 && newTip && newTip.added,
  "tips " + added.tips.length + ", peel " + added.peelContacts.length + ", routed " + (newTip && newTip.routedTo));
check("add_routes_to_plate_or_bay", newTip && (newTip.routedTo === "bay" || newTip.routedTo === "plate") && added.triCount > baseTris,
  "routed " + (newTip && newTip.routedTo) + ", tris " + baseTris + " -> " + added.triCount);
check("add_keeps_directional_arm_metadata", Boolean(dirOk),
  dir ? "Iv " + dir.IvMm4.toFixed(4) + ", Il " + dir.IlMm4.toFixed(4) + ", Kt " + dir.transitionKt.toFixed(3) : "missing");

const prevTips = added.tips.length;
const prevTris = added.triCount;
deleteTip(session, 1);
const afterDel = session.current;
const undo2 = undoTouchup(session);
check("undo_restores_state_before_last_edit",
  undo2.tips.length === prevTips && undo2.triCount === prevTris,
  "tips " + undo2.tips.length + "/" + prevTips + ", tris " + undo2.triCount + "/" + prevTris + ", after delete " + afterDel.tips.length);
const reset = resetTouchup(session);
let same = reset.positions.length === latchGen.positions.length;
if (same) {
  for (let i = 0; i < latchGen.positions.length; i++) {
    if (reset.positions[i] !== latchGen.positions[i]) { same = false; break; }
  }
}
check("reset_restores_original_tip_and_triangle_counts",
  reset.tips.length === baseTips && reset.triCount === baseTris && reset.peelContacts.length === basePeel && same,
  "tips " + reset.tips.length + ", tris " + reset.triCount + ", mesh identical " + same);

function timeEdits(label, positions) {
  const gen = generateSupports({ positions }, {});
  const s = createTouchupSession({ positions }, gen);
  const tip = gen.tips[Math.min(2, gen.tips.length - 1)];
  let t = performance.now();
  addTip(s, { x: tip.x + 1.4, y: tip.y + 0.8, z: tip.z, nx: tip.nx, ny: tip.ny, nz: tip.nz });
  const addMs = performance.now() - t;
  t = performance.now();
  deleteTip(s, 0);
  const delMs = performance.now() - t;
  t = performance.now();
  cycleTipGrade(s, 1);
  const gradeMs = performance.now() - t;
  return { label, addMs, delMs, gradeMs, tips: gen.stats.tipCount };
}

const latchTime = timeEdits("r3_latch", latch);
const d45Time = timeEdits("D45", d45);
const horseTime = timeEdits("r1_horse", horse);
for (const row of [latchTime, d45Time, horseTime]) {
  const ok = row.addMs < 300 && row.delMs < 300 && row.gradeMs < 300;
  check("incremental_edit_under_300ms_" + row.label, ok,
    "add " + row.addMs.toFixed(1) + " ms, delete " + row.delMs.toFixed(1) + " ms, grade " + row.gradeMs.toFixed(1) + " ms");
}

const files = [
  "engine/support_touchup.js",
  "engine/support_generator.js",
  "support_ui.js",
  "app.js",
];
for (const f of files) {
  let ok = true;
  let detail = "";
  try { execFileSync(process.execPath, ["--check", path.join(webRoot, f)], { stdio: "pipe" }); }
  catch (e) { ok = false; detail = String(e.stderr || e.message).slice(0, 180); }
  check("node_check_" + f.replace(/[\/.]/g, "_"), ok, detail);
  const buf = readFileSync(path.join(webRoot, f));
  let ascii = true;
  for (let i = 0; i < buf.length; i++) if (buf[i] > 127) { ascii = false; break; }
  check("ascii_" + f.replace(/[\/.]/g, "_"), ascii);
}

const ui = readFileSync(path.join(webRoot, "support_ui.js"), "utf8");
check("touchup_bar_has_modes_and_actions",
  ui.includes("Touch-up") && ui.includes('data-touch="off"') && ui.includes('data-touch="add"') && ui.includes('data-touch="delete"') && ui.includes('data-touch="grade"') && ui.includes("touchUndo") && ui.includes("touchReset"));
const app = readFileSync(path.join(webRoot, "app.js"), "utf8");
check("app_wires_touchup_clicks", app.includes("handleTouchupClick") && app.includes("deleteTip") && app.includes("cycleTipGrade") && app.includes("addTip"));

const elapsed = (Date.now() - t0) / 1000;
check("suite_under_15s", elapsed < 15, elapsed.toFixed(2) + " s");
console.log("TIMINGS " + JSON.stringify({ latch: latchTime, d45: d45Time, horse: horseTime }));
console.log((fail ? "FAIL" : "PASS") + " " + pass + "/" + (pass + fail) + " in " + elapsed.toFixed(2) + " s");
process.exit(fail ? 1 : 0);
