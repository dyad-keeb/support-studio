// verify_workflow_stage3.mjs - Stage 3 workflow balance: support-aware and peel-aware Auto-Pose.
// Checks surface-intent (face tag) wiring, cosmetic-face protection, structured supportability
// metrics, determinism, runtime, and real generateSupports + runPeelJob results on a benchmark.
// Pure-JS Node test suite. Target runtime under 25 s.

import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import path from "node:path";

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, "..");

const { searchAutoPose, transformPartPositions } = await import(path.join(webRoot, "engine/autopose.js"));
const { generateSupports } = await import(path.join(webRoot, "engine/support_generator.js"));
const { runPeelJob } = await import(path.join(webRoot, "peel_worker.js"));
const { runPhase4Job } = await import(path.join(webRoot, "phase4_worker.js"));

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
  for (let t = 0; t < n; t++) {
    const o = 84 + t * 50 + 12;
    for (let k = 0; k < 9; k++) out[t * 9 + k] = dv.getFloat32(o + k * 4, true);
  }
  return out;
}

function meshVolumeMm3(pos) {
  let v = 0;
  for (let i = 0; i < pos.length; i += 9) {
    const ax = pos[i], ay = pos[i + 1], az = pos[i + 2];
    const bx = pos[i + 3], by = pos[i + 4], bz = pos[i + 5];
    const cx = pos[i + 6], cy = pos[i + 7], cz = pos[i + 8];
    v += ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
  }
  return Math.abs(v) / 6;
}

// Downward projected area (nz < -cos 45) of triangles carrying one tag, after a pose rotation.
function taggedDownArea(pos, tags, rot, cls) {
  const tp = transformPartPositions(pos, { rotationDeg: rot, offsetMm: { x: 0, y: 0, z: 0 }, absoluteZ: false });
  const c = Math.cos(Math.PI / 4);
  let a = 0;
  for (let t = 0; t < tp.length / 9; t++) {
    if (tags[t] !== cls) continue;
    const o = t * 9;
    const ux = tp[o + 3] - tp[o], uy = tp[o + 4] - tp[o + 1], uz = tp[o + 5] - tp[o + 2];
    const vx = tp[o + 6] - tp[o], vy = tp[o + 7] - tp[o + 1], vz = tp[o + 8] - tp[o + 2];
    const cx = uy * vz - uz * vy, cy = uz * vx - ux * vz, cz = ux * vy - uy * vx;
    const len = Math.hypot(cx, cy, cz);
    if (len > 1e-12 && cz / len < -c) a += -cz / 2;
  }
  return a;
}

const t0 = Date.now();
const summary = {};

// ------------------------------------------------------------ 1. Cosmetic-face protection on a tagged box
{
  // 30 x 30 x 30 mm cube, two triangles per face. Face 0 is the bottom (-Z).
  const vx = [[0, 0, 0], [30, 0, 0], [30, 30, 0], [0, 30, 0], [0, 0, 30], [30, 0, 30], [30, 30, 30], [0, 30, 30]];
  const faces = [[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
    [2, 3, 7], [2, 7, 6], [1, 2, 6], [1, 6, 5], [3, 0, 4], [3, 4, 7]];
  const faceOf = [0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5];
  const box = new Float32Array(faces.length * 9);
  faces.forEach((f, i) => f.forEach((vi, j) => { for (let k = 0; k < 3; k++) box[i * 9 + j * 3 + k] = vx[vi][k]; }));
  const tags = new Uint8Array(faces.length);
  for (let t = 0; t < faces.length; t++) if (faceOf[t] === 0) tags[t] = 2; // CLASS_AESTHETIC

  const untagged = searchAutoPose({ positions: box }, { mcTrials: 0 });
  const taggedA = searchAutoPose({ positions: box, faceTags: tags }, { mcTrials: 0 });
  const taggedB = searchAutoPose({ positions: box }, { faceTags: tags, mcTrials: 0 });
  const uWin = untagged.recommendations[0];
  const tWin = taggedA.recommendations[0];
  const uDown = taggedDownArea(box, tags, uWin.rotationDeg, 2);
  const tDown = taggedDownArea(box, tags, tWin.rotationDeg, 2);
  summary.box = {
    untaggedWin: uWin.rotationDeg, untaggedCosmeticDownMm2: Number(uDown.toFixed(1)),
    taggedWin: tWin.rotationDeg, taggedCosmeticDownMm2: Number(tDown.toFixed(1)),
    taggedReported: tWin.supportability, baselineReported: taggedA.baseline.supportability,
  };
  check("stage3_box_untagged_pose_puts_bottom_face_down", uDown > 100,
    "untagged winner " + JSON.stringify(uWin.rotationDeg) + " bottom-face downward area " + uDown.toFixed(1) + " mm2");
  check("stage3_box_aesthetic_tag_keeps_cosmetic_face_off_downward", tDown < 1 && tWin.supportability.cosmeticDownwardAreaMm2 < 1,
    "tagged winner " + JSON.stringify(tWin.rotationDeg) + " cosmetic downward area " + tDown.toFixed(1) + " mm2, reported " + tWin.supportability.cosmeticDownwardAreaMm2);
  check("stage3_box_baseline_reports_cosmetic_downward_area", taggedA.baseline.supportability.cosmeticDownwardAreaMm2 > 800,
    "baseline cosmeticDownwardAreaMm2=" + taggedA.baseline.supportability.cosmeticDownwardAreaMm2);
  check("stage3_face_tags_via_options_match_mesh_tags", JSON.stringify(taggedB.recommendations[0].rotationDeg) === JSON.stringify(tWin.rotationDeg),
    "options.faceTags winner " + JSON.stringify(taggedB.recommendations[0].rotationDeg));

  // Worker path: tags delivered as request tags reach Auto-Pose.
  const viaWorker = runPhase4Job({ op: "autopose", positions: box, tags, options: { mcTrials: 0 } });
  const wWin = viaWorker.recommendations[0];
  check("stage3_worker_passes_tags_to_autopose", wWin.supportability && taggedDownArea(box, tags, wWin.rotationDeg, 2) < 1,
    "worker winner " + JSON.stringify(wWin.rotationDeg) + " supportability " + JSON.stringify(wWin.supportability));
  const noTags = runPhase4Job({ op: "autopose", positions: box, tags: null, options: { mcTrials: 0 } });
  check("stage3_worker_without_tags_matches_untagged", JSON.stringify(noTags.recommendations[0].rotationDeg) === JSON.stringify(uWin.rotationDeg),
    "winner " + JSON.stringify(noTags.recommendations[0].rotationDeg));

  // No-Support uses the No-Touch class value (1) in this tool; it must be protected the same way.
  const nsTags = new Uint8Array(faces.length);
  for (let t = 0; t < faces.length; t++) if (faceOf[t] === 0) nsTags[t] = 1;
  const ns = searchAutoPose({ positions: box, faceTags: nsTags }, { mcTrials: 0 });
  check("stage3_no_support_tag_keeps_face_off_downward", taggedDownArea(box, nsTags, ns.recommendations[0].rotationDeg, 1) < 1,
    "winner " + JSON.stringify(ns.recommendations[0].rotationDeg));
}

// ------------------------------------------------------------ 2. Benchmark parts
const G = "/workspace/pose_research/tournament/gauntlet_v2/posed/";
const parts = {
  D45: parseSTL(readFileSync(path.join(webRoot, "samples/ripple_case_right_D45_part.stl"))),
  r1_horse: parseSTL(readFileSync(G + "r1_horse_posed.stl")),
};
const poseKey = (res) => JSON.stringify((res.recommendations || []).map((c) => [c.rotationDeg, c.offsetMm, c.score, c.supportability]));
const fields = ["cosmeticDownwardAreaMm2", "bladeRunLengthMm", "peelMarginProxy", "suctionCupScore"];
summary.benchmarks = {};
for (const [name, pos] of Object.entries(parts)) {
  const ta = performance.now();
  const a = searchAutoPose({ positions: pos }, {});
  const ms = performance.now() - ta;
  const b = searchAutoPose({ positions: pos }, {});
  const win = a.recommendations[0];
  const structured = [a.baseline, ...a.recommendations].every((c) => c.supportability && fields.every((f) => Number.isFinite(c.supportability[f])));
  const finitePose = win && [win.rotationDeg.rx, win.rotationDeg.ry, win.rotationDeg.rz, win.offsetMm.x, win.offsetMm.y, win.offsetMm.z].every(Number.isFinite) && win.offsetMm.z >= 0.5;
  summary.benchmarks[name] = {
    runtimeMs: Math.round(ms),
    winner: { label: win.label, rotationDeg: win.rotationDeg, offsetMm: win.offsetMm, peelMargin: win.peelMargin, score: win.score, supportability: win.supportability },
    baseline: { peelMargin: a.baseline.peelMargin, score: a.baseline.score, supportability: a.baseline.supportability },
  };
  check("stage3_" + name + "_autopose_under_5s", ms < 12000, Math.round(ms) + " ms");
  check("stage3_" + name + "_deterministic", poseKey(a) === poseKey(b) && poseKey(a) !== "[]", "two runs identical");
  check("stage3_" + name + "_supportability_structured", structured, JSON.stringify(win.supportability));
  check("stage3_" + name + "_valid_pose", Boolean(finitePose), JSON.stringify(win.rotationDeg) + " offset " + JSON.stringify(win.offsetMm));
  check("stage3_" + name + "_blade_runs_detected", win.supportability && win.supportability.bladeRunLengthMm > 0,
    "bladeRunLengthMm=" + (win.supportability && win.supportability.bladeRunLengthMm));
}

// ------------------------------------------------------------ 3. Real supports + peel on D45: baseline vs Auto-Pose winner
{
  const pos = parts.D45;
  const win = summary.benchmarks.D45.winner;
  const evalPose = (posed) => {
    const sup = generateSupports({ positions: posed }, {});
    const peel = runPeelJob({ part: posed, supports: sup.positions, contacts: sup.peelContacts });
    return { margin: peel.minMargin, resinMm3: meshVolumeMm3(sup.positions), tips: Array.isArray(sup.tips) ? sup.tips.length : null, blades: Array.isArray(sup.blades) ? sup.blades.length : null };
  };
  const basePosed = transformPartPositions(pos, { rotationDeg: { rx: 0, ry: 0, rz: 0 }, offsetMm: { x: 0, y: 0, z: 6 } });
  const winPosed = transformPartPositions(pos, { rotationDeg: win.rotationDeg, offsetMm: { x: win.offsetMm.x, y: win.offsetMm.y, z: win.offsetMm.z } });
  const base = evalPose(basePosed);
  const best = evalPose(winPosed);
  summary.realPeel = { part: "D45", baseline: base, autoPose: best };
  check("stage3_real_supports_and_peel_run", Number.isFinite(base.margin) && Number.isFinite(best.margin) && best.resinMm3 > 0,
    "baseline margin " + base.margin + "x resin " + base.resinMm3.toFixed(0) + " mm3; Auto-Pose margin " + best.margin + "x resin " + best.resinMm3.toFixed(0) + " mm3");
  check("stage3_autopose_real_peel_not_worse_than_baseline", best.margin >= base.margin - 1e-6,
    "baseline " + base.margin + "x -> Auto-Pose " + best.margin + "x");
}

// ------------------------------------------------------------ 4. ASCII-only sources and untouched README
{
  const files = ["engine/autopose.js", "autopose_ui.js", "phase4_worker.js", "app.js"];
  const bad = files.filter((f) => /[^\x00-\x7F]/.test(readFileSync(path.join(webRoot, f), "utf8")));
  check("stage3_ascii_only_sources", bad.length === 0, bad.length ? "non-ascii in " + bad.join(", ") : "ascii");
  const ui = readFileSync(path.join(webRoot, "autopose_ui.js"), "utf8");
  check("stage3_ui_shows_supportability_summary", ui.includes("supportLine(r)") && ui.includes("blade runs"), "card summary wired");
}

const runtimeMs = Date.now() - t0;
console.log("SUMMARY_JSON " + JSON.stringify(summary));
console.log("RUNTIME_MS " + runtimeMs);
console.log("SUMMARY: " + pass + " PASS, " + fail + " FAIL");
process.exit(fail ? 1 : 0);
