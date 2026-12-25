// verify_workflow_stage2.mjs - Stage 2 workflow balance: subflush dimples on tagged mating
// faces, strict cosmetic-face avoidance with a minimal island fallback, and stiffness-jump
// band metadata for the 3D viewport overlay. Pure-JS Node test (no browser). Target < 20 s.

import { readFileSync } from "node:fs";
import { execFileSync } from "node:child_process";
import { fileURLToPath } from "node:url";
import path from "node:path";

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, "..");
const t0 = Date.now();

const { generateSupports } = await import(path.join(webRoot, "engine/support_generator.js"));
const { carveSubflushDimples } = await import(path.join(webRoot, "engine/subflush_dimple.js"));

let pass = 0;
let fail = 0;
const check = (name, ok, detail = "") => {
  ok ? pass++ : fail++;
  console.log((ok ? "PASS " : "FAIL ") + name + (detail ? " - " + detail : ""));
};

function makeBox(x0, y0, z0, x1, y1, z1) {
  const v = [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]];
  const f = [[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]];
  const p = new Float32Array(f.length * 9);
  f.forEach(([a, b, c], i) => { p.set(v[a], i * 9); p.set(v[b], i * 9 + 3); p.set(v[c], i * 9 + 6); });
  return p;
}

function parseSTL(buf) {
  const dv = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
  const n = dv.getUint32(80, true);
  const out = new Float32Array(n * 9);
  for (let t = 0; t < n; t++) {
    for (let k = 0; k < 9; k++) out[t * 9 + k] = dv.getFloat32(84 + t * 50 + 12 + k * 4, true);
  }
  return out;
}

function countOpenEdges(pos) {
  const m = new Map();
  const vk = (x, y, z) => Math.round(x * 1e4) + "," + Math.round(y * 1e4) + "," + Math.round(z * 1e4);
  for (let i = 0; i < pos.length; i += 9) {
    const ks = [vk(pos[i], pos[i + 1], pos[i + 2]), vk(pos[i + 3], pos[i + 4], pos[i + 5]), vk(pos[i + 6], pos[i + 7], pos[i + 8])];
    for (let k = 0; k < 3; k++) {
      const a = ks[k], b = ks[(k + 1) % 3];
      const rev = b + "|" + a, fwd = a + "|" + b;
      if (m.has(rev)) { const c = m.get(rev) - 1; if (c === 0) m.delete(rev); else m.set(rev, c); }
      else m.set(fwd, (m.get(fwd) || 0) + 1);
    }
  }
  return m.size;
}

const summary = {};
const box = makeBox(80, 50, 10, 120, 74, 18);

// ---------------------------------------------------------------- 1. Subflush dimples
{
  const tags = new Uint8Array(12); tags[0] = 3; tags[1] = 3;
  const s = generateSupports({ positions: box, tags }, { bladeMode: "auto", partType: "rigid", enableDimples: true });
  const onMating = s.dimples.every((d) => d.tag === 3 && tags[d.faceIndex] === 3);
  const subflush = s.dimples.every((d) => d.neckSubflushMm > 0.05 && d.tipEnd[2] > d.z + d.depthMm);
  const carved = carveSubflushDimples(box, s.dimples, tags);
  check("stage2_dimples_on_tagged_mating_faces", s.dimples.length >= 1 && onMating && subflush,
    "dimples=" + s.dimples.length + " onMating=" + onMating + " subflush=" + subflush);
  check("stage2_dimple_carve_watertight", carved.carvedCount === s.dimples.length && countOpenEdges(carved.positions) === 0,
    "carved=" + carved.carvedCount + " openEdges=" + countOpenEdges(carved.positions));
  summary.dimples = s.dimples.length;

  const untagged = generateSupports({ positions: box, tags: new Uint8Array(12) }, { bladeMode: "auto", partType: "rigid", enableDimples: true });
  const aes = new Uint8Array(12); aes[0] = 2; aes[1] = 2;
  const cosmetic = generateSupports({ positions: box, tags: aes }, { bladeMode: "auto", partType: "rigid", enableDimples: true });
  check("stage2_no_dimples_on_untagged_or_cosmetic_faces", untagged.dimples.length === 0 && cosmetic.dimples.length === 0,
    "untagged=" + untagged.dimples.length + " cosmetic=" + cosmetic.dimples.length);
  check("stage2_untagged_geometry_unchanged_tip_count", untagged.tips.length > 0 && untagged.stats.cosmeticAvoidedCount === 0,
    "tips=" + untagged.tips.length + " avoided=" + untagged.stats.cosmeticAvoidedCount);
}

// ---------------------------------------------------------------- 2. Cosmetic-face avoidance
{
  const base = generateSupports({ positions: box, tags: new Uint8Array(12) }, { bladeMode: "off" });
  const beforeOnBottom = base.tips.filter((t) => t.faceIndex === 0 || t.faceIndex === 1).length;

  const half = new Uint8Array(12); half[0] = 2;
  const sHalf = generateSupports({ positions: box, tags: half }, { bladeMode: "off" });
  const halfOnAes = sHalf.tips.filter((t) => t.faceIndex === 0 || t.tag === 2).length;
  const halfOnOther = sHalf.tips.filter((t) => t.faceIndex === 1).length;
  check("stage2_aesthetic_half_bottom_zero_contacts_on_aesthetic", halfOnAes === 0 && halfOnOther > 0 && sHalf.stats.cosmeticFallbackCount === 0,
    "before=" + beforeOnBottom + " afterAesthetic=" + halfOnAes + " onOtherHalf=" + halfOnOther + " avoided=" + sHalf.stats.cosmeticAvoidedCount + " fallback=" + sHalf.stats.cosmeticFallbackCount);

  const full = new Uint8Array(12); full[0] = 2; full[1] = 2;
  const sFull = generateSupports({ positions: box, tags: full }, { bladeMode: "off" });
  const fb = sFull.tips.filter((t) => t.cosmeticFallback);
  const fbOk = fb.length === 1 && fb[0].tipGrade === "light" && fb[0].tipDiameterMm <= 0.30 + 1e-9;
  check("stage2_all_cosmetic_island_single_minimal_fallback", fbOk && sFull.stats.cosmeticFallbackCount === 1 && sFull.tips.length === 1,
    "fallbackTips=" + fb.length + " grade=" + (fb[0] && fb[0].tipGrade) + " dia=" + (fb[0] && fb[0].tipDiameterMm) + " tips=" + sFull.tips.length + " avoided=" + sFull.stats.cosmeticAvoidedCount);

  const nt = new Uint8Array(12); nt[0] = 1; nt[1] = 1;
  const sNt = generateSupports({ positions: box, tags: nt }, { bladeMode: "off" });
  check("stage2_no_touch_bottom_zero_contacts_no_fallback", sNt.tips.filter((t) => t.tag === 1).length === 0 && sNt.stats.cosmeticFallbackCount === 0,
    "tips=" + sNt.tips.length + " fallback=" + sNt.stats.cosmeticFallbackCount);

  check("stage2_cosmetic_stats_reported",
    Number.isFinite(base.stats.cosmeticAvoidedCount) && Number.isFinite(base.stats.cosmeticFallbackCount),
    "avoided=" + base.stats.cosmeticAvoidedCount + " fallback=" + base.stats.cosmeticFallbackCount);

  summary.cosmetic = {
    beforeOnBottom,
    halfTaggedAestheticContacts: halfOnAes,
    halfTaggedOtherHalfContacts: halfOnOther,
    halfAvoided: sHalf.stats.cosmeticAvoidedCount,
    allCosmeticTips: sFull.tips.length,
    allCosmeticFallback: sFull.stats.cosmeticFallbackCount,
    allCosmeticAvoided: sFull.stats.cosmeticAvoidedCount,
  };
}

// ---------------------------------------------------------------- 3. Stiffness-jump bands for overlay
{
  const d45 = parseSTL(readFileSync(path.join(webRoot, "samples/ripple_case_right_D45_part.stl")));
  const s = generateSupports({ positions: d45 }, {});
  const rep = s.stiffnessReport;
  const bands = rep && Array.isArray(rep.partDiscontinuities) ? rep.partDiscontinuities : null;
  const wellFormed = Boolean(bands) && bands.every((b) => Number.isFinite(b.zLoMm) && Number.isFinite(b.zHiMm) && b.zHiMm >= b.zLoMm && typeof b.severity === "string");
  check("stage2_stiffness_jump_bands_exposed", wellFormed && bands.length >= 1 && s.stiffnessReport === s.stiffnessRefinement,
    "bands=" + (bands ? bands.length : "none") + " " + JSON.stringify((bands || []).map((b) => [b.zLoMm, b.zHiMm, b.severity])));
  check("stage2_stats_band_list_matches_report", Array.isArray(s.stats.partDiscontinuityBandsMm) && bands && s.stats.partDiscontinuityBandsMm.length === bands.length,
    "statsBands=" + (s.stats.partDiscontinuityBandsMm || []).length);
  summary.stiffnessJumpBands = bands ? bands.length : 0;
  summary.stiffnessJumpBandsD45 = (bands || []).map((b) => [b.zLoMm, b.zHiMm, b.severity]);

  let syntaxOk = true;
  let err = "";
  for (const f of ["app.js", "support_ui.js"]) {
    try { execFileSync(process.execPath, ["--check", path.join(webRoot, f)], { stdio: "pipe" }); }
    catch (e) { syntaxOk = false; err += f + ": " + String(e.stderr || e.message).slice(0, 200); }
  }
  const appSrc = readFileSync(path.join(webRoot, "app.js"), "utf8");
  const uiSrc = readFileSync(path.join(webRoot, "support_ui.js"), "utf8");
  const wired = appSrc.includes("updateStiffnessJumpOverlay") && appSrc.includes("stiffnessJumpBandsOf") && uiSrc.includes("Show stiffness jumps");
  check("stage2_overlay_ui_syntax_and_wiring", syntaxOk && wired, syntaxOk ? "wired=" + wired : err);

  const files = ["app.js", "support_ui.js", "engine/support_generator.js", "engine/subflush_dimple.js", "engine/slice_tips.js"];
  const nonAscii = files.filter((f) => /[^\x00-\x7F]/.test(readFileSync(path.join(webRoot, f), "utf8")));
  check("stage2_ascii_only_sources", nonAscii.length === 0, nonAscii.join(",") || "ascii");
}

console.log("SUMMARY_JSON " + JSON.stringify(summary));
console.log("RUNTIME_MS " + (Date.now() - t0));
console.log("SUMMARY: " + pass + " PASS, " + fail + " FAIL");
process.exit(fail ? 1 : 0);
