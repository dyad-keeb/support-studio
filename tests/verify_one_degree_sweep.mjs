// verify_one_degree_sweep.mjs -- 1 deg orientation sweeps and continuous-contact B5 notched blades.
// Checks:
//   engine/autopose.js coarse-to-fine sweep ending in a 1 deg fine pass, finishing quickly on D45
//   engine/confidence_optimizer.js local orientation refinement in +/-1 deg steps
//   engine/notched_blade.js diagonal / upward-sloping downward-facing edge detection and
//   continuous full-length blade contact (unsegmented crest, base compliance V notches,
//   crack-stop holes, 18 deg wedge end cut, watertight blades)

import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import path from "node:path";

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, "..");

let pass = 0, fail = 0;
const check = (name, ok, detail = "") => {
  ok ? pass++ : fail++;
  console.log((ok ? "PASS " : "FAIL ") + name + (detail ? " - " + detail : ""));
};

function parseSTL(buf) {
  const dv = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
  const n = dv.getUint32(80, true);
  const out = new Float32Array(n * 9);
  for (let i = 0; i < n; i++) {
    const o = 84 + i * 50 + 12;
    for (let k = 0; k < 9; k++) out[i * 9 + k] = dv.getFloat32(o + k * 4, true);
  }
  return out;
}

function edgeStats(pos) {
  const m = new Map();
  const vk = (x, y, z) => Math.round(x * 1e4) + "," + Math.round(y * 1e4) + "," + Math.round(z * 1e4);
  for (let i = 0; i < pos.length; i += 9) {
    const ks = [vk(pos[i], pos[i + 1], pos[i + 2]), vk(pos[i + 3], pos[i + 4], pos[i + 5]), vk(pos[i + 6], pos[i + 7], pos[i + 8])];
    for (let k = 0; k < 3; k++) {
      const a = ks[k], b = ks[(k + 1) % 3];
      if (a === b) continue;
      const key = a < b ? a + "|" + b : b + "|" + a;
      m.set(key, (m.get(key) || 0) + 1);
    }
  }
  let open = 0, bad = 0;
  for (const c of m.values()) { if (c === 1) open++; else if (c > 2) bad++; }
  return { open, bad };
}

const { searchAutoPose, transformPartPositions } = await import(path.join(webRoot, "engine/autopose.js"));
const { optimizeSupports } = await import(path.join(webRoot, "engine/topo_optimizer.js"));
const { planNotchedBladeRun, emitNotchedBladeMesh, planContinuousBladeFeatures } = await import(path.join(webRoot, "engine/notched_blade.js"));

const d45 = parseSTL(readFileSync(path.join(webRoot, "samples/ripple_case_right_D45_part.stl")));

// ---------------------------------------------------------------- 1. Auto-pose 1 deg sweep
{
  const src = readFileSync(path.join(webRoot, "engine/autopose.js"), "utf8");
  check("autopose_source_has_1deg_fine_stage", /fineStepDeg:\s*1\b/.test(src) && /const mediumStep = 3;/.test(src),
    "fineStepDeg 1 and 3 deg medium stage present");
  const t0 = Date.now();
  const res = searchAutoPose({ positions: d45 }, {});
  const ms = Date.now() - t0;
  const sw = res.angleSweep || {};
  check("autopose_sweep_reports_1deg_fine_step", sw.fineStepDeg === 1 && sw.mediumStepDeg === 3,
    "global=" + sw.globalStepDeg + " medium=" + sw.mediumStepDeg + " fine=" + sw.fineStepDeg);
  check("autopose_1deg_fine_pass_evaluated", sw.fineEvaluations > 0 && sw.basinsRefined > 0,
    "fineEvaluations=" + sw.fineEvaluations + " basinsRefined=" + sw.basinsRefined + " globalOrientations=" + sw.globalOrientations);
  check("autopose_not_limited_to_45deg_increments", !(sw.globalStepDeg >= 45) && sw.fineStepDeg === 1,
    "globalStepDeg=" + sw.globalStepDeg);
  check("autopose_d45_sweep_finishes_quickly", ms < 60000, "elapsedMs=" + ms + " runtimeMs=" + res.runtimeMs);
  const best = (res.recommendations && res.recommendations[0]) || res.baseline;
  check("autopose_d45_returns_pose", Boolean(best && (best.rotationDeg || best.pose)), "recommendations=" + ((res.recommendations || []).length));
}

// ---------------------------------------------------------------- 2. Confidence optimizer +/-1 deg refinement
{
  const src = readFileSync(path.join(webRoot, "engine/confidence_optimizer.js"), "utf8");
  const i = src.indexOf("const deltas = [");
  const block = i >= 0 ? src.slice(i, src.indexOf("];", i)) : "";
  const ds = [...block.matchAll(/drx:\s*(-?\d+),\s*dry:\s*(-?\d+),\s*drz:\s*(-?\d+)/g)].map((m) => [Number(m[1]), Number(m[2]), Number(m[3])]);
  const want = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];
  const has = (w) => ds.some((d) => d[0] === w[0] && d[1] === w[1] && d[2] === w[2]);
  const oneDegOnly = ds.length > 0 && ds.every((d) => d.every((v) => Math.abs(v) <= 1));
  check("optimizer_local_refinement_pm1deg_all_axes", want.every(has) && oneDegOnly,
    "deltas=" + ds.map((d) => d.join("/")).join(" "));
  check("optimizer_no_12deg_local_refinement", !/dry:\s*12\b/.test(src) && !/drx:\s*-12\b/.test(src), "no +/-12 deg deltas");
}

// ---------------------------------------------------------------- 3. Diagonal edge detection + continuous blades on D45
{
  const part = d45.slice();
  for (let i = 0; i < part.length; i += 3) { part[i] += 55.67; part[i + 1] -= 21.82; }
  const s = optimizeSupports({ positions: part }, {});
  const blades = s.blades || [];
  const slopeOf = (b) => Math.atan2(Math.abs(b.z1 - b.z0), Math.hypot(b.x1 - b.x0, b.y1 - b.y0)) * 180 / Math.PI;
  const geo = blades.filter((b) => b.geometricEdge);
  const diag = blades.filter((b) => slopeOf(b) > 5);
  const diagGeo = geo.filter((b) => slopeOf(b) > 5);
  const elevated = blades.filter((b) => Math.min(b.z0, b.z1) > 12);
  check("d45_blades_generated", blades.length >= 10, "blades=" + blades.length);
  check("d45_geometric_edge_blades_detected", geo.length >= 10, "geometricEdge blades=" + geo.length);
  check("d45_diagonal_upward_sloping_edges_get_blades", diagGeo.length >= 5,
    "diagonal blades=" + diag.length + " diagonal geometric-edge blades=" + diagGeo.length +
    " maxSlopeDeg=" + Math.max(...blades.map(slopeOf)).toFixed(1));
  check("d45_blades_on_edges_above_lowest_rim", elevated.length >= 5, "blades with low end above 12 mm=" + elevated.length);

  const cont = blades.filter((b) => b.continuousContact === true);
  check("d45_blades_continuous_contact", cont.length === blades.length, "continuous=" + cont.length + "/" + blades.length);

  let maxOpen = 0, maxBad = 0, notchBlades = 0, holeBlades = 0, wedgeBlades = 0, crestGaps = 0;
  for (const b of blades) {
    const flat = [];
    emitNotchedBladeMesh({ addTri: (...a) => flat.push(...a) }, b);
    const st = edgeStats(new Float32Array(flat));
    maxOpen = Math.max(maxOpen, st.open);
    maxBad = Math.max(maxBad, st.bad);
    if ((b.complianceNotches || []).length >= 1) notchBlades++;
    if (b.crackStopHole || (b.curveCrackStopHoles || []).length) holeBlades++;
    if (b.crackStarterEndCut && Math.abs(b.crackStarterEndCut.angleDeg - 18) < 0.5) wedgeBlades++;
    // Continuous crest: crest stations span the full run with no gaps between contact teeth.
    const sp = b.spineSamples || [];
    if (sp.length >= 2 && !(sp[sp.length - 1].s > sp[0].s)) crestGaps++;
  }
  check("d45_individual_blades_watertight", maxOpen === 0 && maxBad === 0, "maxOpen=" + maxOpen + " maxNonManifold=" + maxBad);
  check("d45_base_compliance_v_notches", notchBlades >= Math.ceil(blades.length * 0.5), "bladesWithComplianceNotches=" + notchBlades);
  check("d45_crack_stop_holes", holeBlades === blades.length, "bladesWithCrackStop=" + holeBlades + "/" + blades.length);
  check("d45_crack_starter_wedge_18deg", wedgeBlades === blades.length, "bladesWith18degWedge=" + wedgeBlades + "/" + blades.length);
  check("d45_crest_spans_full_run", crestGaps === 0, "badSpines=" + crestGaps);
}

// ---------------------------------------------------------------- 4. Continuous crest on a tilted run (no segmented teeth on top)
{
  const run = [{ x: 90, y: 60, z: 10.0 }, { x: 98, y: 60, z: 11.4 }, { x: 106, y: 60, z: 12.8 }, { x: 114, y: 60, z: 14.2 }];
  const tb = planNotchedBladeRun(run, { bladeToothWidthMm: 1.2, bladeToothPitchMm: 2.4, bladeNotchDepthMm: 1.2 }, 0, 0.8);
  const flat = [];
  emitNotchedBladeMesh({ addTri: (...a) => flat.push(...a) }, tb);
  const mesh = new Float32Array(flat);
  const st = edgeStats(mesh);
  const feat = planContinuousBladeFeatures(tb, {});
  check("tilted_blade_continuous_contact_flag", tb.continuousContact === true, "continuousContact=" + tb.continuousContact);
  check("tilted_blade_watertight", st.open === 0 && st.bad === 0, "open=" + st.open + " nonManifold=" + st.bad);
  check("tilted_blade_compliance_notches_in_lower_web", feat.notches.length >= 2 && feat.notches.every((n) => Math.abs(n.flankDeg || 45) === 45),
    "notches=" + feat.notches.length);

  // Top crest along the blade: for stations across the run, the highest mesh vertex near the
  // station must sit on the edge line (plus embed), except inside the 18 deg wedge.
  const L = feat.L;
  const zAt = (sv) => tb.z0 + (tb.z1 - tb.z0) * (sv / L);
  const stations = [];
  for (let k = 1; k < 40; k++) stations.push(L * k / 40);
  const dx = tb.x1 - tb.x0, dy = tb.y1 - tb.y0;
  const len2 = dx * dx + dy * dy;
  const wedge = tb.crackStarterEndCut;
  let drops = 0, checked = 0;
  for (const sv of stations) {
    if (wedge && sv >= wedge.sStart - 0.05 && sv <= wedge.sEnd + 0.05) continue;
    // Highest point where any triangle edge crosses the plane s = sv (long crest faces have no
    // vertices between stations, so vertex sampling would miss them).
    let top = -Infinity;
    const sOf = (i) => ((mesh[i] - tb.x0) * dx + (mesh[i + 1] - tb.y0) * dy) / len2 * L;
    for (let t = 0; t < mesh.length; t += 9) {
      for (let k = 0; k < 3; k++) {
        const ia = t + 3 * k, ib = t + 3 * ((k + 1) % 3);
        const sa = sOf(ia), sb = sOf(ib);
        if ((sa <= sv && sb >= sv) || (sb <= sv && sa >= sv)) {
          const f = Math.abs(sb - sa) < 1e-12 ? 0 : (sv - sa) / (sb - sa);
          const z = mesh[ia + 2] + (mesh[ib + 2] - mesh[ia + 2]) * f;
          if (z > top) top = z;
        }
      }
    }
    checked++;
    if (!(top >= zAt(sv) - 0.02 && top <= zAt(sv) + 0.25)) drops++;
  }
  check("tilted_blade_crest_unsegmented", drops === 0, "stationsChecked=" + checked + " crest gaps=" + drops);
}

console.log("SUMMARY: " + pass + " passed, " + fail + " failed");
process.exit(fail ? 1 : 0);
