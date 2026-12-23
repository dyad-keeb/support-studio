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

// ---------------------------------------------------------------- 1b. Pose scoring counts unsupported local minima / island starts
{
  const poseKey = (res) => JSON.stringify((res.recommendations || []).map((c) => [c.rotationDeg, c.offsetMm, c.score]));
  const a = searchAutoPose({ positions: d45 }, {});
  const b = searchAutoPose({ positions: d45 }, {});
  check("autopose_d45_deterministic", poseKey(a) === poseKey(b) && poseKey(a) !== "[]", "two runs give identical recommendations");
  const d45Best = (a.recommendations && a.recommendations[0]) || a.baseline;
  check("autopose_reports_unsupported_minima", Number.isFinite(d45Best.unsupportedMinima),
    "D45 best unsupportedMinima=" + d45Best.unsupportedMinima);
  const hasSup = (se) => Boolean(se && Number.isFinite(se.tipCount) && Number.isFinite(se.volumeMm3) && Number.isFinite(se.maxHeightMm) && Number.isFinite(se.appendageTips));
  check("autopose_d45_reports_support_estimate",
    hasSup(a.baseline && a.baseline.supportEstimate) && hasSup(d45Best.supportEstimate) && d45Best.supportEstimate.appendageTips < a.baseline.supportEstimate.appendageTips,
    "base=" + JSON.stringify(a.baseline && a.baseline.supportEstimate) + " best=" + JSON.stringify(d45Best.supportEstimate));

  // Optional: cat sculpture (outside the repo). Upright cat rests on its flat base with the tail
  // and arm pointing up; the old fast score let the head-down 153/-15/-161 pose reach the top three.
  const catPath = process.env.CAT_STL || "/workspace/cat_sculpture/grooming_cat_v2_90mm_solid.stl";
  let cat = null;
  try { cat = parseSTL(readFileSync(catPath)); } catch { cat = null; }
  if (!cat) {
    console.log("SKIP autopose_cat_checks - cat STL not found at " + catPath);
  } else {
    const t0 = Date.now();
    const rc = searchAutoPose({ positions: cat }, {});
    const ms = Date.now() - t0;
    const recs = rc.recommendations || [];
    const up = (c) => Math.abs(c.rotationDeg.rx) <= 5 && Math.abs(c.rotationDeg.ry) <= 5;
    const headDown = (c) => Math.abs(Math.abs(c.rotationDeg.rx) - 153) <= 10 && Math.abs(c.rotationDeg.ry + 15) <= 10;
    const fmt = recs.map((c) => c.rotationDeg.rx + "/" + c.rotationDeg.ry + "/" + c.rotationDeg.rz + " minima=" + c.unsupportedMinima).join(", ");
    check("autopose_cat_top_pose_upright", recs.length > 0 && up(recs[0]), "recommendations: " + fmt);
    check("autopose_cat_head_down_pose_not_in_top3", !recs.some(headDown), "recommendations: " + fmt);
    check("autopose_cat_top_poses_have_no_unsupported_minima", recs.length > 0 && recs.every((c) => c.unsupportedMinima === 0),
      "recommendations: " + fmt);
    const catHeadDown = searchAutoPose({ positions: transformPartPositions(cat, { rotationDeg: { rx: 153, ry: -15, rz: -161 }, offsetMm: { x: 0, y: 0, z: 6 } }) }, { mcTrials: 0, globalAngleStepDeg: 45, legacyAnchorKeepCount: 0, stage1KeepCount: 1, stage3MaxCandidates: 1, allowOffCenter: false });
    const cUpSup = recs[0] && recs[0].supportEstimate;
    const cHdSup = catHeadDown.baseline && catHeadDown.baseline.supportEstimate;
    check("autopose_cat_upright_lower_appendage_cost_than_head_down",
      Boolean(cUpSup && cHdSup && cUpSup.appendageTips < cHdSup.appendageTips),
      "upright=" + JSON.stringify(cUpSup) + " headDown=" + JSON.stringify(cHdSup));
    check("autopose_cat_finishes_quickly", ms < 60000, "elapsedMs=" + ms);
  }
}

// ---------------------------------------------------------------- 1c. Sparse CAD mesh: solid 40x30x20 mm 12-triangle box
{
  // Two triangles per face, so face centroids alone are far apart. Centroid-only sampling reported
  // 8 false unsupported minima for the flat baseline; sampled faces must report none.
  const vx = [[0, 0, 0], [40, 0, 0], [40, 30, 0], [0, 30, 0], [0, 0, 20], [40, 0, 20], [40, 30, 20], [0, 30, 20]];
  const faces = [[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
    [2, 3, 7], [2, 7, 6], [1, 2, 6], [1, 6, 5], [3, 0, 4], [3, 4, 7]];
  const box = new Float32Array(faces.length * 9);
  faces.forEach((f, i) => f.forEach((vi, j) => {
    for (let k = 0; k < 3; k++) box[i * 9 + j * 3 + k] = vx[vi][k];
  }));
  const rb = searchAutoPose({ positions: box }, {});
  const bb = rb.baseline;
  check("autopose_flat_box_baseline_is_0_0_0", Boolean(bb && bb.rotationDeg && bb.rotationDeg.rx === 0 && bb.rotationDeg.ry === 0 && bb.rotationDeg.rz === 0),
    "baseline rotation=" + JSON.stringify(bb && bb.rotationDeg));
  check("autopose_flat_box_baseline_no_false_minima", Boolean(bb) && bb.unsupportedMinima === 0,
    "baseline unsupportedMinima=" + (bb && bb.unsupportedMinima));
  const brecs = rb.recommendations || [];
  const bfmt = brecs.map((c) => c.rotationDeg.rx + "/" + c.rotationDeg.ry + "/" + c.rotationDeg.rz + " minima=" + c.unsupportedMinima).join(", ");
  check("autopose_flat_box_recommendations_have_no_false_minima",
    brecs.length > 0 && brecs.every((c) => Number.isFinite(c.unsupportedMinima) && c.unsupportedMinima === 0),
    "recommendations: " + bfmt);
}

// ---------------------------------------------------------------- 1d. Step 2: flat rounded-rectangle plate corner start
{
  // 70 x 46 x 2.4 mm rounded-rectangle plate (representative thin bottom cover).
  const w = 70, d = 46, h = 2.4, r = 6, segs = 6;
  const pts = [];
  const corners = [
    [w / 2 - r, d / 2 - r, 0],
    [-w / 2 + r, d / 2 - r, Math.PI / 2],
    [-w / 2 + r, -d / 2 + r, Math.PI],
    [w / 2 - r, -d / 2 + r, 3 * Math.PI / 2],
  ];
  for (const [cx, cy, a0] of corners) {
    for (let i = 0; i <= segs; i++) {
      const a = a0 + (i / segs) * (Math.PI / 2);
      pts.push([cx + Math.cos(a) * r, cy + Math.sin(a) * r]);
    }
  }
  const tris = [];
  const pushTri = (a, b, c) => tris.push(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  for (let i = 0; i < pts.length; i++) {
    const p0 = pts[i], p1 = pts[(i + 1) % pts.length];
    pushTri([0, 0, 0], [p1[0], p1[1], 0], [p0[0], p0[1], 0]);
    pushTri([0, 0, h], [p0[0], p0[1], h], [p1[0], p1[1], h]);
    pushTri([p0[0], p0[1], 0], [p1[0], p1[1], 0], [p1[0], p1[1], h]);
    pushTri([p0[0], p0[1], 0], [p1[0], p1[1], h], [p0[0], p0[1], h]);
  }
  const plate = new Float32Array(tris);
  const rp = searchAutoPose({ positions: plate }, {});
  const pb = rp.baseline;
  const bfl = pb && pb.firstLayerStart;
  check("autopose_plate_reports_first_layer_start_fields",
    Boolean(bfl && typeof bfl.type === "string" && Number.isFinite(bfl.spanMm) && Number.isFinite(bfl.areaMm2) && Number.isFinite(bfl.earlyAreaRamp)),
    "baseline firstLayerStart=" + JSON.stringify(bfl));
  check("autopose_plate_baseline_detected_as_face_start",
    Boolean(bfl && bfl.type === "face" && bfl.areaMm2 > 2000 && bfl.spanMm > 40),
    "baseline firstLayerStart=" + JSON.stringify(bfl));
  const precs = rp.recommendations || [];
  const cornerTwoAxis = precs.filter((c) => {
    const rx = Math.abs(c.rotationDeg.rx), ry = Math.abs(c.rotationDeg.ry);
    return rx >= 8 && ry >= 8 && c.firstLayerStart && c.firstLayerStart.type === "corner" && c.firstLayerStart.spanMm <= 16;
  });
  const pfmt = precs.map((c) => c.rotationDeg.rx + "/" + c.rotationDeg.ry + "/" + c.rotationDeg.rz +
    " " + (c.firstLayerStart ? c.firstLayerStart.type + " span=" + c.firstLayerStart.spanMm : "none")).join(", ");
  check("autopose_plate_finds_two_axis_corner_start",
    cornerTwoAxis.length >= 1 && precs[0] && Math.abs(precs[0].rotationDeg.rx) >= 8 && Math.abs(precs[0].rotationDeg.ry) >= 8,
    "recommendations: " + pfmt);
  check("autopose_plate_corner_start_beats_flat_baseline",
    Boolean(precs[0] && precs[0].score > pb.score && precs[0].firstLayerStart && precs[0].firstLayerStart.areaMm2 < pb.firstLayerStart.areaMm2 * 0.1),
    "top=" + (precs[0] && precs[0].score) + " base=" + (pb && pb.score));
  const sc = rp.startComparison;
  check("autopose_plate_reports_start_comparison",
    Boolean(sc && sc.applicable === true && sc.cornerStart && sc.bladeEdgeStart &&
      Number.isFinite(sc.cornerStart.firstLayerPeelMargin) &&
      Number.isFinite(sc.bladeEdgeStart.firstLayerPeelMargin) &&
      sc.bladeEdgeStart.bladeLengthMm >= 10 &&
      (sc.chosenMode === "corner" || sc.chosenMode === "blade_edge")),
    "startComparison=" + JSON.stringify(sc));
  check("autopose_plate_start_comparison_matches_peel_margin_winner",
    Boolean(sc && (
      (sc.bladeEdgeStart.firstLayerPeelMargin > sc.cornerStart.firstLayerPeelMargin && sc.chosenMode === "blade_edge") ||
      (sc.bladeEdgeStart.firstLayerPeelMargin <= sc.cornerStart.firstLayerPeelMargin && sc.chosenMode === "corner")
    )),
    "corner=" + (sc && sc.cornerStart && sc.cornerStart.firstLayerPeelMargin) +
    " blade=" + (sc && sc.bladeEdgeStart && sc.bladeEdgeStart.firstLayerPeelMargin) +
    " chosen=" + (sc && sc.chosenMode));

}

// ---------------------------------------------------------------- 1e. Step 5: hollow cup / suction-cup detection
{
  const { detectSuctionCups } = await import(path.join(webRoot, "engine/cup_detector.js"));
  // Watertight open-top hollow cylinder (R_out=20, R_in=17, H=28, baseT=3, 3 mm walls).
  const rOut = 20, rIn = 17, h = 28, baseT = 3, segs = 32;
  const tris = [];
  const push = (a, b, c) => tris.push(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  for (let i = 0; i < segs; i++) {
    const a0 = (i / segs) * Math.PI * 2;
    const a1 = ((i + 1) / segs) * Math.PI * 2;
    const c0 = Math.cos(a0), s0 = Math.sin(a0), c1 = Math.cos(a1), s1 = Math.sin(a1);
    const o0b = [rOut * c0, rOut * s0, 0], o1b = [rOut * c1, rOut * s1, 0];
    const o0t = [rOut * c0, rOut * s0, h], o1t = [rOut * c1, rOut * s1, h];
    const i0b = [rIn * c0, rIn * s0, baseT], i1b = [rIn * c1, rIn * s1, baseT];
    const i0t = [rIn * c0, rIn * s0, h], i1t = [rIn * c1, rIn * s1, h];
    push(o0b, o1b, o1t); push(o0b, o1t, o0t);
    push(i0b, i1t, i1b); push(i0b, i0t, i1t);
    push([0, 0, 0], o1b, o0b);
    push([0, 0, baseT], i0b, i1b);
    push(o0t, o1t, i1t); push(o0t, i1t, i0t);
  }
  const cupOpenUp = new Float32Array(tris);
  // Flip 180 deg around X so the open mouth points downward (forming a closed-roof suction cup).
  const cupOpenDown = transformPartPositions(cupOpenUp, { rotationDeg: { rx: 180, ry: 0, rz: 0 }, offsetMm: { x: 0, y: 0, z: 6 } });

  const toMeshSimple = (verts) => {
    const triCount = verts.length / 9;
    const triZMin = new Float32Array(triCount), triZMax = new Float32Array(triCount);
    let lx = Infinity, hx = -Infinity, ly = Infinity, hy = -Infinity, lz = Infinity, hz = -Infinity;
    for (let t = 0; t < triCount; t++) {
      const o = t * 9; let mn = Infinity, mx = -Infinity;
      for (let k = 0; k < 3; k++) {
        const x = verts[o + k * 3], y = verts[o + k * 3 + 1], z = verts[o + k * 3 + 2];
        if (x < lx) lx = x; if (x > hx) hx = x;
        if (y < ly) ly = y; if (y > hy) hy = y;
        if (z < lz) lz = z; if (z > hz) hz = z;
        if (z < mn) mn = z; if (z > mx) mx = z;
      }
      triZMin[t] = mn; triZMax[t] = mx;
    }
    return { triCount, verts, triZMin, triZMax, bounds: { longMin: lx, longMax: hx, shortMin: ly, shortMax: hy, zMin: lz, zMax: hz } };
  };

  const cDown = detectSuctionCups(toMeshSimple(cupOpenDown));
  const cUp = detectSuctionCups(toMeshSimple(cupOpenUp));
  const cTilt = detectSuctionCups(toMeshSimple(transformPartPositions(cupOpenUp, { rotationDeg: { rx: 45, ry: 0, rz: 0 }, offsetMm: { x: 0, y: 0, z: 6 } })));
  check("cup_detector_open_down_flags_suction_cup",
    cDown.cupCount >= 1 && cDown.maxCupVolumeMm3 > 15000 && cDown.maxCupAreaMm2 > 500,
    "openDown=" + JSON.stringify(cDown));
  check("cup_detector_open_up_and_tilted_zero_cups",
    cUp.cupCount === 0 && cTilt.cupCount === 0,
    "openUp=" + cUp.cupCount + " tilted=" + cTilt.cupCount);

  const rc = searchAutoPose({ positions: cupOpenDown }, {});
  const cb = rc.baseline;
  const crecs = rc.recommendations || [];
  check("autopose_cup_down_baseline_reports_cup",
    Boolean(cb && cb.cupCount >= 1 && cb.maxCupVolumeMm3 > 0 && cb.maxCupAreaMm2 > 0),
    "baseline cupCount=" + (cb && cb.cupCount) + " maxVol=" + (cb && cb.maxCupVolumeMm3) + " maxArea=" + (cb && cb.maxCupAreaMm2));
  check("autopose_cup_draining_pose_wins",
    Boolean(crecs[0] && crecs[0].cupCount === 0 && crecs[0].score > cb.score),
    "top=" + JSON.stringify(crecs[0] && { rot: crecs[0].rotationDeg, cupCount: crecs[0].cupCount, score: crecs[0].score }) +
    " base=" + JSON.stringify({ cupCount: cb && cb.cupCount, score: cb && cb.score }));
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
