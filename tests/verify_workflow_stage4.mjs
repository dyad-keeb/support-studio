// verify_workflow_stage4.mjs - Stage 4 workflow balance: native 3MF export (separate Part and
// Supports objects, multi-part plates, exact plate coordinates) and the print-readiness summary.
// Pure-JS Node test plus Python zipfile / XML and prusa-slicer checks. Target < 15 s.

import { readFileSync, writeFileSync, mkdirSync } from "node:fs";
import { execFileSync, spawnSync } from "node:child_process";
import { fileURLToPath } from "node:url";
import path from "node:path";

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, "..");
const outDir = "/workspace/stage4";
mkdirSync(outDir, { recursive: true });
const t0 = Date.now();

const { generateSupports } = await import(path.join(webRoot, "engine/support_generator.js"));
const { runPeelJob } = await import(path.join(webRoot, "peel_worker.js"));
const ex = await import(path.join(webRoot, "engine/threemf_exporter.js"));
const { build3MF, dedupeMeshPositions, buildReadinessSummary, singlePartObjects, meshVolumeMm3 } = ex;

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

function bounds(pos) {
  const b = [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity];
  for (let i = 0; i + 2 < pos.length; i += 3) {
    for (let k = 0; k < 3; k++) { if (pos[i + k] < b[k]) b[k] = pos[i + k]; if (pos[i + k] > b[k + 3]) b[k + 3] = pos[i + k]; }
  }
  return b;
}
const shift = (pos, dx, dy) => { const o = pos.slice(); for (let i = 0; i < o.length; i += 3) { o[i] += dx; o[i + 1] += dy; } return o; };
const near = (a, b, tol = 2e-3) => Math.abs(a - b) <= tol;

const G = "/workspace/pose_research/tournament/gauntlet_v2/posed/";
const latch = parseSTL(readFileSync(G + "r3_latch_posed.stl"));
const horse = parseSTL(readFileSync(G + "r1_horse_posed.stl"));
const summary = {};

// ---------------------------------------------------------------- 1. Single supported part
const sup = generateSupports({ positions: latch }, {});
const single = build3MF(singlePartObjects({ partPositions: latch, supportPositions: sup.positions }), { title: "r3_latch" });
const singlePath = path.join(outDir, "stage4_r3_latch.3mf");
writeFileSync(singlePath, single.bytes);
const st = single.stats;
check("single_two_separate_objects", st.objectCount === 2 && st.objects[0].name === "Part" && st.objects[1].name === "Supports",
  st.objects.map((o) => o.name + " " + o.triangles + " tris").join(", "));
check("single_triangle_counts_preserved", st.objects[0].triangles === latch.length / 9 && st.objects[1].triangles === sup.positions.length / 9,
  "part " + st.objects[0].triangles + "/" + latch.length / 9 + ", supports " + st.objects[1].triangles + "/" + sup.positions.length / 9);
const lb = bounds(latch), sb = bounds(sup.positions);
const allB = [Math.min(lb[0], sb[0]), Math.min(lb[1], sb[1]), Math.min(lb[2], sb[2]), Math.max(lb[3], sb[3]), Math.max(lb[4], sb[4]), Math.max(lb[5], sb[5])];
const bb = st.boundsMm;
check("single_bounds_match_plate_frame", near(bb.minX, allB[0]) && near(bb.minY, allB[1]) && near(bb.minZ, allB[2]) && near(bb.maxX, allB[3]) && near(bb.maxY, allB[4]) && near(bb.maxZ, allB[5]),
  "x " + bb.minX.toFixed(2) + ".." + bb.maxX.toFixed(2) + ", y " + bb.minY.toFixed(2) + ".." + bb.maxY.toFixed(2));
check("dedupe_merges_vertices", st.dedupeRatio > 3 && st.totalVertices < st.sourceVertexCount / 3,
  st.sourceVertexCount + " soup vertices -> " + st.totalVertices + " indexed (" + st.dedupeRatio + "x)");
summary.single = { bytes: st.byteLength, objects: st.objectCount, vertices: st.totalVertices, sourceVertices: st.sourceVertexCount, dedupeRatio: st.dedupeRatio, triangles: st.totalTriangles };

// Dimpled part geometry is used when provided.
const dimpled = latch.slice();
const withDimple = singlePartObjects({ partPositions: latch, dimpledPartPositions: dimpled, supportPositions: sup.positions });
check("dimpled_part_preferred", withDimple[0].positions === dimpled && withDimple.length === 2);

// Dedupe helper on a cube: 12 triangles, 36 soup vertices -> 8 unique.
const cubeF = [[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]];
const cv = [[0, 0, 0], [10, 0, 0], [10, 10, 0], [0, 10, 0], [0, 0, 10], [10, 0, 10], [10, 10, 10], [0, 10, 10]];
const cube = new Float32Array(cubeF.length * 9);
cubeF.forEach(([a, b, c], i) => { cube.set(cv[a], i * 9); cube.set(cv[b], i * 9 + 3); cube.set(cv[c], i * 9 + 6); });
const dd = dedupeMeshPositions(cube);
check("dedupe_cube_8_vertices", dd.vertexCount === 8 && dd.triangleCount === 12 && dd.sourceVertexCount === 36, dd.vertexCount + " vertices");
check("cube_volume_1000mm3", Math.abs(meshVolumeMm3(cube) - 1000) < 1e-3, meshVolumeMm3(cube).toFixed(3));

// ---------------------------------------------------------------- 2. Multi-part plate
const horseSup = generateSupports({ positions: horse }, {});
const plateObjs = [
  { name: "r3_latch", role: "part", positions: latch },
  { name: "Supports", role: "support", positions: sup.positions },
  { name: "r1_horse", role: "part", positions: shift(horse, 60, 0) },
  { name: "Supports 2", role: "support", positions: shift(horseSup.positions, 60, 0) },
];
const plate = build3MF(plateObjs);
const platePath = path.join(outDir, "stage4_plate.3mf");
writeFileSync(platePath, plate.bytes);
const pst = plate.stats;
check("plate_four_separate_objects", pst.objectCount === 4 && pst.objects.map((o) => o.name).join("|") === "r3_latch|Supports|r1_horse|Supports 2",
  pst.objects.map((o) => o.name).join(", "));
const expectTris = [latch, sup.positions, horse, horseSup.positions].map((p) => p.length / 9);
check("plate_triangle_counts_preserved", pst.objects.every((o, i) => o.triangles === expectTris[i]), pst.objects.map((o) => o.triangles).join(", "));
const hb = bounds(shift(horse, 60, 0)), hsb = bounds(shift(horseSup.positions, 60, 0));
const plateMaxX = Math.max(allB[3], hb[3], hsb[3]);
check("plate_world_offset_baked_in", near(pst.boundsMm.maxX, plateMaxX), "maxX " + pst.boundsMm.maxX.toFixed(2) + " vs " + plateMaxX.toFixed(2));
summary.plate = { bytes: pst.byteLength, objects: pst.objectCount, vertices: pst.totalVertices, triangles: pst.totalTriangles };

// ---------------------------------------------------------------- 3. ZIP + XML + prusa-slicer
const py = `
import sys, zipfile, json, struct, zlib
import xml.etree.ElementTree as ET
out = {}
for p in sys.argv[1:]:
    z = zipfile.ZipFile(p)
    bad = z.testzip()
    names = z.namelist()
    raw = open(p, "rb").read()
    # Independent CRC check of every local header against its data.
    crc_ok = True
    for info in z.infolist():
        data = z.read(info.filename)
        if (zlib.crc32(data) & 0xffffffff) != info.CRC: crc_ok = False
    eocd = raw.rfind(b"PK\\x05\\x06")
    cd_off = struct.unpack("<I", raw[eocd + 16:eocd + 20])[0]
    cd_ok = raw[cd_off:cd_off + 4] == b"PK\\x01\\x02"
    ct = ET.fromstring(z.read("[Content_Types].xml"))
    rels = ET.fromstring(z.read("_rels/.rels"))
    rel_targets = [r.get("Target") for r in rels]
    m = ET.fromstring(z.read("3D/3dmodel.model"))
    ns = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}
    objs = []
    idx_ok = True
    rng = [1e9, 1e9, 1e9, -1e9, -1e9, -1e9]
    for o in m.findall("m:resources/m:object", ns):
        vs = o.findall("m:mesh/m:vertices/m:vertex", ns)
        ts = o.findall("m:mesh/m:triangles/m:triangle", ns)
        for v in vs:
            for k, a in enumerate("xyz"):
                f = float(v.get(a)); rng[k] = min(rng[k], f); rng[k + 3] = max(rng[k + 3], f)
        for t in ts:
            for a in ("v1", "v2", "v3"):
                i = int(t.get(a))
                if i < 0 or i >= len(vs): idx_ok = False
        objs.append({"name": o.get("name"), "type": o.get("type"), "vertices": len(vs), "triangles": len(ts)})
    items = [it.get("objectid") for it in m.findall("m:build/m:item", ns)]
    app = [md.text for md in m.findall("m:metadata", ns) if md.get("name") == "Application"]
    out[p] = {"testzip": bad, "names": names, "crc_ok": crc_ok, "cd_ok": cd_ok, "unit": m.get("unit"), "rels": rel_targets,
              "objects": objs, "items": items, "app": app, "idx_ok": idx_ok, "bounds": rng}
print(json.dumps(out))
`;
const pyRes = JSON.parse(execFileSync("python3", ["-c", py, singlePath, platePath], { encoding: "utf8" }));
for (const [p, label, expectNames] of [[singlePath, "single", ["Part", "Supports"]], [platePath, "plate", ["r3_latch", "Supports", "r1_horse", "Supports 2"]]]) {
  const r = pyRes[p];
  check(label + "_zip_valid_python_zipfile", r.testzip === null && r.crc_ok && r.cd_ok && r.names.join("|") === "[Content_Types].xml|_rels/.rels|3D/3dmodel.model",
    r.names.join(", "));
  check(label + "_rels_and_units", r.rels.includes("/3D/3dmodel.model") && r.unit === "millimeter" && r.app[0] === "Support Studio",
    "unit " + r.unit + ", app " + r.app[0]);
  check(label + "_objects_named_and_built", r.objects.map((o) => o.name).join("|") === expectNames.join("|") && r.objects.every((o) => o.type === "model")
    && r.items.join(",") === expectNames.map((_, i) => i + 1).join(",") && r.idx_ok, r.objects.map((o) => o.name).join(", ") + "; items " + r.items.join(","));
}
const pb = pyRes[platePath].bounds;
check("plate_xml_coordinates_exact", near(pb[0], Math.min(allB[0], hb[0], hsb[0])) && near(pb[3], plateMaxX), "x " + pb[0].toFixed(2) + ".." + pb[3].toFixed(2));

const hasPrusa = spawnSync("which", ["prusa-slicer"]).status === 0;
if (hasPrusa) {
  for (const [p, label, tris] of [[singlePath, "single", st.totalTriangles], [platePath, "plate", pst.totalTriangles]]) {
    const info = spawnSync("prusa-slicer", ["--info", p], { encoding: "utf8" });
    const text = (info.stdout || "") + (info.stderr || "");
    const facets = [...text.matchAll(/number_of_facets\s*=\s*(\d+)/g)].map((m) => Number(m[1]));
    const manifolds = [...text.matchAll(/manifold\s*=\s*(\w+)/g)].map((m) => m[1]);
    const errs = /error/i.test(text);
    check(label + "_prusa_slicer_info", info.status === 0 && !errs && facets.length === (label === "single" ? 2 : 4) && facets.reduce((a, b) => a + b, 0) === tris,
      "exit " + info.status + ", objects " + facets.length + ", facets " + facets.join("+") + ", manifold " + manifolds.join("/"));
    const rt = path.join(outDir, "stage4_" + label + "_rt.stl");
    const conv = spawnSync("prusa-slicer", ["--export-stl", p, "--output", rt], { encoding: "utf8" });
    let ok = false, detail = "export failed";
    if (conv.status === 0) {
      const rp = parseSTL(readFileSync(rt));
      const rb = bounds(rp);
      const want = label === "single" ? allB : [pb[0], pb[1], pb[2], pb[3], pb[4], pb[5]];
      // PrusaSlicer drops each object onto the bed on STL export, so Z is compared by extent only.
      const xyOk = [0, 1, 3, 4].every((i) => near(rb[i], want[i], 5e-3));
      const zSpanOk = near(rb[5] - rb[2], want[5] - want[2], 5e-3) || rb[5] <= want[5] + 5e-3;
      ok = rp.length / 9 === tris && xyOk && zSpanOk;
      detail = "tris " + rp.length / 9 + "/" + tris + ", bounds " + rb.map((v) => v.toFixed(2)).join(",");
    }
    check(label + "_prusa_roundtrip_stl_xy_coordinates", ok, detail);
  }
} else {
  console.log("SKIP prusa-slicer not installed");
}

// ---------------------------------------------------------------- 4. Readiness summary
const peel = runPeelJob({ part: latch, supports: sup.positions, plan: sup });
const stiff = sup.stiffnessReport || sup.stiffnessRefinement || sup.stats;
const lcd = { minX: 0, maxX: 218.88, minY: 0, maxY: 122.88 };
const rs = buildReadinessSummary({ partPositions: latch, supportPositions: sup.positions, peelResult: peel, stiffnessReport: stiff, plateBounds: lcd });
const pv = meshVolumeMm3(latch) / 1000, sv = meshVolumeMm3(sup.positions) / 1000;
check("readiness_volumes", Math.abs(rs.partVolumeCm3 - pv) < 1e-3 && Math.abs(rs.supportVolumeCm3 - sv) < 1e-3 && Math.abs(rs.totalVolumeCm3 - pv - sv) < 1e-3,
  "part " + rs.partVolumeCm3 + " cm3, supports " + rs.supportVolumeCm3 + " cm3");
check("readiness_peel_margin", rs.minPeelMargin !== null && Math.abs(rs.minPeelMargin - peel.minMargin) < 1e-3 && rs.peelVerdict === String(peel.verdict).toUpperCase(),
  rs.minPeelMargin + "x " + rs.peelVerdict);
const jumpExpect = Array.isArray(stiff?.partDiscontinuities) ? stiff.partDiscontinuities.length : (stiff?.partDiscontinuityCount ?? 0);
check("readiness_stiffness_jumps", rs.stiffnessJumpCount === jumpExpect, rs.stiffnessJumpCount + " jumps");
check("readiness_fits_plate", rs.fitsPlate === true && rs.clearanceIssues.length === 0, rs.line);
const moved = buildReadinessSummary({ partPositions: shift(latch, 120, 0), supportPositions: shift(sup.positions, 120, 0), peelResult: peel, stiffnessReport: stiff, plateBounds: lcd });
check("readiness_flags_out_of_bounds", moved.fitsPlate === false && moved.clearanceIssues.some((s) => /right/.test(s)) && /Exceeds plate/.test(moved.line),
  moved.clearanceIssues.join("; "));
const plateSum = buildReadinessSummary({ objects: plateObjs, peelResult: null, stiffnessReport: stiff, plateBounds: lcd });
check("readiness_multi_object_plate", plateSum.fitsPlate && plateSum.peelVerdict === "Not run" && plateSum.partVolumeCm3 > rs.partVolumeCm3, plateSum.line);
const plateOut = buildReadinessSummary({ objects: plateObjs.map((o) => ({ ...o, positions: shift(o.positions, 0, 70) })), plateBounds: lcd });
check("readiness_multi_object_out_of_bounds", !plateOut.fitsPlate, plateOut.clearanceIssues.join("; "));
summary.readiness = rs;
summary.readinessOutOfBounds = moved;
summary.readinessPlate = plateSum;

// ---------------------------------------------------------------- 5. Syntax + ASCII
const files = ["engine/threemf_exporter.js", "support_ui.js", "plate_ui.js", "app.js", "index.html", "tests/verify_workflow_stage4.mjs"];
for (const f of files) {
  if (f.endsWith(".js")) {
    const c = spawnSync(process.execPath, ["--check", path.join(webRoot, f)], { encoding: "utf8" });
    check("node_check_" + f, c.status === 0, (c.stderr || "").trim().split("\n")[0]);
  }
  const buf = readFileSync(path.join(webRoot, f));
  let nonAscii = 0;
  for (const b of buf) if (b > 127) nonAscii++;
  check("ascii_" + f, nonAscii === 0, nonAscii + " non-ASCII bytes");
}
const ui = readFileSync(path.join(webRoot, "support_ui.js"), "utf8");
const pu = readFileSync(path.join(webRoot, "plate_ui.js"), "utf8");
const html = readFileSync(path.join(webRoot, "index.html"), "utf8");
check("ui_export_3mf_buttons", ui.includes('data-act="export3mf"') && pu.includes('data-act="export3mf"') && html.includes('id="export3mfBtn"'));
check("ui_readiness_readout", ui.includes('data-el="ready"') && html.includes('id="exportReady"'));
const readme = readFileSync(path.join(webRoot, "README.md"));
const md5 = execFileSync("md5sum", [path.join(webRoot, "README.md")], { encoding: "utf8" }).split(" ")[0];
void readme;
check("readme_untouched", md5 === "28a3433f36d2cd7d6207d8c30f74426c", md5);

const secs = ((Date.now() - t0) / 1000).toFixed(2);
console.log("SUMMARY " + JSON.stringify(summary));
console.log((fail ? "FAIL" : "PASS") + " " + pass + "/" + (pass + fail) + " in " + secs + " s");
process.exit(fail ? 1 : 0);
