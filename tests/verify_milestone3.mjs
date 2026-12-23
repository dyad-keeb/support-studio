// verify_milestone3.mjs - Verification for Milestone 3 (Steps 11-12)
// Pure-JS Node test suite (no browser required).

import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import path from "node:path";

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, "..");

const { generateSupports } = await import(path.join(webRoot, "engine/support_generator.js"));
const { runClearanceGate } = await import(path.join(webRoot, "engine/clearance_gate.js"));
const { segmentsCross2D, isTrunkVertical } = await import(path.join(webRoot, "engine/pillar_bays.js"));
const { transformPartPositions } = await import(path.join(webRoot, "engine/autopose.js"));
const { emitNotchedBladeMesh } = await import(path.join(webRoot, "engine/notched_blade.js"));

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

function makeTiltedBox(cx, cy, zBot, sx, sy, sz, tiltDegX = 28, tiltDegY = 14) {
  const rx = tiltDegX * Math.PI / 180;
  const ry = tiltDegY * Math.PI / 180;
  const cxr = Math.cos(rx), sxr = Math.sin(rx);
  const cyr = Math.cos(ry), syr = Math.sin(ry);
  const raw = [
    [-sx / 2, -sy / 2, -sz / 2], [sx / 2, -sy / 2, -sz / 2],
    [sx / 2, sy / 2, -sz / 2], [-sx / 2, sy / 2, -sz / 2],
    [-sx / 2, -sy / 2, sz / 2], [sx / 2, -sy / 2, sz / 2],
    [sx / 2, sy / 2, sz / 2], [-sx / 2, sy / 2, sz / 2],
  ].map(([x, y, z]) => {
    const y1 = y * cxr - z * sxr;
    const z1 = y * sxr + z * cxr;
    const x2 = x * cyr + z1 * syr;
    const z2 = -x * syr + z1 * cyr;
    return [x2 + cx, y1 + cy, z2];
  });
  const minZ = Math.min(...raw.map((p) => p[2]));
  const v = raw.map(([x, y, z]) => [x, y, z - minZ + zBot]);
  const f = [
    [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7],
    [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5],
    [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7],
  ];
  const out = new Float32Array(f.length * 9);
  f.forEach((tri, i) => tri.forEach((vi, k) => {
    out[i * 9 + k * 3] = v[vi][0];
    out[i * 9 + k * 3 + 1] = v[vi][1];
    out[i * 9 + k * 3 + 2] = v[vi][2];
  }));
  return out;
}

function countBladeCrossBayXY(res) {
  const bf = res.branches.filter((b) => b.kind === "blade_feed" || b.bladeId !== undefined);
  const tb = res.branches.filter((b) => b.kind !== "blade_feed" && b.bladeId === undefined);
  let hits = 0;
  for (const a of bf) {
    for (const b of tb) {
      if (a.bayId !== b.bayId && segmentsCross2D(a, b)) hits++;
    }
  }
  return hits;
}

function edgeManifoldStats(pos) {
  const counts = new Map();
  const q = (v) => Math.round(v * 2000);
  const vKey = (x, y, z) => q(x) + "," + q(y) + "," + q(z);
  const tris = pos.length / 9;
  for (let t = 0; t < tris; t++) {
    const o = t * 9;
    const ks = [
      vKey(pos[o], pos[o + 1], pos[o + 2]),
      vKey(pos[o + 3], pos[o + 4], pos[o + 5]),
      vKey(pos[o + 6], pos[o + 7], pos[o + 8]),
    ];
    for (let e = 0; e < 3; e++) {
      const a = ks[e], b = ks[(e + 1) % 3];
      if (a === b) continue;
      const k = a < b ? a + "|" + b : b + "|" + a;
      counts.set(k, (counts.get(k) || 0) + 1);
    }
  }
  let open = 0, nonManifold = 0;
  for (const c of counts.values()) {
    if (c === 1) open++;
    else if (c > 2) nonManifold++;
  }
  return { open, nonManifold };
}

// ================================================================= Step 11: Continuous notched blades tied into organized backbone pillars
const d45 = parseSTL(readFileSync(path.join(webRoot, "samples/ripple_case_right_D45_part.stl")));
const d45Posed = transformPartPositions(d45, {
  rotationDeg: { rx: 45, ry: 30, rz: 90 },
  offsetMm: { x: -89.04, y: -13.48, z: 6 },
  absoluteZ: true,
});
const tiltedBox = makeTiltedBox(116.5, 71, 8.0, 48, 28, 10, 28, 14);

const d45Res = generateSupports({ positions: d45 }, { bladeMode: "auto" });
const d45PosedRes = generateSupports({ positions: d45Posed }, { bladeMode: "auto" });
const boxRes = generateSupports({ positions: tiltedBox }, { bladeMode: "auto" });

const cases = [
  ["d45", d45, d45Res],
  ["d45_posed_45_30_90", d45Posed, d45PosedRes],
  ["tilted_box", tiltedBox, boxRes],
];

for (const [label, part, res] of cases) {
  const bl = res.bladeLinkage;
  const gate = runClearanceGate({ positions: part, tags: null }, res, {});
  const topo = edgeManifoldStats(res.positions);
  const feedBranches = res.branches.filter((b) => b.kind === "blade_feed" || b.bladeId !== undefined);
  const angles = feedBranches.map((b) => {
    const dxy = Math.hypot(b.x1 - b.x0, b.y1 - b.y0);
    return Math.atan2(b.z1 - b.z0, dxy) * (180 / Math.PI);
  });
  const minAng = angles.length ? Math.min(...angles) : 90;
  const maxAng = angles.length ? Math.max(...angles) : 0;
  const bladeCrossXY = countBladeCrossBayXY(res);
  const bladeTrunks = res.trunks.filter((t) => t.bladeId !== undefined);

  check(
    "step11_" + label + "_blades_linked_no_orphans",
    bl && bl.bladeCount > 0 && bl.anchorsTotal > 0 && bl.unlinkedAnchors === 0 && bl.linkedAnchors === bl.anchorsTotal,
    "blades=" + bl.bladeCount + " anchors=" + bl.linkedAnchors + "/" + bl.anchorsTotal +
      " unlinked=" + bl.unlinkedAnchors + " backboneReused=" + bl.backboneReusedAnchors +
      " dedicated=" + bl.dedicatedOnlyAnchors + " extended=" + bl.extendedPillars +
      " bladeBays=" + bl.bladeBayCount
  );
  check(
    "step11_" + label + "_reuses_organized_backbone_pillars",
    bl.backboneReusedAnchors > 0 && bl.backboneFeedBranches > 0,
    "backboneAnchors=" + bl.backboneReusedAnchors + "/" + bl.anchorsTotal +
      " (" + ((100 * bl.backboneReusedAnchors) / Math.max(1, bl.anchorsTotal)).toFixed(1) + "%)"
  );
  check(
    "step11_" + label + "_blade_pillars_strictly_vertical",
    bladeTrunks.every((t) => t.isVertical && isTrunkVertical(t, 1.0)),
    "bladeTrunks=" + bladeTrunks.length
  );
  check(
    "step11_" + label + "_feed_angles_printable_45_to_80",
    angles.length > 0 && minAng >= 45.0 && maxAng <= 80.5 &&
      res.blades.every((b) => (b.verticalColumnCount || 0) === 0 && (b.shallowFeedCount || 0) === 0),
    "range=[" + minAng.toFixed(1) + ", " + maxAng.toFixed(1) + "] deg"
  );
  check(
    "step11_" + label + "_zero_cross_bay_braces_and_crossings",
    (res.printability.crossBayBraceCount || 0) === 0 &&
      res.bayAudit.crossBayBranchLinks === 0 &&
      res.bayAudit.crossBayXYIntersections === 0 &&
      bladeCrossXY === 0,
    "crossBayBraces=" + (res.printability.crossBayBraceCount || 0) +
      " crossBayTipLinks=" + res.bayAudit.crossBayBranchLinks +
      " crossBayXY=" + res.bayAudit.crossBayXYIntersections +
      " bladeCrossBayXY=" + bladeCrossXY
  );
  let bladeOpen = 0, bladeNonManifold = 0;
  for (const blObj of res.blades) {
    const arr = [];
    const mb = { addTri(ax, ay, az, bx, by, bz, cx, cy, cz) { arr.push(ax, ay, az, bx, by, bz, cx, cy, cz); } };
    emitNotchedBladeMesh(mb, blObj);
    const bt = edgeManifoldStats(new Float32Array(arr));
    bladeOpen += bt.open;
    bladeNonManifold += bt.nonManifold;
  }
  check(
    "step11_" + label + "_watertight_and_printable",
    res.printability.printable === true &&
      gate.metrics.watertight === true &&
      gate.metrics.openBoundaryEdges === 0 &&
      topo.open === 0 &&
      bladeOpen === 0 &&
      bladeNonManifold === 0,
    "printable=" + res.printability.printable +
      " combinedOpen=" + topo.open +
      " bladesOpen=" + bladeOpen +
      " bladesNonManifold=" + bladeNonManifold
  );
}

console.log("\nSUMMARY: " + pass + " PASS, " + fail + " FAIL");
process.exit(fail > 0 ? 1 : 0);
