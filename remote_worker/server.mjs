// remote_worker/server.mjs - Optional zero-dependency Node HTTP worker for Support Studio.
// Reuses the exact same Phase 4/5 ES engine modules: monte_carlo, autopose, plate_layout, topo_opt.
// Start directly: node remote_worker/server.mjs (PORT=8787 WORKER_TOKEN=optional)

import http from "node:http";
import { fileURLToPath } from "node:url";
import { runMonteCarloSim } from "../engine/monte_carlo.js";
import { optimizePlateLayout } from "../engine/plate_layout.js";
import { searchAutoPose } from "../engine/autopose.js";
import { optimizeSupports } from "../engine/topo_optimizer.js";
import { optimizeToTargetConfidence } from "../engine/confidence_optimizer.js";

function toFloat32(v) {
  if (!v) return null;
  if (v instanceof Float32Array) return v;
  if (v && typeof v === "object" && typeof v.__f32b64 === "string") {
    const buf = Buffer.from(v.__f32b64, "base64");
    return new Float32Array(buf.buffer, buf.byteOffset, Math.floor(buf.byteLength / 4));
  }
  return Float32Array.from(v);
}

function toUint8(v) {
  if (!v) return null;
  if (v instanceof Uint8Array) return v;
  return Uint8Array.from(v);
}

function corsHeaders() {
  return {
    "Access-Control-Allow-Origin": "*",
    "Access-Control-Allow-Methods": "GET, POST, OPTIONS",
    "Access-Control-Allow-Headers": "Content-Type, Authorization",
  };
}

function sendJson(res, status, obj) {
  const body = JSON.stringify(obj);
  res.writeHead(status, {
    ...corsHeaders(),
    "Content-Type": "application/json; charset=utf-8",
    "Content-Length": Buffer.byteLength(body),
  });
  res.end(body);
}

function readJsonBody(req, maxBytes = 256 * 1024 * 1024) {
  return new Promise((resolve, reject) => {
    const chunks = [];
    let size = 0;
    req.on("data", (chunk) => {
      size += chunk.length;
      if (size > maxBytes) {
        reject(new Error("Payload too large"));
        req.destroy();
        return;
      }
      chunks.push(chunk);
    });
    req.on("end", () => {
      try {
        const text = Buffer.concat(chunks).toString("utf8");
        resolve(text ? JSON.parse(text) : {});
      } catch (e) {
        reject(new Error("Invalid JSON body: " + e.message));
      }
    });
    req.on("error", reject);
  });
}

async function dispatchJob(jobType, payload = {}) {
  if (jobType === "monte_carlo") {
    const input = {
      ...payload,
      partPositions: toFloat32(payload.partPositions),
      supportPositions: toFloat32(payload.supportPositions),
      neighborPositions: Array.isArray(payload.neighborPositions)
        ? payload.neighborPositions.map(toFloat32).filter(Boolean)
        : undefined,
      source: "remote-worker",
    };
    return runMonteCarloSim(input);
  }

  if (jobType === "plate_layout") {
    const parts = (payload.parts || []).map((p) => ({
      ...p,
      positions: toFloat32(p.positions),
    }));
    return optimizePlateLayout(parts, payload.vatConfig, payload.calibration, payload.options || {});
  }

  if (jobType === "autopose") {
    return searchAutoPose(
      { positions: toFloat32(payload.positions), faceTags: toUint8(payload.tags) },
      payload.options || {}
    );
  }

  if (jobType === "topo_opt") {
    const res = optimizeSupports(
      { positions: toFloat32(payload.positions), faceTags: toUint8(payload.tags) },
      payload.options || {}
    );
    return {
      ...res,
      positions: res.positions ? Array.from(res.positions) : [],
    };
  }

  if (jobType === "confidence_opt") {
    const res = await optimizeToTargetConfidence({
      ...payload,
      basePositions: toFloat32(payload.basePositions),
      worldPositions: toFloat32(payload.worldPositions),
      faceTags: toUint8(payload.faceTags),
      source: "remote-worker",
    });
    return {
      ...res,
      winningSupports: res.winningSupports
        ? { ...res.winningSupports, positions: res.winningSupports.positions ? Array.from(res.winningSupports.positions) : [] }
        : null,
    };
  }

  throw new Error("Unsupported jobType: " + jobType);
}

export function createRemoteWorkerServer(options = {}) {
  const token = options.token !== undefined ? String(options.token) : String(process.env.WORKER_TOKEN || "");

  const srv = http.createServer(async (req, res) => {
    const url = new URL(req.url || "/", "http://127.0.0.1");

    if (req.method === "OPTIONS") {
      res.writeHead(204, corsHeaders());
      res.end();
      return;
    }

    if (token) {
      const auth = String(req.headers.authorization || "");
      if (auth !== "Bearer " + token) {
        sendJson(res, 401, { ok: false, error: "Unauthorized" });
        return;
      }
    }

    if (req.method === "GET" && url.pathname === "/health") {
      sendJson(res, 200, {
        ok: true,
        service: "support-studio-remote-worker",
        jobs: ["monte_carlo", "autopose", "plate_layout", "topo_opt", "confidence_opt"],
      });
      return;
    }

    if (req.method === "POST" && url.pathname === "/jobs") {
      try {
        const body = await readJsonBody(req);
        const result = await dispatchJob(body.jobType, body.payload || {});
        sendJson(res, 200, { ok: true, result });
      } catch (e) {
        sendJson(res, 400, { ok: false, error: String(e?.message || e) });
      }
      return;
    }

    sendJson(res, 404, { ok: false, error: "Not found" });
  });
  srv.keepAliveTimeout = 60000;
  srv.headersTimeout = 65000;
  srv.requestTimeout = 0;
  return srv;
}

const isMain = process.argv[1] && fileURLToPath(import.meta.url) === process.argv[1];
if (isMain) {
  const port = Number(process.env.PORT || 8787);
  const host = process.env.HOST || "127.0.0.1";
  const server = createRemoteWorkerServer();
  server.listen(port, host, () => {
    console.log("Support Studio remote worker listening on http://" + host + ":" + port);
  });
}
