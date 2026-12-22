// compute_offload.js - Phase 5 IndexedDB job result persistence + optional remote compute offload.
// Zero network calls when remote offload is disabled or URL is blank.
// Automatically falls back to local Web Workers if the remote endpoint is unreachable or errors.

const JOB_DB = "support_studio_jobs";
const JOB_STORE = "jobs";
const CONFIG_KEY = "support_studio_remote_offload_v1";

// ---------------------------------------------------------------- IndexedDB job cache
function openJobDb() {
  return new Promise((resolve, reject) => {
    if (typeof indexedDB === "undefined") return reject(new Error("IndexedDB unavailable"));
    const req = indexedDB.open(JOB_DB, 1);
    req.onupgradeneeded = () => {
      if (!req.result.objectStoreNames.contains(JOB_STORE)) {
        req.result.createObjectStore(JOB_STORE);
      }
    };
    req.onsuccess = () => resolve(req.result);
    req.onerror = () => reject(req.error);
  });
}

export async function saveJobResult(key, result) {
  try {
    const db = await openJobDb();
    return await new Promise((resolve, reject) => {
      const tx = db.transaction(JOB_STORE, "readwrite");
      tx.objectStore(JOB_STORE).put({ savedAt: Date.now(), result }, String(key));
      tx.oncomplete = () => { db.close(); resolve(true); };
      tx.onerror = () => { db.close(); reject(tx.error); };
    });
  } catch {
    return false;
  }
}

export async function loadJobResult(key) {
  try {
    const db = await openJobDb();
    return await new Promise((resolve, reject) => {
      const tx = db.transaction(JOB_STORE, "readonly");
      const req = tx.objectStore(JOB_STORE).get(String(key));
      req.onsuccess = () => { db.close(); resolve(req.result ? req.result.result : null); };
      req.onerror = () => { db.close(); reject(req.error); };
    });
  } catch {
    return null;
  }
}

export async function clearJobResult(key) {
  try {
    const db = await openJobDb();
    return await new Promise((resolve) => {
      const tx = db.transaction(JOB_STORE, "readwrite");
      tx.objectStore(JOB_STORE).delete(String(key));
      tx.oncomplete = () => { db.close(); resolve(true); };
      tx.onerror = () => { db.close(); resolve(false); };
    });
  } catch {
    return false;
  }
}

// ---------------------------------------------------------------- Remote worker config
export function getOffloadConfig() {
  const def = { enabled: false, url: "", token: "" };
  try {
    if (typeof localStorage === "undefined") return def;
    const raw = localStorage.getItem(CONFIG_KEY);
    if (!raw) return def;
    const parsed = JSON.parse(raw);
    return {
      enabled: Boolean(parsed.enabled),
      url: typeof parsed.url === "string" ? parsed.url.trim() : "",
      token: typeof parsed.token === "string" ? parsed.token.trim() : "",
    };
  } catch {
    return def;
  }
}

export function setOffloadConfig(partial = {}) {
  const next = { ...getOffloadConfig(), ...partial };
  next.enabled = Boolean(next.enabled);
  next.url = String(next.url || "").trim().replace(/\/+$/, "");
  next.token = String(next.token || "").trim();
  try {
    if (typeof localStorage !== "undefined") {
      localStorage.setItem(CONFIG_KEY, JSON.stringify(next));
    }
  } catch {
    // ignore storage errors
  }
  return next;
}

function authHeaders(token) {
  const h = { "Content-Type": "application/json" };
  if (token) h.Authorization = "Bearer " + token;
  return h;
}

export async function testRemoteEndpoint(url, token = "", timeoutMs = 4500) {
  const cleanUrl = String(url || "").trim().replace(/\/+$/, "");
  if (!cleanUrl) return { ok: false, status: 0, message: "Enter an endpoint URL first." };
  const ctrl = typeof AbortController !== "undefined" ? new AbortController() : null;
  const timer = ctrl ? setTimeout(() => ctrl.abort(), timeoutMs) : null;
  try {
    const res = await fetch(cleanUrl + "/health", {
      method: "GET",
      headers: token ? { Authorization: "Bearer " + token } : {},
      signal: ctrl ? ctrl.signal : undefined,
    });
    if (timer) clearTimeout(timer);
    if (!res.ok) {
      return { ok: false, status: res.status, message: "Remote worker returned HTTP " + res.status + "." };
    }
    const info = await res.json().catch(() => ({}));
    return { ok: true, status: res.status, message: "Connected to remote worker.", info };
  } catch (e) {
    if (timer) clearTimeout(timer);
    return { ok: false, status: 0, message: "Remote worker unreachable (" + String(e?.message || e) + ")." };
  }
}

/**
 * Convert typed arrays in payload to plain arrays before JSON serialization for remote offload.
 */
function bytesToBase64(u8) {
  let s = "";
  const chunk = 0x8000;
  for (let i = 0; i < u8.length; i += chunk) {
    s += String.fromCharCode.apply(null, u8.subarray(i, i + chunk));
  }
  return btoa(s);
}

function serializePayload(v) {
  if (v instanceof Float32Array) {
    return { __f32b64: bytesToBase64(new Uint8Array(v.buffer, v.byteOffset, v.byteLength)) };
  }
  if (ArrayBuffer.isView(v)) return Array.from(v);
  if (Array.isArray(v)) return v.map(serializePayload);
  if (v && typeof v === "object") {
    const out = {};
    for (const [k, val] of Object.entries(v)) out[k] = serializePayload(val);
    return out;
  }
  return v;
}

/**
 * Run a compute job on the remote worker when enabled and configured,
 * falling back cleanly to localRunner() if disabled, blank, unreachable, or erroring.
 */
export async function runWithOffload(jobType, payload, localRunner, options = {}) {
  const cfg = options.config || getOffloadConfig();
  const timeoutMs = Number(options.timeoutMs ?? 25000);

  if (!cfg.enabled || !cfg.url) {
    const localRes = await localRunner();
    return { ...localRes, source: "local-workers", fallbackReason: null };
  }

  const ctrl = typeof AbortController !== "undefined" ? new AbortController() : null;
  const timer = ctrl ? setTimeout(() => ctrl.abort(), timeoutMs) : null;
  try {
    const res = await fetch(cfg.url.replace(/\/+$/, "") + "/jobs", {
      method: "POST",
      headers: authHeaders(cfg.token),
      body: JSON.stringify({ jobType, payload: serializePayload(payload) }),
      signal: ctrl ? ctrl.signal : undefined,
    });
    if (timer) clearTimeout(timer);
    if (!res.ok) throw new Error("HTTP " + res.status);
    const data = await res.json();
    if (!data || !data.ok) throw new Error(data?.error || "Remote job failed");
    return { ...data.result, source: "remote-worker", fallbackReason: null };
  } catch (e) {
    if (timer) clearTimeout(timer);
    const reason = String(e?.message || e);
    const localRes = await localRunner();
    return { ...localRes, source: "local-workers", fallbackReason: reason };
  }
}
