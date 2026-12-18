import express from 'express';
import { createServer as createViteServer } from 'vite';
import { spawn, execFile, type ChildProcess } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import { promisify } from 'node:util';
import {
  LiveSyncStore,
  isSafeLivePartId,
  type LiveCoupledSimProgress,
  type PushLiveSnapshotPayload,
} from './src/server/live_sync_store.ts';
import {
  buildUniqueTempStlPath,
  resolveConfinedStaticFile,
  resolveRustMcpPort,
  resolveServerHost,
} from './src/server/server_security.ts';
import type { LiveSyncApiResponse } from './src/cad/live_sync_adapter.ts';

const execFileAsync = promisify(execFile);

const PORT = Number(process.env.PORT) || 3000;
const HOST = resolveServerHost(process.env);
const RUST_MCP_PORT = resolveRustMcpPort(process.env.RUST_MCP_PORT);
const RUST_MCP_URL = `http://127.0.0.1:${RUST_MCP_PORT}/message`;
const IS_WINDOWS = process.platform === 'win32';
const RUST_BINARY_NAME = IS_WINDOWS ? 'mcp-cad-server.exe' : 'mcp-cad-server';
const WORKSPACE_ROOT = process.cwd();
const EXPLICIT_CARGO_TARGET_DIR = process.env.CARGO_TARGET_DIR?.trim() || '';
const CARGO_TARGET_DIR = EXPLICIT_CARGO_TARGET_DIR || (IS_WINDOWS ? path.join(WORKSPACE_ROOT, 'target') : '/tmp/mcp-cad-target');
const WORKSPACE_TARGET_DIR = path.join(WORKSPACE_ROOT, 'target');
const CARGO_BIN =
  process.env.CARGO_BIN ||
  (IS_WINDOWS
    ? path.join(process.env.USERPROFILE || '', '.cargo', 'bin', 'cargo.exe')
    : '/root/.cargo/bin/cargo');

function resolveRustBinaryPath(): string {
  const candidates: string[] = [];
  if (EXPLICIT_CARGO_TARGET_DIR) {
    candidates.push(
      path.join(EXPLICIT_CARGO_TARGET_DIR, 'release', RUST_BINARY_NAME),
      path.join(EXPLICIT_CARGO_TARGET_DIR, 'debug', RUST_BINARY_NAME)
    );
  }
  candidates.push(
    path.join(WORKSPACE_TARGET_DIR, 'release', RUST_BINARY_NAME),
    path.join(WORKSPACE_TARGET_DIR, 'x86_64-pc-windows-gnu', 'release', RUST_BINARY_NAME),
    path.join(WORKSPACE_TARGET_DIR, 'debug', RUST_BINARY_NAME)
  );
  if (!IS_WINDOWS && !EXPLICIT_CARGO_TARGET_DIR) {
    candidates.push(
      path.join(CARGO_TARGET_DIR, 'release', RUST_BINARY_NAME),
      path.join(CARGO_TARGET_DIR, 'debug', RUST_BINARY_NAME)
    );
  }
  for (const candidate of candidates) {
    if (fs.existsSync(candidate)) {
      return candidate;
    }
  }
  return candidates[0];
}

let rustProcess: ChildProcess | null = null;
let rustReady = false;
let rustLogs: string[] = [];
let bootPromise: Promise<boolean> | null = null;

function pushLog(line: string) {
  const trimmed = line.trim();
  if (!trimmed) return;
  rustLogs.push(`[${new Date().toISOString().slice(11, 19)}] ${trimmed}`);
  if (rustLogs.length > 150) {
    rustLogs = rustLogs.slice(-150);
  }
}

async function isRustServerHealthy(): Promise<boolean> {
  try {
    const controller = new AbortController();
    const timeout = setTimeout(() => controller.abort(), 2500);
    const res = await fetch(RUST_MCP_URL, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ jsonrpc: '2.0', id: 1, method: 'ping' }),
      signal: controller.signal,
    });
    clearTimeout(timeout);
    if (res.ok) {
      rustReady = true;
    }
    return res.ok;
  } catch {
    return false;
  }
}

async function ensureRustMcpServer(): Promise<boolean> {
  if (rustReady && rustProcess && !rustProcess.killed && rustProcess.exitCode === null) {
    return true;
  }

  if (await isRustServerHealthy()) {
    return true;
  }

  if (bootPromise) {
    return bootPromise;
  }

  bootPromise = (async () => {
    try {
      let binPath = resolveRustBinaryPath();
      if (!fs.existsSync(binPath)) {
        if (!fs.existsSync(CARGO_BIN)) {
          pushLog(`Rust toolchain not yet installed at ${CARGO_BIN}`);
          return false;
        }
        pushLog(`Building release mcp-cad-server into ${CARGO_TARGET_DIR}...`);
        try {
          await execFileAsync(CARGO_BIN, ['build', '--release', '--bin', 'mcp-cad-server'], {
            cwd: WORKSPACE_ROOT,
            env: {
              ...process.env,
              CARGO_TARGET_DIR,
              XDG_RUNTIME_DIR: '/tmp',
              PATH: `/root/.cargo/bin:${process.env.PATH || ''}`,
            },
          });
          binPath = resolveRustBinaryPath();
        } catch (err) {
          pushLog(`Cargo release build failed: ${String(err)}`);
          return false;
        }
      }

      if (!rustProcess || rustProcess.killed || rustProcess.exitCode !== null) {
        rustReady = false;
        pushLog(`Starting ${binPath} --mode sse --port ${RUST_MCP_PORT}`);
        const spawnEnv: NodeJS.ProcessEnv = {
          ...process.env,
          RUST_LOG: 'info',
        };
        if (EXPLICIT_CARGO_TARGET_DIR || !IS_WINDOWS) {
          spawnEnv.CARGO_TARGET_DIR = CARGO_TARGET_DIR;
        }
        if (!IS_WINDOWS) {
          spawnEnv.XDG_RUNTIME_DIR = '/tmp';
        }
        rustProcess = spawn(binPath, ['--mode', 'sse', '--port', String(RUST_MCP_PORT)], {
          cwd: WORKSPACE_ROOT,
          env: spawnEnv,
          stdio: ['ignore', 'pipe', 'pipe'],
          windowsHide: true,
        });

        rustProcess.stdout?.on('data', (chunk: Buffer) => pushLog(chunk.toString()));
        rustProcess.stderr?.on('data', (chunk: Buffer) => pushLog(chunk.toString()));
        rustProcess.on('exit', (code) => {
          pushLog(`mcp-cad-server exited with code ${code}`);
          rustProcess = null;
          rustReady = false;
        });
      }

      for (let i = 0; i < 80; i++) {
        if (await isRustServerHealthy()) {
          rustReady = true;
          return true;
        }
        await new Promise((r) => setTimeout(r, 200));
      }

      return isRustServerHealthy();
    } finally {
      bootPromise = null;
    }
  })();

  return bootPromise;
}

async function callRustMcp(
  method: string,
  params?: Record<string, unknown>,
  id: number | string = Date.now()
) {
  const healthy = await ensureRustMcpServer();
  if (!healthy) {
    throw new Error(`Rust mcp-cad-server is not responding on port ${RUST_MCP_PORT}`);
  }
  const response = await fetch(RUST_MCP_URL, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({
      jsonrpc: '2.0',
      id,
      method,
      params,
    }),
  });
  return (await response.json()) as Record<string, unknown>;
}

async function startServer() {
  const app = express();
  app.use(express.json({ limit: '128mb' }));

  // 0. Cross-Process Live MCP Sync Store (bridges stdio/sse MCP agents <-> Web CAD Studio)
  const liveSyncStore = new LiveSyncStore({
    workspaceRoot: WORKSPACE_ROOT,
  });
  liveSyncStore.startWatching();

  const liveSseClients = new Set<express.Response>();
  const writeSseEvent = (
    res: express.Response,
    eventName: string,
    payload: unknown
  ) => {
    if (res.writableEnded) return;
    try {
      res.write(`event: ${eventName}\ndata: ${JSON.stringify(payload)}\n\n`);
    } catch {
      liveSseClients.delete(res);
    }
  };

  const broadcastLiveEvent = (eventName: string, payload: unknown) => {
    for (const client of Array.from(liveSseClients)) {
      writeSseEvent(client, eventName, payload);
    }
  };

  liveSyncStore.on('update', (payload: LiveSyncApiResponse) => {
    broadcastLiveEvent('scene_updated', payload);
  });
  liveSyncStore.on('clear', (payload: LiveSyncApiResponse) => {
    broadcastLiveEvent('scene_cleared', payload);
  });
  liveSyncStore.on('coupled_progress', (progress: LiveCoupledSimProgress) => {
    broadcastLiveEvent('coupled_sim_progress', progress);
  });
  liveSyncStore.on('coupled_frames', (payload: unknown) => {
    broadcastLiveEvent('coupled_sim_frames', payload);
  });

  const heartbeatTimer = setInterval(() => {
    if (liveSseClients.size > 0) {
      liveSyncStore.writeStudioHeartbeat(liveSseClients.size);
    }
  }, 5000);
  heartbeatTimer.unref?.();

  // 0a. Query current live MCP agent scene (disk bus -> legacy _mcp_preview_live.stl -> local Rust SSE fallback)
  app.get('/api/live-sync/scene', async (_req, res) => {
    const localScene = liveSyncStore.readCurrentScene();
    if (localScene.active && localScene.snapshot) {
      res.json(localScene);
      return;
    }

    // Optional fallback: if local Rust SSE daemon is running on :8080 and has in-memory parts
    if (await isRustServerHealthy()) {
      try {
        const upstream = await fetch(`http://127.0.0.1:${RUST_MCP_PORT}/api/live/scene`);
        if (upstream.ok) {
          const snapshot = await upstream.json();
          if (snapshot && Array.isArray(snapshot.parts) && snapshot.parts.length > 0) {
            res.json({
              active: true,
              sourceKind: 'rust_http',
              snapshot,
            } satisfies LiveSyncApiResponse);
            return;
          }
        }
      } catch {
        // Ignore upstream errors
      }
    }

    res.json(localScene);
  });

  // 0b. Stream binary STL for a part in the active live MCP agent scene
  app.get('/api/live-sync/stl/:partId', async (req, res) => {
    const { partId } = req.params;
    if (!isSafeLivePartId(partId)) {
      res.status(400).json({ error: 'Invalid part_id format' });
      return;
    }

    const diskStl = liveSyncStore.readPartStlBuffer(partId);
    if (diskStl) {
      res.setHeader('Content-Type', 'application/octet-stream');
      res.setHeader('Cache-Control', 'no-store');
      res.send(diskStl);
      return;
    }

    // Optional fallback to local Rust SSE daemon live STL endpoint
    if (await isRustServerHealthy()) {
      try {
        const upstream = await fetch(
          `http://127.0.0.1:${RUST_MCP_PORT}/api/live/part/${encodeURIComponent(partId)}`
        );
        if (upstream.ok) {
          const buf = Buffer.from(await upstream.arrayBuffer());
          res.setHeader('Content-Type', 'application/octet-stream');
          res.setHeader('Cache-Control', 'no-store');
          res.send(buf);
          return;
        }
      } catch {
        // Ignore upstream errors
      }
    }

    res.status(404).json({ error: `Live STL not found for part '${partId}'` });
  });

  // 0b1. Serve FEA surface mesh & nodal stress/displacement field for a part in the live MCP scene
  app.get('/api/live-sync/fea/:partId', async (req, res) => {
    const { partId } = req.params;
    if (!isSafeLivePartId(partId)) {
      res.status(400).json({ error: 'Invalid part_id format' });
      return;
    }

    const diskFea = liveSyncStore.readPartFeaField(partId);
    if (diskFea) {
      res.setHeader('Cache-Control', 'no-store');
      res.json(diskFea);
      return;
    }

    res.status(404).json({ error: `Live FEA field not found for part '${partId}'` });
  });

  // 0b2. Serve live coupled HHT-α simulation frames exported alongside scene.json
  app.get('/api/live-sync/coupled-sim', (_req, res) => {
    const coupled = liveSyncStore.readCoupledSimJson();
    if (!coupled) {
      res.status(404).json({ error: 'No live coupled simulation payload available' });
      return;
    }
    res.setHeader('Cache-Control', 'no-store');
    res.json(coupled);
  });

  // 0b3. Serve & push live coupled FEM solve progress + incremental frames
  app.get('/api/live-sync/coupled-progress', (_req, res) => {
    const progress = liveSyncStore.readCoupledSimProgress();
    res.setHeader('Cache-Control', 'no-store');
    res.json({ active: Boolean(progress), progress });
  });

  app.post('/api/live-sync/coupled-progress', (req, res) => {
    const body = req.body as
      | { progress?: LiveCoupledSimProgress; coupled_sim_payload?: unknown }
      | undefined;
    if (!body?.progress || typeof body.progress.job_id !== 'string') {
      res.status(400).json({ error: 'Payload must contain progress with job_id' });
      return;
    }
    try {
      const saved = liveSyncStore.pushCoupledSimProgress(
        body.progress,
        body.coupled_sim_payload
      );
      res.json({ ok: true, progress: saved });
    } catch (err) {
      res.status(500).json({ error: String(err) });
    }
  });

  // 0c. Server-Sent Events stream pushing real-time MCP agent scene updates to Web Studio
  app.get('/api/live-sync/events', (req, res) => {
    res.setHeader('Content-Type', 'text/event-stream');
    res.setHeader('Cache-Control', 'no-cache, no-transform');
    res.setHeader('Connection', 'keep-alive');
    res.flushHeaders?.();

    liveSseClients.add(res);
    liveSyncStore.writeStudioHeartbeat(liveSseClients.size);

    const initial = liveSyncStore.readCurrentScene();
    writeSseEvent(res, 'ready', initial);
    const initialProgress = liveSyncStore.readCoupledSimProgress();
    if (initialProgress) {
      writeSseEvent(res, 'coupled_sim_progress', initialProgress);
    }

    const keepalive = setInterval(() => {
      if (!res.writableEnded) {
        res.write(': keepalive\n\n');
      }
    }, 15_000);

    req.on('close', () => {
      clearInterval(keepalive);
      liveSseClients.delete(res);
      liveSyncStore.writeStudioHeartbeat(liveSseClients.size);
    });
  });

  // 0d. Push a live snapshot over HTTP (useful for external bridges, scripts, and E2E verification)
  app.post('/api/live-sync/push', (req, res) => {
    const body = req.body as PushLiveSnapshotPayload | undefined;
    if (!body || !Array.isArray(body.parts)) {
      res.status(400).json({ error: 'Payload must contain a parts array' });
      return;
    }
    try {
      const snapshot = liveSyncStore.pushSnapshot(body);
      res.json({ ok: true, snapshot });
    } catch (err) {
      res.status(500).json({ error: String(err) });
    }
  });

  // 0e. Clear active live agent snapshot from disk bus
  app.post('/api/live-sync/clear', (req, res) => {
    try {
      liveSyncStore.clearSnapshot(Boolean(req.body?.clearLegacyStl));
      res.json({ ok: true });
    } catch (err) {
      res.status(500).json({ error: String(err) });
    }
  });

  // 0e2. Clear cached coupled-sim frames/progress from disk bus without removing scene geometry
  app.post('/api/live-sync/clear-coupled-sim', (_req, res) => {
    try {
      liveSyncStore.clearCoupledSimCache();
      res.json({ ok: true });
    } catch (err) {
      res.status(500).json({ error: String(err) });
    }
  });

  // 0f. Sync Reference Views (single or multi-view reference photos) for side-by-side CAD frame stitching
  const referencesJsonPath = path.join(WORKSPACE_ROOT, '.mcp_live', 'references.json');
  app.get('/api/live-sync/references', (_req, res) => {
    try {
      if (fs.existsSync(referencesJsonPath)) {
        const raw = fs.readFileSync(referencesJsonPath, 'utf-8');
        res.json({ ok: true, state: JSON.parse(raw) });
        return;
      }
    } catch {
      // Ignore parse errors
    }
    res.json({ ok: true, state: null });
  });

  app.post('/api/live-sync/references', (req, res) => {
    try {
      const dir = path.dirname(referencesJsonPath);
      fs.mkdirSync(dir, { recursive: true });
      fs.writeFileSync(
        referencesJsonPath,
        JSON.stringify(req.body?.state ?? null),
        'utf-8'
      );
      res.json({ ok: true });
    } catch (err) {
      res.status(500).json({ error: String(err) });
    }
  });

  // 1. Lightweight Studio health check (used by native launcher to detect readiness / existing instance)
  app.get('/api/health', (_req, res) => {
    res.json({
      ok: true,
      service: 'mcp-cad-studio',
      port: PORT,
      rustReady,
    });
  });

  // 1b. Health & Rust Engine Status (non-blocking: never triggers a full cargo build on probe)
  app.get('/api/rust/status', async (_req, res) => {
    const binaryExists = fs.existsSync(resolveRustBinaryPath());
    const healthy = (await isRustServerHealthy()) || (binaryExists && (await ensureRustMcpServer()));
    res.json({
      healthy,
      rustPort: RUST_MCP_PORT,
      binaryExists,
      cargoAvailable: fs.existsSync(CARGO_BIN),
      coupledSimProxy: true,
      logs: rustLogs.slice(-40),
    });
  });

  // 2. Forward JSON-RPC 2.0 requests directly to Rust mcp-cad-server
  app.post('/api/mcp', async (req, res) => {
    try {
      const healthy = await ensureRustMcpServer();
      if (!healthy) {
        res.status(503).json({
          jsonrpc: '2.0',
          id: req.body?.id ?? null,
          error: { code: -32000, message: 'Rust mcp-cad-server is unavailable' },
        });
        return;
      }

      const upstream = await fetch(RUST_MCP_URL, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(req.body),
      });
      const json = await upstream.json();
      res.status(upstream.status).json(json);
    } catch (err) {
      res.status(500).json({
        jsonrpc: '2.0',
        id: req.body?.id ?? null,
        error: { code: -32603, message: String(err) },
      });
    }
  });

  // 2b. Coupled Implicit HHT-α Dynamic FEM Simulation Proxy (/api/coupled-sim/*)
  // & Thin Web Studio HTTP/Binary/SSE API Proxy (/api/state, /api/events, /api/parts/*, /api/physics/*)
  // All upstream requests strictly target the local hardcoded Rust daemon on 127.0.0.1:RUST_MCP_PORT.
  const RUST_API_BASE = `http://127.0.0.1:${RUST_MCP_PORT}`;
  const RUST_COUPLED_BASE = `${RUST_API_BASE}/api/coupled-sim`;
  const SAFE_ID_RE = /^[a-zA-Z0-9][a-zA-Z0-9._-]{0,127}$/;
  const isSafeId = (val: string): boolean => SAFE_ID_RE.test(val) && !val.includes('..');
  const SAFE_FRAME_RE = /^\d{1,6}$/;
  const ALLOWED_UNITS = new Set(['m', 'mm']);

  const buildAllowlistedFrameQuery = (query: Record<string, unknown>): string => {
    const sp = new URLSearchParams();
    if (typeof query.part_id === 'string' && isSafeId(query.part_id)) {
      sp.set('part_id', query.part_id);
    }
    if (query.include_mesh_fields === 'true' || query.include_mesh_fields === 'false') {
      sp.set('include_mesh_fields', query.include_mesh_fields);
    }
    if (
      query.include_fragment_meshes === 'true' ||
      query.include_fragment_meshes === 'false'
    ) {
      sp.set('include_fragment_meshes', query.include_fragment_meshes);
    }
    if (typeof query.length_unit === 'string' && ALLOWED_UNITS.has(query.length_unit)) {
      sp.set('length_unit', query.length_unit);
    }
    const qs = sp.toString();
    return qs ? `?${qs}` : '';
  };

  const forwardRustJson = async (
    upstreamUrl: string,
    method: 'GET' | 'POST',
    body: unknown,
    res: express.Response,
    errorPrefix: string = 'Rust API proxy error'
  ) => {
    try {
      const healthy = await ensureRustMcpServer();
      if (!healthy) {
        res.status(503).json({
          error: `Rust mcp-cad-server is unavailable on port ${RUST_MCP_PORT}`,
        });
        return;
      }
      const upstream = await fetch(upstreamUrl, {
        method,
        headers: method === 'POST' ? { 'Content-Type': 'application/json' } : undefined,
        body: method === 'POST' ? JSON.stringify(body ?? {}) : undefined,
      });
      const text = await upstream.text();
      res.status(upstream.status);
      res.setHeader(
        'Content-Type',
        upstream.headers.get('content-type') || 'application/json'
      );
      res.send(text);
    } catch (err) {
      res.status(502).json({ error: `${errorPrefix}: ${String(err)}` });
    }
  };

  const forwardCoupledJson = async (
    upstreamPath: string,
    method: 'GET' | 'POST',
    body: unknown,
    res: express.Response
  ) => {
    await forwardRustJson(
      `${RUST_COUPLED_BASE}${upstreamPath}`,
      method,
      body,
      res,
      'Rust coupled-sim proxy error'
    );
  };

  const proxyRustSse = async (
    upstreamUrl: string,
    req: express.Request,
    res: express.Response
  ) => {
    const healthy = await ensureRustMcpServer();
    if (!healthy) {
      res.status(503).json({
        error: `Rust mcp-cad-server is unavailable on port ${RUST_MCP_PORT}`,
      });
      return;
    }

    const abortController = new AbortController();
    req.on('close', () => {
      abortController.abort();
    });

    try {
      const upstream = await fetch(upstreamUrl, {
        method: 'GET',
        headers: { Accept: 'text/event-stream' },
        signal: abortController.signal,
      });

      if (!upstream.ok || !upstream.body) {
        res.status(upstream.status || 502).json({
          error: `Upstream SSE error: HTTP ${upstream.status}`,
        });
        return;
      }

      res.setHeader('Content-Type', 'text/event-stream');
      res.setHeader('Cache-Control', 'no-cache, no-transform');
      res.setHeader('Connection', 'keep-alive');
      res.flushHeaders?.();

      const reader = upstream.body.getReader();
      try {
        while (true) {
          const { done, value } = await reader.read();
          if (done) break;
          if (value && value.byteLength > 0) {
            res.write(Buffer.from(value));
          }
        }
      } finally {
        reader.releaseLock();
        if (!res.writableEnded) {
          res.end();
        }
      }
    } catch (err) {
      if (!abortController.signal.aborted && !res.headersSent) {
        res.status(502).json({ error: `SSE proxy error: ${String(err)}` });
      } else if (!res.writableEnded) {
        res.end();
      }
    }
  };

  // 2c. Thin Web Studio Rust API Proxy (/api/state, /api/events, /api/parts/*, /api/physics/*)
  app.get('/api/state', async (_req, res) => {
    await forwardRustJson(`${RUST_API_BASE}/api/state`, 'GET', undefined, res);
  });

  app.get('/api/events', async (req, res) => {
    await proxyRustSse(`${RUST_API_BASE}/api/events`, req, res);
  });

  app.get('/api/parts/:partId/mesh', async (req, res) => {
    const { partId } = req.params;
    if (!isSafeId(partId)) {
      res.status(400).json({ error: 'Invalid part_id format' });
      return;
    }
    try {
      const healthy = await ensureRustMcpServer();
      if (!healthy) {
        res.status(503).json({
          error: `Rust mcp-cad-server is unavailable on port ${RUST_MCP_PORT}`,
        });
        return;
      }
      const upstream = await fetch(
        `${RUST_API_BASE}/api/parts/${encodeURIComponent(partId)}/mesh`
      );
      if (!upstream.ok) {
        const text = await upstream.text();
        res.status(upstream.status);
        res.setHeader(
          'Content-Type',
          upstream.headers.get('content-type') || 'application/json'
        );
        res.send(text);
        return;
      }
      const buf = Buffer.from(await upstream.arrayBuffer());
      res.setHeader('Content-Type', 'application/octet-stream');
      res.setHeader('Cache-Control', 'no-store');
      res.send(buf);
    } catch (err) {
      res.status(502).json({ error: `Rust mesh proxy error: ${String(err)}` });
    }
  });

  app.get('/api/parts/:partId/fea-field', async (req, res) => {
    const { partId } = req.params;
    if (!isSafeId(partId)) {
      res.status(400).json({ error: 'Invalid part_id format' });
      return;
    }
    await forwardRustJson(
      `${RUST_API_BASE}/api/parts/${encodeURIComponent(partId)}/fea-field`,
      'GET',
      undefined,
      res
    );
  });

  app.post('/api/physics/step', async (req, res) => {
    await forwardRustJson(`${RUST_API_BASE}/api/physics/step`, 'POST', req.body, res);
  });

  app.get('/api/physics/trajectory', async (_req, res) => {
    await forwardRustJson(`${RUST_API_BASE}/api/physics/trajectory`, 'GET', undefined, res);
  });

  app.post('/api/live-sync/sync-engine', async (req, res) => {
    await forwardRustJson(
      `${RUST_API_BASE}/api/live-sync/sync-engine`,
      'POST',
      req.body ?? {},
      res
    );
  });

  app.post(
    '/api/parts/import-stl-bytes',
    express.raw({ type: '*/*', limit: '64mb' }),
    async (req, res) => {
      try {
        const sp = new URLSearchParams();
        const q = req.query as Record<string, unknown>;
        if (typeof q.part_id === 'string') {
          if (!isSafeId(q.part_id)) {
            res.status(400).json({ error: 'Invalid part_id format' });
            return;
          }
          sp.set('part_id', q.part_id);
        }
        if (typeof q.name === 'string' && q.name.trim().length > 0 && q.name.length <= 256) {
          sp.set('name', q.name.trim());
        }
        if (
          typeof q.material === 'string' &&
          q.material.trim().length > 0 &&
          q.material.length <= 128
        ) {
          sp.set('material', q.material.trim());
        }
        if (typeof q.stl_unit === 'string') {
          if (!ALLOWED_UNITS.has(q.stl_unit)) {
            res.status(400).json({ error: "Invalid stl_unit (expected 'mm' or 'm')" });
            return;
          }
          sp.set('stl_unit', q.stl_unit);
        }
        if (q.is_fixed === 'true' || q.is_fixed === 'false') {
          sp.set('is_fixed', q.is_fixed);
        }

        const rawBody = Buffer.isBuffer(req.body) ? req.body : Buffer.alloc(0);
        if (rawBody.byteLength === 0) {
          res.status(400).json({ error: 'Empty STL request body' });
          return;
        }

        const healthy = await ensureRustMcpServer();
        if (!healthy) {
          res.status(503).json({
            error: `Rust mcp-cad-server is unavailable on port ${RUST_MCP_PORT}`,
          });
          return;
        }

        const qs = sp.toString();
        const upstream = await fetch(
          `${RUST_API_BASE}/api/parts/import-stl-bytes${qs ? `?${qs}` : ''}`,
          {
            method: 'POST',
            headers: { 'Content-Type': 'application/octet-stream' },
            body: rawBody,
          }
        );
        const text = await upstream.text();
        res.status(upstream.status);
        res.setHeader(
          'Content-Type',
          upstream.headers.get('content-type') || 'application/json'
        );
        res.send(text);
      } catch (err) {
        res.status(502).json({ error: `Rust STL import proxy error: ${String(err)}` });
      }
    }
  );

  app.get('/api/project/export', async (req, res) => {
    const sp = new URLSearchParams();
    if (typeof req.query.project_name === 'string' && req.query.project_name.trim()) {
      sp.set('project_name', req.query.project_name.trim().slice(0, 128));
    }
    if (
      req.query.include_simulation_data === 'true' ||
      req.query.include_simulation_data === 'false'
    ) {
      sp.set('include_simulation_data', req.query.include_simulation_data);
    }
    const qs = sp.toString();
    await forwardRustJson(
      `${RUST_API_BASE}/api/project/export${qs ? `?${qs}` : ''}`,
      'GET',
      undefined,
      res
    );
  });

  app.post('/api/project/import', async (req, res) => {
    await forwardRustJson(`${RUST_API_BASE}/api/project/import`, 'POST', req.body, res);
  });

  app.get('/api/project/session-status', async (_req, res) => {
    await forwardRustJson(
      `${RUST_API_BASE}/api/project/session-status`,
      'GET',
      undefined,
      res
    );
  });

  const studioSessionPath = path.join(
    liveSyncStore.getWorkspaceLiveDir(),
    'studio_workspace.json'
  );

  app.get('/api/studio/session', (_req, res) => {
    try {
      if (!fs.existsSync(studioSessionPath)) {
        res.json({ exists: false, session: null });
        return;
      }
      const raw = fs.readFileSync(studioSessionPath, 'utf8');
      const parsed = JSON.parse(raw) as unknown;
      res.json({ exists: true, session: parsed });
    } catch {
      res.json({ exists: false, session: null });
    }
  });

  app.post('/api/studio/session', (req, res) => {
    try {
      if (!req.body || typeof req.body !== 'object') {
        res.status(400).json({ error: 'Invalid studio session payload' });
        return;
      }
      fs.mkdirSync(path.dirname(studioSessionPath), { recursive: true });
      const tmpPath = `${studioSessionPath}.${process.pid}.${Date.now()}.tmp`;
      fs.writeFileSync(tmpPath, JSON.stringify(req.body), 'utf8');
      fs.renameSync(tmpPath, studioSessionPath);
      res.json({ ok: true });
    } catch (err) {
      res.status(500).json({ error: String(err) });
    }
  });

  app.delete('/api/studio/session', (_req, res) => {
    try {
      if (fs.existsSync(studioSessionPath)) {
        fs.unlinkSync(studioSessionPath);
      }
      res.json({ ok: true });
    } catch (err) {
      res.status(500).json({ error: String(err) });
    }
  });

  app.post('/api/coupled-sim/bake', async (req, res) => {
    // Immediately clear stale coupled_sim.json from the live-sync bus before starting a new bake
    // so browsers never flash frames from a previous simulation while frame 0 is being computed.
    liveSyncStore.clearCoupledSimCache();
    await forwardCoupledJson('/bake', 'POST', req.body, res);
  });

  app.get('/api/coupled-sim/status', async (_req, res) => {
    await forwardCoupledJson('/status', 'GET', undefined, res);
  });

  app.get('/api/coupled-sim/status/:jobId', async (req, res) => {
    const { jobId } = req.params;
    if (!isSafeId(jobId)) {
      res.status(400).json({ error: 'Invalid job_id format' });
      return;
    }
    await forwardCoupledJson(`/status/${encodeURIComponent(jobId)}`, 'GET', undefined, res);
  });

  app.post('/api/coupled-sim/cancel/:jobId', async (req, res) => {
    const { jobId } = req.params;
    if (!isSafeId(jobId)) {
      res.status(400).json({ error: 'Invalid job_id format' });
      return;
    }
    await forwardCoupledJson(`/cancel/${encodeURIComponent(jobId)}`, 'POST', {}, res);
  });

  app.get('/api/coupled-sim/fragments', async (req, res) => {
    const unit =
      typeof req.query.length_unit === 'string' && ALLOWED_UNITS.has(req.query.length_unit)
        ? `?length_unit=${req.query.length_unit}`
        : '';
    await forwardCoupledJson(`/fragments${unit}`, 'GET', undefined, res);
  });

  app.get('/api/coupled-sim/fragments/:simId', async (req, res) => {
    const { simId } = req.params;
    if (!isSafeId(simId)) {
      res.status(400).json({ error: 'Invalid sim_id format' });
      return;
    }
    const unit =
      typeof req.query.length_unit === 'string' && ALLOWED_UNITS.has(req.query.length_unit)
        ? `?length_unit=${req.query.length_unit}`
        : '';
    await forwardCoupledJson(
      `/fragments/${encodeURIComponent(simId)}${unit}`,
      'GET',
      undefined,
      res
    );
  });

  app.get('/api/coupled-sim/frames/:frameIndex', async (req, res) => {
    const { frameIndex } = req.params;
    if (!SAFE_FRAME_RE.test(frameIndex)) {
      res.status(400).json({ error: 'Invalid frame_index format' });
      return;
    }
    const qs = buildAllowlistedFrameQuery(req.query as Record<string, unknown>);
    await forwardCoupledJson(`/frames/${frameIndex}${qs}`, 'GET', undefined, res);
  });

  app.get('/api/coupled-sim/frames/:simId/:frameIndex', async (req, res) => {
    const { simId, frameIndex } = req.params;
    if (!isSafeId(simId) || !SAFE_FRAME_RE.test(frameIndex)) {
      res.status(400).json({ error: 'Invalid sim_id or frame_index format' });
      return;
    }
    const qs = buildAllowlistedFrameQuery(req.query as Record<string, unknown>);
    await forwardCoupledJson(
      `/frames/${encodeURIComponent(simId)}/${frameIndex}${qs}`,
      'GET',
      undefined,
      res
    );
  });

  app.get('/api/coupled-sim/events', async (req, res) => {
    await proxyRustSse(`${RUST_COUPLED_BASE}/events`, req, res);
  });

  // 3. Export & stream binary STL buffer for any part directly from Rust engine
  app.get('/api/stl/:partId', async (req, res) => {
    const { partId } = req.params;
    if (!isSafeId(partId)) {
      res.status(400).json({ error: 'Invalid part_id format' });
      return;
    }
    const safeId = partId.replace(/[^a-zA-Z0-9_-]/g, '_');
    const tmpStlPath = buildUniqueTempStlPath(WORKSPACE_ROOT, partId);

    try {
      fs.mkdirSync(path.dirname(tmpStlPath), { recursive: true });
      const rpcRes = await callRustMcp('tools/call', {
        name: 'export_stl',
        arguments: {
          part_id: partId,
          filepath: tmpStlPath,
          binary: true,
        },
      });

      const result = rpcRes.result as
        | { isError?: boolean; content?: Array<{ text?: string }> }
        | undefined;
      if (result?.isError || !fs.existsSync(tmpStlPath)) {
        const msg = result?.content?.[0]?.text || 'Failed to export STL from Rust engine';
        res.status(400).json({ error: msg });
        return;
      }

      const stlBytes = fs.readFileSync(tmpStlPath);
      res.setHeader('Content-Type', 'application/octet-stream');
      res.setHeader('Content-Disposition', `attachment; filename="${safeId}.stl"`);
      res.send(stlBytes);
    } catch (err) {
      res.status(500).json({ error: String(err) });
    } finally {
      try {
        if (fs.existsSync(tmpStlPath)) {
          fs.unlinkSync(tmpStlPath);
        }
      } catch {
        // Ignore cleanup errors for temporary export file
      }
    }
  });

  // 4. List pre-built STL files in /output directory
  app.get('/api/output-stls', (_req, res) => {
    const outputDir = path.join(WORKSPACE_ROOT, 'output');
    if (!fs.existsSync(outputDir)) {
      res.json({ files: [] });
      return;
    }
    const files = fs
      .readdirSync(outputDir)
      .filter((f) => f.toLowerCase().endsWith('.stl'))
      .map((name) => {
        const full = path.join(outputDir, name);
        const stat = fs.statSync(full);
        return {
          name,
          filepath: `./output/${name}`,
          sizeBytes: stat.size,
        };
      });
    res.json({ files });
  });

  // 5. Confined static asset handlers for /output/* and /qa/artifacts/* so missing files
  // return strict HTTP 404 instead of falling through to SPA index.html (200 OK).
  const serveConfinedAsset = (baseDir: string, req: express.Request, res: express.Response) => {
    const subPath = req.path.replace(/^\/+/, '');
    const resolved = resolveConfinedStaticFile(baseDir, subPath);
    if (!resolved) {
      res.status(400).json({ error: 'Invalid asset path' });
      return;
    }
    if (!fs.existsSync(resolved) || !fs.statSync(resolved).isFile()) {
      res.status(404).json({ error: 'Asset not found' });
      return;
    }
    const lower = resolved.toLowerCase();
    if (lower.endsWith('.stl')) {
      res.setHeader('Content-Type', 'application/octet-stream');
    } else if (lower.endsWith('.png')) {
      res.setHeader('Content-Type', 'image/png');
    } else if (lower.endsWith('.jpg') || lower.endsWith('.jpeg')) {
      res.setHeader('Content-Type', 'image/jpeg');
    } else if (lower.endsWith('.json')) {
      res.setHeader('Content-Type', 'application/json');
    }
    res.sendFile(resolved);
  };

  app.use('/output', (req, res) => {
    serveConfinedAsset(path.join(WORKSPACE_ROOT, 'output'), req, res);
  });

  app.use('/qa/artifacts', (req, res) => {
    serveConfinedAsset(path.join(WORKSPACE_ROOT, 'qa', 'artifacts'), req, res);
  });

  // 6. Reject unknown /api/* routes with JSON 404 instead of SPA index.html fallback
  app.use('/api', (_req, res) => {
    res.status(404).json({ error: 'API endpoint not found' });
  });

  if (process.env.NODE_ENV !== 'production') {
    const vite = await createViteServer({
      server: {
        middlewareMode: true,
        hmr: false,
        watch: {
          ignored: [
            '**/target/**',
            '**/crates/**',
            '**/spikes/**',
            '**/.mcp_live/**',
            '**/.mcp-cad-tmp/**',
            '**/output/**',
          ],
        },
      },
      appType: 'spa',
    });
    app.use(vite.middlewares);
  } else {
    const distPath = path.join(WORKSPACE_ROOT, 'dist');
    app.use(express.static(distPath));
    app.get('*all', (_req, res) => {
      res.sendFile(path.join(distPath, 'index.html'));
    });
  }

  const httpServer = app.listen(PORT, HOST, () => {
    const displayHost = HOST === '0.0.0.0' ? 'localhost' : HOST;
    const msg = `MCP-CAD Web Studio listening on http://${displayHost}:${PORT} (bind ${HOST})`;
    pushLog(msg);
    console.log(msg);
    if (fs.existsSync(resolveRustBinaryPath())) {
      void ensureRustMcpServer().catch((err) => {
        pushLog(`Startup error: ${String(err)}`);
      });
    }
  });

  let shuttingDown = false;
  const shutdown = (signal?: string) => {
    if (shuttingDown) return;
    shuttingDown = true;
    if (rustProcess && !rustProcess.killed && rustProcess.exitCode === null) {
      try {
        rustProcess.kill();
      } catch {
        // Ignore process termination errors during shutdown
      }
      rustProcess = null;
    }
    if (signal) {
      httpServer.close(() => {
        process.exit(0);
      });
      setTimeout(() => process.exit(0), 1500).unref();
    }
  };

  process.on('SIGINT', () => shutdown('SIGINT'));
  process.on('SIGTERM', () => shutdown('SIGTERM'));
  process.on('exit', () => shutdown());
}

startServer();
