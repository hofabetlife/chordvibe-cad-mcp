import crypto from 'node:crypto';
import path from 'node:path';

export const DEFAULT_RUST_MCP_PORT = 8080;

/**
 * Resolves the Rust MCP HTTP/SSE daemon port from environment variables.
 * Defaults to 8080 to match `mcp-cad-server --mode sse --port 8080`, `Dockerfile`, and client bridges.
 */
export function resolveRustMcpPort(rawPort?: string): number {
  if (!rawPort) return DEFAULT_RUST_MCP_PORT;
  const trimmed = rawPort.trim();
  if (!/^\d{1,5}$/.test(trimmed)) return DEFAULT_RUST_MCP_PORT;
  const parsed = Number(trimmed);
  if (!Number.isInteger(parsed) || parsed < 1 || parsed > 65535) {
    return DEFAULT_RUST_MCP_PORT;
  }
  return parsed;
}

/**
 * Resolves the Express bind host.
 * Defaults to strict local loopback (`127.0.0.1`) on developer machines,
 * while remaining reachable (`0.0.0.0`) inside container/Cloud Run runtimes unless `HOST` overrides it.
 */
export function resolveServerHost(env: Record<string, string | undefined>): string {
  const explicit = env.HOST?.trim();
  if (explicit) return explicit;
  if (env.K_SERVICE || env.DOCKER || env.CONTAINER) {
    return '0.0.0.0';
  }
  return '127.0.0.1';
}

/**
 * Resolves a static asset sub-path strictly inside `baseDir`, blocking path traversal,
 * NUL bytes, encoded parent segments, and directory escapes.
 * Returns `null` if the requested path is invalid or escapes `baseDir`.
 */
export function resolveConfinedStaticFile(
  baseDir: string,
  rawSubPath: string
): string | null {
  if (!rawSubPath || rawSubPath.includes('\0')) {
    return null;
  }

  let decoded: string;
  try {
    decoded = decodeURIComponent(rawSubPath);
  } catch {
    return null;
  }

  if (decoded.includes('\0') || decoded.includes('\\')) {
    return null;
  }

  const normalizedRel = decoded.replace(/^\/+/, '');
  if (!normalizedRel) {
    return null;
  }

  const segments = normalizedRel.split('/');
  if (segments.some((seg) => seg === '' || seg === '.' || seg === '..')) {
    return null;
  }

  const resolvedBase = path.resolve(baseDir);
  const resolvedTarget = path.resolve(resolvedBase, ...segments);
  const boundaryPrefix = resolvedBase.endsWith(path.sep)
    ? resolvedBase
    : `${resolvedBase}${path.sep}`;

  if (!resolvedTarget.startsWith(boundaryPrefix)) {
    return null;
  }

  return resolvedTarget;
}

/**
 * Builds a unique temporary STL export path inside the workspace's `.mcp-cad-tmp` directory
 * so concurrent requests never collide and exports stay strictly inside the workspace boundary.
 */
export function buildUniqueTempStlPath(workspaceRoot: string, partId: string): string {
  const safeId = partId.replace(/[^a-zA-Z0-9_-]/g, '_').slice(0, 64) || 'part';
  const suffix = crypto.randomUUID().replace(/-/g, '').slice(0, 12);
  return path.resolve(workspaceRoot, '.mcp-cad-tmp', `web_studio_${safeId}_${suffix}.stl`);
}
