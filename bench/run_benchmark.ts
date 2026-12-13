import { spawn, type ChildProcessWithoutNullStreams } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import readline from 'node:readline';

export interface BenchmarkTaskResult {
  id: string;
  category: string;
  prompt_ru: string;
  calls_succeeded: boolean;
  is_watertight: boolean;
  dimensions_within_1pct: boolean;
  max_dimension_error_pct: number;
  domain_verdict_matched: boolean;
  domain_summary: string;
  passed_first_attempt: boolean;
  duration_ms: number;
}

interface McpClient {
  callTool: (
    toolName: string,
    args: Record<string, unknown>
  ) => Promise<Record<string, any>>;
  close: () => Promise<void>;
}

const TS_TO_RUST_MATERIAL: Record<string, string> = {
  alu_6061: 'aluminum_6061_t6',
  aluminum_6061_t6: 'aluminum_6061_t6',
  steel_1020: 'steel_structural_aisi1020',
  steel_structural_aisi1020: 'steel_structural_aisi1020',
  steel_1045: 'steel_carbon_aisi1045',
  steel_carbon_aisi1045: 'steel_carbon_aisi1045',
  steel_4140: 'steel_high_strength_4140',
  steel_high_strength_4140: 'steel_high_strength_4140',
  ti_6al_4v: 'titanium_grade5_ti6al4v',
  titanium_grade5_ti6al4v: 'titanium_grade5_ti6al4v',
  brass_c360: 'brass_c360',
  pla_3d: 'pla_filament_3dprint',
  petg_3d: 'petg_filament_3dprint',
  nylon_pa12: 'nylon_pa12',
  borosilicate_glass: 'borosilicate_glass',
};

function resolveRustBinaryPath(): string | null {
  const ext = process.platform === 'win32' ? '.exe' : '';
  const cargoTarget = process.env.CARGO_TARGET_DIR || '/tmp/mcp-cad-target';
  const candidates = [
    path.resolve(process.cwd(), 'target', 'release', `mcp-cad-server${ext}`),
    path.resolve(process.cwd(), 'target', 'debug', `mcp-cad-server${ext}`),
    path.resolve(cargoTarget, 'release', `mcp-cad-server${ext}`),
    path.resolve(cargoTarget, 'debug', `mcp-cad-server${ext}`),
  ];
  for (const c of candidates) {
    if (fs.existsSync(c)) return c;
  }
  return null;
}

function parseMcpToolResult(rpc: any, toolName: string): Record<string, any> {
  if (rpc?.error) {
    throw new Error(
      rpc.error.message || `MCP JSON-RPC error (${toolName}): ${JSON.stringify(rpc.error)}`
    );
  }
  const result = rpc?.result ?? {};
  const text = Array.isArray(result.content)
    ? result.content.find((c: any) => c?.type === 'text')?.text
    : undefined;
  let parsed: Record<string, any> =
    typeof result === 'object' && result !== null ? result : {};
  if (typeof text === 'string') {
    try {
      parsed = JSON.parse(text);
    } catch {
      parsed = { rawText: text };
    }
  }
  if (result.isError) {
    throw new Error(
      parsed?.error?.message ||
        parsed?.message ||
        (typeof parsed?.error === 'string' ? parsed.error : undefined) ||
        text ||
        `Tool ${toolName} returned error`
    );
  }
  return parsed;
}

async function createHttpMcpClient(url: string): Promise<McpClient | null> {
  try {
    const ctrl = new AbortController();
    const timer = setTimeout(() => ctrl.abort(), 1200);
    const probe = await fetch(url, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ jsonrpc: '2.0', id: 1, method: 'ping' }),
      signal: ctrl.signal,
    });
    clearTimeout(timer);
    if (!probe.ok) return null;
  } catch {
    return null;
  }

  let nextId = 2;
  return {
    callTool: async (toolName, args) => {
      const res = await fetch(url, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          jsonrpc: '2.0',
          id: nextId++,
          method: 'tools/call',
          params: { name: toolName, arguments: args },
        }),
      });
      if (!res.ok) {
        throw new Error(`HTTP ${res.status} calling ${toolName}`);
      }
      const rpc = await res.json();
      return parseMcpToolResult(rpc, toolName);
    },
    close: async () => {},
  };
}

async function createStdioMcpClient(): Promise<McpClient> {
  const binPath = resolveRustBinaryPath();
  let child: ChildProcessWithoutNullStreams;
  if (binPath) {
    child = spawn(binPath, ['--mode', 'stdio'], {
      cwd: process.cwd(),
      stdio: ['pipe', 'pipe', 'pipe'],
    });
  } else {
    child = spawn(
      'cargo',
      ['run', '--quiet', '--bin', 'mcp-cad-server', '--', '--mode', 'stdio'],
      {
        cwd: process.cwd(),
        stdio: ['pipe', 'pipe', 'pipe'],
      }
    );
  }

  const rl = readline.createInterface({ input: child.stdout });
  const pending = new Map<
    number,
    { resolve: (v: any) => void; reject: (e: Error) => void }
  >();
  let nextId = 1;

  rl.on('line', (line) => {
    const trimmed = line.trim();
    if (!trimmed) return;
    try {
      const msg = JSON.parse(trimmed);
      if (typeof msg.id === 'number' && pending.has(msg.id)) {
        const entry = pending.get(msg.id)!;
        pending.delete(msg.id);
        entry.resolve(msg);
      }
    } catch {
      // Ignore non-JSON log lines
    }
  });

  child.on('exit', (code) => {
    for (const [id, entry] of pending.entries()) {
      pending.delete(id);
      entry.reject(new Error(`mcp-cad-server exited (${code})`));
    }
  });

  const sendRpc = (method: string, params: Record<string, unknown>) =>
    new Promise<any>((resolve, reject) => {
      const id = nextId++;
      pending.set(id, { resolve, reject });
      child.stdin.write(
        JSON.stringify({ jsonrpc: '2.0', id, method, params }) + '\n'
      );
    });

  await sendRpc('initialize', {
    protocolVersion: '2024-11-05',
    capabilities: {},
    clientInfo: { name: 'mcp-cad-benchmark', version: '1.0.0' },
  });

  return {
    callTool: async (toolName, args) => {
      const rpc = await sendRpc('tools/call', {
        name: toolName,
        arguments: args,
      });
      return parseMcpToolResult(rpc, toolName);
    },
    close: async () => {
      rl.close();
      child.stdin.end();
      if (!child.killed) {
        child.kill();
      }
    },
  };
}

async function openRustMcpClient(): Promise<{
  client: McpClient;
  transport: string;
}> {
  const candidates = [
    process.env.MCP_URL,
    'http://127.0.0.1:3000/api/mcp',
    'http://127.0.0.1:8080/message',
  ].filter((u): u is string => Boolean(u && u.trim()));

  for (const url of candidates) {
    const httpClient = await createHttpMcpClient(url);
    if (httpClient) {
      return { client: httpClient, transport: `http (${url})` };
    }
  }

  const stdioClient = await createStdioMcpClient();
  return { client: stdioClient, transport: 'stdio (mcp-cad-server)' };
}

function normalizeStepArgs(
  tool: string,
  rawParams: Record<string, any>
): Record<string, any> {
  const args = structuredClone(rawParams || {});
  if (tool === 'add_feature_primitive') {
    delete args.material;
    if (args.primitive_type === 'spur_gear' && args.params) {
      const mod = Number(args.params.module);
      if (Number.isFinite(mod) && mod > 0.1) {
        args.params.module = Number((mod * 0.001).toFixed(6));
      }
    }
    if (args.primitive_type === 'revolve' && args.params) {
      if (
        typeof args.params.inner_radius === 'number' &&
        Array.isArray(args.params.profile) &&
        args.params.profile.length === 2
      ) {
        const [[rOut, z0], [, z1]] = args.params.profile;
        const rIn = args.params.inner_radius;
        args.params.profile = [
          [rIn, z0],
          [rOut, z0],
          [rOut, z1],
          [rIn, z1],
        ];
        delete args.params.inner_radius;
      }
    }
  }
  if (tool === 'run_physics_simulation' && args.dt !== undefined) {
    if (args.step_size_ms === undefined) {
      args.step_size_ms = Number(args.dt) * 1000;
    }
    delete args.dt;
  }
  if (args.length_unit === undefined) {
    args.length_unit = 'm';
  }
  return args;
}

export async function runAiNativeBenchmarkSuite(): Promise<{
  total: number;
  passed: number;
  pass_ratio: number;
  transport: string;
  results: BenchmarkTaskResult[];
}> {
  const tasksPath = path.resolve(process.cwd(), 'bench/tasks.json');
  const spec = JSON.parse(fs.readFileSync(tasksPath, 'utf-8'));
  const { client, transport } = await openRustMcpClient();
  const results: BenchmarkTaskResult[] = [];

  try {
    for (const task of spec.tasks) {
      const t0 = performance.now();
      let callsSucceeded = true;
      let lastSimResponse: Record<string, any> | null = null;
      let lastFeaResponse: Record<string, any> | null = null;
      const createdParts = new Set<string>();

      try {
        try {
          await client.callTool('clear_scene', {});
        } catch {
          const listRes = await client.callTool('list_parts', { length_unit: 'm' });
          for (const existing of listRes?.parts || []) {
            const eid = existing?.id ?? existing?.part_id;
            if (typeof eid === 'string' && eid) {
              await client.callTool('delete_part', { part_id: eid });
            }
          }
        }
        await client.callTool('set_units', { length_unit: 'm' });

        for (const step of task.steps) {
          if (
            step.tool === 'add_feature_primitive' &&
            typeof step.params?.part_id === 'string' &&
            !createdParts.has(step.params.part_id)
          ) {
            const rawMat = String(step.params.material || 'steel_1045');
            const rustMat = TS_TO_RUST_MATERIAL[rawMat] || rawMat;
            await client.callTool('create_part', {
              part_id: step.params.part_id,
              name: step.params.part_id,
              material: rustMat,
            });
            createdParts.add(step.params.part_id);
          }

          const stepArgs = normalizeStepArgs(step.tool, step.params);
          const res = await client.callTool(step.tool, stepArgs);
          if (step.tool === 'run_physics_simulation') {
            lastSimResponse = res;
          } else if (step.tool === 'run_fea_analysis') {
            lastFeaResponse = res;
          }
        }
      } catch (err: any) {
        callsSucceeded = false;
        console.error(`  [ERR ${task.id}]: ${err?.message || err}`);
      }

      let isWatertight = false;
      let maxDimErrPct = 100;
      let dimsWithin1Pct = false;

      if (callsSucceeded) {
        try {
          const [valRes, geomRes] = await Promise.all([
            client.callTool('validate_mesh', {
              part_id: task.target_part_id,
              length_unit: 'm',
            }),
            client.callTool('query_part_geometry', {
              part_id: task.target_part_id,
              length_unit: 'm',
            }),
          ]);
          isWatertight = Boolean(
            valRes?.is_watertight ?? valRes?.topology?.is_watertight
          );
          const actualDims: number[] | undefined =
            geomRes?.bounding_box?.dimensions ??
            valRes?.bounding_box?.dimensions;
          if (Array.isArray(actualDims) && actualDims.length === 3) {
            const expectedDims: number[] = task.expected_dimensions_m;
            maxDimErrPct = Math.max(
              ...expectedDims.map(
                (exp, i) =>
                  (Math.abs(Number(actualDims[i]) - exp) /
                    Math.max(1e-9, exp)) *
                  100
              )
            );
            dimsWithin1Pct = maxDimErrPct <= 1.0;
          }
        } catch {
          isWatertight = false;
        }
      }

      let domainVerdictMatched = true;
      let domainSummary = 'Geometry & topology verified';

      if (task.expected_fea) {
        if (!lastFeaResponse) {
          domainVerdictMatched = false;
          domainSummary = 'Missing FEA result';
        } else {
          const rawVerdict = String(
            lastFeaResponse.verdict ?? lastFeaResponse.status ?? ''
          ).toUpperCase();
          const expectedVerdict = String(task.expected_fea.verdict).toUpperCase();
          const verdictOk =
            rawVerdict === expectedVerdict ||
            (expectedVerdict === 'SAFE' && rawVerdict === 'PASS');
          const actualStress = Number(
            lastFeaResponse.max_von_mises_mpa ??
              lastFeaResponse.max_von_mises_stress_mpa ??
              0
          );
          const expStress = Number(task.expected_fea.stress_mpa);
          const stressErrPct =
            (Math.abs(actualStress - expStress) / Math.max(1e-9, expStress)) *
            100;
          const tolPct = Number(task.expected_fea.tolerance_pct ?? 5.0);
          domainVerdictMatched = verdictOk && stressErrPct <= tolPct;
          domainSummary = `FEA ${lastFeaResponse.verdict}, σ=${actualStress.toFixed(2)} MPa (err=${stressErrPct.toFixed(2)}%)`;
        }
      } else if (task.expected_kinematics) {
        const rawTraj = lastSimResponse?.trajectory_summary;
        const trajMap: Record<string, { samples?: any[] }> =
          Array.isArray(rawTraj)
            ? Object.fromEntries(rawTraj.map((t: any) => [t.part_id, t]))
            : rawTraj && typeof rawTraj === 'object'
              ? rawTraj
              : {};
        const hasSamples = Object.keys(trajMap).length > 0;
        if (!lastSimResponse || !hasSamples) {
          domainVerdictMatched = false;
          domainSummary = 'Missing physics simulation result';
        } else if (task.expected_kinematics.type === 'gear_pair') {
          const driverSamples =
            trajMap[task.expected_kinematics.driver_id]?.samples ?? [];
          const drivenSamples =
            trajMap[task.expected_kinematics.driven_id]?.samples ?? [];
          const w1 =
            driverSamples[driverSamples.length - 1]?.angular_velocity?.[2] ??
            driverSamples[driverSamples.length - 1]?.angular_velocity_rad_s?.[2] ??
            0;
          const w2 =
            drivenSamples[drivenSamples.length - 1]?.angular_velocity?.[2] ??
            drivenSamples[drivenSamples.length - 1]?.angular_velocity_rad_s?.[2] ??
            0;
          const ratio = w1 !== 0 ? w2 / w1 : 0;
          domainVerdictMatched =
            Math.abs(
              ratio - task.expected_kinematics.expected_velocity_ratio
            ) < 1e-2 ||
            Math.abs(
              Math.abs(ratio) -
                Math.abs(task.expected_kinematics.expected_velocity_ratio)
            ) < 1e-2;
          domainSummary = `Gear ω2/ω1=${ratio.toFixed(3)}`;
        } else if (task.expected_kinematics.type === 'slider_crank') {
          const sliderSamples =
            trajMap[task.expected_kinematics.slider_id]?.samples ?? [];
          domainVerdictMatched =
            sliderSamples.length > 10 && Boolean(lastSimResponse.success);
          domainSummary = `Slider-crank steps=${sliderSamples.length}`;
        }
      }

      const passedFirstAttempt =
        callsSucceeded &&
        isWatertight &&
        dimsWithin1Pct &&
        domainVerdictMatched;

      results.push({
        id: task.id,
        category: task.category,
        prompt_ru: task.prompt_ru,
        calls_succeeded: callsSucceeded,
        is_watertight: isWatertight,
        dimensions_within_1pct: dimsWithin1Pct,
        max_dimension_error_pct: Number(maxDimErrPct.toFixed(4)),
        domain_verdict_matched: domainVerdictMatched,
        domain_summary: domainSummary,
        passed_first_attempt: passedFirstAttempt,
        duration_ms: Number((performance.now() - t0).toFixed(2)),
      });
    }
  } finally {
    await client.close();
  }

  const passed = results.filter((r) => r.passed_first_attempt).length;
  return {
    total: results.length,
    passed,
    pass_ratio: Number((passed / results.length).toFixed(4)),
    transport,
    results,
  };
}

if (
  typeof process !== 'undefined' &&
  process.argv[1] &&
  process.argv[1].endsWith('run_benchmark.ts')
) {
  const summary = await runAiNativeBenchmarkSuite();
  console.log(
    `AI-Native Benchmark Suite (${summary.transport}): ${summary.passed}/${summary.total} passed on first attempt (ratio=${summary.pass_ratio})`
  );
  for (const r of summary.results) {
    console.log(
      `[${r.passed_first_attempt ? 'PASS' : 'FAIL'}] ${r.id} (${r.category}) | watertight=${r.is_watertight} | dim_err=${r.max_dimension_error_pct}% | ${r.domain_summary} | ${r.duration_ms}ms`
    );
  }
  if (summary.passed !== summary.total) {
    process.exit(1);
  }
}
