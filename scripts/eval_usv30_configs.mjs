// Parallel multi-config USV-30 ablation runner (uses real WasmBridge + runEpisode).
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';
import * as esbuild from 'esbuild';

const __filename = fileURLToPath(import.meta.url);
const root = path.resolve(path.dirname(__filename), '..');
const outdir = path.join(root, 'dist_test', 'diag_usv30');

if (isMainThread) {
  fs.mkdirSync(outdir, { recursive: true });
  await esbuild.build({
    entryPoints: ['src/rsi/evaluator.ts', 'src/usv_sim/scenarios.ts'],
    bundle: true, platform: 'node', format: 'esm', outdir,
    outExtension: { '.js': '.mjs' }, entryNames: '[name]', logLevel: 'silent',
  });
  const gene = JSON.parse(fs.readFileSync(path.join(root, 'dist_test/champ_gene.json'), 'utf8'));
  const modeArg = process.argv[2] ? JSON.parse(process.argv[2]) : null;
  const baseGene = { ...gene };
  const configs = modeArg || [
    { name: 'A_pure_upstream_baseline', policyOverride: { enabled: false } },
    { name: 'B_mode0_shield_cpa40_hold4s', policyOverride: { enabled: true, mode: 0, use_shield: true, shield_min_cpa_m: 40, shield_hold_ms: 4000, cost_scale: [1, 1, 1, 1], z: Array(12).fill(0) } },
    { name: 'C_champ_mode1_default', policyOverride: undefined },
    { name: 'D_mode1_cpa40_hold4s', policyOverride: { enabled: true, mode: 1, use_shield: true, shield_min_cpa_m: 40, shield_hold_ms: 4000, cost_scale: [1, 1, 1, 1], z: Array(12).fill(0), use_gru: true, use_ppo_base: true } },
    { name: 'E_unshielded_mode1_diag_only', policyOverride: { enabled: true, mode: 1, use_shield: false, shield_min_cpa_m: 45, shield_hold_ms: 8000, cost_scale: [1, 1, 1, 1], z: Array(12).fill(0) } },
    { name: 'F_mode2_actnet_z0', policyOverride: { enabled: true, mode: 2, use_shield: true, shield_min_cpa_m: 45, shield_hold_ms: 6000, cost_scale: [1, 1, 1, 1], z: Array(12).fill(0) } },
  ];
  // Expand into (configIdx, scenarioIdx) tasks
  const tasks = [];
  configs.forEach((c, ci) => { for (let s = 0; s < 30; s++) tasks.push({ ci, s }); });
  const results = configs.map(() => new Array(30));
  const wasmBytes = fs.readFileSync(path.join(root, 'src/bridge.wasm'));
  const numWorkers = Number(process.env.WORKERS || 16);
  const t0 = Date.now();
  let next = 0, done = 0;
  await new Promise((resolve, reject) => {
    for (let w = 0; w < numWorkers; w++) {
      const worker = new Worker(__filename, {
        workerData: { outdir, wasmBuffer: wasmBytes.buffer.slice(wasmBytes.byteOffset, wasmBytes.byteOffset + wasmBytes.byteLength), baseGene, configs },
      });
      const feed = () => { if (next < tasks.length) worker.postMessage(tasks[next++]); else worker.postMessage(null); };
      worker.on('message', (msg) => {
        if (msg.hello) { feed(); return; }
        results[msg.ci][msg.s] = msg.res;
        done++;
        if (done % 30 === 0 || done === tasks.length) process.stdout.write(`\r${done}/${tasks.length} (${((Date.now() - t0) / 1000).toFixed(1)}s)   `);
        if (done === tasks.length) resolve(); else feed();
      });
      worker.on('error', reject);
    }
  });
  process.stdout.write('\n');
  fs.writeFileSync(path.join(root, 'dist_test', 'eval_usv30_last.json'), JSON.stringify({ configs, results }, null, 1));
  for (let ci = 0; ci < configs.length; ci++) {
    const rs = results[ci];
    const safe = rs.filter(r => r.safety_pass).length;
    const strict = rs.filter(r => r.strict_all).length;
    const goalAll = rs.filter(r => r.final_wp_reached).length;
    const pure = rs.filter(r => !r.req_failsafe);
    const goalPure = pure.filter(r => r.final_wp_reached).length;
    const effM = rs.filter(r => r.effective_mission).length;
    const effV = rs.filter(r => r.effective_voyage).length;
    const minRAll = Math.min(...rs.map(r => r.min_hull_gap_m ?? 999));
    const maxLow = Math.max(...rs.filter(r => !r.req_failsafe).map(r => r.low_speed_frac ?? 0));
    console.log(`${configs[ci].name.padEnd(34)} safety=${safe}/30 strict=${strict}/30 goalAll=${goalAll}/30 goalPure=${goalPure}/${pure.length} effVoyage=${effV}/${pure.length} effMission=${effM}/30 colEp=${rs.filter(r=>r.collisions>0).length} fenceEp=${rs.filter(r=>r.fence_breaches>0).length} minHullGap=${minRAll} maxLowSpd=${maxLow.toFixed(2)}`);
    const fails = rs.map((r, i) => (!r.safety_pass || (!r.req_failsafe && !r.final_wp_reached)) ? `${i}:${r.fail_codes.join('|')}(d=${r.final_wp_dist_m})` : null).filter(Boolean);
    console.log('   fails:', fails.join(' '));
  }
  console.log('elapsed s:', ((Date.now() - t0) / 1000).toFixed(1));
  process.exit(0);
} else {
  const { outdir: od, wasmBuffer, baseGene, configs } = workerData;
  const { WasmBridge, runEpisode } = await import(pathToFileURL(path.join(od, 'evaluator.mjs')).href);
  const { BENCHMARK_SCENARIOS } = await import(pathToFileURL(path.join(od, 'scenarios.mjs')).href);
  const mod = new WebAssembly.Module(new Uint8Array(wasmBuffer));
  const br = new WasmBridge(mod);
  // configs passed via worker message
  parentPort.postMessage({ hello: true });
  parentPort.on('message', (msg) => {
    if (!msg) { process.exit(0); return; }
    // read config from parent via workerData? pass full config inside task message instead
    const cfg = configs[msg.ci];
    const sc = BENCHMARK_SCENARIOS[msg.s];
    const gene = cfg.genePatch ? { ...baseGene, ...cfg.genePatch } : baseGene;
    const out = runEpisode(br, sc, gene, {
      policyOverride: cfg.policyOverride,
      rawConfig: cfg.rawConfig,
      perception: { enabled: true, mode: 'raw_plots', vision_v2_enabled: true },
      sensorSeedOffset: cfg.sensorSeedOffset || 0,
      ...(cfg.voyageWpCaptureM ? { voyageWpCaptureM: cfg.voyageWpCaptureM } : {}),
    });
    out.req_failsafe = !!sc.pass_criteria?.require_failsafe_trigger;
    parentPort.postMessage({ ci: msg.ci, s: msg.s, res: out });
  });
  // global config holder injected via message before tasks
}
