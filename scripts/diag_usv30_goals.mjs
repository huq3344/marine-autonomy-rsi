// Parallel USV-30 diagnostic: run BENCHMARK_SCENARIOS with a given gene across worker threads.
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';
import * as esbuild from 'esbuild';

const __filename = fileURLToPath(import.meta.url);
const root = path.resolve(path.dirname(__filename), '..');

if (isMainThread) {
  process.chdir(root);
  const args = Object.fromEntries(process.argv.slice(2).map(a => {
    const m = a.match(/^--([^=]+)=(.*)$/); return m ? [m[1], m[2]] : [a.replace(/^--/, ''), true];
  }));
  const outdir = path.join(root, 'dist_test', 'diag_usv30');
  fs.mkdirSync(outdir, { recursive: true });
  await esbuild.build({
    entryPoints: ['src/rsi/evaluator.ts', 'src/usv_sim/scenarios.ts'],
    bundle: true, platform: 'node', format: 'esm', outdir,
    outExtension: { '.js': '.mjs' }, entryNames: '[name]', logLevel: 'silent',
  });

  const genePath = args.gene || path.join(root, 'dist_test/champ_gene.json');
  const gene = JSON.parse(fs.readFileSync(genePath, 'utf8'));
  if (args.extra) Object.assign(gene, JSON.parse(args.extra));
  const usePerc = args.perc !== '0';
  const policyOverride = args.policyOverride ? JSON.parse(args.policyOverride) : undefined;
  const rawConfig = args.rawConfig ? JSON.parse(args.rawConfig) : undefined;
  const wasmBytes = fs.readFileSync(path.join(root, 'src/bridge.wasm'));
  const numWorkers = Number(args.workers || 8);
  const t0 = Date.now();
  const results = new Array(30);
  let nextIdx = 0, done = 0;
  await new Promise((resolve, reject) => {
    for (let w = 0; w < numWorkers; w++) {
      const worker = new Worker(__filename, {
        workerData: { outdir, wasmBuffer: wasmBytes.buffer.slice(wasmBytes.byteOffset, wasmBytes.byteOffset + wasmBytes.byteLength), gene, usePerc, policyOverride, rawConfig },
      });
      const feed = () => {
        if (nextIdx >= 30) { worker.postMessage(null); return; }
        worker.postMessage({ idx: nextIdx++ });
      };
      worker.on('message', (msg) => {
        if (msg.hello) { feed(); return; }
        results[msg.idx] = msg.res;
        done++;
        process.stdout.write(`\rcompleted ${done}/30  (${((Date.now() - t0) / 1000).toFixed(1)}s)   `);
        if (done === 30) resolve();
        else feed();
      });
      worker.on('error', reject);
    }
  });
  process.stdout.write('\n');
  const elapsed = ((Date.now() - t0) / 1000).toFixed(1);
  const safe = results.filter(r => r.safety_pass).length;
  const strict = results.filter(r => r.strict_all).length;
  const goal = results.filter(r => r.final_wp_reached).length;
  const strictGoal = results.filter(r => r.strict_goal).length;
  console.log(`USV-30 summary: n=30 safety=${safe} strict=${strict} goal=${goal} strict_goal=${strictGoal} elapsed=${elapsed}s`);
  for (let i = 0; i < 30; i++) {
    const r = results[i];
    const t = r.tail || {};
    console.log(`${String(i).padStart(2)} ${r.scenario_id.padEnd(30)} safety=${r.safety_pass ? 1 : 0} strict=${r.strict_all ? 1 : 0} goal=${r.final_wp_reached ? 1 : 0} fail=[${r.fail_codes}] wpEnd=${r.wp_index_end} dWpEnd=${(t.dWp ?? -1).toFixed?.(0)} finalDist=${r.final_wp_dist_m} xteMax=${r.max_xte_m} minR=${r.min_range_m} minCpaP=${r.min_cpa_pred_m} hullGap=${r.min_hull_gap_m ?? '-'} spdMeanLast=${t.spd30 ?? '-'} lowSpdFrac=${t.lowSpdFrac ?? '-'} trailEnd=${JSON.stringify(r.lastPos)}`);
  }
  fs.writeFileSync(path.join(root, 'dist_test/usv30_diag_latest.json'), JSON.stringify({ summary: { safe, strict, goal, strictGoal, elapsed_s: Number(elapsed) }, results }, null, 2));
} else {
  const { outdir: od, wasmBuffer, gene, usePerc, policyOverride, rawConfig } = workerData;
  const { WasmBridge, runEpisode } = await import(pathToFileURL(path.join(od, 'evaluator.mjs')).href);
  const { BENCHMARK_SCENARIOS } = await import(pathToFileURL(path.join(od, 'scenarios.mjs')).href);
  const mod = new WebAssembly.Module(new Uint8Array(wasmBuffer));
  const br = new WasmBridge(mod);
  parentPort.postMessage({ hello: true });
  parentPort.on('message', (msg) => {
    if (!msg) { process.exit(0); return; }
    const idx = msg.idx;
    const sc = BENCHMARK_SCENARIOS[idx];
    const out = runEpisode(br, sc, gene, {
      captureTrace: true,
      perception: usePerc ? { enabled: true, mode: 'raw_plots', vision_v2_enabled: true } : undefined,
      policyOverride, rawConfig,
    });
    const tr = out.trail || [];
    const lastPos = tr[tr.length - 1] || [0, 0];
    let spdSum = 0, spdN = 0, lowSpd = 0;
    for (let k = Math.max(1, tr.length - 30); k < tr.length; k++) {
      const d = Math.hypot(tr[k][0] - tr[k - 1][0], tr[k][1] - tr[k - 1][1]) / 2.0;
      spdSum += d; spdN++;
    }
    for (let k = 1; k < tr.length; k++) {
      const d = Math.hypot(tr[k][0] - tr[k - 1][0], tr[k][1] - tr[k - 1][1]) / 2.0;
      if (d < 1.2) lowSpd++;
    }
    const lastWps = sc.waypoints;
    const wpEnd = out.wp_index_end;
    const tgtWp = lastWps[Math.min(wpEnd, lastWps.length - 1)];
    const dWp = tgtWp ? Math.hypot(tgtWp.north_m - lastPos[0], tgtWp.east_m - lastPos[1]) : -1;
    out.tail = {
      dWp, spd30: Number((spdSum / Math.max(1, spdN)).toFixed(2)),
      lowSpdFrac: Number((lowSpd / Math.max(1, tr.length - 1)).toFixed(2)),
    };
    out.lastPos = lastPos.map(v => Number(v.toFixed(0)));
    out.trail = undefined; out.targets_trail = undefined;
    parentPort.postMessage({ idx, res: out });
  });
}
