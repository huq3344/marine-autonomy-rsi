import fs from 'node:fs';
import path from 'node:path';
import { pathToFileURL } from 'node:url';
import * as esbuild from 'esbuild';
import { Worker, isMainThread, parentPort } from 'node:worker_threads';

const root = process.cwd();
const outdir = path.join(root, 'dist_test', 'hull_meas');

if (isMainThread) {
  fs.mkdirSync(outdir, { recursive: true });
  await esbuild.build({
    entryPoints: ['src/rsi/evaluator.ts', 'src/usv_sim/scenarios.ts', 'src/rsi/hull_metrics.ts', 'src/usv_sim/physics.ts'],
    bundle: true, platform: 'node', format: 'esm', outdir,
    outExtension: { '.js': '.mjs' }, entryNames: '[name]', logLevel: 'silent',
  });
  const pol = { enabled: true, mode: 0, use_shield: true, shield_min_cpa_m: 40, shield_hold_ms: 4000, cost_scale: [1, 1, 1, 1], z: Array(12).fill(0), use_gru: true };
  const offsets = [0, 1000, 2000, 3000, 4000];
  const tasks = [];
  for (const off of offsets) for (let s = 0; s < 30; s++) tasks.push({ off, s });
  const results = new Array(tasks.length);
  const wasmBytes = fs.readFileSync(path.join(root, 'src/bridge.wasm'));
  let next = 0, done = 0;
  await new Promise((resolve, reject) => {
    const workers = [];
    const feed = (worker) => {
      if (next < tasks.length) {
        const id = next++;
        worker.postMessage({ ...tasks[id], _taskId: id });
      } else {
        worker.postMessage({ _stop: true });
      }
    };
    for (let w = 0; w < 16; w++) {
      const worker = new Worker(import.meta.filename, {
        workerData: { outdir, wasmBuffer: wasmBytes.buffer.slice(wasmBytes.byteOffset, wasmBytes.byteOffset + wasmBytes.byteLength), pol },
      });
      workers.push(worker);
      worker.on('message', (m) => {
        if (m.hello) { feed(worker); return; }
        results[m.taskId] = m.res;
        done++;
        if (done === tasks.length) resolve(); else feed(worker);
      });
      worker.on('error', reject);
    }
  });
  const table = [];
  for (let s = 0; s < 30; s++) {
    const rows = results.filter((r) => r && r.sIdx === s);
    const minGap = Math.min(...rows.map(r => r.minHullGap));
    const minCtr = Math.min(...rows.map(r => r.minCtr));
    const hullColMax = Math.max(...rows.map(r => r.hullColSteps));
    const hullFenceMax = Math.max(...rows.map(r => r.hullFenceSteps));
    const goals = rows.filter(r => r.goal).length;
    const safes = rows.filter(r => r.safety).length;
    const maxTgtLen = rows[0].maxTgtLen;
    table.push({ s, id: rows[0].id, minGap: +minGap.toFixed(1), minCtr: +minCtr.toFixed(1), pcCpa: rows[0].pcCpa, maxTgtLen, hullColMax, hullFenceMax, goals, safes });
  }
  fs.writeFileSync(path.join(root, 'dist_test', 'hull_meas_table.json'), JSON.stringify(table, null, 1));
  for (const t of table) console.log(`#${String(t.s).padStart(2)} minHullGap5seed=${String(t.minGap).padStart(6)} minCenter=${String(t.minCtr).padStart(5)} oldPcCpa=${String(t.pcCpa).padStart(2)} maxTgtL=${String(t.maxTgtLen).padStart(4)} hullColMax=${t.hullColMax} hullFenceMax=${t.hullFenceMax} goal=${t.goals}/5 safe=${t.safes}/5`);
  process.exit(0);
} else {
  const { workerData } = await import('node:worker_threads');
  const { outdir: od, wasmBuffer, pol } = workerData;
  const { WasmBridge, runEpisode } = await import(pathToFileURL(path.join(od, 'evaluator.mjs')).href);
  const { BENCHMARK_SCENARIOS } = await import(pathToFileURL(path.join(od, 'scenarios.mjs')).href);
  const H = await import(pathToFileURL(path.join(od, 'hull_metrics.mjs')).href);
  const { DEFAULT_VESSEL_PARAMS } = await import(pathToFileURL(path.join(od, 'physics.mjs')).href);
  const mod = new WebAssembly.Module(new Uint8Array(wasmBuffer));
  parentPort.on('message', (msg) => {
    if (msg._stop) process.exit(0);
    const { _taskId, ...task } = msg;
    const br = new WasmBridge(mod);
    const sc = BENCHMARK_SCENARIOS[task.s];
    let minHullGap = Infinity, minCtr = Infinity, hullColSteps = 0, hullFenceSteps = 0;
    const maxTgtLen = sc.targets.reduce((m, t) => Math.max(m, t.length_m || 12), 0);
    const res = runEpisode(br, sc, undefined, {
      policyOverride: pol,
      perception: { enabled: true, mode: 'raw_plots', vision_v2_enabled: true },
      sensorSeedOffset: task.off,
      onStep: ({ state, targets }) => {
        const ownBox = { north_m: state.north_m, east_m: state.east_m, heading_rad: state.heading_rad, length_m: DEFAULT_VESSEL_PARAMS.length_m, beam_m: DEFAULT_VESSEL_PARAMS.beam_m };
        for (const t of targets) {
          const ctr = Math.hypot(t.north_m - state.north_m, t.east_m - state.east_m);
          if (ctr < minCtr) minCtr = ctr;
          if (ctr < minHullGap + 40) {
            const sep = H.hullSeparation(ownBox, { north_m: t.north_m, east_m: t.east_m, heading_rad: t.heading_rad, length_m: t.length_m || 12, beam_m: t.beam_m || 4 });
            if (sep.overlap) hullColSteps++;
            if (sep.gap_m < minHullGap) minHullGap = sep.gap_m;
          }
        }
        for (const poly of sc.no_go_zones) {
          if (H.obbIntersectsPolygon(ownBox, poly.vertices)) hullFenceSteps++;
        }
      },
    });
    parentPort.postMessage({ taskId: _taskId, res: { id: sc.id, minHullGap: minHullGap === Infinity ? 999 : minHullGap, minCtr, hullColSteps, hullFenceSteps, goal: res.final_wp_reached, safety: res.safety_pass, pcCpa: sc.pass_criteria.min_cpa_m, maxTgtLen, sIdx: task.s } });
  });
  parentPort.postMessage({ hello: true });
}
