// Fast parallel USV-30 ablation over (config x sensorSeedOffset x scenarioIndex) with fresh WASM instance per episode.
import fs from 'node:fs';
import path from 'node:path';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import { pathToFileURL, fileURLToPath } from 'node:url';
import * as esbuild from 'esbuild';

const __filename = fileURLToPath(import.meta.url);
const root = path.resolve(path.dirname(__filename), '..');
const outdir = path.join(root, 'dist_test', 'ablate_usv30');

if (isMainThread) {
  const cfgPath = process.argv[2];
  const configs = JSON.parse(fs.readFileSync(cfgPath, 'utf8'));
  const workers = Number(process.env.WORKERS || 12);
  fs.mkdirSync(outdir, { recursive: true });
  await esbuild.build({
    entryPoints: [
      'src/rsi/evaluator.ts', 'src/usv_sim/scenarios.ts', 'src/rsi/genes.ts',
      'src/rsi/raw_perception.ts', 'src/rsi/seed_champion.ts',
    ],
    bundle: true, platform: 'node', format: 'esm', outdir,
    outExtension: { '.js': '.mjs' }, entryNames: '[name]', logLevel: 'silent',
  });
  const tasks = [];
  configs.forEach((c, ci) => {
    const indices = c.indices || Array.from({ length: 30 }, (_, i) => i);
    const offsets = c.offsets || [0];
    for (const off of offsets) for (const s of indices) tasks.push({ ci, off, s });
  });
  const results = new Array(tasks.length).fill(null);
  const wasmBytes = fs.readFileSync(path.join(root, 'src/bridge.wasm'));
  const wasmBuf = wasmBytes.buffer.slice(wasmBytes.byteOffset, wasmBytes.byteOffset + wasmBytes.byteLength);
  const t0 = Date.now();
  let next = 0, done = 0;
  await new Promise((resolve, reject) => {
    for (let i = 0; i < workers; i++) {
      const w = new Worker(__filename, { workerData: { outdir, wasmBuf } });
      const feed = () => {
        if (next < tasks.length) {
          const id = next++;
          const t = tasks[id];
          const c = configs[t.ci];
          w.postMessage({
            ...t,
            taskId: id,
            policyOverride: c.policyOverride ? { ...c.policyOverride } : null,
            genePatch: c.genePatch ? { ...c.genePatch } : null,
            perceptionOverride: c.perceptionOverride ? { ...c.perceptionOverride } : null,
          });
        } else w.postMessage(null);
      };
      w.on('message', (msg) => {
        if (msg.hello) { feed(); return; }
        results[msg.taskId] = msg.res;
        done++;
        if (done % 40 === 0 || done === tasks.length) process.stdout.write(`\r${done}/${tasks.length} (${((Date.now() - t0) / 1000).toFixed(1)}s)   `);
        if (done === tasks.length) { resolve(); return; }
        feed();
      });
      w.on('error', reject);
    }
  });
  process.stdout.write('\n');
  const perCfg = configs.map((c, ci) => {
    const rs = tasks.map((t, i) => ({ t, r: results[i] })).filter(x => x.t.ci === ci).map(x => ({ off: x.t.off, s: x.t.s, r: x.r }));
    const byOff = {};
    for (const x of rs) {
      const o = byOff[x.off] ?? { n: 0, saf: 0, ev: 0, ve: 0, em: 0, col: 0, fence: 0, fails: [] };
      o.n++; if (x.r.safety_pass) o.saf++;
      if (x.r.effective_voyage) o.ev++;
      if (x.r.voyage_eligible) o.ve++;
      if (x.r.effective_mission) o.em++;
      if (x.r.collisions > 0) o.col++;
      if (x.r.fence_breaches > 0) o.fence++;
      if (!x.r.safety_pass || (x.r.voyage_eligible && !x.r.effective_voyage)) o.fails.push(`#${x.s}[${x.r.fail_codes.join('|')} d=${x.r.final_wp_dist_m} gap=${x.r.min_hull_gap_m} cm=${x.r.cpa_min_margin_m}]`);
      byOff[x.off] = o;
    }
    return { name: c.name, byOff };
  });
  fs.writeFileSync(path.join(root, 'dist_test', 'ablate_usv30_last.json'), JSON.stringify(perCfg, null, 2));
  for (const p of perCfg) {
    let totEv = 0, totVe = 0, totSaf = 0, totCol = 0, totFn = 0, totN = 0;
    const parts = [];
    for (const [off, o] of Object.entries(p.byOff)) {
      totEv += o.ev; totVe += o.ve; totSaf += o.saf; totCol += o.col; totFn += o.fence; totN += o.n;
      parts.push(`s+${off}:saf${o.saf}/ev${o.ev}-${o.ve}/c${o.col}/f${o.fence}`);
    }
    console.log(`${p.name.padEnd(26)} EV=${totEv}/${totVe} (${(100 * totEv / Math.max(1, totVe)).toFixed(1)}%) SAF=${totSaf}/${totN} col=${totCol} fence=${totFn} | ${parts.join(' | ')}`);
    const s0 = p.byOff['0'];
    if (s0 && s0.fails.length) console.log('   seed0 fails:', s0.fails.join(' '));
  }
  process.exit(0);
} else {
  const { outdir: od, wasmBuf } = workerData;
  const { WasmBridge, runEpisode } = await import(pathToFileURL(path.join(od, 'evaluator.mjs')).href);
  const { BENCHMARK_SCENARIOS } = await import(pathToFileURL(path.join(od, 'scenarios.mjs')).href);
  const { normalizeGene, defaultPolicyGeneFields, policyBlockFromGene } = await import(pathToFileURL(path.join(od, 'genes.mjs')).href);
  const { SEED_CHAMPION_GENE } = await import(pathToFileURL(path.join(od, 'seed_champion.mjs')).href);
  const { V6_PERCEPTION } = await import(pathToFileURL(path.join(od, 'raw_perception.mjs')).href);
  const mod = new WebAssembly.Module(new Uint8Array(wasmBuf));
  parentPort.postMessage({ hello: true });
  parentPort.on('message', (task) => {
    if (!task) { process.exit(0); return; }
    // fresh Wasm instance per episode -> zero cross-task leakage
    const br = new WasmBridge(mod);
    const g = normalizeGene({ ...SEED_CHAMPION_GENE, ...defaultPolicyGeneFields(), ...(task.genePatch || {}) });
    const pol = task.policyOverride ? { ...policyBlockFromGene(g), ...task.policyOverride } : undefined;
    const out = runEpisode(br, BENCHMARK_SCENARIOS[task.s], g, {
      perception: task.perceptionOverride ? { ...V6_PERCEPTION, ...task.perceptionOverride } : V6_PERCEPTION,
      sensorSeedOffset: task.off,
      ...(pol ? { policyOverride: pol } : {}),
    });
    parentPort.postMessage({
      taskId: task.taskId ?? undefined,
      // echo matching tuple back (main matches by result contents via index list? safer: send explicit id)
      res: {
        safety_pass: out.safety_pass, effective_voyage: out.effective_voyage, voyage_eligible: out.voyage_eligible,
        effective_mission: out.effective_mission, collisions: out.collisions, fence_breaches: out.fence_breaches,
        fail_codes: out.fail_codes, final_wp_dist_m: out.final_wp_dist_m, min_hull_gap_m: out.min_hull_gap_m,
        cpa_min_margin_m: out.cpa_min_margin_m, policy_override_used: task.policyOverride,
      },
    });
  });
}
