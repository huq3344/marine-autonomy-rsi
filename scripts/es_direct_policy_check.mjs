// Small-budget ES effectiveness check for Protocol C direct policy modes 4 & 5 (cw[12] only, z fixed = 0).
// Training scenarios and holdout scenarios/noise are strictly separated; report is paired and honest.
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import { pathToFileURL, fileURLToPath } from 'node:url';
import * as esbuild from 'esbuild';

const __filename = fileURLToPath(import.meta.url);
const root = path.resolve(path.dirname(__filename), '..');

if (isMainThread) {
  const outdir = path.join(root, 'dist_test', 'es_direct');
  await esbuild.build({
    entryPoints: ['src/rsi/evaluator.ts', 'src/rsi/scenario_gen.ts', 'src/rsi/genes.ts', 'src/rsi/seed_champion.ts', 'src/rsi/raw_perception.ts'],
    bundle: true, platform: 'node', format: 'esm', outdir, outExtension: { '.js': '.mjs' }, entryNames: '[name]', logLevel: 'silent',
  });
  const wasmBytes = fs.readFileSync(path.join(root, 'src/bridge.wasm'));
  const wasmBuf = wasmBytes.buffer.slice(wasmBytes.byteOffset, wasmBytes.byteOffset + wasmBytes.byteLength);

  // Pre-generate scenario specs deterministically so every candidate in a generation sees identical episodes (CRN)
  const genMod = await import(pathToFileURL(path.join(outdir, 'scenario_gen.mjs')).href);
  const trainSpecs = [];
  const holdSpecs = [];
  for (let i = 0; i < 8; i++) {
    const fam = genMod.FAMILIES[(i * 5) % 9];
    trainSpecs.push(genMod.mutateScenario(genMod.generateScenario(fam, 40_000_000 + i * 13_337, { tag: 'es_direct_train', gen: 0 }), 40_000_900 + i, 0.28, 'jitter'));
    const famH = genMod.FAMILIES[(i * 7 + 2) % 9];
    holdSpecs.push(genMod.mutateScenario(genMod.generateScenario(famH, 240_000_000 + i * 29_117, { tag: 'es_direct_holdout', gen: 0 }), 240_000_500 + i, 0.30, 'jitter'));
  }

  const poolSize = Number(process.env.WORKERS || 12);
  const jobs = [];
  let jid = 0;
  const runBatch = async (batch) => {
    // batch: [{ mode, cw, specIdxs, sensorOffset }]
    const taskList = [];
    batch.forEach((b, bi) => {
      for (const si of b.specIdxs) {
        const spec = b.holdout ? holdSpecs[si] : trainSpecs[si];
        taskList.push({ bi, mode: b.mode, cw: b.cw, spec, sensorOffset: b.sensorOffset });
      }
    });
    const results = new Array(taskList.length).fill(null);
    let next = 0, done = 0;
    await new Promise((resolve, reject) => {
      const workers = [];
      const feed = (w) => {
        if (next < taskList.length) {
          const id = next++;
          w.postMessage({ id, batchIdx: taskList[id].bi, mode: taskList[id].mode, cw: taskList[id].cw, spec: taskList[id].spec, sensorOffset: taskList[id].sensorOffset });
        } else w.postMessage({ stop: true });
      };
      for (let k = 0; k < poolSize; k++) {
        const w = new Worker(__filename, { workerData: { outdir, wasmBuf, trainSpecs, holdSpecs } });
        workers.push(w);
        w.on('message', (msg) => {
          if (msg.hello) { feed(w); return; }
          results[msg.id] = { batchIdx: msg.batchIdx, val: msg.res.val };
          done++;
          if (done === taskList.length) { for (const ww of workers) ww.terminate(); resolve(); }
          else feed(w);
        });
        w.on('error', reject);
      }
    });
    const out = batch.map((b, bi) => ({ b, rs: results.filter((r) => r && r.batchIdx === bi).map((r) => r.val) }));
    return out;
  };

  const report = { bridge_build_id: null, mode4: null, mode5: null, started_at: new Date().toISOString() };
  for (const mode of [4, 5]) {
    const t0 = Date.now();
    let bestCw = new Array(12).fill(0);
    let bestTrain = (await runBatch([{ mode, cw: bestCw, specIdxs: trainSpecs.map((_, i) => i), sensorOffset: 0 }]))[0].rs;
    const mean = (a) => a.reduce((x, y) => x + y, 0) / a.length;
    let bestScore = mean(bestTrain.map((r) => r.reward));
    const initScore = bestScore;
    const history = [{ gen: 0, train_reward_mean: Number(bestScore.toFixed(2)), cw: [...bestCw] }];
    let sigma = 0.22;
    const rng = (() => { let s = 12345 + mode * 999; return () => { s = (s * 1664525 + 1013904223) >>> 0; return s / 4294967296; }; })();
    for (let gen = 1; gen <= 4; gen++) {
      const batch = [];
      for (let o = 0; o < 4; o++) {
        const cand = bestCw.map((v) => Math.max(-2.4, Math.min(2.4, v + sigma * (rng() * 2 - 1) * 2)));
        batch.push({ mode, cw: cand, specIdxs: trainSpecs.map((_, i) => i), sensorOffset: 0 });
      }
      const ev = await runBatch(batch);
      for (const e of ev) {
        const sc = mean(e.rs.map((r) => r.reward));
        if (sc > bestScore) { bestScore = sc; bestCw = e.b.cw; }
      }
      if (gen === 2) sigma *= 0.8;
      history.push({ gen, train_reward_mean: Number(bestScore.toFixed(2)), cw: bestCw.map((v) => Number(v.toFixed(3))) });
    }
    // Paired holdout with fresh sensor noise offset (different from training)
    const hold = await runBatch([
      { mode, cw: new Array(12).fill(0), specIdxs: holdSpecs.map((_, i) => i), sensorOffset: 77_777, holdout: true },
      { mode, cw: bestCw, specIdxs: holdSpecs.map((_, i) => i), sensorOffset: 77_777, holdout: true },
    ]);
    const h0 = hold[0].rs, h1 = hold[1].rs;
    const h0Mean = mean(h0.map((r) => r.reward)), h1Mean = mean(h1.map((r) => r.reward));
    const summary = {
      mode, direct_cw_dim: 12, es_z_fixed_zero: true, generations: 4, offspring_per_gen: 4, train_episodes_per_eval: trainSpecs.length,
      wall_seconds: Number(((Date.now() - t0) / 1000).toFixed(1)),
      train_cw0_reward_mean: Number(initScore.toFixed(2)), train_evolved_reward_mean: Number(bestScore.toFixed(2)),
      holdout_cw0_reward_mean: Number(h0Mean.toFixed(2)), holdout_evolved_reward_mean: Number(h1Mean.toFixed(2)),
      holdout_paired_gain_mean: Number((h1Mean - h0Mean).toFixed(2)),
      holdout_cw0_safety: `${h0.filter(r => r.safety_pass).length}/${h0.length}`, holdout_evolved_safety: `${h1.filter(r => r.safety_pass).length}/${h1.length}`,
      holdout_cw0_obb_col: h0.reduce((s, r) => s + r.collisions, 0), holdout_evolved_obb_col: h1.reduce((s, r) => s + r.collisions, 0),
      holdout_evolved_eff_voyage: `${h1.filter(r => r.effective_voyage).length}/${h1.filter(r => r.voyage_eligible).length}`,
      best_cw: bestCw.map((v) => Number(v.toFixed(4))), history,
      boundary: 'Small-budget feasibility demonstration on 8 synthetic training scenarios and 8 held-out synthetic scenarios; not a substitute for full convergence or real sea trials.',
    };
    if (mode === 4) report.mode4 = summary; else report.mode5 = summary;
    console.log(JSON.stringify(summary, null, 2));
  }
  fs.mkdirSync(path.join(root, 'reports'), { recursive: true });
  fs.writeFileSync(path.join(root, 'reports', 'es_direct_policy_check.json'), JSON.stringify(report, null, 2) + '\n');
  process.exit(0);
} else {
  const { outdir: od, wasmBuf, trainSpecs, holdSpecs } = workerData;
  const { WasmBridge, runEpisode, computeReward } = await import(pathToFileURL(path.join(od, 'evaluator.mjs')).href);
  const { policyBlockFromGene, normalizeGene, defaultPolicyGeneFields } = await import(pathToFileURL(path.join(od, 'genes.mjs')).href);
  const { SEED_CHAMPION_GENE } = await import(pathToFileURL(path.join(od, 'seed_champion.mjs')).href);
  const { V6_PERCEPTION } = await import(pathToFileURL(path.join(od, 'raw_perception.mjs')).href);
  const mod = new WebAssembly.Module(new Uint8Array(wasmBuf));
  const br = new WasmBridge(mod);
  parentPort.postMessage({ hello: true });
  parentPort.on('message', (msg) => {
    if (msg.stop) { process.exit(0); return; }
    const g = normalizeGene({ ...SEED_CHAMPION_GENE, ...defaultPolicyGeneFields(), pol_mode: msg.mode, shield_min_cpa_m: 35 });
    const basePol = policyBlockFromGene(g);
    basePol.cw = msg.cw;
    basePol.z = Array(24).fill(0); // z strictly zero: test direct cw learning only
    const spec = msg.spec;
    const out = runEpisode(br, spec, g, { perception: V6_PERCEPTION, policyOverride: basePol, sensorSeedOffset: msg.sensorOffset });
    parentPort.postMessage({
      id: msg.id,
      batchIdx: msg.batchIdx,
      res: { val: { reward: computeReward(out), safety_pass: out.safety_pass, collisions: out.collisions, effective_voyage: out.effective_voyage, voyage_eligible: out.voyage_eligible } },
    });
  });
}
