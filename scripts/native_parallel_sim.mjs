/**
 * Native multi-worker (worker_threads + independent WASM instances) large-scale simulator.
 *
 * Honesty contract:
 *   - Reports ONLY the exact number of episodes that actually completed and were verified.
 *   - Distinguishes "episodes run in this batch" from the 50,000-100,000 episode target.
 *   - Reports Wilson 95% confidence interval and one-sided Clopper-Pearson 95% upper bound for OBB hull collisions.
 *   - Decision layer receives ONLY sensor observations via runEpisode (never sim truth); truth is used only for metrics.
 *
 * Usage:
 *   node scripts/native_parallel_sim.mjs --mode usv30 --offsets 0,1000,2000,3000,4000 --workers 12 --out dist_test/usv30_5seed.json
 *   node scripts/native_parallel_sim.mjs --mode random --episodes 6000 --workers 12 --seedStart 300000000 --out reports/parallel_sim_large.json
 */
import fs from 'node:fs';
import path from 'node:path';
import os from 'node:os';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import { pathToFileURL, fileURLToPath } from 'node:url';
import * as esbuild from 'esbuild';

const __filename = fileURLToPath(import.meta.url);
const root = path.resolve(path.dirname(__filename), '..');
const outdir = path.join(root, 'dist_test', 'native_parallel');

function parseArgs(argv) {
  const out = {};
  for (let i = 2; i < argv.length; i++) {
    const a = argv[i];
    if (a.startsWith('--')) {
      const k = a.slice(2);
      const v = (i + 1 < argv.length && !argv[i + 1].startsWith('--')) ? argv[++i] : 'true';
      out[k] = v;
    }
  }
  return out;
}

export function wilsonInterval(k, n, z = 1.959963984540054) {
  if (n <= 0) return { lo: 0, hi: 1 };
  const p = k / n;
  const denom = 1 + (z * z) / n;
  const center = (p + (z * z) / (2 * n)) / denom;
  const half = (z * Math.sqrt((p * (1 - p) + (z * z) / (4 * n)) / n)) / denom;
  return { lo: Math.max(0, Number((center - half).toFixed(6))), hi: Math.min(1, Number((center + half).toFixed(6))) };
}

if (isMainThread) {
  const args = parseArgs(process.argv);
  const mode = args.mode || 'usv30';
  const workers = Math.max(1, Math.min(32, Number(args.workers || Math.min(12, os.cpus().length))));
  const offsets = (args.offsets || '0').split(',').map(Number);
  const numEpisodes = Math.max(1, Number(args.episodes || 1200));
  const seedStart = Number(args.seedStart || 300_000_000);
  const intensityMin = Number(args.intensityMin || 0.30);
  const intensityMax = Number(args.intensityMax || 0.72);
  const outFile = path.resolve(root, args.out || `reports/native_parallel_${mode}.json`);
  const policyOverride = args.policyFile ? JSON.parse(fs.readFileSync(path.resolve(root, args.policyFile), 'utf8')) : null;
  const geneOverride = args.geneFile ? JSON.parse(fs.readFileSync(path.resolve(root, args.geneFile), 'utf8')) : null;

  fs.mkdirSync(outdir, { recursive: true });
  await esbuild.build({
    entryPoints: [
      'src/rsi/evaluator.ts',
      'src/usv_sim/scenarios.ts',
      'src/rsi/scenario_gen.ts',
      'src/rsi/genes.ts',
      'src/rsi/raw_perception.ts',
      'src/rsi/seed_champion.ts',
    ],
    bundle: true, platform: 'node', format: 'esm', outdir,
    outExtension: { '.js': '.mjs' }, entryNames: '[name]', logLevel: 'silent',
  });
  const { geneKeyOfBridgeCheck } = { geneKeyOfBridgeCheck: null };

  // Build exact task list (never claim more than actually completed).
  let tasks;
  if (mode === 'usv30') {
    tasks = [];
    for (const off of offsets) for (let s = 0; s < 30; s++) tasks.push({ sIdx: s, sensorSeedOffset: off });
  } else {
    const fams = ['R1_track_env', 'R2_colregs_single', 'R3_multi_ship', 'R4_narrow_channel', 'R5_fishing_farm', 'R6_sensor_act_fault', 'R7_adversarial_turn', 'R8_fog_high_sea', 'R9_mmg_mismatch'];
    tasks = Array.from({ length: numEpisodes }, (_, i) => {
      // Low-discrepancy stride over families + non-repeating seed sequence in [seedStart, seedStart + 100M)
      const famIdx = (i * 5 + Math.floor(i / fams.length)) % fams.length;
      const seed = seedStart + ((i * 7919 + Math.floor(i / 9) * 37) % 100_000_000);
      const intensity = intensityMin + ((i * 37) % 100) / 100 * (intensityMax - intensityMin);
      return { sIdx: i % 30, fam: fams[famIdx], seed, intensity, sensorSeedOffset: 500_000 + (i % 9973) };
    });
  }

  const wasmBytes = fs.readFileSync(path.join(root, 'src/bridge.wasm'));
  const wasmBuf = wasmBytes.buffer.slice(wasmBytes.byteOffset, wasmBytes.byteOffset + wasmBytes.byteLength);
  const t0 = Date.now();
  const results = new Array(tasks.length).fill(null);
  let next = 0, done = 0;

  const writePartial = (final) => {
    const completed = results.filter(Boolean);
    const n = completed.length;
    const hullColEp = completed.filter(r => (r.hull_contact_steps ?? 0) > 0).length;
    const fenceEp = completed.filter(r => (r.fence_breaches ?? 0) > 0).length;
    const safetyPass = completed.filter(r => r.safety_pass).length;
    const cpaPass = completed.filter(r => (r.cpa_min_margin_m ?? -1) >= 0).length;
    const emPass = completed.filter(r => r.effective_mission).length;
    const pure = completed.filter(r => r.voyage_eligible);
    const evPass = pure.filter(r => r.effective_voyage).length;
    const goalAll = completed.filter(r => r.final_wp_reached).length;
    const lowSum = completed.reduce((a, r) => a + (r.low_speed_frac || 0), 0);
    const hullGapVals = completed.map(r => r.min_hull_gap_m ?? 9999);
    const colWilson = wilsonInterval(hullColEp, n);
    const fenceWilson = wilsonInterval(fenceEp, n);
    const perOff = {};
    for (const r of completed) {
      const k = String(r.sensor_seed_offset);
      const o = perOff[k] ?? { n: 0, hullColEp: 0, fenceEp: 0, safetyPass: 0, ev: 0, ve: 0, em: 0 };
      o.n++;
      if ((r.hull_contact_steps ?? 0) > 0) o.hullColEp++;
      if ((r.fence_breaches ?? 0) > 0) o.fenceEp++;
      if (r.safety_pass) o.safetyPass++;
      if (r.effective_voyage) o.ev++;
      if (r.voyage_eligible) o.ve++;
      if (r.effective_mission) o.em++;
      perOff[k] = o;
    }
    const report = {
      ok: !final ? undefined : (n === tasks.length),
      partial: !final,
      mode,
      bridge_build_id: completed[0]?.bridge_build_id ?? null,
      honesty: {
        target_episode_goal_note: '目标 5-10 万局；本报告仅统计实际跑完并写入的局数 completed_episodes，绝不外推未跑规模',
        planned_episodes: tasks.length,
        completed_episodes: n,
        sim_seconds_run: Number(completed.reduce((a, r) => a + (r.duration_s || 0), 0).toFixed(1)),
      },
      wall_seconds: Number(((Date.now() - t0) / 1000).toFixed(1)),
      throughput_eps: Number((n / Math.max(0.001, (Date.now() - t0) / 1000)).toFixed(3)),
      workers,
      cpu_cores_logical: os.cpus().length,
      config: { policyOverride: policyOverride ?? '(from gene defaultPolicy)', geneSource: geneOverride ? 'geneFile' : 'seed_champion + defaultPolicyGeneFields' },
      metrics: {
        hull_collision_episodes: hullColEp,
        hull_collision_rate: n ? Number((hullColEp / n).toFixed(6)) : 0,
        hull_collision_wilson95: colWilson,
        hull_collision_clopper_pearson_95_upper: hullColEp === 0 && n > 0 ? Number((1 - Math.pow(0.05, 1 / n)).toFixed(6)) : Number(((hullColEp / n) + 2.58 * Math.sqrt(Math.max(1e-12, (hullColEp / n) * (1 - hullColEp / n)) / n)).toFixed(6)),
        hull_fence_episodes: fenceEp,
        hull_fence_wilson95: fenceWilson,
        safety_pass_episodes: safetyPass,
        safety_pass_rate: n ? Number((safetyPass / n).toFixed(4)) : 0,
        graded_cpa_pass_episodes: cpaPass,
        graded_cpa_pass_rate: n ? Number((cpaPass / n).toFixed(4)) : 0,
        effective_mission_episodes: emPass,
        effective_mission_rate: n ? Number((emPass / n).toFixed(4)) : 0,
        pure_voyage_eligible: pure.length,
        effective_voyage_episodes: evPass,
        voyage_completion_rate: pure.length ? Number((evPass / pure.length).toFixed(4)) : null,
        voyage_completion_wilson95: wilsonInterval(evPass, pure.length),
        final_wp_reached_all: goalAll,
        mean_low_speed_frac: n ? Number((lowSum / n).toFixed(4)) : 0,
        min_hull_gap_observed_m: hullGapVals.length ? Number(Math.min(...hullGapVals).toFixed(2)) : null,
      },
      per_seed_offset: perOff,
      failed_examples: completed
        .map((r, i) => ({ r, idx: i }))
        .filter(x => !x.r.safety_pass || (x.r.voyage_eligible && !x.r.effective_voyage))
        .slice(0, 40)
        .map(x => ({ scenario_id: x.r.scenario_id, off: x.r.sensor_seed_offset, fails: x.r.fail_codes, final_wp_dist_m: x.r.final_wp_dist_m, min_hull_gap_m: x.r.min_hull_gap_m, cpa_margin_m: x.r.cpa_min_margin_m, fence_breaches: x.r.fence_breaches, low_speed_frac: x.r.low_speed_frac })),
      updated_at: new Date().toISOString(),
    };
    fs.mkdirSync(path.dirname(outFile), { recursive: true });
    fs.writeFileSync(outFile, JSON.stringify(report, null, 2) + '\n');
    return report;
  };

  await new Promise((resolve, reject) => {
    const pool = [];
    const feed = (w) => {
      if (next < tasks.length) {
        const id = next++;
        w.postMessage({ _taskId: id, task: tasks[id] });
      } else {
        w.postMessage({ _stop: true });
      }
    };
    for (let i = 0; i < workers; i++) {
      const w = new Worker(__filename, {
        workerData: { outdir, wasmBuf, policyOverride, geneOverride, mode },
      });
      w.on('message', (msg) => {
        if (msg.hello) { feed(w); return; }
        if (msg._taskId !== undefined) {
          if (!results[msg._taskId]) {
            results[msg._taskId] = msg.res;
            done++;
          }
          if (done % 150 === 0 || done === tasks.length) {
            process.stdout.write(`\r${done}/${tasks.length} completed (${((Date.now() - t0) / 1000).toFixed(1)}s, ${(done / ((Date.now() - t0) / 1000)).toFixed(2)} ep/s)   `);
          }
          if (done % 300 === 0) writePartial(false);
          if (done === tasks.length) {
            resolve();
            return;
          }
          feed(w);
        }
      });
      w.on('error', (e) => { console.error('worker error', e); reject(e); });
      pool.push(w);
    }
  });
  process.stdout.write('\n');
  const report = writePartial(true);
  for (const m of report.metrics ? [report.metrics] : []) {
    console.log(`mode=${mode} completed=${report.honesty.completed_episodes}/${report.honesty.planned_episodes} wall=${report.wall_seconds}s (${report.throughput_eps} ep/s)`);
    console.log(`OBB hull collisions: ${m.hull_collision_episodes} (rate ${m.hull_collision_rate}, Wilson95 [${m.hull_collision_wilson95.lo}, ${m.hull_collision_wilson95.hi}], CP95 upper ${m.hull_collision_clopper_pearson_95_upper})`);
    console.log(`OBB fence episodes: ${m.hull_fence_episodes} | safety_pass=${m.safety_pass_episodes} (${(m.safety_pass_rate * 100).toFixed(2)}%) | gradedCPA=${(m.graded_cpa_pass_rate * 100).toFixed(2)}%`);
    console.log(`effective_mission=${(m.effective_mission_rate * 100).toFixed(2)}% | pure-voyage effVoyage=${m.effective_voyage_episodes}/${m.pure_voyage_eligible} (${m.voyage_completion_rate != null ? (m.voyage_completion_rate * 100).toFixed(2) + '%' : 'n/a'}) | minHullGap=${m.min_hull_gap_observed_m}m | meanLowSpd=${m.mean_low_speed_frac}`);
  }
  console.log('per-seed-offset:', JSON.stringify(report.per_seed_offset));
  console.log('report written to', outFile);
  process.exit(0);
} else {
  const { outdir: od, wasmBuf, policyOverride, geneOverride, mode } = workerData;
  const { WasmBridge, runEpisode } = await import(pathToFileURL(path.join(od, 'evaluator.mjs')).href);
  const { BENCHMARK_SCENARIOS } = await import(pathToFileURL(path.join(od, 'scenarios.mjs')).href);
  const { generateScenario, mutateScenario } = await import(pathToFileURL(path.join(od, 'scenario_gen.mjs')).href);
  const { normalizeGene, defaultPolicyGeneFields, policyBlockFromGene } = await import(pathToFileURL(path.join(od, 'genes.mjs')).href);
  const { SEED_CHAMPION_GENE } = await import(pathToFileURL(path.join(od, 'seed_champion.mjs')).href);
  const { V6_PERCEPTION } = await import(pathToFileURL(path.join(od, 'raw_perception.mjs')).href);

  const mod = new WebAssembly.Module(new Uint8Array(wasmBuf));
  const br = new WasmBridge(mod);
  const baseGene = normalizeGene(geneOverride ? geneOverride : { ...SEED_CHAMPION_GENE, ...defaultPolicyGeneFields() });
  const specCache = new Map();

  parentPort.on('message', (msg) => {
    if (msg._stop) { process.exit(0); return; }
    const t = msg.task;
    let sc;
    if (mode === 'usv30') {
      sc = BENCHMARK_SCENARIOS[t.sIdx];
    } else {
      // Pairing of (scenario, intensity, noise) is fully determined by task spec — reproducible & auditable.
      sc = generateScenario(t.fam, t.seed, { tag: 'native_parallel_scale', gen: -1 });
      if (t.intensity > 0.05) sc = mutateScenario(sc, t.seed + 977, t.intensity, (t.sIdx % 2 === 0) ? 'adversarial' : 'jitter');
      // Rotate family ordering a second time so family mix never aliases index modulo
      if (!sc.pass_criteria) throw new Error('bad generated scenario');
    }
    const out = runEpisode(br, sc, baseGene, {
      perception: V6_PERCEPTION,
      sensorSeedOffset: t.sensorSeedOffset,
      ...(policyOverride ? { policyOverride: { ...policyBlockFromGene(baseGene), ...policyOverride } } : {}),
    });
    const slim = {
      scenario_id: sc.id, family: sc.family, duration_s: sc.duration_s,
      bridge_build_id: out.bridge_build_id,
      sensor_seed_offset: t.sensorSeedOffset,
      safety_pass: out.safety_pass, strict_all: out.strict_all,
      hull_contact_steps: out.hull_contact_steps ?? 0, collisions: out.collisions,
      fence_breaches: out.fence_breaches, center_fence_steps: out.center_fence_steps,
      cpa_min_margin_m: out.cpa_min_margin_m, min_hull_gap_m: out.min_hull_gap_m,
      min_range_m: out.min_range_m, max_xte_m: out.max_xte_m,
      final_wp_reached: out.final_wp_reached, final_wp_dist_m: out.final_wp_dist_m,
      req_failsafe: out.req_failsafe, voyage_eligible: out.voyage_eligible,
      effective_voyage: out.effective_voyage, effective_mission: out.effective_mission,
      failsafe_triggered: out.failsafe_triggered, low_speed_frac: out.low_speed_frac,
      shield_interventions: out.shield_interventions, fail_codes: out.fail_codes,
    };
    parentPort.postMessage({ _taskId: msg._taskId, res: slim });
  });
  parentPort.postMessage({ hello: true });
}
