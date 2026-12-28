import fs from 'node:fs';
import path from 'node:path';
import { pathToFileURL } from 'node:url';
import * as esbuild from 'esbuild';

const root = process.cwd();
const outdir = path.join(root, 'dist_test', 'diag_usv30');
fs.mkdirSync(outdir, { recursive: true });
await esbuild.build({
  entryPoints: ['src/rsi/evaluator.ts', 'src/usv_sim/scenarios.ts'],
  bundle: true, platform: 'node', format: 'esm', outdir,
  outExtension: { '.js': '.mjs' }, entryNames: '[name]', logLevel: 'silent',
});
const { WasmBridge, runEpisode } = await import(pathToFileURL(path.join(outdir, 'evaluator.mjs')).href);
const { BENCHMARK_SCENARIOS } = await import(pathToFileURL(path.join(outdir, 'scenarios.mjs')).href);
const gene = JSON.parse(fs.readFileSync(path.join(root, 'dist_test/champ_gene.json'), 'utf8'));
const indices = (process.argv[2] || '19').split(',').map(Number);
const policyOverride = process.argv[3] ? JSON.parse(process.argv[3]) : undefined;
const rawConfig = process.argv[4] ? JSON.parse(process.argv[4]) : undefined;
const mod = new WebAssembly.Module(fs.readFileSync(path.join(root, 'src/bridge.wasm')));

for (const idx of indices) {
  const br = new WasmBridge(mod);
  const sc = BENCHMARK_SCENARIOS[idx];
  const lines = [];
  let baseSteps = 0, nSteps = 0, lowSpdSteps = 0, sumThr = 0, nThr = 0, satSteps = 0;
  const res = runEpisode(br, sc, gene, {
    perception: { enabled: true, mode: 'raw_plots', vision_v2_enabled: true },
    ...(policyOverride !== undefined ? { policyOverride } : {}),
    ...(rawConfig ? { rawConfig } : {}),
    onStep: ({ i, time_s, state, lastResp }) => {
      if (i % 5 === 0) {
        nSteps++;
        if (lastResp.shield_using_baseline) baseSteps++;
        if (state.sog_ms < 0.5 * sc.target_speed_ms) lowSpdSteps++;
        sumThr += lastResp.thrust_pct || 0; nThr++;
      }
      if (i % 100 === 0 || i === Math.floor(sc.duration_s / 0.02) - 5) {
        const wp = sc.waypoints[sc.waypoints.length - 1];
        const dFin = Math.hypot(wp.north_m - state.north_m, wp.east_m - state.east_m);
        lines.push(`t=${time_s.toFixed(0).padStart(3)} N=${state.north_m.toFixed(0).padStart(4)} E=${state.east_m.toFixed(0).padStart(4)} wp=${lastResp.wp_index} dFin=${dFin.toFixed(0).padStart(3)} sog=${state.sog_ms.toFixed(2)} hdg=${(((state.heading_rad * 180 / Math.PI) % 360 + 360) % 360).toFixed(0).padStart(3)} desH=${(lastResp.desired_heading_deg || 0).toFixed(0).padStart(3)} desS=${(lastResp.desired_speed_ms || 0).toFixed(2)} thr=${(lastResp.thrust_pct || 0).toFixed(0).padStart(3)} rud=${(lastResp.rudder_deg || 0).toFixed(0).padStart(3)} base=${lastResp.shield_using_baseline ? 1 : 0} bS=${(lastResp.baseline_desired_speed_ms || 0).toFixed(1)} why=${lastResp.shield_reason || '-'} rule=${lastResp.rule || '-'} xte=${(lastResp.xte_m || 0).toFixed(0)}`);
      }
    },
  });
  console.log(`\n=== #${idx} ${sc.id} dur=${sc.duration_s} cruise=${sc.target_speed_ms} finalGoal=${res.final_wp_reached} dFin=${res.final_wp_dist_m} safety=${res.safety_pass} fails=${res.fail_codes} baseFrac=${(baseSteps / nSteps).toFixed(2)} lowSpdFrac=${(lowSpdSteps / nSteps).toFixed(2)} meanThr=${(sumThr / nThr).toFixed(0)}% ===`);
  console.log(lines.join('\n'));
}
