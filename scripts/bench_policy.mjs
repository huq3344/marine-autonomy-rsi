import fs from 'node:fs';
import * as esbuild from 'esbuild';
await esbuild.build({
  entryPoints: ['src/rsi/evaluator.ts', 'src/rsi/genes.ts', 'src/rsi/scenario_gen.ts'],
  bundle: true, platform: 'node', format: 'esm', outdir: 'dist_test', outExtension: { '.js': '.mjs' }, entryNames: '[name]',
});
const { WasmBridge, runEpisode } = await import('../dist_test/evaluator.mjs');
const { baseGene } = await import('../dist_test/genes.mjs');
const { generateScenario, FAMILIES } = await import('../dist_test/scenario_gen.mjs');
const wasmBytes = fs.readFileSync('wasm/target/wasm32-unknown-unknown/release/marine_wasm_bridge.wasm');
const mod = new WebAssembly.Module(wasmBytes);
console.log('wasm size KB', (wasmBytes.length / 1024).toFixed(1));

const specs = FAMILIES.map((f, i) => generateScenario(f, 31_000_000 + i * 101));
const usvLike = specs;

function runSet(label, policyOverride, gene = baseGene()) {
  const br = new WasmBridge(mod);
  let safety = 0, goal = 0, strict = 0, interv = 0, wall = 0;
  const t0 = Date.now();
  for (const sc of usvLike) {
    const r = runEpisode(br, sc, gene, { policyOverride });
    safety += r.safety_pass ? 1 : 0; goal += r.final_wp_reached ? 1 : 0; strict += r.strict_all ? 1 : 0;
    interv += r.shield_interventions ?? 0; wall += r.wall_ms;
  }
  console.log(`${label.padEnd(28)} safety=${safety}/9 goal=${goal}/9 strict=${strict}/9 interv=${interv} totalWall=${((Date.now() - t0)/1000).toFixed(2)}s epWallAvg=${(wall/9).toFixed(0)}ms`);
}

runSet('baseline (no policy)', { enabled: false });
runSet('cost_weights + shield r=2', { enabled: true, mode: 2, z: Array(12).fill(0), cost_scale: [1, 1, 1, 1], use_shield: true, replan_every: 2, shield_min_cpa_m: 45, shield_hold_ms: 8000 });
runSet('mlp_weight z=0 + shield r=2', { enabled: true, mode: 0, z: Array(12).fill(0), cost_scale: [1, 1, 1, 1], use_shield: true, replan_every: 2, shield_min_cpa_m: 45, shield_hold_ms: 8000 });
runSet('mlp_weight rand + shield r=2', { enabled: true, mode: 0, z: [0.8, -0.6, 0.4, 0.5, -0.3, 0.7, -0.5, 0.2, 0.6, -0.4, 0.3, -0.2], cost_scale: [1.2, 1.1, 1.0, 0.9], use_shield: true, replan_every: 2, shield_min_cpa_m: 50, shield_hold_ms: 8000 });
runSet('mlp_weight rand + shield r=3', { enabled: true, mode: 0, z: [0.8, -0.6, 0.4, 0.5, -0.3, 0.7, -0.5, 0.2, 0.6, -0.4, 0.3, -0.2], cost_scale: [1.2, 1.1, 1.0, 0.9], use_shield: true, replan_every: 3, shield_min_cpa_m: 50, shield_hold_ms: 8000 });
runSet('mlp_cand + shield r=2', { enabled: true, mode: 1, z: [0.5, -0.4, 0.3, 0.2, -0.6, 0.4, -0.3, 0.1, 0.5, -0.2, 0.4, -0.1], cost_scale: [1, 1, 1, 1], use_shield: true, replan_every: 2, shield_min_cpa_m: 50, shield_hold_ms: 8000 });
runSet('mlp_weight NO SHIELD r=2', { enabled: true, mode: 0, z: [1.5, -1.2, 0.8, 1.0, -0.9, 1.4, -1.1, 0.6, 1.2, -0.8, 0.9, -0.5], cost_scale: [0.5, 1.8, 0.6, 0.4], use_shield: false, replan_every: 2, shield_min_cpa_m: 50, shield_hold_ms: 8000 });
