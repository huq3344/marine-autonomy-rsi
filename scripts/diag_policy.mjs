import fs from 'node:fs';
const { WasmBridge, runEpisode } = await import('../dist_test/evaluator.mjs');
const { baseGene } = await import('../dist_test/genes.mjs');
const { generateScenario, FAMILIES } = await import('../dist_test/scenario_gen.mjs');
const mod = new WebAssembly.Module(fs.readFileSync('wasm/target/wasm32-unknown-unknown/release/marine_wasm_bridge.wasm'));
const specs = FAMILIES.map((f, i) => generateScenario(f, 31_000_000 + i * 101));
console.log('env keys sample:', JSON.stringify(specs[0].env));
for (let i = 0; i < 4; i++) {
  for (const [lbl, pol] of [
    ['base', { enabled: false }],
    ['shieldAH', { enabled: true, mode: 2, z: Array(12).fill(0), cost_scale: [1,1,1,1], use_shield: true, replan_every: 2, shield_min_cpa_m: 45, shield_hold_ms: 8000 }],
  ]) {
    const br = new WasmBridge(mod);
    const r = runEpisode(br, specs[i], baseGene(), { policyOverride: pol });
    console.log(i, specs[i].family, 'cruise', specs[i].target_speed_ms, 'dur', specs[i].duration_s, 'wps', specs[i].waypoints.length, lbl, JSON.stringify({ goal: r.final_wp_reached, fwpDist: r.final_wp_dist_m, wpEnd: r.wp_index_end, route: r.route_completion, minR: r.min_range_m, maxX: r.max_xte_m, shBaseSteps: r.shield_baseline_steps }));
  }
}
