import fs from 'node:fs';
import * as esbuild from 'esbuild';
await esbuild.build({
  entryPoints: ['src/rsi/evaluator.ts', 'src/rsi/genes.ts', 'src/rsi/scenario_gen.ts', 'src/rsi/vessel_models.ts'],
  bundle: true, platform: 'node', format: 'esm', outdir: 'dist_test', outExtension: { '.js': '.mjs' }, entryNames: '[name]',
});
const { WasmBridge, runEpisode } = await import('../dist_test/evaluator.mjs');
const { baseGene } = await import('../dist_test/genes.mjs');
const { generateScenario, FAMILIES } = await import('../dist_test/scenario_gen.mjs');
const { runAllHullIdentifications, VESSEL_PROFILES } = await import('../dist_test/vessel_models.mjs');

console.log('=== 1. Hull turning-circle identification (Nomoto KT LS) ===');
const idReports = runAllHullIdentifications();
for (const r of idReports) {
  console.log(`${r.profile_id.padEnd(16)} K ${r.truth_K}→${r.identified.K} (err ${r.K_err_pct}%)  T ${r.truth_T}→${r.identified.T} (err ${r.T_err_pct}%)  R2=${r.identified.r2_yaw_fit}  D_turn=${r.tactical_diameter_m}m`);
}
fs.writeFileSync('dist_test/hull_id_report.json', JSON.stringify(idReports, null, 2));

console.log('=== 2. Perception modes (policy+shield champion-default gene) on 9 families ===');
const mod = new WebAssembly.Module(fs.readFileSync('src/bridge.wasm'));
const gene = baseGene();
const specs = FAMILIES.map((f, i) => generateScenario(f, 51_000_000 + i * 137));
const modes = [
  ['direct baseline (v6 no policy)', undefined, { enabled: false }, undefined],
  ['direct policy+shield', undefined, undefined, undefined],
  ['raw_plots -> TrackManager -> policy+shield', { enabled: true, mode: 'raw_plots' }, undefined, undefined],
  ['NMEA0183/N2K -> SensorFeed -> TrackManager -> shield', { enabled: true, mode: 'nmea' }, undefined, undefined],
  ['raw_plots + 12m hull (cross-hull)', { enabled: true, mode: 'raw_plots' }, undefined, VESSEL_PROFILES[1].params],
];
for (const [label, perc, polOvr, vp] of modes) {
  const t0 = Date.now();
  let s = 0, g = 0, st = 0, col = 0, bad = 0, shInt = 0;
  for (const sc of specs) {
    const br = new WasmBridge(mod);
    const r = runEpisode(br, sc, gene, { perception: perc, policyOverride: polOvr, vesselParams: vp });
    s += r.safety_pass ? 1 : 0; g += r.final_wp_reached ? 1 : 0; st += r.strict_all ? 1 : 0;
    if (r.collisions > 0) col++;
    bad = Math.max(bad, r.perc_bad_frames ?? 0);
    shInt += r.shield_interventions ?? 0;
  }
  console.log(`${label.padEnd(48)} safety=${s}/9 goal=${g}/9 strict=${st}/9 colEp=${col} badNMEA=${bad} shieldInt=${shInt} wall=${((Date.now()-t0)/1000).toFixed(1)}s`);
}
