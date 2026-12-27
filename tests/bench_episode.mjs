import fs from 'node:fs';
import { WasmBridge, runEpisode, emptyAcc, pushAcc, accSummary } from '../src/rsi/evaluator.ts';
import { generateScenario, mutateScenario, FAMILIES } from '../src/rsi/scenario_gen.ts';
import { baseGene } from '../src/rsi/genes.ts';
import { BENCHMARK_SCENARIOS } from '../src/usv_sim/scenarios.ts';

const wasmBytes = fs.readFileSync('src/bridge.wasm');
const mod = new WebAssembly.Module(wasmBytes);
const br = new WasmBridge(mod);
const champ = JSON.parse(fs.readFileSync('C:/Users/Administrator/Downloads/openpilot-1.0/marine-autonomy/lab/results/rsi/full_champion.json', 'utf8')).gene;

const specs = FAMILIES.slice(0, 6).map((f, i) => generateScenario(f, 6500000 + i * 13));
const t0 = Date.now();
let sumMs = 0;
const acc = emptyAcc();
for (let i = 0; i < 12; i++) {
  const sc = i < 6 ? specs[i] : BENCHMARK_SCENARIOS[i - 6];
  const r = runEpisode(br, sc, champ);
  sumMs += r.wall_ms;
  pushAcc(acc, r);
  console.log(`${sc.id} ${sc.family} safety=${r.safety_pass} strict=${r.strict_all} goal=${r.final_wp_reached} minR=${r.min_range_m} xte=${r.max_xte_m} wall=${r.wall_ms}ms`);
}
console.log('avg episode ms:', (sumMs / 12).toFixed(1), 'total wall ms:', Date.now() - t0, 'summary:', JSON.stringify(accSummary(acc)).slice(0, 200));
