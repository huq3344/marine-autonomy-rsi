import fs from 'node:fs';
import { WasmBridge, runEpisode } from '../dist_test/hull_cjs/rsi/evaluator.mjs';
import { BENCHMARK_SCENARIOS } from '../dist_test/hull_cjs/usv_sim/scenarios.mjs';
import * as H from '../dist_test/hull_cjs/rsi/hull_metrics.mjs';
import { DEFAULT_VESSEL_PARAMS as P } from '../dist_test/hull_cjs/usv_sim/physics.mjs';
const mod = new WebAssembly.Module(fs.readFileSync('src/bridge.wasm'));
const pol = process.argv[2] ? JSON.parse(process.argv[2]) : { enabled: true, mode: 0, use_shield: true, shield_min_cpa_m: 40, shield_hold_ms: 4000, cost_scale: [1, 1, 1, 1], z: Array(12).fill(0), use_gru: true };
const off = Number(process.argv[3] || 0);
for (let s = 0; s < 30; s++) {
  const br = new WasmBridge(mod), sc = BENCHMARK_SCENARIOS[s];
  const gaps = new Array(sc.targets.length).fill(Infinity);
  let hullFence = 0, lowSpdN = 0, ctrlN = 0, tSpdSum = 0;
  const reqF = !!sc.pass_criteria.require_failsafe_trigger;
  const res = runEpisode(br, sc, undefined, {
    policyOverride: pol, perception: { enabled: true, mode: 'raw_plots', vision_v2_enabled: true }, sensorSeedOffset: off,
    onStep: ({ i, state, targets }) => {
      if (i % 5 === 0 && !reqF && state.sim_time_s > 5 && state.sim_time_s < sc.duration_s - 5) { ctrlN++; tSpdSum += state.sog_ms; if (state.sog_ms < 0.45 * sc.target_speed_ms) lowSpdN++; }
      const own = { north_m: state.north_m, east_m: state.east_m, heading_rad: state.heading_rad, length_m: P.length_m, beam_m: P.beam_m };
      targets.forEach((t, k) => { const sep = H.hullSeparation(own, { north_m: t.north_m, east_m: t.east_m, heading_rad: t.heading_rad, length_m: t.length_m || 12, beam_m: t.beam_m || 4 }); if (sep.gap_m < gaps[k]) gaps[k] = sep.gap_m; });
      for (const poly of sc.no_go_zones) if (H.obbIntersectsPolygon(own, poly.vertices)) hullFence++;
    },
  });
  const minGap = Math.min(...gaps, 999);
  const openFloor = Math.min(...sc.targets.map(t => 16 + 0.4 * (t.length_m || 12)), 999);
  console.log(`#${String(s).padStart(2)} minHullGap=${minGap.toFixed(1)} openFloor=${openFloor.toFixed(1)} hullFence=${hullFence} goal=${res.final_wp_reached} safeOld=${res.safety_pass} minCtr=${res.min_range_m} lowSpdFrac=${(lowSpdN / Math.max(1, ctrlN)).toFixed(3)} meanSog=${(tSpdSum / Math.max(1, ctrlN)).toFixed(2)} fsTrig=${res.failsafe_triggered}`);
}
