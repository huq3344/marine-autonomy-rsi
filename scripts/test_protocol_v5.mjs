// Protocol v5 test suite:
//  1) GRU h=64 embedded in WASM bridge (gru_predict + online step pred_path wiring)
//  2) Local PPO-pretrained weight policy as exact z=0 ES centre + small bounded ES subspace
//  3) Shield intervention small penalty in fitness (capped, dominated by collision penalty)
//  4) vision_v2 appearance / LightColor pattern / day_shape fusion + fishing-status arbitration
//  5) Bearing-only light observations NEVER inject fake range tracks into TrackManager
//  6) RawPlotGenerator vision_v2 RNG isolation (radar/AIS CRN sequence unchanged)
import fs from 'node:fs';
import assert from 'node:assert/strict';
import * as esbuild from 'esbuild';

const root = new URL('..', import.meta.url).pathname.replace(/^\/([A-Za-z]:)/, '$1');
process.chdir(root);

await esbuild.build({
  entryPoints: ['src/rsi/evaluator.ts', 'src/rsi/genes.ts', 'src/rsi/scenario_gen.ts', 'src/rsi/raw_perception.ts'],
  bundle: true, platform: 'node', format: 'esm', outdir: 'dist_test/v5', outExtension: { '.js': '.mjs' }, entryNames: '[name]',
  logLevel: 'silent',
});

const { WasmBridge, runEpisode, computeReward, SHIELD_INTERVENTION_PENALTY, SHIELD_INTERVENTION_PENALTY_CAP } = await import('../dist_test/v5/evaluator.mjs');
const { baseGene, policyBlockFromGene, ppoOriginPolicyFields, fullLabConfig } = await import('../dist_test/v5/genes.mjs');
const { generateScenario, FAMILIES } = await import('../dist_test/v5/scenario_gen.mjs');
const { RawPlotGenerator, DEFAULT_PERCEPTION } = await import('../dist_test/v5/raw_perception.mjs');

const wasmBytes = fs.readFileSync(`${root}/src/bridge.wasm`);
const mod = new WebAssembly.Module(wasmBytes);
const rawInst = await WebAssembly.instantiate(mod, {});
const rawEx = rawInst.exports, enc = new TextEncoder(), dec = new TextDecoder();
function rawCall(obj) {
  const bytes = enc.encode(JSON.stringify(obj));
  new Uint8Array(rawEx.memory.buffer, rawEx.in_ptr(), bytes.length).set(bytes);
  const n = rawEx.call_handle(bytes.length);
  return JSON.parse(dec.decode(new Uint8Array(rawEx.memory.buffer, rawEx.out_ptr(), n)));
}

let passed = 0;
const checks = [];
function ok(cond, msg) {
  assert.ok(cond, msg);
  passed++;
  checks.push(msg);
  console.log(`  [PASS] ${msg}`);
}

// ---------------- Reference PPO MLP forward (f32 semantics) ----------------
function parsePpoMlp(path) {
  const txt = fs.readFileSync(path, 'utf8');
  const rest = txt.split('policy_begin')[1].split('value_begin')[0];
  const lines = rest.split('\n').map((l) => l.trim()).filter(Boolean);
  const dims = lines[0].split(/\s+/).slice(1).map(Number);
  const ws = [], bs = [];
  for (let l = 0; l < dims.length - 1; l++) {
    const wi = 1 + l * 2, bi = 2 + l * 2;
    assert.equal(lines[wi][0], 'w');
    assert.equal(lines[bi][0], 'b');
    ws.push(lines[wi].slice(2).trim().split(/\s+/).map(Number));
    bs.push(lines[bi].slice(2).trim().split(/\s+/).map(Number));
  }
  return { dims, ws, bs };
}
function mlpForwardF32(mlp, input) {
  let x = input.map((v) => Math.fround(v));
  for (let l = 0; l < mlp.ws.length; l++) {
    const fanIn = mlp.dims[l], fanOut = mlp.dims[l + 1];
    const y = mlp.bs[l].map((v) => Math.fround(v));
    for (let i = 0; i < fanIn; i++) {
      const xi = x[i], off = i * fanOut;
      for (let j = 0; j < fanOut; j++) y[j] = Math.fround(y[j] + Math.fround(xi * Math.fround(mlp.ws[l][off + j])));
    }
    if (l + 1 < mlp.ws.length) for (let j = 0; j < y.length; j++) if (!(y[j] > 0)) y[j] = 0;
    x = y;
  }
  return x;
}

console.log('== 1. PPO pretrained policy as ES z=0 base ==');
const ppoMlp = parsePpoMlp(`${root}/wasm/assets/ppo_weight_seed.txt`);
rawCall({ type: 'set_policy', enabled: true, mode: 1, use_shield: true, z: Array(12).fill(0), use_ppo_base: true, use_gru: true });
const ctx12 = [0.42, -0.31, 0.55, 0.18, -0.22, 0.64, 0.12, 0.09, -0.15, 0.28, 0.37, -0.06];
const probePpo0 = rawCall({ type: 'policy_probe', ctx: ctx12 });
const refPpo0 = mlpForwardF32(ppoMlp, ctx12);
assert.equal(probePpo0.ok, true);
const maxPpoErr = Math.max(...refPpo0.map((v, i) => Math.abs(v - probePpo0.raw[i])));
ok(probePpo0.use_ppo_base === true && maxPpoErr < 2e-4, `z=0, use_ppo_base=true matches embedded PPO file forward (max_err=${maxPpoErr.toExponential(2)})`);

rawCall({ type: 'set_policy', enabled: true, mode: 1, use_shield: true, z: Array(12).fill(0), use_ppo_base: false, use_gru: true });
const probeRand0 = rawCall({ type: 'policy_probe', ctx: ctx12 });
const randDiff = Math.max(...refPpo0.map((v, i) => Math.abs(v - probeRand0.raw[i])));
ok(probeRand0.use_ppo_base === false && randDiff > 1e-3, `use_ppo_base=false uses legacy random ES base (max diff vs PPO = ${randDiff.toFixed(4)})`);

const zSmall = Array(12).fill(0); zSmall[2] = 0.35;
rawCall({ type: 'set_policy', enabled: true, mode: 1, use_shield: true, z: zSmall, use_ppo_base: true, use_gru: true });
const probeZ = rawCall({ type: 'policy_probe', ctx: ctx12 });
const zDiff = Math.max(...refPpo0.map((v, i) => Math.abs(v - probeZ.raw[i])));
ok(zDiff > 1e-5 && zDiff < 0.5, `nonzero z perturbs locally around PPO base (max delta=${zDiff.toFixed(5)})`);

console.log('== 2. GRU h=64 embedded and wired to brain.predictor ==');
const gene = baseGene();
const pbGene = policyBlockFromGene(gene);
ok(pbGene.use_gru === true && pbGene.use_ppo_base === true, 'policyBlockFromGene defaults use_gru/use_ppo_base to true');
const pbOff = policyBlockFromGene({ ...gene, use_gru: 0, use_ppo_base: 0 });
ok(pbOff.use_gru === false && pbOff.use_ppo_base === false, 'gene flags use_gru=0 / use_ppo_base=0 disable GRU / PPO base');

const resetBase = {
  type: 'reset', origin: [31.0, 122.0], waypoints: [[31.0, 122.0], [31.01, 122.005]],
  cruise_speed_ms: 5.0, config: fullLabConfig(gene),
  policy: { ...pbGene, enabled: true, mode: 1, use_shield: true, z: Array(12).fill(0) },
};
rawCall({ ...resetBase });
const st = rawCall({ type: 'policy_status' });
ok(st.gru_loaded === true && st.gru_hdim === 64 && st.use_gru === true, `policy_status reports gru_loaded=true, gru_hdim=64 (use_gru=${st.use_gru})`);

const straightSamples = Array.from({ length: 12 }, (_, i) => [i * 10, 0, 5.0, 0.0, 90]);
const turnSamples = Array.from({ length: 12 }, (_, i) => {
  const th = (10 * i) * Math.PI / 180;
  return [40 * Math.sin(th), 40 * (1 - Math.cos(th)), 5 * Math.cos(th + 0.2), 5 * Math.sin(th + 0.2), 90 + 10 * i];
});
const gp = rawCall({ type: 'gru_predict', own_hdg_deg: 90, samples: turnSamples });
ok(gp.ok && gp.hdim === 64 && gp.seq_len === 12 && gp.path_5s_n === 12 && gp.probs.length === 3, 'gru_predict returns 12-point 5s path and 3 mode probabilities');
ok(gp.path_5s.every((p) => p.every(Number.isFinite)), 'gru_predict path offsets are finite');

// End-to-end episode with GRU vs CV-only on a crossing family scenario
const crossSpec = generateScenario(FAMILIES[0], 31_000_555);
const brCv = new WasmBridge(mod);
const brGru = new WasmBridge(mod);
const t0 = Date.now();
const rCv = runEpisode(brCv, crossSpec, gene, { policyOverride: { ...pbGene, enabled: true, mode: 1, use_shield: true, z: Array(12).fill(0), use_gru: false, use_ppo_base: true } });
const tCv = Date.now() - t0;
const t1 = Date.now();
const rGru = runEpisode(brGru, crossSpec, gene, { policyOverride: { ...pbGene, enabled: true, mode: 1, use_shield: true, z: Array(12).fill(0), use_gru: true, use_ppo_base: true } });
const tGru = Date.now() - t1;
ok(Number.isFinite(rGru.reward ?? 0) && Number.isFinite(rGru.min_range_m) && tGru < Math.max(15000, tCv * 6), `runEpisode with GRU h64 + PPO base completes cleanly (cvWall=${tCv}ms, gruWall=${tGru}ms, minRange CV=${rCv.min_range_m.toFixed(0)}m vs GRU=${rGru.min_range_m.toFixed(0)}m)`);

// Online step reports gru_enabled=true, gru_hdim=64 and populates target history keys
let stepLast = null;
for (let i = 0; i < 30; i++) {
  stepLast = rawCall({
    type: 'step', ts_ms: 1000 + i * 200, dt_s: 0.1, link_ok: true, cruise_speed_ms: 5, visibility_nm: 5,
    own: { lat: 31.0, lon: 122.0, heading_deg: 45, cog_deg: 45, sog_ms: 4.5, stw_ms: 4.6, rudder_deg: 0, gnss_valid: true },
    observations: [{ source: 'ais', mmsi: 413000001, lat: 31.006 - i * 0.000003, lon: 122.006 - i * 0.000004, sog_ms: 3.5, cog_deg: 225, heading_deg: 225, confidence: 0.95 }],
  });
}
ok(stepLast.gru_enabled === true && stepLast.gru_hdim === 64 && stepLast.gru_track_keys >= 1, `step response wires GRU h64 predictor with active target history (keys=${stepLast.gru_track_keys})`);

console.log('== 3. Shield intervention small penalty ==');
const baseR = {
  collisions: 0, fence_breaches: 0, safety_pass: true, strict_all: true, final_wp_reached: true,
  route_completion: 1, final_wp_dist_m: 0, sc_min_cpa_m: 40, min_range_m: 300, sc_max_xte_m: 100, max_xte_m: 10,
  expected_rule: '', rule_cited: true, fail_codes: [], rudder_sat_count: 0, shield_interventions: 0,
};
const r0 = computeReward(baseR);
const r5 = computeReward({ ...baseR, shield_interventions: 5 });
const r10 = computeReward({ ...baseR, shield_interventions: 10 });
const r50 = computeReward({ ...baseR, shield_interventions: 50 });
const rCol = computeReward({ ...baseR, collisions: 1 });
ok(Math.abs((r0 - r5) - 5 * SHIELD_INTERVENTION_PENALTY) < 1e-6, `5 shield interventions cost exactly ${5 * SHIELD_INTERVENTION_PENALTY} points (${r0} -> ${r5})`);
ok(Math.abs((r0 - r50) - SHIELD_INTERVENTION_PENALTY_CAP) < 1e-6, `intervention penalty capped at ${SHIELD_INTERVENTION_PENALTY_CAP}`);
ok(r0 - rCol > 200, 'collision penalty (-220) dominates intervention penalty (>7x)');

console.log('== 4 & 5. Bridge vision_v2 fusion, fishing arbitration & bearing-only lights ==');
function freshPercBridge() {
  rawEx.reset_server_state();
  rawCall({
    type: 'reset', origin: [30.0, 122.0], waypoints: [[30.0, 122.0], [30.02, 122.0]],
    cruise_speed_ms: 5.0, config: fullLabConfig(gene), perception: { mode: 'raw_plots', gate_m: 95, max_age_ms: 20000, vel_window_ms: 10000 },
    policy: { enabled: true, mode: 1, use_shield: true, z: Array(12).fill(0) },
  });
}
function stepPlots(ts, plots, own = {}) {
  return rawCall({
    type: 'step', ts_ms: ts, dt_s: 0.5, link_ok: true, cruise_speed_ms: 5, visibility_nm: 5,
    own: { lat: 30.0, lon: 122.0, heading_deg: 0, cog_deg: 0, sog_ms: 0.0, stw_ms: 0.0, rudder_deg: 0, gnss_valid: true, ...own },
    raw_plots: plots,
  });
}
// Convert local NED (m) to lat/lon around 30N, 122E
function nedToLL(north, east) { return [30 + north / 111320, 122 + east / (111320 * Math.cos(30 * Math.PI / 180))]; }

// Scenario A: fishing-looking hull, AIS nav_status=0 (transit), SOG ~5 m/s, no fishing lights -> NOT legally fishing
freshPercBridge();
let outA;
for (let k = 0; k < 24; k++) {
  const t = k * 500;
  const north = 700 - k * 2.5; // moving south at 5 m/s
  const east = 300;
  const [lat, lon] = nedToLL(north, east);
  const absBrg = Math.atan2(east, north) * 180 / Math.PI;
  outA = stepPlots(t, [
    { kind: 'ais', mmsi: 413999001, lat, lon, sog_ms: 5.0, cog_deg: 180, heading_deg: 180, nav_status: 0, is_fishing: false, confidence: 0.95 },
    { kind: 'radar', bearing_deg: absBrg, range_m: Math.hypot(north, east), snr_db: 18 },
    { kind: 'vision_v2', bearing_rel_deg: absBrg, range_m: Math.hypot(north, east), confidence: 0.7, vision_kind: 'FishingEngaged', light_pattern: 'none', day_shape: 'none' },
  ]);
}
const trkA = (outA.perc_fused || []).find((o) => o.mmsi === 413999001) || outA.perc_fused?.[0];
assert.ok(trkA, 'scenario A produced a fused track');
ok(trkA.is_fishing === false && trkA.marine_kind !== 'FishingEngaged' && trkA.arb_reason === 'ais0_transit_overrides_appearance',
  `Scenario A: appearance FishingEngaged + AIS nav_status=0 transit => NOT fishing (kind=${trkA.marine_kind}, reason=${trkA.arb_reason})`);
ok(trkA.nav_status === 0, 'Scenario A: non-fishing fused observation keeps nav_status=0');

// Scenario B1: AIS nav_status=7 overrides ordinary cargo appearance
freshPercBridge();
let outB1;
for (let k = 0; k < 24; k++) {
  const t = k * 500, north = 800, east = -200 + k * 0.4;
  const [lat, lon] = nedToLL(north, east);
  outB1 = stepPlots(t, [
    { kind: 'ais', mmsi: 413999002, lat, lon, sog_ms: 2.5, cog_deg: 90, heading_deg: 90, nav_status: 7, is_fishing: true, confidence: 0.95 },
    { kind: 'vision_v2', bearing_rel_deg: Math.atan2(east, north) * 180 / Math.PI, range_m: Math.hypot(north, east), vision_kind: 'PowerDrivenUnknown', light_pattern: 'single_white' },
  ]);
}
const trkB1 = (outB1.perc_fused || []).find((o) => o.mmsi === 413999002) || outB1.perc_fused?.[0];
ok(trkB1 && trkB1.is_fishing === true && trkB1.marine_kind === 'FishingEngaged' && trkB1.nav_status === 7, `Scenario B1: AIS nav_status=7 => FishingEngaged (reason=${trkB1?.arb_reason})`);

// Scenario B2: non-AIS radar track + green_over_white working lights + low SOG -> FishingEngaged
freshPercBridge();
let outB2;
for (let k = 0; k < 40; k++) {
  const t = k * 500, north = 520, east = -160; // stationary trawler on the ground
  outB2 = stepPlots(t, [
    { kind: 'radar', bearing_deg: Math.atan2(east, north) * 180 / Math.PI, range_m: Math.hypot(north, east), snr_db: 20 },
    { kind: 'vision_v2', bearing_rel_deg: Math.atan2(east, north) * 180 / Math.PI, range_m: Math.hypot(north, east) + 12, vision_kind: 'FishingEngaged', light_pattern: 'green_over_white', lights: [{ color: 'Green', bearing_offset_deg: 0, confidence: 0.85 }, { color: 'White', bearing_offset_deg: 0, confidence: 0.85 }] },
  ]);
}
const trkB2 = outB2.perc_fused?.[0];
ok(outB2.perc_fused.length === 1 && trkB2 && trkB2.is_fishing === true && trkB2.marine_kind === 'FishingEngaged' && trkB2.light_pattern === 'green_over_white',
  `Scenario B2: non-AIS track + green_over_white + low SOG => FishingEngaged (sog=${trkB2?.sog_ms}, reason=${trkB2?.arb_reason})`);

// Scenario C: bearing-only night light detection (ipm_range_coarse_m=null, no range_m) on an existing radar track's bearing
freshPercBridge();
let outC;
for (let k = 0; k < 30; k++) {
  const t = k * 500, north = 900, east = 180;
  const brgAbs = Math.atan2(east, north) * 180 / Math.PI;
  outC = stepPlots(t, [
    { kind: 'radar', bearing_deg: brgAbs, range_m: Math.hypot(north, east), snr_db: 22 },
    // Bearing-only vision_v2: NO range_m, ipm_range_coarse_m is null. Offset by a fake 500m-looking bearing? No: exact bearing of radar track.
    { kind: 'vision_v2', bearing_rel_deg: brgAbs - 0.3, ipm_range_coarse_m: null, vision_kind: 'FishingEngaged', light_pattern: 'red_over_white', lights: [{ color: 'Red', bearing_offset_deg: 0, confidence: 0.8 }, { color: 'White', bearing_offset_deg: 0, confidence: 0.8 }] },
  ]);
}
const trkC = outC.perc_fused?.[0];
const distC = trkC ? Math.hypot((trkC.lat - 30) * 111320, (trkC.lon - 122) * 111320 * Math.cos(30 * Math.PI / 180)) : -1;
ok(outC.perc_fused.length === 1 && distC > 850 && distC < 960 && trkC.light_pattern === 'red_over_white' && trkC.is_fishing === true,
  `Scenario C: bearing-only light obs attaches light_pattern without fake range or new track (tracks=${outC.perc_fused.length}, dist=${distC.toFixed(1)}m, pattern=${trkC?.light_pattern})`);

console.log('== 6. RawPlotGenerator vision_v2 & CRN isolation ==');
// Build minimal synthetic state/targets/obs/sc for RawPlotGenerator without stepping full physics
const scFake = { origin: { lat: 30, lon: 122 }, visibility_nm: 10, env: { wave_hs_m: 0.4 }, no_go_zones: [] };
const stateFake = { sim_time_s: 0, north_m: 0, east_m: 0, sog_ms: 4.0 };
const targetsFake = [
  { id: 0, kind: 'fishing', engaged_fishing: false, north_m: 600, east_m: 150, sog_ms: 4.8, cog_deg: 180, heading_deg: 180, mmsi: 413123001, nav_status: 0, length_m: 26 },
  { id: 1, kind: 'cargo', engaged_fishing: false, north_m: 1100, east_m: -400, sog_ms: 7.0, cog_deg: 90, heading_deg: 90, mmsi: 413123002, nav_status: 0, length_m: 120 },
];
function runGen(visionV2Enabled, steps = 30) {
  const g = new RawPlotGenerator(777123, { ...DEFAULT_PERCEPTION, enabled: true, mode: 'raw_plots', vision_v2_enabled: visionV2Enabled });
  const out = [];
  for (let k = 0; k < steps; k++) {
    const t = k * 0.5;
    const st = { ...stateFake, sim_time_s: t, north_m: k * 2.0 };
    const obs = { compass_heading_rad: 0.05, active_faults: [] };
    const { rawPlots } = g.sample(st, targetsFake, scFake, obs, 0.5);
    out.push(...rawPlots.map((p) => ({ ...p })));
  }
  return out;
}
const plotsOn = runGen(true), plotsOff = runGen(false);
const nonVisOn = plotsOn.filter((p) => p.kind !== 'vision_v2' && p.kind !== 'vision');
const nonVisOff = plotsOff.filter((p) => p.kind !== 'vision_v2' && p.kind !== 'vision');
const v2Plots = plotsOn.filter((p) => p.kind === 'vision_v2');
ok(v2Plots.length > 0 && v2Plots.every((p) => typeof p.vision_kind === 'string' && typeof p.light_pattern === 'string'), `RawPlotGenerator emits vision_v2 plots with MarineTargetKind + light_pattern (n=${v2Plots.length})`);
ok(nonVisOn.length > 0 && JSON.stringify(nonVisOn) === JSON.stringify(nonVisOff), `Radar & AIS RNG draw sequence identical with vision_v2_enabled on vs off (${nonVisOn.length} plots CRN-matched)`);
const aisPlots = plotsOn.filter((p) => p.kind === 'ais');
ok(aisPlots.length > 0 && aisPlots.every((p) => typeof p.nav_status === 'number'), 'AIS raw plots carry numeric nav_status for fishing arbitration');

// Blind benchmark generator source untouched by protocol v5 (sealed scenarios stay fixed)
const gitDiffBlind = (await import('node:child_process')).execSync('git diff --stat -- src/rsi/blind_bench.ts', { encoding: 'utf8' }).trim();
ok(gitDiffBlind === '', 'Sealed blind benchmark generator src/rsi/blind_bench.ts is untouched by protocol v5');

console.log(`\nPROTOCOL V5 BRIDGE/ARBITRATION TESTS PASSED: ${passed} checks`);
fs.mkdirSync(`${root}/reports`, { recursive: true });
fs.writeFileSync(`${root}/reports/protocol_v5_core_test.json`, JSON.stringify({ ok: true, passed, checks, ts: new Date().toISOString() }, null, 2));
