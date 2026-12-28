// Phase B software-layer verification:
//  1) ODD + UKC physics boundaries (computeUkc / checkOddState / cpaHullRequirementM)
//  2) MMG 3-DOF dynamics (30/55/80 m turning circles & zigzag sign/magnitude sanity)
//  3) Hull identification (CSV/JSON parsing, Nomoto K/T estimation, contiguous holdout skill,
//     identifiability gate on low-excitation data, honest provenance labels, online RLS)
//  4) Sea-lane scenario families B1 Rule9/UKC, B2 Rule10 TSS, B3 Rule19 visibility:
//     structural fairness + live closed-loop runEpisode (unmodified evaluator criteria)
//  5) Sensor replay & calibration (raw_plots AND nmea/io_lines via bridge TrackManager + ARPA confirm,
//     strict reference-truth isolation, clutter rejection, JSONL round-trip, parameter calibration)
import fs from 'node:fs';
import path from 'node:path';
import assert from 'node:assert/strict';
import * as esbuild from 'esbuild';

const root = path.resolve(path.dirname(new URL(import.meta.url).pathname.replace(/^\/([A-Za-z]:)/, '$1')), '..');
const outDir = path.join(root, 'dist_test', 'phase_b');
const wasmB64 = fs.readFileSync(path.join(root, 'src', 'bridge.wasm')).toString('base64');
const entries = [
  'src/rsi/evaluator.ts',
  'src/rsi/mmg_model.ts',
  'src/rsi/hull_id.ts',
  'src/rsi/sea_lane_gen.ts',
  'src/rsi/odd_profile.ts',
  'src/rsi/sensor_replay.ts',
  'src/rsi/raw_perception.ts',
  'src/rsi/genes.ts',
  'src/rsi/seed_champion.ts',
];
await esbuild.build({
  entryPoints: entries,
  bundle: true,
  platform: 'node',
  format: 'esm',
  outdir: outDir,
  outExtension: { '.js': '.mjs' },
  entryNames: '[name]',
  logLevel: 'silent',
  plugins: [{
    name: 'wasm-module',
    setup(build) {
      build.onResolve({ filter: /bridge\.wasm$/ }, () => ({ path: 'bridge.wasm', namespace: 'wasm-mod' }));
      build.onLoad({ filter: /.*/, namespace: 'wasm-mod' }, () => ({
        contents: `const u8 = Uint8Array.from(atob(${JSON.stringify(wasmB64)}), c => c.charCodeAt(0)); export default new WebAssembly.Module(u8);`,
        loader: 'js',
      }));
    },
  }],
});
const fileUrl = (p) => 'file://' + p.replace(/\\/g, '/');
const mod = await import(fileUrl(path.join(outDir, 'evaluator.mjs')));
const { runEpisode, WasmBridge } = mod;
const bridgeMod = new WebAssembly.Module(fs.readFileSync(path.join(root, 'src', 'bridge.wasm')));
const { MMG_HULL_PRESETS, simulateTurningCircle, simulateZigzag } = await import(fileUrl(path.join(outDir, 'mmg_model.mjs')));
const { parseCsvManeuver, parseJsonManeuver, identifyHullFromManeuver, createRlsNomotoEstimator } = await import(fileUrl(path.join(outDir, 'hull_id.mjs')));
const { ukcGridToNoGoPolygons, generateRule9UkcScenario, generateRule10TssScenario, generateRule19Scenario, generateSeaLaneScenario, validateLaneScenarioFairness } = await import(fileUrl(path.join(outDir, 'sea_lane_gen.mjs')));
const { ODD_COASTAL_30_80M, computeUkc, checkOddState, cpaHullRequirementM } = await import(fileUrl(path.join(outDir, 'odd_profile.mjs')));
const { V6_PERCEPTION } = await import(fileUrl(path.join(outDir, 'raw_perception.mjs')));
const { defaultPolicyGeneFields, normalizeGene } = await import(fileUrl(path.join(outDir, 'genes.mjs')));
const { SEED_CHAMPION_GENE } = await import(fileUrl(path.join(outDir, 'seed_champion.mjs')));
const {
  runSensorReplay, calibratePerceptionOnReplay, parseSensorJsonl, serializeSensorJsonl, normalizeRawPlot,
} = await import(fileUrl(path.join(outDir, 'sensor_replay.mjs')));

let passed = 0, failed = 0;
const failures = [];
function check(name, cond, detail = '') {
  if (cond) { passed++; console.log(`  ok  ${name}`); }
  else { failed++; failures.push(`${name} ${detail}`); console.log(`  FAIL ${name} ${detail}`); }
}

console.log('=== 1. ODD / UKC boundaries ===');
{
  const uOk = computeUkc(9.0, 3.2, 4.2, 0.3);
  const uBad = computeUkc(3.7, 3.2, 4.2, 0.3);
  check('UKC deep channel ok vs shoal fails', uOk.ok === true && uBad.ok === false, JSON.stringify({ uOk, uBad }));
  check('CPA requirement scales with target length', cpaHullRequirementM(70, 35) >= cpaHullRequirementM(12, 35) && cpaHullRequirementM(70, 35) >= 35);
  const oddOk = checkOddState({ wind_ms: 5, wave_hs_m: 1.2, visibility_nm: 2.0, position_quality: 0.95 });
  const oddFog = checkOddState({ wind_ms: 5, wave_hs_m: 1.2, visibility_nm: 0.12, position_quality: 0.95 });
  check('ODD visibility floor enforced', oddOk.ok === true && oddFog.ok === false, JSON.stringify(oddFog));
}

console.log('=== 2. MMG 3-DOF dynamics sanity ===');
{
  for (const [k, p] of Object.entries(MMG_HULL_PRESETS)) {
    const tc = simulateTurningCircle(p, 25, 300);
    const zz = simulateZigzag(p, 15, 15, 240, 0.2);
    const diamL = tc.tactical_diameter_m / p.length_m;
    const zzMaxR = Math.max(...zz.map((s) => Math.abs(s.yaw_rate_deg_s)));
    check(`MMG ${k} turning circle diameter/length in 2.5..8`, diamL > 2.5 && diamL < 8, `diam/L=${diamL.toFixed(2)}`);
    check(`MMG ${k} yaw rate positive for positive rudder & non-zero`, tc.steady_turn_rate_deg_s > 1.0, `r_ss=${tc.steady_turn_rate_deg_s}`);
    check(`MMG ${k} zigzag yaw response excited and bounded`, zzMaxR > 1.0 && zzMaxR < 12, `maxR=${zzMaxR}`);
    // Determinism check
    const tc2 = simulateTurningCircle(p, 25, 300);
    check(`MMG ${k} deterministic replay`, JSON.stringify(tc) === JSON.stringify(tc2));
  }
}

console.log('=== 3. Hull identification (synthetic self-test labelled honestly) ===');
{
  const rawZz = simulateZigzag(MMG_HULL_PRESETS.L55, 20, 20, 320, 0.2);
  // Deterministic pseudo-noise on measured yaw rate / rudder to mimic sensor noise (kept out of truth labels)
  let s0 = 1234567;
  const randn = () => { s0 = (s0 * 1664525 + 1013904223) >>> 0; const u = ((s0 & 0xffff) / 65536 + 0.5) / 2; return (u - 0.5) * 2; };
  const noisy = rawZz.map((s, i) => ({ ...s, yaw_rate_deg_s: s.yaw_rate_deg_s + 0.035 * randn(), rudder_deg: s.rudder_deg + 0.05 * randn(i) }));
  const rep = identifyHullFromManeuver(noisy, { sourceKind: 'synthetic_selftest', sourceName: 'mmg_l55_synthetic_zigzag' });
  console.log('   Nomoto fit:', JSON.stringify({ T: rep.model.T_s, K: rep.model.K_per_s, holdout: rep.holdout, exc: rep.excitation.rudder_std_deg }));
  check('Identifiability true on excited zigzag', rep.identifiability_ok === true);
  check('Synthetic provenance never claims real ship data', rep.provenance.is_synthetic === true && rep.provenance.is_real_ship_data === false);
  check('Holdout open-loop skill beats train-mean baseline (>0.5)', rep.holdout.skill_vs_train_mean_r > 0.5, `skill=${rep.holdout.skill_vs_train_mean_r}`);
  check('Nomoto K positive and T physically bounded', rep.model.K_per_s > 0 && rep.model.T_s > 0.8 && rep.model.T_s < 80, `K=${rep.model.K_per_s}, T=${rep.model.T_s}`);
  const TsByHull = ['L30', 'L55', 'L80'].map((k) => identifyHullFromManeuver(simulateZigzag(MMG_HULL_PRESETS[k], 20, 20, 320, 0.2), { sourceKind: 'synthetic_selftest' }).model.T_s);
  check('Identified effective Nomoto T increases with hull length (30<55<80m)', TsByHull[0] < TsByHull[1] && TsByHull[1] < TsByHull[2], JSON.stringify(TsByHull));

  // CSV round-trip (both deg and rad columns)
  const csvDeg = 't_s,rudder_deg,yaw_rate_deg_s,speed_ms\n' + noisy.slice(0, 50).map((s) => `${s.t_s},${s.rudder_deg},${s.yaw_rate_deg_s},${s.speed_ms}`).join('\n');
  const parsedCsv = parseCsvManeuver(csvDeg);
  check('parseCsvManeuver deg columns', parsedCsv.length === 50 && Math.abs(parsedCsv[10].rudder_deg - noisy[10].rudder_deg) < 1e-6);
  const csvRad = 't_s,delta_rad,r_rad_s,u_ms\n' + noisy.slice(0, 40).map((s) => `${s.t_s},${s.rudder_deg * Math.PI / 180},${s.yaw_rate_deg_s * Math.PI / 180},${s.speed_ms}`).join('\n');
  const parsedRad = parseCsvManeuver(csvRad);
  check('parseCsvManeuver rad conversion', Math.abs(parsedRad[15].rudder_deg - noisy[15].rudder_deg) < 0.01 && Math.abs(parsedRad[15].yaw_rate_deg_s - noisy[15].yaw_rate_deg_s) < 0.01);
  const pJson = parseJsonManeuver(JSON.stringify({ samples: noisy.slice(0, 35).map((s) => ({ timestamp_ms: s.t_s * 1000, rudder_rad: s.rudder_deg * Math.PI / 180, yaw_rate_rad_s: s.yaw_rate_deg_s * Math.PI / 180, speed_ms: s.speed_ms })) }));
  check('parseJsonManeuver rad & timestamp_ms', pJson.length === 35 && Math.abs(pJson[5].rudder_deg - noisy[5].rudder_deg) < 1e-3);

  // Low-excitation guardrail: near-zero constant rudder cannot identify T/K
  const flat = Array.from({ length: 120 }, (_, i) => ({ t_s: i * 0.5, rudder_deg: 0.05 * Math.sin(i * 0.3), yaw_rate_deg_s: 0.02 * Math.sin(i * 0.11), speed_ms: 5 }));
  const repFlat = identifyHullFromManeuver(flat, { sourceKind: 'synthetic_selftest' });
  check('Low-excitation log rejected by identifiability_ok=false', repFlat.identifiability_ok === false);

  // Provenance semantics labels (label semantics unit test ONLY on synthetic numbers, not a sea trial)
  const repExt = identifyHullFromManeuver(noisy, { sourceKind: 'external_csv' });
  check('external_csv is neither synthetic_selftest nor real_ship_data', repExt.provenance.is_synthetic === false && repExt.provenance.is_real_ship_data === false);
  const repShipTag = identifyHullFromManeuver(noisy, { sourceKind: 'ship_trial' });
  check('sourceKind=ship_trial label maps to is_real_ship_data flag (synthetic numbers here, label test only)', repShipTag.provenance.is_real_ship_data === true);

  // RLS online estimator sanity
  const rls = createRlsNomotoEstimator({ forgetting: 0.995, initT: 30, initK: 0.2 });
  let last = null;
  for (let i = 0; i < 200; i++) {
    const delta = 20 * Math.sin(i * 0.15);
    const r = 8 * Math.sin(i * 0.15 - 0.6);
    const rdot = (2.0 * delta - r) / 12; // true T=12, K=2
    last = rls.update(rdot, r, delta);
  }
  check('RLS estimator returns finite positive T and K', Number.isFinite(last.T_s) && Number.isFinite(last.K_per_s) && last.T_s > 0, JSON.stringify(last));
}

console.log('=== 4. Sea-lane scenario families (UKC/Rule9, TSS Rule10, Rule19) ===');
{
  const cells = [];
  for (let n = -100; n <= 100; n += 50) for (let e = -150; e <= 150; e += 50) cells.push({ north_m: n, east_m: e, size_m: 50, depth_m: Math.abs(e) < 80 ? 12 : 3.2 });
  const conv = ukcGridToNoGoPolygons(cells, 3.2, 4.2, 0.2);
  check('UKC grid converter marks only shallow outer bands failing', conv.cells_ukc_fail === cells.filter((c) => c.depth_m < 5).length && conv.polygons.length > 0, JSON.stringify({ fail: conv.cells_ukc_fail, polys: conv.polygons.length }));

  const fams = ['B1_rule9_ukc_channel', 'B2_rule10_tss', 'B3_rule19_visibility'];
  let fairOk = 0, total = 0;
  for (const f of fams) {
    for (const seed of [11, 22, 33, 44, 55, 66, 77, 88]) {
      total++;
      const sc = generateSeaLaneScenario(f, seed);
      const v = validateLaneScenarioFairness(sc);
      if (v.ok) fairOk++; else console.log(`   fairness fail ${sc.id}:`, v.reasons);
    }
  }
  check(`All ${total} generated lane scenarios pass structural fairness`, fairOk === total, `${fairOk}/${total}`);
  const r9 = generateRule9UkcScenario(11);
  check('Rule9 UKC audit: center passes, shoal fails & converted', r9.ukc_audit.center_ukc.ok === true && r9.ukc_audit.shoal_ukc.ok === false && r9.ukc_audit.shoal_depth_converted_to_nogo === true);
  // Custom too-deep shoal & too-shallow center must still terminate cleanly with valid UKC semantics
  const r9Edge = generateRule9UkcScenario(12, { center_depth_m: 4.0, shoal_depth_m: 12.0 });
  check('Rule9 custom extreme depths corrected without recursion', r9Edge.ukc_audit.center_ukc.ok === true && r9Edge.ukc_audit.shoal_ukc.ok === false);
  const r19 = generateRule19Scenario(13);
  check('Rule19 inside ODD visibility & has dark non-AIS targets', r19.visibility_nm >= ODD_COASTAL_30_80M.min_visibility_nm && r19.rule19_audit.non_ais_target_count >= 2 && r19.targets.filter((t) => !t.mmsi).every((t) => t.ais_class === 'none'));

  const gene = normalizeGene({ ...SEED_CHAMPION_GENE, ...defaultPolicyGeneFields() });
  const laneRunSummary = [];
  for (const [f, seed] of [['B1_rule9_ukc_channel', 11], ['B2_rule10_tss', 22], ['B3_rule19_visibility', 33]]) {
    const sc = generateSeaLaneScenario(f, seed);
    const br = new WasmBridge(bridgeMod);
    const r = runEpisode(br, sc, gene, { perception: V6_PERCEPTION, captureTrace: true });
    laneRunSummary.push({
      id: sc.id, dur: r.duration_s, final_wp_reached: r.final_wp_reached, safety_pass: r.safety_pass,
      hull_contact_steps: r.hull_contact_steps, fence_breach_steps: r.fence_breach_steps,
      min_hull_gap_m: r.min_hull_gap_m, cpa_min_margin_m: r.cpa_min_margin_m,
      effective_voyage: r.effective_voyage, effective_mission: r.effective_mission, rules: r.triggered_rules,
    });
    console.log(`   runEpisode ${sc.id}:`, JSON.stringify(laneRunSummary[laneRunSummary.length - 1]));
  }
  check('Lane closed-loop runs produced 50Hz OBB hull metrics without crashing', laneRunSummary.length === 3 && laneRunSummary.every((x) => typeof x.hull_contact_steps === 'number' && typeof x.fence_breach_steps === 'number'));
  fs.writeFileSync(path.join(root, 'reports', 'phase_b_lane_runs.json'), JSON.stringify({ generated_at: new Date().toISOString(), boundary: 'Synthetic UKC/TSS/Rule19 scenarios (not official ECDIS extracts); unmodified runEpisode evaluator metrics.', runs: laneRunSummary }, null, 2));
}

console.log('=== 5. Sensor replay & calibration (raw_plots + nmea) ===');
{
  const origin = { lat_deg: 30.0, lon_deg: 122.0 };
  const mkBridge = () => new WasmBridge(bridgeMod);
  const latLon = (n, e) => {
    const lat = origin.lat_deg + (n / 6371000) * (180 / Math.PI);
    const lon = origin.lon_deg + (e / (6371000 * Math.cos(origin.lat_deg * Math.PI / 180))) * (180 / Math.PI);
    return { lat, lon };
  };
  // Build synthetic recorded scenario: ownship moving north at 4 m/s; 2 radar-only ships + 1 AIS target; transient sea clutter
  function buildBundle(mode) {
    const frames = [];
    const refs = [];
    const period = 0.5; // 2 Hz replay frames
    const b = mkBridge();
    for (let k = 0; k <= 160; k++) {
      const tS = k * period;
      const tsMs = Math.round(tS * 1000);
      const ownN = 4.0 * tS, ownE = 0;
      const hdgDeg = 0;
      const ownLL = latLon(ownN, ownE);
      const own = { lat: ownLL.lat, lon: ownLL.lon, heading_deg: hdgDeg, cog_deg: hdgDeg, sog_ms: 4.0, stw_ms: 4.0 };
      const targets = [
        { id: 't_ais', mmsi: 412345001, n0: 520, e0: 80, vn: -2.2, ve: -0.5, ais: true },
        { id: 't_radar1', mmsi: 0, n0: 430, e0: -120, vn: -1.5, ve: 1.6, ais: false },
        { id: 't_radar2', mmsi: 0, n0: 720, e0: 60, vn: -2.8, ve: -0.4, ais: false },
      ];
      const rawPlots = [];
      const ioLines = [];
      // ownship NMEA bus every frame (2 Hz) so SensorFeed ownship stays current
      const ownEnc = b.request({ type: 'encode_nmea_own', lat: ownLL.lat, lon: ownLL.lon, sog_ms: 4.0, cog_deg: 0, heading_deg: hdgDeg });
      if (Array.isArray(ownEnc.lines)) ioLines.push(...ownEnc.lines);
      targets.forEach((tg, ti) => {
        const tn = tg.n0 + tg.vn * tS, te = tg.e0 + tg.ve * tS;
        refs.push({ track_ref: tg.id, ts_ms: tsMs, north_m: tn, east_m: te, ...(tg.mmsi ? { mmsi: tg.mmsi } : {}) });
        // Radar detection probability 0.9 after t=1 s
        if ((k * 7 + ti * 13) % 10 !== 0) {
          const dn = tn - ownN, de = te - ownE;
          const rng = Math.hypot(dn, de) + ((k + ti) % 3 - 1) * 2.2;
          const brg = ((Math.atan2(de, dn) * 180 / Math.PI) % 360 + 360) % 360;
          if (tg.ais) {
            rawPlots.push({ kind: 'ais', mmsi: tg.mmsi, ...latLon(tn, te), sog_ms: Math.hypot(tg.vn, tg.ve), cog_deg: (Math.atan2(tg.ve, tg.vn) * 180 / Math.PI + 360) % 360, heading_deg: 180 });
            const vdm = b.request({ type: 'encode_ais_vdm', mmsi: tg.mmsi, lat: latLon(tn, te).lat, lon: latLon(tn, te).lon, sog_ms: Math.hypot(tg.vn, tg.ve), cog_deg: 165, heading_deg: 180, nav_status: 0 });
            if (vdm.vdm) ioLines.push(vdm.vdm);
          } else {
            rawPlots.push({ kind: 'radar', bearing_deg: brg, bearing_rel_deg: ((brg - hdgDeg) % 360 + 360) % 360, range_m: rng, snr_db: 18 });
            const ttm = b.request({ type: 'encode_ttm', target_no: 10 + ti, range_m: rng, bearing_deg: brg, cpa_m: 150, tcpa_s: 120, cog_deg: (Math.atan2(tg.ve, tg.vn) * 180 / Math.PI + 360) % 360, sog_ms: Math.hypot(tg.vn, tg.ve), name: `T${ti}` });
            if (ttm.ttm) ioLines.push(ttm.ttm);
          }
        }
      });
      // Transient 1-frame sea-clutter blob every ~9 s at random far positions (ARPA M-of-N should suppress these)
      if (k % 18 === 5) {
        const bC = (k * 53) % 360, rC = 600 + (k % 5) * 90;
        rawPlots.push({ kind: 'radar', bearing_deg: bC, bearing_rel_deg: bC, range_m: rC, snr_db: 11.6 });
        const ttmC = b.request({ type: 'encode_ttm', target_no: 88, range_m: rC, bearing_deg: bC, cpa_m: 400, tcpa_s: 300, cog_deg: bC, sog_ms: 0.5, name: 'CL' });
        if (ttmC.ttm) ioLines.push(ttmC.ttm);
      }
      frames.push({ ts_ms: tsMs, own, ...(mode === 'raw_plots' ? { raw_plots: rawPlots } : { io_lines: ioLines }) });
    }
    return {
      format: 'rsi_sensor_log_v1',
      provenance: { source: 'synthetic_fixture', is_real_sensor_recording: false, note: 'Deterministic synthetic 3-target + clutter replay fixture (software pipeline verification only, NOT recorded field radar/AIS).' },
      origin, mode, frames, reference_truth: refs,
    };
  }

  for (const mode of ['raw_plots', 'nmea']) {
    const bundle = buildBundle(mode);
    const res = runSensorReplay(mkBridge(), bundle, { perception: V6_PERCEPTION });
    console.log(`   replay ${mode}:`, JSON.stringify(res.metrics));
    check(`${mode}: tracks detected & continuity >0.80`, res.metrics.track_continuity_ratio !== null && res.metrics.track_continuity_ratio > 0.80, `cont=${res.metrics.track_continuity_ratio}`);
    check(`${mode}: position RMSE < 25 m`, res.metrics.position_rmse_m !== null && res.metrics.position_rmse_m < 25, `rmse=${res.metrics.position_rmse_m}`);
    check(`${mode}: AIS MMSI matched 100%`, res.metrics.ais_mmsi_match_rate === 1, `mmsi=${res.metrics.ais_mmsi_match_rate}`);
    check(`${mode}: transient 1-plot clutter produces 0 confirmed spurious episodes`, res.metrics.spurious_episode_count === 0, `spur=${res.metrics.spurious_episode_count}`);
  }

  // bearing_rel_deg -> true bearing conversion check
  const pNorm = normalizeRawPlot({ kind: 'radar', bearing_rel_deg: 350, range_m: 400 }, 20);
  check('normalizeRawPlot converts relative radar bearing to true bearing', Math.abs(pNorm.bearing_deg - 10) < 1e-9);

  // JSONL round-trip & provenance guard
  const bR = buildBundle('raw_plots');
  const jsonl = serializeSensorJsonl(bR);
  const back = parseSensorJsonl(jsonl, { origin, mode: 'raw_plots' });
  check('Sensor JSONL round-trip preserves frames and reference truth', back.frames.length === bR.frames.length && back.reference_truth.length === bR.reference_truth.length);
  const spoofMeta = parseSensorJsonl(JSON.stringify({ type: 'meta', origin, mode: 'raw_plots', provenance: { source: 'synthetic_fixture', is_real_sensor_recording: true, note: 'attempted mislabel' } }), { origin, mode: 'raw_plots' });
  check('parseSensorJsonl refuses is_real_sensor_recording=true unless source=recorded_radar_ais', spoofMeta.provenance.is_real_sensor_recording === false);

  // Grid calibration runs and returns ranked candidates
  const cal = calibratePerceptionOnReplay(mkBridge, [buildBundle('raw_plots')], [
    { confirm_hits: 1, gate_m: 70 },
    { confirm_hits: 3, gate_m: 70 },
    { confirm_hits: 3, gate_m: 100 },
  ], { perception: { max_age_ms: 20_000, vel_window_ms: 10_000 } });
  console.log('   calibration best:', JSON.stringify(cal.best), cal.best_metrics_summary);
  check('calibratePerceptionOnReplay ranks all candidates & picks feasible config', cal.ranking.length === 3 && cal.ranking[0].feasible === true);
}

console.log(`\nPHASE B TEST SUMMARY: ${passed} passed, ${failed} failed`);
if (failed) { console.error('Failures:', failures); process.exit(1); }
