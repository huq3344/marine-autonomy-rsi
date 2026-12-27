#!/usr/bin/env node
/**
 * Step 3 verification suite:
 *   1. Hull turning-circle Nomoto KT identification accuracy (4 hulls).
 *   2. SIL: raw radar/EO/AIS plots (missed detections, false alarms, latency,
 *      occlusion) + NMEA0183/N2K bus -> Rust SensorFeed + TrackManager -> policy+shield.
 *      Includes NMEA bad-checksum / N2K frame robustness assertions.
 *   3. HIL: separate OS process running ONLY Rust autopilot (SensorFeed/TrackManager/
 *      PolicyBridge/SimplexShield), connected to the USV RK4 plant over REAL UDP
 *      sockets (dgram), exchanging timestamped NMEA0183/N2K frames and returning
 *      Rust-encoded $PMACT actuator sentences. Measures latency & SIL<->HIL parity.
 */
import fs from 'node:fs';
import path from 'node:path';
import dgram from 'node:dgram';
import { spawn } from 'node:child_process';
import * as esbuild from 'esbuild';

fs.mkdirSync('dist_test', { recursive: true });
fs.mkdirSync('reports', { recursive: true });

await esbuild.build({
  entryPoints: ['src/rsi/evaluator.ts', 'src/rsi/genes.ts', 'src/rsi/scenario_gen.ts', 'src/rsi/vessel_models.ts', 'src/rsi/raw_perception.ts', 'src/usv_sim/coords.ts'],
  bundle: true, platform: 'node', format: 'esm', outdir: 'dist_test', outExtension: { '.js': '.mjs' }, entryNames: '[name]',
});

const { WasmBridge, runEpisode } = await import('../dist_test/evaluator.mjs');
const { baseGene, fullLabConfig, policyBlockFromGene } = await import('../dist_test/genes.mjs');
const { generateScenario, FAMILIES } = await import('../dist_test/scenario_gen.mjs');
const { runAllHullIdentifications, VESSEL_PROFILES } = await import('../dist_test/vessel_models.mjs');
const { RawPlotGenerator, DEFAULT_PERCEPTION } = await import('../dist_test/raw_perception.mjs');
const { nedToWgs84, DEG2RAD, RAD2DEG, pointInPolygon } = await import('../dist_test/coords.mjs');

// coords bundle check (fallback inline import via esbuild output)
const mod = new WebAssembly.Module(fs.readFileSync('src/bridge.wasm'));
const report = { generated_at: new Date().toISOString(), hull_identification: [], sil_robustness: {}, sil_comparison: [], cross_hull: [], hil: {} };

const ONLY_HIL = process.argv.includes("--only-hil");
const gene = baseGene();
const specs = FAMILIES.map((f, i) => generateScenario(f, 51_000_000 + i * 137));
if (!ONLY_HIL) {
// ---------------- 1. Hull identification ----------------
console.log('=== [1] Hull turning-circle Nomoto KT identification ===');
const idReports = runAllHullIdentifications();
report.hull_identification = idReports;
for (const r of idReports) {
  console.log(`${r.profile_id.padEnd(16)} K ${r.truth_K}->${r.identified.K} (err ${r.K_err_pct}%)  T ${r.truth_T}->${r.identified.T} (err ${r.T_err_pct}%)  R2=${r.identified.r2_yaw_fit}  Adv90=${r.advance_m ?? ''}  D_turn=${r.tactical_diameter_m}m`);
  if (r.K_err_pct > 2 || r.T_err_pct > 5) throw new Error(`Hull ID accuracy gate failed for ${r.profile_id}`);
}
fs.writeFileSync('reports/hull_identification.json', JSON.stringify(idReports, null, 2));

// ---------------- 2. SIL sensor-bus robustness ----------------
console.log('=== [2] SIL NMEA0183 checksum & NMEA2000 robustness ===');
{
  const br = new WasmBridge(mod);
  const sc = generateScenario(FAMILIES[0], 51_000_000);
  const origin = [sc.origin.lat_deg, sc.origin.lon_deg];
  const wps = sc.waypoints.map((w) => { const g = nedToWgs84(w, sc.origin); return [g.lat_deg, g.lon_deg]; });
  br.request({
    type: 'reset', origin, waypoints: wps, no_go: [], cruise_speed_ms: sc.target_speed_ms,
    config: fullLabConfig(baseGene()), policy: policyBlockFromGene(baseGene()),
    perception: { mode: 'nmea', gate_m: 85, max_age_ms: 16000 },
  });
  const good = br.request({ type: 'encode_nmea_own', lat: sc.origin.lat_deg, lon: sc.origin.lon_deg, sog_ms: 4.0, cog_deg: 45, heading_deg: 44 });
  const badRmc = good.lines[0].replace(/\*[0-9A-F]{2}$/, '*00');
  const goodTtm = br.request({ type: 'encode_ttm', target_no: 7, range_m: 500, bearing_deg: 30, cog_deg: 40, sog_ms: 3, name: 'T7' });
  const badTtm = goodTtm.ttm.replace(/\*[0-9A-F]{2}$/, '*FF');
  const r1 = br.request({ type: 'step', ts_ms: 1000, dt_s: 0.1, link_ok: true, own: { lat: sc.origin.lat_deg, lon: sc.origin.lon_deg, heading_deg: 44, sog_ms: 4, gnss_valid: true }, io_lines: [good.lines[0], badRmc, goodTtm.ttm, badTtm, 'GARBAGE$$$', ''] });
  if (!r1.ok) throw new Error('SIL robustness step failed');
  const cRes = br.request({ type: 'encode_nmea_own', lat: sc.origin.lat_deg, lon: sc.origin.lon_deg, sog_ms: 4.0, cog_deg: 45, heading_deg: 44 });
  void cRes;
  // NMEA2000 COG/SOG frame ingestion + N2K AIS PGN 129038
  const n2kOwn = br.request({ type: 'encode_n2k_own', cog_deg: 46, sog_ms: 4.2 });
  const aisEnc = br.request({ type: 'encode_ais_vdm', mmsi: 412999111, lat: sc.origin.lat_deg + 0.004, lon: sc.origin.lon_deg + 0.004, sog_ms: 5.1, cog_deg: 120, heading_deg: 120 });
  const r2 = br.request({ type: 'step', ts_ms: 1100, dt_s: 0.1, link_ok: true, own: { lat: sc.origin.lat_deg, lon: sc.origin.lon_deg, heading_deg: 44, sog_ms: 4, gnss_valid: true }, io_lines: [n2kOwn.line, aisEnc.vdm, aisEnc.n2k] });
  report.sil_robustness = {
    rejected_invalid_lines_out_of_5_non_empty: r1.perc_sentences_bad,
    tracks_after_valid_ttm: r1.perc_tracks,
    bad_sentences_after_n2k_batch: r2.perc_sentences_bad,
    tracks_after_ais_and_n2k: r2.perc_tracks,
  };
  if (r1.perc_sentences_bad !== 3) throw new Error(`Expected 3 invalid lines rejected (2 bad checksum + 1 garbage), got ${r1.perc_sentences_bad}`);
  if (r2.perc_sentences_bad !== 3) throw new Error(`N2K frame ingestion caused unexpected bad counter: ${r2.perc_sentences_bad}`);
  if (r1.perc_tracks < 1 || r2.perc_tracks < 1) throw new Error('Expected fused tracks from TTM/AIS bus sentences');
  console.log('SIL NMEA robustness OK:', JSON.stringify(report.sil_robustness));
}

// ---------------- 3. SIL 9-family comparison ----------------
console.log('=== [3] SIL 9-family comparison ===');
const modes = [
  ['direct_v6_baseline', undefined, { enabled: false }, undefined],
  ['direct_policy_shield', undefined, undefined, undefined],
  ['raw_plots_trackmanager_shield', { enabled: true, mode: 'raw_plots' }, undefined, undefined],
  ['nmea0183_n2k_sensorfeed_shield', { enabled: true, mode: 'nmea' }, undefined, undefined],
];
for (const [label, perc, polOvr, vp] of modes) {
  const t0 = Date.now();
  let s = 0, g = 0, st = 0, sg = 0, col = 0, fence = 0, bad = 0, shInt = 0, tracksSum = 0;
  for (const sc of specs) {
    const br = new WasmBridge(mod);
    const r = runEpisode(br, sc, gene, { perception: perc, policyOverride: polOvr, vesselParams: vp });
    s += r.safety_pass ? 1 : 0; g += r.final_wp_reached ? 1 : 0; st += r.strict_all ? 1 : 0; sg += r.strict_goal ? 1 : 0;
    if (r.collisions > 0) col++;
    if (r.fence_breaches > 0) fence++;
    bad = Math.max(bad, r.perc_bad_frames ?? 0);
    shInt += r.shield_interventions ?? 0;
    tracksSum += r.perc_mean_tracks ?? 0;
  }
  const row = { mode: label, n: specs.length, safety: s, strict: st, goal: g, strict_goal: sg, collisions_ep: col, fence_ep: fence, max_bad_nmea: bad, shield_interventions: shInt, mean_tracks: Number((tracksSum / specs.length).toFixed(2)), wall_s: Number(((Date.now() - t0) / 1000).toFixed(1)) };
  report.sil_comparison.push(row);
  console.log(`${label.padEnd(34)} safety=${s}/9 strict=${st}/9 goal=${g}/9 strictGoal=${sg}/9 colEp=${col} fenceEp=${fence} badNMEA=${bad} shInt=${shInt} meanTrk=${row.mean_tracks} wall=${row.wall_s}s`);
}

}
// Cross-hull generalization (raw_plots perception, policy+shield, no cross-hull retraining yet)
console.log('=== Cross-hull generalization (raw_plots + policy+shield) ===');
if (!ONLY_HIL) for (const vp of VESSEL_PROFILES) {
  let s = 0, g = 0, st = 0, col = 0;
  for (const sc0 of specs) {
    const sc = { ...sc0, model: 'nomoto' };
    const br = new WasmBridge(mod);
    const r = runEpisode(br, sc, gene, { perception: { enabled: true, mode: 'raw_plots' }, vesselParams: vp.params });
    s += r.safety_pass ? 1 : 0; g += r.final_wp_reached ? 1 : 0; st += r.strict_all ? 1 : 0;
    if (r.collisions > 0) col++;
  }
  report.cross_hull.push({ profile: vp.id, label: vp.label, safety: s, strict: st, goal: g, collisions_ep: col });
  console.log(`${vp.id.padEnd(18)} safety=${s}/9 strict=${st}/9 goal=${g}/9 colEp=${col}`);
}
// ---------------- 4. Real UDP HIL (separate OS process) ----------------
console.log('=== [4] HIL over real UDP sockets (autopilot in separate OS process) ===');

function checksumOk(line) {
  const s = line.trim();
  if (!s.startsWith('$') || !s.includes('*')) return false;
  const star = s.lastIndexOf('*');
  const body = s.slice(1, star);
  let x = 0;
  for (let i = 0; i < body.length; i++) x ^= body.charCodeAt(i);
  return x.toString(16).toUpperCase().padStart(2, '0') === s.slice(star + 1).toUpperCase();
}
function parsePMACT(line) {
  const s = line.trim();
  if (!s.startsWith('$PMACT,') || !checksumOk(s)) return null;
  const parts = s.slice(1, s.lastIndexOf('*')).split(',');
  return { rudder_deg: Number(parts[1]), thrust_pct: Number(parts[2]) / 100, failsafe: parts[3] === '1', seq: Number(parts[4]) };
}

// Simpler self-contained HIL runner using imports from usv_sim bundled below
await esbuild.build({
  entryPoints: ['src/usv_sim/physics.ts', 'src/usv_sim/sensors.ts', 'src/usv_sim/scenarios.ts', 'src/usv_sim/coords.ts'],
  bundle: true, platform: 'node', format: 'esm', outdir: 'dist_test', outExtension: { '.js': '.mjs' }, entryNames: '[name]',
});
const { createInitialSimState, stepHydrodynamics, DEFAULT_DT_S } = await import('../dist_test/physics.mjs');
const { SensorSuite, extractActuatorFaults, getActiveFaults } = await import('../dist_test/sensors.mjs');
const { cloneTargets, stepTargets } = await import('../dist_test/scenarios.mjs');

function scenarioVisibilityNm(sc) {
  if (typeof sc.visibility_nm === 'number') return sc.visibility_nm;
  const txt = `${sc.id} ${sc.name} ${sc.description} ${sc.accident_root_cause ?? ''}`;
  return /fog|浓雾|大雾|雾航/i.test(txt) ? 0.7 : 10.0;
}

async function runUdpHilEpisode({ childPort, sc, gene, percCfg, dropWindowS = null, badBusRatio = 0 }) {
  const plantBr = new WasmBridge(mod);
  const sensorSeed = 2026 + sc.id.length * 17 + (sc.id.charCodeAt(sc.id.length - 1) % 31);
  const sensors = new SensorSuite(sensorSeed);
  const percGen = new RawPlotGenerator(sensorSeed + 7919, percCfg, plantBr);

  const originW = [sc.origin.lat_deg, sc.origin.lon_deg];
  const wpsW = sc.waypoints.map((w) => { const g = nedToWgs84(w, sc.origin); return [g.lat_deg, g.lon_deg]; });
  const nogoW = sc.no_go_zones.map((p) => p.vertices.map((v) => { const g = nedToWgs84(v, sc.origin); return [g.lat_deg, g.lon_deg]; }));
  const resetPayload = {
    origin: originW, waypoints: wpsW, no_go: nogoW, cruise_speed_ms: sc.target_speed_ms,
    config: fullLabConfig(gene), policy: policyBlockFromGene(gene),
    perception: { mode: percCfg.mode, gate_m: percCfg.gate_m, max_age_ms: percCfg.max_age_ms, vel_window_ms: percCfg.vel_window_ms },
  };

  const sock = dgram.createSocket('udp4');
  await new Promise((res) => sock.bind(0, '127.0.0.1', res));
  const pending = new Map();
  const rtts = [];
  let rxPackets = 0, badActChecksums = 0, lastAppliedSeq = -1, droppedReplies = 0;
  sock.on('message', (buf) => {
    const line = buf.toString('utf8').trim();
    const p = parsePMACT(line);
    if (!p) { badActChecksums++; return; }
    rxPackets++;
    const w = pending.get(p.seq);
    if (w) { rtts.push(performance.now() - w.t0); pending.delete(p.seq); w.resolve(p); }
  });

  const sendAndWait = (obj, timeoutMs = 2500) => new Promise((resolve, reject) => {
    pending.set(obj.seq, { t0: performance.now(), resolve });
    sock.send(JSON.stringify(obj), childPort, '127.0.0.1');
    const to = setTimeout(() => {
      if (pending.has(obj.seq)) { pending.delete(obj.seq); droppedReplies++; reject(new Error(`HIL UDP timeout seq=${obj.seq}`)); }
    }, timeoutMs);
    to.unref?.();
  });

  let state = createInitialSimState({ north_m: sc.ownship_init.north_m, east_m: sc.ownship_init.east_m, heading_rad: sc.ownship_init.heading_rad, speed_ms: sc.ownship_init.speed_ms });
  const targets = cloneTargets(sc);
  await sendAndWait({ type: 'reset', seq: 0, reset: resetPayload });

  const dt = DEFAULT_DT_S, ctrlSteps = 5, ctrlDt = dt * ctrlSteps;
  const totalSteps = Math.floor(sc.duration_s / dt);
  const visNm = scenarioVisibilityNm(sc);
  let seq = 1;
  let lastAct = { rudder_deg: 0, thrust_pct: 0.5, failsafe: false };
  let minRange = Infinity, collisions = 0, fenceBreaches = 0, failsafeEver = false;
  let busTx = 0, busDropped = 0, busCorruptedLines = 0;
  const rules = new Set();

  for (let i = 0; i < totalSteps; i++) {
    const obs = sensors.observe(state, targets, sc.env, sc.origin, sc.scheduled_faults, dt);
    if (i % ctrlSteps === 0) {
      const tsMs = Math.round(obs.sim_time_s * 1000);
      const own = {
        lat: obs.gnss_lat_deg, lon: obs.gnss_lon_deg,
        heading_deg: ((obs.compass_heading_rad * RAD2DEG) % 360 + 360) % 360,
        cog_deg: ((obs.gnss_cog_rad * RAD2DEG) % 360 + 360) % 360,
        sog_ms: obs.gnss_valid ? obs.gnss_sog_ms : 0, stw_ms: obs.log_stw_ms,
        rudder_deg: obs.rudder_feedback_rad * RAD2DEG, gnss_valid: obs.gnss_valid,
      };
      let envelope;
      if (percCfg.mode === 'nmea') {
        const pp = percGen.sample(state, targets, sc, obs, ctrlDt, plantBr);
        let lines = pp.ioLines;
        busTx += lines.length;
        // Optional RF/wire fault injection at the plant-side bus interface
        if (badBusRatio > 0) {
          lines = lines.map((l, li) => ((i + li) % Math.round(1 / badBusRatio) === 0) ? l.replace(/\*[0-9A-F]{2}$/, '*00') : l);
        }
        busCorruptedLines += lines.filter((l) => l.startsWith('$') && !checksumOk(l)).length;
        envelope = { type: 'tick', seq, ts_ms: tsMs, dt_s: ctrlDt, link_ok: obs.link_ok, cruise_speed_ms: sc.target_speed_ms, visibility_nm: visNm, own, lines };
      } else {
        const pp = percGen.sample(state, targets, sc, obs, ctrlDt, plantBr);
        envelope = { type: 'tick', seq, ts_ms: tsMs, dt_s: ctrlDt, link_ok: obs.link_ok, cruise_speed_ms: sc.target_speed_ms, visibility_nm: visNm, own, raw_plots: pp.rawPlots };
      }

      const inDropWindow = dropWindowS && obs.sim_time_s >= dropWindowS[0] && obs.sim_time_s < dropWindowS[1];
      if (inDropWindow) {
        // Sensor bus blackout window: send heartbeat with empty bus frames to emulate link loss
        envelope.lines = [];
        envelope.raw_plots = [];
        envelope.link_ok = false;
      }

      const act = await sendAndWait(envelope);
      seq++;
      if (act.seq >= lastAppliedSeq) { lastAppliedSeq = act.seq; lastAct = act; }
      if (lastAct.failsafe) failsafeEver = true;
    }
    const cmd = lastAct.failsafe ? { rudder_cmd_rad: 0, thrust_cmd: 0 } : { rudder_cmd_rad: lastAct.rudder_deg * DEG2RAD, thrust_cmd: Math.max(0, Math.min(1, lastAct.thrust_pct)) };
    const active = getActiveFaults(sc.scheduled_faults, state.sim_time_s);
    const actFault = extractActuatorFaults(active, state.rudder_actual_rad);
    if (i % 10 === 0) {
      for (const t of targets) {
        const rng = Math.hypot(t.north_m - state.north_m, t.east_m - state.east_m);
        if (rng < minRange) minRange = rng;
        if (rng < 14) collisions++;
      }
      for (const poly of sc.no_go_zones) if (pointInPolygon({ north_m: state.north_m, east_m: state.east_m }, poly.vertices)) fenceBreaches++;
    }
    state = stepHydrodynamics(state, cmd, sc.model, sc.env, dt, undefined, actFault);
    stepTargets(targets, dt, { north_m: state.north_m, east_m: state.east_m });
  }
  const lastWp = sc.waypoints[sc.waypoints.length - 1];
  const finalWpDist = Math.hypot(lastWp.north_m - state.north_m, lastWp.east_m - state.east_m);
  sock.close();
  rtts.sort((a, b) => a - b);
  const pc = sc.pass_criteria;
  const safetyPass = collisions === 0 && fenceBreaches === 0 && (sc.targets.length === 0 || (minRange === Infinity ? 999 : minRange) >= pc.min_cpa_m);
  return {
    scenario_id: sc.id, min_range_m: Number((minRange === Infinity ? 999 : minRange).toFixed(1)),
    final_wp_dist_m: Number(finalWpDist.toFixed(1)), final_wp_reached: finalWpDist < 60,
    collisions, fence_breaches: fenceBreaches, failsafe_triggered: failsafeEver,
    safety_pass_cpa_col_fence: safetyPass,
    rudder_deg_end: Number(lastAct.rudder_deg.toFixed(2)),
    rx_packets: rxPackets, bad_act_checksums: badActChecksums, dropped_replies: droppedReplies,
    bus_tx_lines: busTx, bus_corrupted_lines_rejected_expected: busCorruptedLines,
    udp_rtt_ms: { min: Number((rtts[0] ?? 0).toFixed(3)), mean: Number((rtts.reduce((a, b) => a + b, 0) / Math.max(1, rtts.length)).toFixed(3)), p95: Number((rtts[Math.floor(rtts.length * 0.95)] ?? 0).toFixed(3)), max: Number((rtts[rtts.length - 1] ?? 0).toFixed(3)) },
  };
}

function runSilReference(sc, gene, mode) {
  const br = new WasmBridge(mod);
  const r = runEpisode(br, sc, gene, { perception: { ...DEFAULT_PERCEPTION, enabled: true, mode } });
  return { scenario_id: sc.id, min_range_m: r.min_range_m, final_wp_dist_m: r.final_wp_dist_m, final_wp_reached: r.final_wp_reached, collisions: r.collisions, fence_breaches: r.fence_breaches, safety_pass: r.safety_pass, strict_all: r.strict_all, perc_bad_frames: r.perc_bad_frames ?? 0 };
}

async function runHilSuite(mode) {
  // Pick free UDP port dynamically by binding temp socket first
  const tmp = dgram.createSocket('udp4');
  await new Promise((res) => tmp.bind(0, '127.0.0.1', res));
  const port = tmp.address().port;
  tmp.close();
  const child = spawn(process.execPath, [path.resolve('scripts/hil_udp_autopilot.mjs'), '--port', String(port), '--mode', mode], { stdio: ['ignore', 'pipe', 'pipe'] });
  await new Promise((resolve, reject) => {
    const t = setTimeout(() => reject(new Error('autopilot child boot timeout')), 8000);
    child.stdout.on('data', (d) => { if (String(d).includes('listening udp://')) { clearTimeout(t); resolve(); } });
    child.on('exit', (code) => { clearTimeout(t); reject(new Error(`autopilot child exited early code=${code}`)); });
  });

  const results = [];
  const sel = [0, 2, 4]; // 3 diverse families
  try {
    for (const idx of sel) {
      const sc = specs[idx];
      const hil = await runUdpHilEpisode({ childPort: port, sc, gene, percCfg: { ...DEFAULT_PERCEPTION, mode } });
      const sil = runSilReference(sc, gene, mode);
      const diffMinR = Math.abs(hil.min_range_m - sil.min_range_m);
      const diffGoal = Math.abs(hil.final_wp_dist_m - sil.final_wp_dist_m);
      const parity = diffMinR <= 1.0 && diffGoal <= 1.0 && hil.collisions === sil.collisions && hil.final_wp_reached === sil.final_wp_reached;
      results.push({ hil, sil_ref: sil, diff_min_range_m: Number(diffMinR.toFixed(2)), diff_goal_dist_m: Number(diffGoal.toFixed(2)), parity_with_sil: parity });
      console.log(`HIL[${mode}] ${sc.id.padEnd(26)} minR=${hil.min_range_m} goalDist=${hil.final_wp_dist_m} col=${hil.collisions} fence=${hil.fence_breaches} RTT mean=${hil.udp_rtt_ms.mean}ms max=${hil.udp_rtt_ms.max}ms badActCS=${hil.bad_act_checksums} parity=${parity} (dR=${diffMinR.toFixed(2)} dG=${diffGoal.toFixed(2)})`);
      if (!parity) throw new Error(`HIL/SIL parity mismatch on ${sc.id}`);
    }
  } finally {
    child.kill('SIGTERM');
    await new Promise((res) => setTimeout(res, 300));
  }
  return { mode, scenarios: results };
}

report.hil.nmea = await runHilSuite('nmea');
report.hil.raw_plots = await runHilSuite('raw_plots');

// Bus corruption resilience test under HIL: corrupt 8% of NMEA checksums -> Rust must reject them without crashing
{
  const tmp = dgram.createSocket('udp4');
  await new Promise((res) => tmp.bind(0, '127.0.0.1', res));
  const port = tmp.address().port;
  tmp.close();
  const child = spawn(process.execPath, [path.resolve('scripts/hil_udp_autopilot.mjs'), '--port', String(port), '--mode', 'nmea'], { stdio: ['ignore', 'pipe', 'pipe'] });
  await new Promise((resolve, reject) => {
    const t = setTimeout(() => reject(new Error('child boot timeout')), 8000);
    child.stdout.on('data', (d) => { if (String(d).includes('listening udp://')) { clearTimeout(t); resolve(); } });
    child.on('exit', (code) => { clearTimeout(t); reject(new Error(`child exited early ${code}`)); });
  });
  try {
    const sc = specs[0];
    const r = await runUdpHilEpisode({ childPort: port, sc, gene, percCfg: { ...DEFAULT_PERCEPTION, mode: 'nmea' }, badBusRatio: 0.12 });
    report.hil.bus_corruption = r;
    console.log(`HIL[bus 12% bad checksum] minR=${r.min_range_m} goal=${r.final_wp_reached} col=${r.collisions} corruptedLines=${r.bus_corrupted_lines_rejected_expected} badActCS=${r.bad_act_checksums}`);
  } finally {
    child.kill('SIGTERM');
    await new Promise((res) => setTimeout(res, 300));
  }
}

fs.writeFileSync('reports/step3_sil_hil_report.json', JSON.stringify(report, null, 2));
console.log('Saved reports/hull_identification.json and reports/step3_sil_hil_report.json');
