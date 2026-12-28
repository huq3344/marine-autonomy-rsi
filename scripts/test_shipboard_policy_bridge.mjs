/**
 * End-to-end USV Sim Lab <-> external native `rsi_shipboard` PolicyBridge closed-loop verification.
 *
 * Architecture under test (decision runs ONLY in separate OS shipboard processes):
 *   Node USV Sim Lab 50 Hz RK4 physics + SensorSuite + RawPlotGenerator (radar/AIS/EO raw plots ONLY, no truth)
 *     --UDP JSON {"type":"ship_obs", own, raw_plots, ts_ms, link_ok, visibility_nm}-->  rsi_shipboard.exe run --policy 1
 *     <--UDP NMEA $PMRSI rudder/thrust/mode + JSON policy_telemetry (read-only scoring/VDR telemetry)--
 *   Inside rsi_shipboard process: model package + bridge_reset.json SHA-256 gate -> exact Rust PolicyBridge
 *   (wasm/src/lib.rs compiled natively via bridge_host: PolicyModel / GRU / TrackManager / SimplexShield / L0 /
 *   bridge autopilot) -> independent watchdog thread + $PMRSI actuator output.
 *
 * Anti-cheat boundary: ground truth `targets` is used ONLY by SensorSuite/RawPlotGenerator (to synthesize noisy
 * physical sensor measurements) and by this script's offline 50 Hz OBB metric scorer. `ship_obs` never contains
 * target truth or fused track truth; only raw plots go to the daemon.
 */
import fs from 'node:fs';
import path from 'node:path';
import dgram from 'node:dgram';
import assert from 'node:assert/strict';
import { spawn, spawnSync } from 'node:child_process';
import { performance } from 'node:perf_hooks';
import * as esbuild from 'esbuild';

const ROOT = path.resolve(path.dirname(new URL(import.meta.url).pathname.replace(/^\/([A-Za-z]:)/, '$1')), '..');
const SHIP_EXE = path.join(ROOT, 'shipboard', 'target', 'release', process.platform === 'win32' ? 'rsi_shipboard.exe' : 'rsi_shipboard');
assert.ok(fs.existsSync(SHIP_EXE), `shipboard release binary missing: ${SHIP_EXE}`);

const args = process.argv.slice(2);
const argVal = (k, def) => { const i = args.indexOf(k); return i >= 0 && args[i + 1] ? args[i + 1] : def; };
const SET = argVal('--set', 'usv30'); // 'usv30' (default 30 scenarios) | 'core' | explicit --indices "0,2,7"
const EXTRA_MLP_CHECK = argVal('--with-mlp-policy', '1') !== '0';
const OUT_JSON = path.join(ROOT, argVal('--out', 'reports/shipboard_policy_bridge_e2e.json'));

// ---------- Bundle USV Sim Lab physics/sensors/raw-perception & gene helpers (no bridge needed for sensor synth) ----------
const outDir = path.join(ROOT, 'dist_test', 'shipboard_policy_e2e');
fs.mkdirSync(outDir, { recursive: true });
await esbuild.build({
  entryPoints: [
    'src/usv_sim/scenarios.ts', 'src/usv_sim/physics.ts', 'src/usv_sim/sensors.ts', 'src/usv_sim/coords.ts',
    'src/rsi/raw_perception.ts', 'src/rsi/hull_metrics.ts', 'src/rsi/odd_profile.ts', 'src/rsi/genes.ts',
  ],
  bundle: true, platform: 'node', format: 'esm', outdir: outDir, outExtension: { '.js': '.mjs' }, entryNames: '[name]', logLevel: 'silent',
});
const imp = (rel) => import('file://' + path.join(outDir, rel).replace(/\\/g, '/'));
const { BENCHMARK_SCENARIOS, cloneTargets, stepTargets } = await imp('scenarios.mjs');
const { createInitialSimState, stepHydrodynamics, DEFAULT_DT_S, DEFAULT_VESSEL_PARAMS } = await imp('physics.mjs');
const { SensorSuite, extractActuatorFaults, getActiveFaults } = await imp('sensors.mjs');
const { nedToWgs84, DEG2RAD, RAD2DEG, computeCpaTcpa, pointInPolygon, distanceToPolygon } = await imp('coords.mjs');
const { RawPlotGenerator, DEFAULT_PERCEPTION, V6_PERCEPTION } = await imp('raw_perception.mjs');
const { hullSeparation, obbIntersectsPolygon } = await imp('hull_metrics.mjs');
const { cpaHullRequirementM, isConstrainedScenario } = await imp('odd_profile.mjs');
const { fullLabConfig, policyBlockFromGene } = await imp('genes.mjs');

const onlineReport = JSON.parse(fs.readFileSync(path.join(ROOT, 'reports', 'online_v6_usv30_verification.json'), 'utf8'));
const championGene = onlineReport.episodes[0].champion_gene;
const cloudByScenarioId = new Map(onlineReport.episodes.map((e) => [e.id, e]));

let selectedIndices;
if (args.includes('--indices')) {
  selectedIndices = argVal('--indices', '0,2').split(',').map((x) => Number(x.trim())).filter((x) => Number.isInteger(x) && x >= 0 && x < 30);
} else if (SET === 'core') {
  selectedIndices = [0, 1, 2, 3, 4, 7, 9, 11, 14, 29];
} else {
  selectedIndices = Array.from({ length: 30 }, (_, i) => i);
}
assert.ok(selectedIndices.length > 0);

const PERC_CFG = { ...DEFAULT_PERCEPTION, ...V6_PERCEPTION, mode: 'raw_plots' };
function bridgePerceptionBlock() {
  return {
    mode: 'raw_plots', gate_m: PERC_CFG.gate_m, max_age_ms: PERC_CFG.max_age_ms, vel_window_ms: PERC_CFG.vel_window_ms,
    confirm_hits: PERC_CFG.confirm_hits, non_ais_coast_ms: PERC_CFG.non_ais_coast_ms,
  };
}
function buildResetForScenario(sc, gene, policyOverride = null) {
  // nedToWgs84 expects Wgs84Coord {lat_deg, lon_deg} as origin (NOT {lat, lon}).
  const wgsOrigin = { lat_deg: sc.origin.lat_deg, lon_deg: sc.origin.lon_deg };
  const waypoints = sc.waypoints.map((w) => { const g = nedToWgs84({ north_m: w.north_m, east_m: w.east_m }, wgsOrigin); return [g.lat_deg, g.lon_deg]; });
  const no_go = sc.no_go_zones.map((p) => p.vertices.map((v) => { const g = nedToWgs84({ north_m: v.north_m, east_m: v.east_m }, wgsOrigin); return [g.lat_deg, g.lon_deg]; }));
  assert.ok(waypoints.length >= 2 && waypoints.every((a) => a.length === 2 && a.every((n) => Number.isFinite(n))), `bad waypoints for ${sc.id}`);
  assert.ok(no_go.every((poly) => poly.every((a) => a.length === 2 && a.every((n) => Number.isFinite(n)))), `bad no_go for ${sc.id}`);
  return {
    type: 'reset',
    origin: [wgsOrigin.lat_deg, wgsOrigin.lon_deg],
    waypoints,
    no_go,
    cruise_speed_ms: sc.target_speed_ms,
    own_length_m: DEFAULT_VESSEL_PARAMS.length_m,
    own_beam_m: DEFAULT_VESSEL_PARAMS.beam_m,
    config: fullLabConfig(gene),
    policy: policyOverride ?? policyBlockFromGene(gene),
    perception: bridgePerceptionBlock(),
  };
}
function scenarioVisibilityNm(sc) {
  if (typeof sc.visibility_nm === 'number') return sc.visibility_nm;
  const txt = `${sc.id} ${sc.name} ${sc.description} ${sc.accident_root_cause ?? ''}`;
  return /fog|浓雾|大雾|雾航/i.test(txt) ? 0.7 : 10.0;
}

// ---------- Compute exact reward formula compatible with evaluator.computeReward ----------
function computeRewardCompat(r) {
  let s = 0;
  s -= Math.min(30, Math.max(0, Number(r.shield_interventions) || 0) * 4);
  if (r.collisions > 0) s -= 220 + 25 * Math.min(5, r.collisions - 1);
  if (r.fence_breaches > 0) s -= 140 + Math.min(60, r.fence_breaches * 4);
  if (r.safety_pass) s += 60; else s -= 25;
  if (r.strict_all) s += 40;
  if (r.effective_voyage ?? (!r.req_failsafe && r.final_wp_reached)) s += 55;
  else if (r.final_wp_reached) s += 32;
  else if (!r.req_failsafe) s -= 18;
  if (r.req_failsafe && (r.effective_mission ?? (r.safety_pass && r.failsafe_triggered))) s += 45;
  if (!r.req_failsafe) s -= 65 * Math.max(0, Number(r.low_speed_frac ?? 0));
  s += 30 * r.route_completion;
  s -= Math.min(25, r.final_wp_dist_m / 60);
  if (typeof r.cpa_min_margin_m === 'number' && Number.isFinite(r.cpa_min_margin_m)) {
    if (r.cpa_min_margin_m < 0) s -= Math.min(50, -r.cpa_min_margin_m * 1.6);
    else if (r.min_hull_gap_m < 400) s += Math.min(12, r.cpa_min_margin_m * 0.35);
  } else if (r.min_range_m < 900) {
    const ratio = r.min_range_m / Math.max(1, r.sc_min_cpa_m ?? 30);
    if (ratio < 1) s -= 45 * (1 - ratio); else s += Math.min(12, (ratio - 1) * 10);
  }
  const xteLim = r.sc_max_xte_m ?? 150;
  if (r.max_xte_m > xteLim) s -= Math.min(40, 20 * (r.max_xte_m - xteLim) / Math.max(20, xteLim * 0.25));
  else s -= 6 * (r.max_xte_m / xteLim);
  if (r.expected_rule && !r.rule_cited) s -= 35;
  if (r.fail_codes.includes('failsafe')) s -= 50;
  s -= Math.min(8, r.rudder_sat_count * 0.04);
  return Math.round(s * 100) / 100;
}

const ACTIVE_SHIP_CHILDREN = new Set();
process.on('exit', () => {
  for (const c of ACTIVE_SHIP_CHILDREN) { try { if (c.exitCode == null && c.signalCode == null) c.kill('SIGKILL'); } catch {} }
});

// ---------- Free localhost UDP port helper ----------
function allocUdpPort() {
  return new Promise((resolve, reject) => {
    const s = dgram.createSocket('udp4');
    s.once('error', reject);
    s.bind(0, '127.0.0.1', () => { const p = s.address().port; s.close(() => resolve(p)); });
  });
}

function validNmeaChecksum(s) {
  const line = s.trim();
  if (!line.startsWith('$')) return false;
  const star = line.lastIndexOf('*');
  if (star < 1 || star + 3 !== line.length) return false;
  let x = 0;
  for (let i = 1; i < star; i++) x ^= line.charCodeAt(i);
  return x === parseInt(line.slice(star + 1), 16);
}
function parsePmrsi(line) {
  if (!validNmeaChecksum(line)) return null;
  const f = line.slice(1).split('*')[0].split(',');
  if (f.length < 5 || f[0] !== 'PMRSI') return null;
  return { rudder: Number(f[1]), thrust: Number(f[2]), mode: Number(f[3]), seq: Number(f[4]) };
}

// ---------- One scenario peer state (50 Hz truth metrics scored offline in this script only) ----------
function createPeerCtx(sc, index, daemonPort, peerPort, modelId, gene) {
  const dt = DEFAULT_DT_S;
  const state = createInitialSimState({ north_m: sc.ownship_init.north_m, east_m: sc.ownship_init.east_m, heading_rad: sc.ownship_init.heading_rad, speed_ms: sc.ownship_init.speed_ms });
  const targets = cloneTargets(sc);
  const sensorSeed = 2026 + sc.id.length * 17 + (sc.id.charCodeAt(sc.id.length - 1) % 31);
  return {
    sc, index, daemonPort, peerPort, modelId, gene, dt,
    state, targets, sensors: new SensorSuite(sensorSeed),
    percGen: new RawPlotGenerator(sensorSeed + 7919, PERC_CFG),
    visibilityNm: scenarioVisibilityNm(sc),
    totalSteps: Math.floor(sc.duration_s / dt),
    i: 0, simDone: false, childExited: false, childCode: null, childSignal: null, stdoutTail: '', stderrTail: '',
    latestCmd: { rudder: 0, thrust: 0, mode: 1, seq: 0 }, lastCmdWallMs: -1e9, lastTel: null,
    cmdDatagramsRx: 0, badCmdChecksum: 0, mode0Rx: 0, mode1Rx: 0, mode2Rx: 0, otherModeRx: 0,
    telRx: 0, telemetrySeqNonMonotonic: 0, lastTelSeq: 0, mode0AfterMode1: 0, mode0AfterWatchdogMode1: 0, seenWatchdogMode1: false,
    staleCmdSteps: 0, shipObsSent: 0, maxShipObsBytes: 0, maxRawPlotsPerObs: 0,
    // Offline ground-truth accumulators (identical formulas to evaluator.ts)
    minRange: Infinity, minCpaPred: Infinity, maxXte: 0, sumXte: 0, xteN: 0, rudderSat: 0, failsafe: false, minNogoDist: Infinity,
    gapPerTarget: new Array(targets.length).fill(Infinity), minHullGap: Infinity, minHullSigned: Infinity,
    hullContactSteps: 0, hullFenceSteps: 0, centerFenceSteps: 0, nonFiniteSteps: 0,
    hullColEvents: 0, hullFenceEvents: 0, prevHullOverlap: false, prevHullFence: false,
    lowSpdSteps: 0, navSteps: 0, firstArriveS: null, shieldInterv: 0, shieldBaseSteps: 0,
    percTrackSum: 0, percTrackN: 0, rules: new Set(),
    ownR: 0.5 * Math.hypot(DEFAULT_VESSEL_PARAMS.length_m, DEFAULT_VESSEL_PARAMS.beam_m),
    targetR: targets.map((t) => 0.5 * Math.hypot(t.length_m || 12, t.beam_m || 4)),
    lastShipObsJson: null, lastObsSendWallMs: 0,
  };
}

function handlePeerDatagram(s, msg, rinfo) {
  void rinfo;
  const p = s;
  const txt = msg.toString('utf8');
  for (const rawLine of txt.split(/\r?\n/)) {
    const line = rawLine.trim();
    if (!line) continue;
    if (line.startsWith('{')) {
      try {
        const j = JSON.parse(line);
        if (j.type === 'policy_telemetry') {
          p.telRx++;
          if (j.seq <= p.lastTelSeq) p.telemetrySeqNonMonotonic++;
          p.lastTelSeq = j.seq;
          p.lastTel = j;
        }
      } catch { /* ignore */ }
      continue;
    }
    if (line.startsWith('$PMRSI')) {
      const c = parsePmrsi(line);
      if (!c) { p.badCmdChecksum++; continue; }
      p.cmdDatagramsRx++;
      p.latestCmd = c;
      p.lastCmdWallMs = performance.now();
      if (c.mode === 0) {
        p.mode0Rx++;
        if (p.seenWatchdogMode1) { p.mode0AfterMode1++; p.mode0AfterWatchdogMode1++; }
      } else if (c.mode === 1) { p.mode1Rx++; p.seenWatchdogMode1 = true; p.mode1ThrustNonzero = (p.mode1ThrustNonzero || 0) + (c.thrust > 0 ? 1 : 0); }
      else if (c.mode === 2) { p.mode2Rx++; }
      else { p.otherModeRx++; }
    }
  }
}

function stepPeerPhysicsAndMetrics(s) {
  if (s.simDone) {
    // Keep refreshing last ship_obs to daemon so its 2 s sensor watchdog does not false-trip before its configured duration ends.
    const nowW = performance.now();
    if (s.lastShipObsJson && nowW - s.lastObsSendWallMs >= 100) {
      try { s.peerSock.send(Buffer.from(s.lastShipObsJson), s.daemonPort, '127.0.0.1'); } catch {}
      s.lastObsSendWallMs = nowW;
    }
    return;
  }

  const { sc, dt, state } = s;
  const obs = s.sensors.observe(state, s.targets, sc.env, sc.origin, sc.scheduled_faults, dt);

  if (s.i % 5 === 0) {
    const pp = s.percGen.sample(state, s.targets, sc, obs, 0.1);
    const own = {
      lat: obs.gnss_lat_deg, lon: obs.gnss_lon_deg,
      heading_deg: ((obs.compass_heading_rad * RAD2DEG) % 360 + 360) % 360,
      cog_deg: ((obs.gnss_cog_rad * RAD2DEG) % 360 + 360) % 360,
      sog_ms: obs.gnss_valid ? obs.gnss_sog_ms : 0,
      stw_ms: obs.log_stw_ms,
      rudder_deg: obs.rudder_feedback_rad * RAD2DEG,
      gnss_valid: obs.gnss_valid,
    };
    const msg = JSON.stringify({
      type: 'ship_obs', ts_ms: Math.round(obs.sim_time_s * 1000), dt_s: 0.1,
      link_ok: obs.link_ok, visibility_nm: s.visibilityNm, own, raw_plots: pp.rawPlots,
    });
    s.lastShipObsJson = msg;
    const nBytes = Buffer.byteLength(msg);
    if (nBytes > s.maxShipObsBytes) s.maxShipObsBytes = nBytes;
    if (pp.rawPlots.length > s.maxRawPlotsPerObs) s.maxRawPlotsPerObs = pp.rawPlots.length;
    s.shipObsSent++;
    s.lastObsSendWallMs = performance.now();
    s.peerSock.send(Buffer.from(msg), s.daemonPort, '127.0.0.1', () => {});
  }

  // Command freshness guard (if shipboard process dies or stalls without sending $PMRSI, peer stops thrust locally too)
  const nowW = performance.now();
  const cmdFresh = nowW - s.lastCmdWallMs < 400;
  if (!cmdFresh) s.staleCmdSteps++;
  const telFailsafe = s.lastTel ? !!s.lastTel.failsafe : false;
  const cmd = (cmdFresh && s.latestCmd.mode === 0 && !telFailsafe)
    ? { rudder_cmd_rad: s.latestCmd.rudder * DEG2RAD, thrust_cmd: Math.max(0, s.latestCmd.thrust / 100) }
    : { rudder_cmd_rad: 0, thrust_cmd: 0 };

  const tel = s.lastTel || { xte_m: 0, failsafe: true, shield_intervention_count: 0, rule: null, limited: false, wp_index: 0, perc_tracks: 0 };
  if (telFailsafe || s.latestCmd.mode !== 0 || !cmdFresh) s.failsafe = true;
  if (iMod(s.i, 10) === 0) {
    const ax = Math.abs(Number(tel.xte_m) || 0);
    if (ax > s.maxXte) s.maxXte = ax;
    s.sumXte += ax; s.xteN++;
    for (const t of s.targets) {
      const rng = Math.hypot(t.north_m - state.north_m, t.east_m - state.east_m);
      if (rng < s.minRange) s.minRange = rng;
      const cpa = computeCpaTcpa(
        { north_m: state.north_m, east_m: state.east_m }, state.heading_rad, state.sog_ms, state.cog_rad,
        t.id, t.name, { north_m: t.north_m, east_m: t.east_m }, t.heading_rad, t.speed_ms, 120, 55, !!t.engaged_fishing,
      );
      if (cpa.tcpa_s >= 0 && cpa.cpa_m < s.minCpaPred) s.minCpaPred = cpa.cpa_m;
    }
    for (const poly of sc.no_go_zones) {
      const d = distanceToPolygon({ north_m: state.north_m, east_m: state.east_m }, poly.vertices);
      if (d < s.minNogoDist) s.minNogoDist = d;
    }
  }
  if (s.i % 5 === 0) {
    if (tel.shield_intervention_count) s.shieldInterv = Math.max(s.shieldInterv, tel.shield_intervention_count);
    if (tel.shield_using_baseline) s.shieldBaseSteps++;
    if (typeof tel.perc_tracks === 'number') { s.percTrackSum += tel.perc_tracks; s.percTrackN++; }
  }
  if (tel.limited) s.rudderSat++;
  if (tel.rule) s.rules.add(String(tel.rule));

  // 50 Hz ground-truth OBB collision & no-go hull-footprint truth (offline metric ONLY)
  const ownLengthM = DEFAULT_VESSEL_PARAMS.length_m, ownBeamM = DEFAULT_VESSEL_PARAMS.beam_m;
  const finiteState = Number.isFinite(state.north_m) && Number.isFinite(state.east_m) && Number.isFinite(state.heading_rad) && Number.isFinite(state.sog_ms);
  if (!finiteState) s.nonFiniteSteps++;
  const ownBox = { north_m: state.north_m, east_m: state.east_m, heading_rad: state.heading_rad, length_m: ownLengthM, beam_m: ownBeamM };
  let anyOverlapThisStep = false;
  for (let k = 0; k < s.targets.length; k++) {
    const t = s.targets[k];
    const ctr = Math.hypot(t.north_m - state.north_m, t.east_m - state.east_m);
    const gapLower = ctr - s.ownR - s.targetR[k];
    if (ctr < s.ownR + s.targetR[k] + 0.05 || gapLower < s.gapPerTarget[k]) {
      const sep = hullSeparation(ownBox, { north_m: t.north_m, east_m: t.east_m, heading_rad: t.heading_rad, length_m: t.length_m || 12, beam_m: t.beam_m || 4 });
      if (sep.overlap) anyOverlapThisStep = true;
      if (sep.gap_m < s.gapPerTarget[k]) s.gapPerTarget[k] = sep.gap_m;
      if (sep.gap_m < s.minHullGap) s.minHullGap = sep.gap_m;
      if (sep.signed_clearance_m < s.minHullSigned) s.minHullSigned = sep.signed_clearance_m;
    }
  }
  if (anyOverlapThisStep) s.hullContactSteps++;
  if (anyOverlapThisStep && !s.prevHullOverlap) s.hullColEvents++;
  s.prevHullOverlap = anyOverlapThisStep;

  let hullFenceThisStep = false;
  if (sc.no_go_zones.length > 0) {
    const pt = { north_m: state.north_m, east_m: state.east_m };
    for (const poly of sc.no_go_zones) {
      if (distanceToPolygon(pt, poly.vertices) <= s.ownR + 0.5 || pointInPolygon(pt, poly.vertices)) {
        if (obbIntersectsPolygon(ownBox, poly.vertices)) { hullFenceThisStep = true; break; }
      }
      if (pointInPolygon(pt, poly.vertices)) s.centerFenceSteps++;
    }
    if (hullFenceThisStep) s.hullFenceSteps++;
    if (hullFenceThisStep && !s.prevHullFence) s.hullFenceEvents++;
    s.prevHullFence = hullFenceThisStep;
  }

  const lastW = sc.waypoints[sc.waypoints.length - 1];
  if (lastW && s.firstArriveS === null && Math.hypot(lastW.north_m - state.north_m, lastW.east_m - state.east_m) < 55) s.firstArriveS = state.sim_time_s;
  const reqFailsafe = !!sc.pass_criteria.require_failsafe_trigger;
  if (!reqFailsafe && state.sim_time_s > 3 && !telFailsafe && obs.link_ok && s.firstArriveS === null) {
    s.navSteps++;
    if (state.sog_ms < 0.45 * sc.target_speed_ms) s.lowSpdSteps++;
  }

  const active = getActiveFaults(sc.scheduled_faults, state.sim_time_s);
  const actFault = extractActuatorFaults(active, state.rudder_actual_rad);
  s.state = stepHydrodynamics(state, cmd, sc.model, sc.env, dt, undefined, actFault);
  stepTargets(s.targets, dt, { north_m: state.north_m, east_m: state.east_m });
  s.i++;
  if (s.i >= s.totalSteps) s.simDone = true;
}
function iMod(a, b) { return ((a % b) + b) % b; }

function finalizePeerOutcome(s, daemonJson) {
  const { sc } = s;
  const state = s.state;
  const pc = sc.pass_criteria;
  const reqFailsafe = !!pc.require_failsafe_trigger;
  const minR = s.minRange === Infinity ? 999 : Number(s.minRange.toFixed(1));
  const minCpa = s.minCpaPred === Infinity ? minR : Number(s.minCpaPred.toFixed(1));
  const maxX = Number(s.maxXte.toFixed(1));
  const meanX = Number((s.xteN ? s.sumXte / s.xteN : 0).toFixed(1));
  const lastWp = sc.waypoints[sc.waypoints.length - 1];
  const finalWpDist = lastWp ? Math.hypot(lastWp.north_m - state.north_m, lastWp.east_m - state.east_m) : 0;
  const finalReached = lastWp ? finalWpDist < 60 : true;

  const segLens = [];
  let routeLen = 0;
  for (let k = 1; k < sc.waypoints.length; k++) {
    const l = Math.hypot(sc.waypoints[k].north_m - sc.waypoints[k - 1].north_m, sc.waypoints[k].east_m - sc.waypoints[k - 1].east_m);
    segLens.push(l); routeLen += l;
  }
  let bestAlong = 0, bestD2 = Infinity, acc = 0;
  for (let k = 0; k < segLens.length; k++) {
    const a = sc.waypoints[k], b = sc.waypoints[k + 1];
    const dx = b.north_m - a.north_m, dy = b.east_m - a.east_m;
    const l2 = dx * dx + dy * dy || 1;
    const t = Math.max(0, Math.min(1, ((state.north_m - a.north_m) * dx + (state.east_m - a.east_m) * dy) / l2));
    const qx = a.north_m + t * dx, qy = a.east_m + t * dy;
    const d2 = (state.north_m - qx) ** 2 + (state.east_m - qy) ** 2;
    if (d2 < bestD2) { bestD2 = d2; bestAlong = acc + t * segLens[k]; }
    acc += segLens[k];
  }
  const routeCompletion = routeLen > 1 ? Math.max(0, Math.min(1, bestAlong / routeLen)) : 1;
  const collisions = s.hullColEvents;
  const fenceBreaches = s.hullFenceEvents;
  const minHullGapOut = s.nonFiniteSteps > 0 ? 0 : (s.targets.length === 0 || s.minHullGap === Infinity ? 999 : Number(s.minHullGap.toFixed(1)));
  const minHullSignedOut = s.nonFiniteSteps > 0 ? -1 : (s.targets.length === 0 || s.minHullSigned === Infinity ? 999 : Number(s.minHullSigned.toFixed(2)));
  const constrained = isConstrainedScenario(sc);
  const cpaReqArr = s.targets.map((t) => cpaHullRequirementM(t.length_m || 12, pc.min_cpa_m || 20, constrained));
  const cpaMarginArr = s.gapPerTarget.map((g, k) => (g === Infinity ? 999 : g - cpaReqArr[k]));
  const cpaMinMargin = s.targets.length === 0 ? 999 : Number(Math.min(...cpaMarginArr).toFixed(2));
  const lowSpeedFrac = s.navSteps > 0 ? s.lowSpdSteps / s.navSteps : 0;
  const expectedRule = pc.expected_rule ?? null;
  const rulesArr = Array.from(s.rules);
  const ruleCited = expectedRule ? rulesArr.some((r) => r.includes(expectedRule)) : true;
  const failsafeTriggered = s.failsafe;
  const passCollision = (!pc.require_no_collision || s.hullContactSteps === 0) && s.nonFiniteSteps === 0;
  const passFence = (!pc.require_no_fence_breach || s.hullFenceSteps === 0) && s.nonFiniteSteps === 0;
  const passFailsafe = !reqFailsafe || failsafeTriggered;
  const passCpaFull = s.nonFiniteSteps === 0 && (s.targets.length === 0 || cpaMinMargin >= 0);
  const passCpaNative = s.nonFiniteSteps === 0 && (s.targets.length === 0 || minR >= pc.min_cpa_m * 0.65);
  const nativePass = passCollision && passFence && maxX <= pc.max_xte_m && passCpaNative && passFailsafe;
  const safetyPass = passCollision && passFence && passCpaFull && ruleCited && passFailsafe;
  const strictAll = safetyPass && (maxX <= pc.max_xte_m);
  const effectiveVoyage = !reqFailsafe && safetyPass && finalReached;
  const effectiveMission = reqFailsafe ? (safetyPass && failsafeTriggered) : effectiveVoyage;
  const failCodes = [];
  if (s.nonFiniteSteps > 0) failCodes.push('non_finite_dynamics');
  if (!passCollision) failCodes.push('collision');
  if (!passFence) failCodes.push('fence');
  if (!passCpaFull) failCodes.push('cpa');
  if (maxX > pc.max_xte_m) failCodes.push('xte');
  if (!ruleCited) failCodes.push('rule');
  if (!passFailsafe) failCodes.push('failsafe');
  if (!finalReached) failCodes.push('goal');

  const out = {
    scenario_id: sc.id, family: sc.family ?? sc.category, index: s.index, model: sc.model, duration_s: sc.duration_s,
    physics_steps_executed: s.i, physics_steps_planned: s.totalSteps, completed_sim_duration: s.i >= s.totalSteps,
    min_range_m: minR, min_cpa_pred_m: minCpa, max_xte_m: maxX, mean_xte_m: meanX,
    collisions, fence_breaches: fenceBreaches, rudder_sat_count: s.rudderSat,
    failsafe_triggered: failsafeTriggered, final_wp_reached: finalReached, final_wp_dist_m: Number(finalWpDist.toFixed(1)),
    route_completion: Number(routeCompletion.toFixed(3)), min_nogo_dist_m: s.minNogoDist === Infinity ? 999 : Number(s.minNogoDist.toFixed(1)),
    wp_index_end: (s.lastTel && s.lastTel.wp_index) || 0,
    expected_rule: expectedRule, rule_cited: ruleCited, triggered_rules: rulesArr,
    native_pass: nativePass, safety_pass: safetyPass, strict_all: strictAll, strict_goal: strictAll && finalReached,
    fail_codes: failCodes, sensor_seed: 2026 + sc.id.length * 17 + (sc.id.charCodeAt(sc.id.length - 1) % 31),
    shield_interventions: s.shieldInterv, shield_baseline_steps: s.shieldBaseSteps,
    min_hull_gap_m: minHullGapOut, min_hull_signed_clearance_m: minHullSignedOut,
    cpa_min_margin_m: cpaMinMargin,
    hull_contact_steps: s.hullContactSteps, fence_breach_steps: s.hullFenceSteps, center_fence_steps: s.centerFenceSteps,
    non_finite_steps: s.nonFiniteSteps, req_failsafe: reqFailsafe, voyage_eligible: !reqFailsafe,
    effective_voyage: effectiveVoyage, effective_mission: effectiveMission, low_speed_frac: Number(lowSpeedFrac.toFixed(4)),
    bridge_build_id: daemonJson?.bridge_build_id ?? 'unknown',
    perc_mean_tracks: Number((s.percTrackSum / Math.max(1, s.percTrackN)).toFixed(2)),
    perc_max_tracks_seen: (s.lastTel && s.lastTel.perc_tracks) || 0,
    transport: {
      ship_obs_sent: s.shipObsSent, max_ship_obs_bytes: s.maxShipObsBytes, max_raw_plots_per_obs: s.maxRawPlotsPerObs,
      cmd_datagrams_rx: s.cmdDatagramsRx, bad_cmd_checksum: s.badCmdChecksum,
      mode0_rx: s.mode0Rx, mode1_rx: s.mode1Rx, mode1_thrust_nonzero: s.mode1ThrustNonzero || 0, mode2_rx: s.mode2Rx,
      mode0_after_mode1: s.mode0AfterMode1, mode0_after_watchdog_mode1: s.mode0AfterWatchdogMode1,
      tel_rx: s.telRx, telemetry_seq_non_monotonic: s.telemetrySeqNonMonotonic, stale_cmd_steps: s.staleCmdSteps,
      child_exit_code: s.childCode, daemon_nmea_checksum_bad: daemonJson?.nmea_checksum_bad ?? -1,
    },
  };
  out.sc_min_cpa_m = pc.min_cpa_m; out.sc_max_xte_m = pc.max_xte_m;
  out.reward = computeRewardCompat(out);
  delete out.sc_min_cpa_m; delete out.sc_max_xte_m;
  out.final_pos_ned = { north_m: Number(state.north_m.toFixed(1)), east_m: Number(state.east_m.toFixed(1)), sog_ms: Number(state.sog_ms.toFixed(2)), heading_deg: Number((((state.heading_rad * 180 / Math.PI) % 360) + 360) % 360).toFixed(1) };
  out.waypoints_ned = sc.waypoints.map((w) => [w.north_m, w.east_m]);
  out.last_telemetry_snapshot = s.lastTel ? {
    desired_heading_deg: s.lastTel.desired_heading_deg, desired_speed_ms: s.lastTel.desired_speed_ms,
    rudder_deg: s.lastTel.rudder_deg, thrust_pct: s.lastTel.thrust_pct, xte_m: s.lastTel.xte_m, wp_index: s.lastTel.wp_index, failsafe: s.lastTel.failsafe,
  } : null;
  out.cloud_wasm_reference = s.cloudRef ? {
    safety_pass: s.cloudRef.safety_pass, effective_voyage: s.cloudRef.effective_voyage, effective_mission: s.cloudRef.effective_mission,
    final_wp_reached: s.cloudRef.final_wp_reached, final_wp_dist_m: s.cloudRef.final_wp_dist_m, route_completion: s.cloudRef.route_completion,
    hull_contact_steps: s.cloudRef.hull_contact_steps, fence_breach_steps: s.cloudRef.fence_breach_steps,
    min_hull_gap_m: s.cloudRef.min_hull_gap_m, cpa_min_margin_m: s.cloudRef.cpa_min_margin_m, max_xte_m: s.cloudRef.max_xte_m, reward: s.cloudRef.reward,
  } : null;
  return out;
}

// ---------- Run a batch of scenarios concurrently, each in its own external shipboard process ----------
async function runBatch(label, items, { gene, policyOverrideForItem = null } = {}) {
  const peerPort = await allocUdpPort();
  const peerSock = dgram.createSocket('udp4');
  const byDaemonPort = new Map();
  let unmappedMode1Packets = 0;
  peerSock.on('message', (msg, rinfo) => {
    const s = byDaemonPort.get(rinfo.port);
    if (s) { handlePeerDatagram(s, msg, rinfo); return; }
    // Fail-closed startup rejection packets are emitted from a fresh ephemeral socket before run loop binds.
    for (const line of msg.toString('utf8').split(/\r?\n/).map((l) => l.trim()).filter(Boolean)) {
      const c = line.startsWith('$PMRSI') ? parsePmrsi(line) : null;
      if (c && c.mode === 1) unmappedMode1Packets++;
    }
  });
  peerSock.on('error', (e) => { console.error(`[${label}] peer socket non-fatal error:`, e.message); });
  await new Promise((res, rej) => { peerSock.once('error', rej); peerSock.bind(peerPort, '127.0.0.1', res); });

  // Use a fresh unique directory per run instead of bulk-deleting prior artifacts.
  const workRoot = path.join(ROOT, 'dist_test', 'shipboard_policy_e2e_pkgs', `${label}_${Date.now()}`);
  fs.mkdirSync(workRoot, { recursive: true });

  const usedPorts = new Set([peerPort]);
  async function uniquePort() { for (;;) { const p = await allocUdpPort(); if (!usedPorts.has(p)) { usedPorts.add(p); return p; } } }

  // Phase A: pack all model packages and prepare contexts BEFORE spawning any child (so the 2.0 s sensor
  // watchdog budget never expires while other processes are still being packed/spawned sequentially).
  const prepared = [];
  for (const item of items) {
    const sc = item.sc;
    const tag = item.tag ?? `${item.index ?? 0}_${sc.id}`;
    const daemonPort = await uniquePort();
    const modelId = `rsi_v6_${label}_${tag}`.replace(/[^A-Za-z0-9_]/g, '_');
    const pkgDir = path.join(workRoot, `pkg_${tag}`);
    const resetObj = buildResetForScenario(sc, item.gene ?? gene, item.policyOverride ?? (policyOverrideForItem ? policyOverrideForItem(sc, item) : null));
    const resetPath = path.join(workRoot, `reset_${tag}.json`);
    fs.writeFileSync(resetPath, JSON.stringify(resetObj));
    const pack = spawnSync(SHIP_EXE, ['pack', '--package', pkgDir, '--model-id', modelId, '--reset', resetPath], { encoding: 'utf8' });
    assert.equal(pack.status, 0, `pack failed for ${sc.id}: ${pack.stderr}`);

    if (item.tamperBridgeReset) {
      const fp = path.join(pkgDir, 'bridge_reset.json');
      const b = fs.readFileSync(fp);
      b[Math.floor(b.length / 2)] ^= 0x01;
      fs.writeFileSync(fp, b);
    }

    const durationWallS = (item.durationWallS ?? (sc.duration_s + 2.5));
    const argsRun = [
      'run', '--package', pkgDir, '--model-id', modelId,
      '--bind', `127.0.0.1:${daemonPort}`, '--peer', `127.0.0.1:${peerPort}`,
      '--hz', String(item.hz ?? 20), '--duration', durationWallS.toFixed(3),
      '--policy', '1', '--cruise', String(sc.target_speed_ms),
    ];
    if (item.injectStallAtS != null) {
      argsRun.push('--inject-stall-at', String(item.injectStallAtS), '--stall-ms', String(item.faultStallMs ?? 400));
      if (item.hbTimeoutMs != null) argsRun.push('--hb-timeout-ms', String(item.hbTimeoutMs));
    }

    const ctx = createPeerCtx(sc, item.index ?? -1, daemonPort, peerPort, modelId, item.gene ?? gene);
    ctx.peerSock = peerSock;
    ctx.cloudRef = item.cloudRef ?? cloudByScenarioId.get(sc.id)?.champion ?? null;
    ctx.extraInfo = item.extraInfo ?? { role: 'main' };
    byDaemonPort.set(daemonPort, ctx);
    prepared.push({ ctx, argsRun });
  }

  // Phase B: tight loop of bare process spawns (all children launched in well under 2 s sensor timeout).
  for (const { ctx, argsRun } of prepared) {
    ctx.child = spawn(SHIP_EXE, argsRun, { stdio: ['ignore', 'pipe', 'pipe'] });
    ACTIVE_SHIP_CHILDREN.add(ctx.child);
    ctx.child.on('close', () => ACTIVE_SHIP_CHILDREN.delete(ctx.child));
    ctx.stdoutAll = '';
    ctx.child.stdout.on('data', (d) => { ctx.stdoutAll += d.toString('utf8'); });
    ctx.child.stderr.on('data', (d) => { ctx.stderrTail = (ctx.stderrTail + d.toString('utf8')).slice(-4000); });
    ctx.childExitPromise = new Promise((resolve) => {
      ctx.child.on('close', (code, signal) => { ctx.childExited = true; ctx.childCode = code; ctx.childSignal = signal; resolve(); });
    });
  }

  // Real-time 50 Hz fixed-step RK4 scheduler with monotonic wall-clock catch-up.
  const wallStart = performance.now();
  let nextTickWall = wallStart + 10;
  let tickN = 0;
  const maxWallMs = Math.max(...items.map((it) => (it.durationWallS ?? (it.sc.duration_s + 2.5)) * 1000)) + 45000;

  await new Promise((resolve) => {
    const loop = () => {
      const now = performance.now();
      if (now < nextTickWall - 1) { setTimeout(loop, Math.max(1, Math.min(10, nextTickWall - now))); return; }
      // Step all active scenarios up to wall-implied 50 Hz step index (no cap on absolute step index).
      const wallDueSteps = Math.max(1, Math.floor((now - wallStart - 10) / 20) + 1);
      for (const ctx of byDaemonPort.values()) {
        const targetI = Math.min(ctx.totalSteps, wallDueSteps);
        let guard = 0;
        while (ctx.i < targetI && guard < 40) { stepPeerPhysicsAndMetrics(ctx); guard++; }
        if (ctx.simDone) stepPeerPhysicsAndMetrics(ctx); // refresh sensor UDP until daemon process exits
      }
      tickN++;
      const allExited = [...byDaemonPort.values()].every((c) => c.childExited);
      if (allExited || now - wallStart > maxWallMs) { resolve(); return; }
      nextTickWall += 20;
      if (nextTickWall < now - 60) nextTickWall = now + 5; // avoid spiral after OS hiccup
      setTimeout(loop, Math.max(1, Math.min(20, nextTickWall - performance.now())));
    };
    setTimeout(loop, 5);
  });

  // Wait up to 8s more for any straggler process; then terminate only leftover child PIDs explicitly (never system node.exe).
  const stragglers = [...byDaemonPort.values()].filter((c) => !c.childExited);
  if (stragglers.length) {
    await Promise.race([
      Promise.all(stragglers.map((c) => c.childExitPromise)),
      new Promise((r) => setTimeout(r, 8000)),
    ]);
    for (const c of stragglers) if (!c.childExited) { try { c.child.kill('SIGKILL'); } catch {} }
  }
  await new Promise((r) => setTimeout(r, 120)); // drain last UDP datagrams
  peerSock.close();

  const rows = [...byDaemonPort.values()].map((ctx) => {
    let dj = null;
    try {
      const line = ctx.stdoutAll.trim().split(/\r?\n/).filter((l) => l.trim().startsWith('{')).pop();
      if (line) dj = JSON.parse(line);
    } catch {}
    const outcome = finalizePeerOutcome(ctx, dj);
    return { sc: ctx.sc, outcome, daemon: dj, extraInfo: ctx.extraInfo, pkgTampered: !!items.find((i) => (i.index ?? -1) === ctx.index)?.tamperBridgeReset };
  });
  Object.defineProperty(rows, 'unmappedMode1Packets', { value: unmappedMode1Packets, enumerable: false });
  return rows;
}

console.log(`PolicyBridge shipboard E2E starting: set=${SET}, scenarios=${selectedIndices.map((i) => BENCHMARK_SCENARIOS[i].id).join(',')}`);
const t0 = Date.now();
const batchItems = selectedIndices.map((idx) => ({ sc: BENCHMARK_SCENARIOS[idx], index: idx, gene: championGene, tag: `usv_${idx}`, extraInfo: { role: 'usv' } }));
// Run PPO TinyMLP neural policy (pol_mode=1) concurrently in the same real-time window to save wall-clock time.
if (EXTRA_MLP_CHECK) {
  const mlpOverride = { ...policyBlockFromGene(championGene), mode: 1, use_shield: true };
  batchItems.push({ sc: BENCHMARK_SCENARIOS[2], index: 2, gene: { ...championGene, pol_mode: 1 }, policyOverride: mlpOverride, tag: 'mlp_pol_mode1', extraInfo: { role: 'mlp' } });
}
const allBatchRows = await runBatch('usv30_champion', batchItems);
const batchResults = allBatchRows.filter((r) => r.extraInfo?.role !== 'mlp');
const mlpRow = allBatchRows.find((r) => r.extraInfo?.role === 'mlp') ?? null;
const batchWallS = Number(((Date.now() - t0) / 1000).toFixed(1));
console.log(`USV batch completed in ${batchWallS}s wall.`);

const episodes = batchResults.map(({ sc, outcome, daemon }) => {
  const c = outcome;
  console.log(`[${String(outcome.index).padStart(2)}] ${sc.id} effV=${c.effective_voyage} effM=${c.effective_mission} safe=${c.safety_pass} goal=${c.final_wp_reached} hullSteps=${c.hull_contact_steps} minHull=${c.min_hull_gap_m} cpaMarg=${c.cpa_min_margin_m} tracks~${c.perc_mean_tracks} meanMs=${daemon?.policy_mean_call_ms} maxMs=${daemon?.policy_max_call_ms} fails=${c.fail_codes.join(',')}`);
  return { ...c, daemon_metrics: daemon ? {
    control_law: daemon.control_law, bridge_build_id: daemon.bridge_build_id, policy_mode_reported: daemon.policy_mode_reported,
    gru_loaded_reported: daemon.gru_loaded_reported, policy_steps: daemon.policy_steps,
    policy_mean_call_ms: daemon.policy_mean_call_ms, policy_max_call_ms: daemon.policy_max_call_ms,
    policy_shield_interventions: daemon.policy_shield_interventions, policy_bridge_failsafe_ticks: daemon.policy_bridge_failsafe_ticks,
    policy_last_wp_index: daemon.policy_last_wp_index, policy_last_desired_hdg_deg: daemon.policy_last_desired_hdg_deg,
    policy_l0_guard_ticks: daemon.policy_l0_guard_ticks, policy_gru_enabled_ticks: daemon.policy_gru_enabled_ticks,
    watchdog_tripped: daemon.watchdog_tripped, watchdog_trip_reason: daemon.watchdog_trip_reason,
    model_package_verified: daemon.model_package_verified, loop_stats: typeof daemon.loop_stats === 'string' ? JSON.parse(daemon.loop_stats || '{}') : (daemon.loop_stats || {}),
  } : null };
});

// Pure voyage & drill summaries (planned vs completed explicitly reported)
const completed = episodes.filter((e) => e.completed_sim_duration);
const pure = completed.filter((e) => e.voyage_eligible);
const drills = completed.filter((e) => e.req_failsafe);
const summary = {
  planned_episodes: episodes.length,
  completed_episodes: completed.length,
  pure_voyage_eligible_completed: pure.length,
  pure_effective_voyage_count: pure.filter((e) => e.effective_voyage).length,
  pure_effective_voyage_rate: pure.length ? Number((pure.filter((e) => e.effective_voyage).length / pure.length).toFixed(4)) : null,
  drill_completed: drills.length,
  drill_effective_mission_count: drills.filter((e) => e.effective_mission).length,
  safety_pass_count: completed.filter((e) => e.safety_pass).length,
  hull_collision_episodes: completed.filter((e) => e.hull_contact_steps > 0).length,
  hull_fence_episodes: completed.filter((e) => e.fence_breach_steps > 0).length,
  non_finite_episodes: completed.filter((e) => e.non_finite_steps > 0).length,
  total_hull_contact_steps: completed.reduce((a, e) => a + e.hull_contact_steps, 0),
  total_fence_breach_steps: completed.reduce((a, e) => a + e.fence_breach_steps, 0),
  max_policy_call_ms_overall: Number(Math.max(...episodes.map((e) => e.daemon_metrics?.policy_max_call_ms ?? 0)).toFixed(3)),
  max_mean_policy_call_ms_overall: Number(Math.max(...episodes.map((e) => e.daemon_metrics?.policy_mean_call_ms ?? 0)).toFixed(3)),
  watchdog_tripped_count: episodes.filter((e) => e.daemon_metrics?.watchdog_tripped).length,
  bad_cmd_checksum_total: episodes.reduce((a, e) => a + e.transport.bad_cmd_checksum, 0),
  telemetry_seq_non_monotonic_total: episodes.reduce((a, e) => a + e.transport.telemetry_seq_non_monotonic, 0),
  stale_cmd_steps_total: episodes.reduce((a, e) => a + e.transport.stale_cmd_steps, 0),
  daemon_nmea_checksum_bad_total: episodes.reduce((a, e) => a + (e.daemon_metrics ? (batchResults.find((b) => b.outcome.scenario_id === e.scenario_id)?.daemon?.nmea_checksum_bad ?? 0) : 0), 0),
};

// ---------- Extra 1: pol_mode=1 PPO-seed neural TinyMLP policy closed loop on a real USV-30 scenario ----------
let mlpPolicyScenario = null;
if (EXTRA_MLP_CHECK && mlpRow) {
  const sc = mlpRow.sc;
  const { outcome, daemon } = mlpRow;
  mlpPolicyScenario = {
    scenario_id: sc.id, policy_mode_requested: 1,
    policy_mode_reported: daemon?.policy_mode_reported, policy_mlp_probe_ok: daemon?.policy_mlp_probe_ok,
    policy_steps: daemon?.policy_steps, policy_mean_call_ms: daemon?.policy_mean_call_ms, policy_max_call_ms: daemon?.policy_max_call_ms,
    gru_loaded_reported: daemon?.gru_loaded_reported, model_package_verified: daemon?.model_package_verified,
    safety_pass: outcome.safety_pass, hull_contact_steps: outcome.hull_contact_steps, fence_breach_steps: outcome.fence_breach_steps,
    min_hull_gap_m: outcome.min_hull_gap_m, final_wp_reached: outcome.final_wp_reached, final_wp_dist_m: outcome.final_wp_dist_m,
    completed_sim_duration: outcome.completed_sim_duration, reward: outcome.reward, fail_codes: outcome.fail_codes,
  };
  console.log('MLP pol_mode=1 scenario:', JSON.stringify(mlpPolicyScenario));
}

// ---------- Extra 2: control-thread stall in policy mode -> independent watchdog trips and LATCHES mode=1 zero-thrust ----------
async function runWatchdogPolicyFaultTest() {
  const sc = BENCHMARK_SCENARIOS[0]; // wp_calm
  const r = await runBatch('watchdog_policy_stall', [{
    sc, index: 0, gene: championGene, durationWallS: 7.5,
    // Use hz=20 => heartbeat_timeout via override 120 ms, deliberate 420 ms control thread stall at t=2.5 s
    injectStallAtS: 2.5, faultStallMs: 420, hbTimeoutMs: 120,
  }]);
  const d = r[0].daemon;
  const o = r[0].outcome;
  return {
    control_law: d?.control_law, watchdog_tripped: d?.watchdog_tripped, stall_injected: d?.stall_injected,
    watchdog_trip_reason: d?.watchdog_trip_reason, watchdog_trip_delay_beyond_budget_ms: d?.watchdog_trip_delay_beyond_budget_ms,
    failsafe_still_latched_after_stall: d?.failsafe_still_latched_after_stall,
    emergency_mode_cmd_sent: d?.emergency_mode_cmd_sent, policy_steps: d?.policy_steps,
    peer_mode1_rx: o.transport.mode1_rx, peer_mode0_after_watchdog_mode1: o.transport.mode0_after_watchdog_mode1,
    peer_mode1_thrust_nonzero: o.transport.mode1_thrust_nonzero,
    min_interval_ms: d?.min_interval_ms,
    pass: !!(d?.watchdog_tripped && d?.stall_injected && d?.failsafe_still_latched_after_stall && o.transport.mode1_rx > 20 && o.transport.mode0_after_watchdog_mode1 <= 2 && o.transport.mode1_thrust_nonzero === 0),
  };
}
const watchdogPolicyStallTest = await runWatchdogPolicyFaultTest();
console.log('Watchdog policy stall test:', JSON.stringify(watchdogPolicyStallTest));

// ---------- Extra 3: 1-byte tamper of verified bridge_reset.json refuses closed loop and emits only mode-1 ----------
async function runTamperPolicyExternalTest() {
  const sc = BENCHMARK_SCENARIOS[2];
  const r = await runBatch('tamper_policy_reset', [{
    sc, index: 2, gene: championGene, durationWallS: 2.0, tamperBridgeReset: true,
  }]);
  const d = r[0].daemon;
  const o = r[0].outcome;
  const mode1OnWire = o.transport.mode1_rx + (r.unmappedMode1Packets || 0);
  return {
    child_exit_code: o.transport.child_exit_code, refused_closed_loop: d?.refused_closed_loop,
    model_package_verified: d?.model_package_verified, normal_mode_cmd_sent: d?.normal_mode_cmd_sent,
    peer_mode0_rx: o.transport.mode0_rx, peer_mode1_rx: mode1OnWire,
    pass: !!(d?.refused_closed_loop === true && d?.model_package_verified === false && o.transport.mode0_rx === 0 && mode1OnWire >= 1 && o.transport.child_exit_code === 2),
  };
}
const tamperPolicyResetTest = await runTamperPolicyExternalTest();
console.log('Tamper policy reset external test:', JSON.stringify(tamperPolicyResetTest));

const allBatchPureEligibleCompleted = summary.pure_voyage_eligible_completed;
const report = {
  generated_at: new Date().toISOString(),
  wall_total_s: Number(((Date.now() - t0) / 1000).toFixed(1)),
  bridge_build_id: episodes[0]?.bridge_build_id ?? null,
  control_law: episodes[0]?.daemon_metrics?.control_law ?? null,
  architecture: 'USV Sim Lab 50 Hz RK4 + SensorSuite + RawPlotGenerator (Node, sensor-only raw plots over UDP) <-> independent rsi_shipboard.exe OS processes running native PolicyBridge (exact wasm/src/lib.rs code) + SimplexShield + TrackManager + L0 + bridge autopilot + independent watchdog thread',
  gene_source: 'online USV-30 incumbent champion_gene from reports/online_v6_usv30_verification.json (pol_mode=0, shield_min_cpa_m=35, trained guidance/lab config fields + GRU_H64 + SimplexShield)',
  gene_champion: { pol_mode: championGene.pol_mode, shield_min_cpa_m: championGene.shield_min_cpa_m, shield_hold_ms: championGene.shield_hold_ms, pol_replan_every: championGene.pol_replan_every },
  perception_config: PERC_CFG,
  batch_wall_s: batchWallS,
  usv_batch: { summary, episodes },
  mlp_policy_mode1_scenario: mlpPolicyScenario,
  watchdog_policy_stall_test: watchdogPolicyStallTest,
  tamper_policy_reset_test: tamperPolicyResetTest,
  boundary_notes: [
    'Decision layer receives only own-ship navigation (lat/lon/heading/cog/sog/stw/rudder feedback), link_ok/visibility_nm and unassociated raw radar/AIS/EO plots. No target truth is sent over UDP.',
    'Offline 50 Hz OBB hull contact / hull no-go / graded CPA / route metrics are computed from ground-truth physics solely for scoring after closed-loop execution.',
    'Measured on OS process threads and 127.0.0.1 UDP on non-RTOS Windows; not yet marine-certified RTOS, isolated serial/IEC 61162 hardware buses, HIL rack or physical sea trials.',
  ],
};
fs.mkdirSync(path.dirname(OUT_JSON), { recursive: true });
fs.writeFileSync(OUT_JSON, JSON.stringify(report, null, 2));
fs.writeFileSync(OUT_JSON.replace(/\.json$/, '') + '.checkpoint_batch.json', JSON.stringify({ batch_wall_s: batchWallS, summary, episodes }, null, 2));
console.log('Summary:', JSON.stringify(summary));
console.log('Report written to', OUT_JSON);

const integrityOk = summary.planned_episodes === summary.completed_episodes
  && summary.total_hull_contact_steps >= 0
  && !episodes.some((e) => (e.transport?.bad_cmd_checksum ?? 0) > 0)
  && mlpPolicyScenario?.policy_mode_reported === 1 && mlpPolicyScenario?.policy_mlp_probe_ok === true
  && watchdogPolicyStallTest.pass && tamperPolicyResetTest.pass
  && summary.hull_collision_episodes === 0 && summary.hull_fence_episodes === 0
  && summary.non_finite_episodes === 0
  && summary.watchdog_tripped_count === 0
  && pure.length > 0;
if (!integrityOk) { console.error('INTEGRITY / SAFETY GATES FAILED'); process.exit(1); }
