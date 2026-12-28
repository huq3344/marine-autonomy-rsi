import fs from 'node:fs';
import path from 'node:path';
import { pathToFileURL } from 'node:url';
import * as esbuild from 'esbuild';

const root = process.cwd();
const outdir = path.join(root, 'dist_test', 'diag_usv30');
fs.mkdirSync(outdir, { recursive: true });
await esbuild.build({
  entryPoints: ['src/rsi/evaluator.ts', 'src/usv_sim/scenarios.ts', 'src/usv_sim/physics.ts', 'src/usv_sim/sensors.ts', 'src/usv_sim/coords.ts', 'src/rsi/genes.ts'],
  bundle: true, platform: 'node', format: 'esm', outdir,
  outExtension: { '.js': '.mjs' }, entryNames: '[name]', logLevel: 'silent',
});
const ev = await import(pathToFileURL(path.join(outdir, 'evaluator.mjs')).href);
const scMod = await import(pathToFileURL(path.join(outdir, 'scenarios.mjs')).href);
const phMod = await import(pathToFileURL(path.join(outdir, 'physics.mjs')).href);
const seMod = await import(pathToFileURL(path.join(outdir, 'sensors.mjs')).href);
const coMod = await import(pathToFileURL(path.join(outdir, 'coords.mjs')).href);

const indices = (process.argv[2] || '11,19,20,23,24,25').split(',').map(Number);
const cfgOverride = process.argv[3] ? JSON.parse(process.argv[3]) : {
  enabled: true, mode: 1, use_shield: true, shield_min_cpa_m: 40, shield_hold_ms: 4000,
  cost_scale: [1, 1, 1, 1], z: Array(12).fill(0), use_gru: false, use_ppo_base: true,
};
const wasmBytes = fs.readFileSync(path.join(root, 'src/bridge.wasm'));
const mod = new WebAssembly.Module(wasmBytes);
const br = new ev.WasmBridge(mod);

for (const idx of indices) {
  const sc = scMod.BENCHMARK_SCENARIOS[idx];
  // re-implement stepping locally with logging by wrapping br.request
  const origReq = br.request.bind(br);
  let simState = null, simTargets = null, curTime = 0;
  const logs = [];
  let minHullLike = Infinity;
  br.request = (obj) => {
    if (obj.type === 'reset') {
      const r = origReq(obj);
      return r;
    }
    if (obj.type === 'step') curTime = obj.ts_ms / 1000;
    const r = origReq(obj);
    if (obj.type === 'step' && Math.abs(curTime % 10) < 1e-6 && simState && simTargets) {
      const wp = sc.waypoints[sc.waypoints.length - 1];
      const dFin = Math.hypot(wp.north_m - simState.north_m, wp.east_m - simState.east_m);
      const minT = simTargets.length ? Math.min(...simTargets.map(t => Math.hypot(t.north_m - simState.north_m, t.east_m - simState.east_m))) : 999;
      logs.push(`t=${curTime.toFixed(0)} pos=(${simState.north_m.toFixed(0)},${simState.east_m.toFixed(0)}) wp=${r.wp_index} dFin=${dFin.toFixed(0)} sog=${simState.sog_ms.toFixed(2)} desH=${r.desired_heading_deg.toFixed(0)} hdg=${((simState.heading_rad*180/Math.PI)%360+360)%360|0} desS=${r.desired_speed_ms.toFixed(2)} thr=${r.thrust_pct.toFixed(0)} rud=${r.rudder_deg.toFixed(0)} base=${r.shield_using_baseline?1:0} bSpd=${(r.baseline_desired_speed_ms||0).toFixed(1)} fb=${r.fallback_state} why=${r.shield_reason} rule=${r.rule||'-'} minT=${minT.toFixed(0)}`);
    }
    return r;
  };
  // Hook stepHydrodynamics indirectly: easier run runEpisode with captureTrace and custom loop copy? Instead monkey-patch via manual simulation:
  // Use runEpisode but track state via sensors? Simpler: implement compact loop here mirroring evaluator.
  const dt = phMod.DEFAULT_DT_S;
  let state = phMod.createInitialSimState({ north_m: sc.ownship_init.north_m, east_m: sc.ownship_init.east_m, heading_rad: sc.ownship_init.heading_rad, speed_ms: sc.ownship_init.speed_ms });
  const targets = scMod.cloneTargets(sc);
  const sensors = new seMod.SensorSuite(2026 + sc.id.length * 17 + (sc.id.charCodeAt(sc.id.length - 1) % 31));
  const origin = { lat: sc.origin.lat_deg, lon: sc.origin.lon_deg };
  origReq({ type: 'reset', origin: [origin.lat, origin.lon], waypoints: sc.waypoints.map(w => { const g = coMod.nedToWgs84({ north_m: w.north_m, east_m: w.east_m }, sc.origin); return [g.lat_deg, g.lon_deg]; }), no_go: sc.no_go_zones.map(p => p.vertices.map(v => { const g = coMod.nedToWgs84({ north_m: v.north_m, east_m: v.east_m }, sc.origin); return [g.lat_deg, g.lon_deg]; })), cruise_speed_ms: sc.target_speed_ms, config: { ...(await import(pathToFileURL(path.join(outdir, 'genes.mjs')).href)).fullLabConfig({}) }, policy: cfgOverride });
  let lastResp = { rudder_deg: 0, thrust_pct: 50, xte_m: 0 };
  const fbCount = {};
  const reasonCount = {};
  let sumDesS = 0, sumSog = 0, nDes = 0, baseN = 0;
  const visNm = /fog|浓雾|大雾|雾航/i.test(`${sc.id} ${sc.name} ${sc.description}`) ? 0.7 : 10;
  for (let i = 0; i < Math.floor(sc.duration_s / dt); i++) {
    const obs = sensors.observe(state, targets, sc.env, sc.origin, sc.scheduled_faults, dt);
    if (i % 5 === 0) {
      const observations = obs.ais_tracks.map(trk => { const g = coMod.nedToWgs84({ north_m: trk.north_m, east_m: trk.east_m }, sc.origin); const hdgDeg = ((trk.heading_rad * 180 / Math.PI) % 360 + 360) % 360; return { source: trk.source === 'radar' ? 'radar' : 'ais', mmsi: trk.mmsi > 0 ? trk.mmsi : 0, lat: g.lat_deg, lon: g.lon_deg, sog_ms: trk.speed_ms, cog_deg: hdgDeg, heading_deg: hdgDeg, is_fishing: !!trk.engaged_fishing, nav_status: trk.ais_nav_status ?? null, confidence: trk.source === 'radar' ? 0.72 : 0.95 }; });
      lastResp = origReq({ type: 'step', ts_ms: Math.round(obs.sim_time_s * 1000), dt_s: 0.1, link_ok: obs.link_ok, cruise_speed_ms: sc.target_speed_ms, visibility_nm: visNm, own: { lat: obs.gnss_lat_deg, lon: obs.gnss_lon_deg, heading_deg: ((obs.compass_heading_rad * 180 / Math.PI) % 360 + 360) % 360, cog_deg: ((obs.gnss_cog_rad * 180 / Math.PI) % 360 + 360) % 360, sog_ms: obs.gnss_valid ? obs.gnss_sog_ms : 0, stw_ms: obs.log_stw_ms, rudder_deg: obs.rudder_feedback_rad * 180 / Math.PI, gnss_valid: obs.gnss_valid }, observations });
      simState = state; simTargets = targets;
      // trigger log manually via captured time
      if (Math.abs(obs.sim_time_s % 10) < 1e-6) {
        const wp = sc.waypoints[sc.waypoints.length - 1];
        const dFin = Math.hypot(wp.north_m - state.north_m, wp.east_m - state.east_m);
        const minT = targets.length ? Math.min(...targets.map(t => Math.hypot(t.north_m - state.north_m, t.east_m - state.east_m))) : 999;
        logs.push(`t=${obs.sim_time_s.toFixed(0)} N=${state.north_m.toFixed(0)} wp=${lastResp.wp_index} dFin=${dFin.toFixed(0)} sog=${state.sog_ms.toFixed(2)} desH=${lastResp.desired_heading_deg.toFixed(0)} hdg=${((state.heading_rad * 180 / Math.PI) % 360 + 360) % 360} desS=${lastResp.desired_speed_ms.toFixed(2)} thr=${lastResp.thrust_pct.toFixed(0)} rud=${lastResp.rudder_deg.toFixed(0)} base=${lastResp.shield_using_baseline ? 1 : 0} bS=${(lastResp.baseline_desired_speed_ms || 0).toFixed(1)} fb=${lastResp.fallback_state} why=${lastResp.shield_reason} rule=${lastResp.rule || '-'} minT=${minT.toFixed(0)} xte=${(lastResp.xte_m || 0).toFixed(0)}`);
      }
      fbCount[lastResp.fallback_state] = (fbCount[lastResp.fallback_state] || 0) + 1;
      reasonCount[lastResp.shield_reason] = (reasonCount[lastResp.shield_reason] || 0) + 1;
      sumDesS += lastResp.desired_speed_ms; sumSog += state.sog_ms; nDes++;
      if (lastResp.shield_using_baseline) baseN++;
    }
    const cmd = lastResp.failsafe ? { rudder_cmd_rad: 0, thrust_cmd: 0 } : { rudder_cmd_rad: lastResp.rudder_deg * Math.PI / 180, thrust_cmd: Math.max(0, lastResp.thrust_pct / 100) };
    const active = seMod.getActiveFaults(sc.scheduled_faults, state.sim_time_s);
    const actFault = seMod.extractActuatorFaults(active, state.rudder_actual_rad);
    state = phMod.stepHydrodynamics(state, cmd, sc.model, sc.env, dt, undefined, actFault);
    scMod.stepTargets(targets, dt, { north_m: state.north_m, east_m: state.east_m });
  }
  const wp = sc.waypoints[sc.waypoints.length - 1];
  console.log(`\n=== #${idx} ${sc.id} dur=${sc.duration_s} cruise=${sc.target_speed_ms} wp=(${wp.north_m.toFixed(0)},${wp.east_m.toFixed(0)}) min_cpa=${sc.pass_criteria.min_cpa_m} expRule=${sc.pass_criteria.expected_rule} faults=${JSON.stringify(sc.scheduled_faults.map(f => f.kind + '@' + f.start_s))} ===`);
  console.log(`final dFin=${Math.hypot(wp.north_m - state.north_m, wp.east_m - state.east_m).toFixed(1)} meanDesS=${(sumDesS / nDes).toFixed(2)} meanSog=${(sumSog / nDes).toFixed(2)} baseFrac=${(baseN / nDes).toFixed(2)} fb=${JSON.stringify(fbCount)} reasons=${JSON.stringify(reasonCount)}`);
  console.log(logs.join('\n'));
}
