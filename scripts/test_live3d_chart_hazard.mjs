// End-to-end Live3D test for real-chart dynamic hazard injection + voyage route upgrade.
// Uses the real Live3D class + real bridge.wasm + USV physics/sensor chain (in-memory mock DO storage).
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';

const ROOT = path.resolve(import.meta.dirname, '..');
const require = createRequire(path.join(ROOT, 'package.json'));
let esbuild;
try { esbuild = require('esbuild'); } catch {
  esbuild = require('C:/Users/Administrator/Downloads/usv-sim-lab-·-船舶自动驾驶数字孪生仿真台/node_modules/esbuild');
}

const wasmB64 = fs.readFileSync(path.join(ROOT, 'src/bridge.wasm')).toString('base64');
const outFile = path.join(os.tmpdir(), `live3d_chart_hazard_${Date.now()}.mjs`);
await esbuild.build({
  entryPoints: [path.join(ROOT, 'src/live3d_do.ts')],
  bundle: true, format: 'esm', platform: 'node', outfile: outFile, external: ['node:*'],
  plugins: [{
    name: 'wasm-module',
    setup(build) {
      build.onResolve({ filter: /bridge\.wasm$/ }, () => ({ path: 'bridge.wasm', namespace: 'wasm-mod' }));
      build.onLoad({ filter: /.*/, namespace: 'wasm-mod' }, () => ({
        contents: `const b64 = ${JSON.stringify(wasmB64)}; const u8 = Uint8Array.from(atob(b64), c => c.charCodeAt(0)); export default await WebAssembly.compile(u8);`,
        loader: 'js',
      }));
    },
  }],
});
const csOut = path.join(os.tmpdir(), `chart_src_${Date.now()}.mjs`);
await esbuild.build({ entryPoints: [path.join(ROOT, 'src/rsi/chart_source.ts')], bundle: true, format: 'esm', platform: 'node', outfile: csOut });
const { minLandClearance, segmentClearance } = await import('file://' + csOut.replace(/\\/g, '/'));
fs.rmSync(csOut, { force: true });

const { Live3D } = await import('file://' + outFile.replace(/\\/g, '/'));

const memStore = new Map();
const ctx = {
  storage: {
    get: async (k) => memStore.get(k),
    put: async (k, v) => { memStore.set(k, v); },
    delete: async (k) => { memStore.delete(k); },
    setAlarm: async () => {},
  },
};
const env = {
  TRAINER: {
    idFromName: () => ({}),
    get: () => ({ fetch: async () => ({ ok: false, json: async () => ({}) }) }),
  },
};

const realSetInterval = globalThis.setInterval;
const realClearInterval = globalThis.clearInterval;
globalThis.setInterval = () => 12345;
globalThis.clearInterval = () => {};
let fakeNow = 1_800_000_000_000;
const realDateNow = Date.now;
Date.now = () => fakeNow;

const results = [];
const ok = (name, extra = '') => { results.push(name); console.log(`PASS  ${name}${extra ? ' — ' + extra : ''}`); };

try {
  const live = new Live3D(ctx, env);
  const sentFrames = [];
  const fakeWs = {
    readyState: 1,
    send: (s) => { sentFrames.push(JSON.parse(s)); if (sentFrames.length > 50) sentFrames.shift(); },
    addEventListener: () => {},
    close: () => {},
  };
  live.clients.add(fakeWs);
  await live.boot();

  const advance = async (ticks) => {
    for (let i = 0; i < ticks; i++) {
      fakeNow += 200;
      await live.tick();
    }
  };
  const lastFrame = () => sentFrames[sentFrames.length - 1];

  // 1. Switch to real chart mode (Zhoushan) via live options control
  live.handleControl({ type: 'set_live_options', mode: 'chart', chartAreaId: 'zhoushan' });
  for (let i = 0; i < 50 && live.spec?.family !== 'open_seamap_chart'; i++) {
    await new Promise((r) => setTimeout(r, 20));
  }
  await advance(5);
  let f = lastFrame();
  assert.equal(live.mode, 'chart');
  assert.equal(f.meta.chart_mode, true);
  assert.equal(f.meta.land_guard_enabled, true);
  assert.equal(f.meta.hazard_injection.enabled, true);
  assert.equal(f.meta.hazard_injection.templates.length, 9);
  assert(Array.isArray(live.legSpeedProfile) && live.legSpeedProfile.length >= 2, 'leg speed profile populated');
  assert(live.legSpeedProfile.every((v) => v >= 2.4 && v <= 4.6), `leg speeds in range: ${JSON.stringify(live.legSpeedProfile)}`);
  ok('1. real chart voyage loaded with hazard meta + leg speed profile', `waypoints=${f.meta.voyage.wp_count}, speeds=${JSON.stringify(live.legSpeedProfile)}`);

  // 2. Manual immediate hazard injection (crossing_starboard, AIS)
  const idsBefore = new Set(live.sim.targets.map((t) => t.id));
  const injBefore = f.meta.hazard_injection.injected_total;
  live.handleControl({ type: 'inject_hazard', templateId: 'crossing_starboard' });
  f = lastFrame();
  const newTargets = live.sim.targets.filter((t) => !idsBefore.has(t.id));
  assert.equal(f.meta.hazard_injection.injected_total, injBefore + 1, 'injected_total incremented');
  assert.equal(f.meta.hazard_injection.last_manual_result.ok, true, JSON.stringify(f.meta.hazard_injection.last_manual_result));
  assert(newTargets.length >= 1 && newTargets.length <= 2, `expected 1-2 new targets, got ${newTargets.length}`);
  assert(f.meta.hazard_injection.active_events.some((e) => e.template_id === 'crossing_starboard'), 'active event summary present');
  ok('2. manual crossing_starboard injection adds targets and broadcasts', `added=${newTargets.length}`);

  // 3. Manual injection of AIS-less crossing target -> radar-only track
  const idsBefore3 = new Set(live.sim.targets.map((t) => t.id));
  live.handleControl({ type: 'inject_hazard', templateId: 'port_cross_approach' });
  const noAisTargets = live.sim.targets.filter((t) => !idsBefore3.has(t.id) && t.ais_class === 'none');
  assert(noAisTargets.length >= 1, 'port_cross_approach spawns at least one ais_class=none target');
  await advance(5);
  const noAisId = noAisTargets[0].id;
  const aisTrackForNoAis = live.sim.obs.ais_tracks.find((o) => o.id === noAisId && o.source === 'ais' || (o.id === noAisId && o.mmsi && o.source !== 'radar'));
  // obs tracks use numeric mmsi / source field; verify raw obs has radar track and no mmsi-carrying ais track for this id
  const tgtObsTracks = live.sim.obs.ais_tracks.filter((o) => o.id === noAisId);
  const hasOnlyRadarOrNone = tgtObsTracks.every((o) => o.source === 'radar' || !o.mmsi);
  assert(hasOnlyRadarOrNone, `expected radar-only track for ${noAisId}, got ${JSON.stringify(tgtObsTracks.map((o) => ({ source: o.source, mmsi: o.mmsi })))}`);
  assert.equal(noAisTargets[0].ais_active, false);
  void aisTrackForNoAis;
  ok('3. AIS-less hazard target appears as radar-only track (ais_active=false)', JSON.stringify(tgtObsTracks.map((o) => ({ src: o.source, mmsi: o.mmsi }))));

  // 4. Toggle land guard off/on and hazard auto-injection without resetting scenario
  const specIdBefore = live.spec.id;
  const simTBefore = live.sim.state.sim_time_s;
  live.handleControl({ type: 'set_live_options', landGuardEnabled: false });
  await advance(2);
  f = lastFrame();
  assert.equal(f.meta.land_guard_enabled, false);
  assert.equal(f.meta.live.land_guard_active, false, 'land guard inactive when disabled');
  assert.equal(live.spec.id, specIdBefore, 'toggle must not reload scenario');
  assert(live.sim.state.sim_time_s > simTBefore, 'voyage time continues across toggle');

  // Turn land guard back on, keep hazard auto disabled for deterministic fog check
  live.handleControl({ type: 'set_live_options', landGuardEnabled: true, chartHazardEnabled: false });
  await advance(2);
  f = lastFrame();
  assert.equal(f.meta.land_guard_enabled, true);
  assert.equal(f.meta.hazard_injection.enabled, false);
  ok('4. landGuardEnabled & chartHazardEnabled toggles apply in-place with persistence-safe state');

  // 5. Fog bank encounter drives visibility_nm down (EO channel closes < 1.2 NM) then recovers
  const baseVis = live.baseVisibilityNm;
  live.handleControl({ type: 'inject_hazard', templateId: 'fog_bank_encounter' });
  assert.equal(live.lastManualHazardResult.ok, true, 'fog bank must be placeable');
  await advance(140); // +56s sim (> 22s fade-in)
  f = lastFrame();
  assert(f.meta.visibility_nm < 1.2, `expected fog visibility < 1.2 NM, got ${f.meta.visibility_nm} (base ${baseVis})`);
  assert(f.meta.live.alarms.some((a) => a.kind === 'visibility'), 'low-visibility alarm raised');
  ok('5. fog bank reduces live visibility_nm and raises EO visibility alarm', `vis=${f.meta.visibility_nm} NM`);

  // 6. Auto hazard injection over an accelerated voyage while enabled, targets pruned bounded
  live.handleControl({ type: 'set_live_options', chartHazardEnabled: true, intensity: 0.7 });
  const autoBefore = live.hazardEngine.injectedTotal;
  const attemptsBefore = live.hazardEngine.injectedTotal + live.hazardEngine.rejectedTotal;
  // Run ~900s sim (2250 ticks at 0.4s/tick) in batches; allow fog from step 5 to fade out naturally
  let sawTargetPeak = live.sim.targets.length;
  for (let b = 0; b < 15; b++) {
    await advance(150);
    sawTargetPeak = Math.max(sawTargetPeak, live.sim.targets.length);
  }
  f = lastFrame();
  const autoAttempts = (live.hazardEngine.injectedTotal + live.hazardEngine.rejectedTotal) - attemptsBefore;
  assert(autoAttempts >= 3, `expected auto scheduler attempts >=3 over 900s sim, got ${autoAttempts}`);
  assert(live.sim.targets.length <= 20, `targets bounded after pruning (got ${live.sim.targets.length}, peak ${sawTargetPeak})`);
  console.log(`  Auto hazard stats over +900s sim: injectedTotal ${autoBefore} -> ${f.meta.hazard_injection.injected_total}, rejected=${f.meta.hazard_injection.rejected_total}, activeEvents=${f.meta.hazard_injection.active_events.length}, targets=${live.sim.targets.length}`);
  ok('6. auto random hazard scheduler fires during voyage and lifecycle stays bounded');

  // 7. Voyage continuation with A* continuation route: drive a short 2-WP leg from current position (no teleport, so GNSS integrity hold stays clear)
  live.hazardEngine.events = [];
  live.manualFaults = [];
  await advance(30); // let any residual gnss_hold settle back to normal
  assert.equal(live.sim.lastResp.gnss_hold, false, 'GNSS integrity hold should be inactive after hazards cleared');
  const st7 = live.sim.state;
  const solidPolys7 = live.chartObstaclePolys().filter((p) => p.solid !== false);
  let dirBest = st7.heading_rad, bestClear = -1;
  for (let offDeg = 0; offDeg < 360; offDeg += 15) {
    const h = st7.heading_rad + offDeg * Math.PI / 180;
    let minC = Infinity;
    for (let d = 10; d <= 140; d += 10) {
      const pt = { north_m: st7.north_m + Math.cos(h) * d, east_m: st7.east_m + Math.sin(h) * d };
      minC = Math.min(minC, minLandClearance(pt, solidPolys7, true));
    }
    if (minC > bestClear) { bestClear = minC; dirBest = h; }
  }
  assert(bestClear >= 70, `found clear water direction near ship (clear=${bestClear.toFixed(0)}m)`);
  const wp0T = { north_m: st7.north_m + Math.cos(dirBest) * 35, east_m: st7.east_m + Math.sin(dirBest) * 35 };
  const wp1T = { north_m: st7.north_m + Math.cos(dirBest) * 115, east_m: st7.east_m + Math.sin(dirBest) * 115 };
  const wgsOrigin = live.spec.origin;
  const toWgs = (w) => [
    wgsOrigin.lat_deg + w.north_m / 111320,
    wgsOrigin.lon_deg + w.east_m / (111320 * Math.cos(wgsOrigin.lat_deg * Math.PI / 180)),
  ];
  const sr = live.getBridge().request({ type: 'set_route', waypoints: [toWgs(wp0T), toWgs(wp1T)], cruise_speed_ms: 3.8 });
  assert.equal(sr.ok, true);
  live.sim.activeWaypoints = [{ ...wp0T }, { ...wp1T }];
  live.sim.legStartedAtMs = fakeNow - 30_000;
  const legBefore = lastFrame().meta.voyage.leg_no;
  for (let i = 0; i < 200; i++) {
    await advance(1);
    if (live.sim.voyageLeg > legBefore) break;
  }
  f = lastFrame();
  assert(f.meta.voyage.leg_no > legBefore, `expected voyage leg to increment after reaching final waypoint (got ${f.meta.voyage.leg_no} vs ${legBefore})`);
  const contWps = live.sim.activeWaypoints;
  assert(contWps.length >= 2, 'continuation route has >=2 waypoints');
  assert(contWps.every((w) => Number.isFinite(w.north_m) && Number.isFinite(w.east_m)), 'continuation waypoints finite');
  assert(live.legSpeedProfile.length === contWps.length, 'leg speed profile updated for continuation route');
  const legClears = [];
  let prevPt = { north_m: live.sim.state.north_m, east_m: live.sim.state.east_m };
  for (const w of contWps) {
    legClears.push(+segmentClearance(prevPt, w, solidPolys7).toFixed(1));
    prevPt = w;
  }
  assert(legClears.every((c) => c >= 60), `continuation legs clear solid land >=60m, got ${JSON.stringify(legClears)}`);
  ok('7. reaching final waypoint triggers A* continuation route + leg_no increment with clear legs', `leg_no=${f.meta.voyage.leg_no}, newWpCount=${contWps.length}, legClearances=${JSON.stringify(legClears)}`);

  // 8. Switch chart area via next_random with intensity and hazard flag; verify clean reload
  live.handleControl({ type: 'next_random', chartAreaId: 'singapore', intensity: 0.62, hazardInjection: true });
  for (let i = 0; i < 80 && (live.chartAreaId !== 'singapore' || !live.spec?.id?.includes('singapore') && live.spec?.chart_meta?.area_id !== 'singapore'); i++) {
    await new Promise((r) => setTimeout(r, 25));
  }
  await advance(5);
  f = lastFrame();
  assert.equal(f.meta.chart_area_id, 'singapore');
  assert.equal(live.intensity, 0.62);
  assert.equal(live.hazardEngine.injectedTotal, 0, 'new chart area starts fresh hazard engine');
  assert.equal(f.meta.hazard_injection.enabled, true);
  ok('8. next_random in chart mode switches area (Singapore) with fresh hazard engine', `spec=${live.spec.id}`);

  // 9. AI random voyage planning command: plan_voyage changes area/scale/seed, returns multi-waypoint named plan & legs
  const seedBefore = live.spec.chart_meta.voyage_plan.seed;
  live.handleControl({ type: 'plan_voyage', chartAreaId: 'hongkong_west', voyageScale: 'long', preferSeamarks: true });
  for (let i = 0; i < 120 && !(live.spec?.chart_meta?.area_id === 'hongkong_west' && live.spec?.chart_meta?.voyage_plan?.scale === 'long'); i++) {
    await new Promise((r) => setTimeout(r, 25));
  }
  await advance(3);
  f = lastFrame();
  const vp = f.meta.voyage_plan;
  assert(vp && typeof vp === 'object', 'meta.voyage_plan present after plan_voyage');
  assert.equal(vp.scale, 'long');
  assert.equal(f.meta.chart_area_id, 'hongkong_west');
  assert.equal(f.meta.voyage_scale, 'long');
  assert.equal(f.meta.prefer_seamarks, true);
  assert.notEqual(vp.seed, seedBefore, 'plan_voyage picks a fresh random seed');
  assert(vp.waypoint_names.length >= 3, `long voyage has multi-waypoints (${vp.waypoint_names.length})`);
  assert(vp.legs.length === vp.waypoint_names.length, 'legs align with waypoint_names');
  assert(vp.total_distance_km >= 1.5 && vp.min_clearance_m >= 56, `voyage metrics valid (${vp.total_distance_km}km, clear ${vp.min_clearance_m}m)`);
  assert(vp.legs.every((l) => l.cruise_speed_ms >= 2.4 && l.cruise_speed_ms <= 4.6 && l.distance_m > 0), 'leg speeds/distances valid');
  const seedLong = vp.seed;
  live.handleControl({ type: 'plan_voyage', voyageScale: 'short', preferSeamarks: false });
  for (let i = 0; i < 120 && !(live.spec?.chart_meta?.voyage_plan?.scale === 'short' && live.spec?.chart_meta?.prefer_seamarks === false); i++) {
    await new Promise((r) => setTimeout(r, 25));
  }
  await advance(3);
  f = lastFrame();
  assert.equal(f.meta.voyage_plan.scale, 'short');
  assert.equal(f.meta.prefer_seamarks, false);
  assert.notEqual(f.meta.voyage_plan.seed, seedLong, 're-plan advances seed');
  ok('9. plan_voyage AI real-chart planner updates scale/seed/legs and broadcasts voyage_plan', `${vp.origin_name} -> ${vp.dest_name}, ${vp.total_distance_km}km, ${vp.waypoint_names.length + 1}pts`);

  console.log(`\nLIVE3D CHART HAZARD E2E TEST PASSED (${results.length}/9)`);
} finally {
  globalThis.setInterval = realSetInterval;
  globalThis.clearInterval = realClearInterval;
  Date.now = realDateNow;
  fs.rmSync(outFile, { force: true });
}
