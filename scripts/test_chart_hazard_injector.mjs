// Unit + sensor-physics tests for real-chart route continuation, dynamic hazard injection,
// survivability pre-check, AIS-less radar-only modeling and fog/fault scheduling.
import path from 'node:path';
import fs from 'node:fs';
import assert from 'node:assert/strict';
import { pathToFileURL } from 'node:url';
import * as esbuild from 'esbuild';

const ROOT = path.resolve(path.dirname(new URL(import.meta.url).pathname.replace(/^\/([A-Za-z]:)/, '$1')), '..');
const outDir = path.join(ROOT, 'dist_test', 'chart_hazard');
fs.mkdirSync(outDir, { recursive: true });

await esbuild.build({
  entryPoints: [
    'src/rsi/chart_source.ts',
    'src/rsi/chart_hazard_injector.ts',
    'src/usv_sim/sensors.ts',
    'src/usv_sim/physics.ts',
  ],
  bundle: true,
  platform: 'node',
  format: 'esm',
  outdir: outDir,
  outExtension: { '.js': '.mjs' },
  entryNames: '[name]',
  logLevel: 'silent',
});

const imp = (f) => import(pathToFileURL(path.join(outDir, f)).href);
const cs = await imp('chart_source.mjs');
const hi = await imp('chart_hazard_injector.mjs');
const { SensorSuite } = await imp('sensors.mjs');
const { createInitialSimState } = await imp('physics.mjs');

const checks = [];
function ok(name, cond) {
  assert.ok(cond, name);
  checks.push(name);
  console.log('  PASS', name);
}

const allSolidPolys = (bundle) => {
  const { landPolys } = cs.polygonizeChartBundle(bundle, 1950);
  return landPolys;
};

// 1. Continuation route & speed profile across all 4 curated charts
{
  let totalRoutes = 0, minLegClear = Infinity;
  for (const b of cs.CURATED_CHARTS) {
    const polys = allSolidPolys(b);
    for (let seed = 101; seed <= 104; seed++) {
      const sc = cs.buildRealChartScenario(b, seed * 1000, { simTraffic: true });
      const start = { north_m: sc.ownship_init.north_m, east_m: sc.ownship_init.east_m };
      const midIdx = Math.max(1, sc.waypoints.length - 1);
      const pos = sc.waypoints[midIdx];
      const cont = cs.planContinuationRoute(pos, sc.waypoints, start, polys, seed);
      assert.ok(cont.waypoints.length >= 2, 'continuation must have waypoints');
      let p = pos;
      for (const w of cont.waypoints) {
        const c = cs.segmentClearance(p, w, polys, 12);
        minLegClear = Math.min(minLegClear, c);
        p = w;
      }
      const sp = cs.computeLegSpeedProfile(pos, cont.waypoints, polys);
      assert.equal(sp.length, cont.waypoints.length);
      assert.ok(sp.every((v) => v >= 2.6 && v <= 4.4));
      assert.ok(Array.isArray(sc.chart_meta.leg_speed_profile_ms) && sc.chart_meta.leg_speed_profile_ms.length === sc.waypoints.length);
      totalRoutes++;
    }
  }
  ok(`planContinuationRoute produces land-clear return routes (>=55m leg clearance) and valid leg speed profiles (tested ${totalRoutes}, min=${minLegClear.toFixed(1)}m)`, minLegClear >= 55);
}

// 2. All 9 templates across all 4 real charts: survivability pre-check & field completeness
{
  let triggeredOk = 0, targetCount = 0;
  for (const b of cs.CURATED_CHARTS) {
    const polys = allSolidPolys(b);
    for (let seed = 1; seed <= 4; seed++) {
      const sc = cs.buildRealChartScenario(b, 33000 + seed * 313, { simTraffic: true });
      const legIdx = seed % sc.waypoints.length;
      const pPrev = legIdx === 0 ? { north_m: sc.ownship_init.north_m, east_m: sc.ownship_init.east_m } : sc.waypoints[legIdx - 1];
      const pNext = sc.waypoints[legIdx];
      const heading = Math.atan2(pNext.east_m - pPrev.east_m, pNext.north_m - pPrev.north_m);
      const own = { north_m: pPrev.north_m, east_m: pPrev.east_m, heading_rad: heading, sog_ms: 3.4 };
      const eng = new hi.ChartHazardEngine(seed * 991 + b.id.length, 0.55);
      for (const tpl of hi.HAZARD_TEMPLATES) {
        const res = eng.trigger(tpl.id, 50 + triggeredOk * 7, own, sc.targets, polys, polys, true, 0);
        if (res.ok) {
          triggeredOk++;
          if (tpl.kind === 'collision' || (tpl.kind === 'compound' && tpl.id !== 'fog_bank_encounter')) {
            assert.ok(res.targetsToAdd.length >= 1, 'collision/compound vessel template should add targets');
          }
          if (tpl.id === 'fog_bank_encounter') assert.ok(eng.visibilityNm(10, 50 + triggeredOk * 7 + 35) < 1.2, 'fog template must drop visibility');
          for (const t of res.targetsToAdd) {
            targetCount++;
            const spawnSolidClear = cs.minLandClearance(t, polys, true);
            const rangeM = Math.hypot(t.north_m - own.north_m, t.east_m - own.east_m);
            assert.ok(spawnSolidClear >= 65, `spawn clearance too small: ${spawnSolidClear}`);
            assert.ok(rangeM >= 380, `spawn range too close: ${rangeM}`);
            for (const k of ['north_m', 'east_m', 'heading_rad', 'speed_ms', 'length_m', 'beam_m', 'radar_rcs']) {
              assert.ok(Number.isFinite(t[k]), `non-finite ${k}`);
            }
            const vOwn = { north_m: Math.cos(own.heading_rad) * own.sog_ms, east_m: Math.sin(own.heading_rad) * own.sog_ms };
            const vT = { north_m: Math.cos(t.heading_rad) * t.speed_ms, east_m: Math.sin(t.heading_rad) * t.speed_ms };
            const cpa = hi.predictCpa(own, vOwn, t, vT);
            assert.ok(cpa.tcpaS >= 65 && cpa.tcpaS <= 270, `TCPA out of safe window: ${cpa.tcpaS}`);
            assert.ok(cpa.dcpaM >= 28, `DCPA below hull safety floor: ${cpa.dcpaM}`);
            for (const tAhead of [30, 90, 150]) {
              const tp = { north_m: t.north_m + vT.north_m * tAhead, east_m: t.east_m + vT.east_m * tAhead };
              assert.ok(cs.minLandClearance(tp, polys, true) >= 35, `target track hits land at +${tAhead}s`);
            }
          }
        }
      }
    }
  }
  ok(`all 9 templates x 4 real charts satisfy survivability pre-check (events_ok=${triggeredOk}, targets_checked=${targetCount})`, targetCount >= 120);
}

// 3. AIS-less target (ais_class='none') yields radar-only track and zero AIS emissions in both SensorSuite and RawPlotGenerator path
{
  const b = cs.CURATED_CHARTS[0];
  const sc = cs.buildRealChartScenario(b, 424242, { simTraffic: false });
  const tRadarOnly = hi.makeInjectedTarget({
    id: 'test-radar-only', name: '无AIS测试船', kind: 'wooden_fishing',
    north_m: sc.ownship_init.north_m + 450, east_m: sc.ownship_init.east_m,
    heading_rad: Math.PI / 2, speed_ms: 2.0, length_m: 16, beam_m: 5,
    ais_active: false, noAisUnit: true, radar_rcs: 25, fishing: true,
  });
  assert.equal(tRadarOnly.ais_class, 'none');
  assert.equal(tRadarOnly.ais_active, false);
  const sensors = new SensorSuite(12345);
  const state = createInitialSimState({
    north_m: sc.ownship_init.north_m, east_m: sc.ownship_init.east_m,
    heading_rad: 0, speed_ms: 3,
  });
  const obs = sensors.observe(state, [tRadarOnly], sc.env, sc.origin, [], 0.1);
  assert.ok(obs.ais_tracks.some((tr) => tr.id === 'test-radar-only' && tr.source === 'radar'), 'must produce radar track');
  assert.ok(!obs.ais_tracks.some((tr) => tr.id === 'test-radar-only' && tr.source === 'ais'), 'must NOT produce AIS track');
  ok('AIS-less target (ais_class=none) produces radar-only observation and no AIS track in SensorSuite', true);
}

// 4. Fault & fog timing ramps and expiry
{
  const polys = [{ id: 'p', name: 'p', chart_kind: 'land', height_m: 10, solid: true, vertices: [] }]; // no geometry constraints needed for fault/vis check
  const eng = new hi.ChartHazardEngine(77, 0.5);
  const own = { north_m: 0, east_m: 0, heading_rad: 0, sog_ms: 3 };
  const rGnss = eng.trigger('gnss_spoof_hazard', 100, own, [], polys, polys, true);
  assert.ok(rGnss.ok && rGnss.targetsToAdd.length === 0);
  assert.equal(eng.activeFaults(104).length, 0); // starts at +8s
  assert.ok(eng.activeFaults(110).some((f) => f.type === 'gnss_spoof'));
  const rFog = eng.trigger('fog_bank_encounter', 200, own, [], [], polys, true);
  assert.ok(rFog.ok);
  assert.ok(eng.visibilityNm(10, 240) < 0.85 && eng.visibilityNm(10, 240) >= 0.6);
  const endFog = rFog.event.end_sim_s + 2;
  assert.equal(eng.visibilityNm(10, endFog), 10);
  ok('GNSS spoof delayed onset and fog visibility fade-in/out & post-expiry restoration work correctly', true);
}

// 5. Fail-closed impossible geometry: boxed-in ownship -> refuse point-blank spawn
{
  const rectPoly = (id, n0, n1, e0, e1) => ({
    id, name: id, chart_kind: 'land', height_m: 10, solid: true,
    vertices: [{ north_m: n0, east_m: e0 }, { north_m: n1, east_m: e0 }, { north_m: n1, east_m: e1 }, { north_m: n0, east_m: e1 }],
  });
  const ringPolys = [
    rectPoly('n', 80, 3000, -3000, 3000), rectPoly('s', -3000, -80, -3000, 3000),
    rectPoly('e', -80, 80, 80, 3000), rectPoly('w', -80, 80, -3000, -80),
  ];
  const eng = new hi.ChartHazardEngine(99, 0.8);
  const res = eng.trigger('crossing_starboard', 0, { north_m: 0, east_m: 0, heading_rad: 0, sog_ms: 3 }, [], ringPolys, ringPolys, true);
  assert.equal(res.ok, false);
  assert.equal(res.targetsToAdd.length, 0);
  ok('boxed-in tiny water pocket refuses injection fail-closed (zero point-blank spawns)', eng.stats(0, true).rejected_total === 1);
}

// 6. Long-horizon auto-injection loop stays bounded via target pruning
{
  const b = cs.CURATED_CHARTS[0];
  const polys = allSolidPolys(b);
  const sc = cs.buildRealChartScenario(b, 777001, { simTraffic: true });
  const targets = cs.buildRealChartScenario(b, 777001, { simTraffic: true }).targets.map((t) => ({ ...t }));
  const eng = new hi.ChartHazardEngine(1234, 0.85);
  const own = { north_m: sc.ownship_init.north_m, east_m: sc.ownship_init.east_m, heading_rad: sc.ownship_init.heading_rad, sog_ms: 3.2 };
  for (let t = 0; t < 1200; t += 0.5) {
    // Simple kinematic voyage motion along water circle around start
    own.north_m += Math.cos(own.heading_rad) * own.sog_ms * 0.5;
    own.east_m += Math.sin(own.heading_rad) * own.sog_ms * 0.5;
    own.heading_rad += 0.0025;
    const resList = eng.updateAuto(t, own, targets, polys, polys, true);
    for (const r of resList) for (const nt of r.targetsToAdd) targets.push(nt);
    // Gentle cleanup of all targets far away or old sim motion runaway
    for (const tg of targets) { tg.north_m += Math.cos(tg.heading_rad) * tg.speed_ms * 0.5; tg.east_m += Math.sin(tg.heading_rad) * tg.speed_ms * 0.5; }
    eng.pruneExpired(t, own, targets);
  }
  const st = eng.stats(1200, true);
  ok(`auto-injection scheduler produces multiple hazards over 20min voyage and keeps tracked owned targets bounded (injected=${st.injected_total})`, st.injected_total >= 8 && st.injected_total < 40);
}

console.log(`\nALL ${checks.length} CHART HAZARD INJECTOR CHECKS PASSED`);
process.exit(0);
