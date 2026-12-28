// End-to-end Live3D DO test (real Live3D class + real bridge.wasm + USV physics/sensors) for:
//  1) Waypoint & no_go coordinates non-null -> Rust brain actually tracks planned voyage waypoints
//  2) Land guard no longer locks rudder permanently in open water
//  3) Reaching final waypoint automatically continues a round-trip voyage leg via set_route
//  4) Hull-capsule collision with a simulated vessel increments collision count & raises critical alarm; clears after separation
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
const outFile = path.join(os.tmpdir(), `live3d_test_${Date.now()}.mjs`);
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

try {
  const live = new Live3D(ctx, env);
  const sentFrames = [];
  const fakeWs = {
    readyState: 1,
    send: (s) => { sentFrames.push(JSON.parse(s)); if (sentFrames.length > 30) sentFrames.shift(); },
    addEventListener: () => {},
    close: () => {},
  };
  live.clients.add(fakeWs);
  await live.boot();
  // Advance helper: each step is 200 ms real time -> at default 2x speed = 0.4s sim per tick
  const advance = async (ticks) => {
    for (let i = 0; i < ticks; i++) {
      fakeNow += 200;
      await live.tick();
    }
  };
  await advance(5);
  assert(sentFrames.length > 0, 'live3d broadcasts frames');
  let lastFrame = sentFrames[sentFrames.length - 1];
  assert(Array.isArray(lastFrame.snapshot.waypoints) && lastFrame.snapshot.waypoints.length >= 2, 'scenario has >=2 waypoints');
  assert(lastFrame.snapshot.waypoints.every((w) => Number.isFinite(w.north_m) && Number.isFinite(w.east_m)), 'waypoints finite');

  // Record early navigation (first 90s sim = 225 ticks)
  let maxWpIndexRaw = 0;
  let lgCount = 0, sampleCount = 0;
  const samples = [];
  for (let b = 0; b < 15; b++) {
    await advance(15); // +6s sim per batch
    lastFrame = sentFrames[sentFrames.length - 1];
    maxWpIndexRaw = Math.max(maxWpIndexRaw, lastFrame.meta.voyage.wp_index_raw);
    const lg = !!lastFrame.meta.live.land_guard_active;
    if (lg) lgCount++;
    sampleCount++;
    samples.push({ t: +lastFrame.snapshot.sim_time_s.toFixed(1), wpRaw: lastFrame.meta.voyage.wp_index_raw, wpDist: lastFrame.meta.voyage.target_wp_dist_m, xte: Math.round(lastFrame.meta.voyage.xte_m || 0), bcH: +(lastFrame.rust.baseline_desired_heading_deg||0).toFixed(0), beh: (lastFrame.snapshot.behavior||'').slice(0,14), desH: +(lastFrame.snapshot.desired_heading_rad * 180 / Math.PI).toFixed(0), landG: lg });
  }
  console.log('Navigation samples (every 6s sim):', JSON.stringify(samples.slice(0, 22)));
  const lgFrac = lgCount / sampleCount;
  assert(lgFrac < 0.2, `land guard must NOT dominate open-water navigation (got fraction ${lgFrac.toFixed(2)})`);
  assert(maxWpIndexRaw >= 1, `ship must reach and advance past WP0 (got max wp_index_raw ${maxWpIndexRaw})`);

  // Continue running to verify automatic round-trip leg continuation (no endless loitering at final waypoint)
  for (let b = 0; b < 50; b++) {
    const w0 = performance.now();
    await advance(20);
    lastFrame = sentFrames[sentFrames.length - 1];
    if (lastFrame.meta.voyage.leg_no >= 2) break;
  }
  lastFrame = sentFrames[sentFrames.length - 1];
  console.log('Voyage continuation check: leg_no =', lastFrame.meta.voyage.leg_no, 'wp_count =', lastFrame.meta.voyage.wp_count, 't =', lastFrame.snapshot.sim_time_s.toFixed(1));
  assert(lastFrame.meta.voyage.leg_no >= 2, 'reaching final waypoint auto-continues to next round-trip voyage leg');

  // Collision test: teleport simulated target #0 onto ownship bow to force physical hull overlap
  const simAny = live.sim;
  const t0 = simAny.targets[0];
  assert(t0, 'simulated traffic target exists');
  const placeOnOwnship = () => {
    const st = simAny.state;
    t0.north_m = st.north_m + Math.cos(st.heading_rad) * 6;
    t0.east_m = st.east_m + Math.sin(st.heading_rad) * 6;
    t0.heading_rad = st.heading_rad;
    t0.speed_ms = 0; t0.vn_ms = 0; t0.ve_ms = 0;
    if (Array.isArray(t0.waypoints) && t0.waypoints.length) t0.waypoints[0] = { north_m: t0.north_m, east_m: t0.east_m };
  };
  const prevWpIdx = t0.wp_index;
  // Freeze target movement on ownship position for ~1.5s sim so collision contact is unambiguously captured
  const origStepTargetFn = t0.behavior;
  t0.behavior = 'anchored';
  for (let i = 0; i < 20; i++) {
    placeOnOwnship();
    await advance(1);
  }
  t0.behavior = origStepTargetFn;
  lastFrame = sentFrames[sentFrames.length - 1];
  console.log('Collision frame meta.live:', JSON.stringify({
    collisions: lastFrame.meta.live.collisions, collision_now: lastFrame.meta.live.collision_now,
    collision_event_seq: lastFrame.meta.live.collision_event_seq, alarms: lastFrame.meta.live.alarms,
    min_hull_gap_m: lastFrame.meta.live.min_hull_gap_m,
  }));
  assert(lastFrame.meta.live.collisions >= 1, 'hull overlap increments collisions counter');
  assert(lastFrame.meta.live.collision_now === true, 'collision_now flag is true during hull contact');
  assert(lastFrame.meta.live.alarms.some((a) => a.kind === 'collision' && a.level === 'critical'), 'critical collision alarm emitted');
  const evSeqAfterCollision = lastFrame.meta.live.collision_event_seq;

  // Separate target far away and verify collision_now clears
  t0.behavior = 'anchored';
  t0.north_m = simAny.state.north_m + 800; t0.east_m = simAny.state.east_m + 800;
  await advance(10);
  lastFrame = sentFrames[sentFrames.length - 1];
  assert(lastFrame.meta.live.collision_now === false, 'collision_now clears after separation');

  // Re-collision must increment counter again (debounce only while continuously touching)
  for (let i = 0; i < 40; i++) { t0.behavior = 'anchored'; placeOnOwnship(); await advance(2); }
  t0.behavior = 'anchored';
  t0.north_m = simAny.state.north_m + 900; t0.east_m = simAny.state.east_m + 900;
  await advance(5);
  lastFrame = sentFrames[sentFrames.length - 1];
  assert(lastFrame.meta.live.collision_event_seq > evSeqAfterCollision, 'repeat collision after separation increments collision_event_seq');

  console.log('LIVE3D NAVIGATION & COLLISION ALARM TEST PASSED');
} finally {
  globalThis.setInterval = realSetInterval;
  globalThis.clearInterval = realClearInterval;
  Date.now = realDateNow;
  fs.rmSync(outFile, { force: true });
}
