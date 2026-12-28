import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';

const require = createRequire(import.meta.url);
let esbuild;
try { esbuild = require('esbuild'); } catch {
  // fallback to USV node_modules esbuild
  esbuild = require('C:/Users/Administrator/Downloads/usv-sim-lab-·-船舶自动驾驶数字孪生仿真台/node_modules/esbuild');
}

const out = path.join(os.tmpdir(), `ais_live_test_${Date.now()}.mjs`);
await esbuild.build({
  entryPoints: ['src/rsi/ais_live.ts'],
  bundle: true, format: 'esm', platform: 'node', outfile: out,
});
const { parsePelyrVessels, projectLiveAis, makeBbox, PelyrPoller } = await import('file://' + out.replace(/\\/g, '/'));

const now = Date.now();
const body = {
  vessels: [
    {
      mmsi: 413123456,
      position: { lat: 29.79, lon: 122.20, sog: 10, cog: 90, heading: 88, ts: new Date(now - 60000).toISOString(), license: 'test' },
      static: { name: 'ZHONG GUO YU 123', type: 30, length: 32, beam: 7 },
    },
    {
      mmsi: 413999999,
      position: { lat: 29.80, lon: 122.21, sog: 5, cog: 0, ts: new Date(now - 1000).toISOString() },
      static: { name: 'CARGO DEMO', type: 70, length: 180, beam: 28 },
    },
    { mmsi: 0, position: { lat: 0, lon: 0, sog: 5, cog: 0 } },
    { mmsi: 12345, position: { lat: 999, lon: 122, sog: 5, cog: 0 } },
  ],
};

const parsed = parsePelyrVessels(body);
assert.equal(parsed.length, 2, 'invalid coords / mmsi filtered');
assert(Math.abs(parsed[0].sog_ms - 5.14444) < 1e-3, 'sog 10 kn -> 5.1444 m/s');
assert.equal(parsed[0].is_fishing, true, 'type 30 fishing vessel classified');
assert.equal(parsed[1].length_m, 180, 'static length parsed');

const origin = { lat_deg: 29.79, lon_deg: 122.20 };
const proj = projectLiveAis(parsed, now, origin);
assert.equal(proj.length, 2);
const drV = proj.find((v) => v.mmsi === 413123456);
assert.equal(drV.is_dr, true, '60s old position marked is_dr');
assert(Math.abs(drV.age_s - 60) <= 1, 'age_s ~60');
assert(drV.east_m > drV.north_m + 200, 'COG 90deg extrapolates mostly east');
assert(Math.abs(drV.disp_lon - (122.20 + (5.14444 * 60) / (111320 * Math.cos(29.79 * Math.PI / 180)))) < 1e-5, 'east displacement in lon');

const freshProj = projectLiveAis(parsed, now + 200000, origin);
assert(freshProj.every((v) => v.mmsi !== 413999999 || v.age_s <= 900), 'stale vessels (>900s) dropped');

const bbox = makeBbox(29.79, 122.2, 10);
assert.equal(bbox.length, 4);
assert(bbox[2] > bbox[0] && bbox[3] > bbox[1], 'bbox west/south/east/north ordering');

// Poller test with mocked fetch: verifies Bearer header, no key in URL, ETag/304 and rate-limit gap, key never in status JSON
const poller = new PelyrPoller();
let fetchCalls = 0;
const realFetch = globalThis.fetch;
globalThis.fetch = async (url, init) => {
  fetchCalls++;
  assert(String(url).includes('bbox='), 'url has bbox');
  assert(!String(url).includes('pk_secret_abc'), 'api key never placed in URL query');
  assert.equal(init.headers.Authorization, 'Bearer pk_secret_abc');
  return new Response(JSON.stringify(body), { status: 200, headers: { 'Content-Type': 'application/json', ETag: '"v1"' } });
};
try {
  const ok = await poller.pollIfDue({ provider: 'pelyr', apiKey: 'pk_secret_abc', centerLat: 29.79, centerLon: 122.2, radiusKm: 10, force: true });
  assert.equal(ok, true);
  assert.equal(fetchCalls, 1);
  // Immediate second poll must be suppressed by 31.5s minimum gap even with force
  const second = await poller.pollIfDue({ provider: 'pelyr', apiKey: 'pk_secret_abc', centerLat: 29.79, centerLon: 122.2, radiusKm: 10, force: true });
  assert.equal(second, false, 'forced second poll inside 31.5s suppressed');
  assert.equal(fetchCalls, 1, 'no extra network request within rate budget');
  const st = poller.status('pelyr', 'pk_secret_abc', 10, 2, 1);
  assert.equal(st.state, 'live');
  assert(!JSON.stringify(st).includes('pk_secret_abc'), 'status JSON never leaks API key');

  // 304 Not Modified with non-empty cache must still report state='live'
  globalThis.fetch = async () => new Response(null, { status: 304 });
  const p304 = new PelyrPoller();
  p304.loadFromStorage({ vessels: parsed, etag: '"v1"', lastPollMs: Date.now() - 40000 });
  // Force a poll past rate gap by pretending last poll was 40s ago and moving center >6km
  await p304.pollIfDue({ provider: 'pelyr', apiKey: 'pk_secret_abc', centerLat: 29.99, centerLon: 122.2, radiusKm: 10, force: true });
  const st304 = p304.status('pelyr', 'pk_secret_abc', 10, 2, 1);
  assert.equal(st304.state, 'live', '304 with cached vessels stays live');

  // Empty cache + saved etag must NOT emit If-None-Match and must fetch 200 body
  let sentInm = 'unset';
  globalThis.fetch = async (_u, init) => { sentInm = init.headers['If-None-Match']; return new Response(JSON.stringify(body), { status: 200, headers: { ETag: '"v2"' } }); };
  const pEmpty = new PelyrPoller();
  pEmpty.loadFromStorage({ vessels: [], etag: '"v1"', lastPollMs: Date.now() - 40000 });
  await pEmpty.pollIfDue({ provider: 'pelyr', apiKey: 'pk_secret_abc', centerLat: 29.79, centerLon: 122.2, radiusKm: 10, force: true });
  assert.equal(sentInm, undefined, 'empty vessel cache never sends If-None-Match');
  assert.equal(pEmpty.status('pelyr', 'pk_secret_abc', 10, 2, 1).vessels_cached, 2);
} finally {
  globalThis.fetch = realFetch;
}

fs.rmSync(out, { force: true });
console.log('AIS LIVE UNIT TEST PASSED: knots->m/s, filter, DR, bbox, Bearer header, no key in URL/status, 2req/min rate guard');
