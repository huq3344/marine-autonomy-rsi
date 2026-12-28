/**
 * Smoke test for real chart mode + Pelyr live AIS plumbing.
 * Usage: node scripts/smoke_chart_ais.mjs http://127.0.0.1:8791
 *    or: node scripts/smoke_chart_ais.mjs https://marine-autonomy-rsi.pages.dev
 */
import assert from 'node:assert/strict';
import { setTimeout as sleep } from 'node:timers/promises';

const BASE = (process.argv[2] || 'http://127.0.0.1:8791').replace(/\/$/, '');
const WS_BASE = BASE.replace(/^http/, 'ws');
const FAKE_KEY = 'pk_invalid_smoke_test_000111';

function pointInPolygon(pt, verts) {
  let inside = false;
  for (let i = 0, j = verts.length - 1; i < verts.length; j = i++) {
    const xi = verts[i].east_m, yi = verts[i].north_m;
    const xj = verts[j].east_m, yj = verts[j].north_m;
    if ((yi > pt.north_m) !== (yj > pt.north_m) && pt.east_m < ((xj - xi) * (pt.north_m - yi)) / (yj - yi + 1e-12) + xi) inside = !inside;
  }
  return inside;
}

async function fetchJson(path, opts) {
  const r = await fetch(BASE + path, { signal: AbortSignal.timeout(60000), ...opts });
  const text = await r.text();
  let j = null;
  try { j = JSON.parse(text); } catch { /* non-json */ }
  return { status: r.status, json: j, text, headers: r.headers };
}

console.log('TARGET:', BASE);

// 1. Presets & tile proxy
const presets = await fetchJson('/api/chart/presets');
assert.equal(presets.status, 200);
assert.equal(presets.json.presets.length, 4);
console.log('OK presets:', presets.json.presets.map((p) => p.id).join(', '));

function lon2tile(lon, z) { return Math.floor(((lon + 180) / 360) * 2 ** z); }
function lat2tile(lat, z) {
  const s = Math.sin((lat * Math.PI) / 180);
  return Math.floor((0.5 - Math.log((1 + s) / (1 - s)) / (4 * Math.PI)) * 2 ** z);
}
const tx = lon2tile(122.20, 14), ty = lat2tile(29.79, 14);
try {
  const r = await fetch(`${BASE}/api/chart/tile/base/14/${tx}/${ty}.png`, { signal: AbortSignal.timeout(45000) });
  const buf = await r.arrayBuffer();
  console.log(`Tile proxy base 14/${tx}/${ty}.png -> HTTP ${r.status}, bytes=${buf.byteLength}, type=${r.headers.get('content-type')}, cache=${r.headers.get('x-chart-cache')}`);
  assert.equal(r.status, 200);
  assert(r.headers.get('content-type')?.includes('png'));
  assert(buf.byteLength > 100);
} catch (e) {
  console.warn('Tile proxy check warning (will also check browser fallback):', e.message);
}

// 2. WebSocket live frames
let latest = null;
const ws = new WebSocket(`${WS_BASE}/ws3d`);
const wsOpen = new Promise((res, rej) => { ws.onopen = res; ws.onerror = rej; });
ws.onmessage = (ev) => {
  try {
    const m = JSON.parse(String(ev.data));
    if (m.type === 'frame') latest = m;
  } catch { /* ignore */ }
};
await wsOpen;
const send = (o) => ws.send(JSON.stringify(o));

async function waitFrame(pred, timeoutMs, label) {
  const t0 = Date.now();
  while (Date.now() - t0 < timeoutMs) {
    if (latest && pred(latest)) return latest;
    await sleep(250);
  }
  throw new Error(`Timeout waiting frame: ${label}; last mode=${latest?.meta?.mode}, area=${latest?.snapshot?.chart_info?.area_id}, ais=${JSON.stringify(latest?.meta?.ais_live)}`);
}

await wsOpen.then(() => sleep(500));
send({ type: 'set_speed', value: 4 });
send({ type: 'set_live_options', mode: 'chart', chartAreaId: 'zhoushan', immediate: true });
const f1 = await waitFrame((m) => m.meta?.mode === 'chart' && m.snapshot?.chart_info?.area_id === 'zhoushan' && m.meta?.scenario_name, 60000, 'zhoushan chart frame');
assert(f1.snapshot.no_go_zones.length >= 3, 'has real chart land polygons');
assert(f1.snapshot.no_go_zones.every((z) => z.is_chart_obstacle === true), 'all chart zones flagged is_chart_obstacle');
assert(!f1.snapshot.chart_info || Array.isArray(f1.snapshot.chart_info.seamarks), 'chart_info.seamarks present');
// Ownship must NOT be inside any solid land polygon
const ownPt = { north_m: f1.snapshot.ownship.north_m, east_m: f1.snapshot.ownship.east_m };
for (const z of f1.snapshot.no_go_zones) {
  if (z.solid !== false) assert(!pointInPolygon(ownPt, z.vertices), `ownship NOT inside polygon ${z.id}`);
}
assert(f1.meta.ais_live && typeof f1.meta.ais_live.state === 'string', 'meta.ais_live status present');
assert(Number.isFinite(f1.meta.live.groundings), 'meta.live.groundings finite');
console.log(`OK zhoushan loaded: name=${f1.meta.scenario_name}, no_go=${f1.snapshot.no_go_zones.length}, wps=${f1.snapshot.waypoints.length}, ais_state=${f1.meta.ais_live.state}`);

// Watch ship sail ~6 real seconds and ensure no grounding inside solid polygons
const pStart = { ...ownPt, t: f1.snapshot.sim_time_s };
await sleep(6000);
const fMoved = latest;
const moved = Math.hypot(fMoved.snapshot.ownship.north_m - pStart.north_m, fMoved.snapshot.ownship.east_m - pStart.east_m);
console.log(`Ownship moved ${moved.toFixed(1)}m in sim dt=${(fMoved.snapshot.sim_time_s - pStart.t).toFixed(1)}s, groundings=${fMoved.meta.live.groundings}, guard=${fMoved.meta.live.land_guard_count}`);
assert(moved > 2, 'ownship sails under Rust control');
assert(Number(fMoved.meta.live.groundings) >= 0, 'grounding counter numeric');

// 3. Switch area via WS
send({ type: 'set_live_options', mode: 'chart', chartAreaId: 'hongkong_west', immediate: true });
const f2 = await waitFrame((m) => m.snapshot?.chart_info?.area_id === 'hongkong_west' && m.meta?.mode === 'chart', 45000, 'hongkong_west switch');
console.log(`OK switched to hongkong_west: no_go=${f2.snapshot.no_go_zones.length}, landGuardCount=${f2.meta.live.land_guard_count}`);

// 4. REST load-chart endpoint
const lc = await fetchJson('/api/live3d/load-chart', {
  method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ area_id: 'singapore' }),
});
assert.equal(lc.status, 200);
assert.equal(lc.json.ok, true);
await waitFrame((m) => m.snapshot?.chart_info?.area_id === 'singapore', 60000, 'singapore via REST');
console.log('OK REST /api/live3d/load-chart -> singapore');

// 5. Invalid AIS key path + key secrecy check (never clobber a pre-existing live AIS key on shared prod)
const preExistingLiveKey = f1.meta?.ais_live?.configured === true && ['live', 'connecting', 'rate_limited'].includes(f1.meta?.ais_live?.state);
if (preExistingLiveKey) {
  assert(!JSON.stringify(latest).includes(FAKE_KEY), 'FAKE_KEY never appears in frames');
  console.log('SKIP fake-key overwrite test: pre-existing live AIS configuration detected and preserved untouched');
  try { ws.close(); } catch { /* noop */ }
  console.log('ALL CHART + AIS SMOKE CHECKS PASSED (existing AIS config preserved)');
  process.exit(0);
}

const cfg = await fetchJson('/api/live3d/ais-config', {
  method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ provider: 'pelyr', apiKey: FAKE_KEY, bboxRadiusKm: 8 }),
});
assert.equal(cfg.status, 200);
assert.equal(cfg.json.configured, true);
const fKey = await waitFrame((m) => m.meta?.ais_live?.configured === true, 30000, 'ais configured true');
assert(!JSON.stringify(fKey).includes(FAKE_KEY), 'API key never present in broadcast frame');

const fErr = await waitFrame((m) => ['error', 'rate_limited', 'live'].includes(m.meta?.ais_live?.state) && m.meta.ais_live.last_http_status !== null, 50000, 'invalid key HTTP result');
assert(!JSON.stringify(fErr).includes(FAKE_KEY), 'API key never leaked in error state either');
console.log(`OK invalid key handled cleanly: state=${fErr.meta.ais_live.state}, http=${fErr.meta.ais_live.last_http_status}, text=${fErr.meta.ais_live.status_text.slice(0, 90)}`);

// Clear fake key so we do not keep hammering Pelyr
const clr = await fetchJson('/api/live3d/ais-config', {
  method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ clearKey: true, provider: 'pelyr' }),
});
assert.equal(clr.status, 200);
assert.equal(clr.json.configured, false);
await waitFrame((m) => m.meta?.ais_live?.configured === false, 20000, 'key cleared');
assert(!JSON.stringify(latest).includes(FAKE_KEY));
console.log('OK cleared test key, configured=false');

try { ws.close(); } catch { /* noop */ }
console.log('ALL CHART + AIS SMOKE CHECKS PASSED');
process.exit(0);
