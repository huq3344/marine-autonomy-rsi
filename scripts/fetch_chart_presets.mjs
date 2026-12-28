/**
 * Fetch real coastal / island vector data from OpenStreetMap (Overpass API)
 * and bake into src/rsi/curated_charts.ts so preset areas load instantly without
 * being affected by public Overpass rate limits. ODbL data attribution preserved.
 *
 * Also saves raw bundles into pages/charts/<id>.json for the 2D chart client.
 */
import fs from 'node:fs';
import path from 'node:path';

const PRESETS = [
  { id: 'zhoushan', name: '舟山群岛·桃花岛水道', lat: 29.79, lon: 122.20, radius_km: 2.0, desc: '东海群岛复杂岛礁与岛间水道' },
  { id: 'pearl_estuary', name: '珠江口·内伶仃洋', lat: 22.42, lon: 113.80, radius_km: 2.0, desc: '伶仃洋河口岛礁与近岸航道' },
  { id: 'singapore', name: '新加坡海峡·南部岛屿', lat: 1.21, lon: 103.85, radius_km: 2.0, desc: '国际海峡密集岛屿与分道通航区' },
  { id: 'hongkong_west', name: '香港·南丫岛西博寮水道', lat: 22.232, lon: 114.128, radius_km: 2.0, desc: '香港岛与南丫岛之间狭窄水道' },
];

const MIRRORS = [
  'https://maps.mail.ru/osm/tools/overpass/api/interpreter',
];

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

function distM(a, b) {
  const lat0 = ((a[0] + b[0]) / 2) * Math.PI / 180;
  const dn = (a[0] - b[0]) * 111320;
  const de = (a[1] - b[1]) * 111320 * Math.cos(lat0);
  return Math.hypot(dn, de);
}

function simplifyDP(pts, tolM) {
  if (pts.length <= 4) return pts;
  const closed = Math.abs(pts[0][0] - pts[pts.length - 1][0]) < 1e-5 && Math.abs(pts[0][1] - pts[pts.length - 1][1]) < 1e-5;
  if (closed) {
    const ring = pts.slice(0, -1);
    let far = 1, bestD = -1;
    for (let i = 1; i < ring.length; i++) { const d = Math.hypot(ring[i][0] - ring[0][0], ring[i][1] - ring[0][1]); if (d > bestD) { bestD = d; far = i; } }
    const half1 = simplifyDP(ring.slice(0, far + 1), tolM);
    const half2 = simplifyDP(ring.slice(far).concat([ring[0]]), tolM);
    const out = half1.slice(0, -1).concat(half2);
    return out;
  }
  let maxD = -1, idx = 0;
  const a = pts[0], b = pts[pts.length - 1];
  const dx = b[1] - a[1], dy = b[0] - a[0];
  const len = Math.hypot(dx, dy) || 1;
  for (let i = 1; i < pts.length - 1; i++) {
    const d = Math.abs((pts[i][1] - a[1]) * dy - (pts[i][0] - a[0]) * dx) / len * 111320;
    if (d > maxD) { maxD = d; idx = i; }
  }
  if (maxD > tolM) {
    const left = simplifyDP(pts.slice(0, idx + 1), tolM);
    const right = simplifyDP(pts.slice(idx), tolM);
    return left.slice(0, -1).concat(right);
  }
  return [a, b];
}

async function queryOverpass(q) {
  for (let attempt = 0; attempt < 6; attempt++) {
    const mirror = MIRRORS[attempt % MIRRORS.length];
    try {
      const t0 = Date.now();
      const r = await fetch(mirror, {
        method: 'POST',
        headers: { 'Content-Type': 'application/x-www-form-urlencoded', 'User-Agent': 'Mozilla/5.0' },
        body: 'data=' + encodeURIComponent(q),
        signal: AbortSignal.timeout(55000),
      });
      const txt = await r.text();
      if (txt.trim().startsWith('{')) {
        const j = JSON.parse(txt);
        if (Array.isArray(j.elements)) {
          console.log(`  OK via ${new URL(mirror).host} in ${Date.now() - t0} ms (${j.elements.length} elements)`);
          return j;
        }
      }
      console.log(`  attempt ${attempt + 1}: non-JSON status=${r.status} body=${txt.slice(0, 60).replace(/\s+/g, ' ')}`);
    } catch (e) {
      console.log(`  attempt ${attempt + 1} error: ${e.message}`);
    }
    await sleep(9000 + attempt * 5000);
  }
  throw new Error('All Overpass attempts failed');
}

const out = [];
fs.mkdirSync('pages/charts', { recursive: true });

for (const p of PRESETS) {
  console.log(`Fetching ${p.id} (${p.name}) ...`);
  const dLat = 7.4 / 111.32;
  const dLon = 7.4 / (111.32 * Math.cos(p.lat * Math.PI / 180));
  const s = (p.lat - dLat).toFixed(5), w = (p.lon - dLon).toFixed(5);
  const n = (p.lat + dLat).toFixed(5), e = (p.lon + dLon).toFixed(5);
  const rLat = 5.2 / 111.32, rLon = 5.2 / (111.32 * Math.cos(p.lat * Math.PI / 180));
  const rs = (p.lat - rLat).toFixed(5), rw = (p.lon - rLon).toFixed(5);
  const rn = (p.lat + rLat).toFixed(5), re = (p.lon + rLon).toFixed(5);
  const smLat = 2.8 / 111.32, smLon = 2.8 / (111.32 * Math.cos(p.lat * Math.PI / 180));
  const ss = (p.lat - smLat).toFixed(5), sw = (p.lon - smLon).toFixed(5);
  const sn = (p.lat + smLat).toFixed(5), se = (p.lon + smLon).toFixed(5);
  const q = `[out:json][timeout:50];(way["natural"="coastline"](${s},${w},${n},${e});way["natural"="reef"](${rs},${rw},${rn},${re});way["natural"="shoal"](${rs},${rw},${rn},${re});node["seamark:type"](${ss},${sw},${sn},${se}););out body;>;out skel qt;`;
  const j = await queryOverpass(q);
  const nodeMap = new Map();
  for (const el of j.elements) if (el.type === 'node') nodeMap.set(el.id, [el.lat, el.lon]);
  const ways = [];
  const seamarks = [];
  for (const el of j.elements) {
    if (el.type === 'way' && Array.isArray(el.nodes) && el.nodes.length >= 3) {
      const tags = el.tags || {};
      const kind = tags.natural === 'reef' ? 'reef' : tags.natural === 'shoal' ? 'shoal' : 'coastline';
      const coords = el.nodes.map((id) => nodeMap.get(id)).filter(Boolean).map((c) => [Number(c[0].toFixed(6)), Number(c[1].toFixed(6))]);
      if (coords.length >= 3) ways.push({ id: el.id, kind, name: tags.name || tags['seamark:name'] || '', node_ids: el.nodes, coords });
    }
  }
  for (const el of j.elements) {
    if (el.type === 'node' && el.tags && el.tags['seamark:type'] && seamarks.length < 160) {
      const tags = el.tags;
      seamarks.push({
        id: String(el.id), type: tags['seamark:type'], name: tags.name || tags['seamark:name'] || '',
        lat: Number(el.lat.toFixed(6)), lon: Number(el.lon.toFixed(6)),
        colour: tags['seamark:buoy_lateral:colour'] || tags['seamark:beacon_lateral:colour'] || tags.colour || '',
      });
    }
  }
  const bundle = {
    id: p.id, name: p.name, description: p.desc,
    center: { lat_deg: p.lat, lon_deg: p.lon }, radius_km: p.radius_km,
    fetched_at: new Date().toISOString(), source: 'OpenStreetMap Overpass API',
    attribution: '© OpenStreetMap contributors (ODbL) · OpenSeaMap chart tiles',
    ways, seamarks,
  };
  out.push(bundle);
  fs.writeFileSync(`pages/charts/${p.id}.json`, JSON.stringify(bundle), 'utf8');
  console.log(`  saved ${ways.length} ways, ${seamarks.length} seamarks (${(fs.statSync(`pages/charts/${p.id}.json`).size / 1024).toFixed(1)} KB)`);
  await sleep(8000);
}

fs.writeFileSync(
  'src/rsi/curated_charts.ts',
  `// AUTO-GENERATED by scripts/fetch_chart_presets.mjs from OpenStreetMap Overpass API.\n` +
  `// Data license: ODbL 1.0 — © OpenStreetMap contributors. Do not edit by hand.\n` +
  `export interface CuratedChartWay { id: number; kind: 'coastline' | 'reef' | 'shoal' | 'wreck'; name: string; node_ids?: number[]; coords: [number, number][] }\n` +
  `export interface CuratedSeamark { id: string; type: string; name: string; lat: number; lon: number; colour: string }\n` +
  `export interface CuratedChartBundle {\n` +
  `  id: string; name: string; description: string;\n` +
  `  center: { lat_deg: number; lon_deg: number }; radius_km: number;\n` +
  `  fetched_at: string; source: string; attribution: string;\n` +
  `  ways: CuratedChartWay[]; seamarks: CuratedSeamark[];\n` +
  `}\n` +
  `export const CURATED_CHARTS: CuratedChartBundle[] = ${JSON.stringify(out)};\n`,
  'utf8',
);
console.log('Wrote src/rsi/curated_charts.ts:', (fs.statSync('src/rsi/curated_charts.ts').size / 1024).toFixed(1), 'KB');
