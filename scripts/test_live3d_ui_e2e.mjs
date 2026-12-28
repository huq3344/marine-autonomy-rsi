// Full-stack E2E UI test: real Live3D DO + real bridge.wasm + real built supervisor UI in Chromium.
// Verifies voyage instruction panel, live waypoint advancement, collision red banner/card, sound toggle, and no page errors.
import fs from 'node:fs';
import http from 'node:http';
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
const usvRequire = createRequire('C:/Users/Administrator/Downloads/usv-sim-lab-·-船舶自动驾驶数字孪生仿真台/package.json');
const WebSocketPkg = usvRequire('ws');
const { WebSocketServer } = WebSocketPkg;

const wasmB64 = fs.readFileSync(path.join(ROOT, 'src/bridge.wasm')).toString('base64');
const outFile = path.join(os.tmpdir(), `live3d_ui_test_${Date.now()}.mjs`);
await esbuild.build({
  entryPoints: [path.join(ROOT, 'src/live3d_do.ts')],
  bundle: true, format: 'esm', platform: 'node', outfile: outFile, external: ['node:*'],
  plugins: [{
    name: 'wasm-module',
    setup(build) {
      build.onResolve({ filter: /bridge\.wasm$/ }, () => ({ path: 'bridge.wasm', namespace: 'wasm-mod' }));
      build.onLoad({ filter: /.*/, namespace: 'wasm-mod' }, () => ({
        contents: `const u8 = Uint8Array.from(atob(${JSON.stringify(wasmB64)}), c => c.charCodeAt(0)); export default await WebAssembly.compile(u8);`,
        loader: 'js',
      }));
    },
  }],
});
const { Live3D } = await import('file://' + outFile.replace(/\\/g, '/'));

const memStore = new Map();
const live = new Live3D(
  { storage: { get: async (k) => memStore.get(k), put: async (k, v) => { memStore.set(k, v); }, delete: async (k) => {}, setAlarm: async () => {} } },
  { TRAINER: { idFromName: () => ({}) , get: () => ({ fetch: async () => ({ ok: false, json: async () => ({}) }) }) } },
);
await live.boot();
live.clients.clear();
live.startLoop();

const wss = new WebSocketServer({ host: '127.0.0.1', port: 0 });
await new Promise((r) => wss.once('listening', r));
const wsPort = wss.address().port;
wss.on('connection', (sock) => {
  live.clients.add(sock);
  sock.on('close', () => live.clients.delete(sock));
  try { sock.send(JSON.stringify({ type: 'frame', ...live.buildSnapshot([]) })); } catch (e) { console.error('initial send err', e); }
});

const distDir = path.join(ROOT, 'dist-supervisor');
const mime = { '.html': 'text/html', '.js': 'application/javascript', '.css': 'text/css', '.png': 'image/png', '.svg': 'image/svg+xml' };
const httpServer = http.createServer((req, res) => {
  const u = new URL(req.url || '/', 'http://127.0.0.1');
  const rel = u.pathname === '/' ? '/index.html' : u.pathname;
  const fp = path.join(distDir, rel);
  if (!fp.startsWith(distDir) || !fs.existsSync(fp) || fs.statSync(fp).isDirectory()) {
    res.writeHead(404); res.end('not found'); return;
  }
  res.writeHead(200, { 'content-type': mime[path.extname(fp)] || 'application/octet-stream' });
  fs.createReadStream(fp).pipe(res);
});
await new Promise((r) => httpServer.listen(0, '127.0.0.1', () => r()));
const httpPort = (httpServer.address()).port;

const requirePlaywright = createRequire('C:/Users/Administrator/AppData/Local/npm-cache/_npx/bbb8a2c4738e2b0c/package.json');
const { chromium } = requirePlaywright('playwright');
const browser = await chromium.launch({
  executablePath: 'C:/Users/Administrator/AppData/Local/ms-playwright/chromium_headless_shell-1259/chrome-headless-shell-win64/chrome-headless-shell.exe',
});
const pageErrors = [];
try {
  const page = await browser.newPage();
  page.on('pageerror', (e) => pageErrors.push(String(e)));
  const url = `http://127.0.0.1:${httpPort}/index.html?ws=${encodeURIComponent(`ws://127.0.0.1:${wsPort}/ws3d`)}`;
  await page.goto(url, { waitUntil: 'domcontentloaded' });

  await page.waitForSelector('[data-testid="voyage-panel"]', { timeout: 20000 });
  await page.waitForSelector('[data-testid="live-alarm-banner"]', { timeout: 10000 });
  const wpLabel0 = await page.textContent('[data-testid="voyage-wp-label"]');
  const wpDist0 = await page.textContent('[data-testid="voyage-wp-dist"]');
  console.log('Initial voyage UI:', wpLabel0, 'dist', wpDist0);

  // Sound toggle click unlocks audio and toggles state
  await page.click('[data-testid="sound-toggle"]');
  assert((await page.textContent('[data-testid="sound-toggle"]'))?.includes('关'), 'sound toggle switches off');
  await page.click('[data-testid="sound-toggle"]'); // back on (unlocked)

  // Speed up voyage tracking to 4x real time; expect WP0 -> WP1 advancement inside browser UI
  live.speedMult = 4;
  const tStart = Date.now();
  let advancedLabel = wpLabel0 || '';
  while (Date.now() - tStart < 60000) {
    await page.waitForTimeout(1000);
    advancedLabel = (await page.textContent('[data-testid="voyage-wp-label"]')) || '';
    if (advancedLabel.includes('WP 2/')) break;
  }
  const wpDistMid = await page.textContent('[data-testid="voyage-wp-dist"]');
  console.log('After voyage tracking UI:', advancedLabel, 'dist', wpDistMid, `in ${((Date.now()-tStart)/1000).toFixed(1)}s wall`);
  assert(advancedLabel.includes('WP 2/'), `browser must observe waypoint advancement WP1 -> WP2 (got ${advancedLabel})`);
  live.speedMult = 1;

  // Inject physical collision with simulated target #0 using real physics & Live3D detection
  const t0 = live.sim.targets[0];
  const origBeh = t0.behavior;
  const place = () => {
    const st = live.sim.state;
    t0.behavior = 'anchored';
    t0.north_m = st.north_m + Math.cos(st.heading_rad) * 5;
    t0.east_m = st.east_m + Math.sin(st.heading_rad) * 5;
    t0.heading_rad = st.heading_rad;
    t0.speed_ms = 0; t0.vn_ms = 0; t0.ve_ms = 0;
  };
  place();
  const iv = setInterval(place, 40);
  try {
    await page.waitForSelector('[data-testid="live-alarm-banner"][data-level="critical"][data-kind="collision"]', { timeout: 8000 });
  } catch (err) {
    console.error('COLL DEBUG', JSON.stringify({ collisions: live.sim.collisions, touch: live.sim.hullTouchIds, t0pos: [t0.north_m, t0.east_m], ownpos: [live.sim.state.north_m, live.sim.state.east_m], t0beh: t0.behavior, banner: await page.innerHTML('[data-testid="live-alarm-banner"]') }));
    throw err;
  }
  const bannerText = await page.textContent('[data-testid="live-alarm-banner"]');
  const cardText = await page.textContent('[data-testid="collision-card"]');
  console.log('Critical collision banner:', bannerText);
  console.log('Collision card:', cardText);
  assert(bannerText?.includes('碰撞警报'), 'critical banner contains 碰撞警报');
  assert(cardText?.includes('碰撞中'), 'collision card indicates active collision');
  clearInterval(iv);

  // Separate target -> critical banner must clear promptly
  t0.north_m = live.sim.state.north_m + 1200; t0.east_m = live.sim.state.east_m + 1200;
  await page.waitForFunction(() => {
    const el = document.querySelector('[data-testid="live-alarm-banner"]');
    return el && el.getAttribute('data-level') !== 'critical';
  }, { timeout: 6000 });
  console.log('After separation banner level:', await page.getAttribute('[data-testid="live-alarm-banner"]', 'data-level'));
  t0.behavior = origBeh;

  assert.equal(pageErrors.length, 0, `page errors: ${pageErrors.join('; ')}`);
  console.log('LIVE3D FULL-STACK UI E2E PASSED');
} finally {
  await browser.close();
  wss.close();
  httpServer.close();
  live.stopLoop?.();
  fs.rmSync(outFile, { force: true });
}
