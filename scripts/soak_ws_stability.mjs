// Online soak test for Live3D WebSocket stability and bandwidth after catalog slimming.
// Usage: env -u LOCAL_PROXY -u HTTP_PROXY -u HTTPS_PROXY node scripts/soak_ws_stability.mjs [baseUrl] [seconds]
import { createRequire } from 'node:module';
import fs from 'node:fs';
import path from 'node:path';

const ROOT = path.resolve(import.meta.dirname, '..');
const baseUrl = (process.argv[2] || 'https://marine-autonomy-rsi.pages.dev').replace(/\/$/, '');
const durationSec = Number(process.argv[3] || 105);

const require = createRequire('C:/Users/Administrator/AppData/Local/npm-cache/_npx/bbb8a2c4738e2b0c/package.json');
const { chromium } = require('playwright');

const exe = fs.existsSync('C:/Users/Administrator/AppData/Local/ms-playwright/chromium_headless_shell-1259/chrome-headless-shell-win64/chrome-headless-shell.exe')
  ? 'C:/Users/Administrator/AppData/Local/ms-playwright/chromium_headless_shell-1259/chrome-headless-shell-win64/chrome-headless-shell.exe'
  : undefined;

const proxyServer = process.env.SOAK_PROXY || process.env.HTTPS_PROXY || process.env.https_proxy || '';
const browser = await chromium.launch({
  executablePath: exe,
  headless: true,
  proxy: proxyServer ? { server: proxyServer } : undefined,
  args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-certificate-errors', '--no-sandbox'],
});
const context = await browser.newContext({ viewport: { width: 1440, height: 900 }, ignoreHTTPSErrors: true });
await context.addInitScript(() => {
  const NativeWS = window.WebSocket;
  window.__wsStats = { sockets: [], events: [] };
  const Wrapped = function (url, protocols) {
    const rec = {
      url: String(url), openedAt: 0, closedAt: 0, closeCount: 0, closeCodes: [],
      frames: 0, bytes: 0, maxBytes: 0, minBytes: Infinity, catalogFrames: 0, catalogBytes: 0,
    };
    window.__wsStats.sockets.push(rec);
    const ws = protocols !== undefined ? new NativeWS(url, protocols) : new NativeWS(url);
    const t0 = performance.now();
    ws.addEventListener('open', () => { rec.openedAt = Date.now(); window.__wsStats.events.push({ t: performance.now() - t0, ev: 'open', url: String(url) }); });
    ws.addEventListener('message', (ev) => {
      const size = typeof ev.data === 'string' ? ev.data.length : (ev.data?.byteLength || 0);
      rec.frames += 1; rec.bytes += size;
      if (size > rec.maxBytes) rec.maxBytes = size;
      if (size < rec.minBytes) rec.minBytes = size;
      if (typeof ev.data === 'string' && ev.data.includes('"catalog"')) {
        rec.catalogFrames += 1;
        try { const m = JSON.parse(ev.data); if (Array.isArray(m.catalog)) rec.catalogBytes += size; } catch {}
      }
    });
    ws.addEventListener('close', (ev) => {
      rec.closedAt = Date.now(); rec.closeCount += 1;
      rec.closeCodes.push({ code: ev.code, wasClean: ev.wasClean, reason: ev.reason || '' });
      window.__wsStats.events.push({ t: Math.round(performance.now()), ev: 'close', code: ev.code, wasClean: ev.wasClean });
    });
    return ws;
  };
  Wrapped.prototype = NativeWS.prototype;
  Wrapped.OPEN = NativeWS.OPEN; Wrapped.CONNECTING = NativeWS.CONNECTING;
  Wrapped.CLOSING = NativeWS.CLOSING; Wrapped.CLOSED = NativeWS.CLOSED;
  window.WebSocket = Wrapped;
});

const page = await context.newPage();
const pageErrors = [];
page.on('pageerror', (e) => pageErrors.push(String(e)));

const url = `${baseUrl}/supervisor/?view=open_split&_cb=${Date.now()}`;
console.log('Opening', url);
const tStart = Date.now();
await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 60000 });

const badgeSamples = [];
let disconnectBadgeSeconds = 0;
let nonOnlineBadgeSamples = [];
let everOnline = false;
let catalogSeenOnUi = 0;

const deadline = tStart + durationSec * 1000;
while (Date.now() < deadline) {
  const info = await page.evaluate(() => {
    const txt = document.body.innerText || '';
    const m = txt.match(/●[^\n]*/g) || [];
    const catalogSelectCount = document.querySelectorAll('select option').length;
    return { badges: m, catalogSelectCount };
  }).catch(() => ({ badges: [], catalogSelectCount: 0 }));
  const joined = info.badges.join(' | ');
  badgeSamples.push(joined);
  if (joined.includes('云端 Rust WASM 在环在线')) everOnline = true;
  if (everOnline) {
    if (joined.includes('连接断开') || joined.includes('重连中')) disconnectBadgeSeconds++;
    if (!joined.includes('云端 Rust WASM 在环在线')) nonOnlineBadgeSamples.push({ tSec: Number(((Date.now() - tStart) / 1000).toFixed(1)), joined });
  }
  catalogSeenOnUi = Math.max(catalogSeenOnUi, info.catalogSelectCount);
  await new Promise((r) => setTimeout(r, 1000));
}

const stats = await page.evaluate(() => ({
  sockets: window.__wsStats.sockets,
  events: window.__wsStats.events,
}));
const elapsedSec = (Date.now() - tStart) / 1000;

console.log('=== SOAK RESULT ===');
console.log('Elapsed (s):', elapsedSec.toFixed(1));
console.log('WebSocket sockets created:', stats.sockets.length);
for (const [i, s] of stats.sockets.entries()) {
  console.log(`Socket #${i}: frames=${s.frames}, MB=${(s.bytes / 1048576).toFixed(2)}, avgKB=${s.frames ? (s.bytes / s.frames / 1024).toFixed(1) : 0}, minKB=${(s.minBytes / 1024).toFixed(1)}, maxKB=${(s.maxBytes / 1024).toFixed(1)}, avgKBps=${(s.bytes / 1024 / elapsedSec).toFixed(1)}, catalogFrames=${s.catalogFrames}, closeCount=${s.closeCount}, codes=${JSON.stringify(s.closeCodes)}`);
}
console.log('Events:', JSON.stringify(stats.events));
console.log('Badge disconnect seconds:', disconnectBadgeSeconds);
console.log('Non-online badge samples count:', nonOnlineBadgeSamples.length, nonOnlineBadgeSamples.slice(0, 5));
console.log('Unique badge strings:', JSON.stringify([...new Set(badgeSamples)]));
console.log('Max <select> option count observed (scenario selector populated):', catalogSeenOnUi);
console.log('Page errors:', pageErrors.length ? pageErrors : 'NONE');

await browser.close();

const mainSock = stats.sockets[0];
const pass = everOnline && stats.sockets.length === 1 && mainSock && mainSock.closeCount === 0 &&
  disconnectBadgeSeconds === 0 && nonOnlineBadgeSamples.length === 0 &&
  mainSock.catalogFrames >= 1 && pageErrors.length === 0;
console.log(pass ? 'SOAK_PASS' : 'SOAK_FAIL');
process.exit(pass ? 0 : 1);
