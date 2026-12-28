// Online verification for voyage instruction tracking + alarm UI + WS stability on Cloudflare Pages/Workers.
import { createRequire } from 'node:module';
import fs from 'node:fs';

const baseUrl = (process.argv[2] || 'https://marine-autonomy-rsi.pages.dev').replace(/\/$/, '');
const durationSec = Number(process.argv[3] || 125);
const require = createRequire('C:/Users/Administrator/AppData/Local/npm-cache/_npx/bbb8a2c4738e2b0c/package.json');
const { chromium } = require('playwright');
const exe = 'C:/Users/Administrator/AppData/Local/ms-playwright/chromium_headless_shell-1259/chrome-headless-shell-win64/chrome-headless-shell.exe';
const proxyServer = process.env.SOAK_PROXY || process.env.HTTPS_PROXY || process.env.https_proxy || '';
const browser = await chromium.launch({
  executablePath: fs.existsSync(exe) ? exe : undefined,
  headless: true,
  proxy: proxyServer ? { server: proxyServer } : undefined,
  args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-certificate-errors', '--no-sandbox'],
});
const context = await browser.newContext({ viewport: { width: 1440, height: 900 }, ignoreHTTPSErrors: true });
await context.addInitScript(() => {
  const NativeWS = window.WebSocket;
  window.__wsStats = { sockets: [], track: [] };
  const Wrapped = function (url, protocols) {
    const rec = { url: String(url), frames: 0, bytes: 0, closeCount: 0, closeCodes: [] };
    window.__wsStats.sockets.push(rec);
    const ws = protocols !== undefined ? new NativeWS(url, protocols) : new NativeWS(url);
    ws.addEventListener('message', (ev) => {
      const size = typeof ev.data === 'string' ? ev.data.length : (ev.data?.byteLength || 0);
      rec.frames += 1; rec.bytes += size;
      if (typeof ev.data === 'string') {
        try {
          const m = JSON.parse(ev.data);
          if (m.type === 'frame' && m.meta && m.meta.voyage) {
            const arr = window.__wsStats.track;
            arr.push({
              wall: Date.now(), simT: m.snapshot.sim_time_s, area: m.meta.chart_area_id, mode: m.meta.mode,
              leg: m.meta.voyage.leg_no, wpi: m.meta.voyage.wp_index_raw, wpUi: m.meta.voyage.wp_index,
              dist: m.meta.voyage.target_wp_dist_m, xte: Math.round(m.meta.voyage.xte_m || 0),
              landG: !!m.meta.live.land_guard_active, rud: +(m.snapshot.ownship.rudder_cmd_rad * 180 / Math.PI).toFixed(1),
              hdg: +((m.snapshot.ownship.heading_rad * 180 / Math.PI) % 360).toFixed(1),
              desH: +((m.snapshot.desired_heading_rad || 0) * 180 / Math.PI).toFixed(1),
              colls: m.meta.live.collisions, banner: (m.meta.live.alarms && m.meta.live.alarms[0]) ? m.meta.live.alarms[0].level + ':' + m.meta.live.alarms[0].kind : 'none',
            });
            if (arr.length > 3000) arr.shift();
          }
        } catch {}
      }
    });
    ws.addEventListener('close', (ev) => { rec.closeCount += 1; rec.closeCodes.push({ code: ev.code, wasClean: ev.wasClean }); });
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

await page.goto(`${baseUrl}/supervisor/?view=open_split&_cb=${Date.now()}`, { waitUntil: 'domcontentloaded', timeout: 60000 });
await page.waitForSelector('[data-testid="voyage-panel"]', { timeout: 60000 });
await page.waitForSelector('[data-testid="live-alarm-banner"]', { timeout: 20000 });
console.log('Voyage panel and alarm banner mounted.');

// Ensure area is zhoushan (default area); if currently different, select zhoushan explicitly and give it time to reload
const selVal = await page.inputValue('[data-testid="chart-area-select"]').catch(() => 'zhoushan');
console.log('Current chart area select:', selVal);
if (selVal !== 'zhoushan') {
  await page.selectOption('[data-testid="chart-area-select"]', 'zhoushan');
  console.log('Switched chart area back to zhoushan');
  await page.waitForTimeout(8000);
}

// Sound toggle interaction
await page.click('[data-testid="sound-toggle"]');
await page.click('[data-testid="sound-toggle"]');

const t0 = Date.now();
let everOnline = false, nonOnlineAfter = 0;
const lastBannerLog = new Set();
while (Date.now() - t0 < durationSec * 1000) {
  const badge = await page.evaluate(() => document.body.innerText || '');
  if (badge.includes('云端 Rust WASM 在环在线')) everOnline = true;
  if (everOnline && (badge.includes('连接断开') || badge.includes('重连中'))) nonOnlineAfter++;
  const sample = await page.evaluate(() => window.__wsStats.track[window.__wsStats.track.length - 1]);
  if (sample) {
    const key = `${sample.wpUi}-${sample.leg}-${sample.banner.split(':')[0]}`;
    if (lastBannerLog.size === 0 || !Array.from(lastBannerLog).some((k) => k.startsWith(`${sample.wpUi}-${sample.leg}-`))) {
      console.log(`t=${((Date.now()-t0)/1000).toFixed(0)}s simT=${sample.simT.toFixed(0)}s area=${sample.area} leg=${sample.leg} WPui=${sample.wpUi+1}/${3} wpiRaw=${sample.wpi} dist=${sample.dist.toFixed(0)}m hdg=${sample.hdg} desH=${sample.desH} xte=${sample.xte} landG=${sample.landG} rud=${sample.rud} banner=${sample.banner}`);
      lastBannerLog.add(key);
    }
  }
  await page.waitForTimeout(2000);
}

const res = await page.evaluate(() => ({
  sockets: window.__wsStats.sockets, track: window.__wsStats.track,
  bannerLevel: document.querySelector('[data-testid="live-alarm-banner"]')?.getAttribute('data-level'),
  voyageLabel: document.querySelector('[data-testid="voyage-wp-label"]')?.textContent,
}));
await page.screenshot({ path: 'dist-supervisor-online-check.png' }).catch(() => {});
await browser.close();

const track = res.track;
const afterStart = track.filter((p) => p.area === 'zhoushan');
const landGFraction = afterStart.length ? afterStart.filter((p) => p.landG).length / afterStart.length : 1;
const maxWpi = Math.max(...afterStart.map((p) => p.wpi), 0);
const minDist = Math.min(...afterStart.map((p) => p.dist));
const maxSimT = Math.max(...afterStart.map((p) => p.simT), 0);
const simTDelta = afterStart.length ? maxSimT - afterStart[0].simT : 0;
const bannerLevels = [...new Set(track.map((p) => p.banner))];

console.log('=== ONLINE VOYAGE RESULT ===');
console.log('sockets:', res.sockets.length, 'closeCount:', res.sockets.map((s) => s.closeCount), 'closeCodes:', JSON.stringify(res.sockets.map((s) => s.closeCodes)), 'nonOnlineBadgeSamples:', nonOnlineAfter);
console.log('final banner level:', res.bannerLevel, 'final voyage label:', res.voyageLabel);
console.log('banner kinds seen:', JSON.stringify(bannerLevels));
console.log('max wp_index_raw:', maxWpi, 'min target dist m:', minDist.toFixed(1), 'landGuard fraction:', landGFraction.toFixed(3), 'simT progress s:', simTDelta.toFixed(1));
console.log('Page errors:', pageErrors.length ? pageErrors : 'NONE');

const pass = everOnline && res.sockets.length === 1 && res.sockets[0].closeCount === 0 && nonOnlineAfter === 0 &&
  pageErrors.length === 0 && simTDelta > 30 && maxWpi >= 1 && landGFraction < 0.25;
console.log(pass ? 'ONLINE_VOYAGE_PASS' : 'ONLINE_VOYAGE_FAIL');
process.exit(pass ? 0 : 1);
