// Browser verification of 2D OpenSeaMap + 3D chart terrain against a backend URL.
// Usage: node scripts/verify_chart_ui.mjs [backendOrigin]
// If backendOrigin omitted, proxies to local Miniflare on 127.0.0.1:4948 and serves local pages/.
// If backendOrigin = https://marine-autonomy-rsi.pages.dev, navigates there directly.
import http from 'node:http';
import net from 'node:net';
import fs from 'node:fs';
import path from 'node:path';
import { createRequire } from 'node:module';

const ROOT = path.resolve(import.meta.dirname, '..');
const arg = process.argv[2];
const require = createRequire('C:/Users/Administrator/AppData/Local/npm-cache/_npx/bbb8a2c4738e2b0c/package.json');
const { chromium } = require('playwright');

let browserTargetBase;
let localServer = null;
let wsBaseForProbe;

if (arg && arg.startsWith('https://')) {
  browserTargetBase = arg;
  wsBaseForProbe = arg.replace('https://', 'wss://').replace('http://', 'ws://');
} else {
  const bu = arg ? new URL(arg) : new URL('http://127.0.0.1:4948');
  const backendHost = bu.hostname, backendPort = Number(bu.port || (bu.protocol === 'https:' ? 443 : 80));
  const mime = { '.html': 'text/html; charset=utf-8', '.js': 'text/javascript', '.css': 'text/css', '.png': 'image/png', '.json': 'application/json', '.svg': 'image/svg+xml' };
  localServer = http.createServer((req, res) => {
    const u = new URL(req.url, 'http://local');
    if (u.pathname.startsWith('/api/')) {
      const cleanHeaders = { ...req.headers, host: `${backendHost}:${backendPort}` };
      delete cleanHeaders.connection; delete cleanHeaders['keep-alive']; delete cleanHeaders['transfer-encoding'];
      const p = http.request({ host: backendHost, port: backendPort, path: req.url, method: req.method, headers: cleanHeaders }, (pr) => {
        const chunks = [];
        pr.on('data', (c) => chunks.push(c));
        pr.on('end', () => {
          const buf = Buffer.concat(chunks);
          const h = { 'content-type': pr.headers['content-type'] || 'application/octet-stream', 'cache-control': pr.headers['cache-control'] || 'no-store', 'content-length': String(buf.length), 'access-control-allow-origin': '*' };
          res.writeHead(pr.statusCode || 502, h);
          res.end(buf);
        });
      });
      p.on('error', (e) => { res.writeHead(502); res.end(String(e)); });
      req.pipe(p);
      return;
    }
    let rel = decodeURIComponent(u.pathname);
    if (rel.endsWith('/')) rel += 'index.html';
    const fp = path.join(ROOT, 'pages', rel);
    if (!fp.startsWith(path.join(ROOT, 'pages')) || !fs.existsSync(fp) || fs.statSync(fp).isDirectory()) {
      res.writeHead(404); res.end('not found'); return;
    }
    res.writeHead(200, { 'Content-Type': mime[path.extname(fp)] || 'application/octet-stream', 'Cache-Control': 'no-store' });
    fs.createReadStream(fp).pipe(res);
  });
  localServer.on('upgrade', (req, clientSocket) => {
    const upstream = net.connect(backendPort, backendHost, () => {
      const headers = Object.entries(req.headers).map(([k, v]) => `${k}: ${v}`).join('\r\n');
      upstream.write(`${req.method} ${req.url} HTTP/${req.httpVersion}\r\n${headers}\r\n\r\n`);
      upstream.pipe(clientSocket);
      clientSocket.pipe(upstream);
    });
    upstream.on('error', () => clientSocket.destroy());
    clientSocket.on('error', () => upstream.destroy());
  });
  await new Promise((r) => localServer.listen(0, '127.0.0.1', r));
  browserTargetBase = `http://127.0.0.1:${localServer.address().port}`;
  wsBaseForProbe = `ws://127.0.0.1:${localServer.address().port}`;
}

console.log('Browser target:', browserTargetBase);
fs.mkdirSync(path.join(ROOT, 'reports'), { recursive: true });

// Independent physics penetration probe over WS frames (checks no_go_zones retained & solid polys non-penetration)
function pointInPoly(pt, verts) {
  let c = false;
  for (let i = 0, j = verts.length - 1; i < verts.length; j = i++) {
    const xi = verts[i].east_m, yi = verts[i].north_m, xj = verts[j].east_m, yj = verts[j].north_m;
    if (((yi > pt.north_m) !== (yj > pt.north_m)) && (pt.east_m < (xj - xi) * (pt.north_m - yi) / (yj - yi + 1e-12) + xi)) c = !c;
  }
  return c;
}
const probe = { intrusions: 0, frames: 0, maxGroundings: 0, keptGeo: false, lastGeo: null };
const wsProbe = new WebSocket(`${wsBaseForProbe}/ws3d`);
wsProbe.onmessage = (ev) => {
  try {
    const m = JSON.parse(typeof ev.data === 'string' ? ev.data : ev.data.toString());
    if (m.type !== 'frame' || !m.snapshot) return;
    const s = m.snapshot;
    if (Array.isArray(s.no_go_zones)) { probe.lastGeo = s.no_go_zones; probe.keptGeo = true; }
    if (!probe.lastGeo) return;
    probe.frames++;
    const p = { north_m: s.ownship.north_m, east_m: s.ownship.east_m };
    for (const z of probe.lastGeo) {
      if (!z.solid || !z.is_chart_obstacle) continue;
      if (pointInPoly(p, z.vertices)) { probe.intrusions++; break; }
    }
    if (m.meta?.live?.groundings != null) probe.maxGroundings = Math.max(probe.maxGroundings, m.meta.live.groundings);
  } catch {}
};

const browser = await chromium.launch({
  executablePath: 'C:/Users/Administrator/AppData/Local/ms-playwright/chromium_headless_shell-1259/chrome-headless-shell-win64/chrome-headless-shell.exe',
  headless: true,
  proxy: process.env.LOCAL_PROXY ? { server: process.env.LOCAL_PROXY } : undefined,
  args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-certificate-errors', '--no-sandbox'],
});
const context = await browser.newContext({ viewport: { width: 1680, height: 1050 }, ignoreHTTPSErrors: true });
const page = await context.newPage();
const errors = [];
const tileStats = { ok: 0, fail: 0 };
page.on('pageerror', (e) => errors.push('PAGEERROR: ' + e.message));
page.on('response', (r) => {
  if (r.url().includes('/api/chart/tile/') || r.url().includes('openseamap.org/')) {
    if (r.status() === 200) tileStats.ok++; else tileStats.fail++;
  }
});

try {
  await page.goto(`${browserTargetBase}/supervisor/?view=open_split`, { waitUntil: 'domcontentloaded', timeout: 60000 });
  await page.waitForSelector('[data-testid="open-chart-canvas"]', { timeout: 60000 });
  await page.waitForSelector('[data-testid="chart-area-select"]', { timeout: 90000 });
  await page.locator('[data-testid="chart-area-select"]').selectOption('zhoushan');
  await page.getByRole('button', { name: '真实海图 + 3D', exact: true }).click();
  await page.getByRole('button', { name: '4x', exact: true }).first().click().catch(() => {});
  await page.mouse.click(1250, 520); // focus 3D pane
  await page.keyboard.press('4'); // topdown camera
  console.log('Waiting 14s for Zhoushan OpenSeaMap tiles & 3D terrain...');
  await page.waitForTimeout(14000);
  await page.screenshot({ path: path.join(ROOT, 'reports/chart_ui_zhoushan_split.png') });

  // 3D chase view for Zhoushan
  await page.getByRole('button', { name: '3D 海浪视图', exact: true }).click();
  await page.waitForTimeout(1000);
  await page.mouse.click(800, 520);
  await page.keyboard.press('1'); // chase camera
  await page.waitForTimeout(6000);
  await page.screenshot({ path: path.join(ROOT, 'reports/chart_ui_zhoushan_3d.png') });

  // Full 2D chart + pan + zoom test
  await page.getByRole('button', { name: '真实海图 OpenSeaMap', exact: true }).click();
  await page.waitForTimeout(3000);
  const vp = page.locator('[data-testid="open-chart-viewport"]');
  const box = await vp.boundingBox();
  if (box) {
    await page.mouse.move(box.x + box.width * 0.5, box.y + box.height * 0.5);
    await page.mouse.down();
    await page.mouse.move(box.x + box.width * 0.5 + 120, box.y + box.height * 0.5 + 60, { steps: 8 });
    await page.mouse.up();
  }
  await page.getByTitle('放大').click();
  await page.waitForTimeout(4000);
  await page.getByRole('button', { name: '复位海区' }).click();
  await page.waitForTimeout(3000);
  await page.screenshot({ path: path.join(ROOT, 'reports/chart_ui_2d_full.png') });

  // Switch to Hong Kong area and verify 3D + 2D
  await page.getByRole('button', { name: '真实海图 + 3D', exact: true }).click();
  await page.locator('[data-testid="chart-area-select"]').selectOption('hongkong_west');
  await page.waitForFunction(() => document.body.innerText.includes('博寮水道'), null, { timeout: 90000 });
  await page.waitForTimeout(12000);
  await page.mouse.click(1250, 520);
  await page.keyboard.press('4');
  await page.waitForTimeout(3000);
  await page.screenshot({ path: path.join(ROOT, 'reports/chart_ui_hongkong_split.png') });

  // Hong Kong chase view
  await page.getByRole('button', { name: '3D 海浪视图', exact: true }).click();
  await page.mouse.click(800, 520);
  await page.keyboard.press('1');
  await page.waitForTimeout(8000);
  await page.screenshot({ path: path.join(ROOT, 'reports/chart_ui_hongkong_3d.png') });

  const canvasInfo = await page.evaluate(() => Array.from(document.querySelectorAll('canvas')).map((c) => ({ w: c.width, h: c.height, testid: c.getAttribute('data-testid') })));
  console.log('Canvases:', JSON.stringify(canvasInfo));
  console.log('Tile responses ok/fail:', tileStats);
  console.log('Penetration probe:', JSON.stringify(probe));
  console.log('Page errors:', errors.length ? errors : 'NONE');
} finally {
  try { wsProbe.close(); } catch {}
  await browser.close();
  if (localServer) localServer.close();
}
process.exit(errors.length > 0 || probe.intrusions > 0 ? 1 : 0);
