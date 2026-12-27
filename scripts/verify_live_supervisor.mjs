// End-to-end verification of the deployed Cloud 3D Supervisor on Pages.
import { createRequire } from 'node:module';
import { execFileSync } from 'node:child_process';
import path from 'node:path';

const require = createRequire('C:/Users/Administrator/AppData/Local/npm-cache/_npx/bbb8a2c4738e2b0c/package.json');
const { chromium } = require('playwright');

function curlJson(url) {
  const out = execFileSync('curl', ['--ssl-no-revoke', '-s', '--max-time', '30', '--retry', '2', url], { encoding: 'utf8' });
  return JSON.parse(out);
}

const rsiStatus = curlJson('https://marine-autonomy-rsi.pages.dev/api/status');
console.log('RSI online: gen_completed =', rsiStatus.gen_completed, 'running =', rsiStatus.running);

const browser = await chromium.launch({
  executablePath: 'C:/Users/Administrator/AppData/Local/ms-playwright/chromium_headless_shell-1259/chrome-headless-shell-win64/chrome-headless-shell.exe',
  headless: true,
  proxy: process.env.SUPERVISOR_NO_PROXY ? undefined : { server: process.env.HTTPS_PROXY || process.env.https_proxy || 'http://127.0.0.1:3541' },
  args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-certificate-errors', '--no-sandbox'],
});

const context = await browser.newContext({
  viewport: { width: 1680, height: 1050 },
  ignoreHTTPSErrors: true,
});
const page = await context.newPage();
const errors = [];
page.on('pageerror', (e) => errors.push('PAGEERROR: ' + e.message));
page.on('console', (m) => { if (m.type() === 'error') errors.push('CONSOLE: ' + m.text().slice(0, 300)); });

let wsOpened = false;
page.on('websocket', (ws) => {
  console.log('Browser WebSocket created:', ws.url());
  ws.on('open', () => { wsOpened = true; console.log('WS OPEN OK'); });
});

const url = 'https://marine-autonomy-rsi.pages.dev/supervisor/';
console.log('Opening', url);
await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 60000 });

await page.waitForSelector('text=云端 Rust WASM 在环在线', { timeout: 60000 });
console.log('Badge online OK');

// Click expand genes
const expandBtn = page.locator('button', { hasText: '展开 13 个生效基因' });
if (await expandBtn.count()) await expandBtn.first().click();

// Read selected scenario from the scenario dropdown and sim time progression
const getSelectVal = () => page.locator('select').first().inputValue();
const id1 = await getSelectVal();
await page.waitForTimeout(5000);
const id2 = await getSelectVal();
console.log('Scenario IDs before click:', id1, '->', id2, 'same:', id1 === id2);

// Compare 13 gene values against RSI champion
const geneKeys = [
  'final_direct_bearing_m', 'loiter_enter_m', 'xte_lead_m', 'heading_kp', 'thrust_kp',
  'clearance_pref_m', 'wp_capture_m', 'wp_pass_margin_m', 'nogo_guard_m', 'rule_side_penalty',
  'xte_max_corr_deg', 'loiter_min_spd_m', 'loiter_gain',
];
const geneMismatches = [];
for (const k of geneKeys) {
  const loc = page.locator(`[title="${k}"]`).first();
  if (!(await loc.count())) { geneMismatches.push(`${k}: missing element`); continue; }
  const txt = await loc.innerText();
  const val = Number(txt.split(/\s+/).pop());
  const champ = Number(rsiStatus.champion[k]);
  if (Math.abs(val - champ) > 1e-3) geneMismatches.push(`${k}: ui=${val} champ=${champ}`);
}
console.log('Gene mismatches vs RSI champion:', geneMismatches.length ? geneMismatches : 'NONE (all match!)');
console.log('Live3D status API after viewers connected:', JSON.stringify(curlJson('https://marine-autonomy-rsi.pages.dev/api/live3d/status')).slice(0, 500));

const outDir = path.resolve('scripts/../artifacts');
import fs from 'node:fs';
fs.mkdirSync(outDir, { recursive: true });
await page.screenshot({ path: path.join(outDir, 'supervisor_live_before.png'), fullPage: false });

// Click next random AI scenario
await page.locator('button', { hasText: '立即生成下一局 AI 场景' }).first().click();
await page.waitForTimeout(3500);
const id3 = await getSelectVal();
console.log('After Next Random click ID:', id3, 'changed:', id3 !== id2);
await page.screenshot({ path: path.join(outDir, 'supervisor_live_after.png'), fullPage: false });

const bodyText = await page.innerText('body');
const rsiGenMatch = bodyText.match(/RSI 已训完\s*(\d+)\s*代/);
console.log('UI RSI gen badge:', rsiGenMatch ? rsiGenMatch[1] : 'not found');
console.log('wsOpened:', wsOpened, 'errors count:', errors.length);
for (const e of errors.slice(0, 15)) console.log(' ', e);

await browser.close();
