// Online verification of the Phase-1 real-chart dynamic hazard injection UI + Live3D DO on Pages/Workers.
import { createRequire } from 'node:module';
import fs from 'node:fs';
import path from 'node:path';

const require = createRequire('C:/Users/Administrator/AppData/Local/npm-cache/_npx/bbb8a2c4738e2b0c/package.json');
const { chromium } = require('playwright');
const ROOT = path.resolve(import.meta.dirname, '..');
const ts = Date.now();
const shotBar = path.join(ROOT, 'reports', `online_chart_hazard_bar_${ts}.png`);
const shotFull = path.join(ROOT, 'reports', `online_chart_hazard_full_${ts}.png`);
fs.mkdirSync(path.dirname(shotBar), { recursive: true });

const browser = await chromium.launch({
  executablePath: 'C:/Users/Administrator/AppData/Local/ms-playwright/chromium_headless_shell-1259/chrome-headless-shell-win64/chrome-headless-shell.exe',
  headless: true,
  proxy: { server: process.env.HTTPS_PROXY || process.env.https_proxy || 'http://127.0.0.1:3541' },
  args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-certificate-errors', '--no-sandbox'],
});

async function waitTextChange(loc, prevText, timeoutMs = 20000) {
  const t0 = Date.now();
  while (Date.now() - t0 < timeoutMs) {
    const t = await loc.innerText();
    if (t !== prevText) return t;
    await new Promise((r) => setTimeout(r, 500));
  }
  throw new Error('Timed out waiting for live text update; last=' + (await loc.innerText()).slice(0, 400));
}

try {
  const page = await browser.newPage({ viewport: { width: 1500, height: 950 }, ignoreHTTPSErrors: true });
  const pageErrors = [];
  page.on('pageerror', (e) => pageErrors.push('PAGEERROR: ' + e.message));

  await page.goto('https://marine-autonomy-rsi.pages.dev/supervisor/', { waitUntil: 'domcontentloaded', timeout: 60000 });
  await page.waitForSelector('text=真实海图', { timeout: 60000 });
  // Ensure chart mode (fresh singleton defaults to chart already, click only if bar missing)
  let bar = page.locator('[data-testid="chart-hazard-bar"]');
  if (!(await bar.count())) {
    await page.getByRole('button', { name: '真实海图', exact: true }).first().click();
  }
  bar = page.locator('[data-testid="chart-hazard-bar"]');
  await bar.waitFor({ state: 'visible', timeout: 45000 });

  // Wait until live WS frames with hazard_injection.next_auto_in_s numeric arrive
  await page.waitForFunction(() => {
    const el = document.querySelector('[data-testid="chart-hazard-bar"]');
    return el && /下次随机约 \d+s/.test(el.textContent || '');
  }, { timeout: 45000 });
  await page.waitForTimeout(1500);

  const before = await bar.innerText();
  console.log('HAZARD BAR LIVE BEFORE:', before.replace(/\n+/g, ' | '));
  if (!/下次随机约 \d+s/.test(before)) throw new Error('Live next_auto_in_s missing: ' + before);

  const getInjectedCount = async () => {
    const t = await bar.innerText();
    const m = t.match(/已注入 (\d+) 批/);
    return m ? Number(m[1]) : 0;
  };
  const inj0 = await getInjectedCount();

  // Manual injection 1: crossing_starboard (wait specifically for injected counter OR manual result badge change)
  await page.locator('[data-testid="inject-hazard-crossing_starboard"]').click();
  await page.waitForFunction((prevCnt) => {
    const el = document.querySelector('[data-testid="chart-hazard-bar"]');
    const m = (el?.textContent || '').match(/已注入 (\d+) 批/);
    const cnt = m ? Number(m[1]) : 0;
    return cnt > prevCnt || !!(el && /✓ 已注入：|已拒绝：/.test(el.textContent || ''));
  }, inj0, { timeout: 25000 });
  await page.waitForFunction((prevCnt) => {
    const el = document.querySelector('[data-testid="chart-hazard-bar"]');
    const m = (el?.textContent || '').match(/已注入 (\d+) 批/);
    return (m ? Number(m[1]) : 0) > prevCnt;
  }, inj0, { timeout: 25000 });
  const after1 = await bar.innerText();
  console.log('AFTER crossing_starboard:', after1.replace(/\n+/g, ' | '));

  const injAfter1 = await getInjectedCount();
  await page.locator('[data-testid="inject-hazard-fog_bank_encounter"]').click();
  await page.waitForFunction((prevCnt) => {
    const el = document.querySelector('[data-testid="chart-hazard-bar"]');
    const m = (el?.textContent || '').match(/已注入 (\d+) 批/);
    return (m ? Number(m[1]) : 0) > prevCnt;
  }, injAfter1, { timeout: 25000 });
  const after2 = await bar.innerText();
  console.log('AFTER fog_bank_encounter:', after2.replace(/\n+/g, ' | '));
  if (!after2.includes('手动·') || !after2.includes('✓ 已注入')) throw new Error('Expected manual badge + manual event row in bar');
  void waitTextChange;

  // Land guard toggle -> off -> back to on (restored default)
  const lgBtn = page.locator('[data-testid="toggle-land-guard"]');
  const lg0 = await lgBtn.innerText();
  await lgBtn.click();
  await page.waitForFunction(() => (document.querySelector('[data-testid="toggle-land-guard"]')?.textContent || '').includes('关（纯策略输出）'), { timeout: 20000 });
  const lgOff = await lgBtn.innerText();
  await lgBtn.click();
  await page.waitForFunction(() => (document.querySelector('[data-testid="toggle-land-guard"]')?.textContent || '').includes('开（演示防搁浅）'), { timeout: 20000 });
  const lgRestored = await lgBtn.innerText();
  console.log('LAND GUARD verified:', JSON.stringify({ lg0, lgOff, lgRestored }));

  // Confirm manual result feedback rendered (either success ✓ or fail-closed rejection reason)
  const finalBarText = await bar.innerText();
  if (!finalBarText.includes('已注入') && !finalBarText.includes('已拒绝')) throw new Error('No manual injection feedback rendered');

  await bar.screenshot({ path: shotBar });
  await page.screenshot({ path: shotFull, fullPage: false });
  console.log('SCREENSHOTS:', shotBar, '|', shotFull);
  console.log('PAGE ERRORS:', JSON.stringify(pageErrors));
  if (pageErrors.length) throw new Error('Page JS errors occurred: ' + pageErrors.join('; '));
  console.log('ONLINE CHART HAZARD VERIFICATION PASSED');
} finally {
  await browser.close();
}
