import fs from 'node:fs';
import os from 'node:os';
import { createRequire } from 'node:module';
const require = createRequire('C:/Users/Administrator/AppData/Local/npm-cache/_npx/bbb8a2c4738e2b0c/package.json');
const esbuild = require('C:/Users/Administrator/Downloads/usv-sim-lab-·-船舶自动驾驶数字孪生仿真台/node_modules/esbuild');
const { chromium } = require('playwright');
const tmpDir = os.tmpdir().replace(/\\/g, '/');
await esbuild.build({ entryPoints: ['src/rsi/chart_source.ts'], bundle: true, format: 'esm', platform: 'node', outfile: `${tmpDir}/cs_diag3.mjs` });
const { buildRealChartScenario, CURATED_CHARTS } = await import(`file://${tmpDir}/cs_diag3.mjs`);

const ids = process.argv[2] ? process.argv[2].split(',') : ['hongkong_west', 'zhoushan', 'singapore', 'pearl_estuary'];
const scenes = ids.map((id) => {
  const b = CURATED_CHARTS.find((x) => x.id === id);
  const sc = buildRealChartScenario(b, 101, { simTraffic: false });
  console.log(id, 'no_go_zones=', sc.no_go_zones.length, 'wps=', sc.waypoints.length, 'start=', sc.ownship_init);
  return { center: b.center, zones: sc.no_go_zones, wps: sc.waypoints, own: sc.ownship_init, id, rawWays: b.ways.filter(w => w.kind === 'coastline').map(w => w.coords) };
});

for (const s of scenes) {
  const html = `<!doctype html><html><body style="margin:0;background:#123"><canvas id="c" width="1100" height="1100"></canvas><script>
const rawWays=${JSON.stringify(s.rawWays)}; const center=${JSON.stringify(s.center)}, zones=${JSON.stringify(s.zones)}, wps=${JSON.stringify(s.wps)}, own=${JSON.stringify(s.own)};
const R=6378137, E2=0.0066943799901413165, z=13, N=2**z;
function mp(lat,lon){const s=Math.sin(lat*Math.PI/180);return {x:(lon+180)/360*256*N, y:(0.5-Math.log((1+s)/(1-s))/(4*Math.PI))*256*N};}
function nedWgs(north,east){const lat0=center.lat_deg*Math.PI/180,s=Math.sin(lat0),d=Math.sqrt(1-E2*s*s),rn=R/d,rm=R*(1-E2)/(d*d*d);return {lat:center.lat_deg+(north/rm)*180/Math.PI, lon:center.lon_deg+(east/(rn*Math.cos(lat0)))*180/Math.PI};}
const c0=mp(center.lat_deg,center.lon_deg), half=550;
const leftX=c0.x-half, topY=c0.y-half;
const ctx=document.getElementById('c').getContext('2d');
const tx0=Math.floor(leftX/256), tx1=Math.floor((leftX+1100)/256), ty0=Math.floor(topY/256), ty1=Math.floor((topY+1100)/256);
const imgs=[];let loaded=0,total=(tx1-tx0+1)*(ty1-ty0+1);
function scr(north,east){const w=nedWgs(north,east),q=mp(w.lat,w.lon);return {x:q.x-leftX,y:q.y-topY};}
function draw(){
  ctx.fillStyle='#b7d7e5';ctx.fillRect(0,0,1100,1100);
  for(const im of imgs) if(im.complete && im.naturalWidth>0) ctx.drawImage(im,im._x,im._y);
  for(const z of zones){
    ctx.beginPath();z.vertices.forEach((v,i)=>{const p=scr(v.north_m,v.east_m);i?ctx.lineTo(p.x,p.y):ctx.moveTo(p.x,p.y);});ctx.closePath();
    ctx.fillStyle=z.chart_kind==='land'?'rgba(255,40,40,0.30)':'rgba(0,180,255,0.35)';ctx.fill();
    ctx.strokeStyle=z.chart_kind==='land'?'#d40000':'#0077ff';ctx.lineWidth=2;ctx.stroke();
  }
  ctx.strokeStyle='#00ff00';ctx.lineWidth=1.1;for(const w of rawWays){ctx.beginPath();w.forEach((c,i)=>{const q=mp(c[0],c[1]);i?ctx.lineTo(q.x-leftX,q.y-topY):ctx.moveTo(q.x-leftX,q.y-topY);});ctx.stroke();} ctx.beginPath();wps.forEach((w,i)=>{const p=scr(w.north_m,w.east_m);i?ctx.lineTo(p.x,p.y):ctx.moveTo(p.x,p.y);});
  ctx.strokeStyle='#7c3aed';ctx.lineWidth=3;ctx.setLineDash([8,5]);ctx.stroke();ctx.setLineDash([]);
  for(const w of wps){const p=scr(w.north_m,w.east_m);ctx.beginPath();ctx.arc(p.x,p.y,7,0,Math.PI*2);ctx.fillStyle='#ffcc00';ctx.fill();ctx.strokeStyle='#000';ctx.lineWidth=2;ctx.stroke();}
  const po=scr(own.north_m,own.east_m);ctx.beginPath();ctx.arc(po.x,po.y,9,0,Math.PI*2);ctx.fillStyle='#00e5ff';ctx.fill();ctx.strokeStyle='#000';ctx.lineWidth=2;ctx.stroke();
  ctx.fillStyle='rgba(255,255,255,0.9)';ctx.fillRect(8,6,640,24);ctx.fillStyle='#000';ctx.font='bold 14px monospace';ctx.fillText('Scenario polys (red=land sent to Rust/3D) + A* route',14,23);
}
for(let ty=ty0;ty<=ty1;ty++)for(let tx=tx0;tx<=tx1;tx++){
  const im=new Image();im.crossOrigin='anonymous';im._x=tx*256-leftX;im._y=ty*256-topY;
  im.onload=()=>{draw();if(++loaded>=total)window._done=true;};im.src='https://t2.openseamap.org/tile/'+z+'/'+tx+'/'+ty+'.png';imgs.push(im);
}
setInterval(draw,1500);setTimeout(()=>{window._done=true;},20000);
</script></body></html>`;
  const htmlPath = `${tmpDir}/diag_overlay_${s.id}.html`;
  fs.writeFileSync(htmlPath, html);
  if (s.id === ids[0]) globalThis.__browser = await chromium.launch({ executablePath: 'C:/Users/Administrator/AppData/Local/ms-playwright/chromium_headless_shell-1259/chrome-headless-shell-win64/chrome-headless-shell.exe', headless: true, proxy: { server: process.env.HTTPS_PROXY || process.env.https_proxy || 'http://127.0.0.1:3541' }, args: ['--ignore-certificate-errors'] });
  const page = await globalThis.__browser.newPage({ viewport: { width: 1100, height: 1100 }, ignoreHTTPSErrors: true });
  page.on('pageerror', (e) => console.log('HTML ERR', e.message));
  await page.goto('file:///' + htmlPath);
  await page.waitForFunction(() => window._done === true, null, { timeout: 45000 }).catch(() => {});
  await page.waitForTimeout(1200);
  await page.screenshot({ path: `reports/diag_${s.id}_overlay.png` });
  await page.close();
  console.log('saved reports/diag_' + s.id + '_overlay.png');
}
await globalThis.__browser.close();
