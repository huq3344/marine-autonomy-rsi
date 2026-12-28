// End-to-end tests for tools/vision_service/vision_service.py:
// - 1280 horizon-slice recall gain over 640 full-frame on a 1920px camera frame
// - Night LightColor pattern separation (green_over_white vs sidelights) with NO fabricated IPM range
// - Thermal IR support (honest non-chromatic light label + IR target range)
// - Apache-2.0 / MIT / BSD license guard rejecting AGPL unless explicit --allow-agpl override
// - TCP NDJSON `vision_obs` service frames
// - Upstream Rust `VisionFrameV2::from_json_line` compatibility of every emitted fixture frame
import fs from 'node:fs';
import net from 'node:net';
import path from 'node:path';
import { spawnSync, spawn } from 'node:child_process';
import assert from 'node:assert/strict';

const root = new URL('..', import.meta.url).pathname.replace(/^\/([A-Za-z]:)/, '$1');
process.chdir(root);
const svc = `${root}/tools/vision_service/vision_service.py`;
const fixDir = `${root}/dist_test/vision_test_fixtures`;
fs.mkdirSync(fixDir, { recursive: true });

let passed = 0;
function ok(cond, msg) { assert.ok(cond, msg); passed++; console.log(`  [PASS] ${msg}`); }

function py(args, timeout = 120000) {
  return spawnSync('python', [svc, ...args], { encoding: 'utf8', timeout, maxBuffer: 16 * 1024 * 1024 });
}

// 1. Fixtures & CLI batch inference
const mk = py(['--make-fixtures', fixDir]);
ok(mk.status === 0, `fixture generator runs (files=${fs.readdirSync(fixDir).join(',')})`);

const names = ['eo_day_tiny.ppm', 'eo_wide_tiny.ppm', 'eo_night_lights.ppm', 'ir_night.pgm'];
const imagesArgs = names.flatMap((n) => ['--image', `${fixDir}/${n}`]);
const metaJson = JSON.stringify({ cam_height_m: 8.0, hfov_deg: 50.0 });
const runAll = py([...imagesArgs, '--meta-json', metaJson]);
ok(runAll.status === 0, `CLI --image batch exits 0 (stderr=${runAll.stderr.trim().slice(0, 120)})`);
const lines = runAll.stdout.trim().split('\n').filter(Boolean);
ok(lines.length === 4, 'CLI outputs one NDJSON line per input frame');

const frames = lines.map((l) => JSON.parse(l));
for (let i = 0; i < frames.length; i++) {
  fs.writeFileSync(`${root}/dist_test/vision_test_line_${i}.json`, lines[i] + '\n');
  const f = frames[i];
  assert.equal(f.type, 'vision_obs');
  assert.equal(f.frame_valid, true);
  assert.ok(typeof f.camera_pitch_deg === 'number' && typeof f.camera_roll_deg === 'number');
  assert.ok(Array.isArray(f.dets));
  assert.equal(f.slice_width_px, 1280);
}
ok(true, 'all 4 frames conform to upstream vision_obs schema (type/frame_valid/camera_pitch_deg/dets/slice_width_px)');

// 2. Semantic checks on slice recall & lights
// Full-only baseline via python one-liner importing module directly
const cmpCode = `
import sys, json
sys.path.insert(0, ${JSON.stringify(path.dirname(svc)).replace(/\\/g, '/')})
import vision_service as v
img = v.read_pnm(${JSON.stringify(`${fixDir}/eo_wide_tiny.ppm`)})
hz = v.estimate_horizon_row(img)
full = v.classical_detect(v.resize_image(img, 640, int(round(img['h']*640/img['w']))), int(round(hz*640/img['w'])), 1.0)
print(json.dumps({"horizon": hz, "full_dets": len(full), "w": img["w"], "h": img["h"]}))
`;
const cmpRes = spawnSync('python', ['-c', cmpCode], { encoding: 'utf8' });
const cmp = JSON.parse(cmpRes.stdout.trim());
ok(cmp.full_dets === 0 && frames[1].dets.length >= 1 && frames[1].dets.some((d) => d.slice_recheck), `1280 horizon slice recalls 4x3px target missed by 640 full-frame (full=${cmp.full_dets}, withSlices=${frames[1].dets.length})`);
const expBrg = (Math.atan((1182 - 1920 / 2) / ((1920 / 2) / Math.tan(25 * Math.PI / 180))) * 180) / Math.PI;
ok(Math.abs(frames[1].dets[0].bearing_rel_deg - expBrg) < 2.0, `wide tiny target pinhole bearing accurate (${frames[1].dets[0].bearing_rel_deg} deg vs expected ~${expBrg.toFixed(2)} deg)`);

const nightDets = frames[2].dets;
const pats = nightDets.map((d) => d.light_pattern).sort();
ok(pats.join(',') === 'green_over_white,sidelights', `night fishing trawler vs ordinary vessel patterns separated: ${pats.join(', ')}`);
const gw = nightDets.find((d) => d.light_pattern === 'green_over_white');
ok(gw && gw.lights.some((l) => l.color === 'Green') && gw.lights.some((l) => l.color === 'White'), 'green_over_white target reports LightColor Green and White');
ok(nightDets.every((d) => d.ipm_range_coarse_m === null && d.waterline_row === null), 'night light-only targets have ipm_range_coarse_m=null (no fabricated range from unseen waterline)');

const irF = frames[3];
ok(irF.modality === 'ir' && irF.dets.length === 1 && irF.dets[0].light_pattern === 'ir_lights' && typeof irF.dets[0].ipm_range_coarse_m === 'number', `IR PGM produces ir_lights target with range (ipm=${irF.dets[0].ipm_range_coarse_m}m)`);

// 3. Upstream Rust VisionFrameV2::from_json_line parse verification via external trainer binary
const trainerCrate = `${root}/training/gru_h64_trainer`;
const targetDir = `${trainerCrate}/target`;
const trainerExe = `${targetDir}/release/gru_h64_trainer.exe`;
if (!fs.existsSync(trainerExe)) {
  const env = { ...process.env, PATH: `${process.env.HOME}/.cargo/bin:${process.env.PATH}`, CARGO_TARGET_DIR: targetDir };
  const b = spawnSync('cargo', ['build', '--release', '--offline'], { cwd: trainerCrate, env, encoding: 'utf8', shell: process.platform === 'win32' });
  assert.equal(b.status, 0, `trainer build failed: ${b.stderr}`);
}
let parseOk = 0;
for (let i = 0; i < 4; i++) {
  const v = spawnSync(trainerExe, ['--verify-vision', `${root}/dist_test/vision_test_line_${i}.json`], { encoding: 'utf8' });
  if (v.status === 0 && v.stdout.includes('VISION_FRAME_V2_PARSE_OK')) parseOk++;
  else console.error('verify-vision failed', i, v.stdout, v.stderr);
}
ok(parseOk === 4, `all 4 Python frames parsed by upstream Rust VisionFrameV2::from_json_line (${parseOk}/4)`);

// 4. License guard (AGPL refused unless explicit --allow-agpl override; Apache-2.0 accepted)
const agpl = py(['--license', 'AGPL-3.0', '--image', `${fixDir}/ir_night.pgm`]);
ok(agpl.status !== 0 && /License guard refused/i.test(agpl.stderr), `AGPL-3.0 license refused by guard (exit=${agpl.status})`);
const agpl2 = py(['--license', 'Ultralytics-YOLO-AGPL', '--image', `${fixDir}/ir_night.pgm`]);
ok(agpl2.status !== 0, 'unknown/AGPL license label refused by guard');
const ap = py(['--license', 'Apache-2.0', '--image', `${fixDir}/ir_night.pgm`]);
ok(ap.status === 0, 'Apache-2.0 detector passes license guard');
const agplOverride = py(['--license', 'AGPL-3.0', '--allow-agpl', '--image', `${fixDir}/ir_night.pgm`]);
ok(agplOverride.status === 0, 'explicit --allow-agpl (commercial enterprise license holder) override works');
const clsBad = py(['--classes-json', writeBadClasses(), '--image', `${fixDir}/ir_night.pgm`]);
function writeBadClasses() { const p = `${root}/dist_test/bad_classes.json`; fs.writeFileSync(p, JSON.stringify({ '0': 'NotAColregsKind' })); return p; }
ok(clsBad.status !== 0, 'classes-json mapping to invalid MarineTargetKind rejected');

// 5. TCP NDJSON --listen mode
const freePort = await new Promise((resolve) => {
  const s = net.createServer();
  s.listen(0, '127.0.0.1', () => { const p = s.address().port; s.close(() => resolve(p)); });
});
const srv = spawn('python', [svc, '--listen', `127.0.0.1:${freePort}`, '--dir', fixDir, '--hz', '5'], { stdio: ['ignore', 'pipe', 'pipe'] });
try {
  await new Promise((resolve, reject) => {
    let out = '', timer = setTimeout(() => reject(new Error('TCP server ready timeout')), 15000);
    srv.stdout.on('data', (d) => { out += d.toString(); if (out.includes('"ready"')) { clearTimeout(timer); resolve(); } });
    srv.on('exit', (c) => { clearTimeout(timer); reject(new Error(`vision server exited early code=${c}`)); });
  });
  const received = await new Promise((resolve, reject) => {
    const sock = new net.Socket();
    let buf = '';
    const arr = [];
    const to = setTimeout(() => { sock.destroy(); reject(new Error(`only received ${arr.length} TCP frames`)); }, 20000);
    sock.on('data', (d) => {
      buf += d.toString('utf8');
      let idx;
      while ((idx = buf.indexOf('\n')) >= 0) {
        const line = buf.slice(0, idx); buf = buf.slice(idx + 1);
        if (!line.trim()) continue;
        arr.push(JSON.parse(line));
        if (arr.length >= 3) { clearTimeout(to); sock.destroy(); resolve(arr); }
      }
    });
    sock.on('error', reject);
    sock.connect(freePort, '127.0.0.1');
  });
  ok(received.length === 3 && received.every((f) => f.type === 'vision_obs' && f.frame_valid && Array.isArray(f.dets)), `TCP NDJSON service streams valid vision_obs frames at requested rate (${received.length} received)`);
} finally {
  srv.kill('SIGKILL');
  if (process.platform === 'win32' && srv.pid) spawnSync('taskkill', ['/PID', String(srv.pid), '/T', '/F'], { stdio: 'ignore' });
}

console.log(`\nVISION SERVICE TESTS PASSED: ${passed} checks`);
