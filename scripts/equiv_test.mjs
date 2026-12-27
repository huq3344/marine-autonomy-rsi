// Verify WASM NDJSON responses match native lab_autopilot TCP server byte-for-byte.
import fs from 'node:fs';
import net from 'node:net';
import { spawn } from 'node:child_process';

const root = 'C:/Users/Administrator/Downloads/marine-autonomy-rsi';
const exe = 'C:/Users/Administrator/Downloads/openpilot-1.0/marine-autonomy/target/l5_dev/release/lab_autopilot.exe';
const port = 19447;
const proc = spawn(exe, [`--port=${port}`], { stdio: ['ignore', 'ignore', 'pipe'] });
await new Promise((r) => setTimeout(r, 1200));

const sock = new net.Socket();
sock.setNoDelay(true);
let buf = '';
const q = [];
sock.on('data', (d) => {
  buf += d.toString('utf8');
  let i;
  while ((i = buf.indexOf('\n')) >= 0) {
    const line = buf.slice(0, i); buf = buf.slice(i + 1);
    q.shift()?.(line);
  }
});
sock.connect(port, '127.0.0.1');
await new Promise((r) => sock.once('connect', r));
function tcp(obj) {
  return new Promise((resolve, reject) => {
    q.push(resolve);
    sock.write(JSON.stringify(obj) + '\n');
    setTimeout(() => reject(new Error('timeout')), 10000);
  });
}

const wasmMod = await WebAssembly.compile(fs.readFileSync(`${root}/src/bridge.wasm`));
const inst = await WebAssembly.instantiate(wasmMod, {});
const ex = inst.exports;
const enc = new TextEncoder(), dec = new TextDecoder();
function wasm(obj) {
  const bytes = enc.encode(JSON.stringify(obj));
  new Uint8Array(ex.memory.buffer, ex.in_ptr(), bytes.length).set(bytes);
  const n = ex.call_handle(bytes.length);
  return dec.decode(new Uint8Array(ex.memory.buffer, ex.out_ptr(), n));
}

const gene = {
  profile: 'baseline', safe_radius_m: 150, cpa_horizon_s: 60, min_dwell_ms: 3000,
  max_rudder_deg: 35, max_rudder_rate_deg_s: 20, max_thrust_pct: 100, max_thrust_rate_pct_s: 80,
  heading_kp: 2.133, thrust_kp: 36.538, thrust_base_pct: 76, dt_s: 0.1,
  nogo_guard_m: 33.136, clearance_pref_m: 64.99, wp_capture_m: 28.075, wp_pass_margin_m: 13.228,
  xte_lead_m: 83.18, xte_max_corr_deg: 26.007, rule_side_penalty: 23.884,
  loiter_enter_m: 60.718, loiter_min_spd_m: 17.89, loiter_gain: 0.124, final_direct_bearing_m: 78.368,
};
const reset = {
  type: 'reset', origin: [31.0, 122.0],
  waypoints: [[31.0, 122.0], [31.004, 122.003], [31.009, 122.001]],
  no_go: [[[31.001, 122.002], [31.002, 122.003], [31.002, 122.0015], [31.001, 122.001]]],
  cruise_speed_ms: 5.2, config: gene,
};

let mismatches = 0, total = 0;
let lat = 31.0, lon = 122.0;
for (let i = 0; i < 300; i++) {
  if (i === 0 || i === 150) {
    if (i === 150) ex.reset_server_state();
    const a = await tcp(reset), b = wasm(reset);
    total++; if (a !== b) { mismatches++; console.log('reset mismatch', a.slice(0,120), b.slice(0,120)); }
  }
  const step = {
    type: 'step', ts_ms: i * 100, dt_s: 0.1, link_ok: i % 97 !== 50, cruise_speed_ms: 5.2, visibility_nm: 5,
    own: { lat: lat += 0.000002, lon: lon += 0.000003, heading_deg: 35 + i * 0.3, cog_deg: 36 + i * 0.3, sog_ms: 4.5, stw_ms: 4.6, rudder_deg: Math.sin(i * 0.1) * 5, gnss_valid: i % 80 !== 20 },
    observations: i % 3 === 0 ? [{ source: 'ais', mmsi: 413000001, lat: 31.002 + i * 0.000001, lon: 122.003, sog_ms: 3.2, cog_deg: 210, heading_deg: 212, confidence: 0.95 }] : [],
  };
  const a = await tcp(step), b = wasm(step);
  total++;
  if (a !== b) {
    mismatches++;
    if (mismatches <= 3) console.log('step mismatch at', i, '\nTCP :', a, '\nWASM:', b);
  }
}
sock.destroy(); proc.kill();
console.log(JSON.stringify({ total, mismatches, identical: mismatches === 0 }));
if (mismatches > 0) process.exit(1);
