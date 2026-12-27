#!/usr/bin/env node
/**
 * HIL Autopilot process (runs in a SEPARATE OS process from the ship plant).
 *
 * Hardware-in-the-loop contract:
 *   IN  (UDP datagram, UTF-8 JSON envelope):
 *       { type:'reset', seq, reset:{ origin, waypoints, no_go, cruise_speed_ms, config, policy, perception } }
 *       { type:'tick', seq, ts_ms, dt_s, link_ok, cruise_speed_ms, visibility_nm, own, lines? | raw_plots? }
 *   OUT (UDP datagram, ASCII NMEA sentence encoded by Rust `build_sentence`):
 *       $PMACT,<rudder_deg>,<thrust_pct>,<failsafe>,<seq>*<XOR>\r\n
 *
 * This process contains NO scenario generator, NO target ground truth and NO
 * physics model. It only executes the Rust marine-autonomy WASM bridge:
 *   NMEA0183/N2K -> SensorFeed -> TrackManager -> PolicyBridge/SimplexShield
 * or Ethernet raw-plots -> TrackManager -> PolicyBridge/SimplexShield.
 */
import dgram from 'node:dgram';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const args = process.argv.slice(2);
function argVal(flag, def) {
  const i = args.indexOf(flag);
  return i >= 0 && args[i + 1] ? args[i + 1] : def;
}
const PORT = Number(argVal('--port', 19320));
const HOST = argVal('--host', '127.0.0.1');
const PERC_MODE = argVal('--mode', 'nmea'); // 'nmea' | 'raw_plots'
const WASM_PATH = path.resolve(__dirname, '../src/bridge.wasm');

const wasmBytes = fs.readFileSync(WASM_PATH);
const { instance } = await WebAssembly.instantiate(wasmBytes, {});
const ex = instance.exports;
const enc = new TextEncoder();
const dec = new TextDecoder();

function wasmReq(obj) {
  const bytes = enc.encode(JSON.stringify(obj));
  if (bytes.length > ex.in_cap()) throw new Error(`request too large: ${bytes.length}`);
  new Uint8Array(ex.memory.buffer, ex.in_ptr(), bytes.length).set(bytes);
  const n = ex.call_handle(bytes.length);
  return JSON.parse(dec.decode(new Uint8Array(ex.memory.buffer, ex.out_ptr(), n)));
}

const defaultPolicy = { enabled: true, use_shield: true, mode: 1, replan_every: 2, shield_min_cpa_m: 45, shield_hold_ms: 8000 };

function initAutopilot(resetOverride) {
  const reset = resetOverride ?? {
    origin: [30.0, 120.0],
    waypoints: [[30.0, 120.0], [30.005, 120.0]],
    no_go: [],
    cruise_speed_ms: 4.5,
    config: { dt_s: 0.1 },
    policy: defaultPolicy,
    perception: { mode: PERC_MODE, gate_m: 85, max_age_ms: 16000, vel_window_ms: 10000 },
  };
  const r = wasmReq({ type: 'reset', ...reset });
  return r;
}

initAutopilot();

const sock = dgram.createSocket('udp4');
let rxCount = 0, txCount = 0, stepCount = 0, shieldInterv = 0, lastTracks = 0, badFrames = 0;
let maxProcMs = 0, sumProcMs = 0;

sock.on('message', (buf, rinfo) => {
  let msg;
  try { msg = JSON.parse(buf.toString('utf8')); } catch { return; }
  const seq = Number(msg.seq ?? 0);

  if (msg.type === 'reset') {
    const r = initAutopilot(msg.reset);
    const cmdEnc = wasmReq({ type: 'encode_actuator_cmd', rudder_deg: 0, thrust_pct: 0, failsafe: false, seq });
    sock.send(cmdEnc.act + '\r\n', rinfo.port, rinfo.address);
    txCount++;
    process.send?.({ type: 'reset_ack', ok: r.ok !== false });
    return;
  }

  const t0 = performance.now();
  const body = {
    type: 'step',
    ts_ms: Number(msg.ts_ms ?? 0),
    dt_s: Number(msg.dt_s ?? 0.1),
    link_ok: msg.link_ok !== false,
    cruise_speed_ms: Number(msg.cruise_speed_ms ?? 4.5),
    visibility_nm: Number(msg.visibility_nm ?? 10),
    own: msg.own ?? {},
    observations: [],
    ...(PERC_MODE === 'nmea' ? { io_lines: Array.isArray(msg.lines) ? msg.lines : [] } : { raw_plots: Array.isArray(msg.raw_plots) ? msg.raw_plots : [] }),
  };
  const resp = wasmReq(body);
  const procMs = performance.now() - t0;
  stepCount++;
  sumProcMs += procMs;
  if (procMs > maxProcMs) maxProcMs = procMs;
  if (resp.shield_intervention_count) shieldInterv = resp.shield_intervention_count;
  if (typeof resp.perc_tracks === 'number') lastTracks = resp.perc_tracks;
  if (typeof resp.perc_sentences_bad === 'number') badFrames = resp.perc_sentences_bad;

  const cmdEnc = wasmReq({
    type: 'encode_actuator_cmd',
    rudder_deg: resp.failsafe ? 0 : Number(resp.rudder_deg ?? 0),
    thrust_pct: resp.failsafe ? 0 : Number(resp.thrust_pct ?? 50),
    failsafe: !!resp.failsafe,
    seq,
  });
  sock.send(cmdEnc.act + '\r\n', rinfo.port, rinfo.address);
  txCount++;
});

sock.on('error', (err) => {
  console.error('[hil-autopilot] socket error:', err.message);
});

sock.bind(PORT, HOST, () => {
  const actualPort = sock.address().port;
  console.log(`[hil-autopilot] listening udp://${HOST}:${actualPort} mode=${PERC_MODE} pid=${process.pid}`);
  if (process.send) process.send({ type: 'ready', port: actualPort, pid: process.pid });
});

process.on('SIGTERM', () => { try { sock.close(); } catch {} process.exit(0); });
process.on('SIGINT', () => { try { sock.close(); } catch {} process.exit(0); });
setInterval(() => {
  // Expose lightweight internal health counters on stdout for the test harness
}, 60000).unref();
