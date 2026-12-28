//! Native shipboard control daemon prototype with:
//!  - drift-free periodic loop scheduling + measured interval/jitter/deadline stats
//!  - independent watchdog supervisor thread (trips even if control thread blocks/deadlocks)
//!    that directly emits NMEA emergency stop packets over UDP and latches safe state
//!  - SHA-256 model package verification gate before entering closed loop (rejects tampered packages)
//!  - UDP NMEA 0183 closed loop (receives RMC/HDT from vessel/simulator, sends $PMRSI actuator commands)

use std::net::{UdpSocket, ToSocketAddrs};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use crate::loop_stats::{LoopStatsCollector, stats_to_json};
use crate::model_pkg::{load_verified_model_package, ModelPackage};
use crate::nmea::{encode_actuator_cmd, encode_own_nmea, encode_rsa, norm_deg, parse_actuator_cmd, parse_hdt, parse_rmc, parse_rsa, wrap_pi_deg, OwnShipNav};
use marine_autonomy::io::json::parse_json;

fn jstr(s: &str) -> String {
    let mut out = String::from("\"");
    for ch in s.chars() {
        match ch { '"' => out.push_str("\\\""), '\\' => out.push_str("\\\\"), '\n' => out.push_str("\\n"), '\r' => out.push_str("\\r"), '\t' => out.push_str("\\t"), c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)), c => out.push(c) }
    }
    out.push('"');
    out
}

#[derive(Debug, Clone)]
pub struct DaemonConfig {
    pub local_bind: String,
    pub peer_addr: String,
    pub hz: f64,
    pub duration_s: f64,
    pub heading_setpoint_deg: f64,
    pub package_dir: PathBuf,
    pub expected_model_id: String,
    pub heartbeat_timeout_ms: u64,
    pub sensor_timeout_ms: u64,
    /// If set: at this sim time [s] the control thread deliberately blocks for `fault_stall_ms` to test watchdog.
    pub inject_stall_at_s: Option<f64>,
    pub fault_stall_ms: u64,
    /// true = run verified PolicyBridge (exact wasm/src/lib.rs policy+shield+autopilot) in-process;
    /// false = legacy PD-gain chassis self-test mode.
    pub use_policy_bridge: bool,
    /// Run policy forward every N daemon ticks (20 Hz daemon with divisor 2 = 10 Hz policy cadence, dt_s=0.1s).
    pub policy_decision_divisor: u32,
    /// Cruise / target speed m/s forwarded to bridge step request.
    pub cruise_speed_ms: f64,
}

#[derive(Debug, Clone)]
pub struct DaemonRunResult {
    pub model_package_verified: bool,
    pub refused_closed_loop: bool,
    pub model_id: String,
    pub model_sha256_verified: String,
    pub cycles_executed: usize,
    pub nmea_rx_packets: usize,
    pub nmea_checksum_bad: usize,
    pub commands_sent: usize,
    pub normal_mode_cmd_sent: usize,
    pub emergency_mode_cmd_sent: usize,
    pub watchdog_tripped: bool,
    pub watchdog_trip_reason: String,
    /// Lateness of watchdog reaction beyond configured budget, in ms (wall-measured on supervisor thread).
    pub watchdog_trip_delay_beyond_budget_ms: Option<f64>,
    pub stall_injected: bool,
    pub failsafe_still_latched_after_stall: bool,
    pub min_interval_ms: f64,
    pub loop_stats_json: String,
    pub boundary_note: &'static str,
    pub control_law: String,
    pub bridge_build_id: String,
    pub policy_enabled_reported: bool,
    pub policy_mode_reported: i64,
    pub gru_loaded_reported: bool,
    pub policy_steps: usize,
    pub policy_max_call_ms: f64,
    pub policy_mean_call_ms: f64,
    pub policy_shield_interventions: i64,
    pub policy_bridge_failsafe_ticks: usize,
    pub policy_last_desired_hdg_deg: f64,
    pub policy_last_wp_index: i64,
    pub policy_last_perc_tracks: i64,
    pub policy_mode2_cmd_sent: usize,
    pub policy_gru_enabled_ticks: usize,
    pub policy_l0_guard_ticks: usize,
    pub policy_mlp_probe_ok: bool,
}

impl DaemonRunResult {
    pub fn to_json(&self) -> String {
        let delay = match self.watchdog_trip_delay_beyond_budget_ms { Some(v) => format!("{:.2}", v), None => "null".into() };
        format!(
            "{{\"model_package_verified\":{},\"refused_closed_loop\":{},\"model_id\":{},\"model_sha256_verified\":{},\"cycles_executed\":{},\"nmea_rx_packets\":{},\"nmea_checksum_bad\":{},\"commands_sent\":{},\"normal_mode_cmd_sent\":{},\"emergency_mode_cmd_sent\":{},\"watchdog_tripped\":{},\"watchdog_trip_reason\":{},\"watchdog_trip_delay_beyond_budget_ms\":{},\"stall_injected\":{},\"failsafe_still_latched_after_stall\":{},\"min_interval_ms\":{:.3},\"loop_stats\":{},\"boundary_note\":{},\"control_law\":{},\"bridge_build_id\":{},\"policy_enabled_reported\":{},\"policy_mode_reported\":{},\"gru_loaded_reported\":{},\"policy_steps\":{},\"policy_max_call_ms\":{:.3},\"policy_mean_call_ms\":{:.3},\"policy_shield_interventions\":{},\"policy_bridge_failsafe_ticks\":{},\"policy_last_desired_hdg_deg\":{:.2},\"policy_last_wp_index\":{},\"policy_last_perc_tracks\":{},\"policy_mode2_cmd_sent\":{},\"policy_gru_enabled_ticks\":{},\"policy_l0_guard_ticks\":{},\"policy_mlp_probe_ok\":{}}}",
            self.model_package_verified, self.refused_closed_loop, jstr(&self.model_id), jstr(&self.model_sha256_verified),
            self.cycles_executed, self.nmea_rx_packets, self.nmea_checksum_bad, self.commands_sent, self.normal_mode_cmd_sent, self.emergency_mode_cmd_sent,
            self.watchdog_tripped, jstr(&self.watchdog_trip_reason), delay, self.stall_injected, self.failsafe_still_latched_after_stall,
            self.min_interval_ms, self.loop_stats_json, jstr(self.boundary_note),
            jstr(&self.control_law), jstr(&self.bridge_build_id), self.policy_enabled_reported, self.policy_mode_reported,
            self.gru_loaded_reported, self.policy_steps, self.policy_max_call_ms, self.policy_mean_call_ms,
            self.policy_shield_interventions, self.policy_bridge_failsafe_ticks, self.policy_last_desired_hdg_deg,
            self.policy_last_wp_index, self.policy_last_perc_tracks, self.policy_mode2_cmd_sent,
            self.policy_gru_enabled_ticks, self.policy_l0_guard_ticks, self.policy_mlp_probe_ok
        )
    }
}

const BOUNDARY_DAEMON: &str = "Measured on native process threads and OS UDP loopback on non-RTOS Windows. PolicyBridge mode runs the exact Rust policy/shield/perception code natively in-process, but still requires target RTOS hardware HIL and sea-trial validation.";

/// Extract a raw JSON array or object slice (balanced brackets, string-literal aware) by top-level key.
pub fn extract_json_container_slice<'a>(src: &'a str, key: &str) -> Option<&'a str> {
    let pat = format!("\"{}\"", key);
    let mut pos = src.find(&pat)?;
    pos += pat.len();
    let rest = &src[pos..];
    let colon = rest.find(':')?;
    let after = &rest[colon + 1..];
    let ws_off = after.len() - after.trim_start().len();
    let start_rel = pos + colon + 1 + ws_off;
    let open_ch = *src.as_bytes().get(start_rel)? as char;
    let close_ch = match open_ch { '[' => ']', '{' => '}', _ => return None };
    let mut depth = 0usize;
    let mut in_str = false;
    let mut esc = false;
    for (i, ch) in src[start_rel..].char_indices() {
        if in_str {
            if esc { esc = false; }
            else if ch == '\\' { esc = true; }
            else if ch == '"' { in_str = false; }
            continue;
        }
        if ch == '"' { in_str = true; continue; }
        if ch == open_ch { depth += 1; }
        else if ch == close_ch {
            if depth == 0 { return None; }
            depth -= 1;
            if depth == 0 { return Some(&src[start_rel..start_rel + i + ch.len_utf8()]); }
        }
    }
    None
}

fn heading_control_rudder(nav: &OwnShipNav, r_rate_deg_s: f64, setpoint_deg: f64, model: &ModelPackage) -> f64 {
    // Verified model package weights parameterize controller gains so integrity gate is on the live control path.
    let w0 = model.weights.get(0).copied().unwrap_or(1.0) as f64;
    let w1 = model.weights.get(1).copied().unwrap_or(1.0) as f64;
    let w0 = w0.abs().clamp(0.2, 4.0);
    let w1 = w1.abs().clamp(0.2, 4.0);
    let kp = 1.6 * w0;
    let kd = 2.2 * w1;
    let err = wrap_pi_deg(setpoint_deg - nav.heading_deg);
    (kp * err - kd * r_rate_deg_s).clamp(-30.0, 30.0)
}

pub fn run_daemon_once(cfg: &DaemonConfig) -> DaemonRunResult {
    let base = DaemonRunResult {
        model_package_verified: false, refused_closed_loop: false, model_id: String::new(), model_sha256_verified: String::new(),
        cycles_executed: 0, nmea_rx_packets: 0, nmea_checksum_bad: 0, commands_sent: 0, normal_mode_cmd_sent: 0, emergency_mode_cmd_sent: 0,
        watchdog_tripped: false, watchdog_trip_reason: String::new(), watchdog_trip_delay_beyond_budget_ms: None,
        stall_injected: false, failsafe_still_latched_after_stall: false, min_interval_ms: 0.0,
        loop_stats_json: "{\"n_intervals\":0}".into(), boundary_note: BOUNDARY_DAEMON,
        control_law: if cfg.use_policy_bridge { "PolicyBridge_native_dispatch_line".into() } else { "PD_gain_chassis_test".into() },
        bridge_build_id: String::new(), policy_enabled_reported: false, policy_mode_reported: -1, gru_loaded_reported: false,
        policy_steps: 0, policy_max_call_ms: 0.0, policy_mean_call_ms: 0.0, policy_shield_interventions: 0,
        policy_bridge_failsafe_ticks: 0, policy_last_desired_hdg_deg: 0.0, policy_last_wp_index: 0,
        policy_last_perc_tracks: 0, policy_mode2_cmd_sent: 0,
        policy_gru_enabled_ticks: 0, policy_l0_guard_ticks: 0, policy_mlp_probe_ok: false,
    };

    // 1) Model package verification BEFORE socket control loop is allowed to run
    let model = match load_verified_model_package(&cfg.package_dir, Some(&cfg.expected_model_id)) {
        Ok(m) => m,
        Err(e) => {
            // Fail closed: refuse normal closed loop and send one explicit safe-stop packet to peer if reachable
            if let Ok(s) = UdpSocket::bind("0.0.0.0:0") { let _ = s.send_to(encode_actuator_cmd(0.0, 0.0, 1, 0).as_bytes(), &cfg.peer_addr); }
            let mut r = base;
            r.refused_closed_loop = true;
            r.watchdog_trip_reason = format!("model_package_rejected: {:?}", e);
            r.emergency_mode_cmd_sent = 1;
            return r;
        }
    };

    // 1b) If policy bridge mode requested, load verified bridge_reset.json into native PolicyBridge in-process.
    let mut pb_build_id = String::new();
    let mut pb_enabled = false;
    let mut pb_mode = -1i64;
    let mut pb_gru_loaded = false;
    let mut pb_mlp_probe_ok = false;
    let mut init_lat = 30.0_f64;
    let mut init_lon = 122.0_f64;
    if cfg.use_policy_bridge {
        let reset_json = match model.policy_reset_json.as_ref().filter(|s| !s.trim().is_empty()) {
            Some(rj) => rj.clone(),
            None => {
                if let Ok(s) = UdpSocket::bind("0.0.0.0:0") { let _ = s.send_to(encode_actuator_cmd(0.0, 0.0, 1, 0).as_bytes(), &cfg.peer_addr); }
                let mut r = base; r.refused_closed_loop = true;
                r.watchdog_trip_reason = "policy_reset_missing_in_verified_package".into();
                r.emergency_mode_cmd_sent = 1;
                return r;
            }
        };
        let resp = bridge_native_host::native_bridge_reset(&reset_json);
        let ok = parse_json(&resp).map(|j| j.bool_or("ok", false)).unwrap_or(false);
        if !ok {
            if let Ok(s) = UdpSocket::bind("0.0.0.0:0") { let _ = s.send_to(encode_actuator_cmd(0.0, 0.0, 1, 0).as_bytes(), &cfg.peer_addr); }
            let mut r = base; r.refused_closed_loop = true;
            r.watchdog_trip_reason = format!("bridge_reset_failed: {}", &resp[..resp.len().min(160)]);
            r.emergency_mode_cmd_sent = 1;
            return r;
        }
        if let Ok(bi) = parse_json(&bridge_native_host::native_bridge_call("{\"type\":\"build_info\"}")) {
            pb_build_id = bi.str_or("bridge_build_id", "").to_string();
        }
        if let Ok(rj) = parse_json(&reset_json) {
            if let Some(orig) = rj.get("origin").and_then(|o| o.as_arr()) {
                if orig.len() >= 2 {
                    if let (Some(la), Some(lo)) = (orig[0].as_f64(), orig[1].as_f64()) { init_lat = la; init_lon = lo; }
                }
            }
        }
        if let Ok(ps) = parse_json(&bridge_native_host::native_bridge_call("{\"type\":\"policy_status\"}")) {
            pb_enabled = ps.bool_or("policy_enabled", false);
            pb_mode = ps.num_or("mode", -1.0) as i64;
            pb_gru_loaded = ps.bool_or("gru_loaded", false);
        }
        if pb_mode == 1 || pb_mode == 3 {
            if let Ok(pr) = parse_json(&bridge_native_host::native_bridge_call("{\"type\":\"policy_probe\",\"ctx\":[0.1,-0.2,0.05,0.3,0.0,0.1,-0.1,0.2,0.0,0.05,0.1,0.0]}")) {
                let n_raw = pr.get("raw").and_then(|a| a.as_arr()).map(|a| a.len()).unwrap_or(0);
                pb_mlp_probe_ok = pr.bool_or("ok", false) && n_raw >= 4;
            }
        }
    }

    let peer: std::net::SocketAddr = match cfg.peer_addr.to_socket_addrs() {
        Ok(mut it) => match it.next() { Some(a) => a, None => return { let mut r = base; r.refused_closed_loop = true; r } },
        Err(_) => { let mut r = base; r.refused_closed_loop = true; return r; },
    };
    let sock = match UdpSocket::bind(&cfg.local_bind) { Ok(s) => s, Err(_) => { let mut r = base; r.refused_closed_loop = true; return r; } };
    let _ = sock.set_nonblocking(true);
    let sup_sock = sock.try_clone().expect("udp socket clone");

    let t0 = Instant::now();
    let now_ms = |t: Instant| -> u64 { t.duration_since(t0).as_millis() as u64 };
    let last_hb = Arc::new(AtomicU64::new(0));
    let last_sensor = Arc::new(AtomicU64::new(0));
    let failsafe = Arc::new(AtomicBool::new(false));
    let stop_flag = Arc::new(AtomicBool::new(false));
    let trip_reason = Arc::new(std::sync::Mutex::new(String::new()));
    let trip_delay_ns = Arc::new(AtomicU64::new(u64::MAX));
    let stall_injected_flag = Arc::new(AtomicBool::new(false));

    // 2) Independent watchdog supervisor thread (5 ms supervision cadence)
    let hb_c = Arc::clone(&last_hb);
    let sn_c = Arc::clone(&last_sensor);
    let fs_c = Arc::clone(&failsafe);
    let stop_c = Arc::clone(&stop_flag);
    let reason_c = Arc::clone(&trip_reason);
    let delay_c = Arc::clone(&trip_delay_ns);
    let hb_to = cfg.heartbeat_timeout_ms;
    let sn_to = cfg.sensor_timeout_ms;
    let sup_handle = thread::spawn(move || {
        let start = Instant::now();
        let mut seq: u64 = 900_000;
        while !stop_c.load(Ordering::Acquire) {
            let now = start.elapsed().as_millis() as u64;
            let last = hb_c.load(Ordering::Relaxed);
            let last_sn = sn_c.load(Ordering::Relaxed);
            let hb_gap = now.saturating_sub(last);
            let sn_gap = now.saturating_sub(last_sn);
            let reason_opt = if hb_gap > hb_to {
                Some((format!("control_heartbeat_timeout gap_ms={} budget_ms={}", hb_gap, hb_to), hb_gap - hb_to))
            } else if sn_gap > sn_to {
                Some((format!("navigation_input_timeout gap_ms={} budget_ms={}", sn_gap, sn_to), sn_gap - sn_to))
            } else { None };
            if let Some((r, over_ms)) = reason_opt {
                if !fs_c.swap(true, Ordering::AcqRel) {
                    seq += 1;
                    let emergency = encode_actuator_cmd(0.0, 0.0, 1, seq);
                    for _ in 0..3 { let _ = sup_sock.send_to(emergency.as_bytes(), peer); }
                    if let Ok(mut g) = reason_c.lock() { *g = r; }
                    delay_c.store((over_ms as f64 * 1_000_000.0) as u64, Ordering::Relaxed);
                }
            }
            thread::sleep(Duration::from_millis(5));
        }
    });

    // 3) Hard-beat control loop on current OS thread (drift-free absolute deadlines)
    let period = Duration::from_secs_f64(1.0 / cfg.hz);
    let period_ms = 1000.0 / cfg.hz;
    let mut lc = LoopStatsCollector::new(period_ms);
    let total_cycles = (cfg.duration_s * cfg.hz).round() as usize;
    let mut nav = OwnShipNav { lat_deg: init_lat, lon_deg: init_lon, sog_ms: 0.0, cog_deg: 0.0, heading_deg: 0.0, gnss_valid: true };
    let mut prev_heading = nav.heading_deg;
    let mut prev_hdt_inst: Option<Instant> = None;
    let mut rate_est = 0.0_f64;
    let mut prev_tick: Option<Instant> = None;
    let mut buf = [0u8; 65_536];
    let mut stats = base;
    stats.model_package_verified = true;
    stats.model_id = model.model_id.clone();
    stats.model_sha256_verified = model.weights_sha256.clone();
    stats.bridge_build_id = pb_build_id;
    stats.policy_enabled_reported = pb_enabled;
    stats.policy_mode_reported = pb_mode;
    stats.gru_loaded_reported = pb_gru_loaded;
    stats.policy_mlp_probe_ok = pb_mlp_probe_ok;

    // PolicyBridge closed-loop state (populated by UDP sensor JSON and/or NMEA own-ship updates).
    let mut policy_payload_kv = String::from("\"raw_plots\":[]");
    let mut policy_own_json: String;
    let mut policy_obs_ts_ms: u64 = 0;
    let mut last_stw_ms = nav.sog_ms;
    let mut last_rudder_fb = 0.0_f64;
    let mut rudder_fb_valid = false;
    let mut got_first_sensor = false;
    let mut policy_link_ok_obs = true;
    let mut policy_vis_nm: Option<f64> = None;
    let mut policy_rudder = 0.0_f64;
    let mut policy_thrust = 40.0_f64;
    let mut policy_desired_hdg = 0.0_f64;
    let mut policy_desired_spd = 0.0_f64;
    let mut policy_xte_m = 0.0_f64;
    let mut policy_rule_json = String::from("null");
    let mut policy_perc_tracks_last = 0i64;
    let mut policy_shield_base_last = false;
    let mut policy_limited_last = false;
    let mut bridge_failsafe_flag = false;
    let mut policy_call_ms_sum = 0.0_f64;
    let div = cfg.policy_decision_divisor.max(1) as usize;
    let pol_dt_s = (1.0 / cfg.hz) * div as f64;

    let mut next_tick = Instant::now();
    let run_start = Instant::now();
    for i in 0..total_cycles {
        let wake_target = next_tick;
        let now_inst = Instant::now();
        if wake_target > now_inst { thread::sleep(wake_target - now_inst); }
        let tick = Instant::now();
        next_tick += period;

        // Fault injection: deliberately block control thread (simulating deadlock/blocking policy compute)
        let rel_s = tick.duration_since(run_start).as_secs_f64();
        if let Some(at_s) = cfg.inject_stall_at_s {
            if !stall_injected_flag.load(Ordering::Relaxed) && rel_s >= at_s {
                stall_injected_flag.store(true, Ordering::Relaxed);
                thread::sleep(Duration::from_millis(cfg.fault_stall_ms));
            }
        }

        // Drain UDP datagrams (NMEA lines, possibly CRLF separated or concatenated)
        loop {
            match sock.recv_from(&mut buf) {
                Ok((n, _)) => {
                    stats.nmea_rx_packets += 1;
                    let txt = String::from_utf8_lossy(&buf[..n]);
                    let mut any_valid = false;
                    let mut new_hdt = false;
                    for line in txt.split(['\n', '\r']).map(|l| l.trim()).filter(|l| !l.is_empty()) {
                        if line.starts_with('{') {
                            if let Ok(j) = parse_json(line) {
                                if j.str_or("type", "") == "ship_obs" {
                                    if let Some(o) = j.get("own") {
                                        let lat = o.num_or("lat", nav.lat_deg);
                                        let lon = o.num_or("lon", nav.lon_deg);
                                        let hdg = o.num_or("heading_deg", nav.heading_deg);
                                        let cog = o.num_or("cog_deg", nav.cog_deg);
                                        let sog = o.num_or("sog_ms", nav.sog_ms).max(0.0);
                                        let stw = o.num_or("stw_ms", sog);
                                        let rud = o.num_or("rudder_deg", 0.0);
                                        let gv = o.bool_or("gnss_valid", true);
                                        nav.lat_deg = lat; nav.lon_deg = lon; nav.heading_deg = hdg;
                                        nav.cog_deg = cog; nav.sog_ms = sog; nav.gnss_valid = gv;
                                        last_stw_ms = stw; last_rudder_fb = rud;
                                        if o.get("rudder_deg").is_some() { rudder_fb_valid = true; }
                                    }
                                    if let Some(arr) = extract_json_container_slice(line, "raw_plots") {
                                        policy_payload_kv = format!("\"raw_plots\":{}", arr);
                                    } else if let Some(arr) = extract_json_container_slice(line, "observations") {
                                        policy_payload_kv = format!("\"observations\":{}", arr);
                                    }
                                    policy_link_ok_obs = j.bool_or("link_ok", true);
                                    let vn = j.num_or("visibility_nm", 0.0);
                                    if vn > 0.0 && vn.is_finite() { policy_vis_nm = Some(vn); }
                                    let ts = j.num_or("ts_ms", 0.0);
                                    if ts > 0.0 { policy_obs_ts_ms = ts as u64; }
                                    any_valid = true;
                                }
                            } else {
                                stats.nmea_checksum_bad += 1;
                            }
                        } else if let Some((la, lo, sog, cog, ok)) = parse_rmc(line) {
                            nav.lat_deg = la; nav.lon_deg = lo; nav.sog_ms = sog; nav.cog_deg = cog; nav.gnss_valid = ok; any_valid = true;
                        } else if let Some(h) = parse_hdt(line) {
                            nav.heading_deg = h; any_valid = true; new_hdt = true;
                        } else if let Some(rud) = parse_rsa(line) {
                            last_rudder_fb = rud; rudder_fb_valid = true;
                        } else {
                            stats.nmea_checksum_bad += 1;
                        }
                    }
                    if any_valid { last_sensor.store(now_ms(tick), Ordering::Relaxed); got_first_sensor = true; }
                    if new_hdt {
                        if let Some(prev) = prev_hdt_inst {
                            let dt_h = tick.duration_since(prev).as_secs_f64().max(0.02);
                            let raw_rate = wrap_pi_deg(nav.heading_deg - prev_heading) / dt_h;
                            rate_est = 0.6 * rate_est + 0.4 * raw_rate;
                        }
                        prev_hdt_inst = Some(tick);
                        prev_heading = nav.heading_deg;
                    }
                }
                Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(_) => break,
            }
        }

        // Control step: run native PolicyBridge forward at configured decision cadence.
        if cfg.use_policy_bridge && !failsafe.load(Ordering::Acquire) && i % div == 0 {
            // Use measured rudder angle from RSA / JSON feedback when available; otherwise bridge rate-limited command estimate.
            let rud_for_bridge = if rudder_fb_valid { last_rudder_fb } else { policy_rudder };
            policy_own_json = format!(
                "{{\"lat\":{:.7},\"lon\":{:.7},\"heading_deg\":{:.4},\"cog_deg\":{:.4},\"sog_ms\":{:.4},\"stw_ms\":{:.4},\"rudder_deg\":{:.4},\"gnss_valid\":{}}}",
                nav.lat_deg, nav.lon_deg, nav.heading_deg, nav.cog_deg, nav.sog_ms, last_stw_ms, rud_for_bridge, nav.gnss_valid
            );
            let ts_ms = if policy_obs_ts_ms > 0 { policy_obs_ts_ms } else { now_ms(tick) };
            let link_ok = got_first_sensor
                && now_ms(tick).saturating_sub(last_sensor.load(Ordering::Relaxed)) <= cfg.sensor_timeout_ms
                && policy_link_ok_obs;
            let vis_part = match policy_vis_nm { Some(v) => format!(",\"visibility_nm\":{:.3}", v), None => String::new() };
            let step_req = format!(
                "{{\"type\":\"step\",\"ts_ms\":{},\"dt_s\":{:.4},\"link_ok\":{},\"own\":{},\"cruise_speed_ms\":{:.3}{},",
                ts_ms, pol_dt_s, if link_ok { "true" } else { "false" }, policy_own_json, cfg.cruise_speed_ms.max(0.5), vis_part
            ) + &policy_payload_kv + "}";
            let c0 = Instant::now();
            let resp_s = bridge_native_host::native_bridge_call(&step_req);
            let call_ms = c0.elapsed().as_secs_f64() * 1000.0;
            policy_call_ms_sum += call_ms;
            if call_ms > stats.policy_max_call_ms { stats.policy_max_call_ms = call_ms; }
            stats.policy_steps += 1;
            match parse_json(&resp_s) {
                Ok(r) if r.bool_or("ok", false) => {
                    policy_rudder = r.num_or("rudder_deg", policy_rudder).clamp(-35.0, 35.0);
                    policy_thrust = r.num_or("thrust_pct", policy_thrust).clamp(0.0, 100.0);
                    bridge_failsafe_flag = r.bool_or("failsafe", false);
                    if r.bool_or("gru_enabled", false) { stats.policy_gru_enabled_ticks += 1; }
                    if r.bool_or("l0_guard_active", false) { stats.policy_l0_guard_ticks += 1; }
                    stats.policy_last_desired_hdg_deg = r.num_or("desired_heading_deg", stats.policy_last_desired_hdg_deg);
                    stats.policy_last_wp_index = r.num_or("wp_index", stats.policy_last_wp_index as f64) as i64;
                    stats.policy_last_perc_tracks = r.num_or("perc_tracks", stats.policy_last_perc_tracks as f64) as i64;
                    policy_perc_tracks_last = stats.policy_last_perc_tracks;
                    policy_shield_base_last = r.bool_or("shield_using_baseline", false);
                    policy_limited_last = r.bool_or("limited", false);
                    policy_desired_hdg = r.num_or("desired_heading_deg", policy_desired_hdg);
                    policy_desired_spd = r.num_or("desired_speed_ms", policy_desired_spd);
                    policy_xte_m = r.num_or("xte_m", policy_xte_m);
                    policy_rule_json = r.get("rule").and_then(|x| x.as_str()).map(jstr).unwrap_or_else(|| "null".into());
                    stats.policy_shield_interventions = r.num_or("shield_intervention_count", stats.policy_shield_interventions as f64) as i64;
                }
                _ => {
                    // Fail-closed on policy inference error: zero thrust hold while still under watchdog supervision.
                    bridge_failsafe_flag = true;
                }
            }
            if bridge_failsafe_flag { stats.policy_bridge_failsafe_ticks += 1; }
        }

        // Heartbeat is stamped AFTER policy compute (completion wall time) so a blocked/slow neural policy forward trips the watchdog.
        if !failsafe.load(Ordering::Acquire) { last_hb.store(t0.elapsed().as_millis() as u64, Ordering::Relaxed); }
        let (rudder, thrust, mode) = if failsafe.load(Ordering::Acquire) {
            (0.0, 0.0, 1u8)
        } else if cfg.use_policy_bridge {
            if bridge_failsafe_flag { (0.0, 0.0, 2u8) } else { (policy_rudder, policy_thrust, 0u8) }
        } else {
            (heading_control_rudder(&nav, rate_est, cfg.heading_setpoint_deg, &model), 58.0, 0u8)
        };
        if mode == 2 { stats.policy_mode2_cmd_sent += 1; }
        let cmd = encode_actuator_cmd(rudder, thrust, mode, i as u64 + 1);
        if sock.send_to(cmd.as_bytes(), peer).is_ok() {
            stats.commands_sent += 1;
            if mode == 0 { stats.normal_mode_cmd_sent += 1; } else { stats.emergency_mode_cmd_sent += 1; }
        }
        // Read-only telemetry out to peer/VDR (never used as decision input): exposes guidance/shield state for offline scoring.
        if cfg.use_policy_bridge {
            let tel = format!(
                "{{\"type\":\"policy_telemetry\",\"seq\":{},\"ts_ms\":{},\"wp_index\":{},\"xte_m\":{:.3},\"desired_heading_deg\":{:.3},\"desired_speed_ms\":{:.3},\"rudder_deg\":{:.3},\"thrust_pct\":{:.3},\"failsafe\":{},\"bridge_failsafe\":{},\"shield_intervention_count\":{},\"shield_using_baseline\":{},\"perc_tracks\":{},\"rule\":{},\"limited\":{},\"mode\":{}}}\n",
                i + 1, policy_obs_ts_ms.max(now_ms(tick)), stats.policy_last_wp_index, policy_xte_m, policy_desired_hdg, policy_desired_spd,
                rudder, thrust, bridge_failsafe_flag || failsafe.load(Ordering::Acquire), bridge_failsafe_flag,
                stats.policy_shield_interventions, policy_shield_base_last, policy_perc_tracks_last, policy_rule_json, policy_limited_last, mode
            );
            let _ = sock.send_to(tel.as_bytes(), peer);
        }
        stats.cycles_executed += 1;
        let interval_ms = prev_tick.map(|pt| tick.duration_since(pt).as_secs_f64() * 1000.0).unwrap_or(period_ms);
        prev_tick = Some(tick);
        let work_ms = tick.elapsed().as_secs_f64() * 1000.0;
        lc.push(interval_ms, work_ms);
    }
    stop_flag.store(true, Ordering::Release);
    let _ = sup_handle.join();

    let s = lc.summarize();
    stats.min_interval_ms = s.min_interval_ms;
    stats.loop_stats_json = stats_to_json(&s);
    stats.watchdog_tripped = failsafe.load(Ordering::Acquire);
    if let Ok(g) = trip_reason.lock() { stats.watchdog_trip_reason = g.clone(); }
    if trip_delay_ns.load(Ordering::Relaxed) != u64::MAX {
        stats.watchdog_trip_delay_beyond_budget_ms = Some(trip_delay_ns.load(Ordering::Relaxed) as f64 / 1_000_000.0);
    }
    stats.stall_injected = stall_injected_flag.load(Ordering::Relaxed);
    stats.failsafe_still_latched_after_stall = failsafe.load(Ordering::Acquire) && stats.stall_injected;
    if stats.policy_steps > 0 { stats.policy_mean_call_ms = policy_call_ms_sum / stats.policy_steps as f64; }
    stats
}

#[derive(Debug, Clone)]
pub struct SimPeerSummary {
    pub cmd_datagrams_rx: usize,
    pub actuator_sentences_parsed: usize,
    pub bad_checksum_sentences: usize,
    pub mode0_cmds: usize,
    pub mode1_cmds: usize,
    pub emergency_thrust_nonzero: usize,
    pub seq_monotonic_violations: usize,
    pub final_heading_deg: f64,
    pub max_heading_unwrapped_deg: f64,
}

/// Loopback simulated vessel peer: sends NMEA RMC/HDT over UDP, receives $PMRSI commands over UDP,
/// integrates simplified yaw/speed dynamics. Used to close the loop in software self-tests.
pub fn run_sim_peer(vessel_bind: &str, daemon_addr: String, duration_s: f64, init_heading_deg: f64, run: Arc<AtomicBool>) -> (SimPeerSummary, std::net::SocketAddr) {
    let sock = UdpSocket::bind(vessel_bind).expect("bind sim vessel");
    let local = sock.local_addr().unwrap();
    let _ = sock.set_nonblocking(true);
    let peer = match daemon_addr.to_socket_addrs().unwrap().next().unwrap() { a => a };
    let start = Instant::now();
    let mut heading_unwrapped = init_heading_deg;
    let mut r_deg_s = 0.0;
    let mut u_ms = 3.5;
    let mut lat = 30.0_f64;
    let mut lon = 122.0_f64;
    let mut rudder_cmd = 0.0_f64;
    let mut rudder_actual = 0.0_f64;
    let mut thr_cmd = 0.58_f64;
    let mut last_step = Instant::now();
    let mut next_nmea = Instant::now();
    let mut out = SimPeerSummary { cmd_datagrams_rx: 0, actuator_sentences_parsed: 0, bad_checksum_sentences: 0, mode0_cmds: 0, mode1_cmds: 0, emergency_thrust_nonzero: 0, seq_monotonic_violations: 0, final_heading_deg: heading_unwrapped, max_heading_unwrapped_deg: heading_unwrapped };
    let mut max_seq_seen = 0u64;
    let mut buf = [0u8; 4096];

    while run.load(Ordering::Acquire) && start.elapsed().as_secs_f64() < duration_s {
        loop {
            match sock.recv_from(&mut buf) {
                Ok((n, _)) => {
                    out.cmd_datagrams_rx += 1;
                    let txt = String::from_utf8_lossy(&buf[..n]);
                    for line in txt.split(['\n', '\r']).map(|l| l.trim()).filter(|l| !l.is_empty()) {
                        if line.starts_with('{') { continue; } // policy telemetry JSON datagram, not an NMEA actuator command
                        if let Some(c) = parse_actuator_cmd(line) {
                            out.actuator_sentences_parsed += 1;
                            if c.seq < max_seq_seen { out.seq_monotonic_violations += 1; }
                            max_seq_seen = max_seq_seen.max(c.seq);
                            if c.mode == 1 {
                                out.mode1_cmds += 1;
                                if c.thrust_pct > 0.0 { out.emergency_thrust_nonzero += 1; }
                            } else { out.mode0_cmds += 1; }
                            rudder_cmd = c.rudder_deg;
                            thr_cmd = c.thrust_pct / 100.0;
                        } else {
                            out.bad_checksum_sentences += 1;
                        }
                    }
                }
                Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(_) => break,
            }
        }
        let dt = last_step.elapsed().as_secs_f64().clamp(0.001, 0.5);
        last_step = Instant::now();
        // Steering gear physical rate limit (22 deg/s) toward commanded angle.
        let max_dr = 22.0 * dt;
        rudder_actual += (rudder_cmd - rudder_actual).clamp(-max_dr, max_dr);
        let r_ss = 0.12 * rudder_actual;
        r_deg_s += (r_ss - r_deg_s) * (dt / 4.0).min(1.0);
        let u_target = 6.0 * thr_cmd.max(0.0);
        u_ms += (u_target - u_ms) * (dt / 10.0).min(1.0);
        heading_unwrapped += r_deg_s * dt;
        let heading = norm_deg(heading_unwrapped);
        if heading_unwrapped > out.max_heading_unwrapped_deg { out.max_heading_unwrapped_deg = heading_unwrapped; }
        let rad = heading.to_radians();
        lat += u_ms * rad.cos() * dt / 111_320.0;
        lon += u_ms * rad.sin() * dt / (111_320.0 * lat.to_radians().cos().abs().max(0.2));

        if Instant::now() >= next_nmea {
            next_nmea = Instant::now() + Duration::from_millis(200);
            let mut sentences = encode_own_nmea(lat, lon, u_ms, heading, heading);
            sentences.push(encode_rsa(rudder_actual, true));
            for s in sentences {
                let _ = sock.send_to(s.as_bytes(), peer);
            }
        }
        thread::sleep(Duration::from_millis(10));
    }
    out.final_heading_deg = heading_unwrapped;
    out.max_heading_unwrapped_deg = out.max_heading_unwrapped_deg.max(heading_unwrapped);
    (out, local)
}

/// Convenience helper: run a daemon instance together with a loopback simulated vessel peer.
pub fn run_with_sim_peer(cfg_in: &DaemonConfig, init_heading_deg: f64) -> (DaemonRunResult, SimPeerSummary) {
    let run = Arc::new(AtomicBool::new(true));
    let alloc_port = || { let s = UdpSocket::bind("127.0.0.1:0").unwrap(); s.local_addr().unwrap() };
    let daddr = alloc_port();
    let vaddr = alloc_port();
    let mut cfg = cfg_in.clone();
    cfg.local_bind = daddr.to_string();
    cfg.peer_addr = vaddr.to_string();
    let run2 = Arc::clone(&run);
    let dur = cfg.duration_s + 0.4;
    let vbind = vaddr.to_string();
    let peer_handle = thread::spawn(move || run_sim_peer(&vbind, daddr.to_string(), dur, init_heading_deg, run2));
    thread::sleep(Duration::from_millis(120)); // let vessel send first NMEA frame
    let res = run_daemon_once(&cfg);
    run.store(false, Ordering::Release);
    let (peer_sum, _) = peer_handle.join().unwrap();
    (res, peer_sum)
}
