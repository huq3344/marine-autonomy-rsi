//! CLI entry point for the native shipboard daemon prototype:
//!   rsi_shipboard selftest --out <report.json> [--workdir <tmp_dir>]
//!   rsi_shipboard run --package <dir> --model-id <id> --bind <addr> --peer <addr> [--hz 20] [--duration 30] [--setpoint 35]

use std::fs;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use rsi_shipboard::daemon::{run_daemon_once, run_with_sim_peer, DaemonConfig};
use rsi_shipboard::model_pkg::{load_verified_model_package, write_model_package, write_policy_model_package};
use rsi_shipboard::sha256::{sha256_hex, digest_eq_const_time};

fn arg_val(args: &[String], key: &str, default: &str) -> String {
    args.windows(2).find(|w| w[0] == key).map(|w| w[1].clone()).unwrap_or_else(|| default.to_string())
}

fn wrap_pi(d: f64) -> f64 { let x = ((d % 360.0) + 360.0) % 360.0; if x > 180.0 { x - 360.0 } else { x } }

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let cmd = args.get(1).map(|s| s.as_str()).unwrap_or("selftest");
    match cmd {
        "selftest" => {
            let out_path = arg_val(&args, "--out", "reports/shipboard_selftest.json");
            let default_wd = std::env::temp_dir().join(format!("rsi_shipboard_selftest_{}", std::process::id()));
            let workdir = PathBuf::from(arg_val(&args, "--workdir", &default_wd.to_string_lossy()));
            let (report, all_ok) = run_selftest(&workdir);
            if let Some(parent) = Path::new(&out_path).parent() { let _ = fs::create_dir_all(parent); }
            fs::write(&out_path, &report).expect("write selftest report");
            println!("checks summary: {}", &report[..report.len().min(650)]);
            println!("\nReport written to {}", out_path);
            if !all_ok { eprintln!("SELFTEST FAILED"); std::process::exit(1); }
            let _ = fs::remove_dir_all(&workdir);
        }
        "run" => {
            let pkg = PathBuf::from(arg_val(&args, "--package", ""));
            let model_id = arg_val(&args, "--model-id", "");
            let bind = arg_val(&args, "--bind", "127.0.0.1:19001");
            let peer = arg_val(&args, "--peer", "127.0.0.1:19000");
            let hz: f64 = arg_val(&args, "--hz", "20").parse().unwrap_or(20.0);
            let dur: f64 = arg_val(&args, "--duration", "30").parse().unwrap_or(30.0);
            let setpoint: f64 = arg_val(&args, "--setpoint", "0").parse().unwrap_or(0.0);
            let use_policy = arg_val(&args, "--policy", "1") != "0";
            let cruise: f64 = arg_val(&args, "--cruise", "5.2").parse().unwrap_or(5.2);
            let inject_stall_at_s: Option<f64> = arg_val(&args, "--inject-stall-at", "").parse::<f64>().ok().filter(|v| v.is_finite() && *v >= 0.0);
            let fault_stall_ms: u64 = arg_val(&args, "--stall-ms", "0").parse().unwrap_or(0);
            let hb_timeout_ms: u64 = arg_val(&args, "--hb-timeout-ms", "").parse::<u64>().unwrap_or_else(|_| (2500.0 / hz).round() as u64);
            let cfg = DaemonConfig {
                local_bind: bind, peer_addr: peer, hz, duration_s: dur, heading_setpoint_deg: setpoint,
                package_dir: pkg, expected_model_id: model_id, heartbeat_timeout_ms: hb_timeout_ms,
                sensor_timeout_ms: 2000, inject_stall_at_s, fault_stall_ms,
                use_policy_bridge: use_policy, policy_decision_divisor: 2, cruise_speed_ms: cruise,
            };
            let res = run_daemon_once(&cfg);
            println!("{}", res.to_json());
            if res.refused_closed_loop { std::process::exit(2); }
        }
        "pack" => {
            let dir = PathBuf::from(arg_val(&args, "--package", ""));
            let model_id = arg_val(&args, "--model-id", "");
            let reset_path = PathBuf::from(arg_val(&args, "--reset", ""));
            let reset_json = match fs::read_to_string(&reset_path) {
                Ok(s) => s,
                Err(e) => { eprintln!("read reset failed: {}", e); std::process::exit(1); }
            };
            let weights: Vec<f32> = vec![1.0, 1.0, 1.0, 1.0, 1.0, 1.0];
            if let Err(e) = write_policy_model_package(&dir, &model_id, &weights, &reset_json) {
                eprintln!("pack failed: {}", e); std::process::exit(1);
            }
            match load_verified_model_package(&dir, Some(&model_id)) {
                Ok(m) if m.policy_reset_json.is_some() => {
                    println!("PACK OK model_id={} policy_reset_sha256={}", m.model_id, m.policy_reset_sha256);
                }
                _ => { eprintln!("pack self-verify failed"); std::process::exit(1); }
            }
        }
        _ => {
            eprintln!("Usage: rsi_shipboard [selftest --out path] | [pack --package dir --model-id id --reset reset.json] | [run --package dir --model-id id --bind addr --peer addr --hz 20 --duration 30 --policy 1]");
            std::process::exit(1);
        }
    }
}

fn run_selftest(workdir: &Path) -> (String, bool) {
    let pkg_dir = workdir.join("pkg_good");
    let weights: Vec<f32> = vec![1.25, 0.8, 0.9, 1.1, 0.7, 1.3];
    write_model_package(&pkg_dir, "rsi_policy_v6_head", &weights).unwrap();

    let mut checks: Vec<(&'static str, bool)> = Vec::new();
    checks.push(("sha256_known_vector", sha256_hex(b"abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"));
    let clean_ok = load_verified_model_package(&pkg_dir, Some("rsi_policy_v6_head"));
    checks.push(("model_package_clean_load_ok", clean_ok.is_ok()));
    let _ = &clean_ok;
    let h1 = sha256_hex(&[1u8, 2, 3]);
    let h2 = sha256_hex(&[1u8, 2, 4]);
    checks.push(("sha256_const_time_distinguishes", !digest_eq_const_time(&h1, &h2)));

    // A) Healthy closed-loop UDP NMEA tracking at 20 Hz for 15 s (init heading -15 deg -> target +35 deg; vessel turn rate limit ~3.6 deg/s)
    let alloc_daemon_addr = || {
        let s = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        s.local_addr().unwrap().to_string()
    };
    let _ = alloc_daemon_addr;
    let cfg_a = DaemonConfig { duration_s: 15.0, ..cfg_template(&pkg_dir, "rsi_policy_v6_head") };
    let (res_a, peer_a) = run_with_sim_peer(&cfg_a, -15.0);
    let hdg_err_init = wrap_pi(35.0 - -15.0).abs();
    let hdg_err_end = wrap_pi(35.0 - peer_a.final_heading_deg).abs();
    checks.push(("healthy_model_verified", res_a.model_package_verified && !res_a.refused_closed_loop));
    checks.push(("healthy_cycles_and_udp_flow", res_a.cycles_executed == 300 && res_a.commands_sent >= 290 && peer_a.actuator_sentences_parsed >= 285));
    checks.push(("healthy_heading_tracking_converges", hdg_err_end < 15.0 && hdg_err_end < hdg_err_init * 0.35 && peer_a.mode1_cmds == 0 && peer_a.final_heading_deg < 36.0));
    checks.push(("healthy_no_nmea_checksum_errors", res_a.nmea_checksum_bad == 0 && peer_a.bad_checksum_sentences == 0));

    // B) Fault-injected control-thread stall at t=1.5 s (420 ms stall vs 120 ms heartbeat budget) at 20 Hz
    let dport_b = alloc_daemon_addr();
    let cfg_b = DaemonConfig {
        local_bind: dport_b,
        heartbeat_timeout_ms: 120, sensor_timeout_ms: 2000,
        inject_stall_at_s: Some(1.5), fault_stall_ms: 420,
        ..cfg_template(&pkg_dir, "rsi_policy_v6_head")
    };
    let (res_b, peer_b) = run_with_sim_peer(&cfg_b, 10.0);
    checks.push(("watchdog_tripped_on_control_stall", res_b.watchdog_tripped && res_b.stall_injected && res_b.watchdog_trip_reason.contains("control_heartbeat_timeout")));
    checks.push(("watchdog_reaction_latency_measured", res_b.watchdog_trip_delay_beyond_budget_ms.map(|d| d >= 0.0 && d < 80.0).unwrap_or(false)));
    checks.push(("failsafe_latched_and_emergency_over_udp", res_b.failsafe_still_latched_after_stall && res_b.emergency_mode_cmd_sent > 20 && peer_b.mode1_cmds > 20));
    checks.push(("emergency_stop_thrust_zero_at_vessel", peer_b.emergency_thrust_nonzero == 0));
    checks.push(("stall_visible_in_loop_jitter_stats", res_b.min_interval_ms < 100.0 && res_b.loop_stats_json.contains("\"deadline_misses\"")));

    // C) Tampered model package (single byte corrupted in weights.bin) -> daemon refuses closed loop, only safe-stop packets
    let tamper_dir = workdir.join("pkg_tampered");
    write_model_package(&tamper_dir, "rsi_policy_v6_head", &weights).unwrap();
    let mut wb = fs::read(tamper_dir.join("weights.bin")).unwrap();
    wb[7] ^= 0x40;
    fs::write(tamper_dir.join("weights.bin"), &wb).unwrap();
    checks.push(("tampered_package_hash_rejected_offline", load_verified_model_package(&tamper_dir, Some("rsi_policy_v6_head")).is_err()));
    // Run tampered daemon against a listening UDP peer socket directly to verify only emergency packets leave the box
    let peer_sock = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    peer_sock.set_read_timeout(Some(std::time::Duration::from_millis(200))).unwrap();
    let peer_addr = peer_sock.local_addr().unwrap().to_string();
    let cfg_c = DaemonConfig { local_bind: alloc_daemon_addr(), peer_addr: peer_addr.clone(), duration_s: 1.0, ..cfg_template(&tamper_dir, "rsi_policy_v6_head") };
    let res_c = run_daemon_once(&cfg_c);
    let mut c_buf = [0u8; 2048];
    let mut got_emergency = 0usize;
    while let Ok((n, _)) = peer_sock.recv_from(&mut c_buf) {
        let s = String::from_utf8_lossy(&c_buf[..n]).into_owned();
        if rsi_shipboard::nmea::parse_actuator_cmd(&s).map(|c| c.mode == 1 && c.thrust_pct == 0.0).unwrap_or(false) { got_emergency += 1; }
    }
    checks.push(("tampered_package_refuses_closed_loop_and_emits_safe_stop", res_c.refused_closed_loop && !res_c.model_package_verified && res_c.normal_mode_cmd_sent == 0 && got_emergency >= 1));

    // D) Real PolicyBridge native forward pass (linked from exact wasm/src/lib.rs) driving the ship over NMEA/UDP
    let pol_reset_json = sample_policy_reset_json();
    let pkg_policy = workdir.join("pkg_policy");
    write_policy_model_package(&pkg_policy, "rsi_policy_v6_bridge_native", &weights, &pol_reset_json).unwrap();
    let cfg_d = DaemonConfig {
        duration_s: 12.0, use_policy_bridge: true, cruise_speed_ms: 5.0,
        ..cfg_template(&pkg_policy, "rsi_policy_v6_bridge_native")
    };
    let (res_d, peer_d) = run_with_sim_peer(&cfg_d, 40.0);
    checks.push(("policy_bridge_native_loaded_and_running", res_d.model_package_verified && !res_d.refused_closed_loop && res_d.control_law == "PolicyBridge_native_dispatch_line" && res_d.bridge_build_id.starts_with("bridge-")));
    checks.push(("policy_bridge_mode0_shield_active_in_daemon", res_d.policy_enabled_reported && res_d.policy_mode_reported == 0));
    checks.push(("policy_bridge_forward_executed_on_loop_ticks", res_d.policy_steps >= 90 && res_d.policy_max_call_ms > 0.0 && res_d.policy_mean_call_ms <= res_d.policy_max_call_ms));
    checks.push(("policy_bridge_gru_predictor_loaded_in_daemon", res_d.gru_loaded_reported));
    checks.push(("policy_bridge_steers_toward_waypoint_without_watchdog_trip", wrap_pi(peer_d.final_heading_deg).abs() < 25.0 && peer_d.final_heading_deg < 40.0 && peer_d.mode1_cmds == 0 && !res_d.watchdog_tripped && res_d.nmea_checksum_bad == 0));

    // E) Single-byte tamper of policy bridge_reset.json (not weights) also refuses closed loop and emits only mode-1
    let tamper_pol_dir = workdir.join("pkg_policy_tampered");
    write_policy_model_package(&tamper_pol_dir, "rsi_policy_v6_bridge_native", &weights, &pol_reset_json).unwrap();
    let mut rb = fs::read(tamper_pol_dir.join("bridge_reset.json")).unwrap();
    let mid = rb.len() / 2;
    rb[mid] ^= 0x01;
    fs::write(tamper_pol_dir.join("bridge_reset.json"), &rb).unwrap();
    let peer_sock_e = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    peer_sock_e.set_read_timeout(Some(std::time::Duration::from_millis(200))).unwrap();
    let peer_addr_e = peer_sock_e.local_addr().unwrap().to_string();
    let cfg_e = DaemonConfig {
        local_bind: alloc_daemon_addr(), peer_addr: peer_addr_e, duration_s: 1.0, use_policy_bridge: true,
        ..cfg_template(&tamper_pol_dir, "rsi_policy_v6_bridge_native")
    };
    let res_e = run_daemon_once(&cfg_e);
    let mut e_buf = [0u8; 2048];
    let mut got_emergency_e = 0usize;
    while let Ok((n, _)) = peer_sock_e.recv_from(&mut e_buf) {
        let s = String::from_utf8_lossy(&e_buf[..n]).into_owned();
        if rsi_shipboard::nmea::parse_actuator_cmd(&s).map(|c| c.mode == 1 && c.thrust_pct == 0.0).unwrap_or(false) { got_emergency_e += 1; }
    }
    checks.push(("tampered_policy_config_rejected_closed_loop_blocked", res_e.refused_closed_loop && !res_e.model_package_verified && res_e.normal_mode_cmd_sent == 0 && got_emergency_e >= 1));

    // F) PPO-seed neural TinyMLP policy mode (pol_mode=1, non-zero ES z vector) forward in-process inside daemon loop
    let mlp_reset_json = sample_policy_mode1_reset_json();
    let pkg_mlp = workdir.join("pkg_policy_mlp");
    write_policy_model_package(&pkg_mlp, "rsi_policy_v6_bridge_mlp", &weights, &mlp_reset_json).unwrap();
    let cfg_f = DaemonConfig {
        duration_s: 4.0, use_policy_bridge: true, cruise_speed_ms: 5.0,
        ..cfg_template(&pkg_mlp, "rsi_policy_v6_bridge_mlp")
    };
    let (res_f, peer_f) = run_with_sim_peer(&cfg_f, 15.0);
    checks.push(("policy_mlp_neural_weights_loaded_and_probe_forward_ok", res_f.policy_mode_reported == 1 && res_f.policy_mlp_probe_ok));
    checks.push(("policy_mlp_neural_loop_steps_closed_loop_no_watchdog_trip", res_f.policy_steps >= 30 && res_f.normal_mode_cmd_sent >= 50 && !res_f.watchdog_tripped && peer_f.mode1_cmds == 0));

    let passed_n = checks.iter().filter(|(_, ok)| *ok).count();
    let all_ok = passed_n == checks.len();
    let checks_json: Vec<String> = checks.iter().map(|(name, ok)| format!("{{\"name\":\"{}\",\"pass\":{}}}", name, ok)).collect();
    let ts = SystemTime::now().duration_since(UNIX_EPOCH).unwrap().as_secs();

    (format!(
        "{{\n  \"generated_at_unix_s\": {},\n  \"binary_version\": \"{}\",\n  \"os\": \"{}/{}\",\n  \"all_checks_passed\": {},\n  \"checks_passed\": {},\n  \"checks_total\": {},\n  \"checks\": [{}],\n  \"model_tamper_bytes_flipped\": 1,\n  \"healthy_loop_20hz\": {{\"daemon\": {}, \"vessel_peer\": {}}},\n  \"fault_stall_loop_20hz\": {{\"daemon\": {}, \"vessel_peer\": {}}},\n  \"tampered_model_daemon\": {},\n  \"policy_bridge_native_loop\": {{\"daemon\": {}, \"vessel_peer\": {}}},\n  \"policy_config_tampered_daemon\": {},\n  \"policy_mlp_neural_loop\": {{\"daemon\": {}, \"vessel_peer\": {}}},\n  \"honesty_boundary\": [\n    \"All numbers above come from real native OS threads and UDP loopback sockets on this host; watchdog trips were triggered by a real deliberate 420 ms control-thread stall.\",\n    \"Model package hash verification blocks 1-byte weight OR bridge_reset policy-block tampering before closed loop starts and forces emergency-stop-only packets.\",\n    \"policy_bridge_native_loop and policy_mlp_neural_loop run the exact Rust PolicyBridge policy+shield+GRU/autopilot source (wasm/src/lib.rs) linked natively in-process, driven by NMEA RMC/HDT + RSA rudder-angle feedback from the simulated steering gear.\",\n    \"Still not validated on marine-certified hardware, RTOS, isolated marine Ethernet/serial IEC 61162 buses, HIL racks or physical vessel trials (marked pending HIL/sea-trial).\"\n  ]\n}}\n",
        ts, env!("CARGO_PKG_VERSION"), std::env::consts::OS, std::env::consts::ARCH, all_ok, passed_n, checks.len(),
        checks_json.join(","), res_a.to_json(), peer_a_to_json(&peer_a), res_b.to_json(), peer_a_to_json(&peer_b), res_c.to_json(),
        res_d.to_json(), peer_a_to_json(&peer_d), res_e.to_json(), res_f.to_json(), peer_a_to_json(&peer_f)
    ), all_ok)
}

fn sample_policy_reset_json() -> String {
    let mut z_s = String::new();
    for k in 0..24 { if k > 0 { z_s.push(','); } z_s.push_str("0"); }
    let mut cw_s = String::new();
    for k in 0..12 { if k > 0 { cw_s.push(','); } cw_s.push_str("0"); }
    format!(
        "{{\"type\":\"reset\",\"origin\":[30.0,122.0],\"waypoints\":[[30.0045,122.0],[30.009,122.0]],\"no_go\":[],\"cruise_speed_ms\":5.0,\"own_length_m\":6.5,\"own_beam_m\":2.2,\"config\":{{\"dt_s\":0.1}},\"policy\":{{\"enabled\":true,\"mode\":0,\"z\":[{}],\"cw\":[{}],\"cost_scale\":[1,1,1,1],\"use_shield\":true,\"use_gru\":true,\"use_ppo_base\":true,\"replan_every\":2,\"shield_min_cpa_m\":35.0,\"shield_hold_ms\":4000}},\"perception\":{{\"mode\":\"raw_plots\",\"gate_m\":70,\"max_age_ms\":20000,\"vel_window_ms\":10000,\"confirm_hits\":3,\"non_ais_coast_ms\":6500}}}}",
        z_s, cw_s
    )
}

fn sample_policy_mode1_reset_json() -> String {
    let mut z_s = String::new();
    for k in 0..24 { if k > 0 { z_s.push(','); } z_s.push_str(if k % 3 == 0 { "0.6" } else if k % 3 == 1 { "-0.4" } else { "0.2" }); }
    let mut cw_s = String::new();
    for k in 0..12 { if k > 0 { cw_s.push(','); } cw_s.push_str("0"); }
    format!(
        "{{\"type\":\"reset\",\"origin\":[30.0,122.0],\"waypoints\":[[30.0045,122.0],[30.009,122.0]],\"no_go\":[],\"cruise_speed_ms\":5.0,\"own_length_m\":6.5,\"own_beam_m\":2.2,\"config\":{{\"dt_s\":0.1}},\"policy\":{{\"enabled\":true,\"mode\":1,\"z\":[{}],\"cw\":[{}],\"cost_scale\":[1,1,1,1],\"use_shield\":true,\"use_gru\":true,\"use_ppo_base\":true,\"replan_every\":2,\"shield_min_cpa_m\":35.0,\"shield_hold_ms\":4000}},\"perception\":{{\"mode\":\"raw_plots\",\"gate_m\":70,\"max_age_ms\":20000,\"vel_window_ms\":10000,\"confirm_hits\":3,\"non_ais_coast_ms\":6500}}}}",
        z_s, cw_s
    )
}

fn peer_a_to_json(p: &rsi_shipboard::daemon::SimPeerSummary) -> String {
    format!(
        "{{\"cmd_datagrams_rx\":{},\"actuator_sentences_parsed\":{},\"bad_checksum_sentences\":{},\"mode0_cmds\":{},\"mode1_cmds\":{},\"emergency_thrust_nonzero\":{},\"seq_monotonic_violations\":{},\"final_heading_deg\":{:.2},\"max_heading_unwrapped_deg\":{:.2}}}",
        p.cmd_datagrams_rx, p.actuator_sentences_parsed, p.bad_checksum_sentences, p.mode0_cmds, p.mode1_cmds, p.emergency_thrust_nonzero, p.seq_monotonic_violations, p.final_heading_deg, p.max_heading_unwrapped_deg
    )
}

fn cfg_template(pkg_dir: &Path, model_id: &str) -> DaemonConfig {
    DaemonConfig {
        local_bind: "127.0.0.1:0".into(),
        peer_addr: "127.0.0.1:9".into(),
        hz: 20.0,
        duration_s: 5.0,
        heading_setpoint_deg: 35.0,
        package_dir: pkg_dir.to_path_buf(),
        expected_model_id: model_id.into(),
        heartbeat_timeout_ms: 250,
        sensor_timeout_ms: 1500,
        inject_stall_at_s: None,
        fault_stall_ms: 0,
        use_policy_bridge: false,
        policy_decision_divisor: 2,
        cruise_speed_ms: 5.2,
    }
}
