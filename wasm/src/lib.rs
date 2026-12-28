//! Zero-dependency WASM NDJSON bridge for `marine_autonomy`.
//!
//! Default path (no `policy.enabled` and no `perception.mode` on `reset`) delegates
//! to `marine_autonomy::lab::handle_message_state`, preserving parity with the TCP
//! `lab_autopilot` server.
//!
//! All extensions below compose ONLY public modules of `marine-autonomy` (zero
//! upstream Rust source edits, zero USV source edits):
//!  Step 2: `PolicyModel` (Arm A cand MLP / Arm B weight MLP), `weight_components`
//!          cost multipliers, subspace ES (`flat = base + B*z`), and `SimplexShield`
//!          via `ShieldedBrain` (AH = policy proposal, BC = v6 baseline).
//!  Step 3: raw sensor plots (`radar_observation` / `vision_observation` /
//!          `ais_observation`) and NMEA 0183 + NMEA 2000 frames (`SensorFeed`,
//!          `parse_sentence`, `AisReassembler`, `N2kDecoder`) -> `TrackManager`
//!          fusion + track velocity estimation & dead-reckoning -> LabBrain/policy.

#![allow(static_mut_refs)]

use std::collections::{HashMap, VecDeque};

use marine_autonomy::control::SafetyController;
use marine_autonomy::core::geo::{angle_diff_deg, bearing_deg, dead_reckon, distance_m, norm_deg, to_local_ned};
use marine_autonomy::core::types::{GeoPoint, GuidanceCommand, SensorSource, Vec2, VesselState};
use marine_autonomy::fusion::{ais_observation, radar_observation, vision_observation, Observation, TrackManager};
use marine_autonomy::guidance::simplex::{SimplexConfig, SimplexShield};
use marine_autonomy::io::json::{json_str, parse_json, Json};
use marine_autonomy::io::n2k::{build_can_id, encode_pgn_129038, write_bits, PGN_COG_SOG};
use marine_autonomy::io::nmea::{build_sentence, AisMessage};
use marine_autonomy::io::feed::SensorFeed;
use marine_autonomy::lab::{cross_track_m, handle_message_state, LabServerState};
use marine_autonomy::lab_shield::ShieldedBrain;
use marine_autonomy::learning::policy::{
  ctx_features, weight_components, PolicyModel, CTX_FEAT_DIM,
  N_WEIGHT_DIMS,
};
use marine_autonomy::learning::traj_pred::TrajPredictor;
use marine_autonomy::learning::TinyMlp;
use marine_autonomy::perception::ais::{encode_type123, AisReport};
use std::sync::Arc;

const IN_CAP: usize = 1024 * 1024;
const OUT_CAP: usize = 1024 * 1024;
// Protocol v6: expanded 24-dim random subspace ES. j=0..11 basis vectors keep exact v5 seeds/directions;
// j=12..23 add 12 independent directions (backward compatible with 12-element z arrays via unwrap_or(0)).
const ES_Z_DIM: usize = 24;
const POLICY_BASE_SEED: u64 = 202_701_13;
const ACT_DIMS: [usize; 3] = [CTX_FEAT_DIM, 20, 2];
// Bump whenever bridge behavior/metrics change so trainer cache keys force same-code re-measurement.
const BRIDGE_BUILD_ID: &str = "bridge-v6-20261228-l0hull-cpa-ap9-final-default";

// Protocol v5: local PPO-pretrained weight policy as ES base + offline GRU h=64 predictor.
// Both assets are embedded at compile time; no runtime filesystem access is required on Workers.
const PPO_SEED_TXT: &str = include_str!("../assets/ppo_weight_seed.txt");
const GRU_H64_TXT: &str = include_str!("../assets/traj_predictor_h64.txt");

static mut IN_BUF: [u8; IN_CAP] = [0u8; IN_CAP];
static mut OUT_BUF: [u8; OUT_CAP] = [0u8; OUT_CAP];
static mut STATE: Option<LabServerState> = None;
static mut PB: Option<PolicyBridge> = None;
static mut PERC: Option<PercBridge> = None;

struct PolicyBridge {
  enabled: bool,
  use_shield: bool,
  mode: u8, // 0 = explicit cost_weights, 1 = mlp_weight PolicyModel
  model: Option<PolicyModel>,
  cost_scale: [f64; N_WEIGHT_DIMS],
  replan_every: u64,
  step_ctr: u64,
  last_ah_hdg: f64,
  last_ah_spd: f64,
  has_ah: bool,
  last_base_hdg: f64,
  last_base_spd: f64,
  use_gru: bool,
  use_ppo_base: bool,
  gru: Option<Arc<TrajPredictor>>,
  act_model: Option<TinyMlp>, // mode 2: bounded action policy [12, 20, 2] -> (dh_deg, spd_mult)
  final_arrived: bool,
  br_pos: GeoPoint,
  br_last_ts: u64,
  br_init: bool,
  br_vn: f64,
  br_ve: f64,
  gnss_hold: bool,
  gnss_innov_m: f64,
  yaw_rate_est: f64,
  prev_hdg_ctrl: f64,
  ctrl_last_ts: u64,
  sog_filt: f64,
  thrust_i: f64,
  ctrl_init: bool,
  ng_polys_ned: Vec<Vec<(f64, f64)>>,
  own_len_m: f64,
  own_beam_m: f64,
  voyage_cap_m: f64,
  avoid_side: f64, // -1 port commitment, 0 uncommitted, +1 starboard commitment
  avoid_hold_until_ms: u64,
  no_port_turn: bool,
  // Per-target timestamped samples (ts_ms, target_n_local, target_e_local, vn, ve, thdg)
  // in fixed bridge origin frame (target ground positions, NOT moving-ownship relative).
  gru_hist: HashMap<u64, VecDeque<(u64, f64, f64, f64, f64, f64)>>,
  gru_last_rec_ts: u64,
  // Protocol v6 C-stage: 12 DIRECT 1-to-1 policy parameters (no random subspace projection).
  // mode 4: direct candidate-scoring weight offsets around unified_cand_j (cw=0 == exact mode 0 baseline).
  // mode 5: direct bounded (heading_offset, speed_frac) policy coefficients (cw=0 == safe pursuit/avoid baseline).
  cw: [f64; 12],
  cand_offs: Vec<f64>,
  cand_spd_fracs: Vec<f64>,
  ok_cpa_extra_m: f64,
  shield_brain: ShieldedBrain,
}

impl PolicyBridge {
  fn new() -> Self {
    Self {
      enabled: false, use_shield: true, mode: 0, model: None,
      cost_scale: [1.0; N_WEIGHT_DIMS], replan_every: 2, step_ctr: 0,
      last_ah_hdg: 0.0, last_ah_spd: 0.0, has_ah: false,
      last_base_hdg: 0.0, last_base_spd: 0.0,
      use_gru: true, use_ppo_base: true, gru: None,
      act_model: None, final_arrived: false,
      br_pos: GeoPoint { lat: 30.0, lon: 120.0 }, br_last_ts: 0, br_init: false,
      br_vn: 0.0, br_ve: 0.0, gnss_hold: false, gnss_innov_m: 0.0,
      yaw_rate_est: 0.0, prev_hdg_ctrl: 0.0, ctrl_last_ts: 0, sog_filt: 0.0, thrust_i: 0.0, ctrl_init: false,
      ng_polys_ned: Vec::new(), own_len_m: 6.5, own_beam_m: 2.2, voyage_cap_m: 0.0,
      avoid_side: 0.0, avoid_hold_until_ms: 0, no_port_turn: false,
      gru_hist: HashMap::new(), gru_last_rec_ts: 0, cw: [0.0; 12],
      cand_offs: vec![-50.0, -40.0, -30.0, -22.0, -16.0, -10.0, -4.0, 0.0, 4.0, 10.0, 16.0, 22.0, 30.0, 40.0, 52.0, 64.0],
      cand_spd_fracs: vec![1.0, 0.85, 0.62],
      ok_cpa_extra_m: 1.0,
      shield_brain: ShieldedBrain::new(),
    }
  }
}

struct VisAttr {
  pos: GeoPoint,
  vkind: String,
  pattern: String,
  day_shape: String,
}

struct PercBridge {
  mode: u8, // 0 off, 1 raw_plots, 2 nmea/n2k via SensorFeed
  tm: TrackManager,
  feed: SensorFeed,
  origin: GeoPoint,
  pos_hist: HashMap<u32, VecDeque<(u64, GeoPoint)>>,
  confirm_hits: usize,
  non_ais_coast_ms: u64,
  non_ais_max_sog_ms: f64,
  fish_map: HashMap<u32, bool>,
  nav_map: HashMap<u32, f64>,
  vis_attr_map: HashMap<u32, (u64, String, String, String)>, // track_id (u32) -> (seen_ms, vkind, pattern, day_shape)
  vel_window_ms: u64,
  last_fused_count: usize,
  last_raw_count: usize,
  last_fused_json: String,
}

impl PercBridge {
  fn new() -> Self {
    Self {
      mode: 0, tm: TrackManager::new(), feed: SensorFeed::new(),
      origin: GeoPoint { lat: 30.0, lon: 120.0 },
      pos_hist: HashMap::new(), confirm_hits: 3, non_ais_coast_ms: 6_500, non_ais_max_sog_ms: 12.0,
      fish_map: HashMap::new(), nav_map: HashMap::new(),
      vis_attr_map: HashMap::new(),
      vel_window_ms: 10_000, last_fused_count: 0, last_raw_count: 0,
      last_fused_json: "[]".to_string(),
    }
  }
}

fn state() -> &'static mut LabServerState {
  unsafe { STATE.get_or_insert_with(LabServerState::new) }
}
fn pb() -> &'static mut PolicyBridge {
  unsafe { PB.get_or_insert_with(PolicyBridge::new) }
}
fn perc() -> &'static mut PercBridge {
  unsafe { PERC.get_or_insert_with(PercBridge::new) }
}

#[no_mangle]
pub extern "C" fn in_ptr() -> *mut u8 { unsafe { IN_BUF.as_mut_ptr() } }
#[no_mangle]
pub extern "C" fn in_cap() -> usize { IN_CAP }
#[no_mangle]
pub extern "C" fn out_ptr() -> *const u8 { unsafe { OUT_BUF.as_ptr() } }
#[no_mangle]
pub extern "C" fn out_cap() -> usize { OUT_CAP }

#[no_mangle]
pub extern "C" fn reset_server_state() {
  unsafe {
    STATE = Some(LabServerState::new());
    PB = Some(PolicyBridge::new());
    PERC = Some(PercBridge::new());
  }
}

struct SmallRng(u64);
impl SmallRng {
  fn next_u64(&mut self) -> u64 {
    let mut x = self.0;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    self.0 = x;
    x.wrapping_mul(0x2545_F491_4F6C_DD1D)
  }
  fn gauss(&mut self) -> f64 {
    let u1 = ((self.next_u64() >> 11) as f64 + 0.5) / ((1u64 << 53) as f64);
    let u2 = ((self.next_u64() >> 11) as f64 + 0.5) / ((1u64 << 53) as f64);
    (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
  }
}

fn build_action_model(z: &[f64]) -> Result<TinyMlp, String> {
  let n_total: usize = ACT_DIMS[0] * ACT_DIMS[1] + ACT_DIMS[1] + ACT_DIMS[1] * ACT_DIMS[2] + ACT_DIMS[2];
  let mut flat = build_mlp_flat_custom(&ACT_DIMS, POLICY_BASE_SEED ^ 0xAC7_2026_D1);
  // Shrink final layer weights so z=0 starts near identity (small bounded deviations from BC).
  let last_w_start = ACT_DIMS[0] * ACT_DIMS[1] + ACT_DIMS[1];
  let last_w_end = last_w_start + ACT_DIMS[1] * ACT_DIMS[2];
  for w in &mut flat[last_w_start..last_w_end] { *w *= 0.12; }
  let n = flat.len().min(n_total);
  let scale = 0.55 / (ES_Z_DIM as f64).sqrt();
  for j in 0..ES_Z_DIM {
    let zj = z.get(j).copied().unwrap_or(0.0).clamp(-4.0, 4.0);
    if zj.abs() < 1e-12 { continue; }
    let mut rng = SmallRng(0x7A11_C0DE_2026_D4u64 ^ (j as u64).wrapping_mul(0xD1B5_4A32_D192_ED03));
    for i in 0..n { flat[i] += (scale * zj * rng.gauss()) as f32; }
  }
  TinyMlp::from_flat_values(&ACT_DIMS, &flat)
}

fn build_policy_model(mode: u8, z: &[f64], dims_override: Option<Vec<usize>>, use_ppo_base: bool) -> Result<Option<PolicyModel>, String> {
  if mode == 0 || mode == 2 || mode == 4 || mode == 5 { return Ok(None); }
  if mode == 3 {
    // Arm A upstream native Cand candidate scorer: [56, 24, 1] scorer MLP, 24-dim subspace ES.
    let dims = vec![marine_autonomy::learning::policy::POLICY_IN_DIM, 24, 1];
    let mut flat = build_mlp_flat_custom(&dims, POLICY_BASE_SEED ^ 0xCA4D);
    let scale = 0.28 / (ES_Z_DIM as f64).sqrt();
    for j in 0..ES_Z_DIM {
      let zj = z.get(j).copied().unwrap_or(0.0).clamp(-4.0, 4.0);
      if zj.abs() < 1e-12 { continue; }
      let mut rng = SmallRng(0xCA4D_2026_7777_1111u64 ^ (j as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15));
      for i in 0..flat.len() { flat[i] += (scale * zj * rng.gauss()) as f32; }
    }
    let policy = TinyMlp::from_flat_values(&dims, &flat)?;
    let value = TinyMlp::new(vec![CTX_FEAT_DIM, 1])?;
    return Ok(Some(PolicyModel::Cand { policy, value }));
  }
  if mode == 1 && use_ppo_base {
    // PPO-pretrained local policy (policy_weight_ppo.best.txt) is the exact z=0 centre of ES.
    // ES then refines in a bounded 12-dim deterministic random subspace around PPO weights.
    if let Ok(pm) = PolicyModel::from_text(PPO_SEED_TXT) {
      if let PolicyModel::Weight { policy, value, log_std } = pm {
        let dims_p = policy.dims.clone();
        let mut flat = policy.to_flat_values();
        let n = flat.len();
        let scale = 0.045 / (ES_Z_DIM as f64).sqrt();
        for j in 0..ES_Z_DIM {
          let zj = z.get(j).copied().unwrap_or(0.0).clamp(-4.0, 4.0);
          if zj.abs() < 1e-12 { continue; }
          let mut rng = SmallRng(0x51A7_BEE1_2027_0128u64 ^ (j as u64).wrapping_mul(0xD1B5_4A32_D192_ED03));
          for i in 0..n { flat[i] += (scale * zj * rng.gauss()) as f32; }
        }
        let p_new = TinyMlp::from_flat_values(&dims_p, &flat)?;
        return Ok(Some(PolicyModel::Weight { policy: p_new, value, log_std }));
      }
    }
  }
  let dims = dims_override.unwrap_or_else(|| vec![CTX_FEAT_DIM, 8, N_WEIGHT_DIMS]);
  let base_flat = build_mlp_flat_custom(&dims, POLICY_BASE_SEED);
  let n = base_flat.len();
  let mut flat = base_flat;
  let scale = 0.35 / (ES_Z_DIM as f64).sqrt();
  for j in 0..ES_Z_DIM {
    let zj = z.get(j).copied().unwrap_or(0.0).clamp(-4.0, 4.0);
    if zj.abs() < 1e-12 { continue; }
    let mut rng = SmallRng(0x9E37_79B9_7F4A_7C15u64 ^ (j as u64).wrapping_mul(0xD1B5_4A32_D192_ED03));
    for i in 0..n { flat[i] += (scale * zj * rng.gauss()) as f32; }
  }
  let policy = TinyMlp::from_flat_values(&dims, &flat)?;
  let value = TinyMlp::new(vec![CTX_FEAT_DIM, 1])?;
  Ok(Some(PolicyModel::Weight { policy, value, log_std: vec![-0.7; N_WEIGHT_DIMS] }))
}

fn build_mlp_flat_custom(dims: &[usize], seed: u64) -> Vec<f32> {
  let mut rng = SmallRng(seed ^ 0xA5A5_5A5A_1234_5678);
  let mut out = Vec::new();
  for l in 0..dims.len() - 1 {
    let nin = dims[l] as f64;
    let nout = dims[l + 1];
    let s = (2.0 / (nin + nout as f64)).sqrt();
    for _ in 0..(dims[l] * nout) { out.push((rng.gauss() * s) as f32); }
    for _ in 0..nout { out.push(0.0f32); }
  }
  out
}

fn configure_policy(pj: Option<&Json>, req: &Json) {
  let p = pb();
  p.shield_brain.reset_with_json(req);
  p.step_ctr = 0;
  p.has_ah = false;
  p.final_arrived = false;
  p.act_model = None;
  p.avoid_side = 0.0;
  p.avoid_hold_until_ms = 0;
  p.no_port_turn = false;
  p.br_init = false;
  p.br_last_ts = 0;
  p.br_vn = 0.0; p.br_ve = 0.0; p.gnss_hold = false; p.gnss_innov_m = 0.0;
  p.yaw_rate_est = 0.0; p.prev_hdg_ctrl = 0.0; p.ctrl_last_ts = 0; p.sog_filt = 0.0; p.thrust_i = 0.0; p.ctrl_init = false;
  p.voyage_cap_m = req.num_or("voyage_wp_capture_m", 0.0);
  p.own_len_m = req.num_or("own_length_m", 6.5).clamp(2.0, 120.0);
  p.own_beam_m = req.num_or("own_beam_m", 2.2).clamp(0.5, 30.0);
  // Store compacted no_go polygons in local NED for L0 hull-footprint obstacle guard.
  p.ng_polys_ned.clear();
  let origin = p.shield_brain.brain.origin;
  if let Some(polys) = req.get("no_go").and_then(|n| n.as_arr()) {
    for poly in polys.iter() {
      let pts: Vec<(f64, f64)> = poly.as_arr().map(|arr| {
        arr.iter().filter_map(|v| {
          let a = v.as_arr()?; if a.len() < 2 { return None; }
          let la = a[0].as_f64()?; let lo = a[1].as_f64()?;
          let ned = to_local_ned(origin, GeoPoint { lat: la, lon: lo });
          Some((ned.x, ned.y))
        }).collect()
      }).unwrap_or_default();
      if pts.len() >= 3 { p.ng_polys_ned.push(pts); }
    }
  }
  p.last_ah_hdg = 0.0;
  p.last_ah_spd = 0.0;
  p.last_base_hdg = 0.0;
  p.last_base_spd = -1.0;
  p.use_gru = pj.map(|j| j.bool_or("use_gru", true)).unwrap_or(true);
  p.use_ppo_base = pj.map(|j| j.bool_or("use_ppo_base", true)).unwrap_or(true);
  p.gru_hist.clear();
  p.gru_last_rec_ts = 0;
  p.cw = [0.0; 12];
  if let Some(arr) = pj.and_then(|j| j.get("cw")).and_then(|a| a.as_arr()) {
    for k in 0..12.min(arr.len()) { p.cw[k] = arr[k].as_f64().unwrap_or(0.0).clamp(-2.4, 2.4); }
  }
  p.cand_offs = pj.and_then(|j| j.get("cand_offs")).and_then(|a| a.as_arr())
    .map(|arr| arr.iter().filter_map(|v| v.as_f64().map(|x| x.clamp(-90.0, 90.0))).collect())
    .unwrap_or_else(|| vec![-50.0, -40.0, -30.0, -22.0, -16.0, -10.0, -4.0, 0.0, 4.0, 10.0, 16.0, 22.0, 30.0, 40.0, 52.0, 64.0]);
  if p.cand_offs.is_empty() { p.cand_offs = vec![0.0]; }
  p.cand_spd_fracs = pj.and_then(|j| j.get("cand_spd_fracs")).and_then(|a| a.as_arr())
    .map(|arr| arr.iter().filter_map(|v| v.as_f64().map(|x| x.clamp(0.1, 1.3))).collect())
    .unwrap_or_else(|| vec![1.0, 0.85, 0.62]);
  if p.cand_spd_fracs.is_empty() { p.cand_spd_fracs = vec![1.0]; }
  p.ok_cpa_extra_m = pj.map(|j| j.num_or("ok_cpa_extra_m", 1.0)).unwrap_or(1.0).clamp(0.0, 12.0);
  let mut scfg = SimplexConfig::default();
  scfg.min_cpa_m = 35.0;
  scfg.hold_ms = 8_000;
  if let Some(c) = req.get("config") {
    scfg.nogo_margin_m = c.num_or("nogo_guard_m", scfg.nogo_margin_m).clamp(5.0, 80.0);
  }
  match pj {
    Some(j) if j.bool_or("enabled", true) => {
      p.enabled = true;
      p.mode = j.num_or("mode", 0.0).clamp(0.0, 5.0) as u8;
      p.use_shield = j.bool_or("use_shield", true);
      p.replan_every = j.num_or("replan_every", 2.0).clamp(1.0, 10.0) as u64;
      scfg.min_cpa_m = j.num_or("shield_min_cpa_m", scfg.min_cpa_m).clamp(20.0, 150.0);
      scfg.hold_ms = j.num_or("shield_hold_ms", scfg.hold_ms as f64).clamp(0.0, 60_000.0) as u64;
      let mut cs = [1.0; N_WEIGHT_DIMS];
      if let Some(arr) = j.get("cost_scale").and_then(|a| a.as_arr()) {
        for k in 0..N_WEIGHT_DIMS.min(arr.len()) { cs[k] = arr[k].as_f64().unwrap_or(1.0).clamp(0.05, 10.0); }
      }
      p.cost_scale = cs;
      let z: Vec<f64> = j.get("z").and_then(|a| a.as_arr()).map(|arr| arr.iter().map(|v| v.as_f64().unwrap_or(0.0)).collect()).unwrap_or_default();
      let dims = j.get("dims").and_then(|a| a.as_arr()).map(|arr| arr.iter().filter_map(|v| v.as_f64().map(|x| x as usize)).collect::<Vec<_>>());
      p.model = build_policy_model(p.mode, &z, dims, p.use_ppo_base).unwrap_or(None);
      if p.mode == 2 { p.act_model = build_action_model(&z).ok(); }
    }
    _ => {
      p.enabled = false;
      p.model = None;
      p.use_shield = true;
    }
  }
  p.shield_brain.shield = SimplexShield::new(scfg);
  p.shield_brain.policy = None;
  p.gru = if p.enabled && p.use_gru { TrajPredictor::from_text(GRU_H64_TXT).ok().map(Arc::new) } else { None };
  // Protocol v6: Simplex safety shield uses deterministic CV extrapolation (predictor = None).
  // Upstream step_shielded_json calls note_target_history (0.1 s ownship-relative pushes) AND then
  // manually appends cur_rel again before GRU inference, corrupting the 2 s GRU sequence with duplicate
  // tail samples and making step_shielded_json pred_path diverge from eval_candidate_batch pred_path.
  // Keeping predictor=None guarantees AH pre-screen and shield rollout evaluate IDENTICAL trajectories;
  // GRU is used only as an advisory predictor inside the AH policy layer (see gru_advisory_penalty).
  p.shield_brain.brain.predictor = None;
}

fn configure_perception(cfg: Option<&Json>, req: &Json) {
  let pc = perc();
  pc.mode = 0;
  match cfg {
    Some(c) => {
      let m = c.str_or("mode", "off");
      if m != "raw_plots" && m != "nmea" { return; }
      pc.mode = if m == "raw_plots" { 1 } else { 2 };
      pc.tm = TrackManager::new();
      pc.tm.gate_m = c.num_or("gate_m", 70.0).clamp(30.0, 250.0);
      pc.tm.max_age_ms = c.num_or("max_age_ms", 20_000.0).clamp(3000.0, 60_000.0) as u64;
      pc.vel_window_ms = c.num_or("vel_window_ms", 12_000.0).clamp(4000.0, 25_000.0) as u64;
      pc.confirm_hits = c.num_or("confirm_hits", 3.0).clamp(1.0, 8.0) as usize;
      pc.non_ais_coast_ms = c.num_or("non_ais_coast_ms", 6_500.0).clamp(1_000.0, 30_000.0) as u64;
      pc.non_ais_max_sog_ms = c.num_or("non_ais_max_sog_ms", 12.0).clamp(2.0, 30.0);
      pc.feed = SensorFeed::new();
      pc.pos_hist.clear();
      pc.fish_map.clear();
      pc.nav_map.clear();
      pc.vis_attr_map.clear();
      pc.last_fused_count = 0;
      pc.last_raw_count = 0;
      pc.last_fused_json = "[]".to_string();
      let o = req.get("origin");
      let lat = o.and_then(|v| v.idx(0).or_else(|| v.get("lat"))).and_then(|x| x.as_f64()).unwrap_or(30.0);
      let lon = o.and_then(|v| v.idx(1).or_else(|| v.get("lon"))).and_then(|x| x.as_f64()).unwrap_or(120.0);
      pc.origin = GeoPoint { lat, lon };
    }
    None => {}
  }
}

// Json::get with numeric index helper — extend via trait below for array indexing
trait JsonIdx { fn idx(&self, i: usize) -> Option<&Json>; }
impl JsonIdx for Json {
  fn idx(&self, i: usize) -> Option<&Json> { self.as_arr().and_then(|a| a.get(i)) }
}

#[allow(clippy::too_many_arguments)]
fn obs_to_json_full(source: &str, mmsi: u64, lat: f64, lon: f64, sog: f64, cog: f64, nav_status: i32, is_fish: bool, marine_kind: &str, pattern: &str, day_shape: &str, arb_reason: &str) -> String {
  // Omit mmsi when 0 so upstream target_hist fallback key `10_000_000 + idx` stays unique per non-AIS track
  // instead of collapsing every non-AIS track into key 0.
  let mmsi_field = if mmsi > 0 { format!("\"mmsi\":{},", mmsi) } else { String::new() };
  format!(
    "{{\"source\":\"{}\",{}\"lat\":{:.7},\"lon\":{:.7},\"sog_ms\":{:.4},\"cog_deg\":{:.3},\"heading_deg\":{:.3},\"nav_status\":{},\"is_fishing\":{},\"marine_kind\":{},\"light_pattern\":{},\"day_shape\":{},\"arb_reason\":{}}}",
    source, mmsi_field, lat, lon, sog.max(0.0), norm_deg(cog), norm_deg(cog), nav_status, is_fish,
    json_str(marine_kind), json_str(pattern), json_str(day_shape), json_str(arb_reason)
  )
}

fn non_fish_kind_name(k: &str) -> String {
  match k {
    "PowerDrivenUnknown" | "CargoOrTanker" | "Sailing" | "ConstrainedDraftOrRam" | "NotUnderCommand"
    | "AtAnchorOrMoored" | "SmallCraftKayak" | "PersonInWater" | "BuoyOrMarker" | "FloatingDebris" | "UnknownVessel" => k.to_string(),
    "FishingEngaged" => "PowerDrivenUnknown".to_string(),
    _ => "UnknownVessel".to_string(),
  }
}

fn pattern_from_lights(lights: Option<&Json>) -> String {
  let mut has_red = false;
  let mut has_green = false;
  let mut has_white = false;
  let mut n = 0usize;
  if let Some(arr) = lights.and_then(|l| l.as_arr()) {
    for l in arr {
      n += 1;
      match l.str_or("color", "Unknown") {
        "Red" => has_red = true,
        "Green" => has_green = true,
        "White" => has_white = true,
        _ => {}
      }
    }
  }
  if n == 0 { return "none".into(); }
  if n == 1 && has_white { return "single_white".into(); }
  if has_green && has_white && n == 2 { return "green_over_white".into(); }
  if has_red && has_white && n == 2 { return "red_over_white".into(); }
  if has_red && has_green && !has_white { return "sidelights".into(); }
  "multi_color".into()
}

/// COLREGs-aware fishing engagement arbitration ("appearance fishing hull != legal fishing operation").
/// Inputs are ONLY sensor-level fused track attributes (vision appearance class, LightColor-derived
/// pattern, day_shape, AIS radio nav_status, and fused ground speed SOG) — never scenario ground truth.
/// Safety rule: AIS nav_status=7 is an authoritative vessel fishing declaration; when AIS explicitly
/// reports ordinary underway (nav_status=0) at transit speed, appearance-only fishing hulls are NOT
/// treated as engaged fishing unless corroborated by fishing light stack or day shape at operation speed.
fn arbitrate_track_fishing(vis: Option<(&str, &str, &str)>, ais_nav: Option<i32>, ais_fish: bool, sog_ms: f64) -> (bool, String, String) {
  let sog = sog_ms.max(0.0);
  if ais_nav == Some(7) {
    return (true, "FishingEngaged".into(), "ais_nav7_declared".into());
  }
  if ais_nav == Some(1) {
    return (false, "AtAnchorOrMoored".into(), "ais_nav1_anchor".into());
  }
  if ais_fish && ais_nav != Some(0) {
    return (true, "FishingEngaged".into(), "ais_fish_flag".into());
  }
  let (vkind, pattern, dshape) = match vis {
    Some(v) => v,
    None => {
      if ais_nav == Some(0) {
        return (false, "PowerDrivenUnknown".into(), "ais0_no_vis".into());
      }
      return (false, "UnknownVessel".into(), "no_vis_observed".into());
    }
  };
  let night_fish_light = pattern == "red_over_white" || pattern == "green_over_white";
  let fish_day_shape = matches!(dshape, "two_cones_apex_together" | "two_cones" | "fishing_two_cones");
  let appearance_fish = vkind == "FishingEngaged";

  if ais_nav == Some(0) {
    if night_fish_light || fish_day_shape {
      if sog <= 4.6 { return (true, "FishingEngaged".into(), "lights_or_shape_override_ais0".into()); }
      return (false, "PowerDrivenUnknown".into(), "fast_ais0_transit_conflict".into());
    }
    return (false, non_fish_kind_name(vkind), "ais0_transit_overrides_appearance".into());
  }
  if night_fish_light || fish_day_shape {
    if sog <= 5.2 {
      return (true, "FishingEngaged".into(), if night_fish_light { "fishing_light_pattern" } else { "fishing_day_shape" }.into());
    }
    return (false, "PowerDrivenUnknown".into(), "fish_signal_but_high_sog".into());
  }
  if appearance_fish {
    if sog <= 3.2 { return (true, "FishingEngaged".into(), "appearance_low_sog_uncorroborated".into()); }
    return (false, "PowerDrivenUnknown".into(), "appearance_only_high_sog_rejected".into());
  }
  (false, non_fish_kind_name(vkind), "vision_non_fishing_class".into())
}

/// Run Step 3 perception: raw plots or NMEA/N2K frames -> Rust fusion -> TrackManager
/// -> velocity estimation & dead reckoning -> returns (observations_json, own_override_json).
fn run_perception(req: &Json, ts_ms: u64) -> (String, Option<String>) {
  let own_j = req.get("own");
  let og = own_j.map(|o| o.num_or("sog_ms", 0.0)).unwrap_or(0.0).max(0.0);
  let oh = norm_deg(own_j.map(|o| o.num_or("heading_deg", 0.0)).unwrap_or(0.0));
  let mut own_vs = VesselState {
    timestamp_ms: ts_ms,
    position: GeoPoint { lat: own_j.map(|o| o.num_or("lat", 30.0)).unwrap_or(30.0), lon: own_j.map(|o| o.num_or("lon", 120.0)).unwrap_or(120.0) },
    heading_deg: oh,
    cog_deg: norm_deg(own_j.map(|o| o.num_or("cog_deg", oh)).unwrap_or(oh)),
    sog_ms: og,
    stw_ms: own_j.map(|o| o.num_or("stw_ms", og)).unwrap_or(og),
    roll_deg: 0.0, pitch_deg: 0.0, current: Vec2::default(),
    rudder_deg: own_j.map(|o| o.num_or("rudder_deg", 0.0)).unwrap_or(0.0), thrust_pct: 50.0,
  };

  let mode = perc().mode;
  let mut raw_obs: Vec<Observation> = Vec::new();
  let mut vis_attrs: Vec<VisAttr> = Vec::new();
  // Light-only night detections without a visible waterline carry bearing + light attributes but NO range
  let mut vis_brg_attrs: Vec<(f64, String, String, String)> = Vec::new();
  if mode == 1 {
    if let Some(arr) = req.get("raw_plots").and_then(|a| a.as_arr()) {
      for p in arr {
        let kind = p.str_or("kind", "radar");
        match kind {
          "ais" => {
            let mmsi = p.num_or("mmsi", 0.0) as u32;
            let pos = GeoPoint { lat: p.num_or("lat", own_vs.position.lat), lon: p.num_or("lon", own_vs.position.lon) };
            let mut o = ais_observation(mmsi, pos, p.num_or("sog_ms", 0.0), p.num_or("cog_deg", 0.0), p.num_or("heading_deg", p.num_or("cog_deg", 0.0)));
            if mmsi == 0 { o.mmsi = None; }
            if let Some(c) = p.get("confidence").and_then(|v| v.as_f64()) { o.confidence = c.clamp(0.1, 0.99); }
            if mmsi > 0 {
              perc().fish_map.insert(mmsi, p.bool_or("is_fishing", false));
              let ns = p.get("nav_status").and_then(|v| v.as_f64()).unwrap_or(if p.bool_or("is_fishing", false) { 7.0 } else { 0.0 });
              perc().nav_map.insert(mmsi, ns);
            }
            raw_obs.push(o);
          }
          "vision" | "vision_v2" => {
            let is_v2 = kind == "vision_v2";
            let brg_v = p.num_or("bearing_rel_deg", 0.0);
            let range_opt = p.get("range_m").and_then(|v| v.as_f64())
              .or_else(|| p.get("ipm_range_coarse_m").and_then(|v| v.as_f64()))
              .filter(|r| r.is_finite() && *r >= 15.0 && *r <= 4000.0);
            if let Some(rng_v) = range_opt {
              let rng_v = rng_v.clamp(15.0, 4000.0);
              // Coarse IPM vision range must never dominate radar in TrackManager -> cap confidence for vision_v2
              let conf_v = if is_v2 { p.num_or("confidence", 0.45).clamp(0.22, 0.62) } else { p.num_or("confidence", 0.7) };
              raw_obs.push(vision_observation(&own_vs, brg_v, rng_v, conf_v));
              if is_v2 {
                let vkind = p.str_or("vision_kind", p.str_or("marine_kind", p.str_or("kind_label", "UnknownVessel"))).to_string();
                let day_shape = p.str_or("day_shape", "unknown").to_string();
                let pattern = match p.get("light_pattern").and_then(|v| v.as_str()) {
                  Some(s) if !s.is_empty() => s.to_string(),
                  _ => pattern_from_lights(p.get("lights")),
                };
                let pos = dead_reckon(own_vs.position, norm_deg(own_vs.heading_deg + brg_v), rng_v);
                vis_attrs.push(VisAttr { pos, vkind, pattern, day_shape });
              }
            } else if is_v2 {
              // Bearing-only light observation: NEVER inject a fabricated range into TrackManager; associate by bearing below.
              let vkind = p.str_or("vision_kind", p.str_or("marine_kind", p.str_or("kind_label", "UnknownVessel"))).to_string();
              let day_shape = p.str_or("day_shape", "unknown").to_string();
              let pattern = match p.get("light_pattern").and_then(|v| v.as_str()) {
                Some(s) if !s.is_empty() => s.to_string(),
                _ => pattern_from_lights(p.get("lights")),
              };
              vis_brg_attrs.push((brg_v, vkind, pattern, day_shape));
            }
          }
          _ => {
            raw_obs.push(radar_observation(&own_vs, p.num_or("bearing_deg", oh), p.num_or("range_m", 500.0), p.num_or("snr_db", 10.0)));
          }
        }
      }
    }
  } else if mode == 2 {
    let mut n_lines = 0usize;
    if let Some(arr) = req.get("io_lines").and_then(|a| a.as_arr()) {
      for l in arr {
        if let Some(s) = l.as_str() {
          perc().feed.ingest(s);
          n_lines += 1;
        }
      }
    }
    let li = perc().feed.drain();
    li.own.apply(&mut own_vs);
    if li.own.heading_deg.is_none() {
      own_vs.heading_deg = li.own.cog_deg.unwrap_or(oh);
    }
    for o in &li.observations {
      if let Some(m) = o.mmsi { perc().fish_map.entry(m).or_insert(false); }
    }
    raw_obs = li.observations;
    perc().last_raw_count = if n_lines > 0 { raw_obs.len() } else { 0 };
  }

  let n_raw = raw_obs.len();
  let tracks = perc().tm.update(&own_vs, &raw_obs, ts_ms);
  let mut items: Vec<String> = Vec::new();
  let now_ts = ts_ms;
  for t in &tracks {
    let last_seen = t.last_seen_ms;
    let age_s = now_ts.saturating_sub(last_seen) as f64 / 1000.0;
    let mut pos = t.position;
    let mut sog = t.sog_ms.max(0.0);
    let mut cog = norm_deg(t.cog_deg);
    let is_ais = t.mmsi.is_some();
    // Record each distinct measurement timestamp once (TrackManager sets last_seen_ms = ts_ms only on a fresh plot hit).
    let win_ms = perc().vel_window_ms.max(8_000);
    let vh_len: usize;
    let mut pts_geo: Vec<(u64, GeoPoint)> = Vec::new();
    {
      let vh = perc().pos_hist.entry(t.track_id).or_default();
      if vh.back().map(|b| b.0 != last_seen).unwrap_or(true) { vh.push_back((last_seen, t.position)); }
      while vh.len() > 2 && vh.front().map(|f| last_seen.saturating_sub(f.0) > win_ms).unwrap_or(false) { vh.pop_front(); }
      vh_len = vh.len();
      for &(ms, p) in vh.iter() { pts_geo.push((ms, p)); }
    }
    let mut already_dr = false;
    if !is_ais {
      // ARPA-style M-of-N track confirmation + bounded coasting + outlier-resistant velocity/position consensus.
      // Upstream TrackManager has no hit counter and emits 1-plot radar clutter immediately for max_age_ms (20 s);
      // without this gate every clutter blob becomes a phantom stationary/high-speed contact in COLREGs/Shield.
      let confirm_hits = perc().confirm_hits;
      let coast_ms = perc().non_ais_coast_ms;
      let age_ms = now_ts.saturating_sub(last_seen);
      let fast_close_ok = t.range_m < 260.0 && vh_len >= confirm_hits.saturating_sub(1).max(2) && age_ms <= coast_ms;
      let normal_ok = vh_len >= confirm_hits && age_ms <= coast_ms;
      if !(normal_ok || fast_close_ok) { continue; }

      if pts_geo.len() >= 2 {
        let orig = perc().origin;
        let pts_ned: Vec<(f64, f64, f64)> = pts_geo.iter().map(|(ms, p)| {
          let n = to_local_ned(orig, *p); ((*ms as f64) / 1000.0, n.x, n.y)
        }).collect();
        let mut vns: Vec<f64> = Vec::new();
        let mut ves: Vec<f64> = Vec::new();
        for i in 0..pts_ned.len() {
          for j in (i + 1)..pts_ned.len() {
            let dt = pts_ned[j].0 - pts_ned[i].0;
            if dt >= 1.2 { vns.push((pts_ned[j].1 - pts_ned[i].1) / dt); ves.push((pts_ned[j].2 - pts_ned[i].2) / dt); }
          }
        }
        if !vns.is_empty() {
          vns.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
          ves.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
          let vn = vns[vns.len() / 2];
          let ve = ves[ves.len() / 2];
          let spd = (vn * vn + ve * ve).sqrt();
          let cap = perc().non_ais_max_sog_ms;
          if spd <= cap {
            sog = spd;
            if spd > 0.25 { cog = norm_deg(ve.atan2(vn).to_degrees()); } else { cog = own_vs.cog_deg; }
            // Consensus position at now_ts: median across per-sample forward-projected positions
            let t_now = now_ts as f64 / 1000.0;
            let mut ps_n: Vec<f64> = Vec::new();
            let mut ps_e: Vec<f64> = Vec::new();
            for p in &pts_ned { ps_n.push(p.1 + vn * (t_now - p.0)); ps_e.push(p.2 + ve * (t_now - p.0)); }
            ps_n.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            ps_e.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            let cn = ps_n[ps_n.len() / 2];
            let ce = ps_e[ps_e.len() / 2];
            let p_north = dead_reckon(orig, if cn >= 0.0 { 0.0 } else { 180.0 }, cn.abs());
            pos = dead_reckon(p_north, if ce >= 0.0 { 90.0 } else { 270.0 }, ce.abs());
            already_dr = true;
          } else {
            // Implausible jump velocity from clutter association: hold last position, treat as slow/stationary
            sog = 0.0;
          }
        }
      }
    }
    // Dead-reckon track forward from last measurement timestamp to current cycle
    let dr_s = age_s.clamp(0.0, 30.0);
    if !already_dr && dr_s > 0.3 && sog > 0.05 { pos = dead_reckon(pos, cog, sog * dr_s); }

    // Associate vision_v2 appearance / LightColor pattern / day_shape to the fused track (spatial gate 95 m)
    perc().vis_attr_map.retain(|_, v| now_ts.saturating_sub(v.0) <= 20_000);
    let mut best_va: Option<&VisAttr> = None;
    let mut best_d = 95.0;
    for va in &vis_attrs {
      let d = distance_m(pos, va.pos);
      if d < best_d { best_d = d; best_va = Some(va); }
    }
    if let Some(va) = best_va {
      perc().vis_attr_map.insert(t.track_id, (now_ts, va.vkind.clone(), va.pattern.clone(), va.day_shape.clone()));
    } else if !vis_brg_attrs.is_empty() {
      // Match bearing-only light observations to an existing track within angular tolerance
      let trk_abs_brg = bearing_deg(own_vs.position, pos);
      let mut best_b: Option<&(f64, String, String, String)> = None;
      let mut best_bd = 4.5;
      for bv in &vis_brg_attrs {
        let abs_b = norm_deg(own_vs.heading_deg + bv.0);
        let bd = angle_diff_deg(trk_abs_brg, abs_b).abs();
        if bd < best_bd { best_bd = bd; best_b = Some(bv); }
      }
      if let Some(bv) = best_b {
        perc().vis_attr_map.insert(t.track_id, (now_ts, bv.1.clone(), bv.2.clone(), bv.3.clone()));
      }
    }
    let cached_vis = perc().vis_attr_map.get(&t.track_id).filter(|v| now_ts.saturating_sub(v.0) <= 15_000).cloned();

    let mmsi_u = t.mmsi.unwrap_or(0);
    let ais_nav = if mmsi_u > 0 { perc().nav_map.get(&mmsi_u).copied().map(|x| x as i32) } else { None };
    let ais_fish = if mmsi_u > 0 { perc().fish_map.get(&mmsi_u).copied().unwrap_or(false) } else { false };
    let vis_tup: Option<(&str, &str, &str)> = cached_vis.as_ref().map(|v| (v.1.as_str(), v.2.as_str(), v.3.as_str()));
    let (is_fish, marine_kind, arb_reason) = arbitrate_track_fishing(vis_tup, ais_nav, ais_fish, sog);
    let nav_status_out = if is_fish { 7 } else { ais_nav.unwrap_or(0) };
    let src = if t.mmsi.is_some() { "ais" } else { "radar" };
    items.push(obs_to_json_full(src, mmsi_u as u64, pos.lat, pos.lon, sog, cog, nav_status_out, is_fish, &marine_kind, cached_vis.as_ref().map(|v| v.2.as_str()).unwrap_or("none"), cached_vis.as_ref().map(|v| v.3.as_str()).unwrap_or("unknown"), &arb_reason));
  }
  perc().pos_hist.retain(|k, _| tracks.iter().any(|t| t.track_id == *k));
  perc().last_fused_count = items.len();
  perc().last_raw_count = n_raw;
  let fused_arr = format!("[{}]", items.join(","));
  perc().last_fused_json = fused_arr;

  let own_json = if mode == 2 {
    Some(format!(
      "{{\"lat\":{:.7},\"lon\":{:.7},\"heading_deg\":{:.3},\"cog_deg\":{:.3},\"sog_ms\":{:.4},\"stw_ms\":{:.4},\"gnss_valid\":true,\"rudder_deg\":{:.2}}}",
      own_vs.position.lat, own_vs.position.lon, own_vs.heading_deg, own_vs.cog_deg, own_vs.sog_ms, own_vs.stw_ms, own_vs.rudder_deg
    ))
  } else { None };

  (format!("[{}]", items.join(",")), own_json)
}

fn obs_target_key(o: &Json, idx: usize) -> u64 {
  match o.get("mmsi").and_then(|x| x.as_f64()) {
    Some(m) if m > 0.0 => m as u64,
    _ => 10_000_000 + idx as u64,
  }
}

fn sample_series_at_ms(series: &VecDeque<(u64, f64, f64, f64, f64, f64)>, t: u64) -> (f64, f64, f64, f64, f64) {
  if t <= series.front().unwrap().0 {
    let s = series.front().unwrap();
    return (s.1, s.2, s.3, s.4, s.5);
  }
  if t >= series.back().unwrap().0 {
    let s = series.back().unwrap();
    return (s.1, s.2, s.3, s.4, s.5);
  }
  let n = series.len();
  for i in 0..n.saturating_sub(1) {
    let a = &series[i];
    let b = &series[i + 1];
    if t >= a.0 && t <= b.0 {
      let span = (b.0 - a.0).max(1) as f64;
      let f = (t - a.0) as f64 / span;
      let lerp = |x: f64, y: f64| x + (y - x) * f;
      let dh = angle_diff_deg(b.5, a.5);
      return (lerp(a.1, b.1), lerp(a.2, b.2), lerp(a.3, b.3), lerp(a.4, b.4), norm_deg(a.5 + dh * f));
    }
  }
  let s = series.back().unwrap();
  (s.1, s.2, s.3, s.4, s.5)
}

/// Record observations into bridge-owned history in FIXED local NED frame (target ground position in
/// bridge origin frame), at most once per 0.5 s. Never touches upstream `brain.target_hist`.
fn gru_record_fixed_ned(p: &mut PolicyBridge, req: &Json, ts_ms: u64) {
  if !p.use_gru || p.gru.is_none() { return; }
  if p.gru_last_rec_ts != 0 && ts_ms.saturating_sub(p.gru_last_rec_ts) < 400 { return; }
  let origin = p.shield_brain.brain.origin;
  if let Some(arr) = req.get("observations").and_then(|o| o.as_arr()) {
    for (idx, o) in arr.iter().enumerate() {
      let key = obs_target_key(o, idx);
      let lat = o.num_or("lat", origin.lat);
      let lon = o.num_or("lon", origin.lon);
      let ned = to_local_ned(origin, GeoPoint { lat, lon });
      let sog = o.num_or("sog_ms", 0.0).max(0.0);
      let cog = norm_deg(o.num_or("cog_deg", 0.0));
      let thdg = norm_deg(o.num_or("heading_deg", cog));
      let vn = cog.to_radians().cos() * sog;
      let ve = cog.to_radians().sin() * sog;
      let entry = p.gru_hist.entry(key).or_default();
      if entry.back().map(|b| b.0 >= ts_ms).unwrap_or(false) {
        while entry.back().map(|b| b.0 >= ts_ms).unwrap_or(false) { entry.pop_back(); }
      }
      entry.push_back((ts_ms, ned.x, ned.y, vn, ve, thdg));
      while entry.len() > 96 || entry.front().map(|f| ts_ms.saturating_sub(f.0) > 45_000).unwrap_or(false) { entry.pop_front(); }
    }
  }
  p.gru_last_rec_ts = ts_ms;
}

/// AH-layer GRU advisory penalty: predicts target ground NED at t=20 s and t=40 s using a clean
/// 2.000 s cadence sequence (last sample at t_now minus bridge DR offset), then penalizes candidate
/// headings whose ownship 20 s / 40 s positions come within `band_hi` of the predicted positions.
/// Purely advisory inside AH cost; Simplex hard safety remains CV-based and identical to pre-screen.
/// Returns predicted target ground NED points `(t20_n, t20_e, t40_n, t40_e)` in bridge origin frame
/// for up to 5 nearby targets (within 550 m), computed once per replan with exact 2 s cadence history.
fn gru_advisory_targets(p: &PolicyBridge, req: &Json, ts_ms: u64, own_pos: GeoPoint) -> Vec<(f64, f64, f64, f64)> {
  let mut out = Vec::new();
  if !p.use_gru { return out; }
  let pr = match &p.gru { Some(g) => g, None => return out };
  let origin = p.shield_brain.brain.origin;
  let own_ned = to_local_ned(origin, own_pos);
  let hdg = norm_deg(req.get("own").map(|o| o.num_or("heading_deg", 0.0)).unwrap_or(0.0));
  if let Some(arr) = req.get("observations").and_then(|o| o.as_arr()) {
    let mut cands: Vec<(f64, usize, f64, f64)> = Vec::new();
    for (idx, o) in arr.iter().enumerate() {
      let lat = o.num_or("lat", origin.lat);
      let lon = o.num_or("lon", origin.lon);
      let ned = to_local_ned(origin, GeoPoint { lat, lon });
      let d = ((ned.x - own_ned.x).powi(2) + (ned.y - own_ned.y).powi(2)).sqrt();
      if d <= 550.0 { cands.push((d, idx, ned.x, ned.y)); }
    }
    cands.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    for (_, idx, nx, ny) in cands.into_iter().take(5) {
      let key = obs_target_key(&arr[idx], idx);
      let series = match p.gru_hist.get(&key) { Some(s) if !s.is_empty() => s, _ => continue };
      let mut samples: Vec<(f64, f64, f64, f64, f64)> = Vec::with_capacity(12);
      for k in (1..=11).rev() {
        let (xn, xe, vn, ve, th) = sample_series_at_ms(series, ts_ms.saturating_sub(k as u64 * 2000));
        samples.push((xn - own_ned.x, xe - own_ned.y, vn, ve, th));
      }
      let vn0 = samples.last().map(|s| s.2).unwrap_or(0.0);
      let ve0 = samples.last().map(|s| s.3).unwrap_or(0.0);
      let mp = pr.predict_samples(hdg, &samples);
      let off20 = mp.mean_pos_at(vn0, ve0, 1); // HORIZONS_S[1] = 20 s (offset from current target pos)
      let off40 = mp.mean_pos_at(vn0, ve0, 3); // HORIZONS_S[3] = 40 s
      out.push((nx + off20.0, ny + off20.1, nx + off40.0, ny + off40.1));
    }
  }
  out
}

// Physical braking envelope for terminal approach + arrival latch (protocol v6).
// Upstream linear P loiter (d - standoff) * gain can command > cruise speed inside loiter_enter_m,
// causing the ship to shoot past the final waypoint and oscillate back and forth.
fn terminal_braking_cap(d_fin: f64) -> f64 {
  // a_dec = 0.20 m/s^2 deceleration reserve, 14 m parking standoff inside the 60 m arrival gate
  (2.0 * 0.20 * (d_fin - 14.0).max(0.0)).sqrt().clamp(0.0, 8.0)
}

fn terminal_station_speed(d_fin: f64) -> f64 {
  if d_fin <= 9.0 { 0.0 } else { ((d_fin - 9.0) * 0.12).clamp(0.6, 2.5) }
}

fn trusted_own_pos(p: &PolicyBridge) -> GeoPoint {
  if p.br_init && (p.gnss_hold || distance_m(p.br_pos, p.shield_brain.brain.est_pos) > 25.0) { p.br_pos } else { p.shield_brain.brain.est_pos }
}

fn json_ser(j: &Json) -> String {
  match j {
    Json::Null => "null".to_string(),
    Json::Bool(b) => b.to_string(),
    Json::Num(n) => format!("{}", n),
    Json::Str(s) => json_str(s),
    Json::Arr(a) => format!("[{}]", a.iter().map(json_ser).collect::<Vec<_>>().join(",")),
    Json::Obj(m) => {
      let parts: Vec<String> = m.iter().map(|(k, v)| format!("{}:{}", json_str(k), json_ser(v))).collect();
      format!("{{{}}}", parts.join(","))
    }
  }
}

fn replace_own_position_in_input(input: &str, pos: GeoPoint, sog_ms: f64) -> Option<String> {
  let j = parse_json(input).ok()?;
  if let Json::Obj(mut map) = j {
    if let Some(own) = map.get_mut("own") {
      if let Json::Obj(om) = own {
        om.insert("lat".to_string(), Json::Num(pos.lat));
        om.insert("lon".to_string(), Json::Num(pos.lon));
        om.insert("sog_ms".to_string(), Json::Num(sog_ms));
        om.insert("gnss_valid".to_string(), Json::Bool(true));
      }
    }
    return Some(json_ser(&Json::Obj(map)));
  }
  None
}

fn update_terminal_latch(p: &mut PolicyBridge) {
  let b = &p.shield_brain.brain;
  if b.waypoints.is_empty() { p.final_arrived = false; return; }
  let last = b.wp_index >= b.waypoints.len() - 1;
  if !last { p.final_arrived = false; return; }
  let d_fin = { let pos = trusted_own_pos(p); let b2 = &p.shield_brain.brain; distance_m(pos, b2.waypoints[b2.waypoints.len() - 1]) };
  if !p.final_arrived && d_fin <= 22.0 { p.final_arrived = true; }
  else if p.final_arrived && d_fin > 55.0 { p.final_arrived = false; }
}

// Clean geometric LOS + segment heading (no noisy track-filter feedback into LOS angle)
fn clean_los_hdg(b: &marine_autonomy::lab::LabBrain, own_pos: GeoPoint) -> (f64, f64, f64) {
  if b.waypoints.is_empty() { return (0.0, 0.0, 0.0); }
  let last = b.waypoints.len() - 1;
  let cur = b.waypoints[b.wp_index.min(last)];
  if b.waypoints.len() >= 2 && b.wp_index > 0 {
    let prev = b.waypoints[b.wp_index - 1];
    let xte = cross_track_m(b.origin, own_pos, prev, cur);
    let seg = bearing_deg(prev, cur);
    let dist_wp = distance_m(own_pos, cur);
    let lead = (dist_wp * 0.45).clamp(b.cfg.xte_lead_m * 0.6, b.cfg.xte_lead_m * 1.5);
    let corr = (-xte).atan2(lead).to_degrees().clamp(-b.cfg.xte_max_corr_deg, b.cfg.xte_max_corr_deg);
    let mut los = norm_deg(seg + corr);
    if b.wp_index >= last && b.cfg.final_direct_bearing_m > 0.0 && dist_wp < b.cfg.final_direct_bearing_m && dist_wp > 1.0 {
      los = bearing_deg(own_pos, cur);
    }
    (los, seg, xte)
  } else {
    let brg = bearing_deg(own_pos, cur);
    (brg, brg, 0.0)
  }
}

fn cand_shield_ok(e: &marine_autonomy::lab::CandEval, los_h: f64, no_port_turn: bool) -> bool {
  e.safe && (!no_port_turn || marine_autonomy::core::geo::angle_diff_deg(e.heading_deg, los_h) >= -4.2)
}

fn unified_cand_j(e: &marine_autonomy::lab::CandEval, ref_spd: f64, min_cpa: f64, los_h: f64, prev_ah_h: f64, route_p: f64, side_p: f64) -> f64 {
  let d_off = marine_autonomy::core::geo::angle_diff_deg(e.heading_deg, los_h);
  let v_along = e.speed_ms * d_off.to_radians().cos();
  let j_prog = -100.0 * (v_along / ref_spd.max(0.5));
  let band_hi = (min_cpa * 1.3).max(58.0);
  let j_margin = if e.rollout_min_d < band_hi { (band_hi - e.rollout_min_d) * 1.2 } else { 0.0 };
  let j_smooth = marine_autonomy::core::geo::angle_diff_deg(e.heading_deg, prev_ah_h).abs() * 0.32;
  j_prog + j_margin + j_smooth + route_p + side_p
}

fn select_policy_proposal(p: &mut PolicyBridge, req: &Json) -> (f64, f64) {
  let ts_ms = req.num_or("ts_ms", 0.0).max(0.0) as u64;
  let own_j = req.get("own");
  let heading_deg = norm_deg(own_j.map(|o| o.num_or("heading_deg", 0.0)).unwrap_or(0.0));
  // Use trusted own position (brain est_pos normally, bridge DR when est_pos diverges >25 m)
  let est0 = trusted_own_pos(p);
  let lat = est0.lat;
  let lon = est0.lon;
  let sog_ms = own_j.map(|o| o.num_or("sog_ms", 0.0)).unwrap_or(0.0).max(0.0);
  let stw_ms = own_j.map(|o| o.num_or("stw_ms", sog_ms)).unwrap_or(sog_ms).max(0.0);
  let cruise = req.num_or("cruise_speed_ms", p.shield_brain.brain.cruise_speed_ms).max(0.5);
  let wp_count = p.shield_brain.brain.waypoints.len();
  let own_pos = GeoPoint { lat, lon };
  let (los_geo, seg_geo, _) = clean_los_hdg(&p.shield_brain.brain, own_pos);

  let mut ref_spd = cruise;
  if wp_count > 0 {
    let wi = p.shield_brain.brain.wp_index.min(wp_count - 1);
    let wp = p.shield_brain.brain.waypoints[wi];
    let dist_wp = distance_m(own_pos, wp);
    if wi + 1 >= wp_count {
      ref_spd = cruise.min(terminal_braking_cap(dist_wp)).max(0.4);
      if p.final_arrived { ref_spd = terminal_station_speed(dist_wp); }
    }
  }

  // Candidate headings are absolute, defined relative to clean geometric LOS (configurable grid).
  let offs = p.cand_offs.clone();
  let spd_fracs = p.cand_spd_fracs.clone();
  let mut cands: Vec<String> = Vec::with_capacity(offs.len() * spd_fracs.len());
  for &off in offs.iter() {
    for &sf in spd_fracs.iter() {
      cands.push(format!("{{\"heading_deg\":{:.3},\"speed_ms\":{:.3}}}", norm_deg(los_geo + off), (ref_spd * sf).max(0.0)));
    }
  }
  let min_cpa = p.shield_brain.shield.cfg.min_cpa_m;
  gru_record_fixed_ned(p, req, ts_ms);
  let own_ned0 = to_local_ned(p.shield_brain.brain.origin, own_pos);
  let gru_pts = gru_advisory_targets(p, req, ts_ms, own_pos);
  let gru_band = (min_cpa * 1.3).max(58.0) * 0.95;
  let gru_pen = |h: f64, s: f64| -> f64 {
    if gru_pts.is_empty() { return 0.0; }
    let hr = h.to_radians();
    let x20 = own_ned0.x + hr.cos() * s * 20.0; let y20 = own_ned0.y + hr.sin() * s * 20.0;
    let x40 = own_ned0.x + hr.cos() * s * 40.0; let y40 = own_ned0.y + hr.sin() * s * 40.0;
    let mut pen = 0.0;
    for &(a, b, c, d) in gru_pts.iter() {
      let d20 = ((x20 - a).powi(2) + (y20 - b).powi(2)).sqrt();
      let d40 = ((x40 - c).powi(2) + (y40 - d).powi(2)).sqrt();
      if d20 < gru_band { pen += (gru_band - d20) * 0.35; }
      if d40 < gru_band { pen += (gru_band - d40) * 0.25; }
    }
    pen
  };
  let eval_s = format!(
    "{{\"own\":{{\"lat\":{},\"lon\":{},\"heading_deg\":{},\"cog_deg\":{},\"sog_ms\":{}}},\"observations\":{},\"no_port_turn\":{},\"min_cpa_m\":{},\"cruise_speed_ms\":{},\"candidates\":[{}]}}",
    lat, lon, heading_deg, heading_deg, sog_ms, observations_json_array(req), p.no_port_turn, min_cpa, cruise, cands.join(",")
  );
  if let Ok(er) = parse_json(&eval_s) {
    let (_los_h, _seg_h, xte_c, evals) = p.shield_brain.brain.eval_candidate_batch(&er);
    if evals.is_empty() { return (los_geo, ref_spd); }
    let los_h = los_geo;
    let seg_h = seg_geo;
    let prev_ah_h = if p.has_ah { p.last_ah_hdg } else { los_h };
    let prev_ah_s = if p.has_ah { p.last_ah_spd } else { ref_spd };

    let route_pull = |e_hdg: f64| -> f64 {
      // Positive when candidate heading drives ship FURTHER away from track centerline (sign-aware)
      let rel_seg = marine_autonomy::core::geo::angle_diff_deg(e_hdg, seg_h).to_radians();
      xte_c * rel_seg.sin() * 1.5
    };
    let side_penalty = |e_hdg: f64, ts: u64, p: &PolicyBridge| -> f64 {
      let off = marine_autonomy::core::geo::angle_diff_deg(e_hdg, los_h);
      let mut pen = 0.0;
      // Gentle starboard preference for give-way encounters; route_pull handles XTE convergence
      if !p.no_port_turn && off < -10.0 { pen += 6.0; }
      if p.avoid_side != 0.0 && ts < p.avoid_hold_until_ms && off * p.avoid_side < -3.0 {
        pen += 38.0; // hysteresis against port<->starboard flip, route_pull still pulls home when clear
      }
      pen
    };
    let commit = |best_h: f64, straight_ok: bool, clear: bool, p: &mut PolicyBridge| {
      let off = marine_autonomy::core::geo::angle_diff_deg(best_h, los_h);
      if straight_ok && clear && off.abs() <= 6.0 {
        p.avoid_side = 0.0;
      } else if off > 8.0 {
        p.avoid_side = 1.0; p.avoid_hold_until_ms = ts_ms + 12_000;
      } else if off < -8.0 {
        p.avoid_side = -1.0; p.avoid_hold_until_ms = ts_ms + 12_000;
      }
    };
    // Check if straight-ahead cruise candidate is safe & clear
    let mut straight_safe = false; let mut straight_clear = false;
    for e in &evals {
      let off = marine_autonomy::core::geo::angle_diff_deg(e.heading_deg, los_h).abs();
      if off < 0.5 && (e.speed_ms - ref_spd).abs() < 0.05 {
        straight_safe = cand_shield_ok(e, los_h, p.no_port_turn);
        straight_clear = e.rollout_min_d >= 135.0 && e.min_d >= 120.0;
      }
    }

    // 2 m margin above shield min_cpa absorbs the 1-tick est_pos update between pre-screen and step_shielded_json.
    let ok_mask: Vec<bool> = evals.iter().map(|e| cand_shield_ok(e, los_h, p.no_port_turn) && e.rollout_min_d >= min_cpa + p.ok_cpa_extra_m).collect();

    if p.mode == 2 {
      if let Some(act_mlp) = &p.act_model {
        let ctx = ctx_features(los_h, seg_h, xte_c, heading_deg, stw_ms, cruise, prev_ah_h, ref_spd, &evals);
        let raw = act_mlp.forward(&ctx);
        let o0 = (raw[0] as f64).tanh();
        let o1 = (raw[1] as f64).tanh();
        let mut ah_h = norm_deg(los_h + o0 * 68.0);
        let mut ah_s = (ref_spd * (0.45 + 0.75 * (0.5 * (o1 + 1.0)))).clamp(0.0, cruise * 1.2);
        let direct_bad = (p.no_port_turn && marine_autonomy::core::geo::angle_diff_deg(ah_h, los_h) < -4.2) || {
          !evals.iter().any(|e| cand_shield_ok(e, los_h, p.no_port_turn) && marine_autonomy::core::geo::angle_diff_deg(e.heading_deg, ah_h).abs() < 3.0 && (e.speed_ms - ah_s).abs() < 0.6)
        };
        if direct_bad {
          let mut bj = f64::INFINITY; let mut found = false;
          for (i, e) in evals.iter().enumerate() {
            if !ok_mask[i] { continue; }
            let j = unified_cand_j(e, ref_spd, min_cpa, los_h, prev_ah_h, route_pull(e.heading_deg), side_penalty(e.heading_deg, ts_ms, p)) + gru_pen(e.heading_deg, e.speed_ms);
            if j < bj { bj = j; ah_h = e.heading_deg; ah_s = e.speed_ms; found = true; }
          }
          if !found { ah_h = heading_deg; ah_s = ref_spd.min(2.5); }
        }
        commit(ah_h, straight_safe, straight_clear, p);
        return (ah_h, ah_s.min(terminal_braking_cap_or_cruise(p, cruise)));
      }
    }

    if p.mode == 4 {
      // Direct 1-to-1 candidate scorer: every cw[k] directly adds a bounded weight term on a
      // physically interpretable candidate feature. cw=0 reproduces exact mode-0 unified_cand_j.
      // Hard safety still enforced by ok_mask + downstream SimplexShield + L0 hull guard.
      let band_hi = (min_cpa * 1.3).max(58.0);
      let mut bj = f64::INFINITY; let mut bi = 0usize; let mut found = false;
      for (i, e) in evals.iter().enumerate() {
        if !ok_mask[i] { continue; }
        let base_j = unified_cand_j(e, ref_spd, min_cpa, los_h, prev_ah_h, route_pull(e.heading_deg), side_penalty(e.heading_deg, ts_ms, p)) + gru_pen(e.heading_deg, e.speed_ms);
        let off_deg = marine_autonomy::core::geo::angle_diff_deg(e.heading_deg, los_h);
        let d_off = off_deg.to_radians();
        let v_along = e.speed_ms * d_off.cos();
        let f0 = v_along / ref_spd.max(0.5);                                     // [-1, 1]
        let f1 = ((band_hi - e.rollout_min_d) / 50.0).clamp(-2.0, 2.0);          // clearance shortfall
        let f2 = marine_autonomy::core::geo::angle_diff_deg(e.heading_deg, prev_ah_h).abs() / 45.0; // smoothness
        let f3 = (route_pull(e.heading_deg) / 45.0).clamp(-2.0, 2.0);            // xte convergence
        let f4 = off_deg / 45.0;                                                 // signed offset from LOS
        let f5 = side_penalty(e.heading_deg, ts_ms, p) / 40.0;                   // port/hysteresis
        let f6 = (gru_pen(e.heading_deg, e.speed_ms) / 50.0).clamp(0.0, 4.0);    // GRU predicted conflict
        let f7 = e.speed_ms / ref_spd.max(0.4) - 1.0;                            // speed reduction
        let f8 = (e.rollout_min_d.clamp(0.0, 250.0) / 250.0) - 0.4;              // extra clearance
        let f9 = ((60.0 - e.min_d) / 60.0).clamp(0.0, 2.0);                      // near CPA proximity
        let f10 = marine_autonomy::core::geo::angle_diff_deg(e.heading_deg, heading_deg).abs() / 60.0; // rudder effort
        let f11 = marine_autonomy::core::geo::angle_diff_deg(e.heading_deg, seg_h).abs() / 60.0; // seg alignment
        let j = base_j
          + p.cw[0] * 55.0 * f0 + p.cw[1] * 65.0 * f1 + p.cw[2] * 40.0 * f2 + p.cw[3] * 50.0 * f3
          + p.cw[4] * 30.0 * f4 + p.cw[5] * 50.0 * f5 + p.cw[6] * 45.0 * f6 + p.cw[7] * 55.0 * f7
          + p.cw[8] * 40.0 * f8 + p.cw[9] * 60.0 * f9 + p.cw[10] * 35.0 * f10 + p.cw[11] * 40.0 * f11;
        if j < bj { bj = j; bi = i; found = true; }
      }
      if found {
        commit(evals[bi].heading_deg, straight_safe, straight_clear, p);
        return (evals[bi].heading_deg, evals[bi].speed_ms.min(terminal_braking_cap_or_cruise(p, cruise)));
      }
      return marginal_fallback(&evals, min_cpa, p.no_port_turn, los_h, cruise, p, prev_ah_h);
    }

    if p.mode == 5 {
      // Direct 1-to-1 bounded (heading, speed) action distribution: 12 direct coefficients
      // map onto bounded kinematic/threat features (no random projection matrix).
      // Output always passes through ok_mask nearest-feasible projection + SimplexShield + L0 hull guard.
      let mut straight_roll: f64 = 999.0; let mut near_min: f64 = 999.0;
      for e in &evals {
        let off = marine_autonomy::core::geo::angle_diff_deg(e.heading_deg, los_h).abs();
        if off < 0.5 && e.speed_ms > 0.8 * ref_spd { straight_roll = straight_roll.min(e.rollout_min_d); }
        near_min = near_min.min(e.min_d);
      }
      let danger0 = ((min_cpa - straight_roll) / min_cpa.max(20.0)).clamp(-0.8, 1.2);
      // GRU lateral threat push in deg (starboard positive) from predicted NED offsets
      let mut gru_push = 0.0; let mut gru_mag = 0.0;
      for &(a, b, c, d) in gru_pts.iter() {
        let dn = a - own_ned0.x; let de = b - own_ned0.y;
        let brg = de.atan2(dn).to_degrees();
        let rel = marine_autonomy::core::geo::angle_diff_deg(los_h + brg, los_h);
        let dist = (dn * dn + de * de).sqrt();
        let w = ((400.0 - dist) / 400.0).clamp(0.0, 1.0);
        gru_mag += w;
        // Prefer turning away from predicted conflict bearing; port restrictions honored later
        gru_push += if rel >= 0.0 { -w * 28.0 } else { w * 28.0 };
        let dn2 = c - own_ned0.x; let de2 = d - own_ned0.y;
        let brg2 = de2.atan2(dn2).to_degrees();
        let rel2 = marine_autonomy::core::geo::angle_diff_deg(los_h + brg2, los_h);
        gru_push += if rel2 >= 0.0 { -w * 14.0 } else { w * 14.0 };
      }
      gru_mag = gru_mag.min(3.0);
      let prev_off = marine_autonomy::core::geo::angle_diff_deg(prev_ah_h, los_h);
      let xte_n = (xte_c / 40.0).clamp(-2.0, 2.0);
      let spd_ratio = (sog_ms / ref_spd.max(0.5)).clamp(0.0, 2.0);
      let s0 = danger0.clamp(-1.0, 1.2);
      let s1 = (gru_push / 40.0).clamp(-1.5, 1.5);
      let s2 = (gru_mag / 2.0).clamp(0.0, 1.5);
      let s3 = xte_n / 2.0;
      let s4 = (prev_off / 50.0).clamp(-1.5, 1.5);
      let s5 = (spd_ratio - 1.0).clamp(-0.8, 0.8);
      // Baseline pursuit (los_h already includes clean cross-track correction; do not double-count xte)
      // plus threat/GRU avoidance at cw=0, and full reference cruise speed when clear.
      let base_h_off = (s0 * 36.0 + gru_push * 0.6 + s4 * 6.0).clamp(-48.0, 48.0);
      let h_off = (base_h_off
        + p.cw[0] * 28.0 + p.cw[1] * 22.0 * s0 + p.cw[2] * 26.0 * s1 + p.cw[3] * 20.0 * s3
        + p.cw[4] * 18.0 * s4 + p.cw[5] * 16.0 * marine_autonomy::core::geo::angle_diff_deg(heading_deg, seg_h).to_radians().sin()).clamp(-65.0, 65.0);
      let s_base = (1.0 - 0.30 * s0.clamp(0.0, 1.0) - 0.10 * s2).clamp(0.50, 1.05);
      let s_frac = (s_base
        + p.cw[6] * 0.28 + p.cw[7] * 0.22 * s0.clamp(0.0, 1.0) + p.cw[8] * 0.16 * s2
        + p.cw[9] * 0.14 * s4 + p.cw[10] * 0.14 * s5 + p.cw[11] * 0.12 * s3.abs()).clamp(0.38, 1.06);
      let mut ah_h = norm_deg(los_h + h_off);
      let mut ah_s = (ref_spd * s_frac).clamp(0.0, cruise * 1.12);
      // Project raw bounded action onto safe pre-screened candidate set whenever AH proposal is unsafe
      let target_ok = (!p.no_port_turn || marine_autonomy::core::geo::angle_diff_deg(ah_h, los_h) >= -4.2)
        && evals.iter().enumerate().any(|(i, e)| ok_mask[i] && marine_autonomy::core::geo::angle_diff_deg(e.heading_deg, ah_h).abs() < 3.5 && (e.speed_ms - ah_s).abs() < 0.75);
      if !target_ok || near_min < min_cpa * 0.7 {
        let mut bj = f64::INFINITY; let mut found = false;
        for (i, e) in evals.iter().enumerate() {
          if !ok_mask[i] { continue; }
          // Nearest safe candidate in normalized (heading, speed) space, biased toward less deviation
          let j = (marine_autonomy::core::geo::angle_diff_deg(e.heading_deg, ah_h).abs() * 1.0)
            + ((e.speed_ms - ah_s) * 38.0).abs()
            + (1.0 - e.speed_ms / ref_spd.max(0.5)) * 8.0;
          if j < bj { bj = j; ah_h = e.heading_deg; ah_s = e.speed_ms; found = true; }
        }
        if !found { let (fh, fs) = marginal_fallback(&evals, min_cpa, p.no_port_turn, los_h, cruise, p, prev_ah_h); ah_h = fh; ah_s = fs; }
      }
      commit(ah_h, straight_safe, straight_clear, p);
      return (ah_h, ah_s.min(terminal_braking_cap_or_cruise(p, cruise)));
    }

    if p.mode == 0 {
      let mut bj = f64::INFINITY; let mut bi = 0usize; let mut found = false;
      for (i, e) in evals.iter().enumerate() {
        if !ok_mask[i] { continue; }
        let base_j = unified_cand_j(e, ref_spd, min_cpa, los_h, prev_ah_h, route_pull(e.heading_deg), side_penalty(e.heading_deg, ts_ms, p)) + gru_pen(e.heading_deg, e.speed_ms);
        let comp = weight_components(e, ref_spd.max(0.4), los_h, prev_ah_h, prev_ah_s);
        let j = base_j + (p.cost_scale[0] - 1.0) * comp[0] * 0.5 + (p.cost_scale[1] - 1.0) * comp[1] * 0.4 + (p.cost_scale[2] - 1.0) * comp[2] * 0.3 + (p.cost_scale[3] - 1.0) * comp[3] * 0.3;
        if j < bj { bj = j; bi = i; found = true; }
      }
      if found {
        commit(evals[bi].heading_deg, straight_safe, straight_clear, p);
        return (evals[bi].heading_deg, evals[bi].speed_ms.min(terminal_braking_cap_or_cruise(p, cruise)));
      }
      return marginal_fallback(&evals, min_cpa, p.no_port_turn, los_h, cruise, p, prev_ah_h);
    }

    if p.mode == 3 {
      if let Some(model) = &p.model {
        let biased: Vec<_> = evals.iter().enumerate().map(|(i, e)| {
          let mut c = e.clone();
          if !ok_mask[i] { c.safe = false; } else { c.cost += route_pull(e.heading_deg) * 3.0 + side_penalty(e.heading_deg, ts_ms, p) * 3.0 + gru_pen(e.heading_deg, e.speed_ms); }
          c
        }).collect();
        let act = model.select_greedy(heading_deg, stw_ms, ref_spd.max(0.5), los_h, seg_h, xte_c, prev_ah_h, prev_ah_s, &biased);
        commit(act.heading_deg, straight_safe, straight_clear, p);
        return (act.heading_deg, act.speed_ms.min(terminal_braking_cap_or_cruise(p, cruise)));
      }
    }

    // Default mode 1 (and fallback): PPO Weight MLP modulated unified along-track progress cost
    if let Some(model) = &p.model {
      if let PolicyModel::Weight { policy, .. } = model {
        let ctx = ctx_features(los_h, seg_h, xte_c, heading_deg, stw_ms, ref_spd.max(0.5), prev_ah_h, ref_spd, &evals);
        let raw = policy.forward(&ctx);
        let mut u = [0.0f64; N_WEIGHT_DIMS];
        for k in 0..N_WEIGHT_DIMS { u[k] = (raw[k] as f64).clamp(-1.0, 1.0); }
        let mut best_idx = 0usize; let mut best_j = f64::INFINITY; let mut found = false;
        for (i, e) in evals.iter().enumerate() {
          if !ok_mask[i] { continue; }
          let d_off = marine_autonomy::core::geo::angle_diff_deg(e.heading_deg, los_h);
          let v_along = e.speed_ms * d_off.to_radians().cos();
          let j_prog = -100.0 * (v_along / ref_spd.max(0.5)) * (1.0 + 0.35 * u[2]) * p.cost_scale[2];
          let band_hi = (min_cpa * 1.3).max(58.0);
          let j_margin = (if e.rollout_min_d < band_hi { (band_hi - e.rollout_min_d) * 1.2 } else { 0.0 }) * (1.0 + 0.25 * u[0]) * p.cost_scale[0];
          let j_smooth = marine_autonomy::core::geo::angle_diff_deg(e.heading_deg, prev_ah_h).abs() * 0.32 * (1.0 + 0.45 * u[3]) * p.cost_scale[3];
          let j = j_prog + j_margin + j_smooth + route_pull(e.heading_deg) + side_penalty(e.heading_deg, ts_ms, p) * (1.0 + 0.3 * u[1]) + gru_pen(e.heading_deg, e.speed_ms);
          if j < best_j { best_j = j; best_idx = i; found = true; }
        }
        if found {
          commit(evals[best_idx].heading_deg, straight_safe, straight_clear, p);
          return (evals[best_idx].heading_deg, evals[best_idx].speed_ms.min(terminal_braking_cap_or_cruise(p, cruise)));
        }
      }
    }
    // All candidates marginal: never propose full-speed unsafe LOS (forces full-speed BC veto dwell).
    marginal_fallback(&evals, min_cpa, p.no_port_turn, los_h, cruise, p, prev_ah_h)
  } else {
    (los_geo, ref_spd)
  }
}

fn marginal_fallback(
  evals: &[marine_autonomy::lab::CandEval],
  min_cpa: f64,
  no_port: bool,
  los_h: f64,
  cruise: f64,
  p: &PolicyBridge,
  prev_ah_h: f64,
) -> (f64, f64) {
  let mut best_clear = f64::NEG_INFINITY;
  let mut bh = los_h;
  let mut bs = 0.0;
  let mut any = false;
  for e in evals {
    let off = marine_autonomy::core::geo::angle_diff_deg(e.heading_deg, los_h);
    if no_port && off < -4.2 { continue; }
    // Score by clearance first, penalize big heading swings and prefer already-slow candidates slightly
    let eff_clear = e.rollout_min_d - off.abs() * 0.08 - marine_autonomy::core::geo::angle_diff_deg(e.heading_deg, prev_ah_h).abs() * 0.03;
    if eff_clear > best_clear {
      best_clear = eff_clear;
      bh = e.heading_deg;
      // For slow candidates keep their lower rollout-simulated speed (more deceleration); cap fast ones to 0.45*cruise
      bs = e.speed_ms.min(cruise * 0.50).max(0.6);
    }
    any = true;
  }
  let _ = min_cpa;
  if any { (bh, bs.min(terminal_braking_cap_or_cruise(p, cruise))) }
  else { (los_h, 1.0_f64.min(terminal_braking_cap_or_cruise(p, cruise))) }
}

fn terminal_braking_cap_or_cruise(p: &PolicyBridge, cruise: f64) -> f64 {
  let b = &p.shield_brain.brain;
  if b.waypoints.is_empty() || b.wp_index + 1 < b.waypoints.len() { return cruise; }
  let wp = b.waypoints[b.waypoints.len() - 1];
  let d_fin = distance_m(trusted_own_pos(p), wp);
  if p.final_arrived { return terminal_station_speed(d_fin).min(cruise); }
  terminal_braking_cap(d_fin).min(cruise)
}

fn observations_json_array(req: &Json) -> String {
  match req.get("observations").and_then(|o| o.as_arr()) {
    Some(arr) => {
      let items: Vec<String> = arr.iter().map(|o| {
        let mmsi = o.num_or("mmsi", 0.0) as u64;
        let mf = if mmsi > 0 { format!("\"mmsi\":{},", mmsi) } else { String::new() };
        format!(
          "{{\"source\":\"{}\",{}\"lat\":{},\"lon\":{},\"sog_ms\":{},\"cog_deg\":{},\"heading_deg\":{},\"nav_status\":{},\"is_fishing\":{}}}",
          o.str_or("source", "ais"), mf, o.num_or("lat", 30.0), o.num_or("lon", 120.0),
          o.num_or("sog_ms", 0.0), o.num_or("cog_deg", 0.0), o.num_or("heading_deg", 0.0),
          o.num_or("nav_status", 0.0), o.bool_or("is_fishing", false)
        )
      }).collect();
      format!("[{}]", items.join(","))
    }
    None => "[]".into(),
  }
}


// --- Route-corridor no_go compaction (bridge-only; upstream files untouched) ---
// Real chart polygons can contain tens of thousands of coastline vertices. Passing raw polygons into
// upstream LabBrain causes O(candidates * horizon * poly_edges) cost (~50 ms per step call), which starves
// the Durable Object event loop. We filter to polygons near the voyage corridor and simplify closed rings
// (Douglas-Peucker + vertex cap). Exact unmodified polygons are still used by Live3D JS land-guard/grounding.
fn seg_dist_ned(px: f64, py: f64, ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
  let vx = bx - ax; let vy = by - ay;
  let l2 = vx * vx + vy * vy;
  if l2 < 1e-9 { return ((px - ax).powi(2) + (py - ay).powi(2)).sqrt(); }
  let t = (((px - ax) * vx + (py - ay) * vy) / l2).clamp(0.0, 1.0);
  let qx = ax + t * vx; let qy = ay + t * vy;
  ((px - qx).powi(2) + (py - qy).powi(2)).sqrt()
}

fn dp_arc(pts: &[(f64, f64)], eps: f64) -> Vec<(f64, f64)> {
  let n = pts.len();
  if n <= 2 { return pts.to_vec(); }
  let mut keep = vec![false; n];
  keep[0] = true; keep[n - 1] = true;
  let mut stack = vec![(0usize, n - 1)];
  while let Some((i0, i1)) = stack.pop() {
    if i1 <= i0 + 1 { continue; }
    let (ax, ay) = pts[i0]; let (bx, by) = pts[i1];
    let vx = bx - ax; let vy = by - ay;
    let l = (vx * vx + vy * vy).sqrt();
    let mut max_d = -1.0; let mut idx = i0;
    for i in (i0 + 1)..i1 {
      let d = if l < 1e-9 {
        ((pts[i].0 - ax).powi(2) + (pts[i].1 - ay).powi(2)).sqrt()
      } else {
        ((pts[i].1 - ay) * vx - (pts[i].0 - ax) * vy).abs() / l
      };
      if d > max_d { max_d = d; idx = i; }
    }
    if max_d > eps {
      keep[idx] = true;
      stack.push((i0, idx));
      stack.push((idx, i1));
    }
  }
  pts.iter().enumerate().filter(|(i, _)| keep[*i]).map(|(_, p)| *p).collect()
}

fn simplify_ring_ned(pts: &[(f64, f64)], _eps: f64, max_verts: usize) -> Vec<(f64, f64)> {
  if pts.len() < 3 { return pts.to_vec(); }
  let mut ring = pts.to_vec();
  if ring.len() > 3 {
    let (x0, y0) = ring[0]; let (xn, yn) = *ring.last().unwrap();
    if ((xn - x0).powi(2) + (yn - y0).powi(2)).sqrt() < 1.0 { ring.pop(); }
  }
  // Polygons with <= 12 vertices (almost all test/canal/fence zones) are kept EXACT (zero geometric distortion).
  if ring.len() <= 12 { return ring; }
  let eps = 6.0;
  let n = ring.len();
  if n <= max_verts.max(14) {
    // Still apply gentle DP to drop near-collinear coastline samples
    if n >= 6 {
      let mut k_far = n / 2; let mut best = -1.0;
      for i in 1..n {
        let d = (ring[i].0 - ring[0].0).powi(2) + (ring[i].1 - ring[0].1).powi(2);
        if d > best { best = d; k_far = i; }
      }
      let mut a1 = ring[0..=k_far].to_vec();
      let mut a2: Vec<(f64, f64)> = ring[k_far..].to_vec();
      a2.push(ring[0]);
      a1 = dp_arc(&a1, eps);
      let mut out = a1;
      let s2b = dp_arc(&a2, eps);
      for &p in s2b.iter().skip(1).take(s2b.len().saturating_sub(2)) { out.push(p); }
      if out.len() >= 3 { ring = out; }
    }
  }
  if ring.len() > max_verts {
    let mut out = Vec::with_capacity(max_verts);
    for i in 0..max_verts {
      let idx = i * ring.len() / max_verts;
      out.push(ring[idx]);
    }
    return out;
  }
  ring
}

fn compact_no_go_input(req: &Json) -> Option<String> {
  let polys_arr = req.get("no_go")?.as_arr()?;
  if polys_arr.is_empty() { return Some("[]".to_string()); }
  let origin = match req.get("origin").and_then(|o| o.as_arr()).and_then(|a| if a.len() >= 2 { Some(GeoPoint { lat: a[0].as_f64()?, lon: a[1].as_f64()? }) } else { None }) {
    Some(o) => o,
    None => return None,
  };
  let wps: Vec<GeoPoint> = req.get("waypoints").and_then(|w| w.as_arr()).map(|arr| {
    arr.iter().filter_map(|p| {
      let a = p.as_arr()?; if a.len() < 2 { return None; }
      Some(GeoPoint { lat: a[0].as_f64()?, lon: a[1].as_f64()? })
    }).collect()
  }).unwrap_or_default();
  let mut route_ned: Vec<(f64, f64)> = wps.iter().map(|w| { let v = to_local_ned(origin, *w); (v.x, v.y) }).collect();
  if route_ned.is_empty() { route_ned.push((0.0, 0.0)); }
  let mut route_segs: Vec<((f64, f64), (f64, f64))> = Vec::new();
  for i in 0..route_ned.len().saturating_sub(1) { route_segs.push((route_ned[i], route_ned[i + 1])); }
  if route_segs.is_empty() { route_segs.push((route_ned[0], (route_ned[0].0 + 1.0, route_ned[0].1))); }

  let mut candidates: Vec<(f64, Vec<(f64, f64)>)> = Vec::new();
  for p in polys_arr {
    let verts: Vec<(f64, f64)> = match p.as_arr() {
      Some(arr) => arr.iter().filter_map(|v| {
        let a = v.as_arr()?; if a.len() < 2 { return None; }
        let lat = a[0].as_f64()?; let lon = a[1].as_f64()?;
        let ned = to_local_ned(origin, GeoPoint { lat, lon });
        if !ned.x.is_finite() || !ned.y.is_finite() { return None; }
        Some((ned.x, ned.y))
      }).collect(),
      None => continue,
    };
    if verts.len() < 3 { continue; }
    // min distance from polygon vertices to route segments (also sample polygon centroid)
    let cx = verts.iter().map(|v| v.0).sum::<f64>() / verts.len() as f64;
    let cy = verts.iter().map(|v| v.1).sum::<f64>() / verts.len() as f64;
    let mut min_d = f64::INFINITY;
    for &(ax, ay) in route_ned.iter().chain(std::iter::once(&(cx, cy))) {
      for &((sx, sy), (ex, ey)) in &route_segs {
        let d = seg_dist_ned(ax, ay, sx, sy, ex, ey);
        if d < min_d { min_d = d; }
      }
    }
    if min_d > 1300.0 { continue; }
    candidates.push((min_d, verts));
  }
  candidates.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
  candidates.truncate(18);
  if candidates.is_empty() { return Some("[]".to_string()); }

  let mut out_str = String::from("[");
  let mut first_poly = true;
  let mut total_verts = 0usize;
  for (_, verts) in &candidates {
    let simp = simplify_ring_ned(verts, 6.0, 14);
    if simp.len() < 3 { continue; }
    if total_verts + simp.len() > 180 { break; }
    if !first_poly { out_str.push(','); }
    first_poly = false;
    out_str.push('[');
    for (i, &(nx, ny)) in simp.iter().enumerate() {
      if i > 0 { out_str.push(','); }
      let d = (nx * nx + ny * ny).sqrt();
      let brg = norm_deg(ny.atan2(nx).to_degrees()); // navigation bearing: atan2(east, north) (was swapped N<->E!)
      let g = dead_reckon(origin, brg, d);
      out_str.push_str(&format!("[{:.7},{:.7}]", g.lat, g.lon));
      total_verts += 1;
    }
    out_str.push(']');
  }
  out_str.push(']');
  Some(out_str)
}

fn append_json_fields(input: &str, extra: &str) -> String {
  if let Some(idx) = input.rfind('}') {
    format!("{},{}{}", &input[..idx], extra, &input[idx..])
  } else { input.to_string() }
}

fn enforce_voyage_wp_capture(req: &Json) {
  let p = pb();
  let cap_m = req.num_or("voyage_wp_capture_m", p.voyage_cap_m);
  if cap_m <= 0.0 { return; }
  let trusted = trusted_own_pos(p);
  let b = &mut p.shield_brain.brain;
  while b.wp_index + 1 < b.waypoints.len() && distance_m(trusted, b.waypoints[b.wp_index]) <= cap_m {
    b.wp_index += 1;
  }
}

fn apply_terminal_envelope(out: String, req: &Json, ts_ms: u64) -> String {
  let Ok(v) = parse_json(&out) else { return out };
  if !v.bool_or("ok", false) || v.bool_or("failsafe", false) { return out; }
  update_terminal_latch(pb());
  let mut need_override = false;
  let mut t_hdg = v.num_or("desired_heading_deg", 0.0);
  let mut t_spd = v.num_or("desired_speed_ms", 0.0);
  {
    let p = pb();
    if p.shield_brain.brain.waypoints.len() >= 2 && p.shield_brain.brain.wp_index + 1 >= p.shield_brain.brain.waypoints.len() {
      let b = &p.shield_brain.brain;
      let est = trusted_own_pos(p);
      let last_wp = *b.waypoints.last().unwrap();
      let prev_wp = b.waypoints[b.waypoints.len() - 2];
      let d_fin = distance_m(est, last_wp);
      if p.final_arrived {
        t_spd = terminal_station_speed(d_fin);
        if d_fin > 4.0 { t_hdg = bearing_deg(est, last_wp); }
        need_override = true;
      } else {
        let cap = terminal_braking_cap(d_fin);
        // Overshoot detection along the final leg segment in local NED.
        let pl = to_local_ned(b.origin, prev_wp);
        let cl = to_local_ned(b.origin, last_wp);
        let sl = to_local_ned(b.origin, est);
        let dx = cl.x - pl.x; let dy = cl.y - pl.y;
        let len2 = dx * dx + dy * dy;
        let mut overshot = false;
        if len2 > 1.0 {
          let len = len2.sqrt();
          let along = ((sl.x - pl.x) * dx + (sl.y - pl.y) * dy) / len;
          if along > len + 3.0 { overshot = true; }
        }
        if overshot && d_fin < 160.0 {
          t_hdg = bearing_deg(est, last_wp);
          t_spd = t_spd.min(cap).max(1.8);
          need_override = true;
        } else if d_fin < 110.0 && t_spd > cap {
          t_spd = cap;
          need_override = true;
        }
      }
    }
  }
  if !need_override { return out; }
  let own_j = req.get("own");
  let heading_deg = norm_deg(own_j.map(|o| o.num_or("heading_deg", 0.0)).unwrap_or(t_hdg));
  let gnss_ok = own_j.map(|o| o.bool_or("gnss_valid", true)).unwrap_or(true);
  let raw_sog = own_j.map(|o| o.num_or("sog_ms", 0.0)).unwrap_or(0.0).max(0.0);
  let stw_ms = own_j.map(|o| o.num_or("stw_ms", raw_sog)).unwrap_or(raw_sog).max(0.0);
  // During GNSS loss upstream LabServerState sets own.sog_ms=0; use speed-through-water so P speed control does not go full throttle.
  let sog_ms = if !gnss_ok { stw_ms.max(raw_sog) } else { raw_sog };
  let est_pos = trusted_own_pos(pb());
  let own_v = VesselState {
    timestamp_ms: ts_ms, position: est_pos, heading_deg,
    cog_deg: norm_deg(own_j.map(|o| o.num_or("cog_deg", heading_deg)).unwrap_or(heading_deg)),
    sog_ms, stw_ms, roll_deg: 0.0, pitch_deg: 0.0, current: Vec2::default(), rudder_deg: 0.0, thrust_pct: 0.0,
  };
  let p = pb();
  // Physical equilibrium feedforward u = sqrt((1.55*T - 0.08^2/4)/0.042) -> T = (0.042*u^2 + 0.08*u)/1.55
  p.shield_brain.out_safety.limits.thrust_base_pct = if t_spd < 0.05 { 0.0 } else { ((0.042 * t_spd * t_spd + 0.08 * t_spd) / 1.55 * 100.0).clamp(0.0, 98.0) };
  let g = GuidanceCommand {
    timestamp_ms: ts_ms, desired_heading_deg: norm_deg(t_hdg), desired_speed_ms: t_spd,
    behavior: "terminal_arrival_hold".into(), colreg_rule: None, evidence: "v6 terminal braking envelope + arrival latch".into(),
  };
  let cmd = p.shield_brain.out_safety.apply(&own_v, &g, ts_ms);
  append_json_fields(&out, &format!(
    "\"desired_heading_deg\":{:.4},\"desired_speed_ms\":{:.4},\"rudder_deg\":{:.4},\"thrust_pct\":{:.4},\"terminal_hold\":{}",
    norm_deg(t_hdg), t_spd, cmd.rudder_deg, cmd.thrust_pct, p.final_arrived
  ))
}

/// Bridge low-level heading-rate PD + physical rudder rate limiter + equilibrium thrust feedforward / PI.
/// Tracks SimplexShield's chosen (heading, speed) reference without overriding the shield's safety choice.
fn bridge_autopilot_cmd(req: &Json, ts_ms: u64, t_hdg: f64, t_spd: f64) -> (f64, f64) {
  let own_j = req.get("own");
  let heading = norm_deg(own_j.map(|o| o.num_or("heading_deg", t_hdg)).unwrap_or(t_hdg));
  let rud_actual = own_j.map(|o| o.num_or("rudder_deg", 0.0)).unwrap_or(0.0).clamp(-35.0, 35.0);
  let gnss_ok = own_j.map(|o| o.bool_or("gnss_valid", true)).unwrap_or(true);
  let raw_sog = own_j.map(|o| o.num_or("sog_ms", 0.0)).unwrap_or(0.0).max(0.0);
  let stw_ms = own_j.map(|o| o.num_or("stw_ms", raw_sog)).unwrap_or(raw_sog).max(0.0);
  let p = pb();
  let dt = if p.ctrl_init && ts_ms > p.ctrl_last_ts { ((ts_ms - p.ctrl_last_ts) as f64 / 1000.0).clamp(0.02, 0.5) } else { 0.1 };
  if !p.ctrl_init {
    p.prev_hdg_ctrl = heading;
    p.sog_filt = if gnss_ok { raw_sog } else { stw_ms };
    p.ctrl_init = true;
  } else {
    let dh = marine_autonomy::core::geo::angle_diff_deg(heading, p.prev_hdg_ctrl);
    let r_inst = dh / dt;
    // Low-pass yaw rate estimate (time constant ~0.45 s at 10 Hz) to reject compass quantization noise.
    p.yaw_rate_est = 0.72 * p.yaw_rate_est + 0.28 * r_inst.clamp(-30.0, 30.0);
    let u_meas = if gnss_ok { raw_sog } else { stw_ms };
    p.sog_filt = 0.75 * p.sog_filt + 0.25 * u_meas;
  }
  p.prev_hdg_ctrl = heading;
  p.ctrl_last_ts = ts_ms;

  let err = marine_autonomy::core::geo::angle_diff_deg(norm_deg(t_hdg), heading);
  let r_des = (0.26 * err).clamp(-8.5, 8.5);
  let mut rud_target = ((r_des - p.yaw_rate_est) * 6.4).clamp(-32.0, 32.0);
  if p.final_arrived && t_spd < 0.05 { rud_target = (err * 0.8).clamp(-18.0, 18.0); }
  // Physical rudder actuator rate limit (22 deg/s) referenced to actual rudder angle -> no rate windup.
  let max_dr = 22.0 * dt;
  let rud = rud_actual + (rud_target - rud_actual).clamp(-max_dr, max_dr);

  let u_cmd = t_spd.max(0.0);
  if u_cmd < 0.05 {
    p.thrust_i = 0.0;
    return (rud, 0.0);
  }
  let u_err = u_cmd - p.sog_filt;
  p.thrust_i = (p.thrust_i + 6.0 * u_err * dt).clamp(-24.0, 24.0);
  let t_eq = ((0.042 * u_cmd * u_cmd + 0.08 * u_cmd) / 1.55 * 100.0).clamp(0.0, 96.0);
  let thrust = (t_eq + 24.0 * u_err + p.thrust_i).clamp(0.0, 97.0);
  (rud, thrust)
}

// --- L0 hull-footprint no-go command governor (bridge-only, below SimplexShield) ---
fn pt_in_poly_ned(px: f64, py: f64, poly: &[(f64, f64)]) -> bool {
  let mut inside = false;
  let n = poly.len();
  if n < 3 { return false; }
  let mut j = n - 1;
  for i in 0..n {
    let (xi, yi) = poly[i]; let (xj, yj) = poly[j];
    if (yi > py) != (yj > py) && px < (xj - xi) * (py - yi) / (yj - yi + 1e-12) + xi { inside = !inside; }
    j = i;
  }
  inside
}

fn dist_pt_seg(px: f64, py: f64, ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
  let (dx, dy) = (bx - ax, by - ay);
  let l2 = dx * dx + dy * dy;
  let t = if l2 > 1e-12 { (((px - ax) * dx + (py - ay) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
  ((px - (ax + t * dx)).powi(2) + (py - (ay + t * dy)).powi(2)).sqrt()
}

/// Approximate minimum hull clearance to a polygon (0 if any of 9 hull sample points inside or on boundary).
fn hull_to_poly_clearance_ned(nx: f64, ny: f64, hdg_rad: f64, hl: f64, hb: f64, poly: &[(f64, f64)]) -> f64 {
  let (ch, sh) = (hdg_rad.cos(), hdg_rad.sin());
  let mut min_d = f64::INFINITY;
  let samples: [(f64, f64); 9] = [
    (hl, hb), (-hl, hb), (-hl, -hb), (hl, -hb),
    (hl, 0.0), (0.0, hb), (-hl, 0.0), (0.0, -hb), (0.0, 0.0),
  ];
  for (f, s) in samples {
    let x = nx + ch * f - sh * s;
    let y = ny + sh * f + ch * s;
    if pt_in_poly_ned(x, y, poly) { return 0.0; }
    for i in 0..poly.len() {
      let a = poly[i]; let b = poly[(i + 1) % poly.len()];
      let d = dist_pt_seg(x, y, a.0, a.1, b.0, b.1);
      if d < min_d { min_d = d; }
    }
  }
  min_d
}

fn rollout_hull_nogo_clearance(p: &PolicyBridge, nx: f64, ny: f64, start_hdg: f64, cand_hdg: f64, spd: f64) -> f64 {
  // 14 s horizon sampled every 1.0 s (14 checks instead of 5 every 2 s -> prevents boundary tunneling
  // between sparse snapshots) with first-order yaw-rate lag matching rudder + Nomoto response.
  let mut ch = start_hdg;
  let mut yaw_rate = 0.0_f64;
  let mut x = nx; let mut y = ny;
  let mut min_c = f64::INFINITY;
  let hl = p.own_len_m * 0.5; let hb = p.own_beam_m * 0.5;
  for _s in 0..14 {
    let dh = marine_autonomy::core::geo::angle_diff_deg(cand_hdg, ch);
    let r_des = (dh * 0.9).clamp(-7.5, 7.5);
    yaw_rate = yaw_rate + (r_des - yaw_rate) * 0.55; // ~1.5 s effective yaw response lag
    ch = norm_deg(ch + yaw_rate * 1.0);
    let r = ch.to_radians();
    x += r.cos() * spd * 1.0;
    y += r.sin() * spd * 1.0;
    for poly in p.ng_polys_ned.iter() {
      let c = hull_to_poly_clearance_ned(x, y, r, hl, hb, poly);
      if c < min_c { min_c = c; }
    }
  }
  min_c
}

/// Returns Some(l0_heading) only when the current desired heading predicts hull clearance < 20 m to a
/// no-go polygon within a 14 s rollout; otherwise None (zero interference on clear paths).
fn l0_hull_guard_heading(req: &Json, t_hdg: f64) -> (Option<f64>, f64) {
  let p = pb();
  if p.ng_polys_ned.is_empty() { return (None, -1.0); }
  let pos = trusted_own_pos(p);
  let origin = p.shield_brain.brain.origin;
  let ned = to_local_ned(origin, pos);
  let cur_hdg = norm_deg(own_j_hdg(req, t_hdg));
  let spd = p.sog_filt.max(1.5).min(7.0);
  let base_c = rollout_hull_nogo_clearance(p, ned.x, ned.y, cur_hdg, t_hdg, spd);
  if base_c >= 20.0 { return (None, base_c); }
  let offs: [f64; 15] = [0.0, -6.0, 6.0, -12.0, 12.0, -18.0, 18.0, -26.0, 26.0, -36.0, 36.0, -48.0, 48.0, -62.0, 62.0];
  let mut best_h = t_hdg; let mut best_score = f64::INFINITY; let mut max_c = base_c; let mut max_h = t_hdg;
  for off in offs {
    let h = norm_deg(t_hdg + off);
    let c = rollout_hull_nogo_clearance(p, ned.x, ned.y, cur_hdg, h, spd);
    if c > max_c { max_c = c; max_h = h; }
    let score = if c >= 18.0 { off.abs() + (if off < -1.0 { 1.5 } else { 0.0 }) } else { 1000.0 + (18.0 - c) * 10.0 + off.abs() };
    if score < best_score { best_score = score; best_h = h; }
  }
  if best_score >= 1000.0 { (Some(max_h), base_c) } else { (Some(best_h), base_c) }
}

fn own_j_hdg(req: &Json, fallback: f64) -> f64 {
  req.get("own").map(|o| o.num_or("heading_deg", fallback)).unwrap_or(fallback)
}

fn apply_bridge_autopilot(out: String, req: &Json, ts_ms: u64) -> String {
  let Ok(v) = parse_json(&out) else { return out };
  if !v.bool_or("ok", false) || v.bool_or("failsafe", false) || !req.bool_or("link_ok", true) { return out; }
  let t_hdg0 = v.num_or("desired_heading_deg", 0.0);
  let t_spd = v.num_or("desired_speed_ms", 0.0);
  let (guard_opt, base_c) = l0_hull_guard_heading(req, t_hdg0);
  let t_hdg = guard_opt.unwrap_or(t_hdg0);
  let (rud, thr) = bridge_autopilot_cmd(req, ts_ms, t_hdg, t_spd);
  let (ah_h_last, ah_s_last) = { let q = p_ref_bridge(); (q.last_ah_hdg, q.last_ah_spd) };
  let ah_cpa = shield_cpa_check(p_ref_bridge(), req, &v, ah_h_last, ah_s_last);
  append_json_fields(&out, &format!("\"rudder_deg\":{:.4},\"thrust_pct\":{:.4},\"l0_guard_active\":{},\"l0_guard_heading_deg\":{:.4},\"l0_base_clearance_m\":{:.2},\"ah_shield_cpa_m\":{:.2}", rud, thr, guard_opt.is_some(), t_hdg, base_c, ah_cpa))
}

fn p_ref_bridge() -> &'static PolicyBridge { pb() }

fn shield_cpa_check(p: &PolicyBridge, req: &Json, v: &Json, cand_h: f64, cand_s: f64) -> f64 {
  use marine_autonomy::guidance::simplex::{NoGoPoly, ShieldTarget};
  let origin = p.shield_brain.brain.origin;
  let est_pos = GeoPoint { lat: v.num_or("est_lat", origin.lat), lon: v.num_or("est_lon", origin.lon) };
  let own_ned = to_local_ned(origin, est_pos);
  let own_j = req.get("own");
  let heading_deg = norm_deg(own_j.map(|o| o.num_or("heading_deg", cand_h)).unwrap_or(cand_h));
  let sog_ms = own_j.map(|o| o.num_or("sog_ms", cand_s)).unwrap_or(cand_s).max(0.0);
  let mut shield_targets: Vec<ShieldTarget> = Vec::new();
  if let Some(arr) = req.get("observations").and_then(|o| o.as_arr()) {
    for o in arr.iter() {
      let pos = GeoPoint { lat: o.num_or("lat", est_pos.lat), lon: o.num_or("lon", est_pos.lon) };
      let ned = to_local_ned(origin, pos);
      let dup = shield_targets.iter().any(|t| ((t.n - ned.x).powi(2) + (t.e - ned.y).powi(2)).sqrt() < 30.0);
      if !dup {
        let sog = o.num_or("sog_ms", 0.0).max(0.0);
        let cog = o.num_or("cog_deg", heading_deg);
        let vel = marine_autonomy::core::geo::vel_from_cog(cog, sog);
        shield_targets.push(ShieldTarget { n: ned.x, e: ned.y, vn: vel.x, ve: vel.y, radius_m: o.num_or("shield_radius_m", 0.0), privileged_rule18: false, pred_path: None });
      }
    }
  }
  let no_go: Vec<NoGoPoly> = p.shield_brain.brain.no_go.iter().map(|poly| NoGoPoly {
    pts: poly.iter().map(|g| { let v = to_local_ned(origin, *g); (v.x, v.y) }).collect(),
  }).collect();
  p.shield_brain.shield.rollout_safety(cand_h, cand_s, heading_deg, sog_ms.max(0.5), (own_ned.x, own_ned.y), p.shield_brain.brain.current_est(), &shield_targets, &no_go).min_cpa_m
}

fn step_policy(req: &Json, input: &str) -> String {
  let ts_ms = req.num_or("ts_ms", 0.0).max(0.0) as u64;
  let dt_s = req.num_or("dt_s", 0.1).clamp(0.01, 1.0);
  let own_j = req.get("own");
  let heading_deg = norm_deg(own_j.map(|o| o.num_or("heading_deg", 0.0)).unwrap_or(0.0));
  let sog_ms = own_j.map(|o| o.num_or("sog_ms", 0.0)).unwrap_or(0.0).max(0.0);

  let (need_pos_sanitize, clean_pos, clean_sog) = {
    let p = pb();
    let gnss_ok = own_j.map(|o| o.bool_or("gnss_valid", true)).unwrap_or(true);
    let olat = own_j.map(|o| o.num_or("lat", p.shield_brain.brain.est_pos.lat)).unwrap_or(p.shield_brain.brain.est_pos.lat);
    let olon = own_j.map(|o| o.num_or("lon", p.shield_brain.brain.est_pos.lon)).unwrap_or(p.shield_brain.brain.est_pos.lon);
    let stw = own_j.map(|o| o.num_or("stw_ms", sog_ms)).unwrap_or(sog_ms).max(0.0);
    let cog = norm_deg(own_j.map(|o| o.num_or("cog_deg", heading_deg)).unwrap_or(heading_deg));
    let dt_el = if p.br_init && ts_ms > p.br_last_ts { ((ts_ms - p.br_last_ts) as f64 / 1000.0).clamp(0.02, 2.0) } else { dt_s };
    let raw_pos = GeoPoint { lat: olat, lon: olon };
    if !p.br_init {
      p.br_pos = if gnss_ok && olat.abs() > 0.001 { raw_pos } else { p.shield_brain.brain.est_pos };
      p.br_vn = sog_ms * cog.to_radians().cos();
      p.br_ve = sog_ms * cog.to_radians().sin();
      p.br_init = true;
      p.gnss_hold = !gnss_ok;
      p.gnss_innov_m = 0.0;
    } else {
      // Propagate previous trusted position with smoothed ground velocity (incl. current)
      let spd_v = (p.br_vn * p.br_vn + p.br_ve * p.br_ve).sqrt();
      let pred_br = if spd_v > 0.05 {
        dead_reckon(p.br_pos, norm_deg(p.br_ve.atan2(p.br_vn).to_degrees()), spd_v * dt_el)
      } else {
        p.br_pos
      };
      let innov = distance_m(raw_pos, pred_br);
      p.gnss_innov_m = innov;
      // RAIM-like step innovation integrity check: a vessel cannot jump >35 m relative to its own DR in <=2 s.
      if !gnss_ok || olat.abs() < 0.001 || innov > 35.0 {
        p.gnss_hold = true;
      } else if p.gnss_hold && innov < 28.0 {
        p.gnss_hold = false; // re-acquire cleanly after spoof step returns or GNSS recovers
      }
      if p.gnss_hold || !gnss_ok {
        p.br_pos = pred_br;
        // Blend toward STW along heading slowly so STW changes still steer the DR drift estimate
        let tvn = 0.75 * p.br_vn + 0.25 * (stw * heading_deg.to_radians().cos());
        let tve = 0.75 * p.br_ve + 0.25 * (stw * heading_deg.to_radians().sin());
        p.br_vn = tvn; p.br_ve = tve;
      } else {
        // Healthy GNSS: lock clean position and smooth ground velocity vector
        p.br_pos = raw_pos;
        let vn_m = sog_ms * cog.to_radians().cos();
        let ve_m = sog_ms * cog.to_radians().sin();
        p.br_vn = 0.85 * p.br_vn + 0.15 * vn_m;
        p.br_ve = 0.85 * p.br_ve + 0.15 * ve_m;
      }
    }
    p.br_last_ts = ts_ms;
    // Advance intermediate waypoints using trusted own position when within configured capture radius
    let cap = p.shield_brain.brain.cfg.wp_capture_m.max(20.0);
    let trusted = trusted_own_pos(p);
    let b = &mut p.shield_brain.brain;
    while b.wp_index + 1 < b.waypoints.len() && distance_m(trusted, b.waypoints[b.wp_index]) <= cap {
      b.wp_index += 1;
    }
    (p.gnss_hold || !gnss_ok, p.br_pos, (p.br_vn * p.br_vn + p.br_ve * p.br_ve).sqrt())
  };

  // Sanitize own position for upstream brain & SimplexShield during GNSS integrity hold so that
  // guidance, shield rollout, bridge policy and terminal envelope all use the SAME true-frame position.
  let req_sanitized_json: Option<Json> = if need_pos_sanitize {
    replace_own_position_in_input(input, clean_pos, clean_sog)
      .and_then(|s| parse_json(&s).ok())
  } else { None };
  let req_eff: &Json = req_sanitized_json.as_ref().unwrap_or(req);
  let input_owned_str: String;
  let input_eff: &str = if let Some(rj) = &req_sanitized_json {
    input_owned_str = json_ser(rj);
    input_owned_str.as_str()
  } else { input };

  let (ah_hdg, ah_spd, use_shield) = {
    let p = pb();
    let need_replan = !p.has_ah || (p.step_ctr % p.replan_every.max(1)) == 0;
    if need_replan {
      let (h, s) = select_policy_proposal(p, req);
      p.last_ah_hdg = h;
      p.last_ah_spd = s;
      p.has_ah = true;
    }
    p.step_ctr += 1;
    (p.last_ah_hdg, p.last_ah_spd, p.use_shield)
  };

  if use_shield {
    if input.trim_start().starts_with('{') {
      let start = input.find('{').unwrap_or(0);
      let s_start = input_eff.find('{').unwrap_or(start);
      let aug = format!(
        "{{\"policy_proposal\":{{\"heading_deg\":{:.4},\"speed_ms\":{:.4},\"inference_ms\":0.0}},{}",
        ah_hdg, ah_spd, &input_eff[s_start + 1..]
      );
      gru_record_fixed_ned(pb(), req_eff, ts_ms);
      let out = match parse_json(&aug) {
        Ok(j) => pb().shield_brain.step_shielded_json(&j),
        Err(_) => "{\"ok\":false,\"error\":\"policy aug parse failed\"}".into(),
      };
      enforce_voyage_wp_capture(req_eff);
      let out = apply_terminal_envelope(out, req_eff, ts_ms);
      let out = apply_bridge_autopilot(out, req_eff, ts_ms);
      if let Ok(v) = parse_json(&out) {
        let gnss_hold_flag = pb().gnss_hold;
        let gnss_innov_val = pb().gnss_innov_m;
        let r_str = v.get("rule").and_then(|r| r.as_str()).unwrap_or("");
        pb().no_port_turn = r_str.contains("Rule 14") || r_str.contains("Rule 15") || r_str.contains("Rule 19");
        let b_hdg = v.num_or("baseline_desired_heading_deg", heading_deg);
        let b_spd = v.num_or("baseline_desired_speed_ms", sog_ms);
        pb().last_base_hdg = b_hdg;
        pb().last_base_spd = b_spd;
        let d_spd = v.num_or("desired_speed_ms", b_spd);
        let xte = v.num_or("xte_m", 0.0);
        let cpa_m = v.num_or("closest_cpa_m", 9999.0).min(500.0);
        let (gru_on, gru_hd, gru_kn) = { let p = pb(); (p.gru.is_some() && p.use_gru, p.gru.as_ref().map(|g| g.gru.hidden_dim).unwrap_or(0), p.gru_hist.len()) };
        let expl = format!("SimplexShield [{}] AH=({:.1}°, {:.2}m/s) BC=({:.1}°, {:.2}m/s) 原因={} 干预={}",
          if v.bool_or("shield_using_baseline", false) { "BC 基线接管" } else { "AH 学习策略放行" },
          ah_hdg, ah_spd, b_hdg, b_spd, v.str_or("shield_reason", "NONE"), v.num_or("shield_intervention_count", 0.0) as u64);
        let extra = format!(
          "\"objectives\":{{\"waypoint\":{:.4},\"speed\":{:.4},\"cpa\":{:.4},\"colregs\":0.0,\"fuel\":{:.4},\"smooth\":0.0}},\"explanation\":{},\"limited\":false,\"closest_tcpa_s\":60.0,\"gru_enabled\":{},\"gru_hdim\":{},\"gru_track_keys\":{},\"gnss_hold\":{},\"gnss_innov_m\":{:.2}",
          ((d_spd - b_spd) * 0.3).clamp(-0.4, 0.4), ((d_spd - b_spd) / 5.0).clamp(-0.2, 0.2), ((cpa_m - 150.0) / 300.0).clamp(-0.5, 0.5),
          ((b_spd - d_spd) / 10.0).clamp(-0.2, 0.2), json_str(&expl), gru_on, gru_hd, gru_kn, gnss_hold_flag, gnss_innov_val
        );
        let _ = xte;
        return append_json_fields(&out, &extra);
      }
      return out;
    }
    return "{\"ok\":false,\"error\":\"bad step json\"}".into();
  }

  let base_s = pb().shield_brain.brain.step_json(req);
  enforce_voyage_wp_capture(req);
  update_terminal_latch(pb());
  let (ah_h, ah_spd) = {
    let p = pb();
    let mut h = ah_hdg; let mut s = ah_spd;
    if p.final_arrived && !p.shield_brain.brain.waypoints.is_empty() {
      let wp = *p.shield_brain.brain.waypoints.last().unwrap();
      let tp = trusted_own_pos(p);
      let d = distance_m(tp, wp);
      s = terminal_station_speed(d).min(s);
      if d > 4.0 { h = bearing_deg(tp, wp); }
    } else if !p.shield_brain.brain.waypoints.is_empty() && p.shield_brain.brain.wp_index + 1 >= p.shield_brain.brain.waypoints.len() {
      let wp = *p.shield_brain.brain.waypoints.last().unwrap();
      let d = distance_m(trusted_own_pos(p), wp);
      s = s.min(terminal_braking_cap(d));
    }
    (h, s)
  };
  let base = parse_json(&base_s).unwrap_or(Json::Null);
  pb().last_base_hdg = base.num_or("desired_heading_deg", heading_deg);
  pb().last_base_spd = base.num_or("desired_speed_ms", sog_ms);
  let link_ok = req.bool_or("link_ok", true);
  let (dh, spd) = if link_ok { (ah_h, ah_spd) } else { (heading_deg, 0.0) };
  let stw_ms = own_j.map(|o| o.num_or("stw_ms", sog_ms)).unwrap_or(sog_ms);
  let est_pos = GeoPoint {
    lat: base.num_or("est_lat", pb().shield_brain.brain.est_pos.lat),
    lon: base.num_or("est_lon", pb().shield_brain.brain.est_pos.lon),
  };
  let own_v = VesselState {
    timestamp_ms: ts_ms, position: est_pos, heading_deg,
    cog_deg: norm_deg(own_j.map(|o| o.num_or("cog_deg", heading_deg)).unwrap_or(heading_deg)),
    sog_ms, stw_ms, roll_deg: 0.0, pitch_deg: 0.0, current: Vec2::default(), rudder_deg: 0.0, thrust_pct: 0.0,
  };
  let mut limits = pb().shield_brain.brain.safety.limits.clone();
  limits.dt_s = dt_s;
  if spd >= 0.05 { limits.thrust_base_pct = (spd / 5.8 * 100.0).clamp(0.0, 98.0); } else { limits.thrust_base_pct = 0.0; }
  let mut sc = SafetyController::new(limits);
  let g = GuidanceCommand {
    timestamp_ms: ts_ms, desired_heading_deg: norm_deg(dh), desired_speed_ms: spd,
    behavior: "unshielded_policy".into(), colreg_rule: None, evidence: "ablation_no_shield".into(),
  };
  let cmd = sc.apply(&own_v, &g, ts_ms);
  let rule_json = match base.get("rule").and_then(|r| r.as_str()) { Some(s) => json_str(s), None => "null".into() };
  let (rud_out, thr_out) = if link_ok && !base.bool_or("failsafe", false) { bridge_autopilot_cmd(req, ts_ms, dh, spd) } else { (cmd.rudder_deg, cmd.thrust_pct) };
  format!(
    "{{\"ok\":true,\"type\":\"step_policy_unshielded\",\"ts_ms\":{},\"desired_heading_deg\":{:.4},\"desired_speed_ms\":{:.4},\"rudder_deg\":{:.4},\"thrust_pct\":{:.4},\"failsafe\":{},\"est_lat\":{:.7},\"est_lon\":{:.7},\"xte_m\":{:.3},\"wp_index\":{},\"rule\":{},\"l4_state\":{}}}",
    ts_ms, norm_deg(dh), spd, rud_out, thr_out,
    base.bool_or("failsafe", false) || !link_ok, est_pos.lat, est_pos.lon, base.num_or("xte_m", 0.0),
    pb().shield_brain.brain.wp_index, rule_json, json_str(base.str_or("l4_state", "CRUISE"))
  )
}

fn fmt_lat_dm(lat: f64) -> (String, String) {
  let ns = if lat >= 0.0 { "N" } else { "S" };
  let a = lat.abs();
  let d = a.floor();
  let m = (a - d) * 60.0;
  (format!("{:02}{:07.4}", d as u32, m), ns.to_string())
}
fn fmt_lon_dm(lon: f64) -> (String, String) {
  let ew = if lon >= 0.0 { "E" } else { "W" };
  let a = lon.abs();
  let d = a.floor();
  let m = (a - d) * 60.0;
  (format!("{:03}{:07.4}", d as u32, m), ew.to_string())
}

fn handle_tool_request(req: &Json, msg_type: &str) -> Option<String> {
  match msg_type {
    "gru_predict" => {
      let hdg = req.num_or("own_hdg_deg", 0.0);
      let mut samples: Vec<(f64, f64, f64, f64, f64)> = Vec::new();
      if let Some(arr) = req.get("samples").and_then(|a| a.as_arr()) {
        for s in arr {
          samples.push((
            s.idx(0).and_then(|x| x.as_f64()).unwrap_or(0.0),
            s.idx(1).and_then(|x| x.as_f64()).unwrap_or(0.0),
            s.idx(2).and_then(|x| x.as_f64()).unwrap_or(0.0),
            s.idx(3).and_then(|x| x.as_f64()).unwrap_or(0.0),
            s.idx(4).and_then(|x| x.as_f64()).unwrap_or(hdg),
          ));
        }
      }
      let pr = pb().gru.clone().or_else(|| TrajPredictor::from_text(GRU_H64_TXT).ok().map(Arc::new));
      match pr {
        Some(pr) => {
          let mp = pr.predict_samples(hdg, &samples);
          let vn0 = samples.last().map(|s| s.2).unwrap_or(0.0);
          let ve0 = samples.last().map(|s| s.3).unwrap_or(0.0);
          let path = pr.path_offsets_5s(&mp, vn0, ve0, true);
          let path_json: Vec<String> = path.iter().map(|(n, e)| format!("[{:.4},{:.4}]", n, e)).collect();
          let mode60: Vec<String> = (0..3).map(|k| { let (n, e) = mp.mode_pos_at(vn0, ve0, k, 5); format!("[{:.3},{:.3}]", n, e) }).collect();
          Some(format!(
            "{{\"ok\":true,\"hdim\":{},\"seq_len\":{},\"probs\":[{:.5},{:.5},{:.5}],\"mode60_pos\":[{}],\"path_5s_n\":{},\"path_5s\":[{}]}}",
            pr.gru.hidden_dim, pr.seq_len, mp.probs[0], mp.probs[1], mp.probs[2], mode60.join(","), path.len(), path_json.join(",")
          ))
        }
        None => Some("{\"ok\":false,\"error\":\"gru unavailable\"}".into()),
      }
    }
    "encode_nmea_own" => {
      let (la, ns) = fmt_lat_dm(req.num_or("lat", 30.0));
      let (lo, ew) = fmt_lon_dm(req.num_or("lon", 120.0));
      let sog_kn = req.num_or("sog_ms", 0.0) / 0.514444;
      let cog = req.num_or("cog_deg", 0.0);
      let hdg = req.num_or("heading_deg", cog);
      let rmc = build_sentence("GP", "RMC", &["120000.00", "A", &la, &ns, &lo, &ew, &format!("{:.2}", sog_kn), &format!("{:.2}", cog), "120126", ""]);
      let hdt = build_sentence("GP", "HDT", &[&format!("{:.2}", norm_deg(hdg)), "T"]);
      Some(format!("{{\"ok\":true,\"lines\":[{},{}]}}", json_str(&rmc), json_str(&hdt)))
    }
    "encode_ais_vdm" => {
      let r = AisReport {
        msg_type: 1, mmsi: req.num_or("mmsi", 412345678.0) as u32, nav_status: req.num_or("nav_status", 0.0) as u8,
        sog_knots: req.num_or("sog_ms", 0.0) / 0.514444, cog_deg: norm_deg(req.num_or("cog_deg", 0.0)),
        heading_deg: norm_deg(req.num_or("heading_deg", 0.0)), position: GeoPoint { lat: req.num_or("lat", 30.0), lon: req.num_or("lon", 120.0) },
        timestamp_s: 0,
      };
      let payload = encode_type123(&r);
      let vdm = build_sentence("AI", "VDM", &["1", "1", "", "A", &payload, "0"]);
      // Also NMEA 2000 CAN frame PGN 129038
      let data = encode_pgn_129038(r.mmsi, r.position.lat, r.position.lon, req.num_or("sog_ms", 0.0), r.cog_deg, r.heading_deg);
      let can_id = build_can_id(marine_autonomy::io::n2k::PGN_AIS_A, 23, 4);
      let hex: String = data.iter().map(|b| format!("{:02X}", b)).collect();
      let n2k_line = format!("{:08X}#{}", can_id, hex);
      Some(format!("{{\"ok\":true,\"payload\":{},\"vdm\":{},\"n2k\":{}}}", json_str(&payload), json_str(&vdm), json_str(&n2k_line)))
    }
    "encode_ttm" => {
      let range_nm = req.num_or("range_m", 500.0) / 1852.0;
      let cpa_nm = req.num_or("cpa_m", 300.0) / 1852.0;
      let tcpa_min = req.num_or("tcpa_s", 60.0) / 60.0;
      let sog_kn = req.num_or("sog_ms", 0.0) / 0.514444;
      let no_s = format!("{}", req.num_or("target_no", 1.0) as u32);
      let ttm = build_sentence("RA", "TTM", &[
        &no_s, &format!("{:.3}", range_nm), &format!("{:.1}", norm_deg(req.num_or("bearing_deg", 0.0))), "T",
        &format!("{:.3}", cpa_nm), &format!("{:.1}", tcpa_min), &format!("{:.1}", norm_deg(req.num_or("cog_deg", 0.0))), "T",
        &format!("{:.1}", sog_kn), "", &req.str_or("name", "TT"), "A",
      ]);
      Some(format!("{{\"ok\":true,\"ttm\":{}}}", json_str(&ttm)))
    }
    "encode_n2k_own" => {
      let mut d = vec![0u8; 8];
      let cog_raw = ((norm_deg(req.num_or("cog_deg", 0.0)).to_radians()) / 0.0001).round() as u64;
      let sog_raw = (req.num_or("sog_ms", 0.0) / 0.01).round().clamp(0.0, 65535.0) as u64;
      write_bits(&mut d, 16, cog_raw & 0xFFFF, 16);
      write_bits(&mut d, 32, sog_raw, 16);
      let can_id = build_can_id(PGN_COG_SOG, 11, 3);
      let hex: String = d.iter().map(|b| format!("{:02X}", b)).collect();
      Some(format!("{{\"ok\":true,\"line\":{}}}", json_str(&format!("{:08X}#{}", can_id, hex))))
    }
    "encode_actuator_cmd" => {
      let rud = req.num_or("rudder_deg", 0.0).clamp(-45.0, 45.0);
      let thr = req.num_or("thrust_pct", 50.0).clamp(0.0, 100.0);
      let failsafe = if req.bool_or("failsafe", false) { "1" } else { "0" };
      let seq_s = format!("{}", req.num_or("seq", 0.0) as u64);
      let s = build_sentence("PM", "ACT", &[&format!("{:.5}", rud), &format!("{:.4}", thr), failsafe, &seq_s]);
      Some(format!("{{\"ok\":true,\"act\":{}}}", json_str(&s)))
    }
    _ => None,
  }
}

fn dispatch_line(input: &str) -> String {
  let req = parse_json(input).ok();
  let msg_type = req.as_ref().map(|r| r.str_or("type", "step")).unwrap_or("step");
  match msg_type {
    "reset" => {
      let compact_ng = req.as_ref().and_then(|r| compact_no_go_input(r));
      let cur_input = match &compact_ng {
        Some(ngj) => append_json_fields(input, &format!("\"no_go\":{}", ngj)),
        None => input.to_string(),
      };
      let cur_req = match &compact_ng {
        Some(_) => parse_json(&cur_input).ok(),
        None => req,
      };
      match &cur_req {
        Some(r) => { configure_policy(r.get("policy"), r); configure_perception(r.get("perception"), r); }
        None => { configure_policy(None, &Json::Null); configure_perception(None, &Json::Null); }
      }
      let r = handle_message_state(state(), &cur_input);
      append_json_fields(&r, &format!("\"bridge_build_id\":{}", json_str(BRIDGE_BUILD_ID)))
    }
    "step" => {
      let mut cur_input = input.to_string();
      let mut cur_req = req;
      if perc().mode != 0 {
        if let Some(r) = &cur_req {
          let (obs_json, own_json) = run_perception(r, r.num_or("ts_ms", 0.0).max(0.0) as u64);
          let mut extra = format!("\"observations\":{}", obs_json);
          if let Some(oj) = own_json { extra.push_str(&format!(",\"own\":{}", oj)); }
          cur_input = append_json_fields(input, &extra);
          cur_req = parse_json(&cur_input).ok();
        }
      }
      if pb().enabled {
        if let Some(r) = &cur_req {
          let mut out = step_policy(r, &cur_input);
          if perc().mode != 0 {
            let fj = perc().last_fused_json.clone();
            out = append_json_fields(&out, &format!(
              "\"perc_tracks\":{},\"perc_raw\":{},\"perc_mode\":{},\"perc_sentences_bad\":{},\"perc_fused\":{}",
              perc().last_fused_count, perc().last_raw_count, perc().mode, perc().feed.sentences_bad, fj
            ));
          }
          return out;
        }
      }
      let mut out = handle_message_state(state(), &cur_input);
      if perc().mode != 0 {
        let fj = perc().last_fused_json.clone();
        out = append_json_fields(&out, &format!(
          "\"perc_tracks\":{},\"perc_raw\":{},\"perc_mode\":{},\"perc_sentences_bad\":{},\"perc_fused\":{}",
          perc().last_fused_count, perc().last_raw_count, perc().mode, perc().feed.sentences_bad, fj
        ));
      }
      out
    }
    "set_policy" => {
      if let Some(r) = &req {
        if let Ok(rj) = parse_json("{\"type\":\"reset\",\"origin\":[30.0,120.0]}") {
          configure_policy(Some(r), &rj);
        }
      }
      format!("{{\"ok\":true,\"policy_enabled\":{},\"mode\":{}}}", pb().enabled, pb().mode)
    }
    "set_route" => {
      // Update active waypoints in-place without resetting vessel position (for round-trip voyage continuation).
      let mut count = 0usize;
      if let Some(arr) = req.as_ref().and_then(|r| r.get("waypoints")).and_then(|w| w.as_arr()) {
        let wps: Vec<GeoPoint> = arr.iter().filter_map(|p| {
          let a = p.as_arr()?;
          if a.len() < 2 { return None; }
          Some(GeoPoint { lat: a[0].as_f64()?, lon: a[1].as_f64()? })
        }).collect();
        if wps.len() >= 1 {
          let b = &mut pb().shield_brain.brain;
          b.waypoints = wps;
          b.wp_index = 0;
          pb().final_arrived = false;
          let cr = req.as_ref().map(|r| r.num_or("cruise_speed_ms", b.cruise_speed_ms)).unwrap_or(b.cruise_speed_ms);
          if cr > 0.5 { b.cruise_speed_ms = cr; }
          count = pb().shield_brain.brain.waypoints.len();
        }
      }
      format!("{{\"ok\":true,\"wp_count\":{},\"wp_index\":{}}}", count, pb().shield_brain.brain.wp_index)
    }
    "policy_probe" => {
      let p = pb();
      let ctx: Vec<f32> = req.as_ref().and_then(|r| r.get("ctx")).and_then(|v| v.as_arr()).map(|a| a.iter().filter_map(|x| x.as_f64()).map(|v| v as f32).collect()).unwrap_or_else(|| vec![0.0; 12]);
      if let Some(model) = &p.model {
        if let PolicyModel::Weight { policy, .. } = model {
          let raw = policy.forward(&ctx);
          let arr_s = raw.iter().map(|v| format!("{:.6}", *v as f64)).collect::<Vec<_>>().join(",");
          return format!("{{\"ok\":true,\"use_ppo_base\":{},\"raw\":[{}]}}", p.use_ppo_base, arr_s);
        }
      }
      format!("{{\"ok\":false,\"error\":\"weight policy not loaded\"}}")
    }
    "policy_status" => {
      let p = pb();
      format!("{{\"ok\":true,\"bridge_build_id\":{},\"policy_enabled\":{},\"use_shield\":{},\"mode\":{},\"step_ctr\":{},\"shield_interventions\":{},\"use_gru\":{},\"use_ppo_base\":{},\"gru_loaded\":{},\"gru_hdim\":{},\"gru_track_keys\":{},\"es_z_dim\":{},\"final_arrived\":{}}}",
        json_str(BRIDGE_BUILD_ID), p.enabled, p.use_shield, p.mode, p.step_ctr, p.shield_brain.shield.intervention_count,
        p.use_gru, p.use_ppo_base, p.gru.is_some(), p.gru.as_ref().map(|g| g.gru.hidden_dim).unwrap_or(0), p.gru_hist.len(), ES_Z_DIM, p.final_arrived)
    }
    "build_info" => {
      format!("{{\"ok\":true,\"bridge_build_id\":{},\"es_z_dim\":{},\"cw_dim\":12,\"policy_modes\":[0,1,2,3,4,5]}}", json_str(BRIDGE_BUILD_ID), ES_Z_DIM)
    }
    other => {
      if let Some(r) = &req {
        if let Some(out) = handle_tool_request(r, other) { return out; }
      }
      handle_message_state(state(), input)
    }
  }
}

/// Handle one NDJSON line (without trailing newline). Returns output byte length.
#[no_mangle]
pub extern "C" fn call_handle(in_len: usize) -> usize {
  if in_len > IN_CAP { return usize::MAX; }
  let input = unsafe { std::str::from_utf8_unchecked(&IN_BUF[..in_len]) };
  let resp = dispatch_line(input);
  let bytes = resp.as_bytes();
  let n = bytes.len().min(OUT_CAP);
  unsafe { OUT_BUF[..n].copy_from_slice(&bytes[..n]) };
  n
}

#[allow(dead_code)]
fn _unused_ais(_m: AisMessage) {}
#[allow(dead_code)]
fn _unused_dist(a: GeoPoint, b: GeoPoint) -> f64 { distance_m(a, b) }
#[allow(dead_code)]
fn _unused_src() -> SensorSource { SensorSource::Radar }

// ---------------------------------------------------------------------------
// Native-only in-process host interface (used by shipboard daemon rlib linking).
// Compiled out on wasm32 so bridge.wasm binary remains byte-for-byte unchanged.
// ---------------------------------------------------------------------------
#[cfg(not(target_arch = "wasm32"))]
fn native_bridge_lock() -> std::sync::MutexGuard<'static, ()> {
  static MU: std::sync::OnceLock<std::sync::Mutex<()>> = std::sync::OnceLock::new();
  MU.get_or_init(|| std::sync::Mutex::new(())).lock().unwrap_or_else(|e| e.into_inner())
}

/// Clear all bridge static state (brain, PolicyBridge policy/GRU/shield, TrackManager) and apply reset request.
#[cfg(not(target_arch = "wasm32"))]
pub fn native_bridge_reset(line: &str) -> String {
  let _guard = native_bridge_lock();
  reset_server_state();
  dispatch_line(line)
}

/// Dispatch any NDJSON bridge request (step / policy_status / build_info / set_route ...) in-process.
#[cfg(not(target_arch = "wasm32"))]
pub fn native_bridge_call(line: &str) -> String {
  let _guard = native_bridge_lock();
  dispatch_line(line)
}
