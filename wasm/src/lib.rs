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
use marine_autonomy::lab::{handle_message_state, LabServerState};
use marine_autonomy::lab_shield::ShieldedBrain;
use marine_autonomy::learning::policy::{
  ctx_features, weight_components, PolicyModel, CAND_TEMPLATES, CTX_FEAT_DIM,
  N_WEIGHT_DIMS, WEIGHT_BASE,
};
use marine_autonomy::learning::traj_pred::TrajPredictor;
use marine_autonomy::learning::TinyMlp;
use marine_autonomy::perception::ais::{encode_type123, AisReport};
use std::sync::Arc;

const IN_CAP: usize = 1024 * 1024;
const OUT_CAP: usize = 1024 * 1024;
const ES_Z_DIM: usize = 12;
const POLICY_BASE_SEED: u64 = 202_701_13;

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
  // Per-target timestamped samples (ts_ms, target_n_local, target_e_local, vn, ve, thdg)
  // in fixed bridge origin frame (target ground positions, NOT moving-ownship relative).
  gru_hist: HashMap<u64, VecDeque<(u64, f64, f64, f64, f64, f64)>>,
  gru_last_rec_ts: u64,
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
      gru_hist: HashMap::new(), gru_last_rec_ts: 0,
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
      pos_hist: HashMap::new(), fish_map: HashMap::new(), nav_map: HashMap::new(),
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

fn build_policy_model(mode: u8, z: &[f64], dims_override: Option<Vec<usize>>, use_ppo_base: bool) -> Result<Option<PolicyModel>, String> {
  if mode == 0 { return Ok(None); }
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
  p.last_ah_hdg = 0.0;
  p.last_ah_spd = 0.0;
  p.last_base_hdg = 0.0;
  p.last_base_spd = -1.0;
  p.use_gru = pj.map(|j| j.bool_or("use_gru", true)).unwrap_or(true);
  p.use_ppo_base = pj.map(|j| j.bool_or("use_ppo_base", true)).unwrap_or(true);
  p.gru_hist.clear();
  p.gru_last_rec_ts = 0;
  let mut scfg = SimplexConfig::default();
  scfg.min_cpa_m = 45.0;
  scfg.hold_ms = 8_000;
  if let Some(c) = req.get("config") {
    scfg.nogo_margin_m = c.num_or("nogo_guard_m", scfg.nogo_margin_m).clamp(5.0, 80.0);
  }
  match pj {
    Some(j) if j.bool_or("enabled", true) => {
      p.enabled = true;
      p.mode = j.num_or("mode", 1.0).clamp(0.0, 1.0) as u8;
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
    }
    _ => {
      p.enabled = false;
      p.model = None;
      p.use_shield = true;
    }
  }
  p.shield_brain.shield = SimplexShield::new(scfg);
  p.shield_brain.policy = None;
  // Wire the embedded GRU (hidden=64) directly into LabBrain::predictor so BOTH
  // eval_candidate_batch rollout and SimplexShield use GRU pred_path over CV extrapolation.
  p.gru = if p.enabled && p.use_gru { TrajPredictor::from_text(GRU_H64_TXT).ok().map(Arc::new) } else { None };
  p.shield_brain.brain.predictor = p.gru.clone();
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
      pc.tm.gate_m = c.num_or("gate_m", 95.0).clamp(30.0, 250.0);
      pc.tm.max_age_ms = c.num_or("max_age_ms", 20_000.0).clamp(3000.0, 60_000.0) as u64;
      pc.vel_window_ms = c.num_or("vel_window_ms", 10_000.0).clamp(4000.0, 25_000.0) as u64;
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
    if t.mmsi.is_none() {
      // Non-AIS radar/vision track: estimate ground velocity from track position history
      let vh = perc().pos_hist.entry(t.track_id).or_default();
      if vh.back().map(|b| b.0 != last_seen).unwrap_or(true) { vh.push_back((last_seen, t.position)); }
      while vh.len() > 2 && vh.front().map(|f| last_seen.saturating_sub(f.0) > perc().vel_window_ms).unwrap_or(false) { vh.pop_front(); }
      if vh.len() >= 2 {
        let first = vh.front().unwrap();
        let last = vh.back().unwrap();
        let dt = (last.0.saturating_sub(first.0)) as f64 / 1000.0;
        if dt >= 1.5 {
          let a = to_local_ned(perc().origin, first.1);
          let b = to_local_ned(perc().origin, last.1);
          let vn = (b.x - a.x) / dt;
          let ve = (b.y - a.y) / dt;
          let spd = (vn * vn + ve * ve).sqrt();
          if spd < 18.0 {
            sog = spd;
            if spd > 0.25 { cog = norm_deg(ve.atan2(vn).to_degrees()); }
          }
        }
      }
    }
    // Dead-reckon track forward from last measurement timestamp to current cycle
    let dr_s = age_s.clamp(0.0, 30.0);
    if dr_s > 0.3 && sog > 0.05 { pos = dead_reckon(pos, cog, sog * dr_s); }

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

/// Bridge-owned history in FIXED local NED frame (target ground position in origin frame).
/// Upstream `target_hist` stores moving-ownship-relative positions on every control tick (0.1 s), which
/// both contaminates target displacement with ownship motion and feeds 2.4 s of ticks into a GRU trained
/// on 24 s @ 2 s cadence. Here we resample linearly onto exact 2.000 s grid points; upstream
/// `eval_candidate_batch` / `step_shielded_json` then append the current observation -> exact 2 s cadence.
fn gru_record_and_resample(p: &mut PolicyBridge, req: &Json, ts_ms: u64, shield_mode: bool) {
  if !p.use_gru || p.gru.is_none() { return; }
  let origin = p.shield_brain.brain.origin;
  if ts_ms != p.gru_last_rec_ts || p.gru_last_rec_ts == 0 {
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
        while entry.len() > 48 || entry.front().map(|f| ts_ms.saturating_sub(f.0) > 45_000).unwrap_or(false) { entry.pop_front(); }
      }
    }
    p.gru_last_rec_ts = ts_ms;
  }
  let n_past = if shield_mode { 10 } else { 11 };
  let mut new_map: HashMap<u64, VecDeque<(f64, f64, f64, f64, f64)>> = HashMap::new();
  for (key, series) in p.gru_hist.iter() {
    if series.is_empty() { continue; }
    let mut dq = VecDeque::with_capacity(12);
    for k in (1..=n_past).rev() {
      let t_target = ts_ms.saturating_sub(k as u64 * 2000);
      dq.push_back(sample_series_at_ms(series, t_target));
    }
    new_map.insert(*key, dq);
  }
  p.shield_brain.brain.target_hist = new_map;
}

fn select_policy_proposal(p: &mut PolicyBridge, req: &Json) -> (f64, f64) {
  let own_j = req.get("own");
  let heading_deg = norm_deg(own_j.map(|o| o.num_or("heading_deg", 0.0)).unwrap_or(0.0));
  let lat = own_j.map(|o| o.num_or("lat", p.shield_brain.brain.est_pos.lat)).unwrap_or(p.shield_brain.brain.est_pos.lat);
  let lon = own_j.map(|o| o.num_or("lon", p.shield_brain.brain.est_pos.lon)).unwrap_or(p.shield_brain.brain.est_pos.lon);
  let sog_ms = own_j.map(|o| o.num_or("sog_ms", 0.0)).unwrap_or(0.0).max(0.0);
  let stw_ms = own_j.map(|o| o.num_or("stw_ms", sog_ms)).unwrap_or(sog_ms).max(0.0);
  let cruise = req.num_or("cruise_speed_ms", p.shield_brain.brain.cruise_speed_ms).max(0.5);
  let wp_count = p.shield_brain.brain.waypoints.len();
  let mut ref_spd = cruise;
  if wp_count > 0 {
    let wi = p.shield_brain.brain.wp_index.min(wp_count - 1);
    let wp = p.shield_brain.brain.waypoints[wi];
    let dist_wp = distance_m(GeoPoint { lat, lon }, wp);
    let cfg = &p.shield_brain.brain.cfg;
    let loiter_spd = if dist_wp < cfg.loiter_enter_m {
      ((dist_wp - cfg.loiter_min_spd_m) * cfg.loiter_gain).max(0.0)
    } else { cruise };
    if wi + 1 >= wp_count {
      ref_spd = if p.step_ctr > 2 && p.last_base_spd >= 0.0 { p.last_base_spd.min(cruise) } else { loiter_spd };
    }
  }
  let spd_ratio_ref = (ref_spd / cruise).clamp(0.05, 1.2);
  let own_pos = GeoPoint { lat, lon };
  let mut cands: Vec<String> = CAND_TEMPLATES.iter().map(|(dh, sr)| {
    format!("{{\"delta_hdg_deg\":{},\"speed_ms\":{:.3}}}", dh, (cruise * sr * spd_ratio_ref).max(0.0))
  }).collect();
  if wp_count > 0 {
    let wp = p.shield_brain.brain.waypoints[p.shield_brain.brain.wp_index.min(wp_count - 1)];
    let brg = bearing_deg(own_pos, wp);
    for dh in [0.0, 4.0, -4.0, 10.0, -10.0] {
      cands.push(format!("{{\"heading_deg\":{},\"speed_ms\":{:.3}}}", norm_deg(brg + dh), ref_spd.max(0.0)));
    }
  }
  let min_cpa = p.shield_brain.shield.cfg.min_cpa_m;
  gru_record_and_resample(p, req, req.num_or("ts_ms", 0.0).max(0.0) as u64, false);
  let eval_s = format!(
    "{{\"own\":{{\"lat\":{},\"lon\":{},\"heading_deg\":{},\"cog_deg\":{},\"sog_ms\":{}}},\"observations\":{},\"min_cpa_m\":{},\"cruise_speed_ms\":{},\"candidates\":[{}]}}",
    lat, lon, heading_deg, heading_deg, sog_ms, observations_json_array(req), min_cpa, cruise, cands.join(",")
  );
  if let Ok(er) = parse_json(&eval_s) {
    let (los_h, seg_h, xte_c, evals) = p.shield_brain.brain.eval_candidate_batch(&er);
    if evals.is_empty() { return (heading_deg, ref_spd); }
    if p.mode == 0 || p.model.is_none() {
      let mut best_idx: Option<usize> = None;
      let mut best_j = f64::INFINITY;
      for (i, e) in evals.iter().enumerate() {
        if !e.safe { continue; }
        let comp = weight_components(e, ref_spd.max(0.4), los_h, p.last_base_hdg, ref_spd);
        let mut j = 0.0;
        for k in 0..N_WEIGHT_DIMS { j += WEIGHT_BASE[k] * p.cost_scale[k] * comp[k]; }
        if j < best_j { best_j = j; best_idx = Some(i); }
      }
      let idx = best_idx.unwrap_or(0);
      return (evals[idx].heading_deg, evals[idx].speed_ms);
    }
    let model = p.model.as_ref().unwrap();
    if p.mode == 1 {
      if let PolicyModel::Weight { policy, .. } = model {
        let ctx = ctx_features(los_h, seg_h, xte_c, heading_deg, stw_ms, ref_spd.max(0.5), p.last_base_hdg, ref_spd, &evals);
        let raw = policy.forward(&ctx);
        let mut u = [0.0f64; N_WEIGHT_DIMS];
        for k in 0..N_WEIGHT_DIMS { u[k] = (raw[k] as f64).clamp(-1.0, 1.0); }
        let mut best_idx = 0usize;
        let mut best_j = f64::INFINITY;
        let mut found = false;
        for (i, e) in evals.iter().enumerate() {
          if !e.safe { continue; }
          let comp = weight_components(e, ref_spd.max(0.4), los_h, p.last_base_hdg, ref_spd);
          let mut j = 0.0;
          for k in 0..N_WEIGHT_DIMS { j += WEIGHT_BASE[k] * (1.0 + 0.30 * u[k]) * p.cost_scale[k] * comp[k]; }
          if j < best_j { best_j = j; best_idx = i; found = true; }
        }
        if found { return (evals[best_idx].heading_deg, evals[best_idx].speed_ms); }
        return (heading_deg, ref_spd);
      }
    }
    let act = model.select_greedy(heading_deg, stw_ms, ref_spd.max(0.5), los_h, seg_h, xte_c, p.last_base_hdg, ref_spd, &evals);
    (act.heading_deg, act.speed_ms)
  } else {
    (heading_deg, ref_spd)
  }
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

fn simplify_ring_ned(pts: &[(f64, f64)], eps: f64, max_verts: usize) -> Vec<(f64, f64)> {
  if pts.len() < 3 { return pts.to_vec(); }
  let mut ring = pts.to_vec();
  if ring.len() > 3 {
    let (x0, y0) = ring[0]; let (xn, yn) = *ring.last().unwrap();
    if ((xn - x0).powi(2) + (yn - y0).powi(2)).sqrt() < 1.0 { ring.pop(); }
  }
  let n = ring.len();
  if n <= max_verts {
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
    let simp = simplify_ring_ned(verts, 24.0, 10);
    if simp.len() < 3 { continue; }
    if total_verts + simp.len() > 180 { break; }
    if !first_poly { out_str.push(','); }
    first_poly = false;
    out_str.push('[');
    for (i, &(nx, ny)) in simp.iter().enumerate() {
      if i > 0 { out_str.push(','); }
      let d = (nx * nx + ny * ny).sqrt();
      let brg = norm_deg(nx.atan2(ny).to_degrees());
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
  let cap_m = req.num_or("voyage_wp_capture_m", 0.0);
  if cap_m <= 0.0 { return; }
  let b = &mut pb().shield_brain.brain;
  if b.wp_index + 1 < b.waypoints.len() {
    let wp = b.waypoints[b.wp_index];
    if distance_m(b.est_pos, wp) <= cap_m {
      b.wp_index += 1;
    }
  }
}

fn step_policy(req: &Json, input: &str) -> String {
  let ts_ms = req.num_or("ts_ms", 0.0).max(0.0) as u64;
  let dt_s = req.num_or("dt_s", 0.1).clamp(0.01, 1.0);
  let own_j = req.get("own");
  let heading_deg = norm_deg(own_j.map(|o| o.num_or("heading_deg", 0.0)).unwrap_or(0.0));
  let sog_ms = own_j.map(|o| o.num_or("sog_ms", 0.0)).unwrap_or(0.0).max(0.0);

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
      let aug = format!(
        "{{\"policy_proposal\":{{\"heading_deg\":{:.4},\"speed_ms\":{:.4},\"inference_ms\":0.0}},{}",
        ah_hdg, ah_spd, &input[start + 1..]
      );
      gru_record_and_resample(pb(), req, ts_ms, true);
      let out = match parse_json(&aug) {
        Ok(j) => pb().shield_brain.step_shielded_json(&j),
        Err(_) => "{\"ok\":false,\"error\":\"policy aug parse failed\"}".into(),
      };
      enforce_voyage_wp_capture(req);
      if let Ok(v) = parse_json(&out) {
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
          "\"objectives\":{{\"waypoint\":{:.4},\"speed\":{:.4},\"cpa\":{:.4},\"colregs\":0.0,\"fuel\":{:.4},\"smooth\":0.0}},\"explanation\":{},\"limited\":false,\"closest_tcpa_s\":60.0,\"gru_enabled\":{},\"gru_hdim\":{},\"gru_track_keys\":{}",
          ((d_spd - b_spd) * 0.3).clamp(-0.4, 0.4), ((d_spd - b_spd) / 5.0).clamp(-0.2, 0.2), ((cpa_m - 150.0) / 300.0).clamp(-0.5, 0.5),
          ((b_spd - d_spd) / 10.0).clamp(-0.2, 0.2), json_str(&expl), gru_on, gru_hd, gru_kn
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
  let base = parse_json(&base_s).unwrap_or(Json::Null);
  pb().last_base_hdg = base.num_or("desired_heading_deg", heading_deg);
  pb().last_base_spd = base.num_or("desired_speed_ms", sog_ms);
  let link_ok = req.bool_or("link_ok", true);
  let (dh, spd) = if link_ok { (ah_hdg, ah_spd) } else { (heading_deg, 0.0) };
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
  format!(
    "{{\"ok\":true,\"type\":\"step_policy_unshielded\",\"ts_ms\":{},\"desired_heading_deg\":{:.4},\"desired_speed_ms\":{:.4},\"rudder_deg\":{:.4},\"thrust_pct\":{:.4},\"failsafe\":{},\"est_lat\":{:.7},\"est_lon\":{:.7},\"xte_m\":{:.3},\"wp_index\":{},\"rule\":{},\"l4_state\":{}}}",
    ts_ms, norm_deg(dh), spd, cmd.rudder_deg, cmd.thrust_pct,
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
      handle_message_state(state(), &cur_input)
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
      format!("{{\"ok\":true,\"policy_enabled\":{},\"use_shield\":{},\"mode\":{},\"step_ctr\":{},\"shield_interventions\":{},\"use_gru\":{},\"use_ppo_base\":{},\"gru_loaded\":{},\"gru_hdim\":{},\"gru_track_keys\":{}}}",
        p.enabled, p.use_shield, p.mode, p.step_ctr, p.shield_brain.shield.intervention_count,
        p.use_gru, p.use_ppo_base, p.gru.is_some(), p.gru.as_ref().map(|g| g.gru.hidden_dim).unwrap_or(0), p.gru_hist.len())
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
