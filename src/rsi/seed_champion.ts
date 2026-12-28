// Protocol v6 seed champion hull LabConfig parameters.
// Paired with defaultPolicyGeneFields() (mode 0, shield_min_cpa_m=40, shield_hold_ms=4000),
// measured on USV-30 under 50 Hz OBB hull-contact & graded hull-CPA truth:
// safety=30/30, strict=30/30, pure-voyage effective completion 27/27 (100%), 0 hull contacts, 0 fence breaches.
export const SEED_CHAMPION_GENE: Record<string, number | string> = {
  "profile": "baseline",
  "xte_lead_m": 101.747,
  "xte_max_corr_deg": 36,
  "rule_side_penalty": 35.02,
  "heading_kp": 2.351,
  "thrust_kp": 33.126,
  "nogo_guard_m": 23.615,
  "clearance_pref_m": 80.404,
  "wp_capture_m": 34.975,
  "wp_pass_margin_m": 8.764,
  "loiter_enter_m": 56.173,
  "loiter_min_spd_m": 12.994,
  "loiter_gain": 0.137,
  "final_direct_bearing_m": 66.352,
  "safe_radius_m": 150,
  "cpa_horizon_s": 60,
  "thrust_base_pct": 76
};
