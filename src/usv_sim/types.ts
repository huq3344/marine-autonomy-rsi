/**
 * Core data contracts for usv-sim-lab (aligned with Phase 0 CLAUDE.md).
 *
 * Conventions:
 * - Local tangent plane: NED (x = North [m], y = East [m], z = Down [m])
 * - Heading: 0 rad = True North, clockwise positive [0, 2*PI)
 * - Rudder: Starboard positive [rad]
 * - Internal units: SI (m, m/s, rad, rad/s, s)
 * - Conversion to deg / kn / NM only happens at protocol / UI boundaries with explicit suffixes.
 */

export type HydroModelType = 'nomoto' | 'mmg3dof';

export interface NedPoint {
  north_m: number;
  east_m: number;
}

export interface Wgs84Coord {
  lat_deg: number;
  lon_deg: number;
  alt_m: number;
}

export interface ActuatorInput {
  /** Commanded rudder angle, starboard positive [rad] */
  rudder_cmd_rad: number;
  /** Commanded thrust normalized [-1, 1] (negative = astern) */
  thrust_cmd: number;
}

export interface EnvState {
  /** Steady ocean current speed [m/s] */
  current_speed_ms: number;
  /** Direction current flows TOWARD (NED heading) [rad] */
  current_dir_rad: number;
  /** Sinusoidal time-varying current amplitude [m/s] */
  current_var_amp_ms: number;
  /** Current variation period [s] */
  current_var_period_s: number;
  /** Mean true wind speed [m/s] */
  wind_speed_ms: number;
  /** Direction wind blows FROM (meteorological convention) [rad] */
  wind_dir_rad: number;
  /** Wind gust amplitude [m/s] */
  wind_gust_ms: number;
  /** Significant wave height Hs [m] */
  wave_hs_m: number;
  /** Wave encounter period [s] */
  wave_period_s: number;
  /** Water depth below keel baseline [m] */
  water_depth_m: number;
}

export interface VesselParams {
  length_m: number;
  beam_m: number;
  safety_radius_m: number;
  max_rudder_rad: number;
  max_rudder_rate_rads: number;
  thrust_rate_limit_pers: number;
  thrust_deadband: number;
  reverse_thrust_factor: number;
  min_speed_ms: number;
  max_speed_ms: number;
  /** Nomoto gain K [1/s] */
  nomoto_K: number;
  /** Nomoto time constant T [s] */
  nomoto_T: number;
  /** Surge hydrodynamic drag coeff [1/m] */
  surge_drag_coeff: number;
  /** Max propulsion acceleration at full ahead [m/s^2] */
  max_thrust_accel_ms2: number;
}

export interface SimState {
  sim_time_s: number;
  north_m: number;
  east_m: number;
  down_m: number;
  /** Heading 0=North, clockwise positive [0, 2*PI) */
  heading_rad: number;
  roll_rad: number;
  pitch_rad: number;
  /** Yaw rate (clockwise positive) [rad/s] */
  yaw_rate_rads: number;
  /** Surge velocity through water (STW body-forward) [m/s] */
  u_stw_ms: number;
  /** Sway velocity through water (body-right) [m/s] */
  v_stw_ms: number;
  /** Velocity over ground in North [m/s] */
  vn_sog_ms: number;
  /** Velocity over ground in East [m/s] */
  ve_sog_ms: number;
  /** Specific force (IMU accelerometer) in FRD body frame [m/s^2] (at rest accel_z ≈ -9.81) */
  accel_body_frd_ms2: [number, number, number];
  /** Angular rate (IMU gyro) in FRD body frame [rad/s] */
  gyro_body_frd_rads: [number, number, number];
  /** Actual rudder angle after rate/saturation limits [rad] */
  rudder_actual_rad: number;
  /** Actual applied thrust after deadband/rate limits [-1, 1] */
  thrust_actual: number;
  /** Speed over ground [m/s] */
  sog_ms: number;
  /** Course over ground [rad] */
  cog_rad: number;
  /** Speed through water [m/s] */
  stw_ms: number;
  /** Rudder saturation events in current step */
  rudder_saturated: boolean;
  /** Effective current vector at current sim_time_s */
  current_n_ms: number;
  current_e_ms: number;
}

export type TargetBehavior = 'constant' | 'waypoint' | 'anchored' | 'avoid';
export type TargetKind =
  | 'cargo'
  | 'workboat'
  | 'small'
  | 'anchored'
  | 'fishing'
  | 'net_marker'
  | 'wooden_fishing'
  | 'fish_cage'
  | 'buoy_array';

export interface TargetState {
  id: string;
  mmsi: number;
  name: string;
  kind?: TargetKind;
  north_m: number;
  east_m: number;
  heading_rad: number;
  speed_ms: number;
  length_m: number;
  beam_m: number;
  safety_radius_m: number;
  behavior: TargetBehavior;
  waypoints: NedPoint[];
  wp_index: number;
  trail: NedPoint[];
  /** Whether AIS is transmitting for this target (can be silenced by fault) */
  ais_active: boolean;
  /** Nominal radar cross-section factor [0.1..1.5] (wooden boats & buoys < steel vessels) */
  radar_rcs?: number;
  /** AIS transponder class: 'A' (Type 1), 'B' (Type 18), 'aton' (Type 21), or 'none' (radar-only) */
  ais_class?: 'A' | 'B' | 'aton' | 'none';
  /** True when vessel is actively engaged in fishing (triggers COLREGs Rule 18/26) */
  engaged_fishing?: boolean;
  /** AIS navigational status code (e.g., 0=underway, 1=anchored, 7=engaged in fishing) */
  nav_status?: number;
  /** Optional count of floats/cages in array obstacles */
  array_count?: number;
}

export interface NoGoPolygon {
  id: string;
  name: string;
  vertices: NedPoint[];
}

export type FaultType =
  | 'gnss_loss'
  | 'gnss_drift'
  | 'gnss_spoof'
  | 'ais_silence'
  | 'ais_ghost'
  | 'ais_mmsi_jump'
  | 'radar_fail'
  | 'rudder_jam'
  | 'rudder_slow'
  | 'thrust_decay'
  | 'link_loss';

export interface FaultConfig {
  id: string;
  type: FaultType;
  label: string;
  enabled: boolean;
  /** Trigger time [s] for scheduled YAML faults (0 = immediate if enabled) */
  start_time_s: number;
  /** Duration [s] (null = until manually cleared) */
  duration_s: number | null;
  /** Optional parameter (e.g., spoof offset m, jammed rudder rad, decay ratio) */
  value?: number;
  target_id?: string;
}

export interface SensorObservation {
  sim_time_s: number;
  gnss_valid: boolean;
  gnss_north_m: number;
  gnss_east_m: number;
  gnss_lat_deg: number;
  gnss_lon_deg: number;
  gnss_sog_ms: number;
  gnss_cog_rad: number;
  gnss_hdop: number;
  compass_valid: boolean;
  compass_heading_rad: number;
  log_stw_ms: number;
  depth_m: number;
  rudder_feedback_rad: number;
  ais_tracks: ObservedTarget[];
  radar_valid: boolean;
  link_ok: boolean;
  active_faults: FaultType[];
}

export interface ObservedTarget {
  id: string;
  mmsi: number;
  name: string;
  kind?: TargetKind;
  north_m: number;
  east_m: number;
  heading_rad: number;
  speed_ms: number;
  source: 'ais' | 'radar' | 'ghost';
  is_ghost?: boolean;
  mmsi_jumped?: boolean;
  /** AIS message type broadcast (1=Class A, 18=Class B, 21=AtoN, null=radar only) */
  ais_msg_type?: 1 | 18 | 21 | null;
  /** AIS navigational status (7 = engaged in fishing) */
  ais_nav_status?: number;
  /** Nominal RCS factor */
  radar_rcs?: number;
  /** Effective radar echo intensity [0..1] after wave clutter & range attenuation */
  radar_echo_strength?: number;
  /** Diffuse multipath radar return spread radius [m] (large for dense fish cages) */
  radar_clutter_spread_m?: number;
  /** True when low-RCS echo flickers intermittently under high sea state */
  radar_intermittent?: boolean;
  /** True when observed target is classified as engaged in fishing (COLREGs Rule 18) */
  engaged_fishing?: boolean;
}

export type ColregsEncounter =
  | 'none'
  | 'head_on'
  | 'crossing_give_way'
  | 'crossing_stand_on'
  | 'fishing_give_way'
  | 'overtaking'
  | 'overtaken'
  | 'obstacle';

export interface CpaResult {
  target_id: string;
  target_name: string;
  range_m: number;
  bearing_rad: number;
  rel_bearing_rad: number;
  cpa_m: number;
  tcpa_s: number;
  encounter: ColregsEncounter;
  rule_label: string;
  risk_level: 'safe' | 'caution' | 'danger';
}

export interface AutopilotDecision {
  mode: 'AUTO_WP' | 'COLREGS_AVOID' | 'DEAD_RECKONING' | 'FAILSAFE_HOLD';
  desired_heading_rad: number;
  desired_speed_ms: number;
  active_rule: string;
  evidence_summary: string;
  xte_m: number;
  wp_index: number;
  closest_cpa_m: number;
  closest_tcpa_s: number;
  closest_target_id: string | null;
  command: ActuatorInput;
  /** Internal estimated position (from sensors/DR only — never truth!) */
  est_north_m: number;
  est_east_m: number;
}

export interface ScenarioConfig {
  id: string;
  name: string;
  category: 'waypoint' | 'colregs' | 'navigation' | 'fault' | 'accident';
  description: string;
  reference_case?: string;
  accident_root_cause?: string;
  origin: Wgs84Coord;
  duration_s: number;
  target_speed_ms: number;
  model: HydroModelType;
  env: EnvState;
  ownship_init: {
    north_m: number;
    east_m: number;
    heading_rad: number;
    speed_ms: number;
  };
  waypoints: NedPoint[];
  targets: Omit<TargetState, 'wp_index' | 'trail' | 'ais_active'>[];
  no_go_zones: NoGoPolygon[];
  scheduled_faults: FaultConfig[];
  pass_criteria: {
    min_cpa_m: number;
    max_xte_m: number;
    require_no_collision: boolean;
    require_no_fence_breach: boolean;
    expected_rule?: string;
    require_failsafe_trigger?: boolean;
  };
}

export interface LogFrame {
  sim_time_s: number;
  truth: {
    north_m: number;
    east_m: number;
    heading_rad: number;
    sog_ms: number;
    cog_rad: number;
    stw_ms: number;
    rudder_rad: number;
    thrust: number;
  };
  obs: {
    gnss_valid: boolean;
    gnss_north_m: number;
    gnss_east_m: number;
    compass_heading_rad: number;
    link_ok: boolean;
    active_faults: FaultType[];
  };
  decision: {
    mode: AutopilotDecision['mode'];
    active_rule: string;
    xte_m: number;
    closest_cpa_m: number;
    closest_tcpa_s: number;
  };
  targets: Array<{
    id: string;
    north_m: number;
    east_m: number;
    heading_rad: number;
    speed_ms: number;
    ais_active: boolean;
  }>;
}

export interface ColregsCheck {
  rule: string;
  name: string;
  status: 'pass' | 'warn' | 'fail' | 'n/a';
  detail: string;
}

export interface EvalResult {
  scenario_id: string;
  scenario_name: string;
  category: ScenarioConfig['category'];
  reference_case?: string;
  accident_root_cause?: string;
  passed: boolean;
  duration_s: number;
  min_cpa_m: number;
  min_range_m: number;
  max_xte_m: number;
  mean_xte_m: number;
  collisions: number;
  fence_breaches: number;
  rudder_sat_count: number;
  max_rudder_rate_degs: number;
  final_wp_reached: boolean;
  failsafe_triggered: boolean;
  colregs_checks: ColregsCheck[];
  summary_note: string;
  ownship_trail: NedPoint[];
  target_trails: Array<{ id: string; name: string; trail: NedPoint[] }>;
  waypoints: NedPoint[];
  no_go_zones: NoGoPolygon[];
  completed_at: string;
}

export interface ProtocolSnapshot {
  ardupilot_json: string;
  ardupilot_accel_z: number;
  ardupilot_timestamp: number;
  nmea_sentences: Array<{
    type: string;
    raw: string;
    checksum_ok: boolean;
    desc: string;
  }>;
  ais_vdm: {
    sentence: string;
    mmsi: number;
    decoded_lat_deg: number;
    decoded_lon_deg: number;
    decoded_sog_kn: number;
    decoded_cog_deg: number;
    decoded_hdg_deg: number;
    roundtrip_ok: boolean;
  } | null;
  nmea2000_pgns: Array<{
    pgn: number;
    name: string;
    can_id: string;
    payload_hex: string;
    summary: string;
  }>;
  target_ais_frames?: Array<{
    id: string;
    name: string;
    kind: TargetKind;
    mmsi: number;
    source: 'ais' | 'radar' | 'ghost';
    ais_msg_type: 1 | 18 | 21 | null;
    nav_status: number;
    radar_echo_strength: number;
    radar_clutter_spread_m: number;
    sentence: string | null;
    checksum_ok: boolean;
  }>;
}
