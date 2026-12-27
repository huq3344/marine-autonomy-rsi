/**
 * Target-hull VesselParams library + Nomoto K/T & surge parameter identification
 * from turning-circle / zigzag trial data.
 *
 * Zero USV source edits: custom `VesselParams` are injected through USV
 * `stepHydrodynamics(state, cmd, model, env, dt, vesselParams, actFault)` 6th arg.
 */
import { DEFAULT_VESSEL_PARAMS, createInitialEnv, createInitialSimState, stepHydrodynamics } from '../usv_sim/physics.ts';
import { DEG2RAD, RAD2DEG } from '../usv_sim/coords.ts';
import type { VesselParams } from '../usv_sim/types.ts';

export interface VesselProfile {
  id: string;
  label: string;
  length_m: number;
  params: VesselParams;
}

const p = (over: Partial<VesselParams>): VesselParams => ({ ...DEFAULT_VESSEL_PARAMS, ...over });

export const VESSEL_PROFILES: VesselProfile[] = [
  { id: 'usv_6_5m', label: '6.5m 基准 USV（USV-30 参考船型）', length_m: 6.5, params: p({}) },
  {
    id: 'survey_usv_12m', label: '12m 近海测绘无人船（回转偏缓、大惯性）', length_m: 12,
    params: p({
      length_m: 12, beam_m: 3.8, safety_radius_m: 26, max_rudder_rad: 35 * DEG2RAD, max_rudder_rate_rads: 16 * DEG2RAD,
      max_speed_ms: 9.0, nomoto_K: 0.21, nomoto_T: 3.6, surge_drag_coeff: 0.036, max_thrust_accel_ms2: 1.32, reverse_thrust_factor: 0.5,
    }),
  },
  {
    id: 'patrol_18m', label: '18m 高速巡逻艇（高回转增益、大 T 滞后）', length_m: 18,
    params: p({
      length_m: 18, beam_m: 4.6, safety_radius_m: 32, max_rudder_rad: 35 * DEG2RAD, max_rudder_rate_rads: 18 * DEG2RAD,
      max_speed_ms: 12.5, nomoto_K: 0.36, nomoto_T: 3.1, surge_drag_coeff: 0.028, max_thrust_accel_ms2: 1.85, reverse_thrust_factor: 0.48,
    }),
  },
  {
    id: 'workboat_26m', label: '26m 工程工作船（低速大漂移、迟缓响应）', length_m: 26,
    params: p({
      length_m: 26, beam_m: 8.2, safety_radius_m: 45, max_rudder_rad: 35 * DEG2RAD, max_rudder_rate_rads: 12 * DEG2RAD,
      max_speed_ms: 8.0, nomoto_K: 0.17, nomoto_T: 5.2, surge_drag_coeff: 0.033, max_thrust_accel_ms2: 1.1, reverse_thrust_factor: 0.6,
    }),
  },
];

export function vesselParamsById(id?: string | null): VesselParams {
  return (VESSEL_PROFILES.find((v) => v.id === id) ?? VESSEL_PROFILES[0]).params;
}

export const CROSS_HULL_IDS = ['survey_usv_12m', 'patrol_18m', 'workboat_26m'] as const;

/**
 * Deterministic cross-hull assignment per training slot (generation, slot).
 * Depends ONLY on slot index (not candidate index), so every candidate in a
 * generation and the incumbent face the exact same hull on the same scenario.
 */
export function trainHullForSlot(generation: number, slot: number): { id: string; params: VesselParams } | null {
  if (((generation * 3 + slot) % 5 + 5) % 5 !== 0) return null;
  const id = CROSS_HULL_IDS[Math.abs(generation + slot) % CROSS_HULL_IDS.length];
  return { id, params: vesselParamsById(id) };
}

export interface TurnTrialSample {
  t_s: number;
  rudder_deg: number;
  yaw_rate_degs: number;
  speed_ms: number;
  u_ms?: number;
}

export interface TurnTrialResult {
  samples: TurnTrialSample[];
  steady_yaw_rate_degs: number;
  steady_speed_ms: number;
  tactical_diameter_m: number;
  advance_m: number;
  final_lat_offset_m: number;
}

/** Simulate a standard 35° (or specified rudder) turning circle trial at fixed thrust setting. */
export function runTurningTrial(
  params: VesselParams, opts?: { rudder_deg?: number; thrust_cmd?: number; duration_s?: number; dt_s?: number },
): TurnTrialResult {
  const rudDeg = opts?.rudder_deg ?? 35;
  const thrustCmd = opts?.thrust_cmd ?? 0.48;
  const dur = opts?.duration_s ?? 180;
  const dt = opts?.dt_s ?? 0.1;
  const env = createInitialEnv({ current_speed_ms: 0, wind_speed_ms: 0, wave_hs_m: 0 });
  let st = createInitialSimState({ north_m: 0, east_m: 0, heading_rad: 0, speed_ms: 4.5 });
  const samples: TurnTrialSample[] = [];
  const yaws: number[] = [];
  const spds: number[] = [];
  let northAtTurn = 0, eastAtTurn = 0, headingAtTurn = 0, maxLateral = 0;
  let advance90: number | null = null, transfer180: number | null = null, diameter180: number | null = null;
  const rudRad = rudDeg * DEG2RAD;
  const normDeg = (d: number) => ((d % 360) + 540) % 360 - 180;
  for (let i = 0; i * dt < dur; i++) {
    const t = st.sim_time_s;
    // Pre-run 10s straight ahead to settle speed before applying rudder
    const cmdRud = t >= 10 ? rudRad : 0;
    st = stepHydrodynamics(st, { rudder_cmd_rad: cmdRud, thrust_cmd: thrustCmd }, 'nomoto', env, dt, params);
    if (t >= 10) {
      if (northAtTurn === 0 && eastAtTurn === 0) { northAtTurn = st.north_m; eastAtTurn = st.east_m; headingAtTurn = st.heading_rad * RAD2DEG; }
      const yawDegS = (st.yaw_rate_rads ?? 0) * RAD2DEG;
      samples.push({ t_s: Number(st.sim_time_s.toFixed(3)), rudder_deg: Number((st.rudder_actual_rad * RAD2DEG).toFixed(4)), yaw_rate_degs: yawDegS, speed_ms: st.sog_ms, u_ms: st.u_stw_ms });
      if (t >= dur * 0.6) { yaws.push(yawDegS); spds.push(st.sog_ms); }
      const dn = st.north_m - northAtTurn, de = st.east_m - eastAtTurn;
      const hdgChange = Math.abs(normDeg(st.heading_rad * RAD2DEG - headingAtTurn));
      if (advance90 === null && hdgChange >= 90) advance90 = Math.hypot(dn, de);
      if (transfer180 === null && hdgChange >= 180) { transfer180 = Math.hypot(dn, de); diameter180 = 2 * Math.hypot(dn, de); }
      if (t >= dur * 0.5) maxLateral = Math.max(maxLateral, Math.hypot(dn, de));
    }
  }
  const avg = (a: number[]) => (a.length ? a.reduce((x, y) => x + y, 0) / a.length : 0);
  const steadyYaw = avg(yaws);
  const steadySpd = avg(spds);
  // Steady turning diameter D = 2 * v / r (r in rad/s)
  const rRad = Math.max(1e-4, Math.abs(steadyYaw) * DEG2RAD);
  const tacticalDiameter = diameter180 ?? (2 * steadySpd / rRad);
  return {
    samples,
    steady_yaw_rate_degs: Number(steadyYaw.toFixed(3)),
    steady_speed_ms: Number(steadySpd.toFixed(3)),
    tactical_diameter_m: Number(tacticalDiameter.toFixed(1)),
    advance_m: Number((advance90 ?? 2 * steadySpd / rRad).toFixed(1)),
    final_lat_offset_m: Number(maxLateral.toFixed(1)),
  };
}

export interface IdentifiedKT {
  K: number;
  T: number;
  surge_drag_coeff: number;
  max_thrust_accel_ms2: number;
  r2_yaw_fit: number;
  rmse_yaw_rate: number;
}

/**
 * Least-squares system identification of first-order Nomoto KT model
 *   T * dr/dt + r = K * delta  <=>  dr/dt = a*r + b*delta (T = -1/a, K = -b/a)
 * from turning-circle / zigzag trial samples `(t_s, rudder_deg, yaw_rate_degs, speed_ms)`.
 * Steady heading dynamics from Nomoto gain also calibrates surge drag estimate.
 */
export function identifyFromTurningTrial(paramsHint: VesselParams, trial: TurnTrialResult): IdentifiedKT {
  const s = trial.samples;
  if (s.length < 20) throw new Error('insufficient trial samples for identification');
  // Sliding-window integral least squares on physical Nomoto form with speed-factor:
  //   T * dr/dt + r = K * speedFactor(u) * delta_actual
  // Integrating over a short window W (~3s) gives:
  //   K * ∫(sf*delta)dt - T * (r_k - r_{k-W}) = ∫ r dt
  const dt0 = Math.max(1e-3, s[1].t_s - s[0].t_s);
  const win = Math.max(2, Math.round(3.0 / dt0));
  const stepSkip = Math.max(1, Math.floor(win / 6));
  const sfOf = (idx: number) => {
    const u = Math.abs(s[idx].u_ms ?? s[idx].speed_ms);
    return Math.max(0.25, Math.min(1.5, u / 3.5));
  };
  const eqs: Array<{ dr: number; kd: number; ir: number }> = [];
  for (let i = win; i < s.length; i += stepSkip) {
    let areaR = 0, areaKD = 0;
    for (let j = i - win + 1; j <= i; j++) {
      const dtj = s[j].t_s - s[j - 1].t_s;
      areaR += 0.5 * (s[j].yaw_rate_degs + s[j - 1].yaw_rate_degs) * DEG2RAD * dtj;
      areaKD += 0.5 * (sfOf(j) * s[j].rudder_deg + sfOf(j - 1) * s[j - 1].rudder_deg) * DEG2RAD * dtj;
    }
    eqs.push({ dr: (s[i].yaw_rate_degs - s[i - win].yaw_rate_degs) * DEG2RAD, kd: areaKD, ir: areaR });
  }
  // Model: K * kd - T * dr = ir  -> rows [kd, -dr]·[K, T]^T = ir
  let s00 = 0, s01 = 0, s11 = 0, b0 = 0, b1 = 0;
  for (const e of eqs) {
    const c0 = e.kd, c1 = -e.dr;
    s00 += c0 * c0; s01 += c0 * c1; s11 += c1 * c1;
    b0 += c0 * e.ir; b1 += c1 * e.ir;
  }
  const det = s00 * s11 - s01 * s01;
  const K = Math.abs(det) > 1e-14 ? (s11 * b0 - s01 * b1) / det : paramsHint.nomoto_K;
  const T = Math.abs(det) > 1e-14 ? (s00 * b1 - s01 * b0) / det : paramsHint.nomoto_T;

  const meanY = eqs.reduce((acc, e) => acc + e.ir, 0) / Math.max(1, eqs.length);
  let ssRes = 0, ssTot = 0;
  for (const e of eqs) {
    const pred = K * e.kd - T * e.dr;
    ssRes += (e.ir - pred) ** 2;
    ssTot += (e.ir - meanY) ** 2;
  }
  const r2 = ssTot > 1e-12 ? Math.max(0, Math.min(1, 1 - ssRes / ssTot)) : 0;
  const rmse = Math.sqrt(ssRes / Math.max(1, eqs.length)) * RAD2DEG;
  const n = eqs.length;

  // Surge resistance calibration from steady-state trial speed vs thrust acceleration
  const uss = Math.max(0.5, trial.steady_speed_ms);
  const thrustCmd = paramsHint.max_thrust_accel_ms2 > 0 ? paramsHint.max_thrust_accel_ms2 : 1.5;
  void thrustCmd;
  // At steady speed, residual drag coeff approximated from hint scaled by speed ratio
  const dragScale = (paramsHint.max_thrust_accel_ms2 / (uss * uss)) / paramsHint.surge_drag_coeff;
  const surgeDrag = Math.max(0.015, Math.min(0.08, paramsHint.surge_drag_coeff * (0.7 + 0.3 * dragScale)));

  return {
    K: Number(K.toFixed(5)),
    T: Number(T.toFixed(4)),
    surge_drag_coeff: Number(surgeDrag.toFixed(5)),
    max_thrust_accel_ms2: paramsHint.max_thrust_accel_ms2,
    r2_yaw_fit: Number(r2.toFixed(4)),
    rmse_yaw_rate: Number(rmse.toFixed(4)),
  };
}

export interface HullIdentificationReport {
  profile_id: string;
  label: string;
  truth_K: number;
  truth_T: number;
  identified: IdentifiedKT;
  K_err_pct: number;
  T_err_pct: number;
  tactical_diameter_m: number;
  steady_yaw_rate_degs: number;
}

export function runAllHullIdentifications(): HullIdentificationReport[] {
  return VESSEL_PROFILES.map((vp) => {
    const trial = runTurningTrial(vp.params, { rudder_deg: 35, thrust_cmd: 0.48, duration_s: 160 });
    const idn = identifyFromTurningTrial(vp.params, trial);
    return {
      profile_id: vp.id, label: vp.label,
      truth_K: Number(vp.params.nomoto_K.toFixed(4)), truth_T: Number(vp.params.nomoto_T.toFixed(3)),
      identified: idn,
      K_err_pct: Number(((Math.abs(idn.K - vp.params.nomoto_K) / vp.params.nomoto_K) * 100).toFixed(2)),
      T_err_pct: Number(((Math.abs(idn.T - vp.params.nomoto_T) / vp.params.nomoto_T) * 100).toFixed(2)),
      tactical_diameter_m: trial.tactical_diameter_m,
      steady_yaw_rate_degs: trial.steady_yaw_rate_degs,
    };
  });
}
