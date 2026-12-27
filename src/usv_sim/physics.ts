/**
 * USV Hydrodynamics Kernel (Phase 1):
 * - RK4 integration with default fixed dt = 0.02s (50 Hz)
 * - NomotoModel (1st-order KT response + quadratic resistance/propulsion)
 * - MMG3DOFModel (surge/sway/yaw 3-DOF simplified maneuvering model)
 * - Actuator physical constraints (rudder angle/rate limits, thrust deadband/rate, reverse factor)
 * - EnvironmentModel (steady + time-varying current, wind drag/moment, wave excitation)
 * - Strict STW vs SOG/COG separation
 */

import { angleWrapRad, DEG2RAD, headingToNedUnit, nedVectorToHeading } from './coords.ts';
import type { ActuatorInput, EnvState, HydroModelType, SimState, VesselParams } from './types.ts';

export const GRAVITY_MS2 = 9.80665;
export const DEFAULT_DT_S = 0.02;

export const DEFAULT_VESSEL_PARAMS: VesselParams = {
  length_m: 6.5,
  beam_m: 2.2,
  safety_radius_m: 16,
  max_rudder_rad: 35 * DEG2RAD,
  max_rudder_rate_rads: 22 * DEG2RAD,
  thrust_rate_limit_pers: 0.9,
  thrust_deadband: 0.03,
  reverse_thrust_factor: 0.55,
  min_speed_ms: -2.0,
  max_speed_ms: 8.5,
  nomoto_K: 0.28,
  nomoto_T: 2.4,
  surge_drag_coeff: 0.042,
  max_thrust_accel_ms2: 1.55,
};

export function createInitialEnv(overrides?: Partial<EnvState>): EnvState {
  return {
    current_speed_ms: 0.25,
    current_dir_rad: 90 * DEG2RAD,
    current_var_amp_ms: 0.05,
    current_var_period_s: 90,
    wind_speed_ms: 2.5,
    wind_dir_rad: 300 * DEG2RAD,
    wind_gust_ms: 0.8,
    wave_hs_m: 0.35,
    wave_period_s: 5.5,
    water_depth_m: 14.5,
    ...overrides,
  };
}

export function createInitialSimState(init: {
  north_m?: number;
  east_m?: number;
  heading_rad?: number;
  speed_ms?: number;
  sim_time_s?: number;
}): SimState {
  const heading_rad = angleWrapRad(init.heading_rad ?? 0);
  const u_stw_ms = init.speed_ms ?? 0;
  const unit = headingToNedUnit(heading_rad);
  return {
    sim_time_s: init.sim_time_s ?? 0,
    north_m: init.north_m ?? 0,
    east_m: init.east_m ?? 0,
    down_m: 0,
    heading_rad,
    roll_rad: 0,
    pitch_rad: 0,
    yaw_rate_rads: 0,
    u_stw_ms,
    v_stw_ms: 0,
    vn_sog_ms: unit.north_m * u_stw_ms,
    ve_sog_ms: unit.east_m * u_stw_ms,
    accel_body_frd_ms2: [0, 0, -GRAVITY_MS2],
    gyro_body_frd_rads: [0, 0, 0],
    rudder_actual_rad: 0,
    thrust_actual: u_stw_ms > 0.1 ? Math.min(1, u_stw_ms / 6.0) : 0,
    sog_ms: Math.abs(u_stw_ms),
    cog_rad: heading_rad,
    stw_ms: Math.abs(u_stw_ms),
    rudder_saturated: false,
    current_n_ms: 0,
    current_e_ms: 0,
  };
}

/** Evaluate instantaneous ocean current vector in NED [m/s] */
export function evaluateCurrent(env: EnvState, sim_time_s: number): { n: number; e: number } {
  const speed =
    env.current_speed_ms +
    env.current_var_amp_ms * Math.sin((2 * Math.PI * sim_time_s) / Math.max(10, env.current_var_period_s));
  const dirUnit = headingToNedUnit(env.current_dir_rad);
  return { n: dirUnit.north_m * speed, e: dirUnit.east_m * speed };
}

/** Evaluate body-frame wind force/moment disturbances (surge accel, sway accel, yaw accel) */
function evaluateWindAccel(
  env: EnvState,
  heading_rad: number,
  sim_time_s: number
): { au: number; av: number; ar: number } {
  const gust =
    env.wind_gust_ms *
    (0.6 * Math.sin(0.37 * sim_time_s) + 0.4 * Math.sin(0.91 * sim_time_s + 1.2));
  const wSpeed = Math.max(0, env.wind_speed_ms + gust);
  // Wind blows FROM wind_dir_rad, so vector pushing vessel is toward wind_dir + PI
  const pushDir = angleWrapRad(env.wind_dir_rad + Math.PI);
  const relAngle = pushDir - heading_rad;
  const wUnit = headingToNedUnit(relAngle); // north_m acts as forward component, east_m as starboard
  const q = wSpeed * wSpeed;
  // Calibrated windage coefficients for a 6.5m USV
  const au = 0.00075 * q * wUnit.north_m;
  const av = 0.0014 * q * wUnit.east_m;
  const ar = 0.00038 * q * wUnit.east_m * (0.6 + 0.4 * wUnit.north_m);
  return { au, av, ar };
}

interface CoreDerivState {
  north_m: number;
  east_m: number;
  heading_rad: number;
  u: number;
  v: number;
  r: number;
}

/** Compute state derivatives for either Nomoto or MMG 3-DOF model */
function computeDerivatives(
  s: CoreDerivState,
  rudder_rad: number,
  thrust: number,
  model: HydroModelType,
  params: VesselParams,
  env: EnvState,
  sim_time_s: number
): CoreDerivState {
  const curr = evaluateCurrent(env, sim_time_s);
  const wind = evaluateWindAccel(env, s.heading_rad, sim_time_s);

  const effectiveThrust =
    thrust >= 0 ? thrust : thrust * params.reverse_thrust_factor;
  const thrustAccel = effectiveThrust * params.max_thrust_accel_ms2;

  let du = 0;
  let dv = 0;
  let dr = 0;

  if (model === 'nomoto') {
    // 1st-order Nomoto KT model + quadratic surge resistance
    const speedFactor = Math.max(0.25, Math.min(1.5, Math.abs(s.u) / 3.5));
    const effectiveK = params.nomoto_K * (s.u >= -0.05 ? speedFactor : -0.65 * speedFactor);
    const waveYaw =
      env.wave_hs_m * 0.012 * Math.sin((2 * Math.PI * sim_time_s) / Math.max(2, env.wave_period_s) + 0.4);

    du = thrustAccel - params.surge_drag_coeff * s.u * Math.abs(s.u) - 0.08 * s.u + wind.au;
    // Slight sway damping toward zero (small drift coupling in Nomoto)
    dv = -0.85 * s.v + 0.12 * s.u * rudder_rad + wind.av;
    dr = (effectiveK * rudder_rad - s.r) / Math.max(0.4, params.nomoto_T) + wind.ar + waveYaw;
  } else {
    // Simplified MMG 3-DOF (surge / sway / yaw) with coupled added-mass & rudder lift
    const uAbs = Math.max(0.3, Math.abs(s.u));
    const rudderForce = 0.24 * uAbs * uAbs * Math.sin(rudder_rad);
    const rudderDrag = 0.032 * uAbs * uAbs * Math.sin(rudder_rad) * Math.sin(rudder_rad);
    const swayDamp = 0.62 * uAbs * s.v + 0.35 * s.v * Math.abs(s.v);
    const yawDamp = 0.58 * uAbs * s.r + 0.42 * s.r * Math.abs(s.r);
    const coriolisU = 0.85 * s.v * s.r;
    const coriolisV = -0.92 * s.u * s.r;
    const waveYaw =
      env.wave_hs_m * 0.018 * Math.sin((2 * Math.PI * sim_time_s) / Math.max(2, env.wave_period_s) + 0.8);

    // Rudder lift yields sway force and positive yaw torque (starboard rudder -> clockwise turn)
    du =
      thrustAccel -
      params.surge_drag_coeff * s.u * Math.abs(s.u) -
      0.065 * s.u -
      rudderDrag +
      coriolisU +
      wind.au;
    dv = -0.18 * rudderForce + coriolisV * 0.14 - swayDamp * 0.65 + wind.av;
    dr = 0.29 * rudderForce * Math.sign(s.u || 1) - 0.55 * yawDamp - 0.14 * s.v + wind.ar + waveYaw;
  }

  // Transform body velocity (u, v) in NED heading frame to Earth NED velocity + ocean current
  const f = headingToNedUnit(s.heading_rad);
  // Starboard unit vector is heading + PI/2 => ( -f.east, f.north )
  const vn = f.north_m * s.u - f.east_m * s.v + curr.n;
  const ve = f.east_m * s.u + f.north_m * s.v + curr.e;

  return {
    north_m: vn,
    east_m: ve,
    heading_rad: s.r,
    u: du,
    v: dv,
    r: dr,
  };
}

/**
 * Step vessel state forward by dt_s using fixed-step RK4 integration.
 */
export function stepHydrodynamics(
  prev: SimState,
  input: ActuatorInput,
  model: HydroModelType,
  env: EnvState,
  dt_s: number = DEFAULT_DT_S,
  params: VesselParams = DEFAULT_VESSEL_PARAMS,
  actuatorFault?: {
    rudder_jam_rad?: number | null;
    rudder_rate_scale?: number;
    thrust_scale?: number;
  }
): SimState {
  // 1. Apply actuator deadband, saturation, and rate limits
  const rawRudderCmd = actuatorFault?.rudder_jam_rad != null
    ? actuatorFault.rudder_jam_rad
    : input.rudder_cmd_rad;
  const clampedRudderCmd = Math.max(-params.max_rudder_rad, Math.min(params.max_rudder_rad, rawRudderCmd));
  const rudderSaturated =
    Math.abs(input.rudder_cmd_rad) >= params.max_rudder_rad - 1e-4 ||
    actuatorFault?.rudder_jam_rad != null;

  const rateScale = actuatorFault?.rudder_rate_scale ?? 1.0;
  const maxDeltaRudder = params.max_rudder_rate_rads * rateScale * dt_s;
  const dRudder = clampedRudderCmd - prev.rudder_actual_rad;
  const rudder_actual_rad =
    actuatorFault?.rudder_jam_rad != null
      ? actuatorFault.rudder_jam_rad
      : prev.rudder_actual_rad + Math.max(-maxDeltaRudder, Math.min(maxDeltaRudder, dRudder));

  let thrustTarget = Math.max(-1, Math.min(1, input.thrust_cmd));
  if (Math.abs(thrustTarget) < params.thrust_deadband) thrustTarget = 0;
  thrustTarget *= actuatorFault?.thrust_scale ?? 1.0;

  const maxDeltaThrust = params.thrust_rate_limit_pers * dt_s;
  const dThrust = thrustTarget - prev.thrust_actual;
  const thrust_actual =
    prev.thrust_actual + Math.max(-maxDeltaThrust, Math.min(maxDeltaThrust, dThrust));

  // 2. RK4 integration of core dynamics
  const y0: CoreDerivState = {
    north_m: prev.north_m,
    east_m: prev.east_m,
    heading_rad: prev.heading_rad,
    u: prev.u_stw_ms,
    v: prev.v_stw_ms,
    r: prev.yaw_rate_rads,
  };

  const t0 = prev.sim_time_s;
  const k1 = computeDerivatives(y0, rudder_actual_rad, thrust_actual, model, params, env, t0);
  const y1: CoreDerivState = {
    north_m: y0.north_m + 0.5 * dt_s * k1.north_m,
    east_m: y0.east_m + 0.5 * dt_s * k1.east_m,
    heading_rad: y0.heading_rad + 0.5 * dt_s * k1.heading_rad,
    u: y0.u + 0.5 * dt_s * k1.u,
    v: y0.v + 0.5 * dt_s * k1.v,
    r: y0.r + 0.5 * dt_s * k1.r,
  };

  const k2 = computeDerivatives(y1, rudder_actual_rad, thrust_actual, model, params, env, t0 + 0.5 * dt_s);
  const y2: CoreDerivState = {
    north_m: y0.north_m + 0.5 * dt_s * k2.north_m,
    east_m: y0.east_m + 0.5 * dt_s * k2.east_m,
    heading_rad: y0.heading_rad + 0.5 * dt_s * k2.heading_rad,
    u: y0.u + 0.5 * dt_s * k2.u,
    v: y0.v + 0.5 * dt_s * k2.v,
    r: y0.r + 0.5 * dt_s * k2.r,
  };

  const k3 = computeDerivatives(y2, rudder_actual_rad, thrust_actual, model, params, env, t0 + 0.5 * dt_s);
  const y3: CoreDerivState = {
    north_m: y0.north_m + dt_s * k3.north_m,
    east_m: y0.east_m + dt_s * k3.east_m,
    heading_rad: y0.heading_rad + dt_s * k3.heading_rad,
    u: y0.u + dt_s * k3.u,
    v: y0.v + dt_s * k3.v,
    r: y0.r + dt_s * k3.r,
  };

  const k4 = computeDerivatives(y3, rudder_actual_rad, thrust_actual, model, params, env, t0 + dt_s);

  const nextTime = t0 + dt_s;
  const north_m = y0.north_m + (dt_s / 6) * (k1.north_m + 2 * k2.north_m + 2 * k3.north_m + k4.north_m);
  const east_m = y0.east_m + (dt_s / 6) * (k1.east_m + 2 * k2.east_m + 2 * k3.east_m + k4.east_m);
  const heading_rad = angleWrapRad(
    y0.heading_rad + (dt_s / 6) * (k1.heading_rad + 2 * k2.heading_rad + 2 * k3.heading_rad + k4.heading_rad)
  );
  const u_stw_ms = Math.max(
    params.min_speed_ms,
    Math.min(
      params.max_speed_ms,
      y0.u + (dt_s / 6) * (k1.u + 2 * k2.u + 2 * k3.u + k4.u)
    )
  );
  const v_stw_ms = Math.max(
    -3.0,
    Math.min(3.0, y0.v + (dt_s / 6) * (k1.v + 2 * k2.v + 2 * k3.v + k4.v))
  );
  const yaw_rate_rads = y0.r + (dt_s / 6) * (k1.r + 2 * k2.r + 2 * k3.r + k4.r);

  // 3. Roll/pitch wave excitation (first-order low-frequency sway/roll feel)
  const omega = (2 * Math.PI) / Math.max(2.0, env.wave_period_s);
  const roll_rad =
    env.wave_hs_m * 0.055 * Math.sin(omega * nextTime) + 0.12 * yaw_rate_rads * Math.abs(u_stw_ms) * 0.05;
  const pitch_rad =
    env.wave_hs_m * 0.025 * Math.sin(omega * nextTime * 1.15 + 1.1) + 0.004 * thrust_actual;

  // 4. Separate STW and SOG/COG explicitly
  const curr = evaluateCurrent(env, nextTime);
  const f = headingToNedUnit(heading_rad);
  const vn_sog_ms = f.north_m * u_stw_ms - f.east_m * v_stw_ms + curr.n;
  const ve_sog_ms = f.east_m * u_stw_ms + f.north_m * v_stw_ms + curr.e;
  const sog_ms = Math.hypot(vn_sog_ms, ve_sog_ms);
  const cog_rad = sog_ms > 0.05 ? nedVectorToHeading(vn_sog_ms, ve_sog_ms) : heading_rad;
  const stw_ms = Math.hypot(u_stw_ms, v_stw_ms);

  // 5. IMU specific force in FRD body frame (at rest, accel_z = -9.80665 m/s^2 for ArduPilot JSON)
  const au_meas = (k1.u + 2 * k2.u + 2 * k3.u + k4.u) / 6;
  const av_meas = (k1.v + 2 * k2.v + 2 * k3.v + k4.v) / 6 + u_stw_ms * yaw_rate_rads;
  const accel_x = au_meas - GRAVITY_MS2 * Math.sin(pitch_rad);
  const accel_y = av_meas + GRAVITY_MS2 * Math.sin(roll_rad) * Math.cos(pitch_rad);
  const accel_z = -GRAVITY_MS2 * Math.cos(roll_rad) * Math.cos(pitch_rad);

  const roll_rate = (roll_rad - prev.roll_rad) / dt_s;
  const pitch_rate = (pitch_rad - prev.pitch_rad) / dt_s;

  return {
    sim_time_s: nextTime,
    north_m,
    east_m,
    down_m: -0.15 * env.wave_hs_m * Math.sin(omega * nextTime + 0.5),
    heading_rad,
    roll_rad,
    pitch_rad,
    yaw_rate_rads,
    u_stw_ms,
    v_stw_ms,
    vn_sog_ms,
    ve_sog_ms,
    accel_body_frd_ms2: [accel_x, accel_y, accel_z],
    gyro_body_frd_rads: [roll_rate, pitch_rate, yaw_rate_rads],
    rudder_actual_rad,
    thrust_actual,
    sog_ms,
    cog_rad,
    stw_ms,
    rudder_saturated: rudderSaturated,
    current_n_ms: curr.n,
    current_e_ms: curr.e,
  };
}
