/**
 * 3-DOF MMG (surge-sway-yaw) maneuvering model for the target ODD 30–80 m coastal/inland vessels.
 *
 * Honesty / provenance boundary:
 *  - These are engineering-scaled hydrodynamic coefficients derived from standard MMG prime-derivative
 *    ranges (length-displacement scaling). They are NOT claimed to be identified from real sea trials.
 *  - Real ship deployment requires running `hull_id.ts` on measured zigzag/turning-circle logs from the
 *    target hull and passing the holdout validation gates in `docs/ODD_SPEC_AND_REAL_DATA_SPEC.md`.
 *
 * Sign conventions (NED):
 *  - u: surge through water [m/s] (+ forward)
 *  - v: sway through water [m/s] (+ starboard / right)
 *  - r: yaw rate [rad/s] (+ turning to starboard / clockwise, heading psi increases with r)
 *  - rudder_rad > 0 = starboard rudder -> positive yaw moment (right turn)
 *  - psi: heading [rad] clockwise from North; position (north_m, east_m) adds water current.
 */

export interface MmgParams {
  id: string;
  length_m: number;
  beam_m: number;
  draft_m: number;
  block_coeff: number;
  mass_kg: number;
  xg_m: number;
  rho_kg_m3: number;
  /** Design / reference through-water speed for nondimensional derivative scaling [m/s]. */
  u_ref_ms: number;
  /** Added mass ratios (fraction of mass / moment of inertia). */
  xudot_frac: number;
  yvdot_frac: number;
  nrdot_frac: number;
  /** Non-dimensional MMG linear hydrodynamic derivatives. */
  yv_nd: number;
  yr_nd: number;
  nv_nd: number;
  nr_nd: number;
  yd_nd: number;
  nd_nd: number;
  /** Quadratic yaw damping for non-linear high-turn-rate behavior (typically 0..0.04 in prime units). */
  nrr_nd: number;
  /** Surge resistance coefficients (N) at reference scale: R(u) = res_lin*u + res_quad*u*|u|. */
  res_lin_n_per_ms: number;
  res_quad_n_per_m2s2: number;
  max_thrust_n: number;
  thrust_tau_s: number;
  rudder_rate_deg_s: number;
  max_rudder_deg: number;
  /** Provenance note for audits. */
  provenance: string;
}

export interface MmgState {
  u_ms: number;
  v_ms: number;
  r_rad_s: number;
  heading_rad: number;
  north_m: number;
  east_m: number;
  rudder_actual_rad: number;
  thrust_n: number;
  t_s: number;
}

export interface MmgControl {
  rudder_cmd_rad: number;
  /** Propulsion command in [-0.6, 1.0] fraction of max_thrust_n. */
  throttle: number;
}

export interface MmgEnv {
  current_north_ms?: number;
  current_east_ms?: number;
  /** Lateral wind force coefficient as fraction of max_thrust_n at max_wind_ref_ms. */
  wind_north_ms?: number;
  wind_east_ms?: number;
}

function clamp(x: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, x));
}
export function wrapPi(a: number): number {
  let x = (a + Math.PI) % (2 * Math.PI);
  if (x < 0) x += 2 * Math.PI;
  return x - Math.PI;
}

/** Build an engineering-scaled MMG hull parameter set from principal dimensions and nondim derivatives. */
export function buildMmgParams(
  lengthM: number,
  beamM: number,
  draftM: number,
  cb: number,
  uRefMs: number,
  over: Partial<Pick<MmgParams, 'yv_nd' | 'yr_nd' | 'nv_nd' | 'nr_nd' | 'yd_nd' | 'nd_nd' | 'nrr_nd' | 'max_rudder_deg'>> = {},
): MmgParams {
  const rho = 1025;
  const disp = rho * lengthM * beamM * draftM * cb; // displaced mass kg
  // Calm-water still-water resistance approximation (ITTC-57 friction + form + residual envelope) at u_ref.
  const sWetted = lengthM * (2 * draftM + beamM) * 0.85; // approx wetted surface m^2
  const u0 = uRefMs;
  const rn = (u0 * lengthM) / 1.19e-6; // kinematic viscosity ~1.19e-6 m^2/s
  const cf = 0.075 / Math.pow(Math.log10(Math.max(1e4, rn)) - 2, 2);
  const rQuad = 0.5 * rho * sWetted * (1.25 * cf + 0.0012); // N per (m/s)^2 total calm-water resistance slope factor
  const rLin = 0; // pure quadratic resistance with propeller thrust balance -> rQuad*u*|u| = maxThrust at cruise
  const maxThrust = rQuad * u0 * u0 * 1.45; // ~31% thrust reserve above design steady speed for maneuvering/current

  return {
    id: `mmg-${lengthM}m`,
    length_m: lengthM, beam_m: beamM, draft_m: draftM, block_coeff: cb,
    mass_kg: disp, xg_m: 0.01 * lengthM, rho_kg_m3: rho, u_ref_ms: u0,
    xudot_frac: 0.07, yvdot_frac: 0.55, nrdot_frac: 0.12,
    yv_nd: over.yv_nd ?? -0.3,
    yr_nd: over.yr_nd ?? 0.02,
    nv_nd: over.nv_nd ?? 0.02,
    nr_nd: over.nr_nd ?? -0.035,
    yd_nd: over.yd_nd ?? -0.02,
    nd_nd: over.nd_nd ?? 0.08,
    nrr_nd: over.nrr_nd ?? -0.015,
    res_lin_n_per_ms: rLin, res_quad_n_per_m2s2: rQuad,
    max_thrust_n: maxThrust,
    thrust_tau_s: clamp(lengthM / 38, 3.5, 14),
    rudder_rate_deg_s: 4.5,
    max_rudder_deg: over.max_rudder_deg ?? 32,
    provenance: 'engineering_mmg_scaling_prior_not_real_ship_identified',
  };
}

/** Standard target-ODD 30 m, 55 m and 80 m hull classes. */
export const MMG_HULL_PRESETS: Record<'L30' | 'L55' | 'L80', MmgParams> = {
  L30: buildMmgParams(30, 7.2, 2.2, 0.58, 5.2),
  L55: buildMmgParams(55, 11.5, 3.4, 0.62, 5.5),
  L80: buildMmgParams(80, 15.2, 4.4, 0.66, 5.8),
};

export function createMmgState(p: MmgParams, init?: Partial<MmgState>): MmgState {
  const u0 = init?.u_ms ?? 0;
  return {
    u_ms: u0, v_ms: init?.v_ms ?? 0, r_rad_s: init?.r_rad_s ?? 0,
    heading_rad: init?.heading_rad ?? 0, north_m: init?.north_m ?? 0, east_m: init?.east_m ?? 0,
    rudder_actual_rad: init?.rudder_actual_rad ?? 0,
    thrust_n: init?.thrust_n ?? p.res_quad_n_per_m2s2 * u0 * u0,
    t_s: init?.t_s ?? 0,
  };
}

interface Deriv { du: number; dv: number; dr: number; dn: number; de: number; dpsi: number; drud: number; dth: number; }

function deriv(s: MmgState, ctrl: MmgControl, p: MmgParams, env: MmgEnv): Deriv {
  const m = p.mass_kg;
  const izz = m * (p.length_m * p.length_m) / 12 * 0.8; // radius of gyration ~0.26*L
  const m11 = m * (1 + p.xudot_frac);
  const m22 = m * (1 + p.yvdot_frac);
  const m23 = m * p.xg_m; // symmetric added-mass cross term approx (m*xg)
  const m32 = m23;
  const m33 = izz * (1 + p.nrdot_frac);

  const u = s.u_ms, v = s.v_ms, r = s.r_rad_s, d = s.rudder_actual_rad;
  const u0 = p.u_ref_ms;
  // Standard MMG prime-system-II force/moment scales (Fref [N], Mref [N*m]); nondim velocities v'=v/u0, r'=L*r/u0
  const fRef = 0.5 * p.rho_kg_m3 * p.length_m * p.draft_m * u0 * u0;
  const mRef = fRef * p.length_m;
  const vp = v / u0, rp = (p.length_m * r) / u0, up2 = (u * Math.abs(u)) / (u0 * u0);

  const xHyd = -p.res_lin_n_per_ms * u - p.res_quad_n_per_m2s2 * u * Math.abs(u) + s.thrust_n;
  const yHyd = fRef * (p.yv_nd * vp + p.yr_nd * rp + p.yd_nd * up2 * d);
  // Linear + quadratic yaw damping and rudder yaw moment in nondim prime-II form
  const nHyd = mRef * (p.nv_nd * vp + p.nr_nd * rp + p.nrr_nd * rp * Math.abs(rp) + p.nd_nd * up2 * d);

  // Wind disturbance as simple aerodynamic pressure on above-water side area (starboard drift)
  let windForceY = 0;
  if (env.wind_east_ms !== undefined || env.wind_north_ms !== undefined) {
    const we = env.wind_east_ms ?? 0, wn = env.wind_north_ms ?? 0;
    const ch = Math.cos(s.heading_rad), sh = Math.sin(s.heading_rad);
    const vRelWindBodyY = -sh * wn + ch * we - v; // wind starboard speed minus ship sway
    windForceY = 0.5 * 1.225 * 1.6 * p.length_m * 1.4 * vRelWindBodyY * Math.abs(vRelWindBodyY);
  }

  const rhsY = yHyd - m * u * r + windForceY;
  const rhsN = nHyd - m * p.xg_m * u * r + windForceY * (0.15 * p.length_m);
  const det = m22 * m33 - m23 * m32;
  const dv = (m33 * rhsY - m23 * rhsN) / det;
  const dr = (m22 * rhsN - m32 * rhsY) / det;
  const du = (xHyd + m * v * r + m * p.xg_m * r * r) / m11;

  const targetRud = clamp(ctrl.rudder_cmd_rad, -p.max_rudder_deg * Math.PI / 180, p.max_rudder_deg * Math.PI / 180);
  const maxDRud = (p.rudder_rate_deg_s * Math.PI / 180);
  // Rate-limited rudder actuator expressed as continuous ODE slope clamp
  const rudErr = targetRud - d;
  const drud = Math.abs(rudErr) < 1e-6 ? 0 : clamp(rudErr * 6, -maxDRud, maxDRud);

  const targetTh = clamp(ctrl.throttle, -0.6, 1.0) * p.max_thrust_n;
  const dth = (targetTh - s.thrust_n) / p.thrust_tau_s;

  const ch = Math.cos(s.heading_rad), sh = Math.sin(s.heading_rad);
  const curN = env.current_north_ms ?? 0, curE = env.current_east_ms ?? 0;
  return {
    du, dv, dr,
    dn: u * ch - v * sh + curN,
    de: u * sh + v * ch + curE,
    dpsi: r,
    drud,
    dth,
  };
}

function addScaled(s: MmgState, k: Deriv, h: number, tAdd: number): MmgState {
  return {
    ...s,
    u_ms: s.u_ms + k.du * h, v_ms: s.v_ms + k.dv * h, r_rad_s: s.r_rad_s + k.dr * h,
    north_m: s.north_m + k.dn * h, east_m: s.east_m + k.de * h,
    heading_rad: wrapPi(s.heading_rad + k.dpsi * h),
    rudder_actual_rad: s.rudder_actual_rad + k.drud * h,
    thrust_n: s.thrust_n + k.dth * h,
    t_s: s.t_s + tAdd,
  };
}

/** One RK4 integration step (sub-stepped for numerical stability on large L small r inertia). */
export function stepMmg(s: MmgState, ctrl: MmgControl, p: MmgParams, dtS: number, env: MmgEnv = {}): MmgState {
  const nSub = Math.max(1, Math.ceil(dtS / 0.1));
  const h = dtS / nSub;
  let cur = s;
  for (let i = 0; i < nSub; i++) {
    const k1 = deriv(cur, ctrl, p, env);
    const k2 = deriv(addScaled(cur, k1, h / 2, 0), ctrl, p, env);
    const k3 = deriv(addScaled(cur, k2, h / 2, 0), ctrl, p, env);
    const k4 = deriv(addScaled(cur, k3, h, 0), ctrl, p, env);
    const avg: Deriv = {
      du: (k1.du + 2 * k2.du + 2 * k3.du + k4.du) / 6,
      dv: (k1.dv + 2 * k2.dv + 2 * k3.dv + k4.dv) / 6,
      dr: (k1.dr + 2 * k2.dr + 2 * k3.dr + k4.dr) / 6,
      dn: (k1.dn + 2 * k2.dn + 2 * k3.dn + k4.dn) / 6,
      de: (k1.de + 2 * k2.de + 2 * k3.de + k4.de) / 6,
      dpsi: (k1.dpsi + 2 * k2.dpsi + 2 * k3.dpsi + k4.dpsi) / 6,
      drud: (k1.drud + 2 * k2.drud + 2 * k3.drud + k4.drud) / 6,
      dth: (k1.dth + 2 * k2.dth + 2 * k3.dth + k4.dth) / 6,
    };
    cur = addScaled(cur, avg, h, h);
  }
  return cur;
}

export interface ManeuverLogPoint {
  t_s: number;
  rudder_deg: number;
  speed_ms: number;
  yaw_rate_deg_s: number;
  heading_deg: number;
  sway_ms: number;
  north_m: number;
  east_m: number;
}

/** Standard 10°/10° or 20°/20° zigzag test simulation for control-law checks and synthetic ID self-test. */
export function simulateZigzag(p: MmgParams, rudderDeg = 10, firstExecDeg = 10, durationS = 240, dtS = 0.2, uInit = p.u_ref_ms, env: MmgEnv = {}): ManeuverLogPoint[] {
  let s = createMmgState(p, { u_ms: uInit, thrust_n: p.res_quad_n_per_m2s2 * uInit * uInit });
  const out: ManeuverLogPoint[] = [];
  let side = 1;
  let startHdg = 0;
  const switchDeg = firstExecDeg;
  let cmd = (rudderDeg * Math.PI) / 180;
  const nSteps = Math.round(durationS / dtS);
  for (let i = 0; i < nSteps; i++) {
    const t = s.t_s;
    const hdgDeg = (s.heading_rad * 180) / Math.PI;
    if (i % Math.max(1, Math.round(1.0 / dtS)) === 0) {
      out.push({
        t_s: Number(t.toFixed(3)), rudder_deg: Number(((s.rudder_actual_rad * 180) / Math.PI).toFixed(3)),
        speed_ms: Number(Math.hypot(s.u_ms, s.v_ms).toFixed(4)),
        yaw_rate_deg_s: Number(((s.r_rad_s * 180) / Math.PI).toFixed(4)),
        heading_deg: Number(hdgDeg.toFixed(3)), sway_ms: Number(s.v_ms.toFixed(4)),
        north_m: Number(s.north_m.toFixed(2)), east_m: Number(s.east_m.toFixed(2)),
      });
    }
    if (t >= 4) {
      const rel = wrapPi(s.heading_rad - startHdg) * 180 / Math.PI;
      if (side === 1 && rel >= switchDeg) { side = -1; startHdg = s.heading_rad; cmd = -(rudderDeg * Math.PI) / 180; }
      else if (side === -1 && rel <= -switchDeg) { side = 1; startHdg = s.heading_rad; cmd = (rudderDeg * Math.PI) / 180; }
    }
    s = stepMmg(s, { rudder_cmd_rad: cmd, throttle: 0.69 }, p, dtS, env);
  }
  return out;
}

/** Turning circle maneuver at fixed rudder angle -> advance, tactical diameter and steady turning rate. */
export function simulateTurningCircle(p: MmgParams, rudderDeg = 25, durationS = 300, dtS = 0.2): {
  points: ManeuverLogPoint[]; advance_m: number; tactical_diameter_m: number; steady_turn_rate_deg_s: number; final_speed_ms: number;
} {
  let s = createMmgState(p, { u_ms: p.u_ref_ms, thrust_n: p.res_quad_n_per_m2s2 * p.u_ref_ms * p.u_ref_ms });
  const p0 = { n: s.north_m, e: s.east_m };
  const pts: ManeuverLogPoint[] = [];
  const nSteps = Math.round(durationS / dtS);
  for (let i = 0; i < nSteps; i++) {
    s = stepMmg(s, { rudder_cmd_rad: (rudderDeg * Math.PI) / 180, throttle: 0.69 }, p, dtS);
    if (i % 5 === 0) {
      pts.push({
        t_s: Number(s.t_s.toFixed(2)), rudder_deg: Number((s.rudder_actual_rad * 180 / Math.PI).toFixed(3)),
        speed_ms: Number(Math.hypot(s.u_ms, s.v_ms).toFixed(4)),
        yaw_rate_deg_s: Number((s.r_rad_s * 180 / Math.PI).toFixed(4)),
        heading_deg: Number((s.heading_rad * 180 / Math.PI).toFixed(3)), sway_ms: Number(s.v_ms.toFixed(4)),
        north_m: Number(s.north_m.toFixed(2)), east_m: Number(s.east_m.toFixed(2)),
      });
    }
  }
  const tail = pts.slice(-30);
  const steady = tail.reduce((a, b) => a + b.yaw_rate_deg_s, 0) / Math.max(1, tail.length);
  // Max distance from start along track approximates tactical diameter envelope
  let maxR = 0;
  for (const q of pts) maxR = Math.max(maxR, Math.hypot(q.north_m - p0.n, q.east_m - p0.e));
  const advance = Math.hypot(pts[Math.floor(pts.length / 3)].north_m - p0.n, pts[Math.floor(pts.length / 3)].east_m - p0.e);
  return {
    points: pts, advance_m: Number(advance.toFixed(1)), tactical_diameter_m: Number((2 * maxR * 0.5).toFixed(1)),
    steady_turn_rate_deg_s: Number(steady.toFixed(3)), final_speed_ms: Number((tail.reduce((a, b) => a + b.speed_ms, 0) / Math.max(1, tail.length)).toFixed(3)),
  };
}
