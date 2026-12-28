/**
 * Hull maneuvering identification (Nomoto K/T + sway-yaw derivative regression + online RLS)
 * from external rudder/heading-rate experiment logs (CSV / JSON).
 *
 * Anti-fabrication contract:
 *  - `sourceKind` MUST be declared by caller. Synthetic MMG logs fed back through this identifier are
 *    reported with `provenance.is_synthetic = true` and `is_real_ship_data = false` — never presented as
 *    real-vessel identification. Only `sourceKind === 'ship_trial'` from external measured records sets
 *    `is_real_ship_data = true` (and even then the report notes holdout metrics must be inspected).
 *  - Train / holdout split is contiguous in time (no shuffled interleaving leakage).
 */

export interface ManeuverSample {
  t_s: number;
  rudder_deg: number;
  speed_ms: number;
  yaw_rate_deg_s: number;
  heading_deg?: number;
  sway_ms?: number;
}

export type IdSourceKind = 'synthetic_selftest' | 'external_csv' | 'external_json' | 'ship_trial';

export interface NomotoModel {
  K_per_s: number;        // (deg/s)/deg per T convention -> K in (deg/s)/deg: r_dot = (K*delta - r)/T
  T_s: number;            // first-order yaw time constant [s]
  drift_deg_s2: number;   // constant yaw acceleration bias term
  /** Linear sway-yaw cross fit (when sway_ms available): r_dot = a_r*r + a_v*v + b_d*delta + c */
  sway_yaw?: { a_r: number; a_v: number; b_d: number; c: number; count: number } | null;
}

export interface HullIdReport {
  n_samples: number;
  n_train: number;
  n_holdout: number;
  duration_s: number;
  excitation: { rudder_std_deg: number; rudder_range_deg: [number, number]; speed_mean_ms: number; yaw_rate_range_deg_s: [number, number] };
  identifiability_ok: boolean;
  model: NomotoModel;
  train: { yaw_rate_rmse_deg_s: number; yaw_rate_mae_deg_s: number; heading_rmse_deg: number };
  holdout: { yaw_rate_rmse_deg_s: number; yaw_rate_mae_deg_s: number; heading_rmse_deg: number; skill_vs_train_mean_r: number };
  surge_fit: { speed_drift_per_s: number; equilibrium_speed_ms: number } | null;
  provenance: {
    source_kind: IdSourceKind;
    source_name: string;
    is_synthetic: boolean;
    is_real_ship_data: boolean;
    claim_boundary: string;
  };
}

function normCol(s: string): string {
  return s.trim().toLowerCase().replace(/[\s\-]+/g, '_').replace(/\(.*\)/g, '').replace(/_+/g, '_');
}

function toRadIfNeeded(colName: string, val: number, kind: 'angle' | 'rate'): number {
  if (kind === 'angle' && (colName.includes('_rad') || colName === 'delta' || colName === 'rudder_rad')) return val * 180 / Math.PI;
  if (kind === 'rate' && colName.includes('rad')) return val * 180 / Math.PI;
  return val;
}

/** Parse maneuver CSV (comma, semicolon, tab or whitespace separated) with flexible marine header names. */
export function parseCsvManeuver(text: string): ManeuverSample[] {
  const lines = text.split(/\r?\n/).map((l) => l.trim()).filter((l) => l && !l.startsWith('#') && !l.startsWith('//'));
  if (lines.length < 3) throw new Error('CSV maneuver log needs a header and at least 2 data rows');
  const delim = lines[0].includes(',') ? /,+/ : lines[0].includes(';') ? /;+/ : /\s+|\t+/;
  const headers = lines[0].split(delim).map(normCol);
  const find = (names: string[]) => headers.findIndex((h) => names.includes(h));
  const iT = find(['t_s', 'time_s', 'time', 't', 'timestamp_s', 'sec']);
  const iR = find(['rudder_deg', 'delta_deg', 'rudder', 'delta', 'delta_rad', 'rudder_rad', 'rud_deg']);
  const iY = find(['yaw_rate_deg_s', 'r_deg_s', 'yawrate', 'yaw_rate', 'r', 'r_rad_s', 'yaw_rate_rad_s', 'gyro_z']);
  const iU = find(['speed_ms', 'sog_ms', 'u_ms', 'u', 'speed', 'stw_ms', 'log_speed_ms']);
  if (iT < 0 || iR < 0 || iY < 0) throw new Error(`CSV missing required columns t_s/rudder/yaw_rate; got headers: ${headers.join(',')}`);

  const out: ManeuverSample[] = [];
  for (let li = 1; li < lines.length; li++) {
    const cells = lines[li].split(delim);
    if (cells.length < headers.length) continue;
    const num = (idx: number) => idx >= 0 ? Number(cells[idx]) : NaN;
    const t = num(iT), rd = num(iR), yr = num(iY), u = num(iU);
    if (!Number.isFinite(t) || !Number.isFinite(rd) || !Number.isFinite(yr)) continue;
    const iH = find(['heading_deg', 'psi_deg', 'hdg_deg', 'cog_deg', 'heading']);
    const iV = find(['sway_ms', 'v_ms', 'v']);
    const sample: ManeuverSample = {
      t_s: t,
      rudder_deg: toRadIfNeeded(headers[iR], rd, 'angle'),
      yaw_rate_deg_s: toRadIfNeeded(headers[iY], yr, 'rate'),
      speed_ms: Number.isFinite(u) ? u : 0,
    };
    const hd = num(iH);
    if (Number.isFinite(hd)) sample.heading_deg = toRadIfNeeded(headers[iH], hd, 'angle');
    const vv = num(iV);
    if (Number.isFinite(vv)) sample.sway_ms = vv;
    out.push(sample);
  }
  return sortClean(out);
}

/** Parse JSON maneuver records: array of objects or {samples|records|data: [...]}; accepts snake or camel keys. */
export function parseJsonManeuver(text: string): ManeuverSample[] {
  const parsed = JSON.parse(text);
  const arr: any[] = Array.isArray(parsed) ? parsed : (parsed.samples || parsed.records || parsed.data || []);
  if (!Array.isArray(arr)) throw new Error('JSON maneuver payload must be an array or contain samples/records array');
  const out: ManeuverSample[] = [];
  for (const r of arr) {
    if (!r || typeof r !== 'object') continue;
    let t = Number(r.t_s ?? r.time_s ?? r.t ?? r.time ?? NaN);
    if (r.timestamp_ms !== undefined && !Number.isFinite(t)) t = Number(r.timestamp_ms) / 1000;
    let rd = r.rudder_deg ?? r.delta_deg ?? r.rudder ?? r.delta;
    let yr = r.yaw_rate_deg_s ?? r.yaw_rate ?? r.r_deg_s ?? r.yawRateDegS;
    if (rd === undefined && r.rudder_rad !== undefined) rd = Number(r.rudder_rad) * 180 / Math.PI;
    if (rd === undefined && r.delta_rad !== undefined) rd = Number(r.delta_rad) * 180 / Math.PI;
    if (yr === undefined && r.yaw_rate_rad_s !== undefined) yr = Number(r.yaw_rate_rad_s) * 180 / Math.PI;
    const u = Number(r.speed_ms ?? r.sog_ms ?? r.u_ms ?? r.stw_ms ?? r.speed ?? 0);
    if (!Number.isFinite(Number(t)) || !Number.isFinite(Number(rd)) || !Number.isFinite(Number(yr))) continue;
    const s: ManeuverSample = {
      t_s: Number(t), rudder_deg: Number(rd), yaw_rate_deg_s: Number(yr), speed_ms: Number.isFinite(u) ? u : 0,
    };
    const hd = r.heading_deg ?? r.psi_deg ?? r.hdg_deg;
    if (hd !== undefined && Number.isFinite(Number(hd))) s.heading_deg = Number(hd);
    const vv = r.sway_ms ?? r.v_ms;
    if (vv !== undefined && Number.isFinite(Number(vv))) s.sway_ms = Number(vv);
    out.push(s);
  }
  return sortClean(out);
}

function sortClean(arr: ManeuverSample[]): ManeuverSample[] {
  const sorted = [...arr].sort((a, b) => a.t_s - b.t_s);
  const dedup: ManeuverSample[] = [];
  for (const s of sorted) {
    if (!dedup.length || s.t_s - dedup[dedup.length - 1].t_s > 1e-4) dedup.push(s);
  }
  // Rebase t_s to start at 0 for numerical conditioning
  if (dedup.length && dedup[0].t_s !== 0) {
    const t0 = dedup[0].t_s;
    for (const s of dedup) s.t_s = Number((s.t_s - t0).toFixed(4));
  }
  return dedup;
}

/** Gaussian elimination with partial pivoting + tiny ridge on symmetric normal equations. */
export function solveLeastSquares(rows: number[][], ys: number[], ridge = 1e-7): number[] {
  if (!rows.length) throw new Error('solveLeastSquares: empty design matrix');
  const p = rows[0].length;
  const A = Array.from({ length: p }, () => new Array(p + 1).fill(0));
  for (let r = 0; r < rows.length; r++) {
    const x = rows[r], y = ys[r];
    for (let i = 0; i < p; i++) {
      for (let j = 0; j < p; j++) A[i][j] += x[i] * x[j];
      A[i][p] += x[i] * y;
    }
  }
  for (let i = 0; i < p; i++) A[i][i] += ridge;
  for (let col = 0; col < p; col++) {
    let piv = col;
    for (let r = col + 1; r < p; r++) if (Math.abs(A[r][col]) > Math.abs(A[piv][col])) piv = r;
    [A[col], A[piv]] = [A[piv], A[col]];
    if (Math.abs(A[col][col]) < 1e-15) continue;
    for (let r = col + 1; r < p; r++) {
      const f = A[r][col] / A[col][col];
      for (let c = col; c <= p; c++) A[r][c] -= f * A[col][c];
    }
  }
  const x = new Array(p).fill(0);
  for (let i = p - 1; i >= 0; i--) {
    let sum = A[i][p];
    for (let j = i + 1; j < p; j++) sum -= A[i][j] * x[j];
    x[i] = Math.abs(A[i][i]) > 1e-15 ? sum / A[i][i] : 0;
  }
  return x;
}

function stdDev(vals: number[]): number {
  const m = vals.reduce((a, b) => a + b, 0) / Math.max(1, vals.length);
  return Math.sqrt(vals.reduce((a, b) => a + (b - m) * (b - m), 0) / Math.max(1, vals.length));
}

/** Unwrap heading sequence in deg into continuous angles starting from first element. */
export function unwrapHeadingDeg(hdgs: number[]): number[] {
  const out: number[] = [];
  let prev = hdgs[0] ?? 0, acc = prev;
  for (const h of hdgs) {
    let d = ((h - prev + 540) % 360 + 360) % 360 - 180;
    acc += d;
    out.push(acc);
    prev = h;
  }
  return out;
}

/** Simulate Nomoto 1st-order model forward with linearly interpolated rudder and sub-stepping (RK2 midpoint). */
export function simulateNomoto(K: number, T: number, biasDegS2: number, r0DegS: number, deltasDeg: number[], timesS: number[]): { r_deg_s: number[]; psi_deg: number[] } {
  const n = timesS.length;
  const r: number[] = [r0DegS];
  const tSafe = Math.max(0.5, T);
  for (let i = 1; i < n; i++) {
    const dt = Math.max(1e-4, timesS[i] - timesS[i - 1]);
    const nSub = Math.max(1, Math.ceil(dt / 0.05));
    const h = dt / nSub;
    let ri = r[i - 1];
    const deriv = (rr: number, dd: number) => (K * dd - rr) / tSafe + biasDegS2;
    for (let k = 0; k < nSub; k++) {
      const dBeg = deltasDeg[i - 1] + (deltasDeg[i] - deltasDeg[i - 1]) * (k / nSub);
      const dMid = deltasDeg[i - 1] + (deltasDeg[i] - deltasDeg[i - 1]) * ((k + 0.5) / nSub);
      const rMid = ri + 0.5 * h * deriv(ri, dBeg);
      ri += h * deriv(rMid, dMid);
    }
    r.push(ri);
  }
  const psiClean: number[] = [0];
  for (let i = 1; i < n; i++) psiClean.push(psiClean[i - 1] + 0.5 * (r[i] + r[i - 1]) * (timesS[i] - timesS[i - 1]));
  return { r_deg_s: r, psi_deg: psiClean };
}

function metricsOf(actualR: number[], predR: number[], actualPsi: number[], predPsi: number[]) {
  const n = actualR.length || 1;
  const rmseR = Math.sqrt(actualR.reduce((s, v, i) => s + (v - predR[i]) ** 2, 0) / n);
  const maeR = actualR.reduce((s, v, i) => s + Math.abs(v - predR[i]), 0) / n;
  const rmsePsi = Math.sqrt(actualPsi.reduce((s, v, i) => s + (v - predPsi[i]) ** 2, 0) / n);
  return { yaw_rate_rmse_deg_s: Number(rmseR.toFixed(4)), yaw_rate_mae_deg_s: Number(maeR.toFixed(4)), heading_rmse_deg: Number(rmsePsi.toFixed(3)) };
}

export interface IdentifyOptions {
  sourceKind: IdSourceKind;
  sourceName?: string;
  holdoutRatio?: number;
}

export function identifyHullFromManeuver(samples: ManeuverSample[], opts: IdentifyOptions): HullIdReport {
  const clean = sortClean(samples);
  if (clean.length < 30) throw new Error(`Need at least 30 maneuver samples, got ${clean.length}`);
  const n = clean.length;
  const ratio = Math.max(0.15, Math.min(0.45, opts.holdoutRatio ?? 0.3));
  const nTrain = Math.min(n - 15, Math.max(20, Math.floor(n * (1 - ratio))));
  const times = clean.map((s) => s.t_s);
  const deltas = clean.map((s) => s.rudder_deg);
  const rs = clean.map((s) => s.yaw_rate_deg_s);

  // Central-difference yaw acceleration on train interior points
  const rows: number[][] = [], targets: number[] = [];
  const sRows: number[][] = [];
  for (let i = 1; i < nTrain - 1; i++) {
    const dt = times[i + 1] - times[i - 1];
    if (dt <= 1e-4) continue;
    const rdot = (rs[i + 1] - rs[i - 1]) / dt;
    rows.push([-rs[i], deltas[i], 1]); // r_dot = a*(-r) + b*delta + c => 1/T = a, K = b/a
    targets.push(rdot);
    if (clean[i].sway_ms !== undefined) sRows.push([rs[i], clean[i].sway_ms!, deltas[i], 1]);
  }
  const theta = solveLeastSquares(rows, targets, 1e-6);
  const invT = theta[0];
  const stable = invT > 0.01;
  const T = stable ? 1 / invT : Math.max(1, Math.min(300, 1 / Math.max(1e-3, Math.abs(invT))));
  const K = theta[1] / (stable ? invT : 1);
  const bias = theta[2];

  // Surge linear trend fit u_dot = c0 - d*u (central difference)
  const uRows: number[][] = [], uY: number[] = [];
  for (let i = 1; i < nTrain - 1; i++) {
    const dt = times[i + 1] - times[i - 1];
    if (dt > 1e-4) { uRows.push([1, -clean[i].speed_ms]); uY.push((clean[i + 1].speed_ms - clean[i - 1].speed_ms) / dt); }
  }
  const uTheta = uRows.length > 10 ? solveLeastSquares(uRows, uY, 1e-5) : [0, 0];

  const simAll = simulateNomoto(K, T, bias, rs[0], deltas, times);
  // Trapezoidal integration of measured yaw rate as reference heading trajectory
  const measPsi: number[] = [0];
  for (let i = 1; i < n; i++) measPsi.push(measPsi[i - 1] + 0.5 * (rs[i] + rs[i - 1]) * (times[i] - times[i - 1]));

  const idxRange = (a: number, b: number) => Array.from({ length: b - a }, (_, k) => a + k);
  const trIdx = idxRange(0, nTrain), hoIdx = idxRange(nTrain, n);
  const pick = (arr: number[], idx: number[]) => idx.map((i) => arr[i]);
  const trainM = metricsOf(pick(rs, trIdx), pick(simAll.r_deg_s, trIdx), pick(measPsi, trIdx), pick(simAll.psi_deg, trIdx));
  const hoM = metricsOf(pick(rs, hoIdx), pick(simAll.r_deg_s, hoIdx), pick(measPsi, hoIdx), pick(simAll.psi_deg, hoIdx));
  const meanTrainR = trIdx.reduce((s, i) => s + rs[i], 0) / trIdx.length;
  const mseMean = hoIdx.reduce((s, i) => s + (rs[i] - meanTrainR) ** 2, 0) / hoIdx.length;
  const mseMod = hoIdx.reduce((s, i) => s + (rs[i] - simAll.r_deg_s[i]) ** 2, 0) / hoIdx.length;
  const skill = mseMean > 1e-9 ? 1 - mseMod / mseMean : 0;

  const trainDeltas = deltas.slice(0, nTrain);
  const allSpd = clean.map((s) => s.speed_ms);
  const isSynth = opts.sourceKind === 'synthetic_selftest';
  const isReal = opts.sourceKind === 'ship_trial';
  let swayYaw: NomotoModel['sway_yaw'] = null;
  if (sRows.length > 20) {
    const sY: number[] = [];
    let k = 0;
    for (let i = 1; i < nTrain - 1; i++) {
      if (clean[i].sway_ms === undefined) continue;
      const dt = times[i + 1] - times[i - 1];
      if (dt > 1e-4) { sY.push((rs[i + 1] - rs[i - 1]) / dt); k++; }
    }
    if (sY.length === sRows.length) {
      const st = solveLeastSquares(sRows, sY, 1e-6);
      swayYaw = { a_r: st[0], a_v: st[1], b_d: st[2], c: st[3], count: sY.length };
    }
  }

  return {
    n_samples: n, n_train: nTrain, n_holdout: n - nTrain, duration_s: Number((times[n - 1] - times[0]).toFixed(2)),
    excitation: {
      rudder_std_deg: Number(stdDev(trainDeltas).toFixed(3)),
      rudder_range_deg: [Number(Math.min(...trainDeltas).toFixed(2)), Number(Math.max(...trainDeltas).toFixed(2))],
      speed_mean_ms: Number((allSpd.reduce((a, b) => a + b, 0) / n).toFixed(3)),
      yaw_rate_range_deg_s: [Number(Math.min(...rs).toFixed(2)), Number(Math.max(...rs).toFixed(2))],
    },
    identifiability_ok: stdDev(trainDeltas) > 1.5 && nTrain >= 30 && stable,
    model: { K_per_s: Number(K.toFixed(5)), T_s: Number(T.toFixed(4)), drift_deg_s2: Number(bias.toFixed(6)), sway_yaw: swayYaw },
    train: trainM,
    holdout: { ...hoM, skill_vs_train_mean_r: Number(skill.toFixed(4)) },
    surge_fit: uRows.length > 10 ? { speed_drift_per_s: Number(uTheta[0].toFixed(5)), equilibrium_speed_ms: Number((uTheta[1] > 1e-6 ? uTheta[0] / uTheta[1] : 0).toFixed(3)) } : null,
    provenance: {
      source_kind: opts.sourceKind,
      source_name: opts.sourceName ?? '(unnamed)',
      is_synthetic: isSynth,
      is_real_ship_data: isReal,
      claim_boundary: isReal
        ? 'External ship-trial sourced log (sourceKind=ship_trial). Check holdout open-loop RMSE/skill and excitation before use; sea-state/loading conditions of the log bound applicability.'
        : isSynth
          ? 'SYNTHETIC SELF-TEST on model-generated logs — verifies estimator correctness only; NEVER a real-ship hydrodynamic identification.'
          : 'External-format log provided by caller (not verified by this software as real sea-trial vs simulation). Real-vessel acceptance requires sea-trial provenance & metadata.',
    },
  };
}

/** Online Recursive Least Squares Nomoto estimator with forgetting factor (for shipboard adaptive trim). */
export function createRlsNomotoEstimator(opts: { forgetting?: number; initT?: number; initK?: number } = {}) {
  const lambda = Math.max(0.9, Math.min(1.0, opts.forgetting ?? 0.995));
  // theta = [invT, K/T] for r_dot = theta0*(-r) + theta1*delta (+bias folded)
  let theta = [1 / (opts.initT ?? 10), (opts.initK ?? 0.5) / (opts.initT ?? 10)];
  let P = [[100, 0], [0, 100]];
  return {
    /** Feed yaw acceleration estimate rDotDegS2 [deg/s^2], current yaw rate [deg/s] and rudder [deg]. */
    update(rDotDegS2: number, rDegS: number, deltaDeg: number) {
      const x = [-rDegS, deltaDeg];
      const Px = [P[0][0] * x[0] + P[0][1] * x[1], P[1][0] * x[0] + P[1][1] * x[1]];
      const denom = lambda + x[0] * Px[0] + x[1] * Px[1];
      const g0 = Px[0] / denom, g1 = Px[1] / denom;
      const err = rDotDegS2 - (theta[0] * x[0] + theta[1] * x[1]);
      theta = [theta[0] + g0 * err, theta[1] + g1 * err];
      const Pn = [
        [(P[0][0] - g0 * Px[0]) / lambda, (P[0][1] - g0 * Px[1]) / lambda],
        [(P[1][0] - g1 * Px[0]) / lambda, (P[1][1] - g1 * Px[1]) / lambda],
      ];
      P = Pn;
      const invT = Math.max(0.005, theta[0]);
      return { T_s: 1 / invT, K_per_s: theta[1] / invT };
    },
  };
}
