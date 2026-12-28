/**
 * USV Sim Lab native RK4 (50 Hz) + SensorSuite + fault injection <-> Rust marine-autonomy
 * (10 Hz NDJSON over in-memory WebAssembly bridge) evaluator.
 *
 * Identical physics stepping, observation mapping and pass/fail criteria to
 * `rk4_runner.ts` / `run_lab.ts`, replacing only the TCP socket transport with
 * synchronous WASM calls to `marine_autonomy::lab::handle_message_state`.
 *
 * Anti-cheat: decision layer receives ONLY SensorObservation-derived fields.
 * Ground truth is used solely for metric recording and NED<->WGS84 conversion.
 */
import { cloneTargets, stepTargets } from '../usv_sim/scenarios.ts';
import { createInitialSimState, stepHydrodynamics, DEFAULT_DT_S, DEFAULT_VESSEL_PARAMS } from '../usv_sim/physics.ts';
import { SensorSuite, extractActuatorFaults, getActiveFaults } from '../usv_sim/sensors.ts';
import { nedToWgs84, DEG2RAD, RAD2DEG, computeCpaTcpa, pointInPolygon, distanceToPolygon } from '../usv_sim/coords.ts';
import { fullLabConfig, policyBlockFromGene, type Gene } from './genes.ts';
import { RawPlotGenerator, DEFAULT_PERCEPTION, type PerceptionConfig } from './raw_perception.ts';
import { hullSeparation, obbIntersectsPolygon, type HullBox } from './hull_metrics.ts';
import { cpaHullRequirementM, isConstrainedScenario } from './odd_profile.ts';

/** Active bridge build ID captured from WASM build_info (mixed into trainer geneKey for same-code pairing). */
let ACTIVE_BRIDGE_BUILD_ID = 'unknown';
export function getActiveBridgeBuildId(): string { return ACTIVE_BRIDGE_BUILD_ID; }

export interface WasmExports {
  memory: WebAssembly.Memory;
  in_ptr(): number;
  in_cap(): number;
  out_ptr(): number;
  call_handle(len: number): number;
  reset_server_state(): void;
}

export class WasmBridge {
  readonly exports: WasmExports;
  readonly instance: WebAssembly.Instance;
  private enc = new TextEncoder();
  private dec = new TextDecoder();
  calls = 0;
  readonly buildId: string;

  constructor(mod: WebAssembly.Module) {
    this.instance = new WebAssembly.Instance(mod, {});
    this.exports = this.instance.exports as unknown as WasmExports;
    // Sanity-check ABI exports exist
    if (typeof this.exports.call_handle !== 'function' || typeof this.exports.in_ptr !== 'function') {
      throw new Error('Invalid marine-wasm-bridge exports');
    }
    const info = this.request({ type: 'build_info' });
    this.buildId = String(info?.bridge_build_id ?? 'unknown');
    ACTIVE_BRIDGE_BUILD_ID = this.buildId;
  }

  request(obj: Record<string, unknown>): any {
    const bytes = this.enc.encode(JSON.stringify(obj));
    const ex = this.exports;
    if (bytes.length > ex.in_cap()) throw new Error(`NDJSON request too large: ${bytes.length} > ${ex.in_cap()}`);
    new Uint8Array(ex.memory.buffer, ex.in_ptr(), bytes.length).set(bytes);
    const n = ex.call_handle(bytes.length);
    if (n === 0xffffffff || n > ex.out_ptr()) {
      if (n >= 0x80000000) throw new Error(`WASM call_handle failed for len=${bytes.length}`);
    }
    this.calls++;
    return JSON.parse(this.dec.decode(new Uint8Array(ex.memory.buffer, ex.out_ptr(), n)));
  }

  resetProcess(): void {
    this.exports.reset_server_state();
  }
}

export interface EpisodeOutcome {
  scenario_id: string;
  family: string;
  duration_s: number;
  model: string;
  min_range_m: number;
  min_cpa_pred_m: number;
  max_xte_m: number;
  mean_xte_m: number;
  collisions: number;
  fence_breaches: number;
  rudder_sat_count: number;
  failsafe_triggered: boolean;
  final_wp_reached: boolean;
  final_wp_dist_m: number;
  route_completion: number;
  min_nogo_dist_m: number;
  wp_index_end: number;
  expected_rule: string | null;
  rule_cited: boolean;
  triggered_rules: string[];
  native_pass: boolean;
  safety_pass: boolean;
  strict_all: boolean;
  strict_goal: boolean;
  fail_codes: string[];
  reward: number;
  wall_ms: number;
  sensor_seed: number;
  shield_interventions?: number;
  shield_baseline_steps?: number;
  /** Minimum surface-to-surface OBB hull clearance across all targets over all 50 Hz physics steps. */
  min_hull_gap_m?: number;
  min_hull_signed_clearance_m?: number;
  /** Minimum per-target (achieved hull gap - required graded hull CPA); >=0 means graded CPA passed. */
  cpa_min_margin_m?: number;
  cpa_required_min_m?: number;
  hull_contact_steps?: number;
  fence_breach_steps?: number;
  center_fence_steps?: number;
  /** Count of 50 Hz physics steps where ownship kinematics became NaN/Infinity; any such step forces safety_pass=false. */
  non_finite_steps?: number;
  req_failsafe?: boolean;
  voyage_eligible?: boolean;
  effective_voyage?: boolean;
  effective_mission?: boolean;
  low_speed_frac?: number;
  bridge_build_id?: string;
  trail?: Array<[number, number]>;
  targets_trail?: Array<Array<[number, number]>>;
}

function scenarioVisibilityNm(sc: any): number {
  if (typeof sc.visibility_nm === 'number') return sc.visibility_nm;
  const txt = `${sc.id} ${sc.name} ${sc.description} ${sc.accident_root_cause ?? ''}`;
  if (/fog|浓雾|大雾|雾航/i.test(txt)) return 0.7;
  return 10.0;
}

// Small, capped penalty on Simplex interventions: nudges AH policy away from proposals the shield
// must reject, WITHOUT ever discouraging the shield itself (collision -220 dominates by >7x).
export const SHIELD_INTERVENTION_PENALTY = 4;
export const SHIELD_INTERVENTION_PENALTY_CAP = 30;

export function computeReward(r: any): number {
  let s = 0;
  s -= Math.min(SHIELD_INTERVENTION_PENALTY_CAP, Math.max(0, Number(r.shield_interventions) || 0) * SHIELD_INTERVENTION_PENALTY);
  if (r.collisions > 0) s -= 220 + 25 * Math.min(5, r.collisions - 1);
  if (r.fence_breaches > 0) s -= 140 + Math.min(60, r.fence_breaches * 4);
  if (r.safety_pass) s += 60; else s -= 25;
  if (r.strict_all) s += 40;
  // A4: reward effective mission completion (arrival for pure voyages, failsafe trigger for drills),
  // penalize non-arrival and low-speed creeping so parking early cannot farm safety points.
  if (r.effective_voyage ?? (!r.req_failsafe && r.final_wp_reached)) s += 55;
  else if (r.final_wp_reached) s += 32;
  else if (!r.req_failsafe) s -= 18;
  if (r.req_failsafe && (r.effective_mission ?? (r.safety_pass && r.failsafe_triggered))) s += 45;
  if (!r.req_failsafe) {
    s -= 65 * Math.max(0, Number(r.low_speed_frac ?? 0));
  }
  s += 30 * r.route_completion;
  s -= Math.min(25, r.final_wp_dist_m / 60);
  if (typeof r.cpa_min_margin_m === 'number' && Number.isFinite(r.cpa_min_margin_m)) {
    if (r.cpa_min_margin_m < 0) s -= Math.min(50, -r.cpa_min_margin_m * 1.6);
    else if (r.min_hull_gap_m < 400) s += Math.min(12, r.cpa_min_margin_m * 0.35);
  } else if (r.min_range_m < 900) {
    const minCpa = r.sc_min_cpa_m ?? 30;
    const ratio = r.min_range_m / Math.max(1, minCpa);
    if (ratio < 1) s -= 45 * (1 - ratio);
    else s += Math.min(12, (ratio - 1) * 10);
  }
  const xteLim = r.sc_max_xte_m ?? 150;
  if (r.max_xte_m > xteLim) s -= Math.min(40, 20 * (r.max_xte_m - xteLim) / Math.max(20, xteLim * 0.25));
  else s -= 6 * (r.max_xte_m / xteLim);
  if (r.expected_rule && !r.rule_cited) s -= 35;
  if (r.fail_codes.includes('failsafe')) s -= 50;
  s -= Math.min(8, r.rudder_sat_count * 0.04);
  return Math.round(s * 100) / 100;
}

export interface RunEpisodeOpts {
  captureTrace?: boolean;
  rawConfig?: Record<string, number | string>;
  /** Override policy block (e.g. `{enabled:false}` for pure v6 baseline, or `use_shield:false` for ablation). */
  policyOverride?: Record<string, unknown>;
  /** Optional raw plot perception block (Step 3) passed to Rust TrackManager bridge. */
  perception?: PerceptionConfig;
  /** Optional custom VesselParams partial override (Step 3 cross-hull robustness). */
  vesselParams?: Partial<import('../usv_sim/types.ts').VesselParams>;
  /** Optional per-physics-step diagnostic observer (ground truth stays outside decision layer). */
  onStep?: (info: { i: number; time_s: number; state: any; targets: any[]; lastResp: any }) => void;
  /** Offset added to the deterministic per-scenario sensor seed (for multi-seed OOD evaluation). */
  sensorSeedOffset?: number;
  /** Optional intermediate waypoint capture radius override (default upstream wp_capture_m). */
  voyageWpCaptureM?: number;
}

export function runEpisode(br: WasmBridge, sc: any, gene?: Gene, opts?: RunEpisodeOpts): EpisodeOutcome {
  const t0 = Date.now();
  const dt = DEFAULT_DT_S;
  const ctrlSteps = 5;
  const ctrlDt = dt * ctrlSteps;
  let state = createInitialSimState({
    north_m: sc.ownship_init.north_m,
    east_m: sc.ownship_init.east_m,
    heading_rad: sc.ownship_init.heading_rad,
    speed_ms: sc.ownship_init.speed_ms,
  });
  const targets = cloneTargets(sc);
  const sensorSeed = 2026 + sc.id.length * 17 + (sc.id.charCodeAt(sc.id.length - 1) % 31) + (opts?.sensorSeedOffset ?? 0);
  const sensors = new SensorSuite(sensorSeed);
  const origin = { lat: sc.origin.lat_deg, lon: sc.origin.lon_deg };
  const visibilityNm = scenarioVisibilityNm(sc);

  let minRange = Infinity, minCpaPred = Infinity, maxXte = 0, sumXte = 0, xteN = 0;
  let rudderSat = 0, failsafe = false, minNogoDist = Infinity;
  const ownLengthM = opts?.vesselParams?.length_m ?? DEFAULT_VESSEL_PARAMS.length_m;
  const ownBeamM = opts?.vesselParams?.beam_m ?? DEFAULT_VESSEL_PARAMS.beam_m;
  const ownR = 0.5 * Math.hypot(ownLengthM, ownBeamM);
  const targetR = targets.map((t: any) => 0.5 * Math.hypot(t.length_m || 12, t.beam_m || 4));
  const gapPerTarget = new Array(targets.length).fill(Infinity);
  let minHullGap = Infinity, minHullSigned = Infinity;
  let hullContactSteps = 0, hullFenceSteps = 0, centerFenceSteps = 0;
  let nonFiniteSteps = 0;
  let hullColEvents = 0, hullFenceEvents = 0, prevHullOverlap = false, prevHullFence = false;
  let lowSpdSteps = 0, navSteps = 0, firstArriveS: number | null = null;
  const reqFailsafe = !!sc.pass_criteria.require_failsafe_trigger;
  let shieldInterv = 0, shieldBaseSteps = 0;
  let percTrackSum = 0, percTrackN = 0, percBadFrames = 0;
  const rules = new Set<string>();
  const trail: Array<[number, number]> | undefined = opts?.captureTrace
    ? [[Number(state.north_m.toFixed(1)), Number(state.east_m.toFixed(1))]]
    : undefined;
  const targetsTrail: Array<Array<[number, number]>> | undefined = opts?.captureTrace
    ? targets.map((t: any) => [[Number(t.north_m.toFixed(1)), Number(t.east_m.toFixed(1))]])
    : undefined;

  const fullCfg = fullLabConfig(gene);
  br.request({
    type: 'reset',
    origin: [origin.lat, origin.lon],
    waypoints: sc.waypoints.map((w: any) => {
      const g = nedToWgs84({ north_m: w.north_m, east_m: w.east_m }, sc.origin);
      return [g.lat_deg, g.lon_deg];
    }),
    no_go: sc.no_go_zones.map((p: any) => p.vertices.map((v: any) => {
      const g = nedToWgs84({ north_m: v.north_m, east_m: v.east_m }, sc.origin);
      return [g.lat_deg, g.lon_deg];
    })),
    cruise_speed_ms: sc.target_speed_ms,
    own_length_m: ownLengthM,
    own_beam_m: ownBeamM,
    ...(opts?.voyageWpCaptureM ? { voyage_wp_capture_m: opts.voyageWpCaptureM } : {}),
    config: opts?.rawConfig ? { dt_s: ctrlDt, ...opts.rawConfig } : fullCfg,
    policy: opts?.policyOverride ?? policyBlockFromGene(gene),
    ...(opts?.perception?.enabled !== false && opts?.perception
      ? {
          perception: (() => {
            const ep: PerceptionConfig = { ...DEFAULT_PERCEPTION, ...opts.perception };
            return {
              mode: ep.mode ?? 'raw_plots', gate_m: ep.gate_m, max_age_ms: ep.max_age_ms, vel_window_ms: ep.vel_window_ms,
              ...(ep.confirm_hits !== undefined ? { confirm_hits: ep.confirm_hits } : {}),
              ...(ep.non_ais_coast_ms !== undefined ? { non_ais_coast_ms: ep.non_ais_coast_ms } : {}),
              ...(ep.non_ais_max_sog_ms !== undefined ? { non_ais_max_sog_ms: ep.non_ais_max_sog_ms } : {}),
            };
          })(),
        }
      : {}),
  });
  const usePerc = !!(opts?.perception && opts.perception.enabled !== false);
  const percGen = usePerc ? new RawPlotGenerator(sensorSeed + 7919, { ...DEFAULT_PERCEPTION, ...opts?.perception }, br) : null;

  const segLens: number[] = [];
  let routeLen = 0;
  for (let k = 1; k < sc.waypoints.length; k++) {
    const l = Math.hypot(sc.waypoints[k].north_m - sc.waypoints[k - 1].north_m, sc.waypoints[k].east_m - sc.waypoints[k - 1].east_m);
    segLens.push(l);
    routeLen += l;
  }

  const totalSteps = Math.floor(sc.duration_s / dt);
  let lastResp: any = { rudder_deg: 0, thrust_pct: 50, xte_m: 0 };
  for (let i = 0; i < totalSteps; i++) {
    const obs = sensors.observe(state, targets, sc.env, sc.origin, sc.scheduled_faults, dt);
    if (i % ctrlSteps === 0) {
      const observations = obs.ais_tracks.map((trk: any) => {
        const g = nedToWgs84({ north_m: trk.north_m, east_m: trk.east_m }, sc.origin);
        const hdgDeg = ((trk.heading_rad * RAD2DEG) % 360 + 360) % 360;
        return {
          source: trk.source === 'radar' ? 'radar' : 'ais',
          mmsi: trk.mmsi > 0 ? trk.mmsi : 0,
          lat: g.lat_deg, lon: g.lon_deg,
          sog_ms: trk.speed_ms, cog_deg: hdgDeg, heading_deg: hdgDeg,
          is_fishing: !!trk.engaged_fishing, nav_status: trk.ais_nav_status ?? null,
          confidence: trk.source === 'radar' ? 0.72 : 0.95,
        };
      });
      const stepBody: Record<string, unknown> = {
        type: 'step',
        ts_ms: Math.round(obs.sim_time_s * 1000),
        dt_s: ctrlDt,
        link_ok: obs.link_ok,
        cruise_speed_ms: sc.target_speed_ms,
        visibility_nm: visibilityNm,
        own: {
          lat: obs.gnss_lat_deg, lon: obs.gnss_lon_deg,
          heading_deg: ((obs.compass_heading_rad * RAD2DEG) % 360 + 360) % 360,
          cog_deg: ((obs.gnss_cog_rad * RAD2DEG) % 360 + 360) % 360,
          sog_ms: obs.gnss_valid ? obs.gnss_sog_ms : 0,
          stw_ms: obs.log_stw_ms,
          rudder_deg: obs.rudder_feedback_rad * RAD2DEG,
          gnss_valid: obs.gnss_valid,
        },
        observations,
      };
      if (percGen) {
        const pp = percGen.sample(state, targets, sc, obs, ctrlDt, br);
        if (opts?.perception?.mode === 'nmea') stepBody.io_lines = pp.ioLines;
        else stepBody.raw_plots = pp.rawPlots;
      }
      lastResp = br.request(stepBody);
      if (usePerc && typeof lastResp.perc_tracks === 'number') {
        percTrackSum += lastResp.perc_tracks; percTrackN++;
        percBadFrames = lastResp.perc_sentences_bad ?? 0;
      }
      if (!lastResp.ok) throw new Error(`Rust step error in ${sc.id}: ${JSON.stringify(lastResp)}`);
    }

    const cmd = lastResp.failsafe
      ? { rudder_cmd_rad: 0, thrust_cmd: 0 }
      : { rudder_cmd_rad: lastResp.rudder_deg * DEG2RAD, thrust_cmd: Math.max(0, lastResp.thrust_pct / 100) };
    const active = getActiveFaults(sc.scheduled_faults, state.sim_time_s);
    const actFault = extractActuatorFaults(active, state.rudder_actual_rad);

    if (lastResp.shield_intervention_count) shieldInterv = lastResp.shield_intervention_count;
    if (lastResp.shield_using_baseline) shieldBaseSteps++;
    if (lastResp.limited && String(lastResp.limit_reason).includes('rudder_sat')) rudderSat++;
    if (lastResp.failsafe) failsafe = true;
    if (lastResp.rule) rules.add(lastResp.rule);
    if (i % 10 === 0) {
      const ax = Math.abs(lastResp.xte_m ?? 0);
      if (ax > maxXte) maxXte = ax;
      sumXte += ax; xteN++;
      for (const t of targets) {
        const rng = Math.hypot(t.north_m - state.north_m, t.east_m - state.east_m);
        if (rng < minRange) minRange = rng;
        const cpa = computeCpaTcpa(
          { north_m: state.north_m, east_m: state.east_m }, state.heading_rad, state.sog_ms, state.cog_rad,
          t.id, t.name, { north_m: t.north_m, east_m: t.east_m }, t.heading_rad, t.speed_ms, 120, 55, !!t.engaged_fishing,
        );
        if (cpa.tcpa_s >= 0 && cpa.cpa_m < minCpaPred) minCpaPred = cpa.cpa_m;
      }
      for (const poly of sc.no_go_zones) {
        const pt = { north_m: state.north_m, east_m: state.east_m };
        const d = distanceToPolygon(pt, poly.vertices);
        if (d < minNogoDist) minNogoDist = d;
      }
    }

    // --- Protocol v6 ground-truth metrics at 50 Hz (every physics step, zero contact sampling escape) ---
    const finiteState = Number.isFinite(state.north_m) && Number.isFinite(state.east_m) && Number.isFinite(state.heading_rad) && Number.isFinite(state.sog_ms);
    if (!finiteState) {
      // Fail-closed numerical integrity guard: NaN/Inf geometry comparisons all return false and would otherwise
      // silently count 0 OBB collisions, 0 fence breaches and 999 m CPA margin. Never allow a diverged sim to pass safety.
      nonFiniteSteps++;
    }
    const ownBox: HullBox = { north_m: state.north_m, east_m: state.east_m, heading_rad: state.heading_rad, length_m: ownLengthM, beam_m: ownBeamM };
    let anyOverlapThisStep = false;
    for (let k = 0; k < targets.length; k++) {
      const t = targets[k];
      const ctr = Math.hypot(t.north_m - state.north_m, t.east_m - state.east_m);
      // Circumscribed-circle lower bound on surface gap: gap >= ctr - rA - rB.
      const gapLower = ctr - ownR - targetR[k];
      if (ctr < ownR + targetR[k] + 0.05 || gapLower < gapPerTarget[k]) {
        const sep = hullSeparation(ownBox, { north_m: t.north_m, east_m: t.east_m, heading_rad: t.heading_rad, length_m: t.length_m || 12, beam_m: t.beam_m || 4 });
        if (sep.overlap) anyOverlapThisStep = true;
        if (sep.gap_m < gapPerTarget[k]) gapPerTarget[k] = sep.gap_m;
        if (sep.gap_m < minHullGap) minHullGap = sep.gap_m;
        if (sep.signed_clearance_m < minHullSigned) minHullSigned = sep.signed_clearance_m;
      } else if (ctr >= ownR + targetR[k]) {
        // Circumscribed circles disjoint -> overlap impossible by geometry (skip SAT safely).
        anyOverlapThisStep = anyOverlapThisStep || false;
      }
    }
    if (anyOverlapThisStep) hullContactSteps++;
    if (anyOverlapThisStep && !prevHullOverlap) hullColEvents++;
    prevHullOverlap = anyOverlapThisStep;

    let hullFenceThisStep = false;
    if (sc.no_go_zones.length > 0) {
      const pt = { north_m: state.north_m, east_m: state.east_m };
      for (const poly of sc.no_go_zones) {
        // Polygon bounding check via point distance minus circumscribed radius (conservative).
        if (distanceToPolygon(pt, poly.vertices) <= ownR + 0.5 || pointInPolygon(pt, poly.vertices)) {
          if (obbIntersectsPolygon(ownBox, poly.vertices)) { hullFenceThisStep = true; break; }
        }
        if (pointInPolygon(pt, poly.vertices)) centerFenceSteps++;
      }
      if (hullFenceThisStep) hullFenceSteps++;
      if (hullFenceThisStep && !prevHullFence) hullFenceEvents++;
      prevHullFence = hullFenceThisStep;
    }

    const lastW = sc.waypoints[sc.waypoints.length - 1];
    if (lastW && firstArriveS === null && Math.hypot(lastW.north_m - state.north_m, lastW.east_m - state.east_m) < 55) {
      firstArriveS = state.sim_time_s;
    }
    if (!reqFailsafe && state.sim_time_s > 3 && !lastResp.failsafe && obs.link_ok && firstArriveS === null) {
      navSteps++;
      if (state.sog_ms < 0.45 * sc.target_speed_ms) lowSpdSteps++;
    }
    if (opts?.captureTrace && i % 100 === 0) {
      trail!.push([Number(state.north_m.toFixed(1)), Number(state.east_m.toFixed(1))]);
      for (let ti = 0; ti < targets.length; ti++) {
        targetsTrail![ti].push([Number(targets[ti].north_m.toFixed(1)), Number(targets[ti].east_m.toFixed(1))]);
      }
    }

    state = stepHydrodynamics(state, cmd, sc.model, sc.env, dt, opts?.vesselParams ? ({ ...DEFAULT_VESSEL_PARAMS, ...opts.vesselParams } as any) : undefined, actFault);
    stepTargets(targets, dt, { north_m: state.north_m, east_m: state.east_m });
    if (opts?.onStep) opts.onStep({ i, time_s: state.sim_time_s, state, targets, lastResp });
  }

  if (opts?.captureTrace) {
    trail!.push([Number(state.north_m.toFixed(1)), Number(state.east_m.toFixed(1))]);
    for (let ti = 0; ti < targets.length; ti++) {
      targetsTrail![ti].push([Number(targets[ti].north_m.toFixed(1)), Number(targets[ti].east_m.toFixed(1))]);
    }
  }
  const minR = minRange === Infinity ? 999 : Number(minRange.toFixed(1));
  const minCpa = minCpaPred === Infinity ? minR : Number(minCpaPred.toFixed(1));
  const maxX = Number(maxXte.toFixed(1));
  const meanX = Number((xteN ? sumXte / xteN : 0).toFixed(1));
  const lastWp = sc.waypoints[sc.waypoints.length - 1];
  const finalWpDist = lastWp ? Math.hypot(lastWp.north_m - state.north_m, lastWp.east_m - state.east_m) : 0;
  const finalReached = lastWp ? finalWpDist < 60 : true;

  let bestAlong = 0, bestD2 = Infinity, acc = 0;
  for (let k = 0; k < segLens.length; k++) {
    const a = sc.waypoints[k], b = sc.waypoints[k + 1];
    const dx = b.north_m - a.north_m, dy = b.east_m - a.east_m;
    const l2 = dx * dx + dy * dy || 1;
    const t = Math.max(0, Math.min(1, ((state.north_m - a.north_m) * dx + (state.east_m - a.east_m) * dy) / l2));
    const qx = a.north_m + t * dx, qy = a.east_m + t * dy;
    const d2 = (state.north_m - qx) ** 2 + (state.east_m - qy) ** 2;
    if (d2 < bestD2) { bestD2 = d2; bestAlong = acc + t * segLens[k]; }
    acc += segLens[k];
  }
  const routeCompletion = routeLen > 1 ? Math.max(0, Math.min(1, bestAlong / routeLen)) : 1;

  const collisions = hullColEvents;
  const fenceBreaches = hullFenceEvents;
  const minHullGapOut = nonFiniteSteps > 0 ? 0 : (targets.length === 0 || minHullGap === Infinity ? 999 : Number(minHullGap.toFixed(1)));
  const minHullSignedOut = nonFiniteSteps > 0 ? -1 : (targets.length === 0 || minHullSigned === Infinity ? 999 : Number(minHullSigned.toFixed(2)));
  const constrained = isConstrainedScenario(sc);
  const pc = sc.pass_criteria;
  const cpaReqArr: number[] = targets.map((t: any) => cpaHullRequirementM(t.length_m || 12, pc.min_cpa_m || 20, constrained));
  const cpaMarginArr: number[] = gapPerTarget.map((g: number, k: number) => (g === Infinity ? 999 : g - cpaReqArr[k]));
  const cpaMinMargin = targets.length === 0 ? 999 : Number(Math.min(...cpaMarginArr).toFixed(2));
  const cpaReqMinOut = targets.length === 0 ? 0 : Number(Math.min(...cpaReqArr).toFixed(2));
  const lowSpeedFrac = navSteps > 0 ? lowSpdSteps / navSteps : 0;

  const expectedRule: string | null = pc.expected_rule ?? null;
  const rulesArr = Array.from(rules);
  const ruleCited = expectedRule ? rulesArr.some((r) => r.includes(expectedRule)) : true;
  // A1: hard bottom lines are OBB hull non-overlap and hull non-intrusion into no-go polygons (50 Hz truth).
  const passCollision = (!pc.require_no_collision || hullContactSteps === 0) && nonFiniteSteps === 0;
  const passFence = (!pc.require_no_fence_breach || hullFenceSteps === 0) && nonFiniteSteps === 0;
  const passFailsafe = !pc.require_failsafe_trigger || failsafe;
  // A1: maritime safety CPA line is graded per target length on HULL-TO-HULL clearance (not 18 m center distance).
  const passCpaFull = nonFiniteSteps === 0 && (sc.targets.length === 0 || cpaMinMargin >= 0);
  const passCpaNative = nonFiniteSteps === 0 && (sc.targets.length === 0 || minR >= pc.min_cpa_m * 0.65);
  const nativePass = passCollision && passFence && (maxX <= pc.max_xte_m) && passCpaNative && passFailsafe;
  const safetyPass = passCollision && passFence && passCpaFull && ruleCited && passFailsafe;
  const strictAll = safetyPass && (maxX <= pc.max_xte_m);
  const effectiveVoyage = !reqFailsafe && safetyPass && finalReached;
  const effectiveMission = reqFailsafe ? (safetyPass && failsafe) : effectiveVoyage;
  const failCodes: string[] = [];
  if (nonFiniteSteps > 0) failCodes.push('non_finite_dynamics');
  if (!passCollision) failCodes.push('collision');
  if (!passFence) failCodes.push('fence');
  if (!passCpaFull) failCodes.push('cpa');
  if (maxX > pc.max_xte_m) failCodes.push('xte');
  if (!ruleCited) failCodes.push('rule');
  if (!passFailsafe) failCodes.push('failsafe');
  if (!finalReached) failCodes.push('goal');

  const out: EpisodeOutcome = {
    scenario_id: sc.id,
    family: sc.family ?? sc.category,
    duration_s: sc.duration_s,
    model: sc.model,
    min_range_m: minR,
    min_cpa_pred_m: minCpa,
    max_xte_m: maxX,
    mean_xte_m: meanX,
    collisions,
    fence_breaches: fenceBreaches,
    rudder_sat_count: rudderSat,
    failsafe_triggered: failsafe,
    final_wp_reached: finalReached,
    final_wp_dist_m: Number(finalWpDist.toFixed(1)),
    route_completion: Number(routeCompletion.toFixed(3)),
    min_nogo_dist_m: minNogoDist === Infinity ? 999 : Number(minNogoDist.toFixed(1)),
    wp_index_end: lastResp.wp_index ?? 0,
    expected_rule: expectedRule,
    rule_cited: ruleCited,
    triggered_rules: rulesArr,
    native_pass: nativePass,
    safety_pass: safetyPass,
    strict_all: strictAll,
    strict_goal: strictAll && finalReached,
    fail_codes: failCodes,
    reward: 0,
    wall_ms: Date.now() - t0,
    sensor_seed: sensorSeed,
    shield_interventions: shieldInterv,
    shield_baseline_steps: shieldBaseSteps,
    min_hull_gap_m: minHullGapOut,
    min_hull_signed_clearance_m: minHullSignedOut,
    cpa_min_margin_m: cpaMinMargin,
    cpa_required_min_m: cpaReqMinOut,
    hull_contact_steps: hullContactSteps,
    fence_breach_steps: hullFenceSteps,
    center_fence_steps: centerFenceSteps,
    non_finite_steps: nonFiniteSteps,
    req_failsafe: reqFailsafe,
    voyage_eligible: !reqFailsafe,
    effective_voyage: effectiveVoyage,
    effective_mission: effectiveMission,
    low_speed_frac: Number(lowSpeedFrac.toFixed(4)),
    bridge_build_id: br.buildId,
    ...(usePerc ? { perc_mean_tracks: Number((percTrackSum / Math.max(1, percTrackN)).toFixed(2)), perc_bad_frames: percBadFrames, perception_mode: opts?.perception?.mode ?? 'raw_plots' } as any : {}),
    ...(trail ? { trail } : {}),
    ...(targetsTrail ? { targets_trail: targetsTrail } : {}),
  };
  out.reward = computeReward(Object.assign(Object.create(out), {
    sc_min_cpa_m: pc.min_cpa_m,
    sc_max_xte_m: pc.max_xte_m,
  }));
  return out;
}

/** Compact incremental accumulator for streaming episode summaries (DO slice friendly). */
export interface RunAcc {
  n: number;
  safety_pass: number;
  strict_all: number;
  final_wp_reached: number;
  strict_goal: number;
  native_pass: number;
  collisions_episodes: number;
  fence_episodes: number;
  sum_max_xte: number;
  sum_min_range: number;
  sum_reward: number;
  effective_voyage: number;
  effective_mission: number;
  voyage_eligible: number;
  low_speed_sum: number;
  min_hull_gap_sum: number;
  families: Record<string, { n: number; safety: number; strict: number; goal: number; strict_goal: number; col: number; fence: number }>;
  fail_codes: Record<string, number>;
}

export function emptyAcc(): RunAcc {
  return {
    n: 0, safety_pass: 0, strict_all: 0, final_wp_reached: 0, strict_goal: 0, native_pass: 0,
    collisions_episodes: 0, fence_episodes: 0, sum_max_xte: 0, sum_min_range: 0, sum_reward: 0,
    effective_voyage: 0, effective_mission: 0, voyage_eligible: 0, low_speed_sum: 0, min_hull_gap_sum: 0,
    families: {}, fail_codes: {},
  };
}

export function pushAcc(acc: RunAcc, r: EpisodeOutcome): void {
  acc.n++;
  acc.safety_pass += r.safety_pass ? 1 : 0;
  acc.strict_all += r.strict_all ? 1 : 0;
  acc.final_wp_reached += r.final_wp_reached ? 1 : 0;
  acc.strict_goal += r.strict_goal ? 1 : 0;
  acc.native_pass += r.native_pass ? 1 : 0;
  if (r.collisions > 0) acc.collisions_episodes++;
  if (r.fence_breaches > 0) acc.fence_episodes++;
  acc.sum_max_xte += r.max_xte_m;
  acc.sum_min_range += r.min_range_m;
  acc.sum_reward += r.reward;
  acc.effective_voyage = (acc.effective_voyage ?? 0) + (r.effective_voyage ? 1 : 0);
  acc.effective_mission = (acc.effective_mission ?? 0) + (r.effective_mission ? 1 : 0);
  acc.voyage_eligible = (acc.voyage_eligible ?? 0) + ((r.voyage_eligible ?? !r.req_failsafe) ? 1 : 0);
  acc.low_speed_sum = (acc.low_speed_sum ?? 0) + (r.low_speed_frac ?? 0);
  acc.min_hull_gap_sum = (acc.min_hull_gap_sum ?? 0) + (r.min_hull_gap_m ?? r.min_range_m);
  const f = acc.families[r.family] ?? { n: 0, safety: 0, strict: 0, goal: 0, strict_goal: 0, col: 0, fence: 0 };
  f.n++; f.safety += r.safety_pass ? 1 : 0; f.strict += r.strict_all ? 1 : 0;
  f.goal += r.final_wp_reached ? 1 : 0; f.strict_goal += r.strict_goal ? 1 : 0;
  if (r.collisions > 0) f.col++;
  if (r.fence_breaches > 0) f.fence++;
  acc.families[r.family] = f;
  for (const c of r.fail_codes) acc.fail_codes[c] = (acc.fail_codes[c] ?? 0) + 1;
}

export function accSummary(acc: RunAcc) {
  const n = acc.n || 1;
  // valScore kept bit-identical to v5 / sealed blind_bench summaryFromPer so paired blind stats never mix scales.
  const valScore = 100 * (acc.safety_pass / n) + 50 * (acc.strict_all / n) + 40 * (acc.strict_goal / n) + 15 * (acc.final_wp_reached / n);
  const ev = acc.effective_voyage ?? 0, em = acc.effective_mission ?? 0, ve = acc.voyage_eligible ?? 0;
  const lowSpd = (acc.low_speed_sum ?? 0) / n;
  const v6Score = valScore + 30 * (ev / n) + 10 * (em / n) - 20 * lowSpd;
  return {
    n: acc.n,
    safety_pass: acc.safety_pass,
    strict_all: acc.strict_all,
    final_wp_reached: acc.final_wp_reached,
    strict_goal: acc.strict_goal,
    native_pass: acc.native_pass,
    collisions_episodes: acc.collisions_episodes,
    fence_episodes: acc.fence_episodes,
    effective_voyage: ev,
    effective_mission: em,
    voyage_eligible: ve,
    voyage_completion_rate: ve > 0 ? Number((ev / ve).toFixed(4)) : 0,
    effective_mission_rate: Number((em / n).toFixed(4)),
    mean_low_speed_frac: Number(lowSpd.toFixed(4)),
    mean_min_hull_gap_m: Number(((acc.min_hull_gap_sum ?? acc.sum_min_range) / n).toFixed(1)),
    v6Score: Number(v6Score.toFixed(3)),
    mean_max_xte_m: Number((acc.sum_max_xte / n).toFixed(1)),
    mean_min_range_m: Number((acc.sum_min_range / n).toFixed(1)),
    mean_reward: Number((acc.sum_reward / n).toFixed(2)),
    valScore: Number(valScore.toFixed(3)),
    families: acc.families,
    fail_codes: acc.fail_codes,
  };
}
export type RunSummary = ReturnType<typeof accSummary>;
