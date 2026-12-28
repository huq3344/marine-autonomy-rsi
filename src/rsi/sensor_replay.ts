/**
 * Recorded sensor replay & perception calibration tool (software layer B).
 *
 * Pipeline under test:
 *   recorded radar plots / AIS (raw_plots) OR NMEA0183 / IEC 61162 TTM sentences (io_lines)
 *     -> bridge run_perception -> TrackManager + bridge ARPA track confirmation -> perc_fused tracks
 *
 * Anti-leakage / anti-fabrication contract:
 *  - Only `own`, `raw_plots` (or `io_lines`), `ts_ms`, `dt_s` and perception params are sent to the bridge.
 *    `reference_truth` (target ground-truth trajectories used solely for scoring) is NEVER sent to `step`.
 *  - `provenance.is_real_sensor_recording` is ONLY true when the caller explicitly marks a bundle as
 *    `recorded_radar_ais` sourced from external field recordings. Synthetic fixtures generated for unit
 *    tests are labelled `synthetic_fixture` and never described as real radar/AIS data.
 */

export interface OwnReplayState {
  lat?: number;
  lon?: number;
  north_m?: number;
  east_m?: number;
  heading_deg?: number;
  cog_deg?: number;
  sog_ms?: number;
  stw_ms?: number;
  rudder_deg?: number;
  gnss_valid?: boolean;
}

export interface ReplayFrame {
  ts_ms: number;
  own: OwnReplayState;
  raw_plots?: any[];
  io_lines?: string[];
}

export interface ReferenceTrackSample {
  track_ref: string;
  ts_ms: number;
  north_m?: number;
  east_m?: number;
  lat?: number;
  lon?: number;
  mmsi?: number;
}

export interface SensorLogProvenance {
  source: 'synthetic_fixture' | 'synthetic_generated' | 'recorded_radar_ais';
  is_real_sensor_recording: boolean;
  recorded_from?: string;
  recorded_at?: string;
  note: string;
}

export interface SensorLogBundle {
  format: 'rsi_sensor_log_v1';
  provenance: SensorLogProvenance;
  origin: { lat_deg: number; lon_deg: number };
  mode: 'raw_plots' | 'nmea';
  frames: ReplayFrame[];
  reference_truth?: ReferenceTrackSample[];
}

export interface FusedTrackOut {
  source: 'ais' | 'radar' | string;
  mmsi?: number;
  lat: number;
  lon: number;
  sog_ms: number;
  cog_deg: number;
}

export interface ReplayFrameScore {
  ts_ms: number;
  perc_tracks: number;
  matched: number;
  missed: number;
  unmatched_fused: number;
  sum_sq_err_m: number;
  err_samples: number;
}

export interface ReplayMetrics {
  n_frames: number;
  duration_s: number;
  mode: 'raw_plots' | 'nmea';
  perc_sentences_bad_delta: number;
  n_reference_tracks: number;
  n_ref_samples: number;
  detected_ref_samples: number;
  /** Fraction of (reference track, frame) samples with a matching fused track within match_radius_m. */
  track_continuity_ratio: number | null;
  /** Mean first-confirmation latency across reference tracks that were ever confirmed (s). */
  mean_first_confirm_delay_s: number | null;
  per_track_continuity: Record<string, { continuity: number; confirm_delay_s: number | null }>;
  position_rmse_m: number | null;
  position_mae_m: number | null;
  position_p95_m: number | null;
  /** MMSI equality rate among matched AIS reference samples (1.0 when matched by MMSI or non-AIS ref). */
  ais_mmsi_match_rate: number | null;
  /** Unmatched fused observations (phantom or duplicate tracks) per frame, averaged. */
  mean_unmatched_fused_per_frame: number;
  /** Connected-in-time-space spurious episodes (approx distinct false track blobs). */
  spurious_episode_count: number;
  boundary_note: string;
}

export interface ReplayBridge {
  request(msg: Record<string, unknown>): any;
}

const DEG = Math.PI / 180;
const EARTH_R = 6_371_000;

export function nedToLatLon(origin: { lat_deg: number; lon_deg: number }, northM: number, eastM: number): { lat: number; lon: number } {
  const lat = origin.lat_deg + (northM / EARTH_R) / DEG;
  const lon = origin.lon_deg + (eastM / (EARTH_R * Math.cos(origin.lat_deg * DEG))) / DEG;
  return { lat, lon };
}

export function latLonToNedM(origin: { lat_deg: number; lon_deg: number }, lat: number, lon: number): { north_m: number; east_m: number } {
  const north_m = (lat - origin.lat_deg) * DEG * EARTH_R;
  const east_m = (lon - origin.lon_deg) * DEG * EARTH_R * Math.cos(origin.lat_deg * DEG);
  return { north_m, east_m };
}

export function normDeg(d: number): number { return ((d % 360) + 360) % 360; }

/** Resolve own position (lat/lon or local NED) to WGS84 lat/lon for bridge requests. */
export function resolveOwnLatLon(origin: { lat_deg: number; lon_deg: number }, own: OwnReplayState): { lat: number; lon: number } {
  if (typeof own.lat === 'number' && typeof own.lon === 'number') return { lat: own.lat, lon: own.lon };
  return nedToLatLon(origin, Number(own.north_m ?? 0), Number(own.east_m ?? 0));
}

/**
 * Normalize a raw plot so radar `bearing_deg` is TRUE bearing (bridge radar_observation expects true bearing;
 * `bearing_rel_deg` is relative to ownship bow and only used by vision plots).
 */
export function normalizeRawPlot(plot: any, ownHeadingDeg: number): any {
  const kind = plot.kind ?? 'radar';
  if (kind === 'radar' && plot.bearing_deg === undefined && typeof plot.bearing_rel_deg === 'number') {
    return { ...plot, bearing_deg: normDeg(plot.bearing_rel_deg + ownHeadingDeg) };
  }
  return plot;
}

function refSampleNed(origin: { lat_deg: number; lon_deg: number }, s: ReferenceTrackSample): { north: number; east: number } {
  if (typeof s.lat === 'number' && typeof s.lon === 'number') {
    const n = latLonToNedM(origin, s.lat, s.lon);
    return { north: n.north_m, east: n.east_m };
  }
  return { north: Number(s.north_m ?? 0), east: Number(s.east_m ?? 0) };
}

export interface ReplayRunOptions {
  perception?: Record<string, unknown>;
  policyOverride?: Record<string, unknown>;
  match_radius_m?: number;
  confirm_match_radius_m?: number;
  ref_time_tol_ms?: number;
  /** dt_s passed to bridge step (defaults to median frame interval or 0.1 s). */
  dt_s?: number;
}

/**
 * Replay a SensorLogBundle through a WASM bridge instance (perception + upstream step, policy disabled by default).
 * Each run performs a clean `reset` so bridge TrackManager, pos_hist and SensorFeed are re-initialized.
 */
export function runSensorReplay(
  br: ReplayBridge,
  bundle: SensorLogBundle,
  opts: ReplayRunOptions = {},
): { scores: ReplayFrameScore[]; fusedByFrame: FusedTrackOut[][]; matchedPairs: Array<{ track_ref: string; ts_ms: number; err_m: number; mmsi_ok: boolean | null; fused: FusedTrackOut }>; metrics: ReplayMetrics } {
  const matchR = opts.match_radius_m ?? 120;
  const confirmR = opts.confirm_match_radius_m ?? matchR;
  const refTol = opts.ref_time_tol_ms ?? 150;
  const frames = bundle.frames;
  const dts = frames.slice(1).map((f, i) => (f.ts_ms - frames[i].ts_ms) / 1000).filter((d) => d > 0);
  dts.sort((a, b) => a - b);
  const dtS = opts.dt_s ?? (dts.length ? dts[Math.floor(dts.length / 2)] : 0.1);

  const resetResp = br.request({
    type: 'reset',
    origin: [bundle.origin.lat_deg, bundle.origin.lon_deg],
    waypoints: [[bundle.origin.lat_deg, bundle.origin.lon_deg], [bundle.origin.lat_deg + 0.02, bundle.origin.lon_deg]],
    cruise_speed_ms: 5.0,
    perception: {
      gate_m: 70,
      max_age_ms: 20_000,
      vel_window_ms: 10_000,
      confirm_hits: 3,
      non_ais_coast_ms: 6_500,
      ...(opts.perception ?? {}),
      mode: bundle.mode, // transport mode of the log is authoritative (perception overrides must not flip raw_plots<->nmea)
    },
    policy: { enabled: false, ...(opts.policyOverride ?? {}) },
  });
  if (resetResp && resetResp.ok === false) throw new Error(`replay reset failed: ${JSON.stringify(resetResp)}`);
  const bad0 = Number(frames.length ? br.request({ type: 'noop' })?.perc_sentences_bad ?? 0 : 0) || 0;

  // Bucket reference truth by quantized 1 s / exact timestamps for fast frame lookup
  const refs = bundle.reference_truth ?? [];
  const refByTs = new Map<number, ReferenceTrackSample[]>();
  for (const r of refs) {
    if (!refByTs.has(r.ts_ms)) refByTs.set(r.ts_ms, []);
    refByTs.get(r.ts_ms)!.push(r);
  }
  // Map ref track -> sorted timestamp list for nearest-time lookup
  const refTimesByTrack = new Map<string, number[]>();
  for (const r of refs) {
    if (!refTimesByTrack.has(r.track_ref)) refTimesByTrack.set(r.track_ref, []);
    refTimesByTrack.get(r.track_ref)!.push(r.ts_ms);
  }
  for (const arr of refTimesByTrack.values()) arr.sort((a, b) => a - b);
  const refMap = new Map<string, ReferenceTrackSample>();
  for (const r of refs) refMap.set(`${r.track_ref}|${r.ts_ms}`, r);

  function refsAt(tsMs: number): ReferenceTrackSample[] {
    const direct = refByTs.get(tsMs);
    if (direct && direct.length) return direct;
    // Fall back to per-track nearest timestamp within tolerance
    const out: ReferenceTrackSample[] = [];
    for (const [tr, times] of refTimesByTrack) {
      let lo = 0, hi = times.length - 1;
      while (lo <= hi) {
        const mid = (lo + hi) >> 1;
        if (times[mid] < tsMs) lo = mid + 1; else hi = mid - 1;
      }
      const cand = [times[lo], times[hi]].filter((x) => typeof x === 'number') as number[];
      let bestT: number | null = null;
      for (const c of cand) if (bestT === null || Math.abs(c - tsMs) < Math.abs(bestT - tsMs)) bestT = c;
      if (bestT !== null && Math.abs(bestT - tsMs) <= refTol) {
        const s = refMap.get(`${tr}|${bestT}`);
        if (s) out.push(s);
      }
    }
    return out;
  }

  const scores: ReplayFrameScore[] = [];
  const fusedByFrame: FusedTrackOut[][] = [];
  const matchedFusedIdxByFrame: number[][] = [];
  const matchedPairs: Array<{ track_ref: string; ts_ms: number; err_m: number; mmsi_ok: boolean | null; fused: FusedTrackOut }> = [];
  const matchedByTrack = new Map<string, number>();
  const samplesByTrack = new Map<string, number>();
  const firstConfirmByTrack = new Map<string, number | null>();
  const trackStartTs = new Map<string, number>();
  for (const r of refs) if (!trackStartTs.has(r.track_ref)) trackStartTs.set(r.track_ref, r.ts_ms);

  let sentBad = bad0;
  for (const f of frames) {
    const ownLatLon = resolveOwnLatLon(bundle.origin, f.own);
    const hdg = normDeg(Number(f.own.heading_deg ?? f.own.cog_deg ?? 0));
    const sog = Number(f.own.sog_ms ?? 0);
    const ownMsg = {
      lat: ownLatLon.lat, lon: ownLatLon.lon,
      heading_deg: hdg, cog_deg: normDeg(Number(f.own.cog_deg ?? hdg)),
      sog_ms: sog, stw_ms: Number(f.own.stw_ms ?? sog),
      rudder_deg: Number(f.own.rudder_deg ?? 0),
      gnss_valid: f.own.gnss_valid !== false,
    };
    const body: Record<string, unknown> = {
      type: 'step',
      ts_ms: Math.round(f.ts_ms),
      dt_s: dtS,
      link_ok: true,
      cruise_speed_ms: 5.0,
      visibility_nm: 5.0,
      own: ownMsg,
      observations: [], // no direct truth/AIS observations: perception bridge derives tracks itself
    };
    if (bundle.mode === 'nmea') {
      body.io_lines = f.io_lines ?? [];
    } else {
      body.raw_plots = (f.raw_plots ?? []).map((p) => normalizeRawPlot(p, hdg));
    }
    const resp = br.request(body);
    if (resp && resp.ok === false) throw new Error(`replay step failed: ${JSON.stringify(resp)}`);
    const fused: FusedTrackOut[] = Array.isArray(resp?.perc_fused) ? resp.perc_fused : [];
    fusedByFrame.push(fused);
    if (typeof resp?.perc_sentences_bad === 'number') sentBad = resp.perc_sentences_bad;

    const frameRefs = refsAt(f.ts_ms);
    const refNed = frameRefs.map((r) => refSampleNed(bundle.origin, r));
    const fusedNed = fused.map((t) => latLonToNedM(bundle.origin, t.lat, t.lon));

    // Candidate pairs sorted by distance (greedy global nearest, deterministic tie-break by index)
    const cand: Array<{ ri: number; fi: number; d: number }> = [];
    for (let ri = 0; ri < frameRefs.length; ri++) {
      for (let fi = 0; fi < fused.length; fi++) {
        const d = Math.hypot(refNed[ri].north - fusedNed[fi].north_m, refNed[ri].east - fusedNed[fi].east_m);
        if (d <= matchR) cand.push({ ri, fi, d });
      }
    }
    cand.sort((a, b) => a.d - b.d || a.ri - b.ri || a.fi - b.fi);
    const usedR = new Set<number>(), usedF = new Set<number>();
    const matchedIdxThisFrame: number[] = [];
    let sumSq = 0, nErr = 0;
    for (const c of cand) {
      if (usedR.has(c.ri) || usedF.has(c.fi)) continue;
      usedR.add(c.ri); usedF.add(c.fi);
      matchedIdxThisFrame.push(c.fi);
      const rf = frameRefs[c.ri];
      const ft = fused[c.fi];
      let mOk: boolean | null = null;
      if (rf.mmsi && rf.mmsi > 0) mOk = ft.mmsi === rf.mmsi;
      matchedPairs.push({ track_ref: rf.track_ref, ts_ms: f.ts_ms, err_m: c.d, mmsi_ok: mOk, fused: ft });
      matchedByTrack.set(rf.track_ref, (matchedByTrack.get(rf.track_ref) ?? 0) + 1);
      sumSq += c.d * c.d; nErr++;
      const delay = (f.ts_ms - (trackStartTs.get(rf.track_ref) ?? f.ts_ms)) / 1000;
      if (c.d <= confirmR && !firstConfirmByTrack.has(rf.track_ref)) firstConfirmByTrack.set(rf.track_ref, delay);
    }
    for (const r of frameRefs) samplesByTrack.set(r.track_ref, (samplesByTrack.get(r.track_ref) ?? 0) + 1);

    scores.push({
      ts_ms: f.ts_ms,
      perc_tracks: fused.length,
      matched: usedR.size,
      missed: frameRefs.length - usedR.size,
      unmatched_fused: fused.length - usedF.size,
      sum_sq_err_m: sumSq,
      err_samples: nErr,
    });
    matchedFusedIdxByFrame.push(matchedIdxThisFrame);
  }

  // Cluster unmatched fused observations into distinct spurious track episodes (spatial 120 m + temporal 4 s gap)
  const activeBlobs: Array<{ north: number; east: number; last_ts: number }> = [];
  let spuriousEpisodes = 0;
  for (let i = 0; i < frames.length; i++) {
    const frameRefNed = refsAt(frames[i].ts_ms).map((r) => refSampleNed(bundle.origin, r));
    const matchedSet = new Set<number>(matchedFusedIdxByFrame[i]);
    for (let b = activeBlobs.length - 1; b >= 0; b--) {
      if (frames[i].ts_ms - activeBlobs[b].last_ts > 4_000) activeBlobs.splice(b, 1);
    }
    for (let fi = 0; fi < fusedByFrame[i].length; fi++) {
      if (matchedSet.has(fi)) continue;
      const fn = latLonToNedM(bundle.origin, fusedByFrame[i][fi].lat, fusedByFrame[i][fi].lon);
      // Exclude fused tracks that actually sit right on a reference (mismatch radius edge) within 1.2x matchR
      if (frameRefNed.some((r) => Math.hypot(r.north - fn.north, r.east - fn.east) < matchR * 1.2)) continue;
      let hit = -1;
      for (let b = 0; b < activeBlobs.length; b++) {
        if (frames[i].ts_ms - activeBlobs[b].last_ts <= 4_000 && Math.hypot(activeBlobs[b].north - fn.north, activeBlobs[b].east - fn.east) <= 120) { hit = b; break; }
      }
      if (hit >= 0) { activeBlobs[hit].north = fn.north; activeBlobs[hit].east = fn.east; activeBlobs[hit].last_ts = frames[i].ts_ms; }
      else { activeBlobs.push({ north: fn.north, east: fn.east, last_ts: frames[i].ts_ms }); spuriousEpisodes++; }
    }
  }

  let nRefSamples = 0, nDet = 0, sumSqAll = 0, nErrAll = 0;
  const absErrs = matchedPairs.map((p) => p.err_m).sort((a, b) => a - b);
  for (const sc of scores) { nRefSamples += sc.matched + sc.missed; nDet += sc.matched; sumSqAll += sc.sum_sq_err_m; nErrAll += sc.err_samples; }
  const perTrack: ReplayMetrics['per_track_continuity'] = {};
  const delays: number[] = [];
  for (const [tr, ns] of samplesByTrack) {
    const nd = matchedByTrack.get(tr) ?? 0;
    const d = firstConfirmByTrack.get(tr) ?? null;
    if (d !== null) delays.push(d);
    perTrack[tr] = { continuity: ns > 0 ? Number((nd / ns).toFixed(4)) : 0, confirm_delay_s: d };
  }
  const unmatchedSum = scores.reduce((a, s) => a + s.unmatched_fused, 0);
  const mmsiPairs = matchedPairs.filter((p) => p.mmsi_ok !== null);
  const metrics: ReplayMetrics = {
    n_frames: frames.length,
    duration_s: frames.length > 1 ? (frames[frames.length - 1].ts_ms - frames[0].ts_ms) / 1000 : 0,
    mode: bundle.mode,
    perc_sentences_bad_delta: Math.max(0, sentBad - bad0),
    n_reference_tracks: trackStartTs.size,
    n_ref_samples: nRefSamples,
    detected_ref_samples: nDet,
    track_continuity_ratio: nRefSamples > 0 ? Number((nDet / nRefSamples).toFixed(4)) : null,
    mean_first_confirm_delay_s: delays.length ? Number((delays.reduce((a, b) => a + b, 0) / delays.length).toFixed(3)) : null,
    per_track_continuity: perTrack,
    position_rmse_m: nErrAll > 0 ? Number(Math.sqrt(sumSqAll / nErrAll).toFixed(2)) : null,
    position_mae_m: nErrAll > 0 ? Number((absErrs.reduce((a, b) => a + b, 0) / nErrAll).toFixed(2)) : null,
    position_p95_m: absErrs.length ? Number(absErrs[Math.min(absErrs.length - 1, Math.floor(0.95 * (absErrs.length - 1)))].toFixed(2)) : null,
    ais_mmsi_match_rate: mmsiPairs.length ? Number((mmsiPairs.filter((p) => p.mmsi_ok).length / mmsiPairs.length).toFixed(4)) : null,
    mean_unmatched_fused_per_frame: frames.length ? Number((unmatchedSum / frames.length).toFixed(3)) : 0,
    spurious_episode_count: spuriousEpisodes,
    boundary_note: `Reference truth used only offline for scoring (never sent in bridge step). Metrics describe THIS log (${bundle.provenance.source}, is_real_sensor_recording=${bundle.provenance.is_real_sensor_recording}); generalization requires independent recorded radar/AIS datasets.`,
  };
  return { scores, fusedByFrame, matchedPairs, metrics };
}

/**
 * Grid-search perception calibration on replay logs. Objective balances track continuity, false track rate and RMSE,
 * subject to hard guardrails. Callers should calibrate on train logs and report held-out logs separately.
 */
export interface CalibrationCandidate { gate_m?: number; confirm_hits?: number; non_ais_coast_ms?: number; vel_window_ms?: number }

export function calibratePerceptionOnReplay(
  brFactory: () => ReplayBridge,
  bundles: SensorLogBundle[],
  grid: CalibrationCandidate[],
  opts: ReplayRunOptions & { max_rmse_m?: number; max_unmatched_per_frame?: number; min_continuity?: number } = {},
): {
  best: CalibrationCandidate;
  best_metrics_summary: Record<string, number | null>;
  ranking: Array<{ params: CalibrationCandidate; objective: number; feasible: boolean; per_log: ReplayMetrics['track_continuity_ratio'][]; mean_continuity: number | null; mean_rmse_m: number | null; mean_unmatched_per_frame: number; spurious_episodes: number }>;
  boundary_note: string;
} {
  if (!bundles.length || !grid.length) throw new Error('calibration requires non-empty bundles and grid');
  const maxRmse = opts.max_rmse_m ?? 45;
  const maxUnmatched = opts.max_unmatched_per_frame ?? 2.0;
  const minCont = opts.min_continuity ?? 0;
  const ranking: Array<{ params: CalibrationCandidate; objective: number; feasible: boolean; per_log: ReplayMetrics['track_continuity_ratio'][]; mean_continuity: number | null; mean_rmse_m: number | null; mean_unmatched_per_frame: number; spurious_episodes: number }> = [];

  for (const params of grid) {
    const mets: ReplayMetrics[] = [];
    for (const b of bundles) {
      // Fresh bridge per candidate ensures complete WASM state isolation (TrackManager/SensorFeed/static globals).
      const res = runSensorReplay(brFactory(), b, { ...opts, perception: { ...(opts.perception ?? {}), ...params } });
      mets.push(res.metrics);
    }
    const conts = mets.map((m) => m.track_continuity_ratio ?? 0);
    const rmses = mets.map((m) => m.position_rmse_m ?? maxRmse * 4);
    const meanC = conts.reduce((a, b) => a + b, 0) / conts.length;
    const meanRmse = rmses.reduce((a, b) => a + b, 0) / rmses.length;
    const meanUnm = mets.reduce((a, m) => a + m.mean_unmatched_fused_per_frame, 0) / mets.length;
    const spur = mets.reduce((a, m) => a + m.spurious_episode_count, 0);
    const feasible = meanRmse <= maxRmse && meanUnm <= maxUnmatched && meanC >= minCont;
    const objective = Number((meanC - 0.35 * Math.min(meanUnm, 10) / 10 - 0.25 * Math.min(meanRmse, 100) / 100 - 0.01 * Math.min(spur, 50) + (feasible ? 1 : 0)).toFixed(4));
    ranking.push({
      params,
      objective,
      feasible,
      per_log: mets.map((m) => m.track_continuity_ratio),
      mean_continuity: Number(meanC.toFixed(4)),
      mean_rmse_m: Number(meanRmse.toFixed(2)),
      mean_unmatched_per_frame: Number(meanUnm.toFixed(3)),
      spurious_episodes: spur,
    });
  }
  ranking.sort((a, b) => Number(b.feasible) - Number(a.feasible) || b.objective - a.objective);
  const top = ranking[0];
  return {
    best: top.params,
    best_metrics_summary: { mean_continuity: top.mean_continuity, mean_rmse_m: top.mean_rmse_m, mean_unmatched_per_frame: top.mean_unmatched_per_frame, spurious_episodes: top.spurious_episodes },
    ranking,
    boundary_note: 'Calibration optimum is specific to the supplied replay log(s). Validate chosen parameters on separate held-out recorded radar/AIS logs before field deployment; synthetic-fixture calibration is software pipeline verification only.',
  };
}

/** Build a SensorLogBundle from JSONL lines (or array of objects). Supports:
 *  - `{type:"meta", origin, mode, provenance}` header line
 *  - `{type:"reference", track_ref, ts_ms, ...}` reference truth lines (kept out of frames)
 *  - `{ts_ms, own, raw_plots|io_lines}` replay frames
 *  - NMEA sentence strings (`"$GPRMC..."` / `"$...TTM..."`) or `{ts_ms, sentence}` objects (grouped by ts_ms into nmea frames)
 */
export function parseSensorJsonl(input: string | Array<Record<string, any>>, defaults: { origin: { lat_deg: number; lon_deg: number }; mode: 'raw_plots' | 'nmea' }): SensorLogBundle {
  const items: Array<Record<string, any>> = typeof input === 'string'
    ? input.split(/\r?\n/).map((l) => l.trim()).filter((l) => l && !l.startsWith('#')).map((l) => (l.startsWith('$') || l.startsWith('!') ? ({ sentence: l } as Record<string, any>) : JSON.parse(l)))
    : input;
  let origin = defaults.origin;
  let mode = defaults.mode;
  let provenance: SensorLogProvenance = {
    source: 'synthetic_fixture',
    is_real_sensor_recording: false,
    note: 'Parsed from JSONL via parseSensorJsonl; source kind not explicitly marked as field recording.',
  };
  const frames: ReplayFrame[] = [];
  const refs: ReferenceTrackSample[] = [];
  const nmeaByTs = new Map<number, { own?: OwnReplayState; lines: string[] }>();
  for (const it of items) {
    if (it.type === 'meta') {
      if (it.origin) origin = Array.isArray(it.origin) ? { lat_deg: Number(it.origin[0]), lon_deg: Number(it.origin[1]) } : { lat_deg: Number(it.origin.lat_deg ?? it.origin.lat), lon_deg: Number(it.origin.lon_deg ?? it.origin.lon) };
      if (it.mode === 'raw_plots' || it.mode === 'nmea') mode = it.mode;
      if (it.provenance) {
        provenance = {
          ...provenance,
          ...it.provenance,
          // Only honour is_real_sensor_recording=true when explicitly source='recorded_radar_ais'
          is_real_sensor_recording: it.provenance.source === 'recorded_radar_ais' && it.provenance.is_real_sensor_recording === true,
        };
      }
      continue;
    }
    if (it.type === 'reference') {
      refs.push(it as ReferenceTrackSample);
      continue;
    }
    if (it.sentence && typeof it.sentence === 'string') {
      const ts = Number(it.ts_ms ?? 0);
      mode = 'nmea';
      if (!nmeaByTs.has(ts)) nmeaByTs.set(ts, { lines: [] });
      const slot = nmeaByTs.get(ts)!;
      slot.lines.push(it.sentence);
      if (it.own) slot.own = it.own;
      continue;
    }
    if (typeof it.ts_ms === 'number' && (it.own || it.raw_plots || it.io_lines)) {
      frames.push({
        ts_ms: it.ts_ms,
        own: it.own ?? {},
        ...(it.raw_plots ? { raw_plots: it.raw_plots } : {}),
        ...(it.io_lines ? { io_lines: it.io_lines } : {}),
      });
    }
  }
  for (const [ts, slot] of [...nmeaByTs.entries()].sort((a, b) => a[0] - b[0])) {
    frames.push({ ts_ms: ts, own: slot.own ?? { lat: origin.lat_deg, lon: origin.lon_deg, heading_deg: 0, sog_ms: 0 }, io_lines: slot.lines });
  }
  frames.sort((a, b) => a.ts_ms - b.ts_ms);
  refs.sort((a, b) => a.ts_ms - b.ts_ms);
  return { format: 'rsi_sensor_log_v1', provenance, origin, mode, frames, ...(refs.length ? { reference_truth: refs } : {}) };
}

/** Serialize bundle back to JSONL (meta + reference + frames). */
export function serializeSensorJsonl(b: SensorLogBundle): string {
  const lines: string[] = [JSON.stringify({ type: 'meta', origin: b.origin, mode: b.mode, provenance: b.provenance })];
  for (const r of b.reference_truth ?? []) lines.push(JSON.stringify({ type: 'reference', ...r }));
  for (const f of b.frames) lines.push(JSON.stringify(f));
  return lines.join('\n') + '\n';
}
