/**
 * Raw sensor plot / marine-bus frame generator (sensor simulation layer ONLY).
 *
 * Unlike `SensorSuite.ais_tracks` (which is an already associated per-target list
 * carrying radar target velocity), this module emits *unassociated* physical
 * measurements with realistic imperfections:
 *   - X-band radar polar plots: (true_bearing_deg, range_m, snr_db), RCS & sea-state
 *     dependent SNR, stochastic missed detections (漏报), sea-clutter false alarms
 *     (虚警), land/no-go polygon shadow & large-ship masking (遮挡), finite scan
 *     period + pipeline latency (延迟).
 *   - AIS position reports on class-dependent broadcast intervals with packet drop,
 *     position/speed/course noise, MMSI-jump / silence faults.
 *   - Optional EO/vision detections in clear visibility with bearing + coarse range.
 *   - Optional full NMEA 0183 / NMEA 2000 encoding via Rust WASM bridge encoders
 *     (`encode_ais_vdm`, `encode_ttm`, `encode_nmea_own`, `encode_n2k_own`), which are
 *     then parsed back by Rust `SensorFeed` inside `marine-autonomy` (SIL/HIL chain).
 *
 * Anti-cheat boundary: this class reads simulation truth *only* to synthesize noisy
 * physical sensor signals. The Rust decision layer never receives `targets` truth
 * or `rawPlots` directly — it only receives `TrackManager` fused tracks produced
 * inside the WASM bridge after Rust `radar_observation`/`vision_observation`/
 * `ais_observation`/`SensorFeed` + `TrackManager.update`.
 */
import { RNG } from './scenario_gen.ts';
import { nedToWgs84, RAD2DEG, DEG2RAD } from '../usv_sim/coords.ts';
import type { WasmBridge } from './evaluator.ts';

export interface PerceptionConfig {
  enabled?: boolean;
  /** 'raw_plots' = polar plots to bridge TrackManager; 'nmea' = NMEA0183/N2K strings -> Rust SensorFeed */
  mode?: 'raw_plots' | 'nmea';
  gate_m?: number;
  max_age_ms?: number;
  vel_window_ms?: number;
  /** Bridge ARPA track confirmation hits required for non-AIS tracks (default 3). */
  confirm_hits?: number;
  /** Max coast time in ms for non-AIS tracks since last plot hit (default 6500). */
  non_ais_coast_ms?: number;
  non_ais_max_sog_ms?: number;
  scan_period_s?: number;
  pipeline_delay_s?: number;
  false_per_scan?: number;
  ais_period_s?: number;
  vision_enabled?: boolean;
  /** Emit COLREGs-aware `vision_v2` EO plots (MarineTargetKind appearance, LightColor pattern, day_shape). Default true. */
  vision_v2_enabled?: boolean;
  snr_min_db?: number;
}

export const DEFAULT_PERCEPTION: Required<PerceptionConfig> = {
  enabled: true,
  mode: 'raw_plots',
  gate_m: 85,
  max_age_ms: 16_000,
  vel_window_ms: 10_000,
  scan_period_s: 2.1,
  pipeline_delay_s: 0.35,
  false_per_scan: 0.32,
  ais_period_s: 6.0,
  vision_enabled: true,
  vision_v2_enabled: true,
  snr_min_db: 11.0,
};

/** Protocol v5 training/blind perception: raw radar + COLREGs vision_v2 + AIS plots fused by Rust TrackManager. */
export const TRAIN_PERCEPTION: PerceptionConfig = { ...DEFAULT_PERCEPTION, enabled: true, mode: 'raw_plots', vision_v2_enabled: true };
/**
 * Protocol v6 perception: TrackManager gate 70 m + bridge ARPA confirmation (3 hits for non-AIS, 6.5 s coast cap,
 * pairwise-median velocity & consensus position) — verified USV-30 seed 0 27/27, 5-noise 131/135 (97.0%), 0 OBB collision/fence.
 */
export const V6_PERCEPTION: PerceptionConfig = { ...TRAIN_PERCEPTION, gate_m: 70, max_age_ms: 20_000, vel_window_ms: 10_000, confirm_hits: 3, non_ais_coast_ms: 6_500 };

function normDeg(d: number): number { return ((d % 360) + 360) % 360; }
function wrapRad(r: number): number { return Math.atan2(Math.sin(r), Math.cos(r)); }

function defaultRcs(kind?: string): number {
  switch (kind) {
    case 'cargo': return 1.0;
    case 'workboat': return 0.78;
    case 'fishing': return 0.62;
    case 'fish_cage': return 0.52;
    case 'wooden_fishing': return 0.34;
    case 'buoy_array': return 0.30;
    case 'net_marker': return 0.24;
    default: return 0.55;
  }
}

/** 2D segment intersection test for radar line-of-sight shadowing by land/shoal polygons. */
function segIntersect(ax: number, ay: number, bx: number, by: number, cx: number, cy: number, dx: number, dy: number): boolean {
  const rX = bx - ax, rY = by - ay, sX = dx - cx, sY = dy - cy;
  const den = rX * sY - rY * sX;
  if (Math.abs(den) < 1e-6) return false;
  const t = ((cx - ax) * sY - (cy - ay) * sX) / den;
  const u = ((cx - ax) * rY - (cy - ay) * rX) / den;
  return t > 0.02 && t < 0.98 && u >= 0 && u <= 1;
}

export class RawPlotGenerator {
  readonly cfg: Required<PerceptionConfig>;
  private rng: RNG;
  private nextScanS = 0.2;
  private nextOwnBusS = 0.0;
  private nextVisS = 0.4;
  private nextAisS: number[] = [];
  private ttmNo = 1;
  private falseNo = 60;
  private delayQueue: Array<{ deliverAtS: number; plots: any[] }> = [];
  private br: WasmBridge | null;
  // Dedicated RNG for vision_v2 appearance/lights/shapes so radar & AIS `this.rng` draw sequences never shift.
  private vrng: RNG;
  private vkindCache = new Map<number, string>();

  constructor(seed: number, cfg?: PerceptionConfig, br?: WasmBridge) {
    this.cfg = { ...DEFAULT_PERCEPTION, ...(cfg ?? {}) };
    this.rng = new RNG(seed >>> 0 || 12345);
    this.vrng = new RNG(((seed >>> 0) ^ 0x5A17C0DE) >>> 0 || 54321);
    this.br = br ?? null;
  }

  /** Simulated EO camera hull-appearance recognition (Deliberately != legal fishing status: a fishing-type
   *  hull still looks like a fishing boat while steaming to the fishing grounds). */
  private appearanceKindForTarget(tg: any, i: number): string {
    if (this.vkindCache.has(i)) return this.vkindCache.get(i)!;
    const kind = tg.kind ?? 'small';
    const r = this.vrng.next();
    let base = 'PowerDrivenUnknown';
    if (kind === 'fishing' || kind === 'wooden_fishing') base = r < 0.85 ? 'FishingEngaged' : (r < 0.93 ? 'SmallCraftKayak' : 'PowerDrivenUnknown');
    else if (kind === 'cargo') base = r < 0.90 ? 'CargoOrTanker' : 'PowerDrivenUnknown';
    else if (kind === 'workboat') base = r < 0.65 ? 'PowerDrivenUnknown' : (r < 0.80 ? 'ConstrainedDraftOrRam' : (r < 0.92 ? 'FishingEngaged' : 'UnknownVessel'));
    else if (kind === 'fish_cage' || kind === 'buoy_array' || kind === 'net_marker') base = r < 0.88 ? 'BuoyOrMarker' : 'UnknownVessel';
    else base = r < 0.32 ? 'SmallCraftKayak' : 'PowerDrivenUnknown';
    this.vkindCache.set(i, base);
    return base;
  }

  /** Produce raw plots (and NMEA/N2K bus strings when mode==='nmea') at simulation time t. */
  sample(state: any, targets: any[], sc: any, obs: any, dt: number, bridge?: WasmBridge): { rawPlots: any[]; ioLines: string[] } {
    const cfg = this.cfg;
    const t = Number(state.sim_time_s);
    const origin = sc.origin;
    const hdgCompassDeg = normDeg(obs.compass_heading_rad * RAD2DEG);
    const waveHs = Number(sc.env?.wave_hs_m ?? 0.5);
    const visNm = typeof sc.visibility_nm === 'number' ? sc.visibility_nm : (obs.active_faults?.includes?.('fog') ? 0.7 : 10.0);
    const activeFaults: string[] = Array.isArray(obs.active_faults) ? obs.active_faults : [];
    const rawPlots: any[] = [];
    const ioLines: string[] = [];
    const br = bridge ?? this.br;

    // 1. Ownship navigation bus sentences (NMEA 0183 RMC/HDT + N2K COG&SOG) in NMEA mode
    if (cfg.mode === 'nmea' && br && t >= this.nextOwnBusS - 1e-6) {
      this.nextOwnBusS = t + 0.4;
      const ownLat = Number(obs.gnss_lat_deg ?? 30.0);
      const ownLon = Number(obs.gnss_lon_deg ?? 120.0);
      const rmc = br.request({ type: 'encode_nmea_own', lat: ownLat, lon: ownLon, sog_ms: Number(obs.gnss_sog_ms ?? state.sog_ms ?? 0), cog_deg: normDeg(obs.gnss_cog_rad * RAD2DEG), heading_deg: hdgCompassDeg });
      if (Array.isArray(rmc.lines)) ioLines.push(...rmc.lines);
      const cogSog = br.request({ type: 'encode_n2k_own', cog_deg: normDeg(obs.gnss_cog_rad * RAD2DEG), sog_ms: Number(obs.gnss_sog_ms ?? state.sog_ms ?? 0) });
      if (cogSog.line) ioLines.push(cogSog.line);
    }

    // 2. Radar scan at finite scan rate
    if (t >= this.nextScanS - 1e-6) {
      const prev = this.nextScanS;
      this.nextScanS = t + cfg.scan_period_s * this.rng.range(0.88, 1.12);
      void prev;
      const scanPlots: any[] = [];
      if (!activeFaults.includes('radar_fail')) {
        for (let i = 0; i < targets.length; i++) {
          const tg = targets[i];
          const dN = Number(tg.north_m) - Number(state.north_m);
          const dE = Number(tg.east_m) - Number(state.east_m);
          const rngM = Math.hypot(dN, dE);
          if (rngM > 2400) continue; // X-band horizon / effective range limit
          const trueBrg = normDeg(Math.atan2(dE, dN) * RAD2DEG);
          const relBrg = normDeg(trueBrg - hdgCompassDeg);
          // Landmark / shoal shadowing (only sizable polygons)
          let occluded = false;
          for (const poly of sc.no_go_zones ?? []) {
            const vs = poly.vertices ?? [];
            if (vs.length < 3) continue;
            for (let k = 0; k < vs.length; k++) {
              const a = vs[k], b = vs[(k + 1) % vs.length];
              if (segIntersect(state.north_m, state.east_m, tg.north_m, tg.east_m, a.north_m, a.east_m, b.north_m, b.east_m)) { occluded = true; break; }
            }
            if (occluded) break;
          }
          // Superstructure masking by a closer large vessel on nearly same bearing
          if (!occluded) {
            for (let j = 0; j < targets.length; j++) {
              if (j === i) continue;
              const o = targets[j];
              const rO = Math.hypot(o.north_m - state.north_m, o.east_m - state.east_m);
              if (rO < rngM - 140 && (o.length_m ?? 15) > 25) {
                const bO = normDeg(Math.atan2(o.east_m - state.east_m, o.north_m - state.north_m) * RAD2DEG);
                if (Math.abs(((trueBrg - bO + 540) % 360) - 180) < 3.5 && this.rng.chance(0.7)) { occluded = true; break; }
              }
            }
          }
          // RCS + range fourth-root / wave-clutter radar equation (dB)
          const rcs = Number(tg.radar_rcs ?? defaultRcs(tg.kind));
          const scint = 1.6 * Math.sin(t * (1.5 + i * 0.41) + i);
          const snr = 15.5 + 13.0 * Math.log10(Math.max(0.15, rcs))
            - 9.0 * Math.log10(Math.max(0.08, (rngM / 850) ** 4))
            - waveHs * 2.3 + scint + this.rng.gauss(1.4);
          if (snr < cfg.snr_min_db) continue; // below CFAR threshold -> missed detection
          let pDet = Math.min(0.985, 0.30 + 0.09 * (snr - cfg.snr_min_db));
          const intermittent = (tg.kind === 'wooden_fishing' || tg.kind === 'buoy_array' || tg.kind === 'net_marker') && (waveHs >= 0.85 || rcs < 0.38);
          if (intermittent) pDet *= 0.55;
          if (occluded) pDet *= 0.15;
          if (!this.rng.chance(pDet)) continue; // stochastic 漏报

          const rangeNoisy = Math.max(15, rngM + this.rng.gauss(2.8 + rngM * 0.004));
          const brgNoisy = normDeg(trueBrg + this.rng.gauss(0.45 + waveHs * 0.12));
          const relNoisy = wrapRad((brgNoisy - hdgCompassDeg) * DEG2RAD) * RAD2DEG;
          scanPlots.push({
            kind: 'radar', bearing_deg: brgNoisy, bearing_rel_deg: relNoisy, range_m: Number(rangeNoisy.toFixed(2)),
            snr_db: Number(snr.toFixed(2)), _rel: true,
          });

          if (cfg.mode === 'nmea' && br) {
            // Emit IEC 61162-1 TTM tracked plot sentence encoded by Rust
            const cpaM = 120, tcpaS = 90;
            const enc = br.request({
              type: 'encode_ttm', target_no: 10 + (i % 45), range_m: rangeNoisy, bearing_deg: brgNoisy,
              cpa_m: cpaM, tcpa_s: tcpaS, cog_deg: normDeg(tg.heading_rad * RAD2DEG + this.rng.gauss(4)), sog_ms: Math.max(0, tg.speed_ms + this.rng.gauss(0.25)), name: `P${i}`,
            });
            if (enc.ttm) ioLines.push(enc.ttm);
          }
        }

        // Sea-clutter false alarm plots (虚警): transient, uncorrelated across scans
        const lambda = cfg.false_per_scan * (0.55 + 0.6 * waveHs);
        for (let k = 0; k < 4; k++) {
          if (!this.rng.chance(lambda / 4)) continue;
          const rF = this.rng.range(110, 1350);
          const bF = this.rng.range(0, 360);
          const snrF = this.rng.range(cfg.snr_min_db + 0.2, cfg.snr_min_db + 3.8);
          scanPlots.push({ kind: 'radar', bearing_deg: bF, range_m: rF, snr_db: snrF, _isClutter: true });
          if (cfg.mode === 'nmea' && br) {
            const enc = br.request({
              type: 'encode_ttm', target_no: 90 + ((this.falseNo++) % 9), range_m: rF, bearing_deg: bF,
              cpa_m: 250, tcpa_s: 120, cog_deg: bF, sog_ms: 2.0, name: 'CL',
            });
            if (enc.ttm) ioLines.push(enc.ttm);
          }
        }
      }
      if (cfg.mode === 'raw_plots' && scanPlots.length) {
        this.delayQueue.push({ deliverAtS: t + cfg.pipeline_delay_s, plots: scanPlots });
      }
    }

    // Deliver delayed radar plots whose pipeline latency has elapsed
    if (cfg.mode === 'raw_plots') {
      while (this.delayQueue.length && this.delayQueue[0].deliverAtS <= t + 1e-6) {
        const batch = this.delayQueue.shift()!.plots;
        for (const p of batch) { const { _rel, _isClutter, ...clean } = p; void _rel; void _isClutter; rawPlots.push(clean); }
      }
    }

    // 3. AIS position broadcasts on class-dependent schedule (dropout / silence / MMSI jump)
    for (let i = 0; i < targets.length; i++) {
      const tg = targets[i];
      const kind = tg.kind ?? 'small';
      const aisClass = tg.ais_class ?? (kind === 'fish_cage' ? 'none' : (kind === 'buoy_array' || kind === 'net_marker') ? 'aton' : kind === 'wooden_fishing' ? 'B' : 'A');
      if (aisClass === 'none') continue;
      if (this.nextAisS[i] === undefined) this.nextAisS[i] = 0.6 + i * 0.85 + this.rng.range(0, 2.5);
      if (t < this.nextAisS[i] - 1e-6) continue;
      const period = cfg.ais_period_s * (aisClass === 'A' ? 1.0 : aisClass === 'aton' ? 2.0 : 2.4);
      this.nextAisS[i] = t + period * this.rng.range(0.82, 1.18);
      if (this.rng.chance(0.035)) continue; // RF packet collision / drop
      if (activeFaults.includes('ais_silence') && (i === 0 || !tg.ais_active)) continue;
      const mmsi = (activeFaults.includes('ais_mmsi_jump') && i === 0) ? Number(tg.mmsi || 412345000) + 9999 : Number(tg.mmsi || (412300000 + i));
      const nP = Number(tg.north_m) + this.rng.gauss(3.5);
      const eP = Number(tg.east_m) + this.rng.gauss(3.5);
      const g = nedToWgs84({ north_m: nP, east_m: eP }, origin);
      const sog = Math.max(0, Number(tg.speed_ms) + this.rng.gauss(0.12));
      const cog = normDeg(tg.heading_rad * RAD2DEG + this.rng.gauss(1.5));
      const hdg = normDeg(cog + this.rng.gauss(1.2));
      const isFish = !!(tg.engaged_fishing ?? (kind === 'fishing' || kind === 'wooden_fishing'));
      if (cfg.mode === 'raw_plots') {
        const navStatus = Number(tg.nav_status ?? tg.ais_nav_status ?? (sog < 0.2 ? 1 : isFish ? 7 : 0));
        rawPlots.push({ kind: 'ais', mmsi, lat: g.lat_deg, lon: g.lon_deg, sog_ms: sog, cog_deg: cog, heading_deg: hdg, is_fishing: isFish, nav_status: navStatus, confidence: 0.94 });
      } else if (br) {
        const enc = br.request({ type: 'encode_ais_vdm', mmsi, lat: g.lat_deg, lon: g.lon_deg, sog_ms: sog, cog_deg: cog, heading_deg: hdg, nav_status: tg.nav_status ?? (sog < 0.2 ? 1 : isFish ? 7 : 0) });
        if (enc.vdm) ioLines.push(enc.vdm);
        if (enc.n2k && (i % 2 === 0)) ioLines.push(enc.n2k); // redundant NMEA2000 AIS PGN 129038 channel
      }
    }

    // 4. Electro-optical / vision detections (daylight/clear visibility sector sensor)
    if (cfg.vision_enabled && visNm >= 1.2 && t >= this.nextVisS - 1e-6) {
      this.nextVisS = t + 0.6;
      const maxVisM = Math.min(1900, visNm * 1852 * 0.72);
      for (let ti = 0; ti < targets.length; ti++) {
        const tg = targets[ti];
        const tkind = tg.kind ?? 'small';
        const dN = Number(tg.north_m) - Number(state.north_m);
        const dE = Number(tg.east_m) - Number(state.east_m);
        const rngM = Math.hypot(dN, dE);
        if (rngM > maxVisM || rngM < 20) continue;
        const trueBrg = Math.atan2(dE, dN) * RAD2DEG;
        const relBrg = ((wrapRad((trueBrg - hdgCompassDeg) * DEG2RAD) * RAD2DEG));
        if (Math.abs(relBrg) > 58) continue; // EO camera FOV ±58°
        const pDet = Math.min(0.93, 0.88 - waveHs * 0.06);
        if (!this.rng.chance(pDet)) continue;
        if (cfg.mode === 'raw_plots') {
          // Preserve exact `this.rng` draw order (bearing noise then range noise) for paired CRN compatibility
          const bNoisy = relBrg + this.rng.gauss(0.85);
          const rNoisy = rngM * (1 + this.rng.gauss(0.09));
          if (cfg.vision_v2_enabled !== false) {
            // Appearance (hull look), physical lamp switch state and day shape are SENSORY measurements.
            // Physical lamps are lit according to lamp state (not the legal 'is_fishing' label) and may be missed;
            // the bridge arbitrator combines lights + AIS nav_status + SOG to decide legal fishing status.
            const vkindBase = this.appearanceKindForTarget(tg, ti);
            const vkind = this.vrng.chance(0.06) ? 'UnknownVessel' : vkindBase;
            const lampsFish = Boolean(tg.working_lights_on ?? ((tkind === 'fishing' || tkind === 'wooden_fishing') && tg.engaged_fishing !== false));
            const lowLight = visNm < 3.5; // fog/dusk/night proxy: navigation & working lights become dominant signature
            let lights: Array<{ color: string; bearing_offset_deg: number; confidence: number }> = [];
            let lp = 'none';
            let ds = 'unknown';
            if (lowLight) {
              if (this.vrng.chance(0.86)) {
                if (lampsFish && this.vrng.chance(0.90)) {
                  lp = ti % 2 === 0 ? 'green_over_white' : 'red_over_white';
                  lights = lp === 'green_over_white'
                    ? [{ color: 'Green', bearing_offset_deg: 0, confidence: 0.84 }, { color: 'White', bearing_offset_deg: 0.3, confidence: 0.85 }]
                    : [{ color: 'Red', bearing_offset_deg: 0, confidence: 0.84 }, { color: 'White', bearing_offset_deg: 0.3, confidence: 0.85 }];
                } else {
                  // Ordinary power-driven navigation lights vs stern masthead depending on aspect
                  const hdgT = normDeg(Number(tg.heading_rad ?? (Number(tg.heading_deg ?? tg.cog_deg ?? 0) * DEG2RAD)) * RAD2DEG);
                  const aspect = Math.abs(((trueBrg - hdgT + 540) % 360) - 180);
                  if (aspect > 135 || aspect < 35) {
                    lp = 'single_white';
                    lights = [{ color: 'White', bearing_offset_deg: 0, confidence: 0.8 }];
                  } else {
                    lp = 'sidelights';
                    lights = [
                      { color: 'Red', bearing_offset_deg: -1.1, confidence: 0.8 },
                      { color: 'Green', bearing_offset_deg: 1.1, confidence: 0.8 },
                      { color: 'White', bearing_offset_deg: 0, confidence: 0.78 },
                    ];
                  }
                }
              } else {
                lp = 'none';
              }
            } else {
              // Daytime: day shapes visible (with partial miss rate), electric lights not resolved
              if (lampsFish && this.vrng.chance(0.72)) ds = 'two_cones_apex_together';
              else ds = this.vrng.chance(0.25) ? 'none' : 'unknown';
            }
            rawPlots.push({
              kind: 'vision_v2', bearing_rel_deg: bNoisy, range_m: rNoisy, ipm_range_coarse_m: rNoisy,
              confidence: 0.45, vision_kind: vkind, lights, light_pattern: lp, day_shape: ds,
            });
          } else {
            rawPlots.push({ kind: 'vision', bearing_rel_deg: bNoisy, range_m: rNoisy, confidence: 0.62 });
          }
        } else if (br) {
          // EO detections forwarded into the ship's integrated nav bus as a low-priority MARPA track
          const brgAbs = normDeg(hdgCompassDeg + relBrg);
          const rngV = rngM * (1 + this.rng.gauss(0.09));
          const enc = br.request({ type: 'encode_ttm', target_no: 70 + (Math.round(brgAbs) % 10), range_m: rngV, bearing_deg: brgAbs, cpa_m: 200, tcpa_s: 120, cog_deg: brgAbs, sog_ms: 0, name: 'EO' });
          if (enc.ttm) ioLines.push(enc.ttm);
        }
      }
    }
    return { rawPlots, ioLines };
  }
}
