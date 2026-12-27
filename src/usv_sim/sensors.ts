/**
 * Sensor Suite & Fault Injector (Phase 3):
 * Enforces anti-cheat separation: adapters and autopilot only consume SensorObservation,
 * NEVER raw physics ground truth.
 */

import { angleWrapRad, DEG2RAD, nedToWgs84 } from './coords.ts';
import type {
  EnvState,
  FaultConfig,
  FaultType,
  ObservedTarget,
  SensorObservation,
  SimState,
  TargetState,
  Wgs84Coord,
} from './types.ts';

/** Deterministic seeded PRNG (Mulberry32) so tests and batch runs are reproducible */
export class SeededRng {
  private s: number;
  constructor(seed = 42) {
    this.s = seed >>> 0;
  }
  next(): number {
    this.s = (this.s + 0x6d2b79f5) | 0;
    let t = Math.imul(this.s ^ (this.s >>> 15), 1 | this.s);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }
  gaussian(sigma = 1): number {
    const u1 = Math.max(1e-7, this.next());
    const u2 = this.next();
    return sigma * Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
  }
}

export interface ActuatorFaultEffect {
  rudder_jam_rad: number | null;
  rudder_rate_scale: number;
  thrust_scale: number;
}

export function getActiveFaults(faults: FaultConfig[], simTimeS: number): FaultConfig[] {
  return faults.filter((f) => {
    if (!f.enabled) return false;
    if (simTimeS < f.start_time_s) return false;
    if (f.duration_s != null && simTimeS > f.start_time_s + f.duration_s) return false;
    return true;
  });
}

export function extractActuatorFaults(
  activeFaults: FaultConfig[],
  currentRudderRad: number
): ActuatorFaultEffect {
  let rudder_jam_rad: number | null = null;
  let rudder_rate_scale = 1.0;
  let thrust_scale = 1.0;

  for (const f of activeFaults) {
    if (f.type === 'rudder_jam') {
      rudder_jam_rad = f.value ?? currentRudderRad;
    } else if (f.type === 'rudder_slow') {
      rudder_rate_scale = f.value ?? 0.25;
    } else if (f.type === 'thrust_decay') {
      thrust_scale = f.value ?? 0.35;
    }
  }
  return { rudder_jam_rad, rudder_rate_scale, thrust_scale };
}

export interface SensorConfig {
  gnss_hz: number;
  compass_hz: number;
  radar_hz: number;
  packet_drop_rate: number;
  delay_steps: number;
}

export const DEFAULT_SENSOR_CONFIG: SensorConfig = {
  gnss_hz: 10,
  compass_hz: 20,
  radar_hz: 0.5,
  packet_drop_rate: 0.0,
  delay_steps: 4,
};

export class SensorSuite {
  private rng: SeededRng;
  private driftN = 0;
  private driftE = 0;
  private gnssDriftFaultStart: number | null = null;
  private lastObs: SensorObservation | null = null;
  private lastGnssUpdateS = -1;
  private lastCompassUpdateS = -1;
  private lastRadarUpdateS = -1;
  private ringBuffer: Array<{ t: number; north: number; east: number; hdg: number; sog: number; cog: number }> = [];

  constructor(seed = 2026) {
    this.rng = new SeededRng(seed);
  }

  reset(seed = 2026): void {
    this.rng = new SeededRng(seed);
    this.driftN = 0;
    this.driftE = 0;
    this.gnssDriftFaultStart = null;
    this.lastObs = null;
    this.lastGnssUpdateS = -1;
    this.lastCompassUpdateS = -1;
    this.lastRadarUpdateS = -1;
    this.ringBuffer = [];
  }

  observe(
    truth: SimState,
    targets: TargetState[],
    env: EnvState,
    origin: Wgs84Coord,
    faults: FaultConfig[],
    dt_s: number,
    config: SensorConfig = DEFAULT_SENSOR_CONFIG
  ): SensorObservation {
    const active = getActiveFaults(faults, truth.sim_time_s);
    const activeTypes = active.map((f) => f.type) as FaultType[];

    // Push truth into delay ring buffer (configurable pipeline latency)
    this.ringBuffer.push({
      t: truth.sim_time_s,
      north: truth.north_m,
      east: truth.east_m,
      hdg: truth.heading_rad,
      sog: truth.sog_ms,
      cog: truth.cog_rad,
    });
    if (this.ringBuffer.length > 50) {
      this.ringBuffer.shift();
    }
    const delayIdx = Math.max(0, this.ringBuffer.length - Math.max(1, config.delay_steps));
    const delayed = this.ringBuffer[delayIdx] ?? {
      north: truth.north_m,
      east: truth.east_m,
      hdg: truth.heading_rad,
      sog: truth.sog_ms,
      cog: truth.cog_rad,
    };

    // Simulate configurable packet drop (hold last valid obs while keeping active faults updated)
    const dropped =
      this.lastObs !== null &&
      config.packet_drop_rate > 0 &&
      this.rng.next() < config.packet_drop_rate;
    if (dropped && this.lastObs) {
      return {
        ...this.lastObs,
        sim_time_s: truth.sim_time_s,
        active_faults: activeTypes,
      };
    }

    // Track sensor update gates
    const gnssDue = this.lastGnssUpdateS < 0 || truth.sim_time_s - this.lastGnssUpdateS >= 1 / Math.max(0.5, config.gnss_hz) - 1e-6;
    const compassDue = this.lastCompassUpdateS < 0 || truth.sim_time_s - this.lastCompassUpdateS >= 1 / Math.max(1, config.compass_hz) - 1e-6;
    const radarDue = this.lastRadarUpdateS < 0 || truth.sim_time_s - this.lastRadarUpdateS >= 1 / Math.max(0.1, config.radar_hz) - 1e-6;
    if (gnssDue) this.lastGnssUpdateS = truth.sim_time_s;
    if (compassDue) this.lastCompassUpdateS = truth.sim_time_s;
    if (radarDue) this.lastRadarUpdateS = truth.sim_time_s;

    // 1st-order Gauss-Markov drift
    const tau = 30.0;
    const phi = Math.exp(-dt_s / tau);
    this.driftN = phi * this.driftN + this.rng.gaussian(0.08 * Math.sqrt(dt_s));
    this.driftE = phi * this.driftE + this.rng.gaussian(0.08 * Math.sqrt(dt_s));

    const gnssLoss = active.some((f) => f.type === 'gnss_loss');
    const gnssDriftFault = active.find((f) => f.type === 'gnss_drift');
    const gnssSpoofFault = active.find((f) => f.type === 'gnss_spoof');
    const aisSilence = active.find((f) => f.type === 'ais_silence');
    const aisGhost = active.some((f) => f.type === 'ais_ghost');
    const aisMmsiJump = active.some((f) => f.type === 'ais_mmsi_jump');
    const radarFail = active.some((f) => f.type === 'radar_fail');
    const linkLoss = active.some((f) => f.type === 'link_loss');

    let extraN = 0;
    let extraE = 0;
    if (gnssDriftFault) {
      if (this.gnssDriftFaultStart === null) this.gnssDriftFaultStart = truth.sim_time_s;
      const elapsed = truth.sim_time_s - this.gnssDriftFaultStart;
      extraN += elapsed * (gnssDriftFault.value ?? 1.8);
      extraE += elapsed * 0.9;
    } else {
      this.gnssDriftFaultStart = null;
    }

    if (gnssSpoofFault) {
      extraN += gnssSpoofFault.value ?? 95;
      extraE += (gnssSpoofFault.value ?? 95) * 0.6;
    }

    const gnssNoiseN = this.rng.gaussian(0.45);
    const gnssNoiseE = this.rng.gaussian(0.45);
    const holdGnss = !gnssDue && this.lastObs !== null && !gnssLoss && !gnssSpoofFault;
    const gnss_north_m = gnssLoss
      ? (this.lastObs?.gnss_north_m ?? truth.north_m)
      : holdGnss
        ? this.lastObs!.gnss_north_m
        : delayed.north + this.driftN + gnssNoiseN + extraN;
    const gnss_east_m = gnssLoss
      ? (this.lastObs?.gnss_east_m ?? truth.east_m)
      : holdGnss
        ? this.lastObs!.gnss_east_m
        : delayed.east + this.driftE + gnssNoiseE + extraE;

    const wgs = nedToWgs84({ north_m: gnss_north_m, east_m: gnss_east_m }, origin);
    const holdCompass = !compassDue && this.lastObs !== null;
    const compass_heading_rad = holdCompass
      ? this.lastObs!.compass_heading_rad
      : angleWrapRad(delayed.hdg + this.rng.gaussian(0.4 * DEG2RAD));
    const log_stw_ms = Math.max(0, truth.stw_ms + this.rng.gaussian(0.04));
    const depth_m = Math.max(0.5, env.water_depth_m + this.rng.gaussian(0.08));

    // Observed targets (AIS + Radar fusion — honors per-target RCS, sea-state clutter & AIS class)
    const holdRadar = !radarDue && this.lastObs !== null && !radarFail && !aisSilence;
    const ais_tracks: ObservedTarget[] = [];
    for (let i = 0; i < targets.length; i++) {
      const tgt = targets[i];
      const kind = tgt.kind ?? 'small';
      const defaultRcs =
        kind === 'cargo'
          ? 1.0
          : kind === 'workboat'
            ? 0.78
            : kind === 'fishing'
              ? 0.62
              : kind === 'fish_cage'
                ? 0.52
                : kind === 'wooden_fishing'
                  ? 0.34
                  : kind === 'buoy_array'
                    ? 0.30
                    : kind === 'net_marker'
                      ? 0.24
                      : 0.55;
      const rcs = tgt.radar_rcs ?? defaultRcs;
      const rangeM = Math.hypot(tgt.north_m - truth.north_m, tgt.east_m - truth.east_m);
      const seaFactor = Math.max(0.25, 1.0 - env.wave_hs_m * (kind === 'wooden_fishing' || kind === 'buoy_array' || kind === 'net_marker' ? 0.34 : 0.14));
      const rangeFactor = Math.max(0.22, 1.0 - rangeM / 950);
      const scint = 0.85 + 0.3 * Math.sin(truth.sim_time_s * (1.7 + i * 0.63) + i * 2.1);
      const echoStrength = Math.max(0.08, Math.min(1.0, rcs * seaFactor * rangeFactor * scint));
      const clutterSpreadM =
        kind === 'fish_cage'
          ? 14 + env.wave_hs_m * 6.5
          : kind === 'buoy_array'
            ? 7.5 + env.wave_hs_m * 3.5
            : kind === 'wooden_fishing'
              ? 3.2 + env.wave_hs_m * 4.2
              : 1.5 + env.wave_hs_m * 1.4;
      const radarIntermittent =
        (kind === 'wooden_fishing' || kind === 'buoy_array' || kind === 'net_marker') &&
        (env.wave_hs_m >= 0.85 || rcs < 0.38);

      const defaultAisClass =
        kind === 'fish_cage'
          ? 'none'
          : kind === 'buoy_array' || kind === 'net_marker'
            ? 'aton'
            : kind === 'wooden_fishing'
              ? 'B'
              : 'A';
      const aisClass = tgt.ais_class ?? defaultAisClass;
      const hasAisUnit = aisClass !== 'none';
      const aisMsgType: 1 | 18 | 21 | null =
        aisClass === 'A' ? 1 : aisClass === 'B' ? 18 : aisClass === 'aton' ? 21 : null;
      const engagedFishing =
        tgt.engaged_fishing ?? (kind === 'fishing' || kind === 'wooden_fishing');
      const navStatus =
        tgt.nav_status ?? (tgt.behavior === 'anchored' || tgt.speed_ms < 0.15 ? 1 : engagedFishing ? 7 : 0);

      const silenced =
        !hasAisUnit || (!!aisSilence && (!aisSilence.target_id || aisSilence.target_id === tgt.id || i === 0));
      tgt.ais_active = !silenced;

      if (!silenced) {
        ais_tracks.push({
          id: tgt.id,
          mmsi: aisMmsiJump && i === 0 ? tgt.mmsi + 9999 : tgt.mmsi,
          name: tgt.name,
          kind,
          north_m: tgt.north_m + this.rng.gaussian(1.1),
          east_m: tgt.east_m + this.rng.gaussian(1.1),
          heading_rad: angleWrapRad(tgt.heading_rad + this.rng.gaussian(0.8 * DEG2RAD)),
          speed_ms: Math.max(0, tgt.speed_ms + this.rng.gaussian(0.06)),
          source: 'ais',
          mmsi_jumped: aisMmsiJump && i === 0,
          ais_msg_type: aisMsgType,
          ais_nav_status: navStatus,
          radar_rcs: rcs,
          radar_echo_strength: echoStrength,
          radar_clutter_spread_m: clutterSpreadM,
          radar_intermittent: radarIntermittent,
          engaged_fishing: engagedFishing,
        });
      } else if (!radarFail) {
        const prevRadar = holdRadar
          ? this.lastObs?.ais_tracks.find((t) => t.id === tgt.id && t.source === 'radar')
          : undefined;
        // High-sea clutter adds higher positional jitter for weak wooden boats & dense fish cages
        const posSigma = kind === 'fish_cage' ? 4.8 : kind === 'wooden_fishing' ? 3.8 + env.wave_hs_m * 1.4 : 3.2;
        ais_tracks.push(
          prevRadar ?? {
            id: tgt.id,
            mmsi: 0,
            name: hasAisUnit ? `${tgt.name} (雷达回波)` : tgt.name,
            kind,
            north_m: tgt.north_m + this.rng.gaussian(posSigma),
            east_m: tgt.east_m + this.rng.gaussian(posSigma),
            heading_rad: angleWrapRad(tgt.heading_rad + this.rng.gaussian(2.5 * DEG2RAD)),
            speed_ms: Math.max(0, tgt.speed_ms + this.rng.gaussian(0.2)),
            source: 'radar',
            ais_msg_type: null,
            ais_nav_status: navStatus,
            radar_rcs: rcs,
            radar_echo_strength: echoStrength,
            radar_clutter_spread_m: clutterSpreadM,
            radar_intermittent: radarIntermittent,
            engaged_fishing: engagedFishing,
          }
        );
      }
    }

    if (aisGhost) {
      ais_tracks.push({
        id: 'ghost-99',
        mmsi: 999412001,
        name: 'GHOST-AIS-99',
        north_m: truth.north_m + 140,
        east_m: truth.east_m + 65,
        heading_rad: angleWrapRad(truth.heading_rad + Math.PI),
        speed_ms: 4.5,
        source: 'ghost',
        is_ghost: true,
      });
    }

    const obs: SensorObservation = {
      sim_time_s: truth.sim_time_s,
      gnss_valid: !gnssLoss,
      gnss_north_m,
      gnss_east_m,
      gnss_lat_deg: wgs.lat_deg,
      gnss_lon_deg: wgs.lon_deg,
      gnss_sog_ms: gnssLoss
        ? 0
        : holdGnss
          ? this.lastObs!.gnss_sog_ms
          : Math.max(0, delayed.sog + this.rng.gaussian(0.06)),
      gnss_cog_rad: gnssLoss
        ? compass_heading_rad
        : holdGnss
          ? this.lastObs!.gnss_cog_rad
          : angleWrapRad(delayed.cog + this.rng.gaussian(0.8 * DEG2RAD)),
      gnss_hdop: gnssLoss ? 99.9 : gnssDriftFault ? 6.8 : gnssSpoofFault ? 4.2 : 0.9,
      compass_valid: true,
      compass_heading_rad,
      log_stw_ms,
      depth_m,
      rudder_feedback_rad: truth.rudder_actual_rad + this.rng.gaussian(0.15 * DEG2RAD),
      ais_tracks,
      radar_valid: !radarFail,
      link_ok: !linkLoss,
      active_faults: activeTypes,
    };

    this.lastObs = obs;
    return obs;
  }
}
