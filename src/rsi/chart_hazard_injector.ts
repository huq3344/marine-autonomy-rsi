/**
 * Dynamic close-quarters & hazardous situation injector for real-chart voyages.
 *
 * Pure deterministic logic (seeded RNG, no Date.now / Math.random inside physics math).
 * Injects hazards DURING an ongoing voyage (not only at scenario reset) and applies a
 * fail-closed survivability pre-check before spawning any vessel:
 *  - spawn on navigable water (clear of solid land and shoal buffers),
 *  - minimum range and TCPA reaction window (never point-blank "impossible" spawns),
 *  - controlled DCPA/TCPA encounter geometry computed by exact relative motion,
 *  - target straight-line trajectory verified clear of land for the encounter window,
 *  - minimum separation from existing vessels and other newly spawned targets.
 *
 * Sensor grounding notes (matches src/usv_sim/sensors.ts and src/rsi/raw_perception.ts):
 *  - AIS-silent targets require ais_active=false on the pushed target (cloneTargets forces true).
 *  - Radar plots use RCS / wave_hs_m SNR / island occlusion; vision (EO) uses visibility_nm.
 */

import { RNG } from './scenario_gen.ts';
import { minLandClearance, type ChartObstaclePoly } from './chart_source.ts';

const DEG2RAD = Math.PI / 180;
const RAD2DEG = 180 / Math.PI;

export type HazardKind = 'collision' | 'sensor' | 'actuator' | 'compound';

export interface HazardTemplateInfo {
  id: string;
  name: string;
  kind: HazardKind;
  description: string;
}

export const HAZARD_TEMPLATES: HazardTemplateInfo[] = [
  { id: 'crossing_starboard', name: '右舷交叉相遇', kind: 'collision', description: '右前方来船按设定 DCPA/TCPA 横越本船航线前方，形成交叉让路紧迫局面' },
  { id: 'head_on_close', name: '狭水道近距对遇', kind: 'collision', description: '正前方近距对遇船迎面高速接近，考验 COLREGS 右转让路与减速时机' },
  { id: 'port_cross_approach', name: '左舷交叉切入', kind: 'collision', description: '左舷来船快速切入航道，测试本船早让与稳向避免两船同步转向碰撞' },
  { id: 'overtake_bow_cut', name: '追越后抢越船头', kind: 'collision', description: '右后方快速小艇追越并在近距斜切本船船头，考验船艏向快速感知与避险' },
  { id: 'multi_ship_crossing', name: '多船交叉会遇', kind: 'collision', description: '左右前三个扇区同时出现 3 艘交叉船，形成多目标避碰资源分配压力' },
  { id: 'fishing_ais_blackout', name: '渔船群+AIS静默', kind: 'compound', description: '3 艘低 RCS 木质渔船（2 艘无 AIS 设备仅雷达可见、1 艘作业状态 AIS）斜向贴近航道' },
  { id: 'fog_bank_encounter', name: '浓雾团+静默船接近', kind: 'compound', description: '浓雾团袭来使光电/视觉通道失效（能见度降至 0.6–0.8 海里），同时雾中 2 艘低可观测船接近' },
  { id: 'gnss_spoof_hazard', name: 'GNSS欺骗偏移', kind: 'sensor', description: '航行途中突发 GNSS 欺骗偏移（向一侧浅滩方向拉偏估计船位），考验 RAIM 与纯惯导/航迹推算保持' },
  { id: 'actuator_degradation', name: '舵机迟滞/推力衰减', kind: 'actuator', description: '突发舵机响应变慢或推力衰减故障（部分持续叠加短时卡舵），削弱避碰机动能力' },
];

export interface OwnMotion {
  north_m: number;
  east_m: number;
  heading_rad: number;
  sog_ms: number;
}

export interface TrackCandidate {
  north_m: number;
  east_m: number;
  heading_rad: number;
  speed_ms: number;
  tcpaS: number;
  dcpaM: number;
  spawnLandClearM: number;
  trackMinLandClearM: number;
}

export interface SurvivabilityOpts {
  brgMinDeg: number;
  brgMaxDeg: number;
  tcpaMinS: number;
  tcpaMaxS: number;
  dcpaMinM: number;
  dcpaMaxM: number;
  speedMinMs: number;
  speedMaxMs: number;
  rangeMinM?: number;
  rangeMaxM?: number;
}

export interface HazardEventSummary {
  id: string;
  template_id: string;
  name: string;
  kind: HazardKind;
  started_sim_s: number;
  end_sim_s: number;
  target_count: number;
  manual: boolean;
  first_tcpa_s?: number;
  first_dcpa_m?: number;
  min_spawn_clear_m?: number;
  note?: string;
}

interface ActiveEvent {
  summary: HazardEventSummary;
  targetIds: string[];
  expiresTargetAtSimS: number;
  faults: Array<{ type: string; value?: number; label: string; start_time_s: number; duration_s: number }>;
  visibility?: { targetVisNm: number; startSimS: number; endSimS: number; fadeInS: number; fadeOutS: number; baseVisNm: number };
}

interface DynamicFault {
  id: string;
  type: string;
  label: string;
  enabled: boolean;
  value?: number;
  start_time_s: number;
  duration_s: number;
}

function wrapRad(r: number): number {
  let x = r % (2 * Math.PI);
  if (x < 0) x += 2 * Math.PI;
  return x;
}

export function predictCpa(
  pOwn: { north_m: number; east_m: number },
  vOwn: { north_m: number; east_m: number },
  pTgt: { north_m: number; east_m: number },
  vTgt: { north_m: number; east_m: number },
  horizonS = 900,
): { tcpaS: number; dcpaM: number } {
  const dN = pTgt.north_m - pOwn.north_m, dE = pTgt.east_m - pOwn.east_m;
  const vN = vTgt.north_m - vOwn.north_m, vE = vTgt.east_m - vOwn.east_m;
  const vv = vN * vN + vE * vE;
  const tRaw = vv > 1e-6 ? -(dN * vN + dE * vE) / vv : 0;
  const tcpaS = Math.max(0, Math.min(horizonS, tRaw));
  const sN = dN + vN * tcpaS, sE = dE + vE * tcpaS;
  return { tcpaS, dcpaM: Math.hypot(sN, sE) };
}

let fallbackMmsiCounter = 413700000;

export function makeInjectedTarget(opts: {
  id: string;
  name: string;
  kind: string;
  north_m: number;
  east_m: number;
  heading_rad: number;
  speed_ms: number;
  length_m: number;
  beam_m: number;
  ais_active: boolean;
  noAisUnit?: boolean;
  mmsi?: number;
  nav_status?: number;
  engaged_fishing?: boolean;
  radar_rcs: number;
  safety_radius_m?: number;
}): any {
  const hdgDeg = ((opts.heading_rad * RAD2DEG) % 360 + 360) % 360;
  return {
    id: opts.id,
    name: opts.name,
    kind: opts.kind,
    behavior: 'constant',
    north_m: Number(opts.north_m.toFixed(2)),
    east_m: Number(opts.east_m.toFixed(2)),
    heading_rad: opts.heading_rad,
    heading_deg: Number(hdgDeg.toFixed(2)),
    cog_deg: Number(hdgDeg.toFixed(2)),
    speed_ms: opts.speed_ms,
    waypoints: [],
    wp_index: 0,
    safety_radius_m: opts.safety_radius_m ?? Math.max(14, Math.round(opts.length_m * 0.65)),
    length_m: opts.length_m,
    beam_m: opts.beam_m,
    ais_active: opts.noAisUnit ? false : opts.ais_active,
    ais_class: opts.noAisUnit ? 'none' : (opts.kind === 'wooden_fishing' ? 'B' : 'A'),
    mmsi: opts.mmsi ?? (fallbackMmsiCounter += 37),
    nav_status: opts.nav_status ?? 0,
    engaged_fishing: !!opts.engaged_fishing,
    radar_rcs: opts.radar_rcs,
    radar_echo_strength: 0.8,
    radar_clutter_spread_m: 3,
    radar_intermittent: false,
    working_lights_on: true,
    injected_dynamic: true,
    trail: [{ north_m: Number(opts.north_m.toFixed(2)), east_m: Number(opts.east_m.toFixed(2)) }],
  };
}

/**
 * Find a target initial position/heading/speed that lands inside the requested
 * TCPA & DCPA windows and passes all land-clearance / range / separation checks.
 * Returns null if no survivable geometry exists (caller must NOT force-spawn).
 */
export function solveSurvivableTrack(
  rng: RNG,
  own: OwnMotion,
  opts: SurvivabilityOpts,
  solidPolys: ChartObstaclePoly[],
  allPolys: ChartObstaclePoly[],
  otherTargets: Array<{ north_m: number; east_m: number }>,
  reservedSpots: Array<{ north_m: number; east_m: number }> = [],
): TrackCandidate | null {
  const vOwnSpeed = Math.max(0.8, own.sog_ms || 3.2);
  const vOwn = { north_m: Math.cos(own.heading_rad) * vOwnSpeed, east_m: Math.sin(own.heading_rad) * vOwnSpeed };
  const rMin = opts.rangeMinM ?? 620, rMax = opts.rangeMaxM ?? 1320;
  let best: (TrackCandidate & { score: number }) | null = null;

  for (let attempt = 0; attempt < 70; attempt++) {
    const brg = own.heading_rad + rng.range(opts.brgMinDeg, opts.brgMaxDeg) * DEG2RAD;
    const R = rng.range(rMin, rMax);
    if (R < 380) continue;
    const px = own.north_m + Math.cos(brg) * R, py = own.east_m + Math.sin(brg) * R;
    const p = { north_m: px, east_m: py };

    // Spawn water & separation pre-check
    const spawnSolidClear = minLandClearance(p, solidPolys, true);
    const spawnAllClear = minLandClearance(p, allPolys, false);
    if (spawnSolidClear < 75 || spawnAllClear < 52) continue;
    let overlap = false;
    for (const t of otherTargets) {
      if (Math.hypot(t.north_m - px, t.east_m - py) < 165) { overlap = true; break; }
    }
    if (overlap) continue;
    for (const rp of reservedSpots) {
      if (Math.hypot(rp.north_m - px, rp.east_m - py) < 150) { overlap = true; break; }
    }
    if (overlap) continue;

    const spd = rng.range(opts.speedMinMs, opts.speedMaxMs);
    const backBrg = Math.atan2(own.east_m - px, own.north_m - py);
    // Sweep target heading around bearing back to ownship to hit exact (TCPA, DCPA) window
    const steps = 56;
    for (let k = 0; k <= steps; k++) {
      const psi = wrapRad(backBrg + (-88 + (176 * k) / steps) * DEG2RAD);
      const vT = { north_m: Math.cos(psi) * spd, east_m: Math.sin(psi) * spd };
      const dN = px - own.north_m, dE = py - own.east_m;
      const relN = vT.north_m - vOwn.north_m, relE = vT.east_m - vOwn.east_m;
      const vv = relN * relN + relE * relE;
      if (vv < 0.05) continue;
      const tExact = -(dN * relN + dE * relE) / vv;
      if (tExact < opts.tcpaMinS || tExact > opts.tcpaMaxS) continue;
      const sN = dN + relN * tExact, sE = dE + relE * tExact;
      const dcpa = Math.hypot(sN, sE);
      if (dcpa < opts.dcpaMinM || dcpa > opts.dcpaMaxM) continue;
      if (dcpa < 28) continue; // hull-to-hull hard floor even before bridge action

      // Verify target straight track stays in navigable water through the encounter window
      const horizon = Math.min(320, tExact + 35);
      let trackMinSolid = Infinity, trackMinAll = Infinity, trackOk = true;
      for (let t = 0; t <= horizon; t += 20) {
        const tp = { north_m: px + vT.north_m * t, east_m: py + vT.east_m * t };
        const cs = minLandClearance(tp, solidPolys, true);
        const ca = minLandClearance(tp, allPolys, false);
        trackMinSolid = Math.min(trackMinSolid, cs);
        trackMinAll = Math.min(trackMinAll, ca);
        if (cs < 50 || ca < 34) { trackOk = false; break; }
      }
      if (!trackOk) continue;

      // Verify closest-approach area has safe water around predicted ownship position (avoidable corridor exists)
      const ownAtCpa = { north_m: own.north_m + vOwn.north_m * tExact, east_m: own.east_m + vOwn.east_m * tExact };
      const cpaClear = minLandClearance(ownAtCpa, solidPolys, true);
      if (cpaClear < 65) continue;

      const midDcpa = (opts.dcpaMinM + opts.dcpaMaxM) * 0.5;
      const score = Math.min(trackMinSolid, 220) + cpaClear * 0.5 - Math.abs(dcpa - midDcpa) * 0.6;
      const cand: TrackCandidate & { score: number } = {
        north_m: px, east_m: py, heading_rad: psi, speed_ms: spd,
        tcpaS: tExact, dcpaM: dcpa, spawnLandClearM: spawnSolidClear, trackMinLandClearM: trackMinSolid,
        score,
      };
      if (!best || score > best.score) best = cand;
    }
    if (best && attempt >= 12) break; // good solution found, avoid over-sampling
  }
  if (!best) return null;
  const { score: _sc, ...cand } = best;
  void _sc;
  return cand;
}

export interface TriggerResult {
  ok: boolean;
  reason?: string;
  event?: HazardEventSummary;
  targetsToAdd: any[];
}

export class ChartHazardEngine {
  private rng: RNG;
  private seq = 0;
  private events: ActiveEvent[] = [];
  private ownedTargetMeta = new Map<string, { expiresAtSimS: number }>();
  private nextAutoSimS: number;
  private injectedTotal = 0;
  private rejectedTotal = 0;
  private lastRejectReason = '';
  private history: HazardEventSummary[] = [];
  private intensity: number;

  constructor(seed: number, intensity = 0.55) {
    this.rng = new RNG(seed);
    this.intensity = Math.max(0.05, Math.min(1, intensity));
    this.nextAutoSimS = this.rng.range(18, 38); // first random hazard arrives soon after voyage start
  }

  setIntensity(v: number): void {
    this.intensity = Math.max(0.05, Math.min(1, v));
  }

  getIntensity(): number {
    return this.intensity;
  }

  private pickAutoTemplate(): string {
    const pool = [
      'crossing_starboard', 'head_on_close', 'fishing_ais_blackout', 'port_cross_approach',
      'fog_bank_encounter', 'overtake_bow_cut', 'gnss_spoof_hazard', 'actuator_degradation', 'multi_ship_crossing',
    ];
    if (this.intensity >= 0.7) pool.push('multi_ship_crossing', 'head_on_close', 'crossing_starboard');
    return pool[this.rng.int(0, pool.length - 1)];
  }

  activeFaults(simTimeS: number): DynamicFault[] {
    const out: DynamicFault[] = [];
    for (const ev of this.events) {
      for (let i = 0; i < ev.faults.length; i++) {
        const f = ev.faults[i];
        if (simTimeS >= f.start_time_s && simTimeS < f.start_time_s + f.duration_s) {
          out.push({
            id: `${ev.summary.id}-f${i}`, type: f.type, label: f.label, enabled: true,
            value: f.value, start_time_s: f.start_time_s, duration_s: f.duration_s,
          });
        }
      }
    }
    return out;
  }

  visibilityNm(baseVisNm: number, simTimeS: number): number {
    let vis = baseVisNm;
    for (const ev of this.events) {
      const v = ev.visibility;
      if (!v) continue;
      if (simTimeS < v.startSimS || simTimeS > v.endSimS) continue;
      let factor = 1;
      if (simTimeS < v.startSimS + v.fadeInS) factor = (simTimeS - v.startSimS) / Math.max(1, v.fadeInS);
      else if (simTimeS > v.endSimS - v.fadeOutS) factor = (v.endSimS - simTimeS) / Math.max(1, v.fadeOutS);
      factor = Math.max(0, Math.min(1, factor));
      const cur = baseVisNm + (v.targetVisNm - baseVisNm) * factor;
      vis = Math.min(vis, cur);
    }
    return Number(vis.toFixed(2));
  }

  /** Remove expired engine events and report owned target IDs that should be pruned from sim.targets. */
  pruneExpired(simTimeS: number, ownPos: { north_m: number; east_m: number }, simTargets: Array<{ id: string; north_m: number; east_m: number }>): string[] {
    this.events = this.events.filter((ev) => ev.summary.end_sim_s > simTimeS);
    const removeIds: string[] = [];
    const liveById = new Map(simTargets.map((t) => [t.id, t]));
    for (const [id, meta] of this.ownedTargetMeta) {
      const t = liveById.get(id);
      const farAway = t && Math.hypot(t.north_m - ownPos.north_m, t.east_m - ownPos.east_m) > 2100;
      if (!t || simTimeS >= meta.expiresAtSimS || farAway) {
        removeIds.push(id);
        this.ownedTargetMeta.delete(id);
      }
    }
    return removeIds;
  }

  stats(simTimeS: number, enabled: boolean) {
    return {
      enabled,
      intensity: Number(this.intensity.toFixed(2)),
      injected_total: this.injectedTotal,
      rejected_total: this.rejectedTotal,
      last_reject_reason: this.lastRejectReason,
      next_auto_in_s: Number(Math.max(0, this.nextAutoSimS - simTimeS).toFixed(0)),
      active_events: this.events.map((e) => ({ ...e.summary })),
      recent_events: this.history.slice(0, 10),
      templates: HAZARD_TEMPLATES,
    };
  }

  updateAuto(
    simTimeS: number,
    own: OwnMotion,
    targets: any[],
    solidPolys: ChartObstaclePoly[],
    allPolys: ChartObstaclePoly[],
    enabled: boolean,
  ): TriggerResult[] {
    const out: TriggerResult[] = [];
    this.pruneExpired(simTimeS, own, targets);
    if (!enabled || simTimeS < this.nextAutoSimS) return out;

    // Schedule next random trigger time regardless of whether this trigger is admitted
    const meanInterval = 145 - this.intensity * 95; // ~50s at 1.0, ~93s at 0.55, ~126s at 0.2
    this.nextAutoSimS = simTimeS + meanInterval * this.rng.range(0.7, 1.25);

    // Avoid over-saturating the vessel with simultaneous collision crises
    const collisionActive = this.events.filter((e) => e.summary.kind === 'collision' || e.summary.kind === 'compound').length;
    const maxCollisionActive = this.intensity >= 0.75 ? 2 : 1;
    if (collisionActive >= maxCollisionActive || this.events.length >= 3 || this.ownedTargetMeta.size > 14) {
      return out; // skip this slot; next slot re-sampled above
    }

    const tpl = this.pickAutoTemplate();
    // At higher intensity allow slightly tighter TCPA / DCPA windows (still bounded below by survivability floors)
    const tight = (this.intensity - 0.55) * 45; // ~ -24m / -12s at high intensity
    out.push(this.trigger(tpl, simTimeS, own, targets, solidPolys, allPolys, false, tight));
    return out;
  }

  trigger(
    templateId: string,
    simTimeS: number,
    own: OwnMotion,
    targets: any[],
    solidPolys: ChartObstaclePoly[],
    allPolys: ChartObstaclePoly[],
    manual = true,
    tcpaShiftS = 0,
  ): TriggerResult {
    const meta = HAZARD_TEMPLATES.find((t) => t.id === templateId);
    if (!meta) return { ok: false, reason: `未知危险模板 ${templateId}`, targetsToAdd: [] };

    const s = this.seq++;
    const batchId = `hz-${Math.round(simTimeS)}-${s}`;
    const reserved: Array<{ north_m: number; east_m: number }> = [];
    const toAdd: any[] = [];
    const shift = tcpaShiftS;
    let visCfg: ActiveEvent['visibility'] | undefined;
    const faults: ActiveEvent['faults'] = [];
    const notes: string[] = [];

    const addFromCandidate = (c: TrackCandidate, label: string, kind: string, dims: { l: number; b: number; rcs: number }, ais: boolean, fishing = false, navStatus = 0) => {
      const id = `${batchId}-${toAdd.length}`;
      const t = makeInjectedTarget({
        id, name: label, kind, north_m: c.north_m, east_m: c.east_m, heading_rad: c.heading_rad,
        speed_ms: Number(c.speed_ms.toFixed(2)), length_m: dims.l, beam_m: dims.b, ais_active: ais,
        noAisUnit: !ais,
        nav_status: navStatus, engaged_fishing: fishing, radar_rcs: dims.rcs,
      });
      toAdd.push(t);
      reserved.push({ north_m: c.north_m, east_m: c.east_m });
      return { id, tcpa: c.tcpaS, dcpa: c.dcpaM, clear: c.spawnLandClearM };
    };

    let firstTcpa: number | undefined, firstDcpa: number | undefined, minClear: number | undefined;
    const recordFirst = (r: { tcpa: number; dcpa: number; clear: number }) => {
      if (firstTcpa === undefined) { firstTcpa = r.tcpa; firstDcpa = r.dcpa; minClear = r.clear; }
    };

    const solveOne = (opts: SurvivabilityOpts, subSalt = 0) => {
      // Mix deterministic salt so multiple calls inside one batch sample different streams
      const subRng = new RNG(`${batchId}:${subSalt}:${this.rng.state}`);
      return solveSurvivableTrack(subRng, own, opts, solidPolys, allPolys, targets, reserved);
    };

    if (templateId === 'crossing_starboard' || templateId === 'port_cross_approach') {
      const starboard = templateId === 'crossing_starboard';
      const c = solveOne({
        brgMinDeg: starboard ? 25 : -68, brgMaxDeg: starboard ? 68 : -25,
        tcpaMinS: Math.max(85, 118 + shift), tcpaMaxS: Math.max(140, 215 + shift),
        dcpaMinM: 50, dcpaMaxM: 140, speedMinMs: 3.0, speedMaxMs: 5.2,
      });
      if (!c) return this.reject('水道内未找到满足净距与 DCPA/TCPA 预检的交叉船几何（已拒绝贴脸生成）');
      if (starboard) {
        recordFirst(addFromCandidate(c, '注入·右舷交叉货船', 'cargo', { l: 48, b: 11, rcs: 30 }, true));
        notes.push('标准 COLREGS 右舷交叉相遇（AIS 与雷达均可用）');
      } else {
        recordFirst(addFromCandidate(c, '注入·左舷切入船(无AIS雷达回波)', 'container', { l: 55, b: 11, rcs: 30 }, false));
        notes.push('左舷切入船未装 AIS（ais_class=none），仅雷达回波可探测，不干扰其他船 AIS');
      }
    } else if (templateId === 'head_on_close') {
      const c = solveOne({
        brgMinDeg: -10, brgMaxDeg: 10,
        tcpaMinS: Math.max(80, 110 + shift), tcpaMaxS: Math.max(130, 195 + shift),
        dcpaMinM: 35, dcpaMaxM: 95, speedMinMs: 3.6, speedMaxMs: 5.8,
      });
      if (!c) return this.reject('对遇几何未通过水域与反应窗预检（未生成）');
      recordFirst(addFromCandidate(c, '注入·对遇货船', 'cargo', { l: 52, b: 12, rcs: 35 }, true));
    } else if (templateId === 'overtake_bow_cut') {
      const c = solveOne({
        brgMinDeg: 115, brgMaxDeg: 165,
        tcpaMinS: Math.max(70, 95 + shift), tcpaMaxS: Math.max(115, 165 + shift),
        dcpaMinM: 40, dcpaMaxM: 115, speedMinMs: 5.2, speedMaxMs: 7.8,
      });
      if (!c) return this.reject('后方追越切入几何未通过水域与反应窗预检（未生成）');
      recordFirst(addFromCandidate(c, '注入·高速追越快艇', 'speedboat', { l: 14, b: 4, rcs: 4.5 }, true, false, 0));
    } else if (templateId === 'multi_ship_crossing') {
      const bands = [[28, 65], [-65, -28], [-10, 10]];
      let added = 0;
      for (let i = 0; i < bands.length; i++) {
        const c = solveOne({
          brgMinDeg: bands[i][0], brgMaxDeg: bands[i][1],
          tcpaMinS: Math.max(95, 130 + shift), tcpaMaxS: Math.max(150, 230 + shift),
          dcpaMinM: 55, dcpaMaxM: 165, speedMinMs: 2.6, speedMaxMs: 4.8,
        }, 100 + i);
        if (c) { recordFirst(addFromCandidate(c, `注入·多船交叉#${i + 1}`, i === 1 ? 'fishing' : 'cargo', { l: i === 1 ? 22 : 46, b: i === 1 ? 6 : 10, rcs: i === 1 ? 7 : 28 }, i !== 1 || added % 2 === 0, i === 1, i === 1 ? 7 : 0)); added++; }
      }
      if (added < 2) {
        // Roll back partial targets if scenario is too narrow for a real multi-ship encounter
        toAdd.length = 0;
        return this.reject(`多船交叉仅找到 ${added} 个安全几何（少于 2 艘，整批放弃以免单船退化）`);
      }
    } else if (templateId === 'fishing_ais_blackout') {
      let added = 0;
      const bands = [[20, 60], [-60, -20], [-20, 25]];
      for (let i = 0; i < bands.length; i++) {
        const c = solveOne({
          brgMinDeg: bands[i][0], brgMaxDeg: bands[i][1],
          tcpaMinS: 115 + i * 10, tcpaMaxS: 230 + i * 10,
          dcpaMinM: 40, dcpaMaxM: 140, speedMinMs: 1.4, speedMaxMs: 2.8,
          rangeMinM: 680, rangeMaxM: 1280,
        }, 200 + i);
        if (c) {
          const aisOn = i === 2; // 2 of 3 have no AIS unit -> radar-only detection via ais_class='none'
          recordFirst(addFromCandidate(c, `注入·${aisOn ? '作业渔船(AIS)' : '无AIS木渔船(雷达only)'}`, 'wooden_fishing', { l: 16, b: 5, rcs: 0.32 }, aisOn, true, 7));
          added++;
        }
      }
      if (added < 2) {
        toAdd.length = 0;
        return this.reject('渔船群可生存水域不足（少于 2 艘满足预检），整批放弃');
      }
      notes.push('2 艘无 AIS 木渔船仅雷达 RCS 点迹可探测（ais_class=none 全局零误伤）');
    } else if (templateId === 'fog_bank_encounter') {
      const fogDur = this.rng.range(105, 155);
      visCfg = { targetVisNm: this.rng.range(0.6, 0.8), startSimS: simTimeS, endSimS: simTimeS + fogDur, fadeInS: 22, fadeOutS: 35, baseVisNm: 10 };
      let added = 0;
      for (let i = 0; i < 2; i++) {
        const c = solveOne({
          brgMinDeg: i === 0 ? -40 : 15, brgMaxDeg: i === 0 ? -5 : 45,
          tcpaMinS: 130, tcpaMaxS: 235,
          dcpaMinM: 55, dcpaMaxM: 155, speedMinMs: 2.4, speedMaxMs: 4.2,
        }, 300 + i);
        if (c) {
          recordFirst(addFromCandidate(c, `注入·雾中${i === 0 ? '静默船(雷达only)' : '雾灯船(AIS)'}`, 'wooden_fishing', { l: 20, b: 6, rcs: i === 0 ? 1.2 : 5 }, i === 1, false, i === 1 ? 1 : 0));
          added++;
        }
      }
      notes.push('浓雾使光电/视觉通道关闭（vis < 1.2 NM），依赖雷达与 AIS');
      if (added === 0) notes.push('雾团内船只未找到安全入点（仅触发能见度骤降）');
    } else if (templateId === 'gnss_spoof_hazard') {
      const val = this.rng.range(65, 115) * (this.rng.chance(0.5) ? 1 : -1);
      faults.push({ type: 'gnss_spoof', label: 'GNSS 欺骗偏移', value: Number(val.toFixed(1)), start_time_s: simTimeS + 8, duration_s: this.rng.range(65, 95) });
      notes.push('欺骗偏移在 8s 后开始（RAIM 完整性监控窗口测试）');
    } else if (templateId === 'actuator_degradation') {
      const pick = this.rng.pick(['rudder_slow', 'thrust_decay', 'rudder_jam'] as const);
      if (pick === 'rudder_slow') {
        faults.push({ type: 'rudder_slow', label: '舵机迟滞 (rate×0.25)', value: 0.25, start_time_s: simTimeS, duration_s: this.rng.range(45, 70) });
        faults.push({ type: 'rudder_jam', label: '短时卡舵 +18°', value: 18 * DEG2RAD, start_time_s: simTimeS + 30, duration_s: 16 });
        notes.push('舵机速率限制叠加 30s 后 16 秒卡舵');
      } else if (pick === 'thrust_decay') {
        faults.push({ type: 'thrust_decay', label: '推力衰减至 35%', value: 0.35, start_time_s: simTimeS, duration_s: this.rng.range(55, 85) });
        notes.push('减速性能下降期间的紧迫局面');
      } else {
        const curJamDeg = Number(this.rng.range(-24, 24).toFixed(1));
        faults.push({ type: 'rudder_jam', label: `卡舵 ${curJamDeg.toFixed(0)}°`, value: curJamDeg * DEG2RAD, start_time_s: simTimeS + 5, duration_s: 22 });
        notes.push(`5 秒后突发卡舵 ${curJamDeg.toFixed(1)}° 持续 22 秒`);
      }
    } else {
      return { ok: false, reason: `未实现模板 ${templateId}`, targetsToAdd: [] };
    }

    const durS = visCfg ? visCfg.endSimS - simTimeS : Math.max(70, ...faults.map((f) => (f.start_time_s - simTimeS) + f.duration_s), 100);
    const summary: HazardEventSummary = {
      id: batchId, template_id: templateId, name: meta.name, kind: meta.kind,
      started_sim_s: Number(simTimeS.toFixed(1)), end_sim_s: Number((simTimeS + durS).toFixed(1)),
      target_count: toAdd.length, manual,
      ...(firstTcpa !== undefined ? { first_tcpa_s: Number(firstTcpa.toFixed(1)), first_dcpa_m: Number(firstDcpa!.toFixed(1)), min_spawn_clear_m: Number(minClear!.toFixed(1)) } : {}),
      note: notes.join('；'),
    };
    this.events.push({
      summary, targetIds: toAdd.map((t) => t.id), expiresTargetAtSimS: simTimeS + 420,
      faults, ...(visCfg ? { visibility: visCfg } : {}),
    });
    for (const t of toAdd) this.ownedTargetMeta.set(t.id, { expiresAtSimS: simTimeS + 420 });
    this.injectedTotal++;
    this.history.unshift(summary);
    if (this.history.length > 40) this.history.length = 40;
    return { ok: true, event: summary, targetsToAdd: toAdd };
  }

  private reject(reason: string): TriggerResult {
    this.rejectedTotal++;
    this.lastRejectReason = reason;
    return { ok: false, reason, targetsToAdd: [] };
  }
}
