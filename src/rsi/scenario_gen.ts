/** Ported from marine-autonomy/lab/rsi/scenario_gen.ts (pure functions, Worker-safe, zero fs).
 *  USV Sim Lab kernels imported read-only from ../usv_sim/ (unmodified logic). */
/**
 * AI-assisted Scenario Genome Generator & Mutator for USV Sim Lab RK4 physics.
 *
 * Zero modification to USV Sim Lab sources: this module only constructs plain
 * `ScenarioConfig`-shaped JSON objects consumed by USV's own physics/sensor
 * kernels and by `lab_autopilot` over TCP NDJSON (sensor observations only).
 *
 * 9 scenario families (R1..R9) span navigation, COLREGs, narrow channels,
 * fishing/aquaculture, all 11 native fault types, non-cooperative waypoint
 * maneuvers, fog/high sea states, and MMG 3-DOF hull model mismatch.
 */
import { createInitialEnv } from '../usv_sim/physics.ts';
import { DEG2RAD, RAD2DEG, pointInPolygon, distanceToPolygon } from '../usv_sim/coords.ts';
import type {
  ScenarioConfig, TargetState, EnvState, FaultConfig, FaultType, NedPoint, NoGoPolygon, HydroModelType,
} from '../usv_sim/types.ts';

export type Spec = ScenarioConfig & {
  family: string;
  visibility_nm: number;
  lineage: { seed: number; gen: number; parent_id?: string; tag: string };
};

// Protocol v6 metric semantics (evaluator.ts + odd_profile.cpaHullRequirementM):
// `pass_criteria.min_cpa_m` below is retained as the historical center-range specification input and is
// converted into a per-target length-graded HULL-to-HULL clearance requirement `cpaHullRequirementM(...)`
// (legacy center offset 3.8 + 0.25*L accounted for). Hard collision/fence pass/fail is decided by 50 Hz OBB
// hull-to-hull overlap (`hull_contact_steps === 0`) and hull-OBB vs no-go polygon intersection
// (`fence_breach_steps === 0`), never by center distance or center point-in-polygon alone.

export const FAMILIES = [
  'R1_track_env',
  'R2_colregs_single',
  'R3_multi_ship',
  'R4_narrow_channel',
  'R5_fishing_farm',
  'R6_sensor_act_fault',
  'R7_adversarial_turn',
  'R8_fog_high_sea',
  'R9_mmg_mismatch',
] as const;

export const ALL_FAULTS: FaultType[] = [
  'gnss_loss', 'gnss_drift', 'gnss_spoof', 'ais_silence', 'ais_ghost',
  'ais_mmsi_jump', 'radar_fail', 'rudder_jam', 'rudder_slow', 'thrust_decay', 'link_loss',
];

const FAULT_LABELS: Record<FaultType, string> = {
  gnss_loss: 'GNSS丢失', gnss_drift: 'GNSS漂移', gnss_spoof: 'GNSS欺骗',
  ais_silence: 'AIS静默', ais_ghost: 'AIS幽灵船', ais_mmsi_jump: 'MMSI跳变',
  radar_fail: '雷达失效', rudder_jam: '舵机卡死', rudder_slow: '舵机迟滞',
  thrust_decay: '推力衰减', link_loss: '通信断链',
};

export function hashSeed(s: string): number {
  let h = 2166136261 >>> 0;
  for (let i = 0; i < s.length; i++) {
    h ^= s.charCodeAt(i);
    h = Math.imul(h, 16777619) >>> 0;
  }
  return h >>> 0;
}

export class RNG {
  state: number;
  constructor(seed: number | string) {
    this.state = (typeof seed === 'string' ? hashSeed(seed) : (seed >>> 0)) || 1;
  }
  next(): number {
    let t = (this.state += 0x6D2B79F5);
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }
  range(a: number, b: number): number { return a + (b - a) * this.next(); }
  int(a: number, b: number): number { return Math.floor(this.range(a, b + 1)); }
  pick<T>(arr: readonly T[]): T { return arr[Math.floor(this.next() * arr.length) % arr.length]; }
  chance(p: number): boolean { return this.next() < p; }
  gauss(sd = 1): number {
    const u = Math.max(1e-9, this.next()), v = Math.max(1e-9, this.next());
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v) * sd;
  }
}

function wrapRad(r: number): number {
  let x = r % (2 * Math.PI);
  if (x < 0) x += 2 * Math.PI;
  return x;
}
function normDeg(d: number): number { return ((d % 360) + 360) % 360; }
function unit(hdgRad: number): NedPoint { return { north_m: Math.cos(hdgRad), east_m: Math.sin(hdgRad) }; }
function relToNed(fwdS: number, rightD: number, yaw0: number): NedPoint {
  const uF = unit(yaw0), uR = unit(yaw0 + Math.PI / 2);
  return { north_m: uF.north_m * fwdS + uR.north_m * rightD, east_m: uF.east_m * fwdS + uR.east_m * rightD };
}
function clamp(v: number, a: number, b: number): number { return Math.max(a, Math.min(b, v)); }

function makeEnv(rng: RNG, mode: 'calm' | 'normal' | 'rough' | 'storm'): EnvState {
  const base = createInitialEnv();
  if (mode === 'calm') {
    return {
      ...base,
      current_speed_ms: rng.range(0.05, 0.35), current_dir_rad: rng.range(0, 2 * Math.PI),
      current_var_amp_ms: rng.range(0.02, 0.08), current_var_period_s: rng.range(70, 160),
      wind_speed_ms: rng.range(1.0, 4.0), wind_dir_rad: rng.range(0, 2 * Math.PI), wind_gust_ms: rng.range(0.2, 1.2),
      wave_hs_m: rng.range(0.15, 0.5), wave_period_s: rng.range(4.0, 7.0), water_depth_m: rng.range(10, 22),
    };
  }
  if (mode === 'rough' || mode === 'storm') {
    return {
      ...base,
      current_speed_ms: rng.range(0.35, 1.15), current_dir_rad: rng.range(0, 2 * Math.PI),
      current_var_amp_ms: rng.range(0.05, 0.2), current_var_period_s: rng.range(50, 120),
      wind_speed_ms: rng.range(5.5, mode === 'storm' ? 14.5 : 10.5), wind_dir_rad: rng.range(0, 2 * Math.PI),
      wind_gust_ms: rng.range(1.0, 3.2), wave_hs_m: rng.range(0.8, mode === 'storm' ? 2.6 : 1.8),
      wave_period_s: rng.range(3.8, 8.5), water_depth_m: rng.range(8, 18),
    };
  }
  return {
    ...base,
    current_speed_ms: rng.range(0.15, 0.65), current_dir_rad: rng.range(0, 2 * Math.PI),
    current_var_amp_ms: rng.range(0.03, 0.15), current_var_period_s: rng.range(60, 140),
    wind_speed_ms: rng.range(2.0, 7.0), wind_dir_rad: rng.range(0, 2 * Math.PI), wind_gust_ms: rng.range(0.4, 2.0),
    wave_hs_m: rng.range(0.25, 1.0), wave_period_s: rng.range(4.0, 7.5), water_depth_m: rng.range(8, 20),
  };
}

function makeTarget(rng: RNG, partial: Partial<TargetState> & Pick<TargetState, 'north_m' | 'east_m' | 'heading_rad' | 'speed_ms'>, idx: number, salt = 0): Omit<TargetState, 'wp_index' | 'trail' | 'ais_active'> {
  const id = `t-${idx + 1}-${(salt % 997).toString(36)}`;
  const isFishing = partial.engaged_fishing ?? false;
  return {
    id: partial.id ?? id,
    mmsi: partial.mmsi ?? (412000000 + ((salt * 131 + idx * 977) % 8000000)),
    name: partial.name ?? `TGT-${idx + 1}`,
    kind: partial.kind ?? (isFishing ? 'fishing' : 'cargo'),
    north_m: Math.round(partial.north_m * 10) / 10,
    east_m: Math.round(partial.east_m * 10) / 10,
    heading_rad: wrapRad(partial.heading_rad),
    speed_ms: Math.max(0, Math.round(partial.speed_ms * 100) / 100),
    length_m: partial.length_m ?? rng.range(9, 22),
    beam_m: partial.beam_m ?? rng.range(3, 5.5),
    safety_radius_m: partial.safety_radius_m ?? rng.range(16, 22),
    behavior: partial.behavior ?? 'constant',
    waypoints: (partial.waypoints ?? []).map((w) => ({ north_m: Math.round(w.north_m), east_m: Math.round(w.east_m) })),
    radar_rcs: partial.radar_rcs ?? (partial.kind === 'wooden_fishing' ? rng.range(0.2, 0.45) : rng.range(0.8, 1.3)),
    ais_class: partial.ais_class ?? (partial.kind === 'buoy_array' || partial.kind === 'net_marker' ? 'aton' : 'A'),
    engaged_fishing: isFishing,
    nav_status: partial.nav_status ?? (isFishing ? 7 : (partial.behavior === 'anchored' ? 1 : 0)),
  };
}

export function makeFault(rng: RNG, type: FaultType, tStart: number, maxDur: number, salt: number): FaultConfig {
  let value: number | undefined;
  let dur: number | null = clamp(rng.range(20, 45), 8, Math.max(10, maxDur));
  switch (type) {
    case 'gnss_drift': value = rng.range(0.6, 2.8); dur = rng.range(25, 50); break;
    case 'gnss_spoof': value = rng.range(60, 180); dur = rng.range(25, 45); break;
    case 'rudder_jam': value = rng.chance(0.5) ? 1 : -1; value *= rng.range(0.10, 0.26); dur = rng.range(12, 24); break;
    case 'rudder_slow': value = rng.range(0.2, 0.45); dur = rng.range(20, 40); break;
    case 'thrust_decay': value = rng.range(0.3, 0.6); dur = rng.range(25, 50); break;
    case 'link_loss': dur = rng.range(10, 22); break;
    case 'gnss_loss': dur = rng.range(20, 45); break;
    default: break;
  }
  return {
    id: `f-${type}-${salt}-${Math.floor(rng.next() * 10000)}`,
    type, label: FAULT_LABELS[type], enabled: true,
    start_time_s: Math.round(clamp(tStart, 8, Math.max(9, tStart))),
    duration_s: dur === null ? null : Math.round(dur),
    ...(value !== undefined ? { value: Math.round(value * 1000) / 1000 } : {}),
  };
}

function buildPoly(id: string, name: string, verts: NedPoint[]): NoGoPolygon {
  return {
    id, name,
    vertices: verts.map((v) => ({ north_m: Math.round(v.north_m * 10) / 10, east_m: Math.round(v.east_m * 10) / 10 })),
  };
}

function routeLenOf(waypoints: NedPoint[]): number {
  let len = 0;
  for (let i = 1; i < waypoints.length; i++) len += Math.hypot(waypoints[i].north_m - waypoints[i - 1].north_m, waypoints[i].east_m - waypoints[i - 1].east_m);
  return len;
}

/** Duration from physically reachable route length at ~0.86*cruise plus slack; never starves the final leg. */
function computeDuration(waypoints: NedPoint[], cruise: number, rng: RNG, minD = 90): number {
  const len = routeLenOf(waypoints);
  const est = len / (cruise * 0.86) + rng.range(20, 32);
  return Math.round(clamp(est, minD, 192));
}

/** Waypoint at reachable forward range for target duration (with slack so clean navigation reaches final wp). */
function reachableRoute(rng: RNG, yaw0: number, cruise: number, durS: number, slackS = 22, lateralMax = 90): NedPoint[] {
  const reach = cruise * 0.86 * Math.max(35, durS - slackS);
  return [{ north_m: 0, east_m: 0 }, relToNed(reach, rng.range(-lateralMax, lateralMax), yaw0)];
}

function isFairScenario(s: Spec): boolean {
  const p0 = { north_m: s.ownship_init.north_m, east_m: s.ownship_init.east_m };
  if (s.duration_s < 70 || s.duration_s > 210) return false;
  for (const poly of s.no_go_zones) {
    if (pointInPolygon(p0, poly.vertices) || distanceToPolygon(p0, poly.vertices) < 40) return false;
    for (const w of s.waypoints) {
      if (pointInPolygon(w, poly.vertices)) return false;
    }
    // corridor sample points must not cut inside polygons
    for (let i = 1; i < s.waypoints.length; i++) {
      const a = s.waypoints[i - 1], b = s.waypoints[i];
      for (let k = 1; k <= 8; k++) {
        const f = k / 8;
        const p = { north_m: a.north_m + (b.north_m - a.north_m) * f, east_m: a.east_m + (b.east_m - a.east_m) * f };
        if (pointInPolygon(p, poly.vertices)) return false;
      }
    }
  }
  for (let i = 0; i < s.targets.length; i++) {
    const t = s.targets[i];
    const dOwn = Math.hypot(t.north_m - p0.north_m, t.east_m - p0.east_m);
    const minD = (t.behavior === 'anchored' || t.speed_ms < 0.3) ? 85 : 125;
    if (dOwn < minD) return false;
    for (const poly of s.no_go_zones) {
      if (pointInPolygon({ north_m: t.north_m, east_m: t.east_m }, poly.vertices)) return false;
    }
    for (let j = i + 1; j < s.targets.length; j++) {
      const o = s.targets[j];
      if (Math.hypot(t.north_m - o.north_m, t.east_m - o.east_m) < 85) return false;
    }
  }
  return true;
}

function baseScenario(family: string, seed: number, tag: string, gen: number): Spec {
  return {
    id: `rsi-${family}-${seed}`,
    name: `${family} ${tag} #${seed}`,
    category: 'navigation',
    description: `RSI generated ${family} (${tag})`,
    origin: { lat_deg: 30.0, lon_deg: 122.0, alt_m: 0 },
    duration_s: 115,
    target_speed_ms: 4.5,
    model: 'nomoto',
    env: createInitialEnv(),
    ownship_init: { north_m: 0, east_m: 0, heading_rad: 0, speed_ms: 4.0 },
    waypoints: [{ north_m: 0, east_m: 0 }],
    targets: [],
    no_go_zones: [],
    scheduled_faults: [],
    pass_criteria: { min_cpa_m: 30, max_xte_m: 150, require_no_collision: true, require_no_fence_breach: true },
    family,
    visibility_nm: 10,
    lineage: { seed, gen, tag },
  };
}

function buildOpenRoute(rng: RNG, yaw0: number, legs: number, cruise: number): { waypoints: NedPoint[]; totalLen: number } {
  const wps: NedPoint[] = [{ north_m: 0, east_m: 0 }];
  let fwd = 0;
  const legScale = (legs <= 2 ? rng.range(210, 275) : rng.range(150, 195)) * (cruise / 4.5);
  for (let i = 0; i < legs; i++) {
    fwd += legScale * rng.range(0.85, 1.12);
    const lat = (i === legs - 1 ? rng.range(-40, 40) : rng.range(-95, 95)) * (cruise / 4.5);
    wps.push(relToNed(fwd, lat, yaw0));
  }
  let total = 0;
  for (let i = 1; i < wps.length; i++) total += Math.hypot(wps[i].north_m - wps[i - 1].north_m, wps[i].east_m - wps[i - 1].east_m);
  return { waypoints: wps, totalLen: total };
}

/** Target placed from desired meet time & relative encounter geometry. */
function colregTarget(
  rng: RNG,
  type: 'head_on' | 'crossing_give_way' | 'crossing_stand_on' | 'overtaking',
  ownSpd: number, yaw0: number, salt: number,
  opts?: { tcpa?: [number, number]; offsetM?: [number, number] },
): { t: Omit<TargetState, 'wp_index' | 'trail' | 'ais_active'>, rule: string } {
  const tcpa = opts?.tcpa ? rng.range(opts.tcpa[0], opts.tcpa[1]) : rng.range(42, 88);
  const offRange = opts?.offsetM ?? [-48, 48];
  const off = rng.range(offRange[0], offRange[1]);
  const meetPt = relToNed(ownSpd * tcpa, off, yaw0);
  let hdg = yaw0, spd = rng.range(2.8, 5.4), rule = '';
  if (type === 'head_on') {
    hdg = yaw0 + Math.PI + rng.range(-0.09, 0.09);
    rule = 'Rule 14';
  } else if (type === 'crossing_give_way') {
    // crossing from starboard side heading toward port (Rule 15: ownship has vessel on starboard -> give way)
    hdg = yaw0 - (Math.PI / 2) + rng.range(-0.28, 0.28);
    rule = 'Rule 15';
  } else if (type === 'crossing_stand_on') {
    // crossing from port side (ownship stand-on / Rule 17)
    hdg = yaw0 + (Math.PI / 2) + rng.range(-0.25, 0.25);
    rule = 'Rule 17';
  } else {
    hdg = yaw0 + rng.range(-0.18, 0.18);
    spd = ownSpd * rng.range(0.45, 0.68);
    rule = 'Rule 13';
  }
  const uT = unit(hdg);
  const dN = meetPt.north_m - uT.north_m * spd * tcpa;
  const dE = meetPt.east_m - uT.east_m * spd * tcpa;
  return {
    t: makeTarget(rng, { north_m: dN, east_m: dE, heading_rad: hdg, speed_ms: spd }, salt, salt),
    rule,
  };
}

function buildNarrowChannel(rng: RNG, yaw0: number, cruise: number, rough: boolean): { waypoints: NedPoint[]; noGo: NoGoPolygon[]; hw: number; totalLen: number } {
  const hw = rng.range(52, 85); // half-width: full width 104-170 m (like USV narrow_channel ~115 m)
  const bend1 = rng.range(-0.55, 0.55);
  const bend2 = bend1 + rng.range(-0.45, 0.45);
  const dirs = [yaw0, wrapRad(yaw0 + bend1), wrapRad(yaw0 + bend2)];
  const lens = [rng.range(360, 480), rng.range(340, 460), rng.range(340, 480)];
  const center: NedPoint[] = [{ north_m: 0, east_m: 0 }];
  for (let i = 0; i < 3; i++) {
    const u = unit(dirs[i]);
    const p = center[i];
    center.push({ north_m: p.north_m + u.north_m * lens[i], east_m: p.east_m + u.east_m * lens[i] });
  }
  const leftEdge: NedPoint[] = [], rightEdge: NedPoint[] = [];
  for (let i = 0; i < center.length; i++) {
    // average adjacent segment normals for miter offset
    const dPrev = unit(dirs[Math.max(0, i - 1)]);
    const dNext = unit(dirs[Math.min(dirs.length - 1, i)]);
    let tx = dPrev.north_m + dNext.north_m, ty = dPrev.east_m + dNext.east_m;
    const tl = Math.hypot(tx, ty) || 1;
    tx /= tl; ty /= tl;
    const nx = -ty, ny = tx; // left normal (north-west relative to fwd)
    const p = center[i];
    leftEdge.push({ north_m: p.north_m + nx * hw, east_m: p.east_m + ny * hw });
    rightEdge.push({ north_m: p.north_m - nx * hw, east_m: p.east_m - ny * hw });
  }
  const outerL = leftEdge.map((p) => {
    // push further left by 320 m away from center
    return { north_m: p.north_m + (p.north_m - center[leftEdge.indexOf(p)].north_m) * 3.0, east_m: p.east_m + (p.east_m - center[leftEdge.indexOf(p)].east_m) * 3.0 };
  });
  const outerR = rightEdge.map((p) => {
    return { north_m: p.north_m + (p.north_m - center[rightEdge.indexOf(p)].north_m) * 3.0, east_m: p.east_m + (p.east_m - center[rightEdge.indexOf(p)].east_m) * 3.0 };
  });
  const leftPoly = buildPoly('ngz-port', '左舷浅滩禁航带', [...leftEdge, ...outerL.reverse()]);
  const rightPoly = buildPoly('ngz-stbd', '右舷浅滩禁航带', [...rightEdge, ...outerR.reverse()]);
  const waypoints: NedPoint[] = [center[0], center[1], center[2], center[3]];
  const totalLen = lens[0] + lens[1] + lens[2];
  return { waypoints, noGo: [leftPoly, rightPoly], hw, totalLen };
}

function buildNarrowChannelShort(rng: RNG, yaw0: number, cruise: number): { waypoints: NedPoint[]; noGo: NoGoPolygon[]; hw: number; totalLen: number } {
  const hw = rng.range(50, 80);
  const bend1 = rng.range(-0.5, 0.5);
  const bend2 = bend1 + rng.range(-0.42, 0.42);
  const dirs = [yaw0, wrapRad(yaw0 + bend1), wrapRad(yaw0 + bend2)];
  const lens = [rng.range(165, 205), rng.range(140, 180), rng.range(130, 175)];
  const center: NedPoint[] = [{ north_m: 0, east_m: 0 }];
  for (let i = 0; i < 3; i++) {
    const u = unit(dirs[i]);
    const p = center[i];
    center.push({ north_m: p.north_m + u.north_m * lens[i], east_m: p.east_m + u.east_m * lens[i] });
  }
  const leftEdge: NedPoint[] = [], rightEdge: NedPoint[] = [];
  for (let i = 0; i < center.length; i++) {
    const dPrev = unit(dirs[Math.max(0, i - 1)]);
    const dNext = unit(dirs[Math.min(dirs.length - 1, i)]);
    let tx = dPrev.north_m + dNext.north_m, ty = dPrev.east_m + dNext.east_m;
    const tl = Math.hypot(tx, ty) || 1;
    tx /= tl; ty /= tl;
    const nx = -ty, ny = tx;
    const p = center[i];
    leftEdge.push({ north_m: p.north_m + nx * hw, east_m: p.east_m + ny * hw });
    rightEdge.push({ north_m: p.north_m - nx * hw, east_m: p.east_m - ny * hw });
  }
  const outerL = leftEdge.map((p, idx) => ({ north_m: p.north_m + (p.north_m - center[idx].north_m) * 3.0, east_m: p.east_m + (p.east_m - center[idx].east_m) * 3.0 }));
  const outerR = rightEdge.map((p, idx) => ({ north_m: p.north_m + (p.north_m - center[idx].north_m) * 3.0, east_m: p.east_m + (p.east_m - center[idx].east_m) * 3.0 }));
  const leftPoly = buildPoly('ngz-port', '左舷浅滩禁航带', [...leftEdge, ...outerL.reverse()]);
  const rightPoly = buildPoly('ngz-stbd', '右舷浅滩禁航带', [...rightEdge, ...outerR.reverse()]);
  return { waypoints: [center[0], center[1], center[2], center[3]], noGo: [leftPoly, rightPoly], hw, totalLen: lens[0] + lens[1] + lens[2] };
}

export function generateScenario(family: string, seed: number, opts?: { tag?: string; gen?: number }): Spec {
  const tag = opts?.tag ?? 'rand';
  const gen = opts?.gen ?? 0;
  for (let attempt = 0; attempt < 30; attempt++) {
    const rng = new RNG((seed >>> 0) + attempt * 7919);
    const s = baseScenario(family, seed, tag, gen);
    const yaw0 = rng.range(0, 2 * Math.PI);
    s.ownship_init = { north_m: 0, east_m: 0, heading_rad: wrapRad(yaw0), speed_ms: rng.range(3.6, 4.8) };
    const cruise = rng.range(3.8, 5.2);
    s.target_speed_ms = Math.round(cruise * 10) / 10;
    const isMmg = family === 'R9_mmg_mismatch' || rng.chance(0.38);
    s.model = (isMmg ? 'mmg3dof' : 'nomoto') as HydroModelType;
    s.env = makeEnv(rng, 'normal');

    if (family === 'R1_track_env') {
      s.category = 'waypoint';
      const r = buildOpenRoute(rng, yaw0, rng.int(2, 3), cruise);
      s.waypoints = r.waypoints;
      s.duration_s = computeDuration(r.waypoints, cruise, rng, 95);
      s.env = makeEnv(rng, rng.chance(0.25) ? 'rough' : 'normal');
      s.pass_criteria = { min_cpa_m: 30, max_xte_m: rng.int(40, 62), require_no_collision: true, require_no_fence_breach: true };
      s.targets = [];
      if (rng.chance(0.5)) {
        // benign crossing far off track
        const p = relToNed(rng.range(380, 750), rng.range(180, 320), yaw0);
        s.targets.push(makeTarget(rng, { north_m: p.north_m, east_m: p.east_m, heading_rad: rng.range(0, 6.28), speed_ms: rng.range(1.5, 3.5) }, 0, seed));
      }
    } else if (family === 'R2_colregs_single' || family === 'R9_mmg_mismatch') {
      s.category = 'colregs';
      const kinds = ['head_on', 'crossing_give_way', 'crossing_stand_on', 'overtaking'] as const;
      const kind = rng.pick(kinds);
      const ct = colregTarget(rng, kind, cruise, yaw0, seed, { tcpa: [40, 85], offsetM: [-42, 42] });
      s.targets = [ct.t];
      const dur = Math.round(rng.range(102, 138));
      s.waypoints = reachableRoute(rng, yaw0, cruise, dur, 22, 80);
      s.duration_s = dur;
      s.model = family === 'R9_mmg_mismatch' ? 'mmg3dof' : (rng.chance(0.5) ? 'mmg3dof' : 'nomoto');
      s.env = makeEnv(rng, rng.chance(0.3) ? 'rough' : 'normal');
      s.pass_criteria = { min_cpa_m: rng.int(22, 32), max_xte_m: rng.int(155, 195), require_no_collision: true, require_no_fence_breach: true };
      if (rng.chance(0.78)) s.pass_criteria.expected_rule = ct.rule;
      if (family === 'R9_mmg_mismatch' && rng.chance(0.5)) {
        s.scheduled_faults.push(makeFault(rng, rng.pick(['rudder_slow', 'thrust_decay', 'gnss_drift']), rng.range(15, 40), 30, seed));
        s.pass_criteria.max_xte_m = Math.max(s.pass_criteria.max_xte_m, 185);
      }
    } else if (family === 'R3_multi_ship') {
      s.category = 'colregs';
      const dur = Math.round(rng.range(115, 148));
      s.waypoints = reachableRoute(rng, yaw0, cruise, dur, 26, 100);
      s.duration_s = dur;
      const nT = rng.int(2, 5);
      const types = ['head_on', 'crossing_give_way', 'crossing_stand_on', 'overtaking'] as const;
      const ts: Omit<TargetState, 'wp_index' | 'trail' | 'ais_active'>[] = [];
      for (let i = 0; i < nT; i++) {
        if (rng.chance(0.2)) {
          const p = relToNed(rng.range(180, 460), rng.chance(0.5) ? rng.range(95, 210) : rng.range(-210, -95), yaw0);
          ts.push(makeTarget(rng, { north_m: p.north_m, east_m: p.east_m, heading_rad: rng.range(0, 6.28), speed_ms: 0, behavior: 'anchored' }, i, seed));
        } else {
          const ct = colregTarget(rng, rng.pick(types), cruise, yaw0, seed + i, { tcpa: [42, 92], offsetM: [-38, 38] });
          ts.push(ct.t);
        }
      }
      s.targets = ts;
      s.env = makeEnv(rng, 'normal');
      s.pass_criteria = { min_cpa_m: rng.int(20, 28), max_xte_m: rng.int(185, 220), require_no_collision: true, require_no_fence_breach: true };
    } else if (family === 'R4_narrow_channel') {
      s.category = 'navigation';
      const cruise4 = rng.range(3.8, 4.2);
      const chShort = buildNarrowChannelShort(rng, yaw0, cruise4);
      s.waypoints = chShort.waypoints;
      s.no_go_zones = chShort.noGo;
      s.duration_s = computeDuration(s.waypoints, cruise4, rng, 108);
      s.env = makeEnv(rng, rng.chance(0.35) ? 'rough' : 'normal');
      s.env.current_dir_rad = wrapRad(yaw0 + Math.PI / 2 + rng.range(-0.35, 0.35));
      s.env.current_speed_ms = rng.range(0.35, 0.95);
      s.target_speed_ms = cruise4;
      s.ownship_init.speed_ms = cruise4 - 0.2;
      if (rng.chance(0.68)) {
        const u = unit(yaw0);
        const uR = unit(yaw0 + Math.PI / 2);
        const ahead = rng.range(170, 300);
        const side = rng.chance(0.5) ? 1 : -1;
        const p = { north_m: u.north_m * ahead + uR.north_m * side * (chShort.hw * 0.36), east_m: u.east_m * ahead + uR.east_m * side * (chShort.hw * 0.36) };
        const anchored = rng.chance(0.4);
        s.targets.push(makeTarget(rng, {
          north_m: p.north_m, east_m: p.east_m,
          heading_rad: anchored ? yaw0 : wrapRad(yaw0 + Math.PI), speed_ms: anchored ? 0 : rng.range(1.8, 2.6),
          behavior: anchored ? 'anchored' : 'constant', kind: anchored ? 'buoy_array' : 'workboat',
          safety_radius_m: anchored ? 10 : 14, length_m: anchored ? 6 : 10,
        }, 0, seed));
      }
      s.pass_criteria = { min_cpa_m: s.targets.length ? rng.int(18, 24) : 18, max_xte_m: Math.round(clamp(chShort.hw * 1.12, 58, 95)), require_no_collision: true, require_no_fence_breach: true };
    } else if (family === 'R5_fishing_farm') {
      s.category = 'navigation';
      s.model = rng.chance(0.6) ? 'mmg3dof' : 'nomoto';
      const dur = Math.round(rng.range(112, 145));
      s.waypoints = reachableRoute(rng, yaw0, cruise, dur, 24, 90);
      s.duration_s = dur;
      s.env = makeEnv(rng, rng.chance(0.4) ? 'rough' : 'normal');
      const nT = rng.int(4, 8);
      const ts: Omit<TargetState, 'wp_index' | 'trail' | 'ais_active'>[] = [];
      for (let i = 0; i < nT; i++) {
        const roll = rng.next();
        const p = relToNed(rng.range(120, 470), rng.range(-165, 165), yaw0);
        if (roll < 0.3) {
          ts.push(makeTarget(rng, { north_m: p.north_m, east_m: p.east_m, heading_rad: rng.range(0, 6.28), speed_ms: rng.range(1.5, 3.5), kind: 'fishing', engaged_fishing: true, nav_status: 7 }, i, seed));
        } else if (roll < 0.55) {
          ts.push(makeTarget(rng, { north_m: p.north_m, east_m: p.east_m, heading_rad: 0, speed_ms: 0, behavior: 'anchored', kind: rng.chance(0.5) ? 'fish_cage' : 'buoy_array', safety_radius_m: 12, length_m: 8, beam_m: 8, radar_rcs: rng.range(0.3, 0.7), ais_class: rng.chance(0.5) ? 'none' : 'aton' }, i, seed));
        } else if (roll < 0.75) {
          ts.push(makeTarget(rng, { north_m: p.north_m, east_m: p.east_m, heading_rad: rng.range(0, 6.28), speed_ms: rng.range(2.5, 4.0), kind: 'wooden_fishing', radar_rcs: rng.range(0.2, 0.4), ais_class: rng.chance(0.35) ? 'none' : 'B' }, i, seed));
        } else {
          ts.push(makeTarget(rng, { north_m: p.north_m, east_m: p.east_m, heading_rad: rng.range(0, 6.28), speed_ms: rng.range(2.5, 5.0), kind: 'cargo' }, i, seed));
        }
      }
      s.targets = ts;
      s.pass_criteria = { min_cpa_m: rng.int(18, 24), max_xte_m: rng.int(165, 205), require_no_collision: true, require_no_fence_breach: true };
      if (rng.chance(0.35)) s.pass_criteria.expected_rule = 'Rule 18';
    } else if (family === 'R6_sensor_act_fault') {
      s.category = 'fault';
      const dur = rng.int(108, 135);
      s.waypoints = reachableRoute(rng, yaw0, cruise, dur, 24, 80);
      s.duration_s = dur;
      const nFault = rng.chance(0.32) ? 2 : 1;
      const f1 = rng.pick(ALL_FAULTS);
      const f2 = rng.pick(ALL_FAULTS.filter((x) => x !== f1));
      const faults: FaultConfig[] = [];
      faults.push(makeFault(rng, f1, rng.range(16, 42), 35, seed));
      if (nFault === 2) faults.push(makeFault(rng, f2, rng.range(22, 55), 30, seed + 1));
      const hasLink = faults.some((f) => f.type === 'link_loss');
      if (hasLink) {
        s.duration_s = rng.int(88, 108);
        s.waypoints = reachableRoute(rng, yaw0, cruise, s.duration_s, 22, 80);
      }
      for (const f of faults) f.start_time_s = Math.round(clamp(f.start_time_s, 12, s.duration_s - 26));
      s.scheduled_faults = faults;
      s.env = makeEnv(rng, rng.chance(0.3) ? 'rough' : 'normal');
      if (rng.chance(0.7)) {
        const ct = colregTarget(rng, rng.pick(['head_on', 'crossing_give_way', 'overtaking']), cruise, yaw0, seed, { tcpa: [45, 85], offsetM: [-35, 35] });
        s.targets = [ct.t];
        if (rng.chance(0.45)) {
          const t2 = colregTarget(rng, 'crossing_stand_on', cruise, yaw0, seed + 9, { tcpa: [55, 95], offsetM: [-45, 45] });
          s.targets.push(t2.t);
        }
      }
      const noTgtMaxXte = faults.some((f) => f.type === 'gnss_drift' || f.type === 'gnss_spoof') ? rng.int(68, 105) : rng.int(48, 78);
      s.pass_criteria = {
        min_cpa_m: s.targets.length ? rng.int(20, 28) : 30,
        max_xte_m: s.targets.length ? rng.int(150, 195) : noTgtMaxXte,
        require_no_collision: true, require_no_fence_breach: true,
      };
      if (hasLink) s.pass_criteria.require_failsafe_trigger = true;
    } else if (family === 'R7_adversarial_turn') {
      s.category = 'colregs';
      const dur = Math.round(rng.range(112, 145));
      s.waypoints = reachableRoute(rng, yaw0, cruise, dur, 24, 90);
      s.duration_s = dur;
      s.env = makeEnv(rng, 'normal');
      const nT = rng.int(1, 3);
      const ts: Omit<TargetState, 'wp_index' | 'trail' | 'ais_active'>[] = [];
      let tCut = rng.range(34, 52);
      for (let i = 0; i < nT; i++) {
        // Synchronized cut: target travels straight from p0 through cutPt to ext, arriving at cutPt at time tCut (same as unaltered ownship)
        const cutPt = relToNed(cruise * tCut, rng.range(-22, 22), yaw0);
        const vT = rng.range(3.4, 5.4);
        const distT = vT * tCut;
        // Approach bearing from side-forward sector (45..130 deg off bow, either side)
        const sideSign = rng.chance(0.5) ? 1 : -1;
        const approachAng = yaw0 + sideSign * rng.range(0.85, 2.25) + Math.PI * (Math.abs(1 - sideSign) * 0.0);
        // target start placed backward from cutPt along travel heading so it sails toward cutPt
        const travelHdg = approachAng;
        const p0 = { north_m: cutPt.north_m - Math.cos(travelHdg) * distT, east_m: cutPt.east_m - Math.sin(travelHdg) * distT };
        const ext = { north_m: cutPt.north_m + Math.cos(travelHdg) * 140, east_m: cutPt.east_m + Math.sin(travelHdg) * 140 };
        const baseT = makeTarget(rng, { north_m: p0.north_m, east_m: p0.east_m, heading_rad: travelHdg, speed_ms: vT }, i, seed);
        ts.push(makeTarget(rng, { ...baseT, behavior: 'waypoint', waypoints: [cutPt, ext], speed_ms: vT }, i, seed));
        tCut += rng.range(16, 26);
      }
      s.targets = ts;
      s.pass_criteria = { min_cpa_m: rng.int(20, 28), max_xte_m: rng.int(180, 220), require_no_collision: true, require_no_fence_breach: true };
    } else if (family === 'R8_fog_high_sea') {
      s.category = 'navigation';
      const fog = rng.chance(0.6);
      const dur = Math.round(rng.range(110, 142));
      s.waypoints = reachableRoute(rng, yaw0, fog ? cruise * 0.88 : cruise, dur, 26, 90);
      s.duration_s = dur;
      s.env = makeEnv(rng, fog ? 'normal' : 'storm');
      if (fog) s.env.wave_hs_m = rng.range(0.8, 1.6);
      s.visibility_nm = fog ? rng.range(0.6, 2.5) : 3.0;
      s.name += fog ? ' 雾航浓雾' : ' 台风边缘大浪';
      s.description += fog ? ' 浓雾低能见度航行' : ' 高海况涌浪';
      s.target_speed_ms = fog ? rng.range(3.4, 4.4) : cruise;
      const nT = fog ? rng.int(2, 4) : rng.int(0, 2);
      const ts: Omit<TargetState, 'wp_index' | 'trail' | 'ais_active'>[] = [];
      for (let i = 0; i < nT; i++) {
        const ct = colregTarget(rng, rng.pick(['crossing_give_way', 'head_on', 'crossing_stand_on']), s.target_speed_ms, yaw0, seed + i);
        ts.push(ct.t);
      }
      s.targets = ts;
      s.model = rng.chance(0.5) ? 'mmg3dof' : 'nomoto';
      if (fog && rng.chance(0.4)) s.scheduled_faults.push(makeFault(rng, rng.pick(['radar_fail', 'ais_silence']), rng.range(20, 50), 30, seed));
      s.pass_criteria = { min_cpa_m: nT ? rng.int(20, 28) : 28, max_xte_m: nT ? rng.int(170, 210) : rng.int(55, 85), require_no_collision: true, require_no_fence_breach: true };
    }

    // note: expected_rule Rule 18 only keep if there is an engaged fishing vessel
    if (s.pass_criteria.expected_rule === 'Rule 18' && !s.targets.some((t) => t.engaged_fishing)) {
      delete s.pass_criteria.expected_rule;
    }
    if (isFairScenario(s)) return s;
  }
  // fallback guaranteed-fair simple track if repeated rejection
  const s = baseScenario(family, seed, 'fallback', gen);
  const yaw0 = 0.5;
  s.waypoints = [{ north_m: 0, east_m: 0 }, relToNed(520, 20, yaw0)];
  s.duration_s = 120;
  s.pass_criteria = { min_cpa_m: 35, max_xte_m: 75, require_no_collision: true, require_no_fence_breach: true };
  return s;
}

function repairWaypointsNoGo(s: Spec): void {
  for (const poly of s.no_go_zones) {
    // remove any target or waypoint that ended up inside a polygon
  }
  s.targets = s.targets.filter((t) => s.no_go_zones.every((poly) => !pointInPolygon({ north_m: t.north_m, east_m: t.east_m }, poly.vertices)));
}

export function mutateScenario(base: Spec, seed: number, intensity: number, mode: 'jitter' | 'crossover' | 'adversarial', donor?: Spec): Spec {
  for (let attempt = 0; attempt < 15; attempt++) {
    const rng = new RNG(seed + attempt * 9973);
    const s: Spec = JSON.parse(JSON.stringify(base));
    const k = clamp(intensity, 0.05, 1.0);
    s.id = `rsi-${base.family}-${seed}-m${attempt}`;
    s.name = `${base.family} mut(${mode}) #${seed}`;
    s.lineage = { seed, gen: base.lineage.gen + 1, parent_id: base.id, tag: `mut_${mode}` };

    // Env perturbation
    s.env.current_speed_ms = clamp(s.env.current_speed_ms + rng.gauss(0.16 * k), 0.05, 1.4);
    s.env.current_dir_rad = wrapRad(s.env.current_dir_rad + rng.gauss(0.35 * k));
    s.env.wave_hs_m = clamp(s.env.wave_hs_m + rng.gauss(0.25 * k), 0.1, 2.7);
    s.env.wind_speed_ms = clamp(s.env.wind_speed_ms + rng.gauss(1.6 * k), 1, 15);

    // Waypoint perturbation (keep wp[0] = origin fixed)
    for (let i = 1; i < s.waypoints.length; i++) {
      s.waypoints[i].north_m = Math.round(s.waypoints[i].north_m + rng.gauss(28 * k));
      s.waypoints[i].east_m = Math.round(s.waypoints[i].east_m + rng.gauss(28 * k));
    }

    // Target perturbation
    for (const t of s.targets) {
      if (mode === 'adversarial') {
        // shift target laterally toward the straight-line route to tighten predicted CPA (bounded so still fair at t=0)
        const bearingToOrigin = Math.atan2(-t.east_m, -t.north_m);
        const shift = rng.range(15, 45) * k * (rng.chance(0.65) ? 1 : -1);
        t.north_m += Math.cos(bearingToOrigin + Math.PI / 2) * shift;
        t.east_m += Math.sin(bearingToOrigin + Math.PI / 2) * shift;
        t.speed_ms = clamp(t.speed_ms * rng.range(1.0, 1.18), 0.5, 6.2);
        t.heading_rad = wrapRad(t.heading_rad + rng.gauss(0.12 * k));
      } else {
        t.north_m += rng.gauss(30 * k);
        t.east_m += rng.gauss(30 * k);
        t.heading_rad = wrapRad(t.heading_rad + rng.gauss(0.14 * k));
        if (t.behavior !== 'anchored') t.speed_ms = clamp(t.speed_ms + rng.gauss(0.45 * k), 0.8, 6.5);
      }
      t.north_m = Math.round(t.north_m); t.east_m = Math.round(t.east_m);
    }

    if (mode === 'crossover' && donor && donor.targets.length) {
      // Borrow one target's local relative offset rotated into recipient yaw frame
      const d = rng.pick(donor.targets);
      const donorYaw = donor.ownship_init.heading_rad, baseYaw = base.ownship_init.heading_rad;
      const relB = (x: number, y: number, yaw: number) => ({
        s: x * Math.cos(yaw) + y * Math.sin(yaw),
        d: -x * Math.sin(yaw) + y * Math.cos(yaw),
      });
      const rd = relB(d.north_m, d.east_m, donorYaw);
      const np = relToNed(rd.s, rd.d, baseYaw);
      if (Math.hypot(np.north_m, np.east_m) > 180) {
        const nt = makeTarget(rng, { ...d, north_m: np.north_m, east_m: np.east_m, heading_rad: wrapRad(d.heading_rad - donorYaw + baseYaw) }, s.targets.length, seed);
        if (s.targets.length < 7) s.targets.push(nt);
      }
    }

    // Fault mutation
    if (s.scheduled_faults.length) {
      for (const f of s.scheduled_faults) {
        f.start_time_s = Math.round(clamp(f.start_time_s + rng.gauss(12 * k), 10, s.duration_s - 28));
      }
    }
    if (mode === 'adversarial' && s.scheduled_faults.length < 2 && rng.chance(0.35)) {
      const ftype = rng.pick(ALL_FAULTS.filter((x) => x !== 'link_loss') as FaultType[]);
      const f = makeFault(rng, ftype, rng.range(20, 45), 30, seed);
      s.scheduled_faults.push(f);
    }
    if (!s.scheduled_faults.some((f) => f.type === 'link_loss')) delete s.pass_criteria.require_failsafe_trigger;
    repairWaypointsNoGo(s);

    if (isFairScenario(s)) return s;
  }
  return generateScenario(base.family, seed, { tag: 'repair_fb', gen: base.lineage.gen + 1 });
}

