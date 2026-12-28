/**
 * Live3D Durable Object — Cloudflare real-time 3D digital twin supervisor.
 *
 * - Runs USV Sim Lab native RK4 50Hz physics + SensorSuite + fault injection and
 *   calls Rust marine-autonomy WASM (`handle_message_state`, TCP-identical NDJSON).
 * - Uses the LATEST champion gene from the `RsiTrainer` DO (refreshed before every
 *   AI scenario and on demand), NOT fixed hardcoded parameters.
 * - Defaults to endless AI-generated scenarios (R1..R9, family curriculum weights
 *   mirrored from RsiTrainer, random seeds and optional injected faults); never
 *   merely loops the 30 benchmark scenarios.
 * - Streams snapshots over WebSockets to all connected team viewers simultaneously.
 *   Timer loop runs ONLY while at least one viewer is connected (0 viewers -> sleeps).
 */
import bridgeModule from './bridge.wasm';
import { BENCHMARK_SCENARIOS, cloneTargets, stepTargets } from './usv_sim/scenarios.ts';
import { createInitialSimState, stepHydrodynamics, DEFAULT_DT_S, DEFAULT_VESSEL_PARAMS } from './usv_sim/physics.ts';
import { SensorSuite, extractActuatorFaults, getActiveFaults } from './usv_sim/sensors.ts';
import { nedToWgs84, DEG2RAD, RAD2DEG, computeCpaTcpa, pointInPolygon } from './usv_sim/coords.ts';
import { FAMILIES, generateScenario, mutateScenario, makeFault, ALL_FAULTS, RNG, type Spec } from './rsi/scenario_gen.ts';
import { fullLabConfig, policyBlockFromGene, baseGene, type Gene } from './rsi/genes.ts';
import { SEED_CHAMPION_GENE } from './rsi/seed_champion.ts';
import { WasmBridge } from './rsi/evaluator.ts';
import { RawPlotGenerator, DEFAULT_PERCEPTION } from './rsi/raw_perception.ts';
import {
  CURATED_CHARTS, buildRealChartScenario, getCuratedBundleById,
  minLandClearance, resolveSolidGrounding, planContinuationRoute, computeLegSpeedProfile, type ChartObstaclePoly, type VoyageScale,
} from './rsi/chart_source.ts';
import { ChartHazardEngine, HAZARD_TEMPLATES, type TriggerResult } from './rsi/chart_hazard_injector.ts';
import { PelyrPoller, type LiveAisProjected } from './rsi/ais_live.ts';
import { wgs84ToNed } from './usv_sim/coords.ts';

const MANUAL_FAULT_META: Record<string, { label: string; value?: number }> = {
  gnss_loss: { label: 'GNSS 丢失' },
  gnss_drift: { label: 'GNSS 漂移', value: 1.8 },
  gnss_spoof: { label: 'GNSS 欺骗', value: 85 },
  ais_silence: { label: 'AIS 沉默' },
  ais_ghost: { label: 'AIS 幽灵船' },
  ais_mmsi_jump: { label: 'MMSI 跳变' },
  radar_fail: { label: '雷达失效' },
  rudder_jam: { label: '卡舵 +20°', value: 20 * DEG2RAD },
  rudder_slow: { label: '舵机变慢', value: 0.25 },
  thrust_decay: { label: '推力衰减', value: 0.35 },
  link_loss: { label: '通信断链' },
};

function scenarioVisibilityNm(sc: any): number {
  if (typeof sc.visibility_nm === 'number') return sc.visibility_nm;
  const txt = `${sc.id} ${sc.name} ${sc.description} ${sc.accident_root_cause ?? ''}`;
  return /fog|浓雾|大雾|雾航/i.test(txt) ? 0.7 : 10.0;
}

function briefSpec(sc: any) {
  return {
    id: sc.id, name: sc.name, category: sc.category, family: sc.family ?? sc.category,
    description: sc.description, model: sc.model, duration_s: sc.duration_s,
    target_speed_ms: sc.target_speed_ms, origin: sc.origin,
    waypoints: sc.waypoints, no_go_zones: sc.no_go_zones,
    targets: (sc.targets ?? []).map((t: any) => ({ ...t })),
    scheduled_faults: sc.scheduled_faults ?? [],
    pass_criteria: sc.pass_criteria,
    env: sc.env, ownship_init: sc.ownship_init,
  };
}

function sc_origin_lat(sc: any): number { return sc.origin.lat_deg; }
function sc_origin_lon(sc: any): number { return sc.origin.lon_deg; }
function normDegLocal(d: number): number { return ((d % 360) + 360) % 360; }
function angDiffDegLocal(a: number, b: number): number { return ((a - b + 540) % 360 + 360) % 360 - 180; }
function pointSegDist2(px: number, py: number, ax: number, ay: number, bx: number, by: number): number {
  const dx = bx - ax, dy = by - ay;
  const l2 = dx * dx + dy * dy;
  if (l2 < 1e-9) return (px - ax) ** 2 + (py - ay) ** 2;
  let t = ((px - ax) * dx + (py - ay) * dy) / l2;
  t = Math.max(0, Math.min(1, t));
  return (px - (ax + t * dx)) ** 2 + (py - (ay + t * dy)) ** 2;
}
function segSegDistM(ax: number, ay: number, bx: number, by: number, cx: number, cy: number, dx: number, dy: number): number {
  const cross = (ox: number, oy: number, px: number, py: number, qx: number, qy: number) => (px - ox) * (qy - oy) - (py - oy) * (qx - ox);
  const d1 = cross(ax, ay, bx, by, cx, cy), d2 = cross(ax, ay, bx, by, dx, dy);
  const d3 = cross(cx, cy, dx, dy, ax, ay), d4 = cross(cx, cy, dx, dy, bx, by);
  if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))) return 0;
  return Math.sqrt(Math.min(
    pointSegDist2(ax, ay, cx, cy, dx, dy), pointSegDist2(bx, by, cx, cy, dx, dy),
    pointSegDist2(cx, cy, ax, ay, bx, by), pointSegDist2(dx, dy, ax, ay, bx, by),
  ));
}
/** Capsule hull-to-hull water gap (m): centerline segment distance minus half-beams. <= 0 means hull overlap/contact. */
export function shipHullGapM(n1: number, e1: number, hdg1: number, len1: number, beam1: number, n2: number, e2: number, hdg2: number, len2: number, beam2: number): number {
  const hl1 = Math.max(0.05, (len1 - beam1) * 0.5);
  const hl2 = Math.max(0.05, (len2 - beam2) * 0.5);
  const u1n = Math.cos(hdg1), u1e = Math.sin(hdg1);
  const u2n = Math.cos(hdg2), u2e = Math.sin(hdg2);
  const d = segSegDistM(n1 - u1n * hl1, e1 - u1e * hl1, n1 + u1n * hl1, e1 + u1e * hl1, n2 - u2n * hl2, e2 - u2e * hl2, n2 + u2n * hl2, e2 + u2e * hl2);
  return d - (beam1 + beam2) * 0.5;
}

export class Live3D {
  private ctx: any;
  private env: any;
  private bridge: WasmBridge | null = null;
  private clients = new Set<WebSocket>();
  private timer: ReturnType<typeof setInterval> | null = null;
  private ticking = false;

  private spec: Spec | null = null;
  private recentSpecs: Spec[] = [];
  private resultsLog: any[] = [];
  private sessionStats = { episodes: 0, safetyPass: 0, goalPass: 0, distinctSeeds: 0 };

  private sim: any = null;
  private manualFaults: string[] = [];
  private paused = false;
  private speedMult = 2.0;
  private speedExplicitlySet = false;
  private autoCycle = true;            // auto-advance to NEW AI scenarios (default ON)
  private mode: 'ai_random' | 'usv30' | 'chart' = 'chart'; // default real OpenSeaMap chart area
  private familyFilter = 'random';
  private faultFilter = 'none';
  private intensity = 0.55;
  private useLatestChampion = true;
  private perceptionMode: 'off' | 'raw_plots' | 'nmea' = 'raw_plots';
  private chartMode = true;
  private chartAreaId = 'zhoushan';
  private voyageScale: VoyageScale = 'normal';
  private preferSeamarks = true;
  private chartRouteCounter = 0;
  private aisProvider: 'off' | 'pelyr' = 'pelyr';
  private aisApiKey = '';
  private aisBboxRadiusKm = 9;
  private aisPoller = new PelyrPoller();
  private aisPollInFlight = false;
  private aisPollTimerRealMs = 0;
  private landGuardCount = 0;
  private landGuardEnabled = true;
  private chartHazardEnabled = true;
  private hazardEngine: ChartHazardEngine | null = null;
  private baseVisibilityNm = 10;
  private currentVisibilityNm = 10;
  private legSpeedProfile: number[] = [];
  private currentCruiseSpeedMs = 4.0;
  private chartPolysCache: ChartObstaclePoly[] = [];
  private chartPolysKey = '';
  private lastManualHazardResult: { ok: boolean; reason?: string; name?: string; at_sim_s?: number } | null = null;

  private championGene: Gene = { ...SEED_CHAMPION_GENE };
  private famWeights: number[] = FAMILIES.map(() => 1);
  private rsiGenCompleted = 0;
  private rsiUpdatedAt = '';
  private championFetchedAt = 0;
  private geneFetchInFlight = false;

  private gustUntilMs = 0;
  private mockRudderHold = false;
  private booted = false;
  private loadSeq = 0;

  constructor(ctx: any, env: any) {
    this.ctx = ctx;
    this.env = env;
  }

  private getBridge(): WasmBridge {
    if (!this.bridge) this.bridge = new WasmBridge(bridgeModule as unknown as WebAssembly.Module);
    return this.bridge;
  }

  private async boot(): Promise<void> {
    if (this.booted) return;
    this.booted = true;
    try {
      const saved = await this.ctx.storage.get('live3dState');
      if (saved) {
        this.manualFaults = saved.manualFaults ?? [];
        this.speedExplicitlySet = !!saved.speedExplicitlySet;
        this.speedMult = this.speedExplicitlySet ? (saved.speedMult ?? 1) : 2;
        this.autoCycle = saved.autoCycle ?? true;
        this.mode = saved.mode === 'usv30' ? 'usv30' : 'ai_random';
        this.familyFilter = saved.familyFilter ?? 'random';
        this.faultFilter = saved.faultFilter ?? 'none';
        this.intensity = saved.intensity ?? 0.55;
        this.landGuardEnabled = typeof saved.landGuardEnabled === 'boolean' ? saved.landGuardEnabled : true;
        this.chartHazardEnabled = typeof saved.chartHazardEnabled === 'boolean' ? saved.chartHazardEnabled : true;
        this.perceptionMode = saved.perceptionMode === 'off' || saved.perceptionMode === 'nmea' ? saved.perceptionMode : 'raw_plots';
        // Protocol v4.1: upgrade live supervisor to real OpenSeaMap chart mode by default
        this.chartMode = typeof saved.chartMode === 'boolean' ? saved.chartMode : true;
        if (this.chartMode && this.mode !== 'usv30') this.mode = 'chart';
        this.chartAreaId = getCuratedBundleById(saved.chartAreaId)?.id ?? saved.chartAreaId ?? 'zhoushan';
        this.voyageScale = saved.voyageScale === 'short' || saved.voyageScale === 'long' ? saved.voyageScale : 'normal';
        this.preferSeamarks = typeof saved.preferSeamarks === 'boolean' ? saved.preferSeamarks : true;
        if (!getCuratedBundleById(this.chartAreaId)) this.chartAreaId = 'zhoushan';
        if (saved.aisConfig) {
          this.aisProvider = saved.aisConfig.provider === 'off' ? 'off' : 'pelyr';
          this.aisApiKey = typeof saved.aisConfig.apiKey === 'string' ? saved.aisConfig.apiKey : '';
          this.aisBboxRadiusKm = Math.max(3, Math.min(25, Number(saved.aisConfig.bboxRadiusKm) || 9));
        }
        this.resultsLog = (saved.resultsLog ?? []).slice(0, 30);
        this.sessionStats = saved.sessionStats ?? this.sessionStats;
        this.recentSpecs = saved.recentSpecs ?? [];
        this.spec = saved.currentSpec ?? null;
      }
    } catch { /* fresh boot */ }
    try {
      const cache = await this.ctx.storage.get('live3dAisCache');
      if (cache) this.aisPoller.loadFromStorage(cache);
    } catch { /* optional */ }
    // Bounded wait on cold boot only; never let a busy trainer DO stall live supervisor boot / WS handshake.
    await Promise.race([this.refreshChampion(true), new Promise<void>((r) => setTimeout(r, 1800))]);
    if (this.mode === 'chart' && (this.chartMode || !this.spec?.chart_meta)) {
      await this.loadChartScenario(this.chartAreaId);
    } else if (this.spec) {
      await this.loadScenario(this.spec, false);
    } else {
      await this.loadNextAiScenario('init');
    }
    this.ensureAisPolling(true);
  }

  private async persistControl(): Promise<void> {
    try {
      await this.ctx.storage.put('live3dState', {
        manualFaults: this.manualFaults, speedMult: this.speedMult, speedExplicitlySet: this.speedExplicitlySet,
        autoCycle: this.autoCycle, mode: this.mode,
        familyFilter: this.familyFilter, faultFilter: this.faultFilter, intensity: this.intensity,
        perceptionMode: this.perceptionMode,
        chartMode: this.chartMode, chartAreaId: this.chartAreaId,
        voyageScale: this.voyageScale, preferSeamarks: this.preferSeamarks,
        landGuardEnabled: this.landGuardEnabled, chartHazardEnabled: this.chartHazardEnabled,
        aisConfig: { provider: this.aisProvider, apiKey: this.aisApiKey, bboxRadiusKm: this.aisBboxRadiusKm },
        resultsLog: this.resultsLog.slice(0, 30), sessionStats: this.sessionStats,
        recentSpecs: this.recentSpecs.slice(0, 20), currentSpec: this.spec,
      });
    } catch { /* non-fatal */ }
  }

  private async refreshChampion(force = false): Promise<void> {
    if (this.geneFetchInFlight) return;
    if (!force && Date.now() - this.championFetchedAt < 5000) return;
    this.geneFetchInFlight = true;
    try {
      const ns = this.env.TRAINER;
      const stub = ns.get(ns.idFromName('global-rsi-trainer'));
      const resp = await stub.fetch('https://internal/status', { signal: AbortSignal.timeout(4000) });
      if (resp.ok) {
        const st: any = await resp.json();
        if (st.champion && typeof st.champion === 'object') {
          this.championGene = { ...st.champion };
          this.rsiGenCompleted = st.gen_completed ?? 0;
          this.rsiUpdatedAt = st.updated_at ?? new Date().toISOString();
          if (Array.isArray(st.fam_weights) && st.fam_weights.length === FAMILIES.length) {
            this.famWeights = st.fam_weights.map(Number);
          }
        }
      }
    } catch { /* keep last known champion */ }
    finally {
      this.championFetchedAt = Date.now();
      this.geneFetchInFlight = false;
    }
  }

  private pickFamily(rng: RNG): string {
    if (this.familyFilter !== 'random' && (FAMILIES as readonly string[]).includes(this.familyFilter)) {
      return this.familyFilter;
    }
    const sum = this.famWeights.reduce((a, b) => a + b, 0) || 1;
    let x = rng.next() * sum;
    for (let i = 0; i < this.famWeights.length; i++) { x -= this.famWeights[i]; if (x <= 0) return FAMILIES[i]; }
    return FAMILIES[FAMILIES.length - 1];
  }

  private makeAiSpec(): Spec {
    const seed = Math.floor(Math.random() * 79_000_000) + 10_000_000;
    const rng = new RNG(seed ^ 0x9e3779b9);
    const fam = this.pickFamily(rng);
    const base = generateScenario(fam, seed, { tag: 'live3d_ai', gen: this.rsiGenCompleted });
    let sc: Spec = this.intensity >= 0.1
      ? mutateScenario(base, seed + 29, this.intensity, 'adversarial')
      : base;
    if (this.faultFilter !== 'none' && (ALL_FAULTS as string[]).includes(this.faultFilter)) {
      const extra = makeFault(rng, this.faultFilter as any, rng.range(12, 36), sc.duration_s - 15, Math.floor(rng.next() * 999));
      sc.scheduled_faults = (sc.scheduled_faults ?? []).filter((f: any) => f.type !== this.faultFilter).concat(extra);
    }
    sc.id = `ai3d-${fam}-${seed}-${Math.floor(Math.random() * 900 + 100)}`;
    sc.lineage = { seed, gen: this.rsiGenCompleted, tag: `live3d_ai:${this.faultFilter !== 'none' ? this.faultFilter : 'free'}` };
    return sc;
  }

  private loadChartScenario(areaId: string, opts?: { voyageScale?: VoyageScale; preferSeamarks?: boolean }): Promise<void> {
    const bundle = getCuratedBundleById(areaId) || CURATED_CHARTS[0];
    this.chartAreaId = bundle.id;
    if (opts?.voyageScale) this.voyageScale = opts.voyageScale;
    if (typeof opts?.preferSeamarks === 'boolean') this.preferSeamarks = opts.preferSeamarks;
    this.chartRouteCounter += 1;
    const seed = 20260000 + ((this.chartRouteCounter * 7919 + 137) % 780000);
    const sc = buildRealChartScenario(bundle, seed, { simTraffic: true, voyageScale: this.voyageScale, preferSeamarks: this.preferSeamarks });
    this.mode = 'chart';
    this.chartMode = true;
    return this.loadScenario(sc, true);
  }

  private async loadNextAiScenario(reason: string): Promise<void> {
    if (this.mode === 'chart' || this.chartMode) {
      await this.loadChartScenario(this.chartAreaId);
      return;
    }
    if (this.mode === 'usv30') {
      const idx = Math.floor(Math.random() * BENCHMARK_SCENARIOS.length);
      await this.loadScenario(BENCHMARK_SCENARIOS[idx], true);
      return;
    }
    const sc = this.makeAiSpec();
    await this.loadScenario(sc, true);
    void reason;
  }

  private async loadScenario(sc: any, saveRecent = true): Promise<void> {
    const mySeq = ++this.loadSeq;
    // Use cached champion gene immediately and refresh asynchronously. The global trainer DO runs long
    // synchronous WASM batches; awaiting /status here used to freeze chart switches and live control for tens of seconds.
    if (this.championFetchedAt === 0 || (this.useLatestChampion && Date.now() - this.championFetchedAt > 15000)) {
      void this.refreshChampion(false);
    }
    if (mySeq !== this.loadSeq) return;
    const appliedGene: Gene = this.useLatestChampion ? { ...this.championGene } : { ...(this.championGene || baseGene()) };
    const appliedConfig = fullLabConfig(appliedGene);
    if (this.mode === 'chart' || sc.family === 'open_seamap_chart') sc.duration_s = 3600;
    const origin = { lat: sc.origin.lat_deg, lon: sc.origin.lon_deg };
    const wgsOrigin = { lat_deg: sc.origin.lat_deg, lon_deg: sc.origin.lon_deg };
    const br = this.getBridge();
    br.request({
      type: 'reset',
      origin: [origin.lat, origin.lon],
      waypoints: sc.waypoints.map((w: any) => {
        const g = nedToWgs84({ north_m: w.north_m, east_m: w.east_m }, wgsOrigin);
        return [g.lat_deg, g.lon_deg];
      }),
      no_go: sc.no_go_zones.map((p: any) => p.vertices.map((v: any) => {
        const g = nedToWgs84({ north_m: v.north_m, east_m: v.east_m }, wgsOrigin);
        return [g.lat_deg, g.lon_deg];
      })),
      cruise_speed_ms: sc.target_speed_ms,
      config: { ...appliedConfig, wp_capture_m: 50, wp_pass_margin_m: 35, loiter_enter_m: 60, final_direct_bearing_m: 110 },
      policy: policyBlockFromGene(appliedGene),
      ...(this.perceptionMode !== 'off'
        ? { perception: { mode: this.perceptionMode, gate_m: DEFAULT_PERCEPTION.gate_m, max_age_ms: DEFAULT_PERCEPTION.max_age_ms, vel_window_ms: DEFAULT_PERCEPTION.vel_window_ms } }
        : {}),
    });

    this.spec = sc;
    this.chartPolysKey = '';
    this.baseVisibilityNm = scenarioVisibilityNm(sc);
    this.currentVisibilityNm = this.baseVisibilityNm;
    this.legSpeedProfile = Array.isArray(sc.chart_meta?.leg_speed_profile_ms)
      ? sc.chart_meta.leg_speed_profile_ms.slice()
      : computeLegSpeedProfile({ north_m: sc.ownship_init.north_m, east_m: sc.ownship_init.east_m }, sc.waypoints, this.chartObstaclePolys());
    this.currentCruiseSpeedMs = sc.target_speed_ms ?? 4.0;
    const seedNum = sc.id.split('').reduce((h: number, ch: string) => ((h * 31) + ch.charCodeAt(0)) >>> 0, 7);
    this.hazardEngine = (sc.family === 'open_seamap_chart' || this.mode === 'chart') ? new ChartHazardEngine(seedNum, this.intensity) : null;
    this.lastManualHazardResult = null;
    if (saveRecent) {
      this.recentSpecs = [sc, ...this.recentSpecs.filter((s) => s.id !== sc.id)].slice(0, 20);
    }
    this.mockRudderHold = false;
    this.gustUntilMs = 0;
    const sensors = new SensorSuite(2026 + sc.id.length * 17);
    this.sim = {
      sc, appliedGene, appliedConfig,
      state: createInitialSimState({
        north_m: sc.ownship_init.north_m, east_m: sc.ownship_init.east_m,
        heading_rad: sc.ownship_init.heading_rad, speed_ms: sc.ownship_init.speed_ms,
      }),
      targets: cloneTargets(sc),
      sensors, obs: null as any,
      percGen: this.perceptionMode !== 'off' ? new RawPlotGenerator(2026 + sc.id.length * 17 + 7919, { ...DEFAULT_PERCEPTION, mode: this.perceptionMode }, br) : null,
      percMode: this.perceptionMode,
      lastResp: {
        desired_heading_deg: (sc.ownship_init.heading_rad * RAD2DEG) % 360, desired_speed_ms: sc.target_speed_ms,
        rudder_deg: 0, thrust_pct: 50, behavior: 'v3_pure_los_crab', l4_state: 'CRUISE', rule: null,
        risk: 'NORMAL', xte_m: 0, wp_index: 0, plan_min_d: 9999, objectives: { waypoint: 0, speed: 0, cpa: 0, colregs: 0, fuel: 0, smooth: 0 },
        explanation: 'initialized with latest RSI champion gene',
      },
      lastCmd: { rudder_cmd_rad: 0, thrust_cmd: 0.5 },
      ownTrail: [{ north_m: sc.ownship_init.north_m, east_m: sc.ownship_init.east_m }] as any[],
      estTrail: [{ north_m: sc.ownship_init.north_m, east_m: sc.ownship_init.east_m }] as any[],
      tgtTrails: new Map<string, any[]>(),
      minRange: Infinity, maxXte: 0, collisions: 0, fenceBreaches: 0, groundings: 0,
      solidPolys: sc.no_go_zones.map((z: any) => ({ vertices: z.vertices, solid: z.solid !== false })) as ChartObstaclePoly[],
      shipContacts: new Set<string>(), fenceContacts: new Set<string>(), wasGrounding: false, landGuardActive: false,
      activeWaypoints: sc.waypoints.map((w: any) => ({ north_m: w.north_m, east_m: w.east_m })),
      routeStartNed: { north_m: sc.ownship_init.north_m, east_m: sc.ownship_init.east_m },
      voyageLeg: 1, legStartedAtMs: Date.now(), collisionSet: new Set<string>(),
      collisionEventSeq: 0, alarmEventSeq: 0, lastCollisionName: '', hullTouchIds: [] as string[],
      minHullGap: Infinity, hullGapNow: Infinity, groundedNow: false, fenceInsideNames: [] as string[],
      rules: new Set<string>(), failsafeEver: false,
      stepIdx: 0, completed: false, resultSent: false, completedAtMs: 0, owedSim: 0, lastRealMs: Date.now(),
    };
    this.sim.obs = sensors.observe(this.sim.state, this.sim.targets, sc.env, sc.origin, this.activeCombinedFaults(), DEFAULT_DT_S);
    await this.persistControl();
    this.broadcastNow();
  }

  private activeCombinedFaults(): any[] {
    const base = this.sim?.sc.scheduled_faults ?? [];
    const manual = this.manualFaults.map((ft, i) => ({
      id: `manual-${ft}-${i}`, type: ft, label: MANUAL_FAULT_META[ft]?.label ?? ft,
      enabled: true, start_time_s: 0, duration_s: null, value: MANUAL_FAULT_META[ft]?.value,
    }));
    const dyn = this.hazardEngine && this.sim ? this.hazardEngine.activeFaults(this.sim.state.sim_time_s) : [];
    return [...base, ...manual, ...dyn];
  }

  private chartObstaclePolys(): ChartObstaclePoly[] {
    if (this.chartPolysKey === (this.spec?.id ?? '') && this.chartPolysCache.length) return this.chartPolysCache;
    this.chartPolysCache = (this.spec?.no_go_zones ?? []).map((z: any) => ({
      id: z.id, name: z.name ?? z.id, chart_kind: z.chart_kind ?? 'land', height_m: z.height_m ?? 10,
      solid: z.solid !== false, vertices: z.vertices,
    }));
    this.chartPolysKey = this.spec?.id ?? '';
    return this.chartPolysCache;
  }

  private ownMotion() {
    const st = this.sim.state;
    return { north_m: st.north_m, east_m: st.east_m, heading_rad: st.heading_rad, sog_ms: st.sog_ms || 3.2 };
  }

  private applyHazardResults(results: TriggerResult[]): void {
    for (const r of results) {
      if (!r.ok || !r.targetsToAdd.length) continue;
      for (const t of r.targetsToAdd) this.sim.targets.push(t);
    }
  }

  private injectHazardNow(templateId: string): void {
    if (!this.sim || !this.spec) return;
    if (!this.hazardEngine) {
      this.hazardEngine = new ChartHazardEngine(Math.floor(Math.random() * 1_000_000) + 17, this.intensity);
    }
    this.hazardEngine.setIntensity(this.intensity);
    const polys = this.chartObstaclePolys();
    const solidPolys = polys.filter((p) => p.solid !== false);
    const res = this.hazardEngine.trigger(templateId, this.sim.state.sim_time_s, this.ownMotion(), this.sim.targets, solidPolys, polys, true);
    this.applyHazardResults([res]);
    this.lastManualHazardResult = { ok: res.ok, ...(res.reason ? { reason: res.reason } : {}), ...(res.event ? { name: res.event.name } : {}), at_sim_s: Number(this.sim.state.sim_time_s.toFixed(1)) };
    this.broadcastNow();
  }

  private rustEstNed(): { north_m: number; east_m: number } {
    const st = this.sim.state;
    const lat0 = this.sim.sc.origin.lat_deg, lon0 = this.sim.sc.origin.lon_deg;
    const r = this.sim.lastResp;
    return {
      north_m: Number.isFinite(r.est_lat) ? (r.est_lat - lat0) * 111320 : st.north_m,
      east_m: Number.isFinite(r.est_lon) ? (r.est_lon - lon0) * 111320 * Math.cos(lat0 * DEG2RAD) : st.east_m,
    };
  }

  private buildSnapshot(activeFaults: string[]) {
    const { state, targets, obs, lastResp, sc, ownTrail, tgtTrails, lastCmd } = this.sim;
    const fsm_state = this.mockRudderHold ? 'REMOTE'
      : lastResp.failsafe || activeFaults.includes('link_loss') ? 'EMERGENCY'
      : lastResp.gnss_spoofed || !obs.gnss_valid || activeFaults.length > 0 || state.rudder_saturated ? 'DEGRADED' : 'AUTO';
    const desHdgDeg = lastResp.desired_heading_deg ?? (state.heading_rad * RAD2DEG);
    const desired_heading_rad = (((desHdgDeg % 360) + 360) % 360) * DEG2RAD;

    const ownL = DEFAULT_VESSEL_PARAMS.length_m, ownB = DEFAULT_VESSEL_PARAMS.beam_m;
    const mappedTargets = targets.map((t: any, idx: number) => {
      const cpa = computeCpaTcpa(
        { north_m: state.north_m, east_m: state.east_m }, state.heading_rad, state.sog_ms, state.cog_rad,
        t.id, t.name, { north_m: t.north_m, east_m: t.east_m }, t.heading_rad, t.speed_ms, 120, 55, !!t.engaged_fishing,
      );
      const obsTrack = obs.ais_tracks.find((o: any) => o.id === t.id);
      const kind = t.kind ?? (t.behavior === 'anchored' ? 'anchored' : t.length_m >= 26 ? 'cargo' : idx % 2 === 1 ? 'workboat' : 'small');
      const hullGap = shipHullGapM(state.north_m, state.east_m, state.heading_rad, ownL, ownB, t.north_m, t.east_m, t.heading_rad, t.length_m || 30, t.beam_m || 8);
      let riskLvl = cpa.risk_level;
      if (hullGap <= 1.5 || (cpa.range_m < 70 && cpa.tcpa_s > -15) || (cpa.cpa_m <= 55 && cpa.tcpa_s >= 0 && cpa.tcpa_s < 180)) riskLvl = 'danger';
      else if (riskLvl !== 'danger' && (cpa.cpa_m <= 120 || cpa.range_m < 130) && cpa.tcpa_s >= -10 && cpa.tcpa_s < 240) riskLvl = 'caution';
      return {
        id: t.id, mmsi: obsTrack?.mmsi ?? t.mmsi, name: t.name, kind,
        north_m: t.north_m, east_m: t.east_m, heading_rad: t.heading_rad, speed_ms: t.speed_ms,
        length_m: t.length_m, beam_m: t.beam_m, ais_active: t.ais_active,
        mmsi_jumped: obsTrack?.mmsi_jumped, source: obsTrack?.source ?? 'ais',
        cpa_m: cpa.cpa_m, tcpa_s: cpa.tcpa_s, range_m: cpa.range_m, risk_level: riskLvl, hull_gap_m: Number(hullGap.toFixed(1)),
        trail: tgtTrails.get(t.id) ?? [],
        ais_msg_type: obsTrack?.ais_msg_type, ais_nav_status: obsTrack?.ais_nav_status ?? t.nav_status,
        radar_rcs: obsTrack?.radar_rcs ?? t.radar_rcs, radar_echo_strength: obsTrack?.radar_echo_strength,
        radar_clutter_spread_m: obsTrack?.radar_clutter_spread_m, radar_intermittent: obsTrack?.radar_intermittent,
        engaged_fishing: obsTrack?.engaged_fishing ?? t.engaged_fishing, array_count: t.array_count,
      };
    });
    for (const o of obs.ais_tracks) {
      if (o.is_ghost) {
        mappedTargets.push({
          id: o.id, mmsi: o.mmsi, name: o.name, kind: 'small',
          north_m: o.north_m, east_m: o.east_m, heading_rad: o.heading_rad, speed_ms: o.speed_ms,
          length_m: 14, beam_m: 4, ais_active: true, is_ghost: true, mmsi_jumped: false, source: 'ghost',
          cpa_m: 80, tcpa_s: 32, range_m: Math.hypot(o.north_m - state.north_m, o.east_m - state.east_m),
          risk_level: 'caution', trail: [],
        });
      }
    }

    // Merge real AIS vessels (projected from latest live reports) into 3D scene and 2D chart
    const nowMs = Date.now();
    const allRealAis: LiveAisProjected[] = this.aisPoller.getSnapshot(sc.origin.lat_deg, sc.origin.lon_deg, this.aisBboxRadiusKm, nowMs);
    const realAisFor3d = allRealAis.filter((v) => Math.hypot(v.north_m - state.north_m, v.east_m - state.east_m) <= 6000);
    let minRealAisRange = Infinity;
    for (const v of realAisFor3d) {
      const cpa = computeCpaTcpa(
        { north_m: state.north_m, east_m: state.east_m }, state.heading_rad, state.sog_ms, state.cog_rad,
        `real_ais_${v.mmsi}`, v.name, { north_m: v.north_m, east_m: v.east_m }, v.cog_deg * DEG2RAD, v.sog_ms, 120, 55, v.is_fishing,
      );
      if (cpa.range_m < minRealAisRange) minRealAisRange = cpa.range_m;
      const kind3d = v.is_fishing ? 'wooden_fishing' : (v.ship_type >= 60 && v.ship_type < 90) ? 'cargo' : 'workboat';
      const rHullGap = shipHullGapM(state.north_m, state.east_m, state.heading_rad, ownL, ownB, v.north_m, v.east_m, v.heading_deg * DEG2RAD, Math.max(10, v.length_m), Math.max(3.5, v.beam_m));
      let rRisk = cpa.risk_level;
      if (rHullGap <= 1.5 || (cpa.range_m < 70 && cpa.tcpa_s > -15)) rRisk = 'danger';
      mappedTargets.push({
        id: `real_ais_${v.mmsi}`, mmsi: v.mmsi, name: v.name, kind: kind3d,
        north_m: v.north_m, east_m: v.east_m, heading_rad: v.heading_deg * DEG2RAD, speed_ms: v.sog_ms,
        length_m: Math.max(10, Math.min(170, v.length_m)), beam_m: Math.max(3.5, Math.min(26, v.beam_m)), ais_active: true,
        source: 'real_ais', real_ais: true, ais_age_s: v.age_s, is_dr: v.is_dr, ship_type: v.ship_type,
        cpa_m: cpa.cpa_m, tcpa_s: cpa.tcpa_s, range_m: cpa.range_m, risk_level: rRisk, hull_gap_m: Number(rHullGap.toFixed(1)), trail: [],
      } as any);
    }
    const realAisInView = allRealAis.filter((v) => Math.abs(v.north_m) <= this.aisBboxRadiusKm * 1000 && Math.abs(v.east_m) <= this.aisBboxRadiusKm * 1000);
    const aisStatus = this.aisPoller.status(
      this.aisProvider, this.effectiveAisKey(), this.aisBboxRadiusKm,
      realAisInView.length, realAisInView.filter((v) => v.is_dr).length, nowMs,
    );
    const activeWps: any[] = this.sim.activeWaypoints ?? sc.waypoints;
    const wpIndexNow = Math.min(Number(lastResp.wp_index ?? 0), Math.max(0, activeWps.length - 1));
    const curWp = activeWps[wpIndexNow] ?? { north_m: state.north_m, east_m: state.east_m };
    const wpDistM = Math.hypot(curWp.north_m - state.north_m, curWp.east_m - state.east_m);
    const wpBearingDeg = normDegLocal(Math.atan2(curWp.east_m - state.east_m, curWp.north_m - state.north_m) * RAD2DEG);
    const dangerTargets = mappedTargets.filter((t: any) => !t.is_ghost && t.risk_level === 'danger').sort((a: any, b: any) => a.range_m - b.range_m);
    const collisionNow = (this.sim.hullTouchIds?.length ?? 0) > 0;
    const alarms: Array<{ level: string; kind: string; text: string }> = [];
    if (collisionNow) {
      const names = mappedTargets.filter((t: any) => (this.sim.hullTouchIds || []).includes(t.id)).slice(0, 2).map((t: any) => t.name || t.id).join('、');
      alarms.push({ level: 'critical', kind: 'collision', text: `碰撞警报：本船正与 ${names || this.sim.lastCollisionName || '目标船'} 发生船体碰撞！（累计碰撞 ${this.sim.collisions} 次）` });
    }
    if (this.sim.groundedNow) alarms.push({ level: 'critical', kind: 'grounding', text: `触礁/搁浅警报：船体接触岛屿岸线！（累计搁浅 ${this.sim.groundings} 次）` });
    if ((this.sim.fenceInsideNames?.length ?? 0) > 0) alarms.push({ level: 'warning', kind: 'fence', text: `禁航区越界告警：本船进入 ${this.sim.fenceInsideNames.slice(0, 2).join('、')}` });
    if (dangerTargets.length > 0) {
      const top = dangerTargets.slice(0, 3).map((t: any) => `${t.name || t.id}（实距 ${t.range_m.toFixed(0)}m / CPA ${t.cpa_m.toFixed(0)}m / TCPA ${Math.max(0, t.tcpa_s).toFixed(0)}s）`).join('；');
      alarms.push({ level: 'warning', kind: 'cpa', text: `碰撞危险预警：${top}` });
    }
    if (this.hazardEngine) {
      for (const ev of this.hazardEngine.stats(state.sim_time_s, this.chartHazardEnabled).active_events.slice(0, 2)) {
        alarms.push({
          level: 'warning', kind: 'hazard_inject',
          text: `动态注入局面生效中：${ev.name}${ev.first_tcpa_s != null ? `（首船 TCPA ${ev.first_tcpa_s}s / DCPA ${ev.first_dcpa_m}m / 初始净距 ${ev.min_spawn_clear_m}m）` : ''}`,
        });
      }
    }
    if (this.currentVisibilityNm < 1.2) {
      alarms.push({ level: 'warning', kind: 'visibility', text: `浓雾低能见度（${this.currentVisibilityNm.toFixed(2)} 海里）：光电/视觉通道失效，转入雷达/AIS 避碰` });
    }
    if (this.sim.landGuardActive) alarms.push({ level: 'info', kind: 'guard', text: `防搁浅护栏介入中：正转向深水安全水域` });
    const evidenceZh = `${this.sim.landGuardActive ? '[防搁浅护栏介入] ' : ''}航次 ${this.sim.voyageLeg} · 目标 WP ${wpIndexNow + 1}/${activeWps.length}（距 ${wpDistM.toFixed(0)}m）· 指令航向 ${desHdgDeg.toFixed(1)}° / 航速 ${(lastResp.desired_speed_ms ?? 0).toFixed(2)} m/s · 规划最小净距 ${(lastResp.plan_min_d ?? 999).toFixed(0)} m`;
    const minR = this.sim.minRange === Infinity ? 999 : this.sim.minRange;
    const pc = sc.pass_criteria;
    if (lastResp.rule) this.sim.rules.add(lastResp.rule);
    const ruleCitedLive = pc.expected_rule ? Array.from(this.sim.rules as Set<string>).some((r) => String(r).includes(pc.expected_rule)) : true;
    const passNow = this.sim.collisions === 0 && this.sim.fenceBreaches === 0 && minR >= pc.min_cpa_m && ruleCitedLive && (!pc.require_failsafe_trigger || !!this.sim.failsafeEver);

    const estNed = this.rustEstNed();
    const realTargets = mappedTargets.filter((t: any) => !t.is_ghost);
    const closestT = realTargets.reduce((best: any, t: any) => (!best || (t.cpa_m < best.cpa_m && t.tcpa_s > 0)) ? t : best, null as any);
    const mtById = new Map<string, any>(mappedTargets.map((m: any) => [m.id, m]));
    const chartTargets = this.sim.targets.map((t: any) => {
      const mt = mtById.get(t.id);
      return { ...t, cpa_m: mt?.cpa_m, tcpa_s: mt?.tcpa_s, range_m: mt?.range_m, risk_level: mt?.risk_level ?? 'safe', hull_gap_m: mt?.hull_gap_m, trail: tgtTrails.get(t.id) ?? [] };
    });
    const chartDecision = {
      mode: lastResp.failsafe ? 'FAILSAFE_HOLD' : (lastResp.gnss_spoofed || !obs.gnss_valid) ? 'DEAD_RECKONING' : (lastResp.risk === 'CRITICAL' || lastResp.risk === 'WARNING') ? 'COLREGS_AVOID' : 'AUTO_WP',
      desired_heading_rad,
      desired_speed_ms: lastResp.desired_speed_ms ?? sc.target_speed_ms,
      active_rule: lastResp.rule ?? 'COLREGs Rule 5 · 正常航行',
      evidence_summary: evidenceZh,
      xte_m: lastResp.xte_m ?? 0,
      wp_index: lastResp.wp_index ?? 0,
      closest_cpa_m: closestT ? closestT.cpa_m : 9999,
      closest_tcpa_s: closestT ? closestT.tcpa_s : 0,
      closest_target_id: closestT ? closestT.id : null,
      command: { rudder_cmd_rad: lastCmd.rudder_cmd_rad, thrust_cmd: lastCmd.thrust_cmd },
      est_north_m: estNed.north_m, est_east_m: estNed.east_m,
    };

    const scenarioCatalog = [this.spec, ...this.recentSpecs.filter((s) => s.id !== this.spec?.id)].filter(Boolean).slice(0, 21).map(briefSpec);
    const fusedTracks = (Array.isArray(lastResp.perc_fused) ? lastResp.perc_fused : []).map((t: any, i: number) => {
      const lat0 = sc.origin.lat_deg, lon0 = sc.origin.lon_deg;
      const north = (Number(t.lat ?? lat0) - lat0) * 111320;
      const east = (Number(t.lon ?? lon0) - lon0) * 111320 * Math.cos(lat0 * DEG2RAD);
      const hdg = Number(t.cog_deg ?? 0) * DEG2RAD;
      return {
        id: `fused-${i}-${t.mmsi || ''}`, north_m: north, east_m: east,
        speed_ms: Number(t.sog_ms ?? 0), heading_rad: hdg,
        source: t.source ?? 'radar', mmsi: t.mmsi ?? 0,
      };
    });

    return {
      chart: {
        origin: sc.origin, obs, simState: state, decision: chartDecision, targets: chartTargets,
        est_trail: this.sim.estTrail, depth_m: obs.depth_m ?? null,
        real_ais: realAisInView.map((v) => ({ ...v })), fused_tracks: fusedTracks,
      },
      snapshot: {
        schema_version: '1.0',
        sim_time_s: state.sim_time_s, fsm_state,
        behavior: lastResp.behavior ?? 'RUST_HELM',
        colreg_rule: lastResp.rule ?? 'COLREGs Rule 5 · 持续瞭望',
        evidence_summary: evidenceZh,
        desired_heading_rad, xte_m: lastResp.xte_m ?? 0,
        closest_cpa_m: lastResp.closest_cpa_m ?? 9999, closest_tcpa_s: lastResp.closest_tcpa_s ?? 0, closest_target_id: null,
        ownship: {
          north_m: state.north_m, east_m: state.east_m, down_m: state.down_m,
          heading_rad: state.heading_rad, pitch_rad: state.pitch_rad, roll_rad: state.roll_rad,
          yaw_rate_rads: state.yaw_rate_rads, sog_ms: state.sog_ms, cog_rad: state.cog_rad, stw_ms: state.stw_ms,
          rudder_actual_rad: state.rudder_actual_rad,
          rudder_cmd_rad: this.mockRudderHold ? 20 * DEG2RAD : lastCmd.rudder_cmd_rad,
          thrust_actual: state.thrust_actual, thrust_cmd: lastCmd.thrust_cmd,
          current_n_ms: state.current_n_ms, current_e_ms: state.current_e_ms,
        },
        actuator: {
          rudder_cmd_rad: this.mockRudderHold ? 20 * DEG2RAD : lastCmd.rudder_cmd_rad,
          thrust_cmd: lastCmd.thrust_cmd,
          limited: !!lastResp.limited || state.rudder_saturated,
          limit_reason: lastResp.limited ? (lastResp.limit_reason || 'L0_LIMIT') : (state.rudder_saturated ? 'RUDDER_SAT' : null),
        },
        obs: {
          gnss_valid: obs.gnss_valid, gnss_north_m: obs.gnss_north_m, gnss_east_m: obs.gnss_east_m,
          compass_heading_rad: obs.compass_heading_rad, radar_valid: obs.radar_valid,
          ais_valid: !activeFaults.includes('ais_silence'), link_ok: obs.link_ok, active_faults: activeFaults,
        },
        env: sc.env, own_trail: ownTrail.slice(-360), waypoints: activeWps,
        no_go_zones: sc.no_go_zones, targets: mappedTargets,
        chart_info: sc.chart_meta ? { ...sc.chart_meta, mode: 'open_seamap', land_guard_active: !!this.sim.landGuardActive } : null,
      },
      rust: lastResp,
      meta: {
        scenario_id: sc.id, scenario_name: sc.name, duration_s: sc.duration_s,
        family: sc.family ?? sc.category, model: sc.model, tag: sc.lineage?.tag ?? 'live',
        min_cpa_m: pc.min_cpa_m, max_xte_m: pc.max_xte_m, expected_rule: pc.expected_rule ?? null,
        speed_mult: this.speedMult, auto_cycle: this.autoCycle, paused: this.paused, completed: this.sim.completed,
        manual_faults: this.manualFaults, mock_rudder_hold: this.mockRudderHold, pass_now: passNow, rule_cited_live: ruleCitedLive,
        mode: this.mode, family_filter: this.familyFilter, fault_filter: this.faultFilter, intensity: this.intensity,
        use_latest_champion: this.useLatestChampion,
        applied_gene: this.sim.appliedGene,
        perception: {
          mode: this.sim.percMode ?? 'off',
          fused_count: lastResp.perc_tracks ?? fusedTracks.length,
          raw_count: lastResp.perc_raw ?? 0,
          bad_sentences: lastResp.perc_sentences_bad ?? 0,
          fused_tracks: fusedTracks.slice(0, 24),
        },
        champion_gene: this.championGene,
        rsi_gen_completed: this.rsiGenCompleted,
        rsi_updated_at: this.rsiUpdatedAt,
        champion_is_latest: JSON.stringify(this.sim.appliedGene) === JSON.stringify(this.championGene),
        viewers: this.clients.size,
        session_stats: this.sessionStats,
        live: {
          min_range_m: Number(minR.toFixed(1)), max_xte_m: Number(this.sim.maxXte.toFixed(1)),
          collisions: this.sim.collisions, fence_breaches: this.sim.fenceBreaches,
          groundings: this.sim.groundings, land_guard_count: this.landGuardCount, land_guard_active: !!this.sim.landGuardActive,
          collision_now: collisionNow, collision_event_seq: this.sim.collisionEventSeq ?? 0, alarm_event_seq: this.sim.alarmEventSeq ?? 0,
          last_collision_name: this.sim.lastCollisionName ?? '',
          min_hull_gap_m: Number.isFinite(this.sim.minHullGap) ? Number(this.sim.minHullGap.toFixed(1)) : null,
          hull_gap_now_m: Number.isFinite(this.sim.hullGapNow) ? Number(this.sim.hullGapNow.toFixed(1)) : null,
          grounded_now: !!this.sim.groundedNow, danger_count: dangerTargets.length, alarms,
          last_collision_age_s: this.sim.lastCollisionMs ? Math.max(0, Number(((nowMs - this.sim.lastCollisionMs) / 1000).toFixed(1))) : null,
        },
        voyage: {
          leg_no: this.sim.voyageLeg ?? 1, wp_count: activeWps.length, wp_index: wpIndexNow, wp_index_raw: lastResp.wp_index ?? 0,
          target_wp_north_m: Number(curWp.north_m.toFixed(1)), target_wp_east_m: Number(curWp.east_m.toFixed(1)),
          target_wp_dist_m: Number(wpDistM.toFixed(1)), target_wp_bearing_deg: Number(wpBearingDeg.toFixed(1)),
          xte_m: lastResp.xte_m ?? 0, waypoints: activeWps,
        },
        chart_mode: this.chartMode && this.mode === 'chart',
        land_guard_enabled: this.landGuardEnabled,
        visibility_nm: Number(this.currentVisibilityNm.toFixed(2)),
        cruise_speed_ms: Number(this.currentCruiseSpeedMs.toFixed(2)),
        hazard_injection: this.hazardEngine
          ? { ...this.hazardEngine.stats(state.sim_time_s, this.chartHazardEnabled), last_manual_result: this.lastManualHazardResult, templates: HAZARD_TEMPLATES }
          : { enabled: this.chartHazardEnabled, intensity: this.intensity, injected_total: 0, rejected_total: 0, next_auto_in_s: null, active_events: [], recent_events: [], templates: HAZARD_TEMPLATES, last_manual_result: this.lastManualHazardResult },
        chart_area_id: this.chartAreaId,
        voyage_plan: this.spec?.chart_meta?.voyage_plan ?? null,
        voyage_scale: this.voyageScale,
        prefer_seamarks: this.preferSeamarks,
        chart_areas: CURATED_CHARTS.map((b) => ({ id: b.id, name: b.name, description: b.description, center: b.center })),
        ais_live: { ...aisStatus, min_real_ais_range_m: minRealAisRange === Infinity ? null : Number(minRealAisRange.toFixed(1)) },
      },
      catalog: scenarioCatalog,
      live_results: this.resultsLog.slice(0, 15),
    };
  }

  private frameSeq = 0;
  private lastGeoKey = '';
  private fullGeoTicksLeft = 5;
  private lastBroadcastMs = 0;
  private lastCatalogSpecId = '';
  private lastCatalogSentMs = 0;

  /** Force immediate broadcast (scenario switch / explicit user action / initial join). */
  private broadcastNow(): void {
    this.lastBroadcastMs = 0;
    this.broadcastFrame(true);
  }

  private broadcastFrame(force = false): void {
    if (this.clients.size === 0 || !this.sim || !this.sim.obs) return;
    const nowMs = Date.now();
    // Cap periodic broadcast at ~5 Hz to bound CPU/JSON cost and outbound bandwidth per viewer.
    if (!force && nowMs - this.lastBroadcastMs < 190) return;
    this.lastBroadcastMs = nowMs;

    const activeFaults = getActiveFaults(this.activeCombinedFaults(), this.sim.state.sim_time_s).map((f: any) => f.type);
    const frame = this.buildSnapshot(activeFaults) as any;
    this.frameSeq++;
    const gk = `${this.spec?.id}:${this.spec?.no_go_zones?.length ?? 0}:${this.chartAreaId}:${this.mode}`;
    if (gk !== this.lastGeoKey) { this.lastGeoKey = gk; this.fullGeoTicksLeft = 2; }

    // 424 KB scenario catalog (21 full briefSpecs incl. polygons) must NEVER ride every periodic frame.
    // Send on forced/scenario change (or 60s refresh). New WS clients also get full catalog in their initial join frame.
    const sendCatalog = force || this.lastCatalogSpecId !== String(this.spec?.id) || nowMs - this.lastCatalogSentMs > 60000;
    if (sendCatalog) { this.lastCatalogSpecId = String(this.spec?.id); this.lastCatalogSentMs = nowMs; }
    else delete frame.catalog;
    if (!force && this.frameSeq % 10 !== 1) delete frame.live_results;

    if (this.fullGeoTicksLeft > 0 || this.frameSeq % 10 === 1) {
      this.fullGeoTicksLeft = Math.max(0, this.fullGeoTicksLeft - 1);
      this.broadcast({ type: 'frame', ...frame });
      return;
    }
    // Static chart geometry (30-55KB) sent periodically; clients retain previous copy.
    const slimChartInfo = frame.snapshot?.chart_info ? { ...frame.snapshot.chart_info, seamarks: undefined } : frame.snapshot?.chart_info;
    const slimSnap = { ...frame.snapshot, no_go_zones: undefined, chart_info: slimChartInfo };
    this.broadcast({ type: 'frame', ...frame, snapshot: slimSnap });
  }

  private broadcast(obj: any): void {
    if (this.clients.size === 0) return;
    const text = JSON.stringify(obj);
    for (const ws of this.clients) {
      try { ws.send(text); } catch { this.clients.delete(ws); }
    }
  }

  private finishScenario(): void {
    const { state, sc } = this.sim;
    const minR = this.sim.minRange === Infinity ? 999 : Number(this.sim.minRange.toFixed(1));
    const maxX = Number(this.sim.maxXte.toFixed(1));
    const finalWp = sc.waypoints[sc.waypoints.length - 1];
    const finalWpReached = finalWp ? Math.hypot(finalWp.north_m - state.north_m, finalWp.east_m - state.east_m) < 60 : true;
    const pc = sc.pass_criteria;
    const expectedRule = pc.expected_rule ?? null;
    if (this.sim.lastResp.rule) this.sim.rules.add(this.sim.lastResp.rule);
    const rulesArr = Array.from(this.sim.rules) as string[];
    const ruleCited = expectedRule ? rulesArr.some((r) => r.includes(expectedRule)) : true;
    const passCollision = !pc.require_no_collision || this.sim.collisions === 0;
    const passFence = !pc.require_no_fence_breach || this.sim.fenceBreaches === 0;
    const passFailsafe = !pc.require_failsafe_trigger || this.sim.failsafeEver;
    const passXte = maxX <= pc.max_xte_m;
    const nativePass = passCollision && passFence && passXte && minR >= pc.min_cpa_m * 0.65 && passFailsafe;
    const safetyPass = passCollision && passFence && minR >= pc.min_cpa_m && ruleCited && passFailsafe;
    const result = {
      scenario_id: sc.id, scenario_name: sc.name, family: sc.family ?? sc.category,
      sim_time_s: Number(state.sim_time_s.toFixed(1)), min_range_m: minR, max_xte_m: maxX,
      collisions: this.sim.collisions, fence_breaches: this.sim.fenceBreaches,
      native_pass: nativePass, safety_pass: safetyPass, final_wp_reached: finalWpReached, rules: rulesArr,
      champion_gen: this.rsiGenCompleted, final_direct_bearing_m: this.sim.appliedGene.final_direct_bearing_m,
      ts: new Date().toISOString(),
    };
    this.resultsLog = [result, ...this.resultsLog].slice(0, 30);
    this.sessionStats.episodes += 1;
    if (safetyPass) this.sessionStats.safetyPass += 1;
    if (finalWpReached) this.sessionStats.goalPass += 1;
    this.sim.resultSent = true;
    this.sim.completedAtMs = Date.now();
    this.broadcast({ type: 'result', result });
    void this.persistControl();
  }

  private startLoop(): void {
    if (this.timer != null) return;
    this.timer = setInterval(() => {
      if (this.ticking || this.clients.size === 0) return;
      this.ticking = true;
      this.tick().catch(() => { /* keep loop alive */ }).finally(() => { this.ticking = false; });
    }, 100);
    // 30s watchdog alarm to revive loop if isolate was reset
    this.ctx.storage.setAlarm(Date.now() + 30000).catch(() => {});
  }

  private stopLoop(): void {
    if (this.timer != null) { clearInterval(this.timer); this.timer = null; }
  }

  async alarm(): Promise<void> {
    await this.boot();
    if (this.clients.size > 0) {
      this.startLoop();
      await this.ctx.storage.setAlarm(Date.now() + 30000);
    }
  }

  private effectiveAisKey(): string {
    return (typeof this.env?.AIS_API_KEY === 'string' && this.env.AIS_API_KEY) || this.aisApiKey || '';
  }

  private ensureAisPolling(force = false): void {
    if (this.aisProvider === 'off' || !this.effectiveAisKey() || this.aisPollInFlight) return;
    if (!force && Date.now() - this.aisPollTimerRealMs < 8000) return;
    this.aisPollTimerRealMs = Date.now();
    this.aisPollInFlight = true;
    const sc = this.spec;
    const centerLat = sc?.origin.lat_deg ?? 29.79;
    const centerLon = sc?.origin.lon_deg ?? 122.20;
    this.aisPoller.pollIfDue({
      provider: this.aisProvider, apiKey: this.effectiveAisKey(),
      centerLat, centerLon, radiusKm: this.aisBboxRadiusKm, force,
    }).then((changed) => {
      if (changed) {
        void this.ctx.storage.put('live3dAisCache', this.aisPoller.exportForStorage()).catch(() => {});
        this.broadcastFrame();
      }
    }).catch(() => {}).finally(() => { this.aisPollInFlight = false; });
  }

  private async tick(): Promise<void> {
    if (!this.sim) return;
    const now = Date.now();
    this.ensureAisPolling(false);
    const dtReal = Math.min(0.25, Math.max(0, (now - this.sim.lastRealMs) / 1000));
    this.sim.lastRealMs = now;

    // Periodically refresh champion metadata for HUD display (non-blocking failure)
    if (now - this.championFetchedAt > 15000) void this.refreshChampion(false);

    if (this.sim.completed) {
      if (this.autoCycle && !this.paused && now - this.sim.completedAtMs > 4000) {
        await this.loadNextAiScenario('auto_new_random');
        return;
      }
      this.broadcastFrame();
      return;
    }

    if (!this.paused) {
      this.sim.owedSim = Math.min(0.4, this.sim.owedSim + dtReal * this.speedMult);
      const dt = DEFAULT_DT_S;
      const br = this.getBridge();
      while (this.sim.owedSim >= dt - 1e-9) {
        this.sim.owedSim -= dt;
        this.sim.stepIdx += 1;
        const gustOn = now < this.gustUntilMs;
        const envNow = gustOn
          ? { ...this.spec!.env, current_speed_ms: 1.3, current_dir_rad: 90 * DEG2RAD, wind_speed_ms: this.spec!.env.wind_speed_ms + 8 }
          : this.spec!.env;
        const combined = this.activeCombinedFaults();
        const active = getActiveFaults(combined, this.sim.state.sim_time_s);
        const actFault = extractActuatorFaults(active, this.sim.state.rudder_actual_rad);
        const obs = this.sim.sensors.observe(this.sim.state, this.sim.targets, envNow, this.spec!.origin, combined, dt);
        this.sim.obs = obs;

        if (this.sim.stepIdx % 5 === 0) {
          const observations = obs.ais_tracks.map((trk: any) => {
            const g = nedToWgs84({ north_m: trk.north_m, east_m: trk.east_m }, this.spec!.origin);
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
          const stepReq: Record<string, unknown> = {
            type: 'step',
            ts_ms: Math.round(obs.sim_time_s * 1000),
            dt_s: 0.1,
            link_ok: obs.link_ok,
            cruise_speed_ms: this.currentCruiseSpeedMs,
            voyage_wp_capture_m: 85,
            visibility_nm: this.currentVisibilityNm,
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
          const realAisNearby = this.aisPoller.getSnapshot(this.spec!.origin.lat_deg, this.spec!.origin.lon_deg, this.aisBboxRadiusKm)
            .filter((v) => Math.hypot(v.north_m - this.sim!.state.north_m, v.east_m - this.sim!.state.east_m) < 8000)
            .slice(0, 45);
          if (this.sim.percGen) {
            const pp = this.sim.percGen.sample(this.sim.state, this.sim.targets, { ...this.spec, visibility_nm: this.currentVisibilityNm }, obs, 0.1, br);
            if (this.sim.percMode === 'nmea') {
              const lines = pp.ioLines.slice();
              for (const v of realAisNearby) {
                const enc = br.request({ type: 'encode_ais_vdm', mmsi: v.mmsi, lat: v.disp_lat, lon: v.disp_lon, sog_ms: v.sog_ms, cog_deg: v.cog_deg, heading_deg: v.heading_deg, nav_status: v.nav_status });
                if (enc?.vdm) lines.push(enc.vdm);
                if (enc?.n2k && this.sim.stepIdx % 10 === 0) lines.push(enc.n2k);
              }
              stepReq.io_lines = lines;
            } else {
              const realAisPlots = realAisNearby.map((v) => ({
                kind: 'ais', mmsi: v.mmsi, lat: v.disp_lat, lon: v.disp_lon,
                sog_ms: v.sog_ms, cog_deg: v.cog_deg, heading_deg: v.heading_deg,
                is_fishing: v.is_fishing, confidence: 0.97,
              }));
              stepReq.raw_plots = pp.rawPlots.concat(realAisPlots);
            }
          } else {
            for (const v of realAisNearby) {
              (stepReq.observations as any[]).push({
                source: 'ais', mmsi: v.mmsi, lat: v.disp_lat, lon: v.disp_lon, sog_ms: v.sog_ms,
                cog_deg: v.cog_deg, heading_deg: v.heading_deg, is_fishing: v.is_fishing, nav_status: v.nav_status, confidence: 0.97,
              });
            }
          }
          const resp = br.request(stepReq);
          if (resp.ok) this.sim.lastResp = resp;
        }

        let cmd = this.mockRudderHold
          ? { rudder_cmd_rad: 20 * DEG2RAD, thrust_cmd: 0.55 }
          : this.sim.lastResp.failsafe
            ? { rudder_cmd_rad: 0, thrust_cmd: 0 }
            : { rudder_cmd_rad: (this.sim.lastResp.rudder_deg ?? 0) * DEG2RAD, thrust_cmd: Math.max(0, (this.sim.lastResp.thrust_pct ?? 50) / 100) };

        // Terminal anti-grounding helm interlock (physical plant boundary): prevents crossing solid islands
        const solidPolys: ChartObstaclePoly[] = this.sim.solidPolys || [];
        let landGuardNow = false;
        if (solidPolys.length && !this.mockRudderHold && this.landGuardEnabled) {
          const st = this.sim.state;
          const clearAhead = (offDeg: number) => {
            const h = st.heading_rad + offDeg * DEG2RAD;
            const maxD = Math.min(240, Math.max(120, (st.sog_ms || 3) * 28));
            for (let d = 10; d <= maxD; d += 10) {
              const p = { north_m: st.north_m + Math.cos(h) * d, east_m: st.east_m + Math.sin(h) * d };
              if (minLandClearance(p, solidPolys, true) < 20) return d - 10;
            }
            return 999; // clear to horizon (must NOT return maxD=90 < trigger threshold 95 which caused permanent rudder lock!)
          };
          const c0 = clearAhead(0);
          if (c0 < 70) {
            landGuardNow = true;
            const desDeg = Number(this.sim.lastResp?.desired_heading_deg ?? (st.heading_rad * RAD2DEG));
            const curDeg = normDegLocal(st.heading_rad * RAD2DEG);
            const offsets = [0, 10, -10, 20, -20, 35, -35, 50, -50, 70, -70, 95, -95, 125, -125, 155, -155, 180];
            let bestOff = 0, bestScore = -1e9;
            for (const off of offsets) {
              const c = clearAhead(off);
              const candHdg = normDegLocal(curDeg + off);
              const routeAlignPenalty = Math.abs(angDiffDegLocal(candHdg, desDeg));
              const score = Math.min(c, 220) * 2 - routeAlignPenalty * 1.5 - Math.abs(off) * 0.4;
              if (score > bestScore) { bestScore = score; bestOff = off; }
            }
            cmd = { rudder_cmd_rad: Math.max(-26, Math.min(26, bestOff)) * DEG2RAD, thrust_cmd: c0 < 32 ? 0.15 : 0.35 };
          }
        }
        if (landGuardNow && !this.sim.landGuardActive) this.landGuardCount += 1;
        this.sim.landGuardActive = landGuardNow;
        this.sim.lastCmd = cmd;

        if (this.sim.lastResp.failsafe) this.sim.failsafeEver = true;
        if (this.sim.stepIdx % 10 === 0) {
          if (this.sim.lastResp.rule) this.sim.rules.add(this.sim.lastResp.rule);
          const ax = Math.abs(this.sim.lastResp.xte_m ?? 0);
          if (ax > this.sim.maxXte) this.sim.maxXte = ax;
          for (const t of this.sim.targets) {
            const rng = Math.hypot(t.north_m - this.sim.state.north_m, t.east_m - this.sim.state.east_m);
            if (rng < this.sim.minRange) this.sim.minRange = rng;
          }
          for (const poly of this.spec!.no_go_zones) {
            const inside = pointInPolygon({ north_m: this.sim.state.north_m, east_m: this.sim.state.east_m }, poly.vertices);
            if (inside && !this.sim.fenceContacts.has(poly.id)) { this.sim.fenceBreaches++; this.sim.fenceContacts.add(poly.id); }
            else if (!inside) this.sim.fenceContacts.delete(poly.id);
          }
        }
        if (this.sim.stepIdx % 50 === 0) {
          this.sim.ownTrail.push({ north_m: this.sim.state.north_m, east_m: this.sim.state.east_m });
          if (this.sim.ownTrail.length > 600) this.sim.ownTrail.shift();
          this.sim.estTrail.push(this.rustEstNed());
          if (this.sim.estTrail.length > 600) this.sim.estTrail.shift();
          for (const t of this.sim.targets) {
            const tr = this.sim.tgtTrails.get(t.id) ?? [];
            tr.push({ north_m: t.north_m, east_m: t.east_m });
            if (tr.length > 120) tr.shift();
            this.sim.tgtTrails.set(t.id, tr);
          }
        }

        this.sim.state = stepHydrodynamics(this.sim.state, cmd, this.spec!.model, envNow, dt, undefined, actFault);
        // Non-penetrable solid land/reef grounding resolution (hull cannot sail through islands)
        if (this.sim.solidPolys.length) {
          const gr = resolveSolidGrounding(this.sim.state.north_m, this.sim.state.east_m, this.sim.solidPolys, 6);
          if (gr.grounded) {
            this.sim.state.north_m = gr.north;
            this.sim.state.east_m = gr.east;
            this.sim.state.u_stw_ms *= 0.3;
            this.sim.state.v_stw_ms *= 0.3;
            this.sim.state.vn_sog_ms *= 0.3;
            this.sim.state.ve_sog_ms *= 0.3;
            this.sim.state.sog_ms = Math.hypot(this.sim.state.vn_sog_ms, this.sim.state.ve_sog_ms);
            this.sim.state.thrust_actual *= 0.4;
            if (!this.sim.wasGrounding) { this.sim.groundings += 1; this.sim.alarmEventSeq += 1; }
            this.sim.wasGrounding = true;
          } else {
            this.sim.wasGrounding = false;
          }
          this.sim.groundedNow = !!gr.grounded;
        }
        stepTargets(this.sim.targets, dt, { north_m: this.sim.state.north_m, east_m: this.sim.state.east_m });

        // 10 Hz capsule hull-to-hull collision detection (accounts for actual vessel length/beam, not fixed 14m point distance)
        if (this.sim.stepIdx % 5 === 0) {
          const ownL = DEFAULT_VESSEL_PARAMS.length_m, ownB = DEFAULT_VESSEL_PARAMS.beam_m;
          const cs: Set<string> = this.sim.collisionSet;
          let hullGapNow = Infinity;
          const touchIds: string[] = [];
          const checkOne = (id: string, name: string, tn: number, te: number, thdg: number, tl: number, tb: number) => {
            const gap = shipHullGapM(this.sim.state.north_m, this.sim.state.east_m, this.sim.state.heading_rad, ownL, ownB, tn, te, thdg, tl, tb);
            if (gap < hullGapNow) hullGapNow = gap;
            if (gap < this.sim.minHullGap) this.sim.minHullGap = gap;
            if (gap <= 0.8) {
              touchIds.push(id);
              if (!cs.has(id)) {
                this.sim.collisions += 1;
                this.sim.collisionEventSeq += 1;
                this.sim.alarmEventSeq += 1;
                this.sim.lastCollisionName = name; this.sim.lastCollisionMs = now;
              }
              cs.add(id);
            } else if (gap > 6) {
              cs.delete(id);
            }
          };
          for (const t of this.sim.targets) {
            if (Math.hypot(t.north_m - this.sim.state.north_m, t.east_m - this.sim.state.east_m) > 600) { this.sim.collisionSet.delete(t.id); continue; }
            checkOne(t.id, t.name || t.id, t.north_m, t.east_m, t.heading_rad, t.length_m || 30, t.beam_m || 8);
          }
          this.sim.hullGapNow = hullGapNow;
          this.sim.hullTouchIds = touchIds;

          // Smooth per-leg voyage speed profile update (4 m/s default -> tighter in narrow clearance legs)
          const wpRawIdx = Math.max(0, Math.round(Number(this.sim.lastResp?.wp_index ?? 0)));
          const targetCruise = this.legSpeedProfile.length
            ? this.legSpeedProfile[Math.min(this.legSpeedProfile.length - 1, wpRawIdx)]
            : (this.spec.target_speed_ms ?? 4.0);
          this.currentCruiseSpeedMs = Number((this.currentCruiseSpeedMs + Math.max(-0.06, Math.min(0.06, targetCruise - this.currentCruiseSpeedMs))).toFixed(3));

          // 2 Hz dynamic hazard injection & target lifecycle management (during ongoing voyage)
          if (this.hazardEngine && this.sim.stepIdx % 25 === 0 && !this.sim.completed) {
            const simT = this.sim.state.sim_time_s;
            const polys = this.chartObstaclePolys();
            const solidOnly = polys.filter((p) => p.solid !== false);
            const om = this.ownMotion();
            this.hazardEngine.setIntensity(this.intensity);
            const expired = this.hazardEngine.pruneExpired(simT, om, this.sim.targets);
            if (expired.length) {
              const rm = new Set(expired);
              this.sim.targets = this.sim.targets.filter((t: any) => !rm.has(t.id));
            }
            const autoRes = this.hazardEngine.updateAuto(simT, om, this.sim.targets, solidOnly, polys, this.chartHazardEnabled && this.mode === 'chart');
            this.applyHazardResults(autoRes);
            this.currentVisibilityNm = this.hazardEngine.visibilityNm(this.baseVisibilityNm, simT);
          } else if (this.hazardEngine && this.sim.stepIdx % 25 === 0) {
            this.currentVisibilityNm = this.hazardEngine.visibilityNm(this.baseVisibilityNm, this.sim.state.sim_time_s);
          }

          // 2 Hz fence & round-trip voyage continuation
          if (this.sim.stepIdx % 50 === 0) {
            this.sim.fenceInsideNames = (this.spec.no_go_zones || [])
              .filter((poly: any) => pointInPolygon({ north_m: this.sim.state.north_m, east_m: this.sim.state.east_m }, poly.vertices))
              .map((poly: any) => poly.name || poly.id);
          }
          const awps: any[] = this.sim.activeWaypoints || [];
          const lastWp = awps[awps.length - 1];
          if (lastWp && awps.length > 0) {
            const wpi = this.sim.lastResp?.wp_index ?? 0;
            const dLast = Math.hypot(lastWp.north_m - this.sim.state.north_m, lastWp.east_m - this.sim.state.east_m);
            if (wpi >= awps.length - 1 && dLast < 115 && now - this.sim.legStartedAtMs > 15000) {
              const cont = this.mode === 'chart' || this.spec.family === 'open_seamap_chart'
                ? planContinuationRoute(this.sim.state, awps, this.sim.routeStartNed, this.chartObstaclePolys(), Math.round(now))
                : {
                    waypoints: [...awps.slice(0, -1).reverse(), { north_m: this.sim.routeStartNed.north_m, east_m: this.sim.routeStartNed.east_m }]
                      .filter((p: any) => Math.hypot(p.north_m - this.sim.state.north_m, p.east_m - this.sim.state.east_m) > 50),
                  };
              const nextWps = cont.waypoints.length ? cont.waypoints : [{ north_m: this.sim.routeStartNed.north_m, east_m: this.sim.routeStartNed.east_m }];
              this.legSpeedProfile = computeLegSpeedProfile(this.sim.state, nextWps, this.chartObstaclePolys());
              const pairs = nextWps.map((w: any) => {
                const g = nedToWgs84({ north_m: w.north_m, east_m: w.east_m }, { lat_deg: sc_origin_lat(this.spec), lon_deg: sc_origin_lon(this.spec) });
                return [g.lat_deg, g.lon_deg];
              });
              br.request({ type: 'set_route', waypoints: pairs, cruise_speed_ms: this.legSpeedProfile[0] ?? this.spec.target_speed_ms });
              this.sim.activeWaypoints = nextWps.map((w: any) => ({ north_m: w.north_m, east_m: w.east_m }));
              this.sim.voyageLeg += 1;
              this.sim.legStartedAtMs = now;
            }
          }
        }

        if (this.sim.state.sim_time_s >= this.spec!.duration_s) {
          this.sim.completed = true;
          this.finishScenario();
          break;
        }
      }
    }
    this.broadcastFrame();
  }

  private handleControl(msg: any): void {
    switch (msg.type) {
      case 'next_random':
        if (this.mode === 'chart' || this.chartMode) {
          if (typeof msg.chartAreaId === 'string' && getCuratedBundleById(msg.chartAreaId)) this.chartAreaId = msg.chartAreaId;
          if (typeof msg.intensity === 'number') this.intensity = Math.max(0, Math.min(1, msg.intensity));
          if (typeof msg.hazardInjection === 'boolean') this.chartHazardEnabled = msg.hazardInjection;
          if (msg.voyageScale === 'short' || msg.voyageScale === 'normal' || msg.voyageScale === 'long') this.voyageScale = msg.voyageScale;
          if (typeof msg.preferSeamarks === 'boolean') this.preferSeamarks = msg.preferSeamarks;
          void this.persistControl();
          void this.loadChartScenario(this.chartAreaId, { voyageScale: this.voyageScale, preferSeamarks: this.preferSeamarks });
          break;
        }
        if (typeof msg.family === 'string') this.familyFilter = msg.family;
        if (typeof msg.fault === 'string') this.faultFilter = msg.fault;
        if (typeof msg.intensity === 'number') this.intensity = Math.max(0, Math.min(1, msg.intensity));
        void this.loadNextAiScenario('manual_next');
        break;
      case 'plan_voyage': {
        if (typeof msg.chartAreaId === 'string' && getCuratedBundleById(msg.chartAreaId)) this.chartAreaId = msg.chartAreaId;
        if (msg.voyageScale === 'short' || msg.voyageScale === 'normal' || msg.voyageScale === 'long') this.voyageScale = msg.voyageScale;
        if (typeof msg.preferSeamarks === 'boolean') this.preferSeamarks = msg.preferSeamarks;
        if (typeof msg.intensity === 'number') this.intensity = Math.max(0, Math.min(1, msg.intensity));
        if (this.paused) this.paused = false;
        this.mode = 'chart';
        this.chartMode = true;
        void this.persistControl();
        void this.loadChartScenario(this.chartAreaId, { voyageScale: this.voyageScale, preferSeamarks: this.preferSeamarks });
        break;
      }
      case 'set_live_options':
        if (typeof msg.chartHazardEnabled === 'boolean') this.chartHazardEnabled = msg.chartHazardEnabled;
        if (typeof msg.landGuardEnabled === 'boolean') this.landGuardEnabled = msg.landGuardEnabled;
        if (msg.chartHazardEnabled !== undefined || msg.landGuardEnabled !== undefined) {
          if (typeof msg.intensity === 'number') this.intensity = Math.max(0, Math.min(1, msg.intensity));
          void this.persistControl();
          this.broadcastNow();
          if (!msg.mode) break;
        }
        if (msg.mode === 'chart' || msg.mode === 'ai_random' || msg.mode === 'usv30') {
          this.mode = msg.mode;
          this.chartMode = msg.mode === 'chart';
          if (typeof msg.chartAreaId === 'string' && getCuratedBundleById(msg.chartAreaId)) this.chartAreaId = msg.chartAreaId;
          if (msg.mode === 'ai_random') this.autoCycle = true;
          void this.persistControl();
          if (msg.mode === 'chart' && (msg.immediate !== false || this.spec?.family !== 'open_seamap_chart' || (this.chartAreaId && this.spec?.chart_meta?.area_id !== this.chartAreaId))) {
            void this.loadChartScenario(this.chartAreaId);
            break;
          }
          if (msg.mode === 'ai_random' && msg.immediate) void this.loadNextAiScenario('mode_switch');
        }
        if (typeof msg.chartAreaId === 'string' && getCuratedBundleById(msg.chartAreaId) && msg.chartAreaId !== this.chartAreaId) {
          this.chartAreaId = msg.chartAreaId;
          if (this.mode === 'chart' || msg.immediateChart) { void this.loadChartScenario(this.chartAreaId); break; }
        }
        if (typeof msg.family === 'string') this.familyFilter = msg.family;
        if (typeof msg.fault === 'string') this.faultFilter = msg.fault;
        if (typeof msg.intensity === 'number') this.intensity = Math.max(0, Math.min(1, msg.intensity));
        if (typeof msg.useLatestChampion === 'boolean') this.useLatestChampion = msg.useLatestChampion;
        if (typeof msg.autoCycle === 'boolean') this.autoCycle = msg.autoCycle;
        if (msg.aisProvider === 'pelyr' || msg.aisProvider === 'off') {
          this.aisProvider = msg.aisProvider;
          if (this.aisProvider === 'pelyr') this.ensureAisPolling(true);
        }
        let percChanged = false;
        if (msg.perceptionMode === 'off' || msg.perceptionMode === 'raw_plots' || msg.perceptionMode === 'nmea') {
          if (msg.perceptionMode !== this.perceptionMode) { this.perceptionMode = msg.perceptionMode; percChanged = true; }
        }
        void this.persistControl();
        if (percChanged && this.spec) { void this.loadScenario(this.spec, false); break; }
        this.broadcastNow();
        break;
      case 'set_ais_config': {
        if (msg.provider === 'pelyr' || msg.provider === 'off') this.aisProvider = msg.provider;
        if (msg.clearKey === true) { this.aisApiKey = ''; }
        else if (typeof msg.apiKey === 'string' && msg.apiKey.trim()) this.aisApiKey = msg.apiKey.trim();
        if (Number.isFinite(Number(msg.bboxRadiusKm))) this.aisBboxRadiusKm = Math.max(3, Math.min(25, Number(msg.bboxRadiusKm)));
        void this.persistControl();
        this.ensureAisPolling(true);
        this.broadcastNow();
        break;
      }
      case 'apply_latest_champion':
        // Reload current scenario from t=0 with the latest promoted champion gene
        if (this.spec) void this.loadScenario(this.spec, false);
        break;
      case 'select_scenario': {
        if (typeof msg.id !== 'string') break;
        const found = this.recentSpecs.find((s) => s.id === msg.id) ?? (this.spec?.id === msg.id ? this.spec : null);
        const b = found ?? BENCHMARK_SCENARIOS.find((s: any) => s.id === msg.id);
        if (b) void this.loadScenario(b, false);
        break;
      }
      case 'reset':
        if (this.spec) void this.loadScenario(this.spec, false);
        break;
      case 'toggle_pause':
        this.paused = !this.paused;
        if (this.sim) this.sim.lastRealMs = Date.now();
        break;
      case 'set_speed':
        this.speedExplicitlySet = true;
        this.speedMult = Math.max(0.25, Math.min(16, Number(msg.value) || 1));
        void this.persistControl();
        break;
      case 'set_faults':
        if (Array.isArray(msg.faults)) this.manualFaults = msg.faults.filter((f: any) => typeof f === 'string' && f in MANUAL_FAULT_META);
        break;
      case 'inject_hazard':
        if (typeof msg.templateId === 'string') {
          if (this.paused) this.paused = false;
          this.injectHazardNow(msg.templateId);
        }
        break;
      case 'restart_isolate':
        // Operational lever: cleanly abort this Live3D DO isolate so the next connection boots the latest deployed code.
        for (const c of Array.from(this.clients)) { try { (c as any).close(1000, 'restart'); } catch { /* ignore */ } }
        this.clients.clear();
        this.stopLoop();
        this.ctx.abort();
        break;
      case 'gust':
        this.gustUntilMs = Date.now() + 8000;
        break;
      case 'toggle_mock_rudder':
        this.mockRudderHold = !this.mockRudderHold;
        this.paused = false;
        break;
      case 'set_auto':
        this.autoCycle = !!msg.value;
        void this.persistControl();
        break;
    }
  }

  async fetch(req: Request): Promise<Response> {
    const url = new URL(req.url);
    if (url.pathname === '/ws') {
      if (req.headers.get('Upgrade')?.toLowerCase() !== 'websocket') return new Response('expected websocket', { status: 426 });
      await this.boot();
      const pair = new WebSocketPair();
      const [client, server] = [pair[0], pair[1]];
      server.accept();
      this.clients.add(server);
      if (!this.speedExplicitlySet) this.speedMult = 2;
      server.addEventListener('message', (ev: MessageEvent) => {
        try { this.handleControl(JSON.parse(String(ev.data))); } catch { /* ignore */ }
      });
      const drop = () => {
        this.clients.delete(server);
        if (this.clients.size === 0) this.stopLoop();
      };
      server.addEventListener('close', drop);
      server.addEventListener('error', drop);
      this.startLoop();
      try {
        // Per-client initial snapshot always carries full catalog + full geometry for instant UI hydration.
        const activeFaults = getActiveFaults(this.activeCombinedFaults(), this.sim.state.sim_time_s).map((f: any) => f.type);
        server.send(JSON.stringify({ type: 'frame', ...this.buildSnapshot(activeFaults) }));
        this.fullGeoTicksLeft = Math.max(this.fullGeoTicksLeft, 2);
      } catch { /* ignore */ }
      return new Response(null, { status: 101, webSocket: client });
    }
    if (url.pathname === '/load-spec' && req.method === 'POST') {
      await this.boot();
      const body: any = await req.json();
      if (body?.scenario && Array.isArray(body.scenario.waypoints)) {
        this.mode = 'ai_random';
        await this.loadScenario(body.scenario as Spec, true);
      } else if (body?.random) {
        this.mode = 'ai_random';
        if (typeof body.family === 'string') this.familyFilter = body.family;
        if (typeof body.fault === 'string') this.faultFilter = body.fault;
        if (typeof body.intensity === 'number') this.intensity = Math.max(0, Math.min(1, body.intensity));
        await this.loadNextAiScenario('api_random');
      }
      return Response.json({ ok: true, scenario_id: this.spec?.id });
    }
    if (url.pathname === '/ais-config' && req.method === 'POST') {
      await this.boot();
      const body: any = await req.json().catch(() => ({}));
      if (body.provider === 'pelyr' || body.provider === 'off') this.aisProvider = body.provider;
      if (body.clearKey === true) this.aisApiKey = '';
      else if (typeof body.apiKey === 'string' && body.apiKey.trim()) this.aisApiKey = body.apiKey.trim();
      if (Number.isFinite(Number(body.bboxRadiusKm))) this.aisBboxRadiusKm = Math.max(3, Math.min(25, Number(body.bboxRadiusKm)));
      await this.persistControl();
      this.ensureAisPolling(true);
      return Response.json({ ok: true, configured: this.effectiveAisKey().length > 0, provider: this.aisProvider, bbox_radius_km: this.aisBboxRadiusKm });
    }
    if (url.pathname === '/load-chart' && req.method === 'POST') {
      await this.boot();
      const body: any = await req.json().catch(() => ({}));
      if (typeof body.area_id === 'string') this.chartAreaId = body.area_id;
      await this.loadChartScenario(this.chartAreaId);
      return Response.json({ ok: true, scenario_id: this.spec?.id, scenario_name: this.spec?.name, chart_mode: this.mode === 'chart' });
    }
    if (url.pathname === '/status') {
      await this.boot();
      return Response.json({
        ok: true, viewers: this.clients.size, scenario_id: this.spec?.id, scenario_name: this.spec?.name,
        mode: this.mode, auto_cycle: this.autoCycle, rsi_gen_completed: this.rsiGenCompleted, perception_mode: this.perceptionMode,
        champion_gene: this.championGene, session_stats: this.sessionStats, results: this.resultsLog.slice(0, 20),
      });
    }
    return new Response('not found', { status: 404 });
  }
}
