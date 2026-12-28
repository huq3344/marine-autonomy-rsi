import React, { useEffect, useRef, useState } from 'react';
import { Twin3DSpeedView as Twin3DView } from './Twin3DSpeedView';
import { OpenChartMap } from './OpenChartMap';
import { NauticalChartCanvas } from '@usv/components/NauticalChartCanvas';

import type {
  AutopilotDecision,
  EnvState,
  FaultType,
  NedPoint,
  NoGoPolygon,
  SensorObservation,
  SimState,
  TargetState,
  Wgs84Coord,
} from '@usv/sim/types';
import type { Twin3DSnapshot } from '@usv/twin3d/contract';

interface ChartPack {
  origin: Wgs84Coord;
  obs: SensorObservation;
  simState: SimState;
  decision: AutopilotDecision;
  targets: TargetState[];
  est_trail: NedPoint[];
  depth_m: number | null;
  real_ais?: any[];
  fused_tracks?: any[];
}

type ViewMode = 'open_split' | 'openchart' | 'split' | 'chart' | 'twin3d';

interface RustPack {
  desired_heading_deg: number;
  desired_speed_ms: number;
  rudder_deg: number;
  thrust_pct: number;
  limited: boolean;
  limit_reason: string;
  behavior: string;
  l4_state: string;
  rule: string | null;
  risk: string;
  plan_min_d: number;
  xte_m: number;
  wp_index: number;
  gnss_spoofed: boolean;
  failsafe: boolean;
  explanation: string;
  objectives: { waypoint: number; speed: number; cpa: number; colregs: number; fuel: number; smooth: number };
  shield_intervention_count?: number;
  shield_using_baseline?: boolean;
  shield_reason?: string;
}

interface MetaInfo {
  scenario_id: string;
  scenario_name: string;
  duration_s: number;
  min_cpa_m: number;
  max_xte_m: number;
  expected_rule: string | null;
  speed_mult: number;
  auto_cycle: boolean;
  paused: boolean;
  completed: boolean;
  manual_faults: FaultType[];
  mock_rudder_hold: boolean;
  pass_now: boolean;
  rule_cited_live: boolean;
  live: {
    min_range_m: number; max_xte_m: number; collisions: number; fence_breaches: number;
    groundings?: number; land_guard_count?: number; land_guard_active?: boolean;
    collision_now?: boolean; collision_event_seq?: number; alarm_event_seq?: number;
    last_collision_name?: string; last_collision_age_s?: number | null;
    min_hull_gap_m?: number | null; hull_gap_now_m?: number | null; grounded_now?: boolean;
    danger_count?: number; alarms?: Array<{ level: string; kind: string; text: string }>;
  };
  voyage?: {
    leg_no: number; wp_count: number; wp_index: number; wp_index_raw: number;
    target_wp_north_m: number; target_wp_east_m: number; target_wp_dist_m: number;
    target_wp_bearing_deg: number; xte_m: number; waypoints: Array<{ north_m: number; east_m: number }>;
  };
  perception?: { mode: string; fused_count: number; raw_count: number; bad_sentences: number; fused_tracks?: any[] };
  family?: string; model?: string; tag?: string;
  mode?: 'ai_random' | 'usv30' | 'chart';
  chart_mode?: boolean;
  chart_area_id?: string;
  chart_areas?: Array<{ id: string; name: string; description?: string }>;
  ais_live?: {
    provider: 'off' | 'pelyr'; configured: boolean; enabled: boolean; connected: boolean;
    state: string; status_text: string; bbox_radius_km: number; last_poll_at: string | null;
    next_poll_at: string | null; last_http_status: number | null; vessels_cached: number;
    vessels_in_view: number; dr_count: number; attribution: string; min_real_ais_range_m?: number | null;
  };
  family_filter?: string; fault_filter?: string; intensity?: number;
  land_guard_enabled?: boolean; visibility_nm?: number; cruise_speed_ms?: number;
  hazard_injection?: {
    enabled?: boolean; intensity?: number; injected_total?: number; rejected_total?: number;
    next_auto_in_s?: number | null; last_reject_reason?: string;
    active_events?: Array<{ id: string; name: string; kind: string; first_tcpa_s?: number; first_dcpa_m?: number; target_count?: number }>;
    recent_events?: Array<{ id: string; name: string; started_sim_s: number; target_count: number; manual: boolean; first_tcpa_s?: number; first_dcpa_m?: number; note?: string }>;
    templates?: Array<{ id: string; name: string; kind: string; description: string }>;
    last_manual_result?: { ok: boolean; reason?: string; name?: string; at_sim_s?: number } | null;
  };
  voyage_plan?: {
    seed: number; scale: string; origin_name: string; dest_name: string; origin_label: string;
    waypoint_names: string[]; total_distance_km: number; eta_min: number; min_clearance_m: number;
    via_seamarks_count: number;
    legs: Array<{ index: number; from_name: string; to_name: string; distance_m: number; cruise_speed_ms: number; min_clearance_m: number }>;
    planner: string;
  } | null;
  voyage_scale?: string; prefer_seamarks?: boolean;
  use_latest_champion?: boolean; viewers?: number;
  applied_gene?: Record<string, number | string>;
  champion_gene?: Record<string, number | string>;
  rsi_gen_completed?: number; rsi_updated_at?: string; champion_is_latest?: boolean;
  session_stats?: { episodes: number; safetyPass: number; goalPass: number };
}

interface ResultMsg {
  scenario_id: string;
  scenario_name: string;
  sim_time_s: number;
  min_range_m: number;
  max_xte_m: number;
  collisions: number;
  fence_breaches: number;
  native_pass: boolean;
  safety_pass: boolean;
  final_wp_reached: boolean;
  rules: string[];
  family?: string; final_wp_reached?: boolean; final_direct_bearing_m?: number;
}


const FAMILIES_META = [
  ['R1_track_env', 'R1 开阔循迹/流风'], ['R2_colregs_single', 'R2 单船 COLREGs'], ['R3_multi_ship', 'R3 多船密集交叉'],
  ['R4_narrow_channel', 'R4 狭窄航道/禁航'], ['R5_fishing_farm', 'R5 渔区/养殖障碍'], ['R6_sensor_act_fault', 'R6 传感器/执行器故障'],
  ['R7_adversarial_turn', 'R7 非合作机动对抗'], ['R8_fog_high_sea', 'R8 浓雾/恶劣海况'], ['R9_mmg_mismatch', 'R9 MMG 模型失配'],
] as const;
const FAMILY_LABELS: Record<string, string> = Object.fromEntries(FAMILIES_META);
const FAULT_OPTIONS = [
  ['none', '不强制附加故障'], ['gnss_loss', 'GNSS 丢失'], ['gnss_drift', 'GNSS 漂移'], ['gnss_spoof', 'GNSS 欺骗'],
  ['ais_silence', 'AIS 静默'], ['ais_ghost', 'AIS 幽灵船'], ['ais_mmsi_jump', 'MMSI 跳变'], ['radar_fail', '雷达失效'],
  ['rudder_jam', '舵机卡死'], ['rudder_slow', '舵机迟滞'], ['thrust_decay', '推力衰减'], ['link_loss', '通信断链'],
] as const;
const FAULT_ZH: Record<string, string> = Object.fromEntries(FAULT_OPTIONS.map(([k, v]) => [k, v]));

const GENE_LABELS: Array<[string, string]> = [
  ['final_direct_bearing_m', '末点直指半径'], ['loiter_enter_m', '末段减速距离'], ['loiter_gain', '减速增益'],
  ['loiter_min_spd_m', '最小泊位速'], ['xte_lead_m', 'XTE 前视距'], ['xte_max_corr_deg', '最大修正角'],
  ['rule_side_penalty', '规则侧惩罚'], ['heading_kp', '航向 Kp'], ['thrust_kp', '推力 Kp'],
  ['nogo_guard_m', '禁航保护距'], ['clearance_pref_m', '偏好净距'], ['wp_capture_m', '捕获半径'], ['wp_pass_margin_m', '过点裕度'],
  ['safe_radius_m', '安全保护半径'], ['cpa_horizon_s', 'CPA预测窗'], ['thrust_base_pct', '基础推力%'],
];
const V6_DEFAULTS: Record<string, number> = {
  final_direct_bearing_m: 0, loiter_enter_m: 50, loiter_gain: 0.14, loiter_min_spd_m: 16,
  xte_lead_m: 90, xte_max_corr_deg: 25, rule_side_penalty: 35, heading_kp: 1.75, thrust_kp: 35,
  nogo_guard_m: 25, clearance_pref_m: 62, wp_capture_m: 26, wp_pass_margin_m: 10,
  safe_radius_m: 150, cpa_horizon_s: 60, thrust_base_pct: 76,
};

function riskColor(r: string): string {
  if (r === 'CRITICAL') return 'bg-rose-950 text-rose-300 border-rose-500/60';
  if (r === 'WARNING') return 'bg-amber-950 text-amber-300 border-amber-500/60';
  if (r === 'CAUTION') return 'bg-yellow-950/80 text-yellow-200 border-yellow-500/50';
  return 'bg-emerald-950/80 text-emerald-300 border-emerald-500/40';
}

function Bar({ label, value, min, max, color = 'bg-cyan-400', unit = '' }: { label: string; value: number; min: number; max: number; color?: string; unit?: string }) {
  const pct = Math.max(0, Math.min(100, ((value - min) / (max - min || 1)) * 100));
  return (
    <div>
      <div className="flex justify-between text-[11px] font-mono text-slate-300 mb-0.5">
        <span>{label}</span>
        <span>{value.toFixed(1)}{unit}</span>
      </div>
      <div className="h-1.5 bg-[#131C2E] rounded overflow-hidden">
        <div className={`h-full ${color} transition-all duration-100`} style={{ width: `${pct}%` }} />
      </div>
    </div>
  );
}

export function CloudSupervisorApp() {
  const [snapshot, setSnapshot] = useState<Twin3DSnapshot | null>(null);
  const [chart, setChart] = useState<ChartPack | null>(null);
  const [viewMode, setViewMode] = useState<ViewMode>(() => {
    const v = new URLSearchParams(location.search).get('view');
    return v === 'openchart' || v === 'open_split' || v === 'split' || v === 'chart' || v === 'twin3d' ? v : 'open_split';
  });
  const [showChartOverlay, setShowChartOverlay] = useState(false);
  const [aisKeyInput, setAisKeyInput] = useState('');
  const [aisKeySavedMsg, setAisKeySavedMsg] = useState('');
  const [aisRadiusKm, setAisRadiusKm] = useState(8);
  const [showLayers, setShowLayers] = useState({
    trails: true,
    cpa: true,
    sensorGhost: true,
    safetyRings: true,
    prediction: true,
  });
  const [rust, setRust] = useState<RustPack | null>(null);
  const [meta, setMeta] = useState<MetaInfo | null>(null);
  const [results, setResults] = useState<ResultMsg[]>([]);
  const [scenarioCatalog, setScenarioCatalog] = useState<any[]>([]);
  const [injFamily, setInjFamily] = useState<string>('random');
  const [injFault, setInjFault] = useState<string>('none');
  const [injIntensity, setInjIntensity] = useState<number>(0.55);
  const [liveIntensity, setLiveIntensity] = useState<number>(0.55);
  useEffect(() => { if (typeof meta?.intensity === 'number') setLiveIntensity(meta.intensity); }, [meta?.intensity]);
  const [voyageScaleSel, setVoyageScaleSel] = useState<'short' | 'normal' | 'long'>('normal');
  const [preferSeamarksSel, setPreferSeamarksSel] = useState<boolean>(true);
  useEffect(() => { const vs = meta?.voyage_scale; if (vs === 'short' || vs === 'normal' || vs === 'long') setVoyageScaleSel(vs); }, [meta?.voyage_scale]);
  useEffect(() => { if (typeof meta?.prefer_seamarks === 'boolean') setPreferSeamarksSel(meta.prefer_seamarks); }, [meta?.prefer_seamarks]);
  const [copied, setCopied] = useState(false);
  const [showGenes, setShowGenes] = useState(true);
  const [conn, setConn] = useState<'connecting' | 'open' | 'closed'>('connecting');
  const wsRef = useRef<WebSocket | null>(null);
  const [soundOn, setSoundOn] = useState(true);
  const [dismissedSeq, setDismissedSeq] = useState<number>(-1);
  const audioCtxRef = useRef<AudioContext | null>(null);
  const audioUnlockedRef = useRef(false);
  const soundOnRef = useRef(soundOn);
  soundOnRef.current = soundOn;
  const lastSeqRef = useRef<{ collision: number | null; alarm: number | null }>({ collision: null, alarm: null });
  const lastWarnBeepRef = useRef<number>(0);
  const prevCollNowRef = useRef<boolean>(false);

  // Only call unlockAudio() from real user gesture handlers (pointerdown / keydown / sound button click).
  const unlockAudio = () => {
    try {
      const AC = (window as any).AudioContext || (window as any).webkitAudioContext;
      if (!AC) return;
      if (!audioCtxRef.current) audioCtxRef.current = new AC();
      if (audioCtxRef.current) {
        if (audioCtxRef.current.state === 'suspended') void audioCtxRef.current.resume().catch(() => {});
        audioUnlockedRef.current = true;
      }
    } catch { /* ignore */ }
  };
  const playBeepPattern = (kind: 'collision' | 'warning') => {
    if (!soundOnRef.current || !audioUnlockedRef.current) return;
    try {
      const ctx = audioCtxRef.current;
      if (!ctx || ctx.state !== 'running') return;
      const t0 = ctx.currentTime;
      const tones = kind === 'collision' ? [[880, 0], [660, 0.18], [880, 0.36], [660, 0.54]] : [[740, 0], [740, 0.22]];
      for (const [freq, off] of tones) {
        const osc = ctx.createOscillator();
        const gain = ctx.createGain();
        osc.type = 'square';
        osc.frequency.setValueAtTime(freq, t0 + off);
        gain.gain.setValueAtTime(0.0001, t0 + off);
        gain.gain.exponentialRampToValueAtTime(kind === 'collision' ? 0.12 : 0.05, t0 + off + 0.015);
        gain.gain.exponentialRampToValueAtTime(0.0001, t0 + off + 0.15);
        osc.connect(gain); gain.connect(ctx.destination);
        osc.start(t0 + off); osc.stop(t0 + off + 0.16);
      }
    } catch { /* audio blocked */ }
  };

  useEffect(() => {
    const onGesture = () => unlockAudio();
    window.addEventListener('pointerdown', onGesture);
    window.addEventListener('keydown', onGesture);
    return () => { window.removeEventListener('pointerdown', onGesture); window.removeEventListener('keydown', onGesture); };
  }, []);

  const liveNow = meta?.live;
  const collSeq = liveNow?.collision_event_seq ?? 0;
  const alarmSeq = liveNow?.alarm_event_seq ?? 0;
  const collNowFlag = !!liveNow?.collision_now;
  useEffect(() => {
    if (!meta) return;
    const prev = lastSeqRef.current;
    if (prev.collision !== null) {
      if (collSeq > prev.collision) playBeepPattern('collision');
      else if (collNowFlag && !prevCollNowRef.current) playBeepPattern('collision');
      else if ((liveNow?.danger_count ?? 0) > 0 && Date.now() - lastWarnBeepRef.current > 8000) {
        lastWarnBeepRef.current = Date.now();
        playBeepPattern('warning');
      }
    }
    prev.collision = collSeq; prev.alarm = alarmSeq;
    prevCollNowRef.current = collNowFlag;
  }, [meta?.live?.collision_event_seq, meta?.live?.collision_now, meta?.live?.danger_count]);

  const alarmsArr = liveNow?.alarms ?? [];
  const collAlarm = alarmsArr.find((a) => a.kind === 'collision' && a.level === 'critical');
  const recentCollision = !collNowFlag && liveNow?.last_collision_age_s != null && liveNow.last_collision_age_s < 30 && dismissedSeq !== collSeq;
  const otherCritical = alarmsArr.filter((a) => a.level === 'critical' && a.kind !== 'collision');
  const warnAlarms = alarmsArr.filter((a) => a.level === 'warning');
  const infoAlarms = alarmsArr.filter((a) => a.level === 'info');
  const primaryBanner: { level: 'critical' | 'warning' | 'info'; title: string; detail?: string; kind: string } | null =
    (collNowFlag || recentCollision) ? {
      level: 'critical', kind: 'collision',
      title: collNowFlag ? (collAlarm?.text || `碰撞警报：本船正与目标船发生碰撞！`) : `碰撞警报（${Math.round(liveNow?.last_collision_age_s ?? 0)} 秒前发生）：与 ${liveNow?.last_collision_name || '目标船'} 发生碰撞！`,
      detail: `累计碰撞 ${liveNow?.collisions ?? 0} 次 · 当前最近船体净距 ${liveNow?.hull_gap_now_m != null ? liveNow.hull_gap_now_m.toFixed(1) + ' m' : '—'} · 历史最小净距 ${liveNow?.min_hull_gap_m != null ? liveNow.min_hull_gap_m.toFixed(1) + ' m' : '—'}`,
    }
    : otherCritical.length > 0 ? { level: 'critical', kind: otherCritical[0].kind, title: otherCritical[0].text }
    : warnAlarms.length > 0 ? { level: 'warning', kind: warnAlarms[0].kind, title: warnAlarms[0].text, detail: warnAlarms.length > 1 ? `另有 ${warnAlarms.length - 1} 条预警` : undefined }
    : infoAlarms.length > 0 ? { level: 'info', kind: 'guard', title: infoAlarms[0].text }
    : null;

  const [initialPreset] = useState<'day' | 'dusk' | 'night' | 'fog'>(() => {
    const p = new URLSearchParams(location.search).get('preset');
    return p === 'dusk' || p === 'night' || p === 'fog' ? p : 'day';
  });

  useEffect(() => {
    let closed = false;
    let reconnectTimer: ReturnType<typeof setTimeout> | null = null;
    let retryMs = 1500;
    let openedAtMs = 0;
    const connect = () => {
      if (closed) return;
      const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
      const customWs = new URLSearchParams(location.search).get('ws');
      const ws = new WebSocket(customWs || `${proto}//${location.host}/ws3d`);
      wsRef.current = ws;
      ws.onopen = () => { openedAtMs = Date.now(); retryMs = 1500; setConn('open'); };
      ws.onmessage = (ev) => {
        try {
          const msg = JSON.parse(ev.data);
          if (msg.type === 'frame') {
            setSnapshot((prev: any) => {
              if (msg.snapshot.no_go_zones && (!msg.snapshot.chart_info || msg.snapshot.chart_info.seamarks)) return msg.snapshot;
              if (!prev) return msg.snapshot;
              return {
                ...msg.snapshot,
                no_go_zones: msg.snapshot.no_go_zones ?? prev.no_go_zones ?? [],
                chart_info: msg.snapshot.chart_info
                  ? { ...prev.chart_info, ...msg.snapshot.chart_info, seamarks: msg.snapshot.chart_info.seamarks ?? prev.chart_info?.seamarks ?? [] }
                  : prev.chart_info,
              };
            });
            if (msg.chart) setChart(msg.chart);
            setRust(msg.rust);
            setMeta(msg.meta);
            if (Array.isArray(msg.catalog)) setScenarioCatalog(msg.catalog);
            if (Array.isArray(msg.live_results)) setResults(msg.live_results);
          } else if (msg.type === 'result') {
            setResults((prev) => [msg.result as ResultMsg, ...prev].slice(0, 12));
          }
        } catch { /* ignore malformed frame */ }
      };
      ws.onclose = () => {
        setConn('closed');
        if (Date.now() - openedAtMs > 8000) retryMs = 800;
        if (reconnectTimer !== null) clearTimeout(reconnectTimer);
        reconnectTimer = setTimeout(connect, retryMs);
        retryMs = Math.min(2500, Math.round(retryMs * 1.5));
      };
    };
    // Clean WebSocket close before entering Back-Forward Cache (avoids Chromium abort + 1006 + console error).
    const onPageHide = () => {
      closed = true;
      if (reconnectTimer !== null) { clearTimeout(reconnectTimer); reconnectTimer = null; }
      const ws = wsRef.current;
      if (ws && (ws.readyState === WebSocket.OPEN || ws.readyState === WebSocket.CONNECTING)) {
        try { ws.close(1000, 'pagehide'); } catch { /* ignore */ }
      }
    };
    // On BFCache restore reload once so latest index.html (max-age=0) and hashed bundle load cleanly.
    const onPageShow = (ev: PageTransitionEvent) => {
      if (ev.persisted) window.location.reload();
    };
    window.addEventListener('pagehide', onPageHide);
    window.addEventListener('pageshow', onPageShow);

    connect();
    return () => {
      closed = true;
      window.removeEventListener('pagehide', onPageHide);
      window.removeEventListener('pageshow', onPageShow);
      if (reconnectTimer !== null) clearTimeout(reconnectTimer);
      wsRef.current?.close();
    };
  }, []);

  const send = (obj: Record<string, unknown>) => {
    if (wsRef.current && wsRef.current.readyState === WebSocket.OPEN) {
      wsRef.current.send(JSON.stringify(obj));
    }
  };

  const toggleFault = (ft: FaultType) => {
    const cur = meta?.manual_faults ?? [];
    const next = cur.includes(ft) ? cur.filter((f) => f !== ft) : [...cur, ft];
    send({ type: 'set_faults', faults: next });
  };

  const switchView = (mode: ViewMode) => {
    setViewMode(mode);
    const u = new URL(location.href);
    if (mode === 'open_split') u.searchParams.delete('view');
    else u.searchParams.set('view', mode);
    window.history.replaceState(null, '', u.toString());
  };

  const saveAisKey = () => {
    const k = aisKeyInput.trim();
    if (!k) {
      setAisKeySavedMsg('请输入 pk_ 开头的免费 API Key');
      setTimeout(() => setAisKeySavedMsg(''), 4000);
      return;
    }
    send({ type: 'set_ais_config', provider: 'pelyr', apiKey: k, bboxRadiusKm: aisRadiusKm });
    setAisKeyInput('');
    setAisKeySavedMsg('已发送至云端保存并触发拉取（密钥不会回显）');
    setTimeout(() => setAisKeySavedMsg(''), 5000);
  };

  const layerLabels: Array<{ key: keyof typeof showLayers; label: string }> = [
    { key: 'trails', label: '航迹' },
    { key: 'cpa', label: 'CPA连线' },
    { key: 'sensorGhost', label: 'GNSS观测残影' },
    { key: 'safetyRings', label: '安全圈' },
    { key: 'prediction', label: '预测矢量' },
  ];

  const estDevM = chart
    ? Math.hypot(
        chart.decision.est_north_m - chart.simState.north_m,
        chart.decision.est_east_m - chart.simState.east_m,
      )
    : 0;

  return (
    <div className="h-screen w-screen flex flex-col bg-[#080C14] text-slate-100 overflow-hidden">
      <header className="h-12 shrink-0 border-b border-[#1E293B] bg-[#0B111D] flex items-center justify-between px-4">
        <div className="flex items-center gap-3">
          <span className="text-sm font-semibold tracking-wide text-cyan-300">云端 3D 实时监督台 · 联合数字孪生实验室</span>
          <span className="text-xs text-slate-400 hidden xl:inline">Rust marine-autonomy WASM (NDJSON 内存桥) × USV Sim Lab (RK4 50Hz / 传感器故障 / 3D 海浪) · 最新训练冠军参数驱动</span>
        </div>
        <div className="flex items-center gap-2 text-xs">
          <button
            onClick={() => {
              navigator.clipboard?.writeText(location.origin + '/supervisor/').then(() => { setCopied(true); setTimeout(() => setCopied(false), 2000); });
            }}
            className="px-2.5 py-1 rounded border border-cyan-700/60 bg-cyan-950/40 text-cyan-200 text-[11px] cursor-pointer"
          >
            {copied ? '✓ 分享链接已复制' : `复制团队链接（在线 ${meta?.viewers ?? 0} 人）`}
          </button>
          <a href="/" target="_blank" className="px-2.5 py-1 rounded border border-emerald-700/60 bg-emerald-950/30 text-emerald-200 text-[11px] hover:border-emerald-500">
            AI 注入训练控制台 ↗
          </a>
          <span className={`px-2 py-1 rounded border text-[11px] font-mono ${conn === 'open' ? 'border-emerald-500/50 text-emerald-300 bg-emerald-950/40' : 'border-rose-500/50 text-rose-300 bg-rose-950/40'}`}>
            {conn === 'open' ? '● 云端 Rust WASM 在环在线' : conn === 'connecting' ? '● 正在连接云端 3D 仿真…' : '● 连接断开，自动重连中…'}
          </span>
        </div>
      </header>

      {/* AI 场景生成与最新冠军参数控制条（默认 AI 随机生成新场景，绝不只循环 30 场景） */}
      <div className="shrink-0 border-b border-[#1E293B] bg-[#0D1626] px-3 py-2 flex flex-wrap items-center gap-2 text-[11px]">
        <div className="flex items-center gap-1 mr-1 flex-wrap">
          <button
            onClick={() => { send({ type: 'set_live_options', mode: 'chart', immediate: true }); if (viewMode === 'chart' || viewMode === 'split') switchView('open_split'); }}
            className={`px-2.5 py-1 rounded border cursor-pointer font-semibold ${meta?.mode === 'chart' ? 'bg-emerald-950 border-emerald-500 text-emerald-200' : 'bg-[#131C2E] border-slate-700 text-slate-300 hover:border-emerald-500'}`}
            title="加载 OpenSeaMap 真实海图岛礁几何与真实水道航线（陆地为非穿透实体）"
          >真实海图</button>
          <button
            onClick={() => send({ type: 'set_live_options', mode: 'ai_random', immediate: true })}
            className={`px-2.5 py-1 rounded border cursor-pointer font-semibold ${meta?.mode === 'ai_random' ? 'bg-cyan-950 border-cyan-500 text-cyan-200' : 'bg-[#131C2E] border-slate-700 text-slate-400'}`}
          >AI 随机新场景</button>
          <button
            onClick={() => send({ type: 'set_live_options', mode: 'usv30', immediate: true })}
            className={`px-2 py-1 rounded border cursor-pointer ${meta?.mode === 'usv30' ? 'bg-amber-950 border-amber-500 text-amber-200' : 'bg-[#131C2E] border-slate-700 text-slate-400'}`}
            title="仅用于团队对照演示"
          >USV-30 对照</button>
          {meta?.mode === 'chart' && (
            <select
              value={meta.chart_area_id ?? 'zhoushan'}
              onChange={(e) => { send({ type: 'set_live_options', mode: 'chart', chartAreaId: e.target.value, immediate: true }); switchView('open_split'); }}
              className="bg-emerald-950/60 border border-emerald-600/60 rounded px-2 py-1 text-emerald-100 text-[11px] font-semibold"
              title="选择真实开放海图海域"
              data-testid="chart-area-select"
            >
              {(meta.chart_areas ?? [{ id: 'zhoushan', name: '舟山群岛·桃花岛水道' }]).map((a) => (
                <option key={a.id} value={a.id}>{a.name}</option>
              ))}
            </select>
          )}
        </div>
        <select value={injFamily} onChange={(e) => setInjFamily(e.target.value)} className="bg-[#08101E] border border-slate-700 rounded px-2 py-1 text-slate-200 text-[11px]">
          <option value="random">族：课程权重随机</option>
          {FAMILIES_META.map(([k, v]) => <option key={k} value={k}>{v}</option>)}
        </select>
        <select value={injFault} onChange={(e) => setInjFault(e.target.value)} className="bg-[#08101E] border border-slate-700 rounded px-2 py-1 text-slate-200 text-[11px]">
          {FAULT_OPTIONS.map(([k, v]) => <option key={k} value={k}>故障：{v}</option>)}
        </select>
        <label className="flex items-center gap-1.5 text-slate-400">
          强度 <input type="range" min="0.1" max="1" step="0.05" value={injIntensity} onChange={(e) => setInjIntensity(Number(e.target.value))} className="w-16 accent-cyan-500" />
          <span className="font-mono text-cyan-300 w-7">{injIntensity.toFixed(2)}</span>
        </label>
        <button
          onClick={() => send({ type: 'next_random', family: injFamily, fault: injFault, intensity: injIntensity, chartAreaId: meta?.chart_area_id })}
          className="px-3 py-1 rounded bg-gradient-to-r from-sky-600 to-teal-600 text-white font-semibold cursor-pointer hover:brightness-110"
          title={meta?.mode === 'chart' ? '在当前真实海图海域内重新规划一条水道航线' : '按上方族/故障/强度生成下一局合成场景'}
        >{meta?.mode === 'chart' ? '🧭 下一条真实水道航线' : '🎲 立即生成下一局 AI 场景'}</button>
        <button
          onClick={() => send({ type: 'set_live_options', autoCycle: !(meta?.auto_cycle ?? true) })}
          className={`px-2.5 py-1 rounded border cursor-pointer ${meta?.auto_cycle ?? true ? 'bg-cyan-950 border-cyan-500 text-cyan-200' : 'bg-[#131C2E] border-slate-700 text-slate-300'}`}
        >自动连播新随机场景: {(meta?.auto_cycle ?? true) ? '开' : '关'}</button>
        <div className="h-4 w-px bg-slate-700 mx-1 hidden md:block" />
        <label className="flex items-center gap-1.5 text-slate-300 cursor-pointer">
          <input type="checkbox" checked={meta?.use_latest_champion ?? true} onChange={(e) => send({ type: 'set_live_options', useLatestChampion: e.target.checked })} className="accent-emerald-500" />
          每局自动采用最新训练冠军
        </label>
        <button
          onClick={() => send({ type: 'apply_latest_champion' })}
          className="px-2.5 py-1 rounded border border-emerald-600/70 bg-emerald-950/50 text-emerald-200 cursor-pointer hover:bg-emerald-900/50"
          title="用 RsiTrainer 当前最新冠军基因重跑当前场景"
        >⚡ 立即应用最新冠军重跑本局</button>
        <div className="flex items-center gap-1 border border-cyan-800/50 rounded px-1.5 py-0.5 bg-[#0A1322]" title="第三步感知链：切换本船进入决策层的传感器输入形式">
          <span className="text-cyan-300/90 text-[10px] font-semibold px-1">感知链:</span>
          {([['raw_plots', '原始点迹→TrackManager'], ['nmea', 'NMEA0183/N2K总线'], ['off', '直接观测']] as const).map(([m, label]) => (
            <button
              key={m}
              onClick={() => send({ type: 'set_live_options', perceptionMode: m })}
              className={`px-2 py-0.5 rounded text-[10px] cursor-pointer ${(meta?.perception?.mode ?? 'raw_plots') === m ? 'bg-cyan-900 text-cyan-100 border border-cyan-500' : 'text-slate-400 hover:text-slate-200'}`}
            >{label}</button>
          ))}
        </div>
        <div className="ml-auto flex items-center gap-1 text-[10px] font-mono">
          <span className="text-slate-400 mr-1">速度</span>
          {[0.5, 1, 2, 4, 8].map((sp) => (
            <button key={sp} onClick={() => send({ type: 'set_speed', value: sp })}
              className={`px-1.5 py-0.5 rounded border cursor-pointer ${meta?.speed_mult === sp ? 'border-cyan-500 text-cyan-200 bg-cyan-950/50' : 'border-slate-700 text-slate-400'}`}>{sp}x</button>
          ))}
        </div>
      </div>

      {/* AI 真实海图航次规划：随机抽取真实灯浮/锚地作为起讫与途经节点，自动生成多航点航次 */}
      {meta?.mode === 'chart' && (
        <div data-testid="ai-voyage-planner-bar" className="shrink-0 border-b border-cyan-800/40 bg-[#0A1624] px-3 py-2 flex flex-wrap items-center gap-2 text-[11px]">
          <span className="text-cyan-300 font-semibold">🧭 AI 真实海图航次规划</span>
          <button
            data-testid="ai-plan-voyage"
            onClick={() => {
              send({ type: 'plan_voyage', chartAreaId: meta.chart_area_id, voyageScale: voyageScaleSel, preferSeamarks: preferSeamarksSel, intensity: liveIntensity });
              if (viewMode === 'twin3d' || viewMode === 'chart') switchView('open_split');
            }}
            className="px-3 py-1 rounded bg-gradient-to-r from-cyan-600 to-blue-600 text-white font-semibold cursor-pointer hover:brightness-110"
            title="在当前真实海图上随机抽取真实灯浮/锚地作为起讫点与途经点，自动规划多航点航次（A* 绕岛、净距校验、分航段航速与 ETA）"
          >⚡ AI 随机规划航次</button>
          <label className="flex items-center gap-1 text-slate-300">
            航程
            <select
              data-testid="voyage-scale-select"
              value={voyageScaleSel}
              onChange={(e) => setVoyageScaleSel(e.target.value as 'short' | 'normal' | 'long')}
              className="bg-[#08101E] border border-slate-700 rounded px-2 py-1 text-slate-100 text-[11px]"
              title="选择 AI 航次规划的目标航程规模"
            >
              <option value="short">短程（约 0.7–1.9 km）</option>
              <option value="normal">适中（约 1.5–3.5 km）</option>
              <option value="long">较长（约 2.8–5.2 km）</option>
            </select>
          </label>
          <label className="flex items-center gap-1.5 cursor-pointer text-slate-200" title="优先以 OpenSeaMap 真实命名的灯浮、灯塔、锚地作为起讫与途经节点">
            <input type="checkbox" data-testid="prefer-seamarks" checked={preferSeamarksSel} onChange={(e) => setPreferSeamarksSel(e.target.checked)} className="accent-cyan-500" />
            优先串接真实灯浮/锚地
          </label>
          <span className="text-[10px] text-slate-400">每次点击换随机种子重新规划 · 当前海区 {meta.chart_area_id}</span>
        </div>
      )}

      {/* 真实海图航行中动态危险紧迫局面注入与航次控制（Phase 1） */}
      {meta?.mode === 'chart' && (
        <div data-testid="chart-hazard-bar" className="shrink-0 border-b border-amber-800/40 bg-[#111827] px-3 py-2 flex flex-wrap items-center gap-2 text-[11px]">
          <span className="text-amber-300 font-semibold">⚓ 海图航次动态注入</span>
          <label className="flex items-center gap-1.5 cursor-pointer text-slate-200" title="开启后，在当前真实海图航行途中按随机时刻自动注入各类紧迫局面，并做防贴脸安全预检">
            <input type="checkbox" checked={meta.hazard_injection?.enabled ?? true} onChange={(e) => send({ type: 'set_live_options', chartHazardEnabled: e.target.checked })} className="accent-amber-500" />
            航行中随机危险注入
          </label>
          <label className="flex items-center gap-1.5 text-slate-300">
            危险强度 <input type="range" min="0.1" max="1" step="0.05" value={liveIntensity} onChange={(e) => { const v = Number(e.target.value); setLiveIntensity(v); send({ type: 'set_live_options', intensity: v }); }} className="w-16 accent-amber-500" />
            <span className="font-mono text-amber-300 w-7">{liveIntensity.toFixed(2)}</span>
          </label>
          <span className="font-mono text-slate-400 text-[10px]">
            已注入 {meta.hazard_injection?.injected_total ?? 0} 批 · 安全预检拦截 {meta.hazard_injection?.rejected_total ?? 0} · 下次随机约 {meta.hazard_injection?.next_auto_in_s ?? '-'}s
          </span>
          <div className="flex items-center gap-1 ml-auto">
            <span className="text-slate-400 text-[10px]">外部代打护栏:</span>
            <button
              data-testid="toggle-land-guard"
              onClick={() => send({ type: 'set_live_options', landGuardEnabled: !(meta.land_guard_enabled ?? true) })}
              title="开启时，正前方70m内出现陆地由外部护栏接管打舵防搁浅；关闭后完全按 PolicyBridge 输出的舵/推航行，触礁如实记录（训练评估应关闭）"
              className={`px-2 py-0.5 rounded border cursor-pointer font-semibold ${(meta.land_guard_enabled ?? true) ? 'bg-emerald-950 border-emerald-600 text-emerald-200' : 'bg-rose-950 border-rose-500 text-rose-200'}`}
            >{(meta.land_guard_enabled ?? true) ? '开（演示防搁浅）' : '关（纯策略输出）'}</button>
            <span className="font-mono text-slate-400 text-[10px]">代打 {meta.live?.land_guard_count ?? 0} 次</span>
          </div>
          <div className="w-full flex flex-wrap items-center gap-1.5 pt-1 border-t border-slate-800/70">
            <span className="text-slate-400 text-[10px] mr-1">手动即时注入紧迫局面（航行途中直接触发）：</span>
            {(meta.hazard_injection?.templates ?? [
              { id: 'crossing_starboard', name: '右舷交叉相遇', kind: 'collision', description: '' },
              { id: 'head_on_close', name: '狭水道近距对遇', kind: 'collision', description: '' },
              { id: 'port_cross_approach', name: '左舷交叉切入', kind: 'collision', description: '' },
              { id: 'overtake_bow_cut', name: '追越后抢越船头', kind: 'collision', description: '' },
              { id: 'multi_ship_crossing', name: '多船交叉会遇', kind: 'collision', description: '' },
              { id: 'fishing_ais_blackout', name: '渔船群+AIS静默', kind: 'compound', description: '' },
              { id: 'fog_bank_encounter', name: '浓雾团+静默船接近', kind: 'compound', description: '' },
              { id: 'gnss_spoof_hazard', name: 'GNSS欺骗偏移', kind: 'sensor', description: '' },
              { id: 'actuator_degradation', name: '舵机迟滞/推力衰减', kind: 'actuator', description: '' },
            ]).map((t) => (
              <button
                key={t.id}
                data-testid={`inject-hazard-${t.id}`}
                onClick={() => send({ type: 'inject_hazard', templateId: t.id })}
                title={t.description || t.name}
                className={`px-2 py-0.5 rounded border cursor-pointer text-[10px] font-semibold transition hover:brightness-125 ${
                  t.kind === 'collision' ? 'bg-rose-950/70 border-rose-600/60 text-rose-200'
                  : t.kind === 'compound' ? 'bg-amber-950/70 border-amber-600/60 text-amber-200'
                  : t.kind === 'sensor' ? 'bg-purple-950/70 border-purple-600/60 text-purple-200'
                  : 'bg-sky-950/70 border-sky-600/60 text-sky-200'
                }`}
              >{t.name}</button>
            ))}
            {meta.hazard_injection?.last_manual_result && (
              <span className={`text-[10px] ml-1 font-semibold ${meta.hazard_injection.last_manual_result.ok ? 'text-emerald-300' : 'text-amber-300'}`}>
                {meta.hazard_injection.last_manual_result.ok ? `✓ 已注入：${meta.hazard_injection.last_manual_result.name}` : `已拒绝：${meta.hazard_injection.last_manual_result.reason}`}
              </span>
            )}
            {(meta.visibility_nm ?? 10) < 1.2 && <span className="text-amber-200 font-mono text-[10px] bg-amber-950/70 px-1.5 rounded">当前能见度 {meta.visibility_nm?.toFixed(2)} NM</span>}
          </div>
          {(meta.hazard_injection?.recent_events?.length ?? 0) > 0 && (
            <div className="w-full text-[10px] text-slate-400 truncate" title={(meta.hazard_injection?.recent_events ?? []).map((e) => `${e.name}(${e.target_count}船${e.first_tcpa_s != null ? `, TCPA ${e.first_tcpa_s}s / DCPA ${e.first_dcpa_m}m` : ''})`).join('；')}>
              最近局面：{(meta.hazard_injection?.recent_events ?? []).slice(0, 4).map((e) => `${e.manual ? '手动' : '随机'}·${e.name}${e.first_tcpa_s != null ? ` [TCPA ${e.first_tcpa_s}s / DCPA ${e.first_dcpa_m}m]` : ''}`).join(' ｜ ')}
            </div>
          )}
        </div>
      )}

      <style>{`
        @keyframes csCritFlash { 0%, 100% { background-color: rgba(127, 29, 29, 0.95); border-color: #f87171; } 50% { background-color: rgba(220, 38, 38, 0.85); border-color: #fecaca; } }
        .cs-crit-flash { animation: csCritFlash 0.85s infinite; }
      `}</style>
      <div className="shrink-0 flex items-stretch border-b border-[#1E293B]">
        {primaryBanner ? (
          <div
            data-testid="live-alarm-banner"
            data-level={primaryBanner.level}
            data-kind={primaryBanner.kind}
            className={`flex-1 px-4 py-2 flex items-center gap-3 text-[13px] leading-snug ${
              primaryBanner.level === 'critical' ? 'cs-crit-flash text-white font-bold border-b-2'
              : primaryBanner.level === 'warning' ? 'bg-amber-950/90 border-b-2 border-amber-500 text-amber-100 font-semibold'
              : 'bg-sky-950/80 border-b-2 border-sky-600/60 text-sky-200'
            }`}
          >
            <span className={`px-2 py-0.5 rounded text-[11px] font-mono tracking-wider shrink-0 ${
              primaryBanner.level === 'critical' ? 'bg-white text-red-700 animate-pulse' : primaryBanner.level === 'warning' ? 'bg-amber-500 text-black' : 'bg-sky-700 text-white'
            }`}>
              {primaryBanner.level === 'critical' ? '🔴 紧急警报' : primaryBanner.level === 'warning' ? '⚠ 碰撞预警' : 'ℹ 航行状态'}
            </span>
            <div className="flex-1 min-w-0">
              <div className="truncate" title={primaryBanner.title}>{primaryBanner.title}</div>
              {primaryBanner.detail && <div className="text-[11px] opacity-90 font-normal">{primaryBanner.detail}</div>}
            </div>
            {(primaryBanner.kind === 'collision') && !collNowFlag && (
              <button onClick={() => { setDismissedSeq(collSeq); }} className="px-2 py-0.5 rounded border border-white/50 text-[11px] cursor-pointer hover:bg-white/10 shrink-0">确认</button>
            )}
          </div>
        ) : (
          <div data-testid="live-alarm-banner" data-level="none" className="flex-1 px-4 py-1.5 bg-emerald-950/25 text-emerald-200/90 text-[11px] flex items-center">
            <span>● 航行监视正常：无碰撞、无触礁、无紧迫碰撞危险（累计碰撞 {liveNow?.collisions ?? 0} 次 · 搁浅 {liveNow?.groundings ?? 0} 次）</span>
          </div>
        )}
        <button
          data-testid="sound-toggle"
          onClick={() => { unlockAudio(); const next = !soundOn; setSoundOn(next); if (next) setTimeout(() => playBeepPattern('warning'), 150); }}
          title="开启或关闭碰撞/危险预警蜂鸣声（浏览器需先点击一次页面解锁音频）"
          className={`px-3 shrink-0 border-l border-slate-700 text-[11px] font-semibold cursor-pointer ${soundOn ? 'bg-slate-900 text-cyan-200 hover:bg-slate-800' : 'bg-slate-900 text-slate-400 hover:text-slate-200'}`}
        >
          {soundOn ? '🔊 警报声开' : '🔇 警报声关'}
        </button>
      </div>

      <div className="flex-1 min-h-0 flex">
        <div className="flex-1 min-w-0 flex flex-col">
          {/* View switcher + ECDIS layer controls */}
          <div className="h-11 shrink-0 border-b border-[#1E293B] bg-[#0B111D] px-3 flex items-center justify-between gap-2 flex-wrap">
            <div className="flex items-center gap-1.5 text-[11px]">
              <span className="text-slate-400 mr-1 hidden xl:inline">主视图：</span>
              {([
                ['open_split', '真实海图 + 3D'],
                ['openchart', '真实海图 OpenSeaMap'],
                ['twin3d', '3D 海浪视图'],
                ['split', '分屏（旧ECDIS）'],
                ['chart', '旧电子海图'],
              ] as Array<[ViewMode, string]>).map(([mode, label]) => (
                <button
                  key={mode}
                  onClick={() => switchView(mode)}
                  className={`px-2.5 py-1 rounded border cursor-pointer transition-colors ${
                    viewMode === mode
                      ? 'bg-cyan-950 border-cyan-500 text-cyan-200 font-semibold'
                      : 'bg-[#131C2E] border-slate-700 text-slate-300 hover:border-cyan-600'
                  }`}
                >
                  {label}
                </button>
              ))}
            </div>
            <div className="flex items-center gap-3 text-[11px] text-slate-300 flex-wrap">
              {(viewMode === 'split' || viewMode === 'chart') && layerLabels.map((it) => (
                <label key={it.key} className="flex items-center gap-1 cursor-pointer select-none whitespace-nowrap">
                  <input
                    type="checkbox"
                    checked={showLayers[it.key]}
                    onChange={(e) => setShowLayers({ ...showLayers, [it.key]: e.target.checked })}
                    className="accent-cyan-500"
                  />
                  <span>{it.label}</span>
                </label>
              ))}
              {viewMode !== 'twin3d' && viewMode !== 'chart' && (
                <label className="flex items-center gap-1 cursor-pointer select-none whitespace-nowrap">
                  <input
                    type="checkbox"
                    checked={showLayers.trails}
                    onChange={(e) => setShowLayers({ ...showLayers, trails: e.target.checked })}
                    className="accent-cyan-500"
                  />
                  <span>航迹</span>
                </label>
              )}
              {viewMode !== 'chart' && (
                <label className="flex items-center gap-1 cursor-pointer select-none whitespace-nowrap" title="在 3D 海面投影 OpenSeaMap 海图与航标瓦片">
                  <input type="checkbox" checked={showChartOverlay} onChange={(e) => setShowChartOverlay(e.target.checked)} className="accent-emerald-500" />
                  <span className="text-emerald-300">3D 海图投影</span>
                </label>
              )}
            </div>
          </div>

          <div className="flex-1 min-h-0 flex">
            {viewMode !== 'twin3d' && (
              <div className="flex-1 min-w-0 flex flex-col border-r border-[#1E293B]">
                <div className="h-8 shrink-0 px-2.5 bg-[#0E1522] border-b border-[#1E293B] flex items-center justify-between text-[11px] font-mono text-slate-300 gap-2 overflow-hidden whitespace-nowrap">
                  {viewMode === 'openchart' || viewMode === 'open_split' ? (
                    <>
                      <span className="text-emerald-300 font-semibold">真实电子海图 OpenSeaMap + 实时 AIS 态势</span>
                      <span className="text-slate-400 hidden lg:inline">
                        {(snapshot as any)?.chart_info?.land_poly_count != null ? `海图实体岛礁/浅滩 ${(snapshot as any).chart_info.land_poly_count} 处` : '非海图模式'} · 估计位置偏差 {estDevM.toFixed(1)}m
                      </span>
                      <span className="text-emerald-300/90 hidden xl:inline">绿箭=真实 AIS · 琥珀=DR 推算</span>
                    </>
                  ) : (
                    <>
                      <span className="text-cyan-300 font-semibold">电子海图 / ECDIS 态势</span>
                      <span className="text-slate-400 hidden lg:inline">
                        水深 {chart?.depth_m != null ? `${chart.depth_m.toFixed(1)}m` : '—'} · 估计位置偏差 {estDevM.toFixed(1)}m
                      </span>
                      <span className="text-rose-300/90 hidden xl:inline">粉色十字=GNSS观测 · 青色船=真值</span>
                    </>
                  )}
                </div>
                <div className="flex-1 min-h-0 flex flex-col overflow-hidden" data-testid="lab-chart-pane">
                  {snapshot && chart ? (
                    viewMode === 'openchart' || viewMode === 'open_split' ? (
                      <OpenChartMap
                        origin={chart.origin}
                        ownship={snapshot.ownship}
                        waypoints={snapshot.waypoints as NedPoint[]}
                        noGoZones={snapshot.no_go_zones as unknown as any[]}
                        ownTrail={snapshot.own_trail as NedPoint[]}
                        seamarks={(snapshot as any).chart_info?.seamarks ?? []}
                        realAis={(chart as any).real_ais ?? []}
                        activeWpIndex={rust?.wp_index ?? 0}
                        areaName={(snapshot as any).chart_info?.area_name ?? meta?.scenario_name}
                        aisStatusText={meta?.ais_live ? `${meta.ais_live.vessels_in_view} 艘在拉取范围内 · ${meta.ais_live.state === 'no_key' ? '未填 Key' : meta.ais_live.state === 'live' ? '实时在线' : meta.ais_live.state}` : undefined}
                        aisState={meta?.ais_live?.state}
                        showTrail={showLayers.trails}
                        showPredictor={showLayers.prediction}
                      />
                    ) : (
                      <NauticalChartCanvas
                        simState={chart.simState}
                        obs={chart.obs}
                        decision={chart.decision}
                        env={snapshot.env as EnvState}
                        origin={chart.origin}
                        waypoints={snapshot.waypoints as NedPoint[]}
                        targets={chart.targets as TargetState[]}
                        noGoZones={snapshot.no_go_zones as NoGoPolygon[]}
                        ownTrail={snapshot.own_trail as NedPoint[]}
                        replayFrame={null}
                        toolMode="pan"
                        onAddWaypoint={() => {}}
                        onAddObstacle={() => {}}
                        showLayers={showLayers}
                      />
                    )
                  ) : (
                    <div className="flex-1 flex items-center justify-center text-slate-400 text-xs">
                      正在加载电子海图数据…
                    </div>
                  )}
                </div>
              </div>
            )}

            {viewMode !== 'chart' && viewMode !== 'openchart' && (
              <div className="flex-1 min-w-0 flex flex-col">
                <div className="h-8 shrink-0 px-2.5 bg-[#0E1522] border-b border-[#1E293B] flex items-center justify-between text-[11px] font-mono text-slate-300">
                  <span className="text-cyan-300 font-semibold">3D 数字孪生海浪视图</span>
                  <span className="text-slate-500 hidden md:inline">与海图共享同一 50 Hz 物理状态</span>
                </div>
                <div className="flex-1 min-h-0 flex flex-col relative">
                  {snapshot ? (
                    <Twin3DView
                      snapshot={snapshot}
                      scenarios={(scenarioCatalog.length ? scenarioCatalog : [{ id: meta?.scenario_id ?? 'current', name: meta?.scenario_name ?? 'AI 场景' }]) as any}
                      scenarioId={meta?.scenario_id ?? ''}
                      onSelectScenario={(id) => send({ type: 'select_scenario', id })}
                      isRunning={!(meta?.paused ?? false)}
                      onToggleRun={() => send({ type: 'toggle_pause' })}
                      onReset={() => send({ type: 'reset' })}
                      speedMult={meta?.speed_mult ?? 2}
                      onChangeSpeed={(sp) => send({ type: 'set_speed', value: sp })}
                      manualFaults={meta?.manual_faults ?? []}
                      onToggleFault={toggleFault}
                      onTriggerStrongGust={() => send({ type: 'gust' })}
                      replayCount={0}
                      replayIndex={null}
                      onScrubReplay={() => {}}
                      isMockMode={false}
                      onToggleMockMode={() => {}}
                      onStepStarboard20={() => send({ type: 'toggle_mock_rudder' })}
                      mockRudderHold={meta?.mock_rudder_hold ?? false}
                      initialPreset={initialPreset}
                      initialCamera="chase"
                      targetSpeedMs={rust?.desired_speed_ms}
                      showChartOverlay={showChartOverlay}
                    />
                  ) : (
                    <div className="flex-1 flex items-center justify-center text-slate-400 text-sm">
                      正在等待 Rust 自动驾驶大脑与仿真物理引擎的首帧数据…
                    </div>
                  )}
                </div>
              </div>
            )}
          </div>
        </div>

        <aside className="w-[360px] shrink-0 border-l border-[#1E293B] bg-[#0A0F1A] overflow-y-auto p-3 space-y-3">
          {meta && rust && (
            <>
              {meta.mode === 'chart' && meta.voyage_plan && (() => {
                const vp = meta.voyage_plan!;
                const scaleLabel = vp.scale === 'short' ? '短程' : vp.scale === 'long' ? '较长' : '适中';
                return (
                  <section data-testid="voyage-plan-card" className="rounded border border-cyan-500/40 bg-[#081826] p-3 space-y-2">
                    <div className="flex items-center justify-between gap-2">
                      <span className="text-xs font-semibold text-cyan-200">AI 航次计划（真实海图规划）</span>
                      <span className="px-1.5 py-0.5 rounded text-[10px] font-mono bg-cyan-950 text-cyan-300 border border-cyan-700/60">{scaleLabel} · seed {vp.seed}</span>
                    </div>
                    <div className="text-[12px] font-semibold text-white leading-snug break-words" data-testid="voyage-plan-route">
                      {vp.origin_name} <span className="text-cyan-400">→</span> {vp.dest_name}
                    </div>
                    <div className="grid grid-cols-2 gap-1.5 text-[11px] font-mono">
                      <div className="bg-[#071216] p-2 rounded border border-slate-800">
                        <div className="text-slate-400 text-[10px]">总航程</div>
                        <div className="text-cyan-200 font-bold text-sm" data-testid="voyage-plan-distance">{vp.total_distance_km.toFixed(2)} km</div>
                      </div>
                      <div className="bg-[#071216] p-2 rounded border border-slate-800">
                        <div className="text-slate-400 text-[10px]">预计航时 ETA</div>
                        <div className="text-emerald-200 font-bold text-sm">{vp.eta_min.toFixed(1)} min</div>
                      </div>
                      <div className="bg-[#071216] p-2 rounded border border-slate-800">
                        <div className="text-slate-400 text-[10px]">最小陆地净距</div>
                        <div className={`font-bold text-sm ${vp.min_clearance_m >= 80 ? 'text-emerald-300' : 'text-amber-300'}`}>{vp.min_clearance_m.toFixed(1)} m</div>
                      </div>
                      <div className="bg-[#071216] p-2 rounded border border-slate-800">
                        <div className="text-slate-400 text-[10px]">航点 / 真实航标节点</div>
                        <div className="text-slate-100 font-bold text-sm">{vp.waypoint_names.length + 1} 点 / {vp.via_seamarks_count} 标</div>
                      </div>
                    </div>
                    <div className="text-[10px] font-mono text-slate-400">起航点：<span className="text-cyan-200">{vp.origin_label}</span></div>
                    <div className="max-h-40 overflow-y-auto space-y-1 pt-1 border-t border-slate-800/80">
                      {vp.legs.map((leg) => (
                        <div key={leg.index} className="text-[10px] font-mono px-2 py-1 rounded bg-[#071216]/80">
                          <div className="flex justify-between gap-2">
                            <span className="text-slate-200 truncate" title={`${leg.from_name} → ${leg.to_name}`}>L{leg.index} {leg.to_name}</span>
                            <span className="text-cyan-300 shrink-0">{leg.distance_m} m</span>
                          </div>
                          <div className="text-slate-500 flex justify-between">
                            <span>航速 {leg.cruise_speed_ms} m/s</span>
                            <span>净距 {leg.min_clearance_m.toFixed(0)} m</span>
                          </div>
                        </div>
                      ))}
                    </div>
                    <div className="text-[10px] text-slate-500 leading-snug">规划器：{vp.planner}</div>
                  </section>
                );
              })()}

              {meta.voyage && snapshot && (() => {
                const v = meta.voyage!;
                const ownHdgDeg = (((snapshot.ownship.heading_rad * 180 / Math.PI) % 360) + 360) % 360;
                const hdgErr = ((v.target_wp_bearing_deg - ownHdgDeg + 540) % 360) - 180;
                const ownOx = snapshot.ownship.north_m, ownOy = snapshot.ownship.east_m;
                return (
                  <section className="rounded border border-emerald-500/40 bg-[#0A1C1E] p-3 space-y-2" data-testid="voyage-panel">
                    <div className="flex items-center justify-between">
                      <span className="text-xs font-semibold text-emerald-200">航次指令执行（预定航线跟踪）</span>
                      <span className="px-1.5 py-0.5 rounded text-[10px] font-mono bg-emerald-950 text-emerald-300 border border-emerald-700/60">第 {v.leg_no} 航段往返</span>
                    </div>
                    <div className="grid grid-cols-2 gap-1.5 text-[11px] font-mono">
                      <div className="bg-[#071216] p-2 rounded border border-slate-800">
                        <div className="text-slate-400 text-[10px]">当前目标航点</div>
                        <div className="text-emerald-300 font-bold text-sm" data-testid="voyage-wp-label">WP {v.wp_index + 1}/{v.wp_count}</div>
                      </div>
                      <div className="bg-[#071216] p-2 rounded border border-slate-800">
                        <div className="text-slate-400 text-[10px]">距目标航点</div>
                        <div className="text-cyan-200 font-bold text-sm" data-testid="voyage-wp-dist">{v.target_wp_dist_m.toFixed(0)} m</div>
                      </div>
                      <div className="bg-[#071216] p-2 rounded border border-slate-800">
                        <div className="text-slate-400 text-[10px]">目标方位 / 航向差</div>
                        <div className="text-slate-200">{v.target_wp_bearing_deg.toFixed(0)}° / <span className={Math.abs(hdgErr) < 25 ? 'text-emerald-300' : 'text-amber-300'}>{hdgErr >= 0 ? '+' : ''}{hdgErr.toFixed(0)}°</span></div>
                      </div>
                      <div className="bg-[#071216] p-2 rounded border border-slate-800">
                        <div className="text-slate-400 text-[10px]">指令航向 / 实际航向</div>
                        <div className="text-slate-200">{rust.desired_heading_deg.toFixed(0)}° / {ownHdgDeg.toFixed(0)}°</div>
                      </div>
                    </div>
                    <div className="text-[10px] font-mono text-slate-400 flex justify-between">
                      <span>横向偏航 XTE: <b className="text-cyan-200">{Number(v.xte_m ?? 0).toFixed(0)}m</b></span>
                      <span>指令舵角: <b className="text-slate-200">{(snapshot.ownship.rudder_cmd_rad * 180 / Math.PI).toFixed(1)}°</b></span>
                    </div>
                    <div className="max-h-32 overflow-y-auto space-y-0.5 pt-1 border-t border-slate-800/80">
                      {v.waypoints.map((wp, i) => {
                        const d = Math.hypot(wp.north_m - ownOx, wp.east_m - ownOy);
                        const active = i === v.wp_index;
                        const done = i < v.wp_index;
                        return (
                          <div key={i} className={`flex justify-between items-center px-2 py-0.5 rounded text-[10px] font-mono ${active ? 'bg-emerald-900/60 text-emerald-200 border border-emerald-600/50' : done ? 'text-emerald-500/80' : 'text-slate-400'}`}>
                            <span>{done ? '✓' : active ? '➤' : '·'} WP{i + 1} {active ? '(驶向中)' : done ? '(已过)' : ''}</span>
                            <span>({wp.north_m.toFixed(0)}, {wp.east_m.toFixed(0)}) · {d.toFixed(0)}m</span>
                          </div>
                        );
                      })}
                    </div>
                  </section>
                );
              })()}

              <section className="rounded border border-cyan-500/30 bg-[#0C182B] p-3 space-y-2">
                <div className="flex items-center justify-between">
                  <span className="text-xs font-semibold text-cyan-200">当前 3D 场景与冠军参数</span>
                  <span className="px-1.5 py-0.5 rounded text-[10px] font-mono bg-cyan-950 text-cyan-300 border border-cyan-700/50">
                    RSI 已训完 {meta.rsi_gen_completed ?? 0} 代
                  </span>
                </div>
                <div className="text-[11px] text-slate-300 font-medium leading-snug">{meta.scenario_name}</div>
                <div className="flex flex-wrap gap-1 text-[10px] font-mono">
                  <span className="px-1.5 py-0.5 rounded bg-[#131C2E] text-cyan-300">{FAMILY_LABELS[meta.family ?? ''] ?? meta.family}</span>
                  <span className="px-1.5 py-0.5 rounded bg-[#131C2E] text-slate-300">{meta.model}</span>
                  <span className="px-1.5 py-0.5 rounded bg-[#131C2E] text-slate-400">#{meta.tag}</span>
                </div>
                <div className="flex items-center justify-between text-[10px]">
                  <span className={meta.champion_is_latest ? 'text-emerald-300' : 'text-amber-300'}>
                    {meta.champion_is_latest ? '✓ 本局正使用最新训练冠军参数' : '↻ 训练中已有更新冠军（下局自动应用或点此应用）'}
                  </span>
                </div>
                <button onClick={() => setShowGenes(!showGenes)} className="w-full text-left text-[10px] text-cyan-300/90 hover:text-cyan-200 cursor-pointer py-0.5">
                  {showGenes ? '▾ 收起 16 个生效基因（对比 v6 默认）' : '▸ 展开 16 个生效基因'}
                </button>
                {showGenes && meta.applied_gene && (
                  <div className="grid grid-cols-2 gap-1 font-mono text-[10px]">
                    {GENE_LABELS.map(([k, label]) => {
                      const v = Number(meta.applied_gene?.[k] ?? 0);
                      const base = V6_DEFAULTS[k] ?? v;
                      const changed = Math.abs(v - base) > 1e-4;
                      return (
                        <div key={k} className={`flex justify-between px-1.5 py-0.5 rounded ${changed ? 'bg-cyan-950/50 border border-cyan-800/40' : 'bg-[#0B111D]'}`} title={k}>
                          <span className="text-slate-400">{label}</span>
                          <span className={changed ? 'text-cyan-200 font-semibold' : 'text-slate-300'}>{v}</span>
                        </div>
                      );
                    })}
                  </div>
                )}
                {meta.applied_gene && (
                  <div className="text-[10px] font-mono bg-emerald-950/25 border border-emerald-800/40 rounded px-2 py-1.5 text-emerald-200/90 leading-relaxed">
                    <div>策略模式: {Number(meta.applied_gene.pol_mode ?? 1) === 0 ? '显式代价权重ES' : 'PolicyModel代价网络ES'} · Simplex安全盾 <span className="text-emerald-300 font-bold">ON</span></div>
                    <div>代价乘子: {[0, 1, 2, 3].map((i) => Number(meta.applied_gene[`pw${i}`] ?? 1).toFixed(2)).join(' / ')}</div>
                    <div>盾CPA阈值: {Number(meta.applied_gene.shield_min_cpa_m ?? 45).toFixed(0)}m · 驻留: {(Number(meta.applied_gene.shield_hold_ms ?? 8000) / 1000).toFixed(1)}s</div>
                  </div>
                )}
                {meta.session_stats && (
                  <div className="text-[10px] font-mono text-slate-400 pt-1 border-t border-slate-800 flex justify-between">
                    <span>直播已完成 {meta.session_stats.episodes} 局新场景</span>
                    <span>安全 {meta.session_stats.safetyPass} · 到港 {meta.session_stats.goalPass}</span>
                  </div>
                )}
              </section>

              <section className="rounded border border-[#1E293B] bg-[#0E1522] p-3 space-y-2">
                <div className="flex items-center justify-between">
                  <span className="text-xs font-semibold text-slate-200">Rust 自动驾驶决策核心</span>
                  <span className={`px-2 py-0.5 rounded border text-[10px] font-mono ${riskColor(rust.risk)}`}>{rust.risk}</span>
                </div>
                <div className="grid grid-cols-2 gap-2 text-[11px] font-mono">
                  <div className="bg-[#0B111D] p-2 rounded border border-slate-800">
                    <div className="text-slate-500 text-[10px]">COLREGs 状态机</div>
                    <div className="text-cyan-300 font-semibold truncate" title={rust.l4_state}>{rust.l4_state}</div>
                  </div>
                  <div className="bg-[#0B111D] p-2 rounded border border-slate-800">
                    <div className="text-slate-500 text-[10px]">引用规则</div>
                    <div className="text-amber-200 truncate" title={rust.rule ?? 'none'}>{rust.rule ?? '—'}</div>
                  </div>
                </div>
                <div className="flex flex-wrap gap-1.5 text-[10px] font-mono">
                  <span className="px-1.5 py-0.5 bg-[#131C2E] rounded text-slate-300">{rust.behavior}</span>
                  {rust.gnss_spoofed && <span className="px-1.5 py-0.5 bg-rose-950 border border-rose-500/50 rounded text-rose-200">GNSS 欺骗拒绝·DR 推算</span>}
                  {rust.failsafe && <span className="px-1.5 py-0.5 bg-rose-900 rounded text-white">链路中断保护停船</span>}
                  {rust.shield_intervention_count !== undefined && (
                    <span className={`px-1.5 py-0.5 rounded border ${rust.shield_using_baseline ? 'border-amber-500/60 bg-amber-950/50 text-amber-200' : 'border-emerald-600/50 bg-emerald-950/40 text-emerald-200'}`} title={rust.shield_reason || ''}>
                      安全盾: {rust.shield_using_baseline ? '接管兜底(BC)' : '放行学习策略(AH)'} · 干预{rust.shield_intervention_count}次
                    </span>
                  )}
                  {meta.expected_rule && (
                      <span className={`px-1.5 py-0.5 rounded border ${meta.rule_cited_live ? 'border-emerald-500/50 text-emerald-300 bg-emerald-950/40' : 'border-slate-700 text-slate-400'}`}>
                        期望规则 {meta.expected_rule}: {meta.rule_cited_live ? '已引用 ✓' : '待触发'}
                      </span>
                  )}
                </div>
              </section>

              <section className="rounded border border-[#1E293B] bg-[#0E1522] p-3 space-y-2">
                <div className="flex justify-between items-center text-xs font-semibold text-slate-200">
                  <span>使命安全仪表（实时真值评分）</span>
                  <span className={`text-[11px] font-mono ${meta.pass_now ? 'text-emerald-400' : 'text-rose-400'}`}>
                    {meta.pass_now ? '✓ 严格安全达标中' : '✗ 偏离安全包线'}
                  </span>
                </div>
                <div className="grid grid-cols-3 gap-1.5 text-center font-mono">
                  <div className="bg-[#0B111D] rounded p-1.5 border border-slate-800">
                    <div className="text-[10px] text-slate-500">最小实距</div>
                    <div className={`text-sm font-bold ${meta.live.min_range_m < meta.min_cpa_m ? 'text-rose-400' : 'text-emerald-300'}`}>{meta.live.min_range_m.toFixed(1)}m</div>
                    <div className="text-[9px] text-slate-500">要求 ≥{meta.min_cpa_m}m</div>
                  </div>
                  <div className="bg-[#0B111D] rounded p-1.5 border border-slate-800">
                    <div className="text-[10px] text-slate-500">最大偏航距</div>
                    <div className={`text-sm font-bold ${meta.live.max_xte_m > meta.max_xte_m ? 'text-rose-400' : 'text-cyan-200'}`}>{meta.live.max_xte_m.toFixed(1)}m</div>
                    <div className="text-[9px] text-slate-500">上限 {meta.max_xte_m}m</div>
                  </div>
                  <div data-testid="collision-card" className={`rounded p-1.5 border ${meta.live.collision_now ? 'bg-red-900/60 border-red-400 cs-crit-flash' : meta.live.collisions > 0 ? 'bg-rose-950/30 border-rose-700/60' : 'bg-[#0B111D] border-slate-800'}`}>
                    <div className="text-[10px] text-slate-400">碰撞 / 越界</div>
                    <div className={`text-sm font-bold ${meta.live.collisions + meta.live.fence_breaches > 0 ? 'text-rose-300' : 'text-emerald-300'}`}>
                      {meta.live.collisions}/{meta.live.fence_breaches}
                    </div>
                    <div className={`text-[9px] font-mono ${meta.live.collision_now ? 'text-white font-bold' : 'text-slate-400'}`}>
                      {meta.live.collision_now ? '碰撞中! ' : '净距 '}{meta.live.hull_gap_now_m != null ? `${meta.live.hull_gap_now_m.toFixed(1)}m` : (meta.live.min_hull_gap_m != null ? `min ${meta.live.min_hull_gap_m}m` : '—')}
                    </div>
                  </div>
                </div>
                <div className="space-y-1.5 pt-1">
                  <Bar label="航速 SOG vs 指令" value={snapshot!.ownship.sog_ms} min={0} max={6} unit=" m/s" />
                  <div className="text-[10px] font-mono text-slate-400 flex justify-between">
                    <span>指令航速: {rust.desired_speed_ms.toFixed(2)} m/s</span>
                    <span>预测最小净距: {rust.plan_min_d.toFixed(0)} m</span>
                  </div>
                  <Bar label="实际舵角 (±35°)" value={snapshot!.ownship.rudder_actual_rad * 180 / Math.PI} min={-35} max={35} color="bg-amber-400" unit="°" />
                  <div className="text-[10px] font-mono text-slate-400 flex justify-between">
                    <span>指令舵角: {rust.rudder_deg.toFixed(1)}°</span>
                    <span>推力: {rust.thrust_pct.toFixed(0)}% (实际 {snapshot!.ownship.thrust_actual.toFixed(2)})</span>
                  </div>
                  <div className="text-[10px] font-mono text-slate-400 flex justify-between pt-1">
                    <span>航点进度: WP {meta && snapshot ? (rust.wp_index + 1) : '-'} / {snapshot!.waypoints.length}</span>
                    <span>时间: {snapshot!.sim_time_s.toFixed(1)} / {meta.duration_s}s</span>
                  </div>
                </div>
              </section>

              <section className="rounded border border-cyan-900/40 bg-[#0B1622] p-3 space-y-1.5">
                <div className="flex justify-between items-center text-xs font-semibold text-cyan-200">
                  <span>感知融合链（Rust TrackManager）</span>
                  <span className={`px-1.5 py-0.5 rounded text-[10px] font-mono ${(meta.perception?.mode ?? 'raw_plots') === 'off' ? 'bg-slate-800 text-slate-400' : 'bg-cyan-950 text-cyan-200 border border-cyan-700/50'}`}>
                    {meta.perception?.mode === 'nmea' ? 'NMEA0183/N2K → SensorFeed' : meta.perception?.mode === 'raw_plots' ? '原始点迹 raw_plots' : '直接观测（未开融合）'}
                  </span>
                </div>
                {meta.perception && meta.perception.mode !== 'off' ? (
                  <div className="text-[11px] font-mono text-slate-300 space-y-0.5">
                    <div className="flex justify-between"><span className="text-slate-400">TrackManager 融合航迹数</span><b className="text-cyan-300">{meta.perception.fused_count}</b></div>
                    {meta.perception.mode === 'raw_plots' && (
                      <div className="flex justify-between"><span className="text-slate-400">本拍输入原始点迹</span><span>{meta.perception.raw_count}</span></div>
                    )}
                    {meta.perception.mode === 'nmea' && (
                      <div className="flex justify-between"><span className="text-slate-400">累计拒绝坏 NMEA 语句</span><span className={meta.perception.bad_sentences > 0 ? 'text-amber-300' : 'text-emerald-300'}>{meta.perception.bad_sentences}</span></div>
                    )}
                    <div className="text-[10px] text-slate-500 leading-snug pt-0.5">含漏报 / 海杂波虚警 / 扫描与管线延迟 / 遮挡点迹，仅融合航迹进入策略与安全盾（不读目标真值）</div>
                  </div>
                ) : (
                  <div className="text-[10px] text-slate-400">当前为直接观测模式；点上方「感知链」按钮可切换为原始点迹融合或 NMEA/N2K 总线模式。</div>
                )}
              </section>

              <section className="rounded border border-emerald-800/50 bg-[#0A1A18] p-3 space-y-2" data-testid="ais-live-panel">
                <div className="flex items-center justify-between gap-2">
                  <span className="text-xs font-semibold text-emerald-200">实时 AIS（Pelyr OPEN-AIS）</span>
                  <span className={`px-1.5 py-0.5 rounded text-[10px] font-mono border ${
                    meta.ais_live?.state === 'live'
                      ? 'bg-emerald-950 text-emerald-300 border-emerald-500/60'
                      : meta.ais_live?.state === 'error' || meta.ais_live?.state === 'rate_limited'
                        ? 'bg-amber-950 text-amber-300 border-amber-500/50'
                        : 'bg-slate-900 text-slate-300 border-slate-600/60'
                  }`}>
                    {meta.ais_live?.state === 'live' ? '● LIVE' : meta.ais_live?.state === 'no_key' ? '待填 Key' : meta.ais_live?.state === 'disabled' ? '已关闭' : meta.ais_live?.state ?? '…'}
                  </span>
                </div>
                <div className="text-[11px] leading-snug text-emerald-100/90">
                  {meta.ais_live?.status_text ?? '正在读取 AIS 状态…'}
                </div>
                {meta.ais_live && (
                  <div className="grid grid-cols-3 gap-1.5 text-center font-mono text-[11px]">
                    <div className="bg-[#061210] rounded p-1.5 border border-emerald-900/50">
                      <div className="text-[9px] text-slate-400">视域真实 AIS</div>
                      <div className="text-emerald-300 font-bold text-sm">{meta.ais_live.vessels_in_view}</div>
                    </div>
                    <div className="bg-[#061210] rounded p-1.5 border border-emerald-900/50">
                      <div className="text-[9px] text-slate-400">DR 推算</div>
                      <div className="text-amber-300 font-bold text-sm">{meta.ais_live.dr_count}</div>
                    </div>
                    <div className="bg-[#061210] rounded p-1.5 border border-emerald-900/50">
                      <div className="text-[9px] text-slate-400">最近实船距</div>
                      <div className="text-cyan-200 font-bold text-xs pt-0.5">
                        {meta.ais_live.min_real_ais_range_m != null ? `${(meta.ais_live.min_real_ais_range_m / 1000).toFixed(2)}km` : '—'}
                      </div>
                    </div>
                  </div>
                )}
                <div className="text-[10px] font-mono text-slate-400 flex justify-between">
                  <span>Key 状态: {meta.ais_live?.configured ? '已配置（服务端保密）' : '未配置'}</span>
                  <span>最近拉取: {meta.ais_live?.last_poll_at ? new Date(meta.ais_live.last_poll_at).toLocaleTimeString() : '—'}</span>
                </div>
                <div className="flex items-center gap-1.5">
                  <input
                    type="password"
                    value={aisKeyInput}
                    onChange={(e) => setAisKeyInput(e.target.value)}
                    placeholder={meta.ais_live?.configured ? '已保存 Key（输入新 Key 可覆盖）' : '粘贴免费 Pelyr Key（pk_...）'}
                    autoComplete="off"
                    className="flex-1 min-w-0 bg-[#07110F] border border-emerald-800/60 rounded px-2 py-1 text-[11px] text-emerald-100 placeholder:text-slate-500 font-mono"
                    data-testid="ais-key-input"
                  />
                  <button
                    onClick={saveAisKey}
                    className="px-2.5 py-1 rounded bg-emerald-700 hover:bg-emerald-600 text-white text-[11px] font-semibold cursor-pointer shrink-0"
                    data-testid="ais-key-save"
                  >保存</button>
                </div>
                <div className="flex items-center justify-between gap-1.5 text-[10px]">
                  <label className="flex items-center gap-1 text-slate-300">
                    范围
                    <select
                      value={aisRadiusKm}
                      onChange={(e) => { const km = Number(e.target.value); setAisRadiusKm(km); send({ type: 'set_ais_config', bboxRadiusKm: km }); }}
                      className="bg-[#07110F] border border-slate-700 rounded px-1 py-0.5 text-slate-200"
                    >
                      {[5, 8, 12, 20].map((km) => <option key={km} value={km}>{km} km</option>)}
                    </select>
                  </label>
                  <button
                    onClick={() => send({ type: 'set_ais_config', provider: meta.ais_live?.provider === 'off' ? 'pelyr' : 'off' })}
                    className="px-2 py-0.5 rounded border border-slate-600 text-slate-200 hover:border-emerald-400 cursor-pointer"
                  >{meta.ais_live?.provider === 'off' ? '开启实时 AIS' : '关闭实时 AIS'}</button>
                  {meta.ais_live?.configured && (
                    <button
                      onClick={() => { send({ type: 'set_ais_config', clearKey: true }); setAisKeySavedMsg('已清除已保存的 Key'); }}
                      className="px-2 py-0.5 rounded border border-rose-700/60 text-rose-300 hover:bg-rose-950 cursor-pointer"
                    >清除 Key</button>
                  )}
                </div>
                {aisKeySavedMsg && <div className="text-[10px] text-cyan-300">{aisKeySavedMsg}</div>}
                <div className="text-[10px] leading-relaxed text-slate-400 border-t border-emerald-900/40 pt-1.5">
                  免费 Key 申请：<a href="https://dashboard.pelyr.com/stream" target="_blank" rel="noreferrer" className="text-cyan-300 underline hover:text-cyan-200">dashboard.pelyr.com/stream ↗</a>（需开启 https 权限）。原 AISstream 将于 2026-12-31 停服，故改用 Pelyr。<br />
                  免费档限速 2 次/分钟，本系统每 32s 轮询 + COG/SOG 航位推算（超过 40s 标琥珀色 DR，15 分钟剔除）。真实 AIS 作为外部 AIS 传感器报文进入感知融合链，不读仿真目标真值。{(meta.live as any).land_guard_count > 0 && (
                    <span className="block text-emerald-300 mt-0.5">防搁浅护栏已介入 {meta.live.land_guard_count} 次（岸壁物理不可穿透）</span>
                  )}
                </div>
              </section>

              <section className="rounded border border-[#1E293B] bg-[#0E1522] p-3 space-y-2">
                <div className="text-xs font-semibold text-slate-200">IvP / 效用分解与规划器证据</div>
                <div className="space-y-1">
                  <Bar label="航点跟踪 waypoint" value={rust.objectives.waypoint} min={-0.4} max={0.4} />
                  <Bar label="速度跟踪 speed" value={rust.objectives.speed} min={-0.2} max={0.2} />
                  <Bar label="避碰安全 cpa_safety" value={rust.objectives.cpa} min={-0.5} max={0.5} color="bg-emerald-400" />
                  <Bar label="COLREGs 合规" value={rust.objectives.colregs} min={-0.5} max={0.5} color="bg-amber-400" />
                </div>
                <div className="text-[10px] leading-relaxed font-mono text-slate-400 bg-[#080C14] p-2 rounded border border-slate-800/80 max-h-28 overflow-y-auto break-all">
                  {rust.explanation}
                </div>
              </section>

              {results.length > 0 && (
                <section className="rounded border border-[#1E293B] bg-[#0E1522] p-3 space-y-1.5">
                  <div className="text-xs font-semibold text-slate-200">近期 AI 新场景直播结果（最新在前）</div>
                  {results.map((r, idx) => (
                    <div key={`${r.scenario_id}-${idx}`} className="flex items-center justify-between text-[11px] font-mono bg-[#0B111D] px-2 py-1 rounded border border-slate-800/80">
                      <div className="truncate max-w-[165px]" title={r.scenario_name}>
                        <div className="truncate text-slate-300">{r.scenario_id}</div>
                        <div className="text-[9px] text-slate-500">{FAMILY_LABELS[r.family ?? ''] ?? r.family ?? ''}</div>
                      </div>
                      <span className="flex gap-1 text-[10px] font-mono">
                        <span className={r.safety_pass ? 'text-emerald-400' : 'text-rose-400'}>{r.safety_pass ? '安全' : '风险'}</span>
                        <span className={r.final_wp_reached ? 'text-cyan-300' : 'text-slate-500'}>{r.final_wp_reached ? '到港' : '未到港'}</span>
                        <span className="text-slate-500">R={Math.round(r.min_range_m)}m</span>
                      </span>
                    </div>
                  ))}
                </section>
              )}
            </>
          )}
        </aside>
      </div>
    </div>
  );
}

export default CloudSupervisorApp;
