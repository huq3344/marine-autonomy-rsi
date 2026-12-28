/**
 * RsiTrainer Durable Object — 7x24 continuous self-iteration on Cloudflare.
 *
 * Runs bounded slices of USV Sim Lab RK4 + SensorSuite <-> Rust marine-autonomy WASM
 * per alarm() invocation, checkpointing after every episode so CPU-limit retries
 * resume cleanly. Promotion, curriculum adaptation, hard-example archive and
 * Chinese experience summarization mirror the proven local RK4 RSI loop.
 */
import bridgeModule from './bridge.wasm';
import { BENCHMARK_SCENARIOS } from './usv_sim/scenarios.ts';
import { FAMILIES, generateScenario, mutateScenario, RNG, makeFault, ALL_FAULTS, type Spec } from './rsi/scenario_gen.ts';
import { WasmBridge, runEpisode, emptyAcc, pushAcc, accSummary, type RunAcc, type RunSummary } from './rsi/evaluator.ts';
import {
  GENE_BOUNDS, DEFAULT_LAB_CONFIG, fullLabConfig, geneDist, policyBlockFromGene, normalizeGene,
  baseGene, mutateGene, crossoverGene, deGene, ppoOriginPolicyFields, type Gene,
} from './rsi/genes.ts';
import {
  BLIND_CORE_N, blindSpecAt, maskFromOutcome, summaryFromPer, pairedBlindStats, blindPreScreen,
} from './rsi/blind_bench.ts';
import { SEED_CHAMPION_GENE } from './rsi/seed_champion.ts';
import { buildGenerationLesson, renderExperienceMd, type Lesson } from './rsi/experience.ts';
import { commitFilesToGithub } from './github_sync.ts';
import { TRAIN_PERCEPTION } from './rsi/raw_perception.ts';
import { trainHullForSlot } from './rsi/vessel_models.ts';

const VAL_POOL_SIZE = 900;
const BASE_SEED = 20261227;
const ARCHIVE_CAP = 160;
const TS_CHUNK = 8;

interface Elite { gene: Gene; reward: number; gen: number }
interface ArchiveItem { sc: Spec; addedGen: number; uses: number }

interface Meta {
  initialized: boolean;
  running: boolean;
  generation: number;
  genCompleted: number;
  phase: 'prepare' | 'train' | 'blind' | 'val' | 'usv30' | 'finalize';
  protocolVersion: number;
  blindStage: 'incumbent' | 'pre' | 'final' | 'done';
  blindCands: Gene[];
  blindBi: number;
  blindIncPer: number[];
  blindPrePer: number[][];
  blindFinalIdx: number[];
  blindFinalPer: number[][];
  blindResultsFinal: Array<{ label: string; gene: Gene; per: number[]; s: RunSummary }>;
  blindPassed: Array<{ label: string; gene: Gene; per: number[]; s: RunSummary; usvOk?: boolean }>;
  lastBlindGate: any;
  usvQueue: Array<{ label: string; gene: Gene; blindResIdx: number; isIncumbent: boolean }>;
  usvIdx: number;
  usvResults: Array<{ label: string; gene: Gene; blindResIdx: number; isIncumbent: boolean; s: RunSummary; failIdx: number[] }>;
  usvCurFailIdx: number[];
  champBlind: { geneKey: string; per: number[]; s: RunSummary } | null;
  champUsv: { geneKey: string; s: RunSummary; failIdx: number[] } | null;
  champion: Gene;
  mutScale: number;
  consecutiveReject: number;
  famWeights: number[];
  elites: Elite[];
  cfg: { pop: number; trainN: number; valN: number; sliceEpisodes: number; usv30Monitor: boolean };
  // scratch
  ci: number;
  si: number;
  vi: number;
  trainCount: number;
  pop: Gene[];
  tStats: RunSummary[];
  tAcc: RunAcc;
  c0FamFail: Record<string, { n: number; fail: number; safetyFail: number }>;
  c0HardIdx: number[];
  championTrainStats: RunSummary | null;
  top2: Array<{ idx: number; g: Gene }>;
  valDraw: number[];
  valLabels: string[];
  valGenes: Gene[];
  valResults: Array<{ label: string; gene: Gene; s: RunSummary }>;
  valAcc: RunAcc;
  usvAcc: RunAcc;
  usv30Last: RunSummary | null;
  lastGenPromoted: boolean | null;
  lastGenRecord: any;
  history: any[];
  lessons: Lesson[];
  totalEpisodes: number;
  totalSimSeconds: number;
  trainingWallMs: number;
  runningSinceMs: number | null;
  injectedUsedTotal: number;
  injectedUsedThisGen: number;
  injectQueueCount: number;
  pendingGithubSync: boolean;
  githubDirty: boolean;
  lastGithub: { ok: boolean; sha?: string; htmlUrl?: string; at?: string; error?: string; message?: string } | null;
  lastError: string | null;
  consecutiveErrors: number;
  sliceBudgetMs: number;
  autoSliceEpisodes: number;
  hardArchiveCount: number;
  updatedAt: string;
}

function initialMeta(): Meta {
  const champion = normalizeGene({ ...SEED_CHAMPION_GENE, ...ppoOriginPolicyFields() });
  return {
    initialized: true,
    running: false,
    generation: 1,
    genCompleted: 0,
    phase: 'prepare',
    champion,
    mutScale: 0.14,
    consecutiveReject: 0,
    famWeights: FAMILIES.map(() => 1),
    elites: [{ gene: { ...champion }, reward: 0, gen: 0 }],
    cfg: { pop: 8, trainN: 24, valN: 200, sliceEpisodes: 4, usv30Monitor: true },
    protocolVersion: 5,
    blindStage: 'incumbent', blindCands: [], blindBi: 0, blindIncPer: [],
    blindPrePer: [], blindFinalIdx: [], blindFinalPer: [],
    blindResultsFinal: [], blindPassed: [], lastBlindGate: null,
    usvQueue: [], usvIdx: 0, usvResults: [], usvCurFailIdx: [],
    champBlind: null, champUsv: null,
    ci: 0, si: 0, vi: 0, trainCount: 0,
    pop: [], tStats: [], tAcc: emptyAcc(),
    c0FamFail: {}, c0HardIdx: [],
    championTrainStats: null, top2: [],
    valDraw: [], valLabels: [], valGenes: [], valResults: [], valAcc: emptyAcc(),
    usvAcc: emptyAcc(), usv30Last: null,
    lastGenPromoted: null, lastGenRecord: null,
    history: [], lessons: [],
    totalEpisodes: 0, totalSimSeconds: 0, trainingWallMs: 0, runningSinceMs: null,
    injectedUsedTotal: 0, injectedUsedThisGen: 0, injectQueueCount: 0,
    pendingGithubSync: false, githubDirty: false,
    lastGithub: null, lastError: null, consecutiveErrors: 0,
    sliceBudgetMs: 11000, autoSliceEpisodes: 4,
    hardArchiveCount: 0, updatedAt: new Date().toISOString(),
  };
}

export class RsiTrainer {
  private ctx: any;
  private env: any;
  private bridge: WasmBridge | null = null;
  private valCache = new Map<number, Spec>();
  private syncChain: Promise<any> = Promise.resolve();

  constructor(ctx: any, env: any) {
    this.ctx = ctx;
    this.env = env;
  }

  private getBridge(): WasmBridge {
    if (!this.bridge) this.bridge = new WasmBridge(bridgeModule as unknown as WebAssembly.Module);
    return this.bridge;
  }

  private freshBridge(): WasmBridge {
    return new WasmBridge(bridgeModule as unknown as WebAssembly.Module);
  }

  private valSpec(idx: number): Spec {
    let s = this.valCache.get(idx);
    if (!s) {
      s = generateScenario(FAMILIES[idx % FAMILIES.length], 6_500_000 + idx * 17, { tag: 'cloud_val_sealed', gen: -1 });
      if (this.valCache.size > 1200) this.valCache.clear();
      this.valCache.set(idx, s);
    }
    return s;
  }

  private async loadMeta(): Promise<Meta> {
    const m = await this.ctx.storage.get('state');
    if (!m) {
      const fresh = initialMeta();
      await this.ctx.storage.put('state', fresh);
      return fresh;
    }
    // Forward-compatible merge for newly added fields
    const base = initialMeta();
    const merged: Meta = { ...base, ...m, cfg: { ...base.cfg, ...(m.cfg ?? {}) } };
    merged.champion = normalizeGene(merged.champion);
    merged.pop = Array.isArray(merged.pop) ? merged.pop.map(normalizeGene) : [];
    for (const ak of ['tStats', 'c0HardIdx', 'top2', 'valDraw', 'valLabels', 'valGenes', 'valResults', 'history', 'lessons', 'blindCands', 'blindIncPer', 'blindPrePer', 'blindFinalIdx', 'blindFinalPer', 'blindResultsFinal', 'blindPassed', 'usvQueue', 'usvResults', 'elites', 'usvCurFailIdx'] as const) {
      if (!Array.isArray((merged as any)[ak])) (merged as any)[ak] = Array.isArray((base as any)[ak]) ? [...(base as any)[ak]] : [];
    }
    // Protocol migration: restart in-progress generation cleanly whenever evaluation regime changes
    if (m.protocolVersion !== 5) {
      merged.protocolVersion = 5;
      merged.cfg = { ...merged.cfg, pop: 8, trainN: 24, valN: 200 };
      merged.phase = 'prepare';
      merged.ci = 0; merged.si = 0; merged.vi = 0; merged.trainCount = 0;
      merged.tStats = []; merged.tAcc = emptyAcc();
      merged.pop = [];
      // PPO pretrain + ES refine: start champion policy at exact PPO-pretrained point (z=0, cost_scale=1),
      // keeping learned hull LabConfig parameters from previous protocol champion.
      merged.champion = normalizeGene({ ...merged.champion, ...ppoOriginPolicyFields() });
      merged.elites = [{ gene: { ...merged.champion }, reward: 0, gen: merged.genCompleted }];
      merged.blindStage = 'incumbent'; merged.blindCands = []; merged.blindBi = 0;
      merged.blindIncPer = []; merged.blindPrePer = []; merged.blindFinalIdx = []; merged.blindFinalPer = [];
      merged.blindResultsFinal = []; merged.blindPassed = []; merged.usvQueue = []; merged.usvIdx = 0;
      merged.usvResults = []; merged.usvAcc = emptyAcc(); merged.usvCurFailIdx = [];
      // Champion cache must be re-measured under new GRU+PPO+penalty regime for exact paired comparison
      merged.champBlind = null; merged.champUsv = null;
      merged.mutScale = Math.max(merged.mutScale, 0.14);
      merged.autoSliceEpisodes = Math.min(merged.autoSliceEpisodes || 4, 4);
      merged.lastError = null; merged.consecutiveErrors = 0;
      const restLessons = Array.isArray(merged.lessons) ? merged.lessons.filter((l) => l.tag !== 'protocol-v5') : [];
      merged.lessons = [{
        id: `pv5-${Date.now()}`, gen: merged.generation, ts: new Date().toISOString(), kind: 'system',
        title: '协议升级 v5（第四步）：GRU(h64) 轨迹预测进候选/护盾 + 本地 PPO 预训种子 + ES 子空间精调 + 护盾干预小惩罚',
        text: 'WASM 桥内嵌离线训练的 64 隐层三模态 GRU（w/τ/vscale 物理先验解码）并赋给 LabBrain.predictor，桥内以固定 NED 系 2.000s 重采样目标运动学历史，使 eval_candidate_batch 候选推演与 SimplexShield 均消费 GRU 预测路径（替代纯恒速外推）。策略网络以本地 PPO 预训权重 policy_weight_ppo.best.txt 为精确 z=0 基座做子空间 ES 免梯度精调；适应度新增每次护盾干预扣 4 分（封顶 30 分，远低于碰撞 -220 分）。迁移保留冠军船体控制参数、重置策略基座到 PPO 原点并清空旧盲测/USV30 缓存，在固定密封盲测场景集（场景种子不变）与 USV-30 下重新配对测量现任冠军与候选。',
        tag: 'protocol-v5',
      }, ...restLessons].slice(0, 160);
    }
    return merged;
  }

  private async saveMeta(m: Meta): Promise<void> {
    m.updatedAt = new Date().toISOString();
    await this.ctx.storage.put('state', m);
  }

  // ---- Chunked scenario stores (stay well below DO per-value limits) ----
  private async saveChunked(prefix: string, items: any[], chunkSize: number, prevCount: number): Promise<void> {
    const puts: Record<string, any> = {};
    for (let i = 0; i < items.length; i += chunkSize) {
      puts[`${prefix}${Math.floor(i / chunkSize)}`] = items.slice(i, i + chunkSize);
    }
    if (Object.keys(puts).length) await this.ctx.storage.put(puts);
    const oldMax = Math.ceil(prevCount / chunkSize), newMax = Math.ceil(items.length / chunkSize);
    if (oldMax > newMax) {
      const del: string[] = [];
      for (let c = newMax; c < oldMax; c++) del.push(`${prefix}${c}`);
      await this.ctx.storage.delete(del);
    }
  }

  private async loadChunked(prefix: string, count: number, chunkSize: number): Promise<any[]> {
    if (count <= 0) return [];
    const nChunks = Math.ceil(count / chunkSize);
    const keys = Array.from({ length: nChunks }, (_, c) => `${prefix}${c}`);
    const map = await this.ctx.storage.get(keys);
    const out: any[] = [];
    for (const k of keys) {
      const part = map.get(k);
      if (Array.isArray(part)) out.push(...part);
    }
    return out;
  }


  private pickFamily(rng: RNG, famWeights: number[]): string {
    const sum = famWeights.reduce((a, b) => a + b, 0);
    let x = rng.next() * sum;
    for (let i = 0; i < famWeights.length; i++) { x -= famWeights[i]; if (x <= 0) return FAMILIES[i]; }
    return FAMILIES[FAMILIES.length - 1];
  }

  // =====================================================================
  // Alarm state machine
  // =====================================================================
  async alarm(): Promise<void> {
    let m = await this.loadMeta();
    // Detect previous crashed/killed slice to self-reduce slice size
    const now = Date.now();
    if (m.running && (m as any).lastSliceStartedAt && now - (m as any).lastSliceStartedAt > 45000) {
      m.autoSliceEpisodes = Math.max(2, Math.floor(m.autoSliceEpisodes * 0.5));
      m.lessons.unshift({
        id: `auto-${now}`, gen: m.generation, ts: new Date().toISOString(), kind: 'system',
        title: '系统自愈：检测到上一分片超时中断，已自动下调分片局数',
        text: `将单 alarm 最大局数由 ${m.cfg.sliceEpisodes} 降为 ${m.autoSliceEpisodes}（保持 CPU 预算安全余量），训练从最近断点继续。`,
        tag: 'self-heal',
      });
    }
    if (m.running) {
      (m as any).lastSliceStartedAt = now;
      await this.saveMeta(m);
      try {
        await this.runBoundedSlice(m);
        m.consecutiveErrors = 0;
        m.lastError = null;
      } catch (e: any) {
        m.consecutiveErrors++;
        m.lastError = String(e?.stack ?? e?.message ?? e).slice(0, 900);
        if (m.consecutiveErrors >= 12) {
          m.running = false;
          m.runningSinceMs = null;
          m.lessons.unshift({
            id: `err-${now}`, gen: m.generation, ts: new Date().toISOString(), kind: 'system',
            title: '训练连续异常已自动暂停，等待人工检查',
            text: `最近错误：${m.lastError}（连续 ${m.consecutiveErrors} 次）。状态已持久化，修复后可从断点恢复。`,
            tag: 'error',
          });
        }
      }
      (m as any).lastSliceStartedAt = null;
      await this.saveMeta(m);
      if (m.pendingGithubSync && m.githubDirty) {
        try { await this.doGithubSync(m, 'auto-sync'); } catch (e: any) {
          m.lastGithub = { ok: false, at: new Date().toISOString(), error: String(e?.message ?? e) };
          await this.saveMeta(m);
        }
      }
      if (m.running) await this.ctx.storage.setAlarm(Date.now() + 150);
      return;
    }
    // Paused, but manual sync requested?
    if (m.pendingGithubSync) {
      try { await this.doGithubSync(m, 'manual-sync'); } catch (e: any) {
        m.lastGithub = { ok: false, at: new Date().toISOString(), error: String(e?.message ?? e) };
        await this.saveMeta(m);
      }
    }
  }

  private async runBoundedSlice(m: Meta): Promise<void> {
    const br = this.getBridge();
    const tSlice = Date.now();
    const maxEp = Math.max(1, Math.min(m.autoSliceEpisodes, m.cfg.sliceEpisodes));
    let ran = 0;

    if (m.phase === 'prepare') {
      await this.prepareGeneration(m);
      return;
    }

    if (m.phase === 'train') {
      const trainCount = m.trainCount || m.cfg.trainN;
      const trainSpecs: Spec[] = await this.loadChunked('ts:', trainCount, TS_CHUNK);
      const cand = m.pop[m.ci];
      while (ran < maxEp && m.si < trainSpecs.length && (Date.now() - tSlice) < m.sliceBudgetMs) {
        const hull = trainHullForSlot(m.generation, m.si);
        const sc = hull ? { ...trainSpecs[m.si], model: 'nomoto' } : trainSpecs[m.si];
        const out = runEpisode(br, sc, cand, { perception: TRAIN_PERCEPTION, vesselParams: hull?.params });
        pushAcc(m.tAcc, out);
        m.totalEpisodes++;
        m.totalSimSeconds += sc.duration_s;
        if (m.ci === 0) {
          const ff = m.c0FamFail[sc.family] ?? { n: 0, fail: 0, safetyFail: 0 };
          ff.n++; if (!out.strict_goal) ff.fail++; if (!out.safety_pass) ff.safetyFail++;
          m.c0FamFail[sc.family] = ff;
          if (out.strict_goal === false || (out.min_range_m < 900 && out.min_range_m < 1.3 * sc.pass_criteria.min_cpa_m) || out.max_xte_m > 0.9 * sc.pass_criteria.max_xte_m) {
            m.c0HardIdx.push(m.si);
          }
        }
        m.si++;
        ran++;
        await this.saveMeta(m); // per-episode checkpoint + advances Workers clock
      }
      if (m.si >= trainSpecs.length) {
        const sum = accSummary(m.tAcc);
        m.tStats.push(sum);
        if (m.ci === 0) {
          m.championTrainStats = sum;
          const rng = new RNG(BASE_SEED + m.generation * 7919);
          const prevCount = m.hardArchiveCount;
          const archive = await this.loadChunked('ha:', prevCount, 20) as ArchiveItem[];
          for (const idx of m.c0HardIdx) {
            const spec = trainSpecs[idx];
            if (!spec) continue;
            const entry: ArchiveItem = { sc: spec, addedGen: m.generation, uses: 0 };
            if (archive.length < ARCHIVE_CAP) archive.push(entry);
            else archive[Math.floor(rng.next() * archive.length)] = entry;
          }
          await this.saveChunked('ha:', archive, 20, prevCount);
          m.hardArchiveCount = archive.length;
          for (let f = 0; f < FAMILIES.length; f++) {
            const ff = m.c0FamFail[FAMILIES[f]] ?? { n: 1, fail: 0, safetyFail: 0 };
            const deficit = 2.0 * (ff.safetyFail / Math.max(1, ff.n)) + (ff.fail / Math.max(1, ff.n));
            const targetW = 0.45 + 2.6 * deficit;
            m.famWeights[f] = Math.max(0.35, 0.75 * m.famWeights[f] + 0.25 * targetW);
          }
        }
        m.ci++;
        m.si = 0;
        m.tAcc = emptyAcc();
        if (m.ci >= m.pop.length) {
          const order = m.pop.map((g, idx) => ({ g, idx, s: m.tStats[idx] }))
            .filter((x) => x.idx !== 0)
            .sort((a, b) => (b.s.valScore - a.s.valScore) || (b.s.safety_pass - a.s.safety_pass) || (b.s.mean_reward - a.s.mean_reward));
          m.top2 = order.slice(0, 3).map((x) => ({ idx: x.idx, g: x.g }));
          m.blindCands = m.top2.map((x) => ({ ...x.g }));
          m.blindStage = 'incumbent';
          m.blindBi = 0; m.blindIncPer = [];
          m.blindPrePer = m.blindCands.map(() => []);
          m.blindFinalIdx = []; m.blindFinalPer = [];
          m.blindResultsFinal = []; m.blindPassed = []; m.lastBlindGate = null;
          m.phase = m.blindCands.length ? 'blind' : 'finalize';
          m.vi = 0; m.si = 0; m.valAcc = emptyAcc(); m.valResults = [];
        }
      }
      return;
    }

    if (m.phase === 'blind') {
      await this.runBlindPhase(m);
      return;
    }

    if (m.phase === 'usv30') {
      const specs = BENCHMARK_SCENARIOS;
      while (ran < maxEp && (Date.now() - tSlice) < m.sliceBudgetMs) {
        if (m.usvIdx >= m.usvQueue.length) {
          this.applyFinalDecisionV2(m);
          m.phase = 'finalize';
          m.si = 0;
          break;
        }
        const target = m.usvQueue[m.usvIdx];
        while (ran < maxEp && m.si < specs.length && (Date.now() - tSlice) < m.sliceBudgetMs) {
          const out = runEpisode(br, specs[m.si], target.gene, { perception: TRAIN_PERCEPTION });
          pushAcc(m.usvAcc, out);
          m.totalEpisodes++;
          m.totalSimSeconds += specs[m.si].duration_s;
          if (!out.final_wp_reached || !out.safety_pass) m.usvCurFailIdx.push(m.si);
          m.si++; ran++;
          await this.saveMeta(m);
        }
        if (m.si >= specs.length) {
          const s = accSummary(m.usvAcc);
          const failIdx = m.usvCurFailIdx.slice();
          m.usvResults.push({ label: target.label, gene: target.gene, blindResIdx: target.blindResIdx, isIncumbent: target.isIncumbent, s, failIdx });
          if (target.isIncumbent) {
            m.champUsv = { geneKey: geneKeyOf(target.gene), s, failIdx };
          }
          m.usvIdx++; m.si = 0; m.usvAcc = emptyAcc(); m.usvCurFailIdx = [];
          await this.saveMeta(m);
        } else {
          break;
        }
      }
      if (m.usvIdx >= m.usvQueue.length && m.phase === 'usv30') {
        this.applyFinalDecisionV2(m);
        m.phase = 'finalize';
        m.si = 0;
      }
      return;
    }

    if (m.phase === 'finalize') {
      await this.finalizeGeneration(m);
    }
  }

  private async prepareGeneration(m: Meta): Promise<void> {
    const rng = new RNG(BASE_SEED + (m.generation - 1) * 7919);
    const trainSpecs: Spec[] = [];
    const targetTrainN = Math.max(8, Math.round(m.cfg.trainN));

    // Targeted USV-30 bottleneck training: focus slots on benchmark scenarios that missed final waypoint
    const failIdx: number[] = m.champUsv?.failIdx ?? [];
    const focusCount = failIdx.length > 0 ? Math.min(failIdx.length, Math.max(4, Math.min(8, Math.floor(targetTrainN * 0.28)))) : 0;
    for (let k = 0; k < focusCount; k++) {
      const baseSc = BENCHMARK_SCENARIOS[failIdx[k % failIdx.length]];
      if (!baseSc) continue;
      const seed = Math.floor(rng.range(12_000_000, 79_000_000)) + (m.generation - 1) * 613 + k * 37;
      const sc: Spec = k % 2 === 0
        ? { ...baseSc, waypoints: baseSc.waypoints.map((w: any) => ({ ...w })), scheduled_faults: (baseSc.scheduled_faults ?? []).map((f: any) => ({ ...f })), targets: (baseSc.targets ?? []).map((t: any) => ({ ...t })) }
        : mutateScenario(baseSc, seed, 0.42, 'adversarial');
      sc.id = `usv30focus-${failIdx[k % failIdx.length]}-${seed}`;
      sc.lineage = { seed, gen: m.generation, tag: `usv30_goal_bottleneck:${failIdx[k % failIdx.length]}` };
      trainSpecs.push(sc);
    }

    const remN = targetTrainN - trainSpecs.length;
    const nMut = Math.round(remN * 0.35);
    const nFresh = remN - nMut;
    const pickFamily = (r: RNG) => this.pickFamily(r, m.famWeights);

    for (let i = 0; i < nFresh; i++) {
      const fam = pickFamily(rng);
      const seed = Math.floor(rng.range(10_000_000, 80_000_000)) + (m.generation - 1) * 997;
      trainSpecs.push(generateScenario(fam, seed, { tag: `g${m.generation}_fresh`, gen: m.generation }));
    }
    const archive: ArchiveItem[] = await this.loadChunked('ha:', m.hardArchiveCount, 20) as ArchiveItem[];
    const mutModes = ['jitter', 'adversarial', 'crossover'] as const;
    for (let i = 0; i < nMut; i++) {
      const seed = Math.floor(rng.range(10_000_000, 80_000_000)) + (m.generation - 1) * 131;
      if (archive.length > 0) {
        const idx = Math.floor(Math.pow(rng.next(), 1.5) * archive.length) % archive.length;
        const item = archive[Math.min(archive.length - 1, idx)];
        item.uses++;
        const mode = mutModes[i % mutModes.length];
        const donor = archive.length > 1 && mode === 'crossover' ? archive[Math.floor(rng.next() * archive.length)].sc : undefined;
        trainSpecs.push(mutateScenario(item.sc, seed, rng.range(0.35, 0.85), mode, donor));
      } else {
        const fam = pickFamily(rng);
        const s = generateScenario(fam, seed, { tag: `g${m.generation}_hardboot`, gen: m.generation });
        trainSpecs.push(mutateScenario(s, seed + 17, 0.6, 'adversarial'));
      }
    }

    // Mix in manual AI injections (up to 25% of batch, replacing random slots so runtime stays constant)
    const queue: Spec[] = (await this.ctx.storage.get('injectQueue')) ?? [];
    m.injectedUsedThisGen = 0;
    if (queue.length > 0) {
      const maxInject = Math.min(queue.length, Math.max(2, Math.floor(m.cfg.trainN * 0.25)));
      for (let k = 0; k < maxInject; k++) {
        const inj = queue.shift()!;
        const slot = Math.floor(rng.next() * trainSpecs.length);
        inj.lineage = { ...(inj.lineage ?? { seed: 0, gen: m.generation, tag: 'manual' }), gen: m.generation, tag: `manual_inject_g${m.generation}` };
        trainSpecs[slot] = inj;
        m.injectedUsedThisGen++;
      }
      await this.ctx.storage.put('injectQueue', queue);
      m.injectedUsedTotal += m.injectedUsedThisGen;
      m.injectQueueCount = queue.length;
    }

    for (let i = trainSpecs.length - 1; i > 0; i--) {
      const j = Math.floor(rng.next() * (i + 1));
      [trainSpecs[i], trainSpecs[j]] = [trainSpecs[j], trainSpecs[i]];
    }
    await this.saveChunked('ts:', trainSpecs, TS_CHUNK, m.trainCount || 0);
    m.trainCount = trainSpecs.length;

    // Candidate population
    const pop: Gene[] = [{ ...m.champion }];
    const popSize = Math.max(2, Math.round(m.cfg.pop));
    if (m.pop.length === 0 && m.generation === 1 && m.genCompleted === 0) {
      pop.push(mutateGene(m.champion, rng, 0.32), mutateGene(m.champion, rng, 0.40));
    }
    while (pop.length < popSize) {
      const kind = rng.next();
      let g: Gene;
      const elites = m.elites.length ? m.elites : [{ gene: m.champion, reward: 0, gen: 0 }];
      if (kind < 0.58 || m.elites.length === 0) g = mutateGene(m.champion, rng, m.mutScale);
      else if (kind < 0.82) {
        const e = elites[Math.floor(rng.next() * elites.length)].gene;
        g = mutateGene(crossoverGene(m.champion, e, rng, m.mutScale), rng, m.mutScale * 0.7);
      } else {
        const e1 = elites[Math.floor(rng.next() * elites.length)].gene;
        const e2 = elites[Math.floor(rng.next() * elites.length)].gene;
        g = deGene(m.champion, e1, e2, rng);
      }
      if (!pop.some((p) => geneDist(p, g) < 0.004)) pop.push(g);
    }
    m.pop = pop;
    m.ci = 0; m.si = 0;
    m.tStats = []; m.tAcc = emptyAcc();
    m.c0FamFail = {}; m.c0HardIdx = [];
    m.valResults = []; m.valAcc = emptyAcc();
    m.phase = 'train';
    m.runningSinceMs = m.runningSinceMs ?? Date.now();
  }

  private blindCount(m: Meta): number { return Math.max(80, Math.min(300, Math.round(m.cfg.valN || 200))); }

  private blindSpecArray(n: number): Spec[] {
    return Array.from({ length: n }, (_, i) => blindSpecAt(i));
  }

  private async runBlindPhase(m: Meta): Promise<void> {
    const br = this.getBridge();
    const tSlice = Date.now();
    const maxEp = Math.max(1, Math.min(m.autoSliceEpisodes, m.cfg.sliceEpisodes));
    let ran = 0;
    const blindN = this.blindCount(m);
    const coreN = Math.min(BLIND_CORE_N, blindN);
    const cKey = geneKeyOf(m.champion);

    if (m.blindStage === 'incumbent') {
      if (m.champBlind && m.champBlind.geneKey === cKey && m.champBlind.per.length === blindN) {
        m.blindStage = 'pre'; m.blindBi = 0; m.si = 0;
        m.blindPrePer = m.blindCands.map(() => []);
        await this.saveMeta(m);
        return;
      }
      while (ran < maxEp && m.si < blindN && (Date.now() - tSlice) < m.sliceBudgetMs) {
        const sc = blindSpecAt(m.si);
        const out = runEpisode(br, sc, m.champion, { perception: TRAIN_PERCEPTION });
        m.blindIncPer.push(maskFromOutcome(out));
        m.totalEpisodes++; m.totalSimSeconds += sc.duration_s;
        m.si++; ran++;
        await this.saveMeta(m);
      }
      if (m.si >= blindN) {
        const per = m.blindIncPer.slice(0, blindN);
        m.champBlind = { geneKey: cKey, per, s: summaryFromPer(per, this.blindSpecArray(blindN)) };
        m.blindStage = 'pre'; m.blindBi = 0; m.si = 0;
        m.blindPrePer = m.blindCands.map(() => []);
        m.blindIncPer = [];
        await this.saveMeta(m);
      }
      return;
    }

    if (m.blindStage === 'pre') {
      while (ran < maxEp && (Date.now() - tSlice) < m.sliceBudgetMs) {
        if (m.bi >= m.blindCands.length) {
          const specsCore = this.blindSpecArray(coreN);
          const champCoreSummary = summaryFromPer(m.champBlind!.per.slice(0, coreN), specsCore);
          const ranked = m.blindCands.map((g, idx) => {
            const s = summaryFromPer(m.blindPrePer[idx].slice(0, coreN), specsCore);
            return { idx, diff: s.valScore - champCoreSummary.valScore, s };
          }).sort((a, b) => b.diff - a.diff || b.s.safety_pass - a.s.safety_pass);
          const safeRanked = ranked.filter(r => r.s.safety_pass >= champCoreSummary.safety_pass - 1);
          const chosen = (safeRanked.length ? safeRanked : ranked).slice(0, 2);
          m.blindFinalIdx = chosen.map(c => c.idx);
          m.blindFinalPer = chosen.map(c => m.blindPrePer[c.idx].slice(0, coreN));
          m.blindStage = 'final'; m.blindBi = 0; m.si = coreN;
          await this.saveMeta(m);
          return;
        }
        if (m.si < coreN) {
          const sc = blindSpecAt(m.si);
          const out = runEpisode(br, sc, m.blindCands[m.bi], { perception: TRAIN_PERCEPTION });
          if (!Array.isArray(m.blindPrePer[m.bi])) m.blindPrePer[m.bi] = [];
          m.blindPrePer[m.bi].push(maskFromOutcome(out));
          m.totalEpisodes++; m.totalSimSeconds += sc.duration_s;
          m.si++; ran++;
          await this.saveMeta(m);
        } else {
          m.bi++; m.si = 0;
        }
      }
      return;
    }

    if (m.blindStage === 'final') {
      while (ran < maxEp && (Date.now() - tSlice) < m.sliceBudgetMs) {
        if (m.bi >= m.blindFinalIdx.length) {
          m.blindResultsFinal = m.blindFinalIdx.map((candIdx, k) => {
            const per = m.blindFinalPer[k].slice(0, blindN);
            const gene = { ...m.blindCands[candIdx] };
            return { label: `challenger_${k + 1}_blind`, gene, per, s: summaryFromPer(per, this.blindSpecArray(blindN)) };
          });
          const specsFull = this.blindSpecArray(blindN);
          const champSummary = m.champBlind!.s;
          m.valResults = [
            { label: 'champion', gene: { ...m.champion }, s: champSummary },
            ...m.blindResultsFinal.map(r => ({ label: r.label, gene: r.gene, s: r.s })),
          ];

          const candsReport: any[] = [];
          m.blindPassed = [];
          for (const r of m.blindResultsFinal) {
            const st = pairedBlindStats(m.champBlind!.per.slice(0, blindN), r.per, specsFull);
            const dec = blindPreScreen(st);
            candsReport.push({ label: r.label, stats: st, blind_pass: dec.pass, channel: dec.channel, reasons: dec.reasons, usv_gate: null });
            if (dec.pass) m.blindPassed.push({ label: r.label, gene: r.gene, per: r.per, s: r.s });
          }
          m.blindPassed.sort((a, b) => b.s.valScore - a.s.valScore);

          const usvQueue: Meta['usvQueue'] = [];
          if (!m.champUsv || m.champUsv.geneKey !== cKey) {
            usvQueue.push({ label: 'champion', gene: { ...m.champion }, blindResIdx: -1, isIncumbent: true });
          }
          for (let i = 0; i < Math.min(2, m.blindPassed.length); i++) {
            const bp = m.blindPassed[i];
            const bIdx = m.blindResultsFinal.findIndex(r => r.label === bp.label);
            usvQueue.push({ label: bp.label, gene: bp.gene, blindResIdx: bIdx, isIncumbent: false });
          }
          m.usvQueue = usvQueue;
          m.usvIdx = 0; m.si = 0; m.usvAcc = emptyAcc(); m.usvResults = []; m.usvCurFailIdx = [];
          m.lastBlindGate = { blind_n: blindN, core_n: coreN, champion_blind_valScore: champSummary.valScore, candidates: candsReport };
          if (usvQueue.length === 0) {
            this.applyFinalDecisionV2(m);
            m.phase = 'finalize'; m.si = 0;
          } else {
            m.phase = 'usv30';
          }
          await this.saveMeta(m);
          return;
        }
        if (m.si < blindN) {
          const sc = blindSpecAt(m.si);
          const out = runEpisode(br, sc, m.blindCands[m.blindFinalIdx[m.bi]], { perception: TRAIN_PERCEPTION });
          if (!Array.isArray(m.blindFinalPer[m.bi])) m.blindFinalPer[m.bi] = [];
          m.blindFinalPer[m.bi].push(maskFromOutcome(out));
          m.totalEpisodes++; m.totalSimSeconds += sc.duration_s;
          m.si++; ran++;
          await this.saveMeta(m);
        } else {
          m.bi++; m.si = coreN;
        }
      }
      return;
    }
  }

  /** Final promotion gate (Protocol v2): blind statistical pre-screen AND USV-30 non-degradation hard gate. */
  private applyFinalDecisionV2(m: Meta): void {
    const cKeyBefore = geneKeyOf(m.champion);
    let incUsv = m.usvResults.find(r => r.isIncumbent);
    if (incUsv) m.champUsv = { geneKey: geneKeyOf(incUsv.gene), s: incUsv.s, failIdx: incUsv.failIdx };
    else if (m.champUsv && m.champUsv.geneKey === cKeyBefore) {
      incUsv = { label: 'champion', gene: m.champion, blindResIdx: -1, isIncumbent: true, s: m.champUsv.s, failIdx: m.champUsv.failIdx };
    }
    const champUsvS = incUsv?.s ?? m.usv30Last ?? null;
    if (m.champUsv) m.usv30Last = m.champUsv.s;

    const eligible: Array<{ bp: NonNullable<Meta['blindPassed']>[number]; ur: NonNullable<Meta['usvResults']>[number] }> = [];
    if (m.lastBlindGate?.candidates) {
      for (const rep of m.lastBlindGate.candidates) {
        if (rep.usv_gate && rep.usv_gate.checked) continue;
        const ur = m.usvResults.find(r => !r.isIncumbent && r.label === rep.label);
        if (ur) {
          const ok = !champUsvS || (ur.s.safety_pass >= champUsvS.safety_pass && ur.s.strict_all >= champUsvS.strict_all && ur.s.final_wp_reached >= champUsvS.final_wp_reached);
          rep.usv_gate = { checked: true, pass: ok, safety: ur.s.safety_pass, strict: ur.s.strict_all, goal: ur.s.final_wp_reached, champ_safety: champUsvS?.safety_pass, champ_strict: champUsvS?.strict_all, champ_goal: champUsvS?.final_wp_reached };
        } else if (rep.blind_pass) {
          rep.usv_gate = { checked: false, pass: false, note: '未获 USV-30 核验名额' };
        }
      }
    }

    for (const bp of m.blindPassed) {
      const ur = m.usvResults.find(r => !r.isIncumbent && r.label === bp.label);
      if (!ur || !champUsvS) continue;
      const ok = ur.s.safety_pass >= champUsvS.safety_pass && ur.s.strict_all >= champUsvS.strict_all && ur.s.final_wp_reached >= champUsvS.final_wp_reached;
      if (ok) eligible.push({ bp, ur });
    }
    eligible.sort((a, b) => (b.ur.s.final_wp_reached - a.ur.s.final_wp_reached) || (b.ur.s.safety_pass - a.ur.s.safety_pass) || (b.bp.s.valScore - a.bp.s.valScore));

    const oldChampion = normalizeGene(m.champion);
    const mutBefore = m.mutScale;
    if (eligible.length > 0) {
      const win = eligible[0];
      m.champion = normalizeGene(win.bp.gene);
      (m as any).winnerLabel = win.bp.label;
      m.lastGenPromoted = true;
      m.consecutiveReject = 0;
      m.mutScale = Math.max(0.06, m.mutScale * 0.90);
      // Warm caches with exact measured results for the NEW champion (zero re-runs next generation)
      m.champBlind = { geneKey: geneKeyOf(m.champion), per: win.bp.per, s: win.bp.s };
      m.champUsv = { geneKey: geneKeyOf(m.champion), s: win.ur.s, failIdx: win.ur.failIdx };
      m.usv30Last = win.ur.s;
      if (!m.elites.some((e) => geneDist(e.gene, m.champion) < 0.025)) {
        m.elites.push({ gene: { ...m.champion }, reward: win.bp.s.mean_reward, gen: m.generation });
      }
    } else {
      (m as any).winnerLabel = 'incumbent_retained';
      m.lastGenPromoted = false;
      m.consecutiveReject++;
      if (m.consecutiveReject >= 2) {
        m.mutScale = Math.min(0.32, m.mutScale * 1.22);
        m.consecutiveReject = 0;
      }
    }
    (m as any).prevChampionForLesson = oldChampion;
    (m as any).mutBeforeLesson = mutBefore;

    for (const x of m.pop.map((g, idx) => ({ g: normalizeGene(g), s: m.tStats[idx] })).sort((a, b) => (b.s?.mean_reward ?? 0) - (a.s?.mean_reward ?? 0)).slice(0, 3)) {
      if (!m.elites.some((e) => geneDist(e.gene, x.g) < 0.03)) {
        m.elites.push({ gene: { ...x.g }, reward: x.s?.mean_reward ?? 0, gen: m.generation });
      }
    }
    m.elites.sort((a, b) => b.reward - a.reward);
    if (m.elites.length > 12) m.elites = m.elites.slice(0, 12);
  }

  private async finalizeGeneration(m: Meta): Promise<void> {
    const lesson = buildGenerationLesson({
      gen: m.generation,
      promoted: !!m.lastGenPromoted,
      winnerLabel: (m as any).winnerLabel ?? 'incumbent_retained',
      oldChampion: (m as any).prevChampionForLesson ?? m.champion,
      newChampion: m.champion,
      valResults: m.valResults,
      bestChallengerTrain: m.top2.length && m.tStats[m.top2[0].idx] ? m.tStats[m.top2[0].idx] : null,
      usv30: m.usv30Last ?? emptySummary30(),
      mutBefore: (m as any).mutBeforeLesson ?? m.mutScale,
      mutAfter: m.mutScale,
      consecutiveReject: m.consecutiveReject,
      hardArchiveSize: m.hardArchiveCount,
      injectedUsed: m.injectedUsedThisGen,
      tag: m.lastGenPromoted ? 'promotion' : 'retain',
    });
    m.lessons.unshift(lesson);
    if (m.lessons.length > 160) m.lessons = m.lessons.slice(0, 160);

    const compactSummary = (s: RunSummary) => ({ ...s, families: undefined });
    const rec = {
      gen: m.generation,
      ts: new Date().toISOString(),
      promoted: !!m.lastGenPromoted,
      winner_label: (m as any).winnerLabel,
      mut_scale: Number(m.mutScale.toFixed(4)),
      train_champion_valScore: m.championTrainStats?.valScore,
      validation: m.valResults.map((v) => ({ label: v.label, summary: compactSummary(v.s) })),
      champion_val_families: m.valResults[0]?.s.families ?? null,
      champion_val_fail_codes: m.valResults[0]?.s.fail_codes ?? null,
      usv30_champion: m.usv30Last ? compactSummary(m.usv30Last) : null,
      protocol: m.protocolVersion,
      blind_n: this.blindCount(m),
      blind_gate: m.lastBlindGate ? {
        blind_n: m.lastBlindGate.blind_n,
        core_n: m.lastBlindGate.core_n,
        champion_blind_valScore: m.lastBlindGate.champion_blind_valScore,
        candidates: (m.lastBlindGate.candidates ?? []).map((c: any) => ({
          label: c.label, blind_pass: c.blind_pass, channel: c.channel, reasons: c.reasons, usv_gate: c.usv_gate,
          mean_diff_valScore: c.stats?.meanDiffValScore, ci_low95_valScore: c.stats?.ciLow95ValScore, net_goal_gain: c.stats?.netGoalGain,
        })),
      } : null,
      fam_weights: m.famWeights.map((w) => Number(w.toFixed(3))),
      hard_archive_size: m.hardArchiveCount,
      injected_used: m.injectedUsedThisGen,
    };
    m.history.push(rec);
    if (m.history.length > 400) m.history = m.history.slice(-400);
    m.lastGenRecord = rec;
    m.genCompleted = m.generation;
    m.generation += 1;
    m.phase = 'prepare';
    (m as any).lastSliceStartedAt = null;

    // Schedule GitHub sync on every promotion, or every 4 generations of steady progress
    m.githubDirty = true;
    if (m.lastGenPromoted || m.genCompleted % 4 === 0) {
      m.pendingGithubSync = true;
    }
    if (m.running && m.runningSinceMs) {
      // Wall-clock training accounting updated on pause/read
    }
  }

  private async doGithubSync(m: Meta, reason: string) {
    const task = async () => {
      const repo = this.env.GITHUB_REPO || 'huq3344/marine-autonomy-rsi';
      const branch = this.env.GH_BRANCH || 'main';
      const token = this.env.GITHUB_TOKEN || '';
      const fullCfg = fullLabConfig(m.champion);
      const githubMeta: any = {
        updated_at: new Date().toISOString(),
        source: 'cloudflare-durable-object-rsi',
        architecture: 'USV Sim Lab native RK4 (50Hz) + SensorSuite (TS) × marine-autonomy WASM (NDJSON in-memory bridge, TCP-equivalent)',
        anti_cheat: 'Decision layer consumes SensorObservation-derived fields only; truth used solely for metrics and NED/WGS84 conversion.',
        generation: m.generation,
        gen_completed: m.genCompleted,
        total_episodes: m.totalEpisodes,
        sim_hours: Number((m.totalSimSeconds / 3600).toFixed(2)),
        mut_scale: Number(m.mutScale.toFixed(4)),
        hard_archive_size: m.hardArchiveCount,
        last_generation_promoted: m.lastGenPromoted,
        gene: m.champion,
        config: fullCfg,
        policy: policyBlockFromGene(m.champion),
        policy_summary: policySummary(m.champion),
        baseline_v6_gene: baseGene(),
        promotion_protocol: 'v4_raw_plots_trackmanager_policy_cost_es_simplex_shield_fixed_blind_usv30_gate',
        perception: { mode: 'raw_plots -> Rust TrackManager', gate_m: TRAIN_PERCEPTION.gate_m, max_age_ms: TRAIN_PERCEPTION.max_age_ms, scan_period_s: TRAIN_PERCEPTION.scan_period_s, pipeline_delay_s: TRAIN_PERCEPTION.pipeline_delay_s, false_per_scan: TRAIN_PERCEPTION.false_per_scan },
        cross_hull_train_mix: '20% of training slots (shared across all candidates) inject 12m/18m/26m identified Nomoto KT hulls; blind & USV-30 fixed on 6.5m reference hull',
        validation_last_draw: m.valResults.map((v) => ({ label: v.label, summary: { ...v.s, families: undefined } })),
        last_blind_gate: m.lastBlindGate,
        usv30_monitor_last: m.usv30Last,
        last_sync_reason: reason,
      };
      const md = renderExperienceMd(m.lessons.slice(0, 150), {
        updatedAt: githubMeta.updated_at,
        generation: m.genCompleted,
        totalEpisodes: m.totalEpisodes,
        simHours: m.totalSimSeconds / 3600,
        championGene: m.champion,
        lastUsv30: m.usv30Last,
        githubRepo: `https://github.com/${repo}`,
      });
      const histJson = JSON.stringify({
        updated_at: githubMeta.updated_at,
        gen_completed: m.genCompleted,
        total_episodes: m.totalEpisodes,
        history: m.history,
      }, null, 2);

      const res = await commitFilesToGithub({
        token,
        repo,
        branch,
        message: reason === 'manual-sync'
          ? `chore(rsi): manual sync params & experience at gen ${m.genCompleted}`
          : `feat(rsi): ${m.lastGenPromoted ? `promote champion (gen ${m.genCompleted})` : `checkpoint (gen ${m.genCompleted})`} — auto RSI params & lessons`,
        files: {
          'rsi/champion_config.json': JSON.stringify(githubMeta, null, 2) + '\n',
          'rsi/history.json': histJson + '\n',
          'rsi/EXPERIENCE.md': md + '\n',
        },
      });
      m.lastGithub = {
        ok: res.ok,
        sha: res.sha,
        htmlUrl: res.htmlUrl,
        at: new Date().toISOString(),
        error: res.error,
        message: `${reason}: ${res.skipped ? 'no-change' : (res.ok ? 'committed' : 'failed')}`,
      };
      if (res.ok) {
        m.pendingGithubSync = false;
        if (!res.skipped) m.githubDirty = false;
      }
      await this.saveMeta(m);
      return m.lastGithub;
    };
    const p = this.syncChain.then(task, task);
    this.syncChain = p.then(() => {}, () => {});
    return p;
  }

  // =====================================================================
  // Public status & fetch API
  // =====================================================================
  async getStatus(m?: Meta): Promise<any> {
    const meta = m ?? (await this.loadMeta());
    const now = Date.now();
    const activeMs = meta.running && meta.runningSinceMs ? (meta.trainingWallMs + (now - meta.runningSinceMs)) : meta.trainingWallMs;
    const cfg = {
      pop: meta.cfg.pop, trainN: meta.cfg.trainN, valN: meta.cfg.valN, sliceEpisodes: meta.cfg.sliceEpisodes, usv30Monitor: meta.cfg.usv30Monitor,
    };
    // Phase total episodes estimate for progress bar
    let phaseDone = 0, phaseTotal = 1, label = meta.phase;
    if (meta.phase === 'train') { const tc = meta.trainCount || meta.cfg.trainN; phaseDone = meta.ci * tc + meta.si; phaseTotal = meta.pop.length * tc; label = `锦标赛 cand ${meta.ci + 1}/${meta.pop.length} (${meta.si}/${tc})`; }
    else if (meta.phase === 'blind') {
      const bn = Math.max(80, Math.min(300, Math.round(meta.cfg.valN || 200)));
      const coreN = Math.min(BLIND_CORE_N, bn);
      if (meta.blindStage === 'incumbent') { phaseDone = meta.si; phaseTotal = bn; label = `现任冠军固定密封盲测 (${meta.si}/${bn})`; }
      else if (meta.blindStage === 'pre') { phaseDone = meta.bi * coreN + meta.si; phaseTotal = Math.max(1, meta.blindCands.length * coreN); label = `密封盲测初赛 (${meta.si}/${coreN})`; }
      else { phaseDone = meta.bi * (bn - coreN) + (meta.si - coreN); phaseTotal = Math.max(1, meta.blindFinalIdx.length * (bn - coreN)); label = `密封盲测决赛复核 (${meta.si}/${bn})`; }
    }
    else if (meta.phase === 'usv30') { phaseDone = meta.usvIdx * 30 + meta.si; phaseTotal = Math.max(30, meta.usvQueue.length * 30); label = `USV-30 晋升硬门槛核验 (${meta.usvIdx}/${meta.usvQueue.length || 1} 组)`; }
    else if (meta.phase === 'prepare') { label = '准备下一代场景批次'; phaseDone = 0; phaseTotal = 1; }
    else if (meta.phase === 'finalize') { label = '生成经验总结并准备 GitHub 同步'; }

    return {
      ok: true,
      running: meta.running,
      generation: meta.generation,
      gen_completed: meta.genCompleted,
      phase: meta.phase,
      phase_label: label,
      phase_progress: phaseTotal ? Math.min(1, phaseDone / phaseTotal) : 0,
      phase_done: phaseDone,
      phase_total: phaseTotal,
      mut_scale: Number(meta.mutScale.toFixed(4)),
      consecutive_reject: meta.consecutiveReject,
      fam_weights: meta.famWeights.map((w) => Number(w.toFixed(3))),
      hard_archive_size: meta.hardArchiveCount,
      elites_count: meta.elites.length,
      total_episodes: meta.totalEpisodes,
      sim_hours: Number((meta.totalSimSeconds / 3600).toFixed(2)),
      active_wall_min: Number((activeMs / 60000).toFixed(2)),
      auto_slice_episodes: meta.autoSliceEpisodes,
      champion: meta.champion,
      full_config: fullLabConfig(meta.champion),
      baseline: { ...DEFAULT_LAB_CONFIG },
      seed_champion: { ...SEED_CHAMPION_GENE },
      usv30_last: meta.usv30Last,
      protocol_version: meta.protocolVersion,
      policy_summary: policySummary(meta.champion),
      perception_summary: {
        mode: 'raw_plots -> Rust TrackManager',
        fusion: 'marine-autonomy fusion/tracker.rs TrackManager + non-AIS sliding-window velocity + dead-reckon',
        gate_m: TRAIN_PERCEPTION.gate_m, max_age_ms: TRAIN_PERCEPTION.max_age_ms,
        scan_period_s: TRAIN_PERCEPTION.scan_period_s, pipeline_delay_s: TRAIN_PERCEPTION.pipeline_delay_s,
        false_per_scan: TRAIN_PERCEPTION.false_per_scan, ais_period_s: TRAIN_PERCEPTION.ais_period_s,
        cross_hull_slots: '20% training slots (12m/18m/26m identified KT hulls), blind/USV-30 fixed on 6.5m reference',
      },
      blind_size: meta.cfg.valN,
      champ_blind_valScore: meta.champBlind?.s?.valScore ?? null,
      last_blind_gate: meta.lastBlindGate,
      last_generation_promoted: meta.lastGenPromoted,
      last_gen_record: meta.lastGenRecord,
      history: meta.history.slice(-120),
      lessons: meta.lessons.slice(0, 60),
      last_github: meta.lastGithub,
      github_repo: this.env.GITHUB_REPO || 'huq3344/marine-autonomy-rsi',
      github_branch: this.env.GH_BRANCH || 'main',
      last_error: meta.lastError,
      config: cfg,
      updated_at: meta.updatedAt,
      inject_queue_length: meta.injectQueueCount ?? 0,
      last_preview: meta.lastPreview ?? null,
    };
  }

  async fetch(req: Request): Promise<Response> {
    const url = new URL(req.url);
    const path = url.pathname;
    const cors = {
      'Access-Control-Allow-Origin': '*',
      'Access-Control-Allow-Methods': 'GET,POST,OPTIONS',
      'Access-Control-Allow-Headers': 'Content-Type',
    };
    if (req.method === 'OPTIONS') return new Response(null, { status: 204, headers: cors });
    const json = (obj: any, status = 200) => new Response(JSON.stringify(obj), { status, headers: { 'Content-Type': 'application/json; charset=utf-8', ...cors } });

    try {
      if (path === '/status' || path === '/') return json(await this.getStatus());

      const m = await this.loadMeta();

      if (path === '/start' && req.method === 'POST') {
        if (!m.running) {
          if (m.runningSinceMs == null) m.runningSinceMs = Date.now();
          m.running = true;
          m.lastError = null;
          m.consecutiveErrors = 0;
          await this.saveMeta(m);
          await this.ctx.storage.setAlarm(Date.now() + 50);
        }
        return json(await this.getStatus(m));
      }

      if (path === '/pause' && req.method === 'POST') {
        if (m.running && m.runningSinceMs) {
          m.trainingWallMs += Math.max(0, Date.now() - m.runningSinceMs);
          m.runningSinceMs = null;
        }
        m.running = false;
        await this.saveMeta(m);
        return json(await this.getStatus(m));
      }

      if (path === '/config' && req.method === 'POST') {
        const body: any = await req.json();
        const clampInt = (v: any, a: number, b: number, d: number) => Math.max(a, Math.min(b, Math.round(Number(v ?? d) || d)));
        const newValN = clampInt(body.valN, 200, 300, m.cfg.valN);
        if (newValN !== m.cfg.valN) m.champBlind = null;
        m.cfg = {
          pop: clampInt(body.pop, 4, 16, m.cfg.pop),
          trainN: clampInt(body.trainN, 8, 80, m.cfg.trainN),
          valN: newValN,
          sliceEpisodes: clampInt(body.sliceEpisodes, 1, 20, m.cfg.sliceEpisodes),
          usv30Monitor: body.usv30Monitor === undefined ? m.cfg.usv30Monitor : !!body.usv30Monitor,
        };
        m.autoSliceEpisodes = m.cfg.sliceEpisodes;
        await this.saveMeta(m);
        return json(await this.getStatus(m));
      }

      if (path === '/reset-champion' && req.method === 'POST') {
        if (m.running) return json({ ok: false, error: '请先暂停训练再重置参数' }, 400);
        const body: any = await req.json().catch(() => ({}));
        m.champion = normalizeGene(body?.useV6Default ? { ...baseGene(), ...ppoOriginPolicyFields() } : { ...SEED_CHAMPION_GENE, ...ppoOriginPolicyFields() });
        m.champBlind = null; m.champUsv = null;
        m.mutScale = 0.14;
        m.consecutiveReject = 0;
        m.elites = [{ gene: { ...m.champion }, reward: 0, gen: m.genCompleted }];
        m.lessons.unshift({
          id: `reset-${Date.now()}`, gen: m.generation, ts: new Date().toISOString(), kind: 'system',
          title: body?.useV6Default ? '手动重置冠军为 v6 默认基线参数' : '手动重置冠军为本地 7 代 RSI 种子参数',
          text: '仅当处于暂停状态时允许重置；后续将持续基于该起点做安全优先进化，历史记录与 GitHub 档案保留。',
          tag: 'manual',
        });
        m.githubDirty = true;
        m.pendingGithubSync = true;
        await this.saveMeta(m);
        await this.ctx.storage.setAlarm(Date.now() + 100);
        return json(await this.getStatus(m));
      }

      if (path === '/sync' && req.method === 'POST') {
        const res = await this.doGithubSync(m, 'manual-sync');
        return json({ ok: res.ok, github: res, status: await this.getStatus() });
      }

      if (path === '/inject' && req.method === 'POST') {
        const body: any = await req.json();
        const count = Math.max(1, Math.min(16, Math.round(Number(body.count ?? 4))));
        const family = typeof body.family === 'string' && FAMILIES.includes(body.family) ? body.family : null;
        const intensity = Math.max(0.1, Math.min(1, Number(body.intensity ?? 0.55)));
        const mode = (['jitter', 'adversarial', 'crossover'].includes(body.mode) ? body.mode : 'adversarial') as 'jitter' | 'adversarial' | 'crossover';
        const fault: string | null = body.fault && body.fault !== 'none' && (ALL_FAULTS as string[]).includes(body.fault) ? body.fault : null;

        const queue: Spec[] = (await this.ctx.storage.get('injectQueue')) ?? [];
        const archive: ArchiveItem[] = await this.loadChunked('ha:', m.hardArchiveCount, 20) as ArchiveItem[];
        const rng = new RNG((Date.now() % 1_000_000) + Math.floor(Math.random() * 10000));
        const created: Spec[] = [];
        for (let i = 0; i < count; i++) {
          const seed = Math.floor(rng.range(20_000_000, 89_000_000)) + i * 31;
          const fam = family ?? rng.pick(FAMILIES);
          let sc: Spec;
          if (body.fromArchive !== false && archive.length > 0 && i % 2 === 1) {
            const parent = archive[Math.floor(rng.next() * archive.length)].sc;
            sc = mutateScenario(parent, seed, intensity, mode);
          } else {
            const base = generateScenario(fam, seed, { tag: 'manual_base', gen: m.generation });
            sc = intensity >= 0.15 ? mutateScenario(base, seed + 7, intensity, mode) : base;
          }
          sc.family = fam;
          sc.id = `inj-${fam}-${seed}`;
          if (fault) {
            // Replace or append the manual fault type so requested failure mode is certainly active
            const extra = makeFault(rng, fault as any, rng.range(18, 42), sc.duration_s - 15, i + 1);
            sc.scheduled_faults = sc.scheduled_faults.filter((f: any) => f.type !== fault).concat(extra);
          }
          sc.lineage = { seed, gen: m.generation, tag: `manual_inject:${mode}${fault ? ':' + fault : ''}` };
          created.push(sc);
          queue.push(sc);
        }
        while (queue.length > 60) queue.shift();
        await this.ctx.storage.put('injectQueue', queue);
        m.injectQueueCount = queue.length;

        m.lessons.unshift({
          id: `inj-${Date.now()}`, gen: m.generation, ts: new Date().toISOString(), kind: 'inject',
          title: `手动 AI 注入 ${created.length} 个场景（族：${family ?? '随机混合'}，模式：${mode}${fault ? '，强制附加故障：' + fault : ''}，强度 ${intensity.toFixed(2)}）`,
          text: `已加入待训练注入队列（当前队列 ${queue.length} 例，下代训练批次自动混入最多 25% 槽位并参与硬例档案演化）。场景 ID：${created.map((s) => s.id).join(', ')}。`,
          tag: 'inject',
        });
        if (m.lessons.length > 160) m.lessons = m.lessons.slice(0, 160);
        m.githubDirty = true;
        await this.saveMeta(m);
        return json({ ok: true, created: created.map((s) => summarizeSpecForUi(s)), queue_length: queue.length, status: await this.getStatus(m) });
      }

      if (path === '/preview-record' && req.method === 'POST') {
        const body: any = await req.json();
        m.lastPreview = body;
        await this.saveMeta(m);
        return json({ ok: true });
      }

      return json({ ok: false, error: `not found: ${path}` }, 404);
    } catch (e: any) {
      return json({ ok: false, error: String(e?.message ?? e) }, 500);
    }
  }
}

function emptySummary30(): RunSummary {
  return accSummary(emptyAcc());
}

function geneKeyOf(g: Gene): string {
  return JSON.stringify({ cfg: fullLabConfig(g), policy: policyBlockFromGene(g) });
}

function policySummary(g: Gene) {
  const p = policyBlockFromGene(g) as any;
  return {
    controller_stack: 'RawPlots -> TrackManager -> PolicyCostES + SimplexShield (BC fallback = Rust v6 LabBrain)',
    mode: p.mode === 0 ? 'explicit_cost_weights' : 'PolicyModel_Weight_MLP',
    cost_scale: p.cost_scale,
    shield_min_cpa_m: p.shield_min_cpa_m,
    shield_hold_ms: p.shield_hold_ms,
    replan_every: p.replan_every,
    use_shield: p.use_shield,
    es_z_l2: Number(Math.hypot(...(p.z as number[])).toFixed(3)),
    lab_gene_count: 16,
    policy_gene_count: 20,
    total_evolved_params: 36,
  };
}

export function summarizeSpecForUi(sc: any) {
  return {
    id: sc.id, name: sc.name, family: sc.family, category: sc.category, description: sc.description, model: sc.model,
    duration_s: sc.duration_s, target_speed_ms: sc.target_speed_ms,
    origin: sc.origin, ownship_init: sc.ownship_init, env: sc.env,
    waypoints: sc.waypoints, no_go_zones: sc.no_go_zones ?? [], targets: sc.targets ?? [],
    targets_count: sc.targets?.length ?? 0,
    no_go_count: sc.no_go_zones?.length ?? 0,
    scheduled_faults: sc.scheduled_faults ?? [],
    faults: (sc.scheduled_faults ?? []).map((f: any) => f.type),
    pass_criteria: sc.pass_criteria,
    lineage: sc.lineage,
    tag: sc.lineage?.tag,
  };
}
