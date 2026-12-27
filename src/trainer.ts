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
  GENE_BOUNDS, DEFAULT_LAB_CONFIG, fullLabConfig, geneDist,
  baseGene, mutateGene, crossoverGene, deGene, type Gene,
} from './rsi/genes.ts';
import { SEED_CHAMPION_GENE } from './rsi/seed_champion.ts';
import { buildGenerationLesson, renderExperienceMd, type Lesson } from './rsi/experience.ts';
import { commitFilesToGithub } from './github_sync.ts';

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
  phase: 'prepare' | 'train' | 'val' | 'usv30' | 'finalize';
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
  const champion = { ...SEED_CHAMPION_GENE };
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
    cfg: { pop: 4, trainN: 30, valN: 30, sliceEpisodes: 6, usv30Monitor: true },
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
    sliceBudgetMs: 11000, autoSliceEpisodes: 6,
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
    return { ...base, ...m, cfg: { ...base.cfg, ...(m.cfg ?? {}) } };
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
        m.lastError = String(e?.message ?? e);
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
        const sc = trainSpecs[m.si];
        const out = runEpisode(br, sc, cand);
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
          m.top2 = order.slice(0, 2).map((x) => ({ idx: x.idx, g: x.g }));
          m.valLabels = ['champion', ...m.top2.map((x, i) => `challenger_${i + 1}_cand${x.idx}`)];
          m.valGenes = [{ ...m.champion }, ...m.top2.map((x) => x.g)];
          m.phase = 'val';
          m.vi = 0; m.si = 0; m.valAcc = emptyAcc(); m.valResults = [];
        }
      }
      return;
    }

    if (m.phase === 'val') {
      const valDraw: Spec[] = m.valDraw.map((i) => this.valSpec(i));
      const gene = m.valGenes[m.vi];
      while (ran < maxEp && m.si < valDraw.length && (Date.now() - tSlice) < m.sliceBudgetMs) {
        const out = runEpisode(br, valDraw[m.si], gene);
        pushAcc(m.valAcc, out);
        m.totalEpisodes++;
        m.totalSimSeconds += valDraw[m.si].duration_s;
        m.si++; ran++;
        await this.saveMeta(m);
      }
      if (m.si >= valDraw.length && valDraw.length > 0) {
        m.valResults.push({ label: m.valLabels[m.vi], gene: m.valGenes[m.vi], s: accSummary(m.valAcc) });
        m.vi++; m.si = 0; m.valAcc = emptyAcc();
        if (m.vi >= m.valGenes.length) {
          this.adjudicate(m);
          m.phase = m.cfg.usv30Monitor ? 'usv30' : 'finalize';
          m.si = 0; m.usvAcc = emptyAcc();
        }
      }
      return;
    }

    if (m.phase === 'usv30') {
      const specs = BENCHMARK_SCENARIOS;
      while (ran < maxEp && m.si < specs.length && (Date.now() - tSlice) < m.sliceBudgetMs) {
        const out = runEpisode(br, specs[m.si], m.champion);
        pushAcc(m.usvAcc, out);
        m.totalEpisodes++;
        m.totalSimSeconds += specs[m.si].duration_s;
        m.si++; ran++;
        await this.saveMeta(m);
      }
      if (m.si >= specs.length) {
        m.usv30Last = accSummary(m.usvAcc);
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
    const nMut = Math.round(m.cfg.trainN * 0.35);
    const nFresh = m.cfg.trainN - nMut;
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

    // Tier B validation rotating draw (deterministic sealed generator pool)
    const vr = new RNG(BASE_SEED + 900_000 + (m.generation - 1) * 1009);
    const valIdxSet = new Set<number>();
    const targetVal = Math.min(VAL_POOL_SIZE, Math.max(4, Math.round(m.cfg.valN)));
    while (valIdxSet.size < targetVal) valIdxSet.add(Math.floor(vr.next() * VAL_POOL_SIZE));
    m.valDraw = Array.from(valIdxSet);
    m.valResults = []; m.valAcc = emptyAcc();
    m.phase = 'train';
    m.runningSinceMs = m.runningSinceMs ?? Date.now();
  }

  private adjudicate(m: Meta): void {
    const vChamp = m.valResults[0].s;
    const tolStrict = Math.max(1, Math.round(0.008 * m.cfg.valN));
    const eligible = m.valResults.slice(1).filter(({ s }) =>
      s.safety_pass >= vChamp.safety_pass &&
      s.collisions_episodes <= vChamp.collisions_episodes &&
      s.fence_episodes <= vChamp.fence_episodes &&
      s.strict_all >= vChamp.strict_all - tolStrict &&
      s.valScore > vChamp.valScore + 0.5,
    );
    const oldChampion = { ...m.champion };
    const mutBefore = m.mutScale;
    if (eligible.length > 0) {
      eligible.sort((a, b) => b.s.valScore - a.s.valScore);
      m.champion = { ...eligible[0].gene };
      (m as any).winnerLabel = eligible[0].label;
      m.lastGenPromoted = true;
      m.consecutiveReject = 0;
      m.mutScale = Math.max(0.06, m.mutScale * 0.90);
      if (!m.elites.some((e) => geneDist(e.gene, m.champion) < 0.025)) {
        m.elites.push({ gene: { ...m.champion }, reward: eligible[0].s.mean_reward, gen: m.generation });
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
    // Keep oldChampion around for lesson diff at finalize
    (m as any).prevChampionForLesson = oldChampion;
    (m as any).mutBeforeLesson = mutBefore;

    for (const x of m.pop.map((g, idx) => ({ g, s: m.tStats[idx] })).sort((a, b) => b.s.mean_reward - a.s.mean_reward).slice(0, 3)) {
      if (!m.elites.some((e) => geneDist(e.gene, x.g) < 0.03)) {
        m.elites.push({ gene: { ...x.g }, reward: x.s.mean_reward, gen: m.generation });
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
        baseline_v6_gene: baseGene(),
        validation_last_draw: m.valResults.map((v) => ({ label: v.label, summary: { ...v.s, families: undefined } })),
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
    else if (meta.phase === 'val') { phaseDone = meta.vi * meta.cfg.valN + meta.si; phaseTotal = meta.valGenes.length * meta.cfg.valN; label = `独立验证 ${meta.vi + 1}/${meta.valGenes.length} (${meta.si}/${meta.cfg.valN})`; }
    else if (meta.phase === 'usv30') { phaseDone = meta.si; phaseTotal = 30; label = `USV-30 外部监控 (${meta.si}/30)`; }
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
        m.cfg = {
          pop: clampInt(body.pop, 2, 8, m.cfg.pop),
          trainN: clampInt(body.trainN, 4, 80, m.cfg.trainN),
          valN: clampInt(body.valN, 4, 80, m.cfg.valN),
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
        m.champion = body?.useV6Default ? baseGene() : { ...SEED_CHAMPION_GENE };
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
