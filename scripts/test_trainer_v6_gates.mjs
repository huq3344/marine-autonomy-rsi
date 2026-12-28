// Protocol v6 trainer state-machine & gate unit tests (mock Durable Object storage; zero live episodes).
import fs from 'node:fs';
import path from 'node:path';
import assert from 'node:assert/strict';
import * as esbuild from 'esbuild';

const root = path.resolve(path.dirname(new URL(import.meta.url).pathname.replace(/^\/([A-Za-z]:)/, '$1')), '..');
const outFile = path.join(root, 'dist_test', 'v6_unit', 'trainer.mjs');
const wasmB64 = fs.readFileSync(path.join(root, 'src', 'bridge.wasm')).toString('base64');

await esbuild.build({
  entryPoints: ['src/trainer.ts', 'src/rsi/v6_metrics.ts', 'src/rsi/blind_bench.ts'],
  bundle: true,
  platform: 'node',
  format: 'esm',
  outdir: path.join(root, 'dist_test', 'v6_unit'),
  outExtension: { '.js': '.mjs' },
  entryNames: '[name]',
  logLevel: 'silent',
  plugins: [{
    name: 'wasm-module',
    setup(build) {
      build.onResolve({ filter: /bridge\.wasm$/ }, () => ({ path: 'bridge.wasm', namespace: 'wasm-mod' }));
      build.onLoad({ filter: /.*/, namespace: 'wasm-mod' }, () => ({
        contents: `const u8 = Uint8Array.from(atob(${JSON.stringify(wasmB64)}), c => c.charCodeAt(0)); export default new WebAssembly.Module(u8);`,
        loader: 'js',
      }));
    },
  }],
});

const {
  RsiTrainer, geneKeyOf,
  BROAD_TRAIN_SEED_MIN, BROAD_TRAIN_SEED_SPAN, OOD_V6_SEED_MIN, OOD_V6_SEED_SPAN,
  BROAD_INTENSITY_MIN, BROAD_INTENSITY_MAX, DEFAULT_OOD_N_V6_1, oodIntensityAt,
} = await import(pathToFile(outFile));
const { perMaskV6, v6FromMasks, meetsUsv30VoyageGate, blindV6Overlay, oodPromotionGate, MIN_VOYAGE_COMPLETION_RATE } =
  await import(pathToFile(path.join(root, 'dist_test', 'v6_unit', 'v6_metrics.mjs')));
const { maskFromOutcome } = await import(pathToFile(path.join(root, 'dist_test', 'v6_unit', 'blind_bench.mjs')));

function pathToFile(p) { return 'file://' + p.replace(/\\/g, '/'); }

function makeMockCtx(initialEntries = {}) {
  const store = new Map(Object.entries(initialEntries));
  const storage = {
    async get(keys) {
      if (Array.isArray(keys)) {
        const m = new Map();
        for (const k of keys) if (store.has(k)) m.set(k, structuredClone(store.get(k)));
        return m;
      }
      return store.has(keys) ? structuredClone(store.get(keys)) : undefined;
    },
    async put(k, v) {
      if (typeof k === 'object' && k !== null) {
        for (const [kk, vv] of Object.entries(k)) store.set(kk, structuredClone(vv));
      } else store.set(k, structuredClone(v));
    },
    async delete(keys) {
      for (const k of (Array.isArray(keys) ? keys : [keys])) store.delete(k);
    },
    async setAlarm() {},
    async getAlarm() { return null; },
  };
  return { ctx: { storage, blockConcurrencyWhile: (fn) => fn(), waitUntil: () => {} }, store };
}

const checks = [];
function ok(name, cond) {
  assert.ok(cond, name);
  checks.push(name);
  console.log('  PASS', name);
}

// 1. Fresh initialization & status
{
  const { ctx } = makeMockCtx();
  const tr = new RsiTrainer(ctx, {});
  const m = await tr.loadMeta();
  const bId = tr.getBridge().buildId;
  ok('fresh init sets protocolVersion=6 and bridgeBuildId without spurious migration lesson', m.protocolVersion === 6 && m.bridgeBuildId === bId && !m.lessons.some(l => l.tag === 'bridge-build-change'));
  const st = await tr.getStatus();
  ok('getStatus reports protocol_version 6 and bridge_build_id and no error', st.protocol_version === 6 && st.bridge_build_id === bId && st.last_error === null);
  ok('geneKey binds bridge_build_id and policy cw/pz', geneKeyOf(m.champion, 'bA') !== geneKeyOf(m.champion, 'bB') && geneKeyOf({ ...m.champion, cw0: 0.5 }, 'bA') !== geneKeyOf(m.champion, 'bA'));
}

// 2. Protocol v5 -> v6 migration wipes stale caches and in-progress phase
{
  const legacy = { protocolVersion: 5, bridgeBuildId: 'old-b', phase: 'usv30', running: false, generation: 7, genCompleted: 6, champion: { xte_lead_m: 99 }, champBlind: { geneKey: 'stale', per: [1], s: {} }, champUsv: { geneKey: 'stale', s: {}, failIdx: [] }, lessons: [] };
  const { ctx } = makeMockCtx({ state: legacy });
  const tr = new RsiTrainer(ctx, {});
  const m = await tr.loadMeta();
  ok('v5->v6 migration resets phase/caches and stamps bridge build', m.protocolVersion === 6 && m.phase === 'prepare' && m.champBlind === null && m.champUsv === null && m.lessons.some(l => l.tag === 'protocol-v6') && m.bridgeBuildId === tr.getBridge().buildId);
}

// 3. Same protocol v6 but bridge build changed -> retain champion gene, re-measure all caches
{
  const { ctx: ctx0 } = makeMockCtx();
  const tr0 = new RsiTrainer(ctx0, {});
  const fresh = await tr0.loadMeta();
  const customChamp = { ...fresh.champion, xte_lead_m: 123.456 };
  const stored = { ...fresh, bridgeBuildId: 'bridge-v6-previous-binary', phase: 'blind', blindStage: 'final', champBlind: { geneKey: 'old', per: [127], s: { safety_pass: 199 } }, champUsv: { geneKey: 'old', s: {}, failIdx: [] }, champion: customChamp };
  const { ctx } = makeMockCtx({ state: stored });
  const tr = new RsiTrainer(ctx, {});
  const m = await tr.loadMeta();
  ok('bridge_build_id change invalidates caches while preserving champion gene', m.bridgeBuildId === tr.getBridge().buildId && m.phase === 'prepare' && m.champBlind === null && m.champUsv === null && Math.abs(m.champion.xte_lead_m - 123.456) < 1e-6 && m.lessons.some(l => l.tag === 'bridge-build-change'));
}

// 4. Mask encoding compatibility with untouched blind_bench.ts
{
  const fakeOut = {
    safety_pass: true, strict_all: true, final_wp_reached: true, strict_goal: false,
    collisions: 0, fence_breaches: 0, native_pass: true, effective_voyage: true,
    effective_mission: true, voyage_eligible: true, req_failsafe: false, low_speed_frac: 0.12,
  };
  const m = perMaskV6(fakeOut);
  ok('perMaskV6 preserves bit0..6 identical to blind_bench.maskFromOutcome', (m & 0x7f) === (maskFromOutcome(fakeOut) & 0x7f));
  const st = v6FromMasks([m, m]);
  ok('v6FromMasks decodes effective_voyage and low_speed_frac from high bits', st.effective_voyage === 2 && st.voyage_eligible === 2 && Math.abs(st.mean_low_speed_frac - 0.12) < 1e-6);
}

// 5. USV-30 >=95% voyage gate boundary (27 pure voyages: 26 required)
{
  ok('MIN_VOYAGE_COMPLETION_RATE is 0.95 and 25/27 rejected while 26/27 passes',
    MIN_VOYAGE_COMPLETION_RATE === 0.95 &&
    !meetsUsv30VoyageGate({ voyage_eligible: 27, effective_voyage: 25, voyage_completion_rate: 25 / 27 }) &&
    meetsUsv30VoyageGate({ voyage_eligible: 27, effective_voyage: 26, voyage_completion_rate: 26 / 27 }));
}

// 6. Anti-parking blind overlay & OOD non-inferiority gate
{
  const baseMask = 1 | 2 | 4 | 128 | 256 | 512; // safety+strict+goal+ev+em+ve
  const champ = Array.from({ length: 40 }, () => baseMask);
  const parkCand = Array.from({ length: 40 }, (_, i) => i < 5 ? (baseMask & ~256) | (60 << 10) : baseMask); // 5 missing effective_mission + high low speed
  ok('blindV6Overlay rejects parking/low-speed gaming', !blindV6Overlay(champ, parkCand).pass);
  const colCand = champ.map((m, i) => i < 2 ? (m | 16) : m);
  ok('oodPromotionGate rejects added OBB hull collision episodes', !oodPromotionGate(champ, colCand, 5).pass);
  const safeRegress = champ.map((m, i) => i < 3 ? (m & ~1) : m);
  ok('oodPromotionGate rejects safety_pass count regression', !oodPromotionGate(champ, safeRegress, 5).pass);
  const goodCand = champ.map(m => m | 8); // more strict_goal, utility +0.4
  ok('oodPromotionGate passes non-degraded utility-improving candidate', oodPromotionGate(champ, goodCand, 0.4).pass);
}

// 7. advanceAfterUsv30 + applyFinalDecisionV6 state machine transitions
function mkUsvS(ev, safety, strict, colEp = 0, fenceEp = 0) {
  return {
    n: 30, safety_pass: safety, strict_all: strict, final_wp_reached: ev,
    effective_voyage: ev, voyage_eligible: 27, voyage_completion_rate: Number((ev / 27).toFixed(4)),
    collisions_episodes: colEp, fence_episodes: fenceEp, mean_low_speed_frac: 0.01, mean_min_hull_gap_m: 40,
  };
}
{
  const { ctx } = makeMockCtx();
  const tr = new RsiTrainer(ctx, {});
  const mkM = (candUsvS) => {
    const m = freshClone();
    const candGene = { ...m.champion, heading_kp: m.champion.heading_kp + 0.05 };
    const basePer = Array.from({ length: 200 }, () => 1 | 2 | 4);
    m.blindPassed = [{ label: 'cand_1', gene: candGene, per: basePer, s: { v6Score: 200, mean_reward: 100, safety_pass: 195 } }];
    m.lastBlindGate = { candidates: [{ label: 'cand_1', blind_pass: true }] };
    m.usvResults = [
      { label: 'champion', isIncumbent: true, gene: m.champion, s: mkUsvS(26, 30, 26), failIdx: [] },
      { label: 'cand_1', isIncumbent: false, gene: candGene, s: candUsvS, failIdx: [] },
    ];
    m.cfg.oodN = 40;
    m.oodN = 40;
    return m;
  };
  function freshClone() { return structuredClone(baseMeta); }

  const baseMeta = await tr.loadMeta();

  // 7a. Candidate 25/27 -> rejected immediately, no OOD run, champion retained
  let mA = mkM(mkUsvS(25, 30, 26));
  const champBefore = { ...mA.champion };
  tr.advanceAfterUsv30(mA);
  ok('25/27 (92.6%) candidate is rejected at USV-30 gate and skips OOD (finalize retained)', mA.phase === 'finalize' && mA.lastGenPromoted === false && mA.lastOodGate.checked === false && mA.champion.xte_lead_m === champBefore.xte_lead_m);

  // 7b. Candidate 26/27 passes USV gate -> enters OOD; incomplete OOD cannot promote; complete non-inferior OOD promotes
  let mB = mkM(mkUsvS(26, 30, 26));
  tr.advanceAfterUsv30(mB);
  ok('26/27 (96.3%) candidate passes USV-30 gate and enters rolling OOD with paired incumbent', mB.phase === 'ood' && mB.oodQueue.length === 2 && mB.oodQueue[0].isIncumbent);

  const specsOk = mB.oodSpecArray ? null : null;
  const baseOodMask = 1 | 2 | 4 | 128 | 256 | 512;
  mB.oodPer = [Array(40).fill(baseOodMask), Array(15).fill(baseOodMask | 8)];
  tr.applyFinalDecisionV6(mB);
  ok('incomplete OOD results never promote (hard requirement)', mB.lastGenPromoted === false && mB.lastOodGate.checked === false);

  mB.oodPer = [Array(40).fill(baseOodMask), Array(40).fill(baseOodMask | 8)];
  tr.applyFinalDecisionV6(mB);
  ok('complete OOD non-inferior candidate with USV-30 pass promotes and refreshes caches', mB.lastGenPromoted === true && mB.phase !== undefined && mB.champBlind?.geneKey === geneKeyOf(mB.champion, tr.getBridge().buildId) && mB.champUsv?.geneKey === geneKeyOf(mB.champion, tr.getBridge().buildId));

  // 7c. OOD collision regression blocks promotion even if USV-30 passed
  let mC = mkM(mkUsvS(26, 30, 26));
  tr.advanceAfterUsv30(mC);
  mC.oodPer = [Array(40).fill(baseOodMask), Array(40).fill(baseOodMask).map((v, i) => i < 2 ? (v | 16 | 1) : v)];
  tr.applyFinalDecisionV6(mC);
  ok('OOD hull-collision regression blocks promotion even after USV-30 pass', mC.lastGenPromoted === false && mC.lastOodGate.candidates[0]?.pass === false);

  // 7d. oodSpecAt deterministic per (oi, gen) and differs across generations
  const s1 = tr.oodSpecAt(3, 2), s1b = tr.oodSpecAt(3, 2), sNext = tr.oodSpecAt(3, 3);
  ok('oodSpecAt is deterministic within a generation and rotates fresh seeds across generations', s1.id === s1b.id && JSON.stringify(s1) === JSON.stringify(s1b) && s1.id !== sNext.id);
}

// 8. Regression: blind candidate index must use blindBi (legacy m.bi=NaN caused infinite blind pre loop)
{
  const { BLIND_CORE_N } = await import(pathToFile(path.join(root, 'dist_test', 'v6_unit', 'blind_bench.mjs')));
  const { ctx: ctxP } = makeMockCtx();
  const trP = new RsiTrainer(ctxP, {});
  const freshM = await trP.loadMeta();
  const polluted = {
    ...structuredClone(freshM),
    phase: 'blind', blindStage: 'pre', si: 37, blindBi: 1, bi: NaN,
    blindCands: [{ ...freshM.champion }, { ...freshM.champion, heading_kp: freshM.champion.heading_kp + 0.1 }],
    blindPrePer: [[], []],
    champBlind: { geneKey: 'keep-me', per: Array(200).fill(7), s: { valScore: 180 } },
    blindBiSchemaFixed: undefined,
  };
  const { ctx: ctxFix, store } = makeMockCtx({ state: polluted });
  const trFix = new RsiTrainer(ctxFix, {});
  const mFix = await trFix.loadMeta();
  ok('loadMeta one-time repair resets NaN-polluted blind phase to clean prepare and removes legacy bi field',
    mFix.phase === 'prepare' && mFix.blindStage === 'incumbent' && mFix.blindBi === 0 && mFix.si === 0 &&
    mFix.blindBiSchemaFixed === true && !('bi' in mFix) && mFix.champBlind?.geneKey === 'keep-me');

  // Idempotency: subsequent loadMeta must NOT wipe normal in-progress phase again
  mFix.phase = 'train'; mFix.ci = 2; mFix.si = 5;
  store.set('state', structuredClone(mFix));
  const mAgain = await trFix.loadMeta();
  ok('blindBi one-time schema fix is idempotent (does not wipe later in-progress generations)', mAgain.phase === 'train' && mAgain.ci === 2 && mAgain.si === 5);

  // getStatus progress finite during blind pre
  const stPre = await trFix.getStatus({ ...mFix, phase: 'blind', blindStage: 'pre', blindBi: 1, si: 20, blindCands: [{}, {}, {}] });
  ok('getStatus blind pre reports finite phase_done/phase_progress (never JSON-null from NaN)',
    Number.isFinite(stPre.phase_done) && Number.isFinite(stPre.phase_progress) && stPre.phase_done === (stPre.phase_total / 3) + 20);

  // Real runBoundedSlice stepping across candidate boundary via blindBi (2 real episodes)
  const { ctx: ctxRun } = makeMockCtx();
  const trRun = new RsiTrainer(ctxRun, {});
  const m = await trRun.loadMeta();
  m.phase = 'blind'; m.blindStage = 'pre'; m.blindBi = 0; m.si = BLIND_CORE_N - 1;
  m.blindCands = [{ ...m.champion }, { ...m.champion, heading_kp: m.champion.heading_kp + 0.25 }];
  const baseMask = 1 | 2 | 4 | 128 | 256 | 512;
  m.blindPrePer = [Array(BLIND_CORE_N - 1).fill(baseMask), []];
  m.autoSliceEpisodes = 2; m.cfg.sliceEpisodes = 3; m.sliceBudgetMs = 60000;
  await trRun.runBoundedSlice(m);
  ok('blind pre advances blindBi 0->1 and writes per-candidate arrays m.blindPrePer[0]/[1] without NaN index',
    m.blindBi === 1 && m.si === 1 && m.blindPrePer[0].length === BLIND_CORE_N && m.blindPrePer[1].length === 1);

  // pre -> final boundary (blindBi >= blindCands.length) with 0 extra episodes
  m.blindPrePer = [Array(BLIND_CORE_N).fill(baseMask), Array(BLIND_CORE_N).fill(baseMask)];
  m.champBlind = { geneKey: 'test', per: Array(200).fill(baseMask), s: { valScore: 180 } };
  m.blindBi = m.blindCands.length;
  await trRun.runBoundedSlice(m);
  ok('blind pre completes via blindBi bound and transitions to final with blindBi=0 and si=coreN',
    m.phase === 'blind' && m.blindStage === 'final' && m.blindBi === 0 && m.si === BLIND_CORE_N && m.blindFinalIdx.length >= 1);

  // final -> usv30/finalize boundary (blindBi >= blindFinalIdx.length) with 0 extra episodes
  m.blindFinalIdx = [0];
  m.blindFinalPer = [Array(200).fill(baseMask)];
  m.blindBi = 1;
  m.usvQueue = []; m.usvIdx = 0; m.usvResults = [];
  await trRun.runBoundedSlice(m);
  ok('blind final completes via blindBi bound and leaves blind phase without hanging',
    m.phase !== 'blind' && Number.isFinite(m.si));
}

// 9. Protocol v6.1: broad-random train distribution + disjoint OOD seeds + hard 0-collision OOD gate
{
  const okMask = 1 | 2 | 4 | 128 | 256 | 512;
  const col1 = okMask | 16; // OBB hull collision bit
  const fence1 = okMask | 32; // OBB hull fence breach bit
  const champ2Col = Array(40).fill(okMask).map((v, i) => (i < 2 ? col1 : v));
  const cand1Col = Array(40).fill(okMask).map((v, i) => (i < 1 ? col1 : v));
  const gBetterButOneCol = oodPromotionGate(champ2Col, cand1Col, 5, 0, 0);
  ok('v6.1 hard OOD cap rejects candidate with 1 collision even when better than 2-collision incumbent',
    !gBetterButOneCol.pass && gBetterButOneCol.reasons.some(r => r.includes('绝对船体碰撞局数超硬上限')));
  const candFence = Array(40).fill(okMask).map((v, i) => (i < 1 ? fence1 : v));
  ok('v6.1 hard OOD cap rejects candidate with any fence breach or collision (0 collision/0 fence required)',
    !oodPromotionGate(Array(40).fill(okMask), candFence, 5, 0, 0).pass &&
    oodPromotionGate(Array(40).fill(okMask), Array(40).fill(okMask), 0.2, 0, 0).pass);

  // Seed band disjointness and intensity spread across 40 generations x 120 OOD scenarios
  const { ctx } = makeMockCtx();
  const tr = new RsiTrainer(ctx, {});
  let minI = 1, maxI = 0, allBandsOk = true;
  for (let gen = 13; gen < 53; gen++) {
    for (let oi = 0; oi < DEFAULT_OOD_N_V6_1; oi++) {
      const s = tr.oodSpecAt(oi, gen);
      const sd = s.lineage.seed;
      if (sd < OOD_V6_SEED_MIN || sd >= OOD_V6_SEED_MIN + OOD_V6_SEED_SPAN ||
          (sd >= 300_000_000 && sd < 400_000_000) ||
          (sd >= BROAD_TRAIN_SEED_MIN && sd < BROAD_TRAIN_SEED_MIN + BROAD_TRAIN_SEED_SPAN) || sd < 100_000_000) {
        allBandsOk = false;
      }
      const inten = oodIntensityAt(oi);
      minI = Math.min(minI, inten); maxI = Math.max(maxI, inten);
      if (!s.lineage.tag.includes(`i${Math.round(inten * 100)}`)) allBandsOk = false;
    }
  }
  ok('v6.1 rolling OOD seeds strictly in [150M,290M) disjoint from 3,600 test [300M,400M) and broad train band',
    allBandsOk && OOD_V6_SEED_MIN + OOD_V6_SEED_SPAN <= 300_000_000);
  ok('v6.1 OOD intensity spans full 0.30-0.72 range (no longer capped at 0.57)',
    minI >= BROAD_INTENSITY_MIN - 1e-9 && maxI >= BROAD_INTENSITY_MAX - 0.01 && minI <= BROAD_INTENSITY_MIN + 0.01);

  // Fresh prepareGeneration includes broad-random 0.30..0.72 train slots on disjoint [860M,959M) seeds
  const m = await tr.loadMeta();
  m.generation = 20; m.cfg.trainN = 24; m.hardArchiveCount = 0;
  await tr.prepareGeneration(m);
  const specs = await tr.loadChunked('ts:', m.trainCount, 8);
  const broad = specs.filter(s => s.lineage?.tag?.startsWith('broad_random_i'));
  const broadSeedsUnique = new Set(broad.map(s => s.lineage.seed)).size === broad.length;
  const broadSeedsValid = broad.every(s => s.lineage.seed >= BROAD_TRAIN_SEED_MIN &&
    s.lineage.seed < BROAD_TRAIN_SEED_MIN + BROAD_TRAIN_SEED_SPAN &&
    !(s.lineage.seed >= 300_000_000 && s.lineage.seed < 400_000_000));
  const broadIntensOk = broad.every(s => {
    const mm = s.lineage.tag.match(/^broad_random_i(\d+)_(adversarial|jitter)$/);
    return mm && Number(mm[1]) >= 30 && Number(mm[1]) <= 72;
  });
  const famsCovered = new Set(broad.map(s => s.family)).size;
  ok('prepareGeneration injects >=6 broad-random slots (9-family coverage, unique disjoint seeds in [860M,959M), intensity 0.30..0.72)',
    broad.length >= 6 && broadSeedsUnique && broadSeedsValid && broadIntensOk && famsCovered === Math.min(broad.length, 9));

  // loadMeta one-time v6.1 migration upgrades stored oodN 60 -> 120 and is idempotent
  const { ctx: ctxOld, store: storeOld } = makeMockCtx({ state: { ...structuredClone(m), protocolVersion: 6, bridgeBuildId: tr.getBridge().buildId, cfg: { ...m.cfg, oodN: 60 }, oodN: 60, phase: 'train', oodV6_1Upgraded: false } });
  const trUp = new RsiTrainer(ctxOld, {});
  const mUp = await trUp.loadMeta();
  storeOld.set('state', structuredClone(mUp));
  const mUp2 = await trUp.loadMeta();
  ok('v6.1 loadMeta upgrades stored cfg.oodN from 60 to 120 once without repeated resets',
    mUp.cfg.oodN === DEFAULT_OOD_N_V6_1 && mUp.oodN === DEFAULT_OOD_N_V6_1 && mUp.oodV6_1Upgraded === true &&
    mUp.lessons.some(l => l.tag === 'broad-ood-v6.1') && mUp2.phase === mUp.phase);
}

console.log(`\nALL ${checks.length} TRAINER V6 GATE CHECKS PASSED`);
process.exit(0);
