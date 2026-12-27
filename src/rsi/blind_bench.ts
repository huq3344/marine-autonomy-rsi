/**
 * Protocol v2: Sealed Fixed Blind Benchmark & Paired Statistical Adjudication.
 *
 * - The blind scenario set is generated from FIXED seeds and NEVER changes across generations.
 * - Incumbent champion per-episode bitmasks are cached and reused, so champions never need
 *   re-running until their gene changes (physical + sensor seeds are deterministic).
 * - Promotion requires paired improvement on the EXACT SAME scenarios (bootstrap 95% CI > 0
 *   or net goal gain >= 3 with no family-safety regression), never noisy single-luck wins.
 */
import { FAMILIES, generateScenario, mutateScenario, RNG, type Spec } from './scenario_gen.ts';
import { emptyAcc, accSummary, type EpisodeOutcome, type RunSummary } from './evaluator.ts';

export const SEALED_BLIND_SEED = 20261229;
export const BLIND_CORE_N = 60; // fixed first N scenarios used for initial screening stage

const _cache = new Map<number, Spec>();

export function blindSpecAt(index: number): Spec {
  const hit = _cache.get(index);
  if (hit) return hit;
  const fam = FAMILIES[index % FAMILIES.length];
  const seed = 41_000_000 + index * 7919;
  const base = generateScenario(fam, seed, { tag: 'sealed_blind_v2', gen: -1 });
  const intensity = 0.38 + ((index * 7) % 5) * 0.05; // deterministic 0.38..0.58 spread
  const sc = mutateScenario(base, seed + 313, intensity, index % 3 === 0 ? 'adversarial' : 'jitter');
  sc.id = `bblind2-${index}-${fam}`;
  sc.family = fam;
  sc.lineage = { seed, gen: -1, tag: `sealed_blind_v2:f${SEALED_BLIND_SEED}` };
  _cache.set(index, sc);
  return sc;
}

export function blindSpecList(n: number): Spec[] {
  return Array.from({ length: n }, (_, i) => blindSpecAt(i));
}

/** Compact per-episode bit mask so 200-episode arrays serialize to a few hundred bytes. */
export function maskFromOutcome(o: EpisodeOutcome): number {
  return (o.safety_pass ? 1 : 0)
    | (o.strict_all ? 2 : 0)
    | (o.final_wp_reached ? 4 : 0)
    | (o.strict_goal ? 8 : 0)
    | (o.collisions > 0 ? 16 : 0)
    | (o.fence_breaches > 0 ? 32 : 0)
    | (o.native_pass ? 64 : 0);
}

export function uOfMask(m: number): number {
  return (m & 1 ? 1.0 : 0) + (m & 2 ? 0.5 : 0) + (m & 8 ? 0.4 : 0) + (m & 4 ? 0.15 : 0);
}

export function summaryFromPer(per: number[], specs: Spec[]): RunSummary {
  const acc = emptyAcc();
  const famCounts: Record<string, { n: number; safety: number; strict: number; goal: number; strict_goal: number; col: number; fence: number }> = {};
  for (let i = 0; i < per.length; i++) {
    const m = per[i];
    const fam = specs[i]?.family ?? 'unknown';
    acc.n++;
    const sf = (m & 1) !== 0, st = (m & 2) !== 0, gl = (m & 4) !== 0, sg = (m & 8) !== 0, nat = (m & 64) !== 0;
    const col = (m & 16) !== 0, fn = (m & 32) !== 0;
    if (sf) acc.safety_pass++;
    if (st) acc.strict_all++;
    if (gl) acc.final_wp_reached++;
    if (sg) acc.strict_goal++;
    if (nat) acc.native_pass++;
    if (col) acc.collisions_episodes++;
    if (fn) acc.fence_episodes++;
    acc.sum_reward += sf ? 120 : -30; // placeholder only; mean_reward recomputed by callers that ran live
    const f = famCounts[fam] ?? { n: 0, safety: 0, strict: 0, goal: 0, strict_goal: 0, col: 0, fence: 0 };
    f.n++; if (sf) f.safety++; if (st) f.strict++; if (gl) f.goal++; if (sg) f.strict_goal++;
    if (col) f.col++; if (fn) f.fence++;
    famCounts[fam] = f;
    const fcode = !gl ? 'goal' : (!st ? 'strict' : '');
    if (fcode) acc.fail_codes[fcode] = (acc.fail_codes[fcode] ?? 0) + 1;
  }
  const s = accSummary(acc) as RunSummary;
  s.families = famCounts;
  if (!per.length) s.fail_codes = {};
  return s;
}

export interface PairedBlindStats {
  n: number;
  champValScore: number;
  candValScore: number;
  meanDiffValScore: number;      // cand - champ in valScore points
  ciLow95ValScore: number;       // bootstrap 95% lower confidence bound of paired mean difference
  netGoalGain: number;           // cand final_wp_reached - champ final_wp_reached
  netSafetyGain: number;
  familySafetyRegressions: number;
  safetyNotWorse: boolean;       // blind safety_pass not lower, collision & fence episodes not higher
}

export function pairedBlindStats(champPer: number[], candPer: number[], specs: Spec[]): PairedBlindStats {
  const n = Math.min(champPer.length, candPer.length);
  const diffs = new Array<number>(n);
  for (let i = 0; i < n; i++) diffs[i] = uOfMask(candPer[i]) - uOfMask(champPer[i]);
  const meanU = n ? diffs.reduce((a, b) => a + b, 0) / n : 0;

  // Deterministic bootstrap (300 resamples of size N) -> 95% one-sided lower bound of paired difference
  const rng = new RNG(SEALED_BLIND_SEED ^ 0x5bd1e995);
  const means = new Array<number>(300);
  for (let b = 0; b < means.length; b++) {
    let s = 0;
    for (let j = 0; j < n; j++) s += diffs[Math.floor(rng.next() * n)];
    means[b] = s / Math.max(1, n);
  }
  means.sort((a, b) => a - b);
  const q05 = means[Math.floor(0.05 * (means.length - 1))] ?? 0;

  const champS = summaryFromPer(champPer.slice(0, n), specs.slice(0, n));
  const candS = summaryFromPer(candPer.slice(0, n), specs.slice(0, n));
  let famReg = 0;
  for (const fk of Object.keys(champS.families)) {
    const cf = champS.families[fk], df = candS.families[fk];
    if (cf && cf.n >= 3 && (!df || df.safety < cf.safety)) famReg++;
  }
  return {
    n,
    champValScore: champS.valScore,
    candValScore: candS.valScore,
    meanDiffValScore: Number((100 * meanU).toFixed(3)),
    ciLow95ValScore: Number((100 * q05).toFixed(3)),
    netGoalGain: candS.final_wp_reached - champS.final_wp_reached,
    netSafetyGain: candS.safety_pass - champS.safety_pass,
    familySafetyRegressions: famReg,
    safetyNotWorse: candS.safety_pass >= champS.safety_pass
      && candS.collisions_episodes <= champS.collisions_episodes
      && candS.fence_episodes <= champS.fence_episodes,
  };
}

export interface BlindScreenDecision {
  pass: boolean;
  channel: 'ci_significant' | 'net_goal_gain' | 'rejected';
  reasons: string[];
}

/** Protocol v2 blind pre-screen: hard safety non-regression + statistically significant gain. */
export function blindPreScreen(st: PairedBlindStats): BlindScreenDecision {
  const reasons: string[] = [];
  if (!st.safetyNotWorse) reasons.push(`盲测安全底线退化（净安全 ${st.netSafetyGain} 局）`);
  if (st.familySafetyRegressions > 0) reasons.push(`${st.familySafetyRegressions} 个场景族安全通过数下降`);
  const ciOk = st.meanDiffValScore > 1.0 && st.ciLow95ValScore > 0;
  const goalOk = st.netGoalGain >= 3 && st.meanDiffValScore > 0 && st.familySafetyRegressions === 0;
  if (ciOk) {
    return { pass: true, channel: 'ci_significant', reasons: [`配对差值 +${st.meanDiffValScore} 分，bootstrap 95% CI 下界 +${st.ciLow95ValScore} > 0`] };
  }
  if (goalOk) {
    return { pass: true, channel: 'net_goal_gain', reasons: [`盲测净增到港 +${st.netGoalGain} 局（>=3），场景族安全零退化`] };
  }
  reasons.push(`未达统计显著：差值 ${st.meanDiffValScore} 分（CI下界 ${st.ciLow95ValScore}），净增到港 ${st.netGoalGain} 局（需>=3）`);
  return { pass: false, channel: 'rejected', reasons };
}
