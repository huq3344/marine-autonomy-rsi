/**
 * Protocol v6 compact per-episode bitmask + OBB hull-truth / effective-voyage statistics.
 *
 * Bit layout is intentionally compatible with sealed `blind_bench.ts` (untouched):
 *   bit0 (1)   safety_pass (v6: 0 OBB hull contacts + 0 hull fence intersections + graded hull CPA + rules + failsafe)
 *   bit1 (2)   strict_all (safety + max_xte within limit)
 *   bit2 (4)   final_wp_reached
 *   bit3 (8)   strict_goal
 *   bit4 (16)  collisions > 0 (OBB hull-contact event count > 0, 50 Hz checked)
 *   bit5 (32)  fence_breaches > 0 (OBB hull-fence intersection event count > 0, 50 Hz checked)
 *   bit6 (64)  native_pass (legacy center-CPA reference flag)
 * --- bits 7..16 are ignored by summaryFromPer / pairedBlindStats / uOfMask / blindPreScreen ---
 *   bit7 (128)   effective_voyage
 *   bit8 (256)   effective_mission
 *   bit9 (512)   voyage_eligible (non-failsafe-drill scenario)
 *   bits 10..16  round(low_speed_frac * 100) (0..100, seven bits 1024..64000)
 */
import type { EpisodeOutcome } from './evaluator.ts';

export function perMaskV6(o: EpisodeOutcome): number {
  const base = (o.safety_pass ? 1 : 0)
    | (o.strict_all ? 2 : 0)
    | (o.final_wp_reached ? 4 : 0)
    | (o.strict_goal ? 8 : 0)
    | (o.collisions > 0 ? 16 : 0)
    | (o.fence_breaches > 0 ? 32 : 0)
    | (o.native_pass ? 64 : 0);
  const lsp = Math.max(0, Math.min(127, Math.round(Number(o.low_speed_frac ?? 0) * 100)));
  return base
    | (o.effective_voyage ? 128 : 0)
    | (o.effective_mission ? 256 : 0)
    | ((o.voyage_eligible ?? !o.req_failsafe) ? 512 : 0)
    | (lsp << 10);
}

export function v6FromMasks(per: number[]) {
  const n = per.length;
  let safety = 0, colEp = 0, fenceEp = 0, ev = 0, em = 0, ve = 0, lspSum = 0;
  for (const m of per) {
    if (m & 1) safety++;
    if (m & 16) colEp++;
    if (m & 32) fenceEp++;
    if (m & 128) ev++;
    if (m & 256) em++;
    if (m & 512) ve++;
    lspSum += ((m >> 10) & 0x7f) / 100;
  }
  return {
    n,
    safety,
    colEp,
    fenceEp,
    effective_voyage: ev,
    effective_mission: em,
    voyage_eligible: ve,
    voyage_completion_rate: ve > 0 ? Number((ev / ve).toFixed(4)) : 0,
    effective_mission_rate: n > 0 ? Number((em / n).toFixed(4)) : 0,
    mean_low_speed_frac: n > 0 ? Number((lspSum / n).toFixed(4)) : 0,
  };
}

/** USV-30 effective-voyage hard gate (A④/A⑤): >=95% pure-voyage effective completion. */
export const MIN_VOYAGE_COMPLETION_RATE = 0.95;
export function meetsUsv30VoyageGate(s: { voyage_eligible?: number; effective_voyage?: number; voyage_completion_rate?: number }): boolean {
  const ve = Number(s.voyage_eligible ?? 0);
  const ev = Number(s.effective_voyage ?? 0);
  if (ve <= 0) return false;
  const reqEv = Math.ceil(MIN_VOYAGE_COMPLETION_RATE * ve - 1e-9);
  return ev >= reqEv && Number(s.voyage_completion_rate ?? 0) >= MIN_VOYAGE_COMPLETION_RATE - 1e-9;
}

export interface V6OverlayDecision {
  pass: boolean;
  reasons: string[];
}

/** Blind anti-parking overlay applied alongside sealed blindPreScreen (never replaces it). */
export function blindV6Overlay(champPer: number[], candPer: number[]): V6OverlayDecision {
  const reasons: string[] = [];
  const c = v6FromMasks(champPer), d = v6FromMasks(candPer);
  if (d.effective_mission < c.effective_mission) {
    reasons.push(`有效任务完成局数低于现任（${d.effective_mission} < ${c.effective_mission}）`);
  }
  if (d.mean_low_speed_frac > c.mean_low_speed_frac + 0.06) {
    reasons.push(`低速蠕行占比高于现任 ${(d.mean_low_speed_frac - c.mean_low_speed_frac).toFixed(3)}（>0.06），疑似减速苟分`);
  }
  return { pass: reasons.length === 0, reasons };
}

/** Rolling out-of-distribution (OOD) non-inferiority gate: fresh scenarios + fresh noise seeds. */
export function oodPromotionGate(
  champPer: number[],
  candPer: number[],
  meanDiffValScore: number,
  maxCandCollisionEp = 0,
  maxCandFenceEp = 0,
): V6OverlayDecision & { champ: ReturnType<typeof v6FromMasks>; cand: ReturnType<typeof v6FromMasks> } {
  const c = v6FromMasks(champPer), d = v6FromMasks(candPer);
  const reasons: string[] = [];
  if (d.colEp > maxCandCollisionEp) reasons.push(`OOD 候选绝对船体碰撞局数超硬上限（${d.colEp} > ${maxCandCollisionEp}）`);
  if (d.fenceEp > maxCandFenceEp) reasons.push(`OOD 候选绝对船体越界局数超硬上限（${d.fenceEp} > ${maxCandFenceEp}）`);
  if (d.colEp > c.colEp) reasons.push(`OOD 船体碰撞局数增加（${d.colEp} > ${c.colEp}）`);
  if (d.fenceEp > c.fenceEp) reasons.push(`OOD 船体越界局数增加（${d.fenceEp} > ${c.fenceEp}）`);
  if (d.safety < c.safety) reasons.push(`OOD 安全通过局数低于现任（${d.safety} < ${c.safety}）`);
  if (d.effective_mission < c.effective_mission) reasons.push(`OOD 有效任务完成低于现任（${d.effective_mission} < ${c.effective_mission}）`);
  if (d.mean_low_speed_frac > c.mean_low_speed_frac + 0.08) reasons.push(`OOD 低速占比增加超限（+${(d.mean_low_speed_frac - c.mean_low_speed_frac).toFixed(3)}）`);
  if (meanDiffValScore < -2.0) reasons.push(`OOD 配对效用均值差 ${meanDiffValScore} < -2.0 非劣界`);
  return { pass: reasons.length === 0, reasons, champ: c, cand: d };
}
