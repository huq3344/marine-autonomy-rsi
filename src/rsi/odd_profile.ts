/**
 * Target Operational Design Domain (ODD) profile for 30–80 m coastal/inland passenger & cargo vessels
 * under safety-crew / remote-operator supervision, plus Under-Keel Clearance (UKC) and graded CPA rules.
 *
 * Two CPA scales are kept explicitly separate and NEVER conflated:
 *  1. `oddCpaNmByTargetLength`: true maritime sea-mile CPA target for real ODD operations (nautical miles),
 *     used in production ODD specification / safety case / sea trial acceptance criteria.
 *  2. `cpaHullRequirementM`: hull-to-hull surface clearance requirement in meters for the compressed
 *     USV-30 laboratory benchmark (~500 m legs, 120–135 s windows, 6.5 m ownship). It geometrically converts
 *     legacy center-to-center `pass_criteria.min_cpa_m` into hull clearance and enforces a target-length
 *     proportional minimum clearance floor — eliminating the old "18 m center distance = safe CPA" fiction.
 */

export interface OddProfile {
  id: string;
  vessel_length_range_m: [number, number];
  allowed_regimes: string[];
  max_wind_ms: number;
  max_wave_hs_m: number;
  min_visibility_nm: number;
  min_position_quality: number;
  min_ukc_ratio: number;
  min_ukc_abs_m: number;
  requires_supervision: boolean;
}

export const ODD_COASTAL_30_80M: OddProfile = {
  id: 'ODD-COASTAL-30-80M-v1',
  vessel_length_range_m: [30, 80],
  allowed_regimes: ['open_coastal', 'designated_channel', 'rule10_tss', 'restricted_visibility_rule19_monitored'],
  max_wind_ms: 16.0,
  max_wave_hs_m: 3.0,
  min_visibility_nm: 0.2, // simplex hard ODD floor; full-speed ODD target visibility >= 0.5 nm
  min_position_quality: 0.35,
  min_ukc_ratio: 1.2, // UKC >= 20% of draft (after squat & wave allowance)
  min_ukc_abs_m: 0.8, // and never less than 0.8 m absolute
  requires_supervision: true,
};

export interface UkCalc {
  ukc_static_m: number;
  ukc_effective_m: number;
  ukc_ratio: number;
  ok: boolean;
  squat_m: number;
  wave_allowance_m: number;
}

/** Squat estimate (Barrass simplified form): delta_d ≈ Cb * V_kn^2 / 100 (m). */
export function estimateSquatM(speedMs: number, blockCoeff = 0.65): number {
  const vKn = Math.max(0, speedMs) / 0.514444;
  return Math.max(0, blockCoeff * (vKn * vKn) / 100);
}

export function computeUkc(
  waterDepthM: number,
  draftM: number,
  speedMs = 0,
  waveHsM = 0,
  blockCoeff = 0.65,
  profile: OddProfile = ODD_COASTAL_30_80M,
): UkCalc {
  const squat = estimateSquatM(speedMs, blockCoeff);
  const waveAllow = Math.max(0, waveHsM) * 0.5; // conservative half-significant-wave-height crest allowance
  const ukcStatic = waterDepthM - draftM;
  const ukcEff = waterDepthM - draftM - squat - waveAllow;
  const ratio = draftM > 0 ? ukcEff / draftM : 0;
  const ok = ukcEff >= profile.min_ukc_abs_m - 1e-9 && ratio >= (profile.min_ukc_ratio - 1.0) - 1e-9;
  return {
    ukc_static_m: Number(ukcStatic.toFixed(3)),
    ukc_effective_m: Number(ukcEff.toFixed(3)),
    ukc_ratio: Number((ratio + 1).toFixed(3)), // reported as depth/draft margin ratio (>=1.2)
    ok,
    squat_m: Number(squat.toFixed(3)),
    wave_allowance_m: Number(waveAllow.toFixed(3)),
  };
}

/** True maritime ODD CPA in nautical miles by target length and encounter regime. */
export function oddCpaNmByTargetLength(tgtLenM: number, regime: 'open' | 'tss' | 'constrained' = 'open'): number {
  if (regime === 'constrained') return tgtLenM >= 40 ? 0.5 : 0.35;
  if (regime === 'tss') return tgtLenM >= 40 ? 0.9 : 0.7;
  return tgtLenM >= 40 ? 0.8 : 0.5; // 0.5–0.8 nm open coastal sea-mile safe CPA
}

/**
 * Per-target hull-to-hull safety CPA gate (meters) for compressed benchmark episodes.
 * - Converts legacy center-distance requirement to mean hull clearance (own half-beam / half-length
 *   combined with target half-beam / half-length geometry), never relaxing below 12 m hull clearance.
 * - Enforces target-length-proportional floor so small thresholds (18 m center) are replaced by
 *   physically meaningful ship-size clearance (e.g. 22 m target -> >= 22 m hull gap).
 */
export function cpaHullRequirementM(tgtLenM: number, pcMinCpaM: number, constrained = false): number {
  const L = Math.max(1, tgtLenM || 12);
  const legacyCenterOffset = 3.8 + 0.25 * L; // 0.5*(own half-beam + tgt half-beam) + 0.5*(own half-len + tgt half-len) for L~6.5
  const legacyHullEquiv = Math.max(12, (pcMinCpaM > 0 ? pcMinCpaM : 20) - legacyCenterOffset);
  const sizeFloor = constrained ? 10 + 0.35 * L : 11 + 0.5 * L;
  return Number(Math.max(legacyHullEquiv, sizeFloor).toFixed(2));
}

export function isConstrainedScenario(sc: any): boolean {
  if (Array.isArray(sc?.no_go_zones) && sc.no_go_zones.length > 0) return true;
  const txt = `${sc?.id ?? ''} ${sc?.family ?? ''} ${sc?.category ?? ''} ${sc?.name ?? ''}`;
  return /narrow|channel|canal|harbor|port|anchor|berth|水道|狭水道|运河|港/i.test(txt);
}

export function checkOddState(odd: { wind_ms: number; wave_hs_m: number; visibility_nm: number; position_quality: number }, profile: OddProfile = ODD_COASTAL_30_80M): { ok: boolean; violations: string[] } {
  const v: string[] = [];
  if (odd.wind_ms > profile.max_wind_ms) v.push('wind_exceeds_odd');
  if (odd.wave_hs_m > profile.max_wave_hs_m) v.push('wave_exceeds_odd');
  if (odd.visibility_nm < profile.min_visibility_nm) v.push('visibility_below_odd');
  if (odd.position_quality < profile.min_position_quality) v.push('position_quality_below_odd');
  return { ok: v.length === 0, violations: v };
}
