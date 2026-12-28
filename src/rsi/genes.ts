import { RNG } from './scenario_gen.ts';

export type Gene = Record<string, number | string>;

export const DEFAULT_LAB_CONFIG: Record<string, number | string> = {
  profile: 'baseline',
  safe_radius_m: 150.0,
  cpa_horizon_s: 60.0,
  min_dwell_ms: 3000,
  max_rudder_deg: 35.0,
  max_rudder_rate_deg_s: 20.0,
  max_thrust_pct: 100.0,
  max_thrust_rate_pct_s: 80.0,
  heading_kp: 1.75,
  thrust_kp: 35.0,
  thrust_base_pct: 76.0,
  dt_s: 0.1,
  nogo_guard_m: 25.0,
  clearance_pref_m: 62.0,
  wp_capture_m: 26.0,
  wp_pass_margin_m: 10.0,
  xte_lead_m: 90.0,
  xte_max_corr_deg: 25.0,
  rule_side_penalty: 35.0,
  loiter_enter_m: 50.0,
  loiter_min_spd_m: 16.0,
  loiter_gain: 0.14,
  final_direct_bearing_m: 0.0,
};

export const GENE_BOUNDS: Record<string, [number, number]> = {
  xte_lead_m: [55, 150],
  xte_max_corr_deg: [16, 36],
  rule_side_penalty: [15, 70],
  heading_kp: [1.1, 2.5],
  thrust_kp: [24, 50],
  nogo_guard_m: [18, 45],
  clearance_pref_m: [48, 105],
  wp_capture_m: [20, 36],
  wp_pass_margin_m: [6, 17],
  loiter_enter_m: [45, 120],
  loiter_min_spd_m: [8, 24],
  loiter_gain: [0.09, 0.32],
  final_direct_bearing_m: [0, 160],
  // v2 newly unlocked safety/cost parameters (bounded to safe physical ranges)
  safe_radius_m: [90, 220],
  cpa_horizon_s: [40, 120],
  thrust_base_pct: [55, 96],
};

export const GENE_KEYS = Object.keys(GENE_BOUNDS);

// Step 2: policy + Simplex shield genome fields (kept separate from LabConfig keys so
// `fullLabConfig` stays a pure 16-parameter LabConfig while whole candidates carry policy).
export const POLICY_GENE_BOUNDS: Record<string, [number, number]> = {
  pol_mode: [0, 1], // 0 = explicit candidate cost weights, 1 = context cost-weight PolicyModel MLP
  pz0: [-2.4, 2.4], pz1: [-2.4, 2.4], pz2: [-2.4, 2.4], pz3: [-2.4, 2.4],
  pz4: [-2.4, 2.4], pz5: [-2.4, 2.4], pz6: [-2.4, 2.4], pz7: [-2.4, 2.4],
  pz8: [-2.4, 2.4], pz9: [-2.4, 2.4], pz10: [-2.4, 2.4], pz11: [-2.4, 2.4],
  pw0: [0.35, 2.8], pw1: [0.35, 2.8], pw2: [0.35, 2.8], pw3: [0.35, 2.8],
  shield_min_cpa_m: [32, 95],
  shield_hold_ms: [4000, 20000],
  pol_replan_every: [1, 4],
};
export const POLICY_GENE_KEYS = Object.keys(POLICY_GENE_BOUNDS);
export const POLICY_INT_KEYS = new Set(['pol_mode', 'pol_replan_every']);

export function defaultPolicyGeneFields(): Record<string, number> {
  const out: Record<string, number> = { pol_mode: 1, shield_min_cpa_m: 45, shield_hold_ms: 8000, pol_replan_every: 2 };
  for (let k = 0; k < 12; k++) out[`pz${k}`] = 0;
  for (let k = 0; k < 4; k++) out[`pw${k}`] = 1;
  return out;
}

/** Exact PPO-pretrained policy point inside subspace ES (z = 0, cost multipliers = 1). */
export function ppoOriginPolicyFields(): Record<string, number> {
  return { ...defaultPolicyGeneFields(), pol_mode: 1 };
}

export function clampPolicyKey(k: string, v: number): number {
  const [lo, hi] = POLICY_GENE_BOUNDS[k];
  const c = Math.max(lo, Math.min(hi, Number.isFinite(v) ? v : lo));
  return POLICY_INT_KEYS.has(k) ? Math.round(c) : Math.round(c * 1000) / 1000;
}

/** Build the `policy` block sent in reset JSON for the Rust WASM policy + shield bridge. */
export function policyBlockFromGene(
  gene?: Partial<Gene> | null,
  overrides?: Partial<{ use_shield: boolean; enabled: boolean; use_gru: boolean; use_ppo_base: boolean }>,
): Record<string, unknown> {
  if (!gene || Object.keys(gene).length === 0) return { enabled: false };
  const def = defaultPolicyGeneFields();
  const mode = clampPolicyKey('pol_mode', Number(gene.pol_mode ?? def.pol_mode));
  const z: number[] = [];
  for (let k = 0; k < 12; k++) z.push(clampPolicyKey(`pz${k}`, Number(gene[`pz${k}`] ?? def[`pz${k}`])));
  const cost_scale: number[] = [];
  for (let k = 0; k < 4; k++) cost_scale.push(clampPolicyKey(`pw${k}`, Number(gene[`pw${k}`] ?? def[`pw${k}`])));
  const geneAny = gene as Record<string, number | undefined>;
  return {
    enabled: overrides?.enabled ?? true,
    mode,
    z,
    cost_scale,
    use_shield: overrides?.use_shield ?? true, // Simplex shield locked ON for deployment
    use_gru: overrides?.use_gru ?? (geneAny.use_gru !== 0),
    use_ppo_base: overrides?.use_ppo_base ?? (geneAny.use_ppo_base !== 0),
    replan_every: clampPolicyKey('pol_replan_every', Number(gene.pol_replan_every ?? def.pol_replan_every)),
    shield_min_cpa_m: clampPolicyKey('shield_min_cpa_m', Number(gene.shield_min_cpa_m ?? def.shield_min_cpa_m)),
    shield_hold_ms: clampPolicyKey('shield_hold_ms', Number(gene.shield_hold_ms ?? def.shield_hold_ms)),
  };
}

export function fullLabConfig(gene?: Partial<Gene>): Record<string, number | string> {
  const norm = normalizeGene(gene);
  const cfg: Record<string, number | string> = { ...DEFAULT_LAB_CONFIG };
  for (const k of GENE_KEYS) cfg[k] = norm[k];
  cfg.max_rudder_deg = 35.0;
  cfg.max_rudder_rate_deg_s = 20.0;
  cfg.max_thrust_pct = 100.0;
  cfg.max_thrust_rate_pct_s = 80.0;
  cfg.dt_s = 0.1;
  return cfg;
}

export function clampGene(k: string, v: number): number {
  const [lo, hi] = GENE_BOUNDS[k];
  return Math.round(Math.max(lo, Math.min(hi, v)) * 1000) / 1000;
}

export function geneDist(a: Gene, b: Gene): number {
  let s = 0;
  for (const k of GENE_KEYS) {
    const [lo, hi] = GENE_BOUNDS[k];
    const d = ((Number(a[k]) - Number(b[k])) / (hi - lo)) || 0;
    s += d * d;
  }
  return Math.sqrt(s / GENE_KEYS.length);
}

export function normalizeGene(g?: Partial<Gene> | null): Gene {
  const out: Gene = { profile: 'baseline' };
  for (const k of GENE_KEYS) {
    const raw = g && Number.isFinite(Number(g[k])) ? Number(g[k]) : Number(DEFAULT_LAB_CONFIG[k]);
    out[k] = clampGene(k, raw);
  }
  const defP = defaultPolicyGeneFields();
  for (const k of POLICY_GENE_KEYS) {
    const raw = g && Number.isFinite(Number(g[k])) ? Number(g[k]) : defP[k];
    out[k] = clampPolicyKey(k, raw);
  }
  return out;
}

export function baseGene(): Gene {
  return normalizeGene();
}

export function mutateGene(parent: Gene, rng: RNG, scale: number): Gene {
  const child: Gene = normalizeGene(parent);
  for (const k of GENE_KEYS) {
    if (!rng.chance(0.68)) continue;
    const [lo, hi] = GENE_BOUNDS[k];
    const span = hi - lo;
    let v = Number(child[k]) + rng.gauss(1) * scale * span;
    if ((Number(parent[k]) <= lo + 0.02 * span || Number(parent[k]) >= hi - 0.02 * span) && rng.chance(0.5)) {
      v = lo + rng.next() * span * 0.6;
    }
    child[k] = clampGene(k, v);
  }
  for (const k of POLICY_GENE_KEYS) {
    if (!rng.chance(k === 'pol_mode' ? 0.08 : 0.42)) continue;
    const [lo, hi] = POLICY_GENE_BOUNDS[k];
    const span = hi - lo;
    const pScale = k.startsWith('pz') ? scale * 0.85 : scale;
    child[k] = clampPolicyKey(k, Number(child[k]) + rng.gauss(1) * pScale * (k.startsWith('pz') ? 0.9 : span * 0.35));
  }
  return child;
}

export function crossoverGene(a: Gene, b: Gene, rng: RNG, scale: number): Gene {
  const c: Gene = { profile: 'baseline' };
  const na = normalizeGene(a), nb = normalizeGene(b);
  for (const k of GENE_KEYS) {
    c[k] = clampGene(k, Number(rng.chance(0.5) ? na[k] : nb[k]) + rng.gauss(0.35) * scale * (GENE_BOUNDS[k][1] - GENE_BOUNDS[k][0]));
  }
  for (const k of POLICY_GENE_KEYS) {
    c[k] = clampPolicyKey(k, Number(rng.chance(0.5) ? na[k] : nb[k]) + rng.gauss(0.25) * scale * (POLICY_GENE_BOUNDS[k][1] - POLICY_GENE_BOUNDS[k][0]) * 0.3);
  }
  return c;
}

export function deGene(champ: Gene, e1: Gene, e2: Gene, rng: RNG): Gene {
  const f = rng.range(0.45, 0.85);
  const c: Gene = normalizeGene(champ);
  const ne1 = normalizeGene(e1), ne2 = normalizeGene(e2);
  for (const k of GENE_KEYS) {
    c[k] = clampGene(k, Number(c[k]) + f * (Number(ne1[k]) - Number(ne2[k])));
  }
  for (const k of POLICY_GENE_KEYS) {
    c[k] = clampPolicyKey(k, Number(c[k]) + f * (Number(ne1[k]) - Number(ne2[k])));
  }
  return c;
}
