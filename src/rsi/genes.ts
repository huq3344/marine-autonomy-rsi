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

export function fullLabConfig(gene?: Partial<Gene>): Record<string, number | string> {
  const norm = normalizeGene(gene);
  const cfg: Record<string, number | string> = { ...DEFAULT_LAB_CONFIG, ...norm };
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
  return child;
}

export function crossoverGene(a: Gene, b: Gene, rng: RNG, scale: number): Gene {
  const c: Gene = { profile: 'baseline' };
  const na = normalizeGene(a), nb = normalizeGene(b);
  for (const k of GENE_KEYS) {
    c[k] = clampGene(k, Number(rng.chance(0.5) ? na[k] : nb[k]) + rng.gauss(0.35) * scale * (GENE_BOUNDS[k][1] - GENE_BOUNDS[k][0]));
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
  return c;
}
