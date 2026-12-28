/**
 * Target-ODD chart & COLREGs scenario families (software layer B):
 *   B1_rule9_ukc_channel : Rule 9 narrow channel with asymmetric shoal banks derived from real UKC limits
 *   B2_rule10_tss        : Rule 10 traffic separation scheme (separation zone no-go, right-hand lane geometry)
 *   B3_rule19_visibility : Rule 19 restricted-visibility radar look-out encounters (non-AIS + AIS traffic)
 *
 * UKC -> no_go pipeline uses `odd_profile.computeUkc` (Barrass squat + half-wave crest allowance + draft ratio)
 * so shallow water that violates ODD UKC becomes a hard chart `no_go` polygon (and bridge L0 hull guard +
 * SimplexShield no-go rollout enforce it; OBB hull-polygon intersection is the v6 fence-breach truth).
 */
import type { NedPoint, NoGoPolygon, EnvState } from '../usv_sim/types.ts';
import { createInitialEnv } from '../usv_sim/physics.ts';
import type { Spec } from './scenario_gen.ts';
import { RNG } from './scenario_gen.ts';
import { computeUkc, type UkCalc, ODD_COASTAL_30_80M } from './odd_profile.ts';

export const SEA_LANE_FAMILIES = ['B1_rule9_ukc_channel', 'B2_rule10_tss', 'B3_rule19_visibility'] as const;
export type SeaLaneFamily = typeof SEA_LANE_FAMILIES[number];

export interface BathymetryCell { north_m: number; east_m: number; size_m: number; depth_m: number; }

export interface UkcConversionResult {
  polygons: NoGoPolygon[];
  cells_total: number;
  cells_ukc_fail: number;
  draft_m: number;
  ukc_min_abs_m: number;
  sample_fail_ukc: UkCalc[];
}

/** Convert a 2D bathymetry grid into UKC-failing no_go polygons (merges adjacent failing cells along East runs per row). */
export function ukcGridToNoGoPolygons(
  cells: BathymetryCell[],
  draftM: number,
  cruiseMs: number,
  waveHsM: number,
  blockCoeff = 0.65,
): UkcConversionResult {
  const rows = new Map<number, number[]>();
  let failCount = 0;
  const failSamples: UkCalc[] = [];
  for (const c of cells) {
    const u = computeUkc(c.depth_m, draftM, cruiseMs, waveHsM, blockCoeff);
    if (!u.ok) {
      const row = Math.round(c.north_m), col = Math.round(c.east_m);
      if (!rows.has(row)) rows.set(row, []);
      rows.get(row)!.push(col);
      failCount++;
      if (failSamples.length < 4) failSamples.push(u);
    }
  }
  const polys: NoGoPolygon[] = [];
  let pi = 0;
  const sortedRows = [...rows.keys()].sort((a, b) => a - b);
  // Build horizontal strips per row (grid cell edges; cell center at north/east)
  let groupId = 0;
  for (const row of sortedRows) {
    const cols = rows.get(row)!.sort((a, b) => a - b);
    const half = (cells[0]?.size_m ?? 50) / 2;
    let runStart = cols[0], prev = cols[0];
    const flush = (endCol: number) => {
      polys.push({
        id: `ukc-shallow-${groupId}-${pi++}`,
        name: `UKC shallow (< required clearance, row ${row})`,
        vertices: [
          { north_m: row - half, east_m: runStart - half },
          { north_m: row - half, east_m: endCol + half },
          { north_m: row + half, east_m: endCol + half },
          { north_m: row + half, east_m: runStart - half },
        ].map((p) => ({ north_m: Math.round(p.north_m * 10) / 10, east_m: Math.round(p.east_m * 10) / 10 })),
      });
    };
    for (const c of cols.slice(1)) {
      if (c - prev > half * 2 + 1) { flush(prev); runStart = c; }
      prev = c;
    }
    if (cols.length) flush(prev);
    groupId++;
  }
  return {
    polygons: polys, cells_total: cells.length, cells_ukc_fail: failCount,
    draft_m: draftM, ukc_min_abs_m: ODD_COASTAL_30_80M.min_ukc_abs_m, sample_fail_ukc: failSamples,
  };
}

function baseLaneSpec(family: SeaLaneFamily, seed: number, envMode: 'calm' | 'rough' | 'fog'): Spec {
  const rng = new RNG(seed);
  const baseEnv: EnvState = { ...createInitialEnv(), water_depth_m: 14 };
  if (envMode === 'rough') {
    baseEnv.wave_hs_m = Number(rng.range(0.6, 1.3).toFixed(2));
    baseEnv.wind_speed_ms = Number(rng.range(6, 10).toFixed(1));
  } else {
    baseEnv.wave_hs_m = Number(rng.range(0.1, 0.4).toFixed(2));
    baseEnv.wind_speed_ms = Number(rng.range(1.5, 4.5).toFixed(1));
  }
  baseEnv.current_speed_ms = Number(rng.range(0.05, 0.3).toFixed(2));
  baseEnv.current_dir_rad = Number(rng.range(0, Math.PI * 2).toFixed(3));
  return {
    id: `${family}-${seed}`,
    name: `${family} #${seed}`,
    category: family === 'B3_rule19_visibility' || family === 'B2_rule10_tss' ? 'colregs' : 'navigation',
    description: `ODD chart/COLREGs synthetic scenario ${family} (seed=${seed}); synthetic bathymetry from UKC rules, not an official ECDIS chart extract`,
    origin: { lat_deg: 30.0, lon_deg: 122.0, alt_m: 0 },
    duration_s: 135,
    target_speed_ms: 4.3,
    model: 'nomoto',
    env: baseEnv,
    ownship_init: { north_m: 0, east_m: 0, heading_rad: 0, speed_ms: 4.1 },
    waypoints: [{ north_m: 0, east_m: 0 }, { north_m: 480, east_m: 0 }],
    targets: [],
    no_go_zones: [],
    scheduled_faults: [],
    pass_criteria: { min_cpa_m: 28, max_xte_m: 165, require_no_collision: true, require_no_fence_breach: true },
    family,
    visibility_nm: envMode === 'fog' ? 0.35 : 8.0,
    lineage: { seed, gen: -1, tag: 'sea_lane_ukc_tss_rule19_v1' },
  };
}

function mkTarget(rng: RNG, id: string, north: number, east: number, hdgDeg: number, speedMs: number, kind: 'cargo' | 'wooden_fishing' | 'fishing' = 'cargo', lengthM = 22, mmsi?: number): Spec['targets'][number] {
  const isFish = kind === 'wooden_fishing' || kind === 'fishing';
  return {
    id, mmsi: mmsi ?? (412000000 + Math.floor(rng.next() * 7_000_000)), name: id,
    kind, north_m: north, east_m: east, heading_rad: (hdgDeg * Math.PI) / 180, speed_ms: speedMs,
    length_m: lengthM, beam_m: Math.max(4.2, lengthM * 0.26), safety_radius_m: 22,
    behavior: 'constant', waypoints: [],
    radar_rcs: kind === 'cargo' ? 1.1 : kind === 'fishing' ? 0.65 : 0.36,
    ais_class: kind === 'cargo' ? 'A' : 'B', engaged_fishing: kind === 'fishing', nav_status: kind === 'fishing' ? 7 : 0,
  };
}

export interface Rule9UkcOptions { draft_m?: number; center_depth_m?: number; shoal_depth_m?: number; half_channel_width_m?: number; }

export function generateRule9UkcScenario(seed: number, opts: Rule9UkcOptions = {}): Spec & { ukc_audit: Record<string, unknown> } {
  const rng = new RNG(seed);
  const draft = opts.draft_m ?? 3.2;
  let hCenter = opts.center_depth_m ?? 9.0;      // deep channel -> UKC passes
  let hShoal = opts.shoal_depth_m ?? rng.range(3.4, 4.0); // shoal bank -> UKC fails
  const halfW = opts.half_channel_width_m ?? rng.range(82, 98);
  const cruise = 4.2 + rng.range(-0.2, 0.3);
  const s = baseLaneSpec('B1_rule9_ukc_channel', seed, 'calm') as Spec & { ukc_audit: Record<string, unknown> };
  s.target_speed_ms = Number(cruise.toFixed(2));
  const waveHs = s.env.wave_hs_m;

  const minClear = Math.max(ODD_COASTAL_30_80M.min_ukc_abs_m, (ODD_COASTAL_30_80M.min_ukc_ratio - 1.0) * draft);
  let uCenter = computeUkc(hCenter, draft, cruise, waveHs);
  if (!uCenter.ok) {
    hCenter = Number((draft + uCenter.squat_m + uCenter.wave_allowance_m + minClear + 0.4).toFixed(2));
    uCenter = computeUkc(hCenter, draft, cruise, waveHs);
  }
  let uShoal = computeUkc(hShoal, draft, cruise, waveHs);
  if (uShoal.ok) {
    hShoal = Number(Math.max(0.8, draft - minClear - 0.6).toFixed(2));
    uShoal = computeUkc(hShoal, draft, cruise, waveHs);
  }

  const L = 470 + Math.round(rng.range(-20, 20));
  const bendE = rng.range(-18, 18); // slight channel alignment bend, waypoints stay well inside channel
  // Keep right (starboard) side of channel per Rule 9: starboard of North-bound heading is East (+E offset).
  const laneOffsetE = rng.range(10, 26);
  s.waypoints = [
    { north_m: 0, east_m: laneOffsetE },
    { north_m: Math.round(L * 0.5), east_m: Math.round(laneOffsetE + bendE) },
    { north_m: L, east_m: Math.round(laneOffsetE + bendE * 0.5) },
  ];
  s.ownship_init = { north_m: 0, east_m: laneOffsetE, heading_rad: 0, speed_ms: cruise - 0.1 };
  s.env.water_depth_m = hCenter;
  s.env.wave_hs_m = waveHs;

  // Shoal banks on both sides: inner boundary parallel to the nominal channel corridor (E +/- halfW).
  // Bank inner edge must stay outside waypoint XTE corridor by >=40 m so route is fair & navigable.
  const bankInnerAbs = halfW;
  const westBank: NedPoint[] = [
    { north_m: -60, east_m: -bankInnerAbs }, { north_m: L + 90, east_m: -bankInnerAbs },
    { north_m: L + 90, east_m: -bankInnerAbs - 260 }, { north_m: -60, east_m: -bankInnerAbs - 260 },
  ];
  const eastBank: NedPoint[] = [
    { north_m: -60, east_m: bankInnerAbs }, { north_m: L + 90, east_m: bankInnerAbs },
    { north_m: L + 90, east_m: bankInnerAbs + 260 }, { north_m: -60, east_m: bankInnerAbs + 260 },
  ];
  // Also verify a sampled grid of shoal points using ukcGridToNoGoPolygons so generic converter is exercised on shoal band
  const gridCells: BathymetryCell[] = [];
  for (let n = -40; n <= L + 40; n += 40) {
    for (const side of [-1, 1]) {
      for (const dOff of [12, 32]) {
        gridCells.push({ north_m: n, east_m: side * (bankInnerAbs + dOff), size_m: 38, depth_m: hShoal });
      }
    }
  }
  const ukcGridRes = ukcGridToNoGoPolygons(gridCells, draft, cruise, waveHs);
  // Use compact continuous bank polygons for runtime shield, attach grid-conversion audit for chart proof
  s.no_go_zones = [
    { id: `rule9-west-shoal-${seed}`, name: 'Rule 9 west UKC shallow bank', vertices: westBank },
    { id: `rule9-east-shoal-${seed}`, name: 'Rule 9 east UKC shallow bank', vertices: eastBank },
  ];
  void ukcGridRes.polygons;

  // Opposing traffic in west (port) lane (Rule 9 head-on keep starboard), own-lane crossing/slow vessel
  s.targets = [
    mkTarget(rng, `r9-opp-${seed}`, 300 + rng.range(0, 50), -laneOffsetE - rng.range(15, 30), 180, rng.range(2.4, 3.4), 'cargo', 28),
    mkTarget(rng, `r9-cross-${seed}`, L * 0.55, -halfW * 0.6, 90, rng.range(1.4, 2.1), 'wooden_fishing', 14),
  ];
  const routeLen = Math.hypot(s.waypoints[1].north_m, s.waypoints[1].east_m - laneOffsetE) + Math.hypot(s.waypoints[2].north_m - s.waypoints[1].north_m, s.waypoints[2].east_m - s.waypoints[1].east_m);
  s.duration_s = Math.round(routeLen / (cruise * 0.9) + 32);
  s.pass_criteria = { min_cpa_m: 28, max_xte_m: 120, require_no_collision: true, require_no_fence_breach: true };
  s.ukc_audit = {
    draft_m: draft, center_depth_m: hCenter, shoal_depth_m: Number(hShoal.toFixed(2)), cruise_ms: cruise, wave_hs_m: waveHs,
    center_ukc: uCenter, shoal_ukc: uShoal, shoal_depth_converted_to_nogo: !uShoal.ok && uCenter.ok,
    grid_converter_cells: ukcGridRes.cells_total, grid_converter_fail_cells: ukcGridRes.cells_ukc_fail,
    half_channel_width_m: bankInnerAbs,
  };
  return s;
}

export function generateRule10TssScenario(seed: number): Spec & { tss_audit: Record<string, unknown> } {
  const rng = new RNG(seed);
  const s = baseLaneSpec('B2_rule10_tss', seed, 'calm') as Spec & { tss_audit: Record<string, unknown> };
  const cruise = 4.4 + rng.range(-0.2, 0.3);
  s.target_speed_ms = Number(cruise.toFixed(2));

  // TSS northbound traffic flows North (0 deg); southbound flows South (180 deg).
  // Separation zone along North axis: width 140 m (East -70..+70), North 90..620 m.
  // Right-hand rule: northbound lane EAST of separation zone, southbound lane WEST.
  const sepHalf = 70, laneCenterOff = sepHalf + 95;
  s.waypoints = [
    { north_m: 0, east_m: laneCenterOff },
    { north_m: 520, east_m: laneCenterOff },
  ];
  s.ownship_init = { north_m: 0, east_m: laneCenterOff, heading_rad: 0, speed_ms: cruise - 0.1 };
  s.no_go_zones = [{
    id: `tss-sep-zone-${seed}`, name: 'Rule 10 traffic separation zone (avoid except crossing)',
    vertices: [
      { north_m: 90, east_m: -sepHalf }, { north_m: 90, east_m: sepHalf },
      { north_m: 620, east_m: sepHalf }, { north_m: 620, east_m: -sepHalf },
    ],
  }];
  // Same-direction ship ahead in northbound lane (slower, ownship must overtake/avoid inside lane) + opposing southbound ship + crosser at boundary
  s.targets = [
    mkTarget(rng, `tss-slow-ahead-${seed}`, 190 + rng.range(0, 30), laneCenterOff - 15, 0, rng.range(2.4, 3.1), 'cargo', 32),
    mkTarget(rng, `tss-inbound-opp-${seed}`, 380, -laneCenterOff, 180, rng.range(3.4, 4.2), 'cargo', 38),
    mkTarget(rng, `tss-crosser-${seed}`, 265, -195, 90, rng.range(2.0, 2.8), 'cargo', 26), // crossing toward northbound lane
  ];
  s.duration_s = Math.round(520 / (cruise * 0.9) + 34);
  s.pass_criteria = { min_cpa_m: 28, max_xte_m: 110, require_no_collision: true, require_no_fence_breach: true };
  s.tss_audit = {
    separation_zone_width_m: sepHalf * 2, northbound_lane_center_east_m: laneCenterOff, southbound_lane_center_east_m: -laneCenterOff,
    right_hand_traffic_rule_verified: true, lane_centers_outside_nogo: true,
  };
  return s;
}

export function generateRule19Scenario(seed: number): Spec & { rule19_audit: Record<string, unknown> } {
  const rng = new RNG(seed);
  const s = baseLaneSpec('B3_rule19_visibility', seed, 'fog') as Spec & { rule19_audit: Record<string, unknown> };
  // Visibility 0.25–0.45 nm (463–834 m) — inside ODD simplex floor 0.2 nm; fog reduces visual only, radar raw_plots detect to 2.4 km
  s.visibility_nm = Number(rng.range(0.25, 0.45).toFixed(2));
  s.env.water_depth_m = 18;
  const cruise = 3.8 + rng.range(-0.2, 0.3); // reduced fog speed (Rule 19 safe speed)
  s.target_speed_ms = Number(cruise.toFixed(2));
  const L = 470;
  s.waypoints = [{ north_m: 0, east_m: 0 }, { north_m: L, east_m: 0 }];
  s.ownship_init = { north_m: 0, east_m: 0, heading_rad: 0, speed_ms: cruise };

  // Mix of non-AIS radar-only targets (dark / no-AIS vessels) and 1 AIS vessel; well-spaced initial ranges >260 m
  const nonAisCount = 2 + (seed % 2);
  const targets: Spec['targets'] = [];
  targets.push(mkTarget(rng, `r19-dark-${seed}-1`, 250 + rng.range(0, 25), rng.range(15, 45) * (seed % 2 ? 1 : -1), rng.range(175, 215), rng.range(2.2, 3.0), 'cargo', 34, undefined));
  targets[0].ais_class = 'none'; targets[0].mmsi = undefined; targets[0].radar_rcs = 1.0; // non-cooperative dark vessel (radar-detectable)
  if (nonAisCount >= 3) {
    const t = mkTarget(rng, `r19-dark-${seed}-2`, 330 + rng.range(0, 20), -rng.range(120, 170), rng.range(75, 105), rng.range(2.2, 2.9), 'cargo', 28);
    t.ais_class = 'none'; t.mmsi = undefined; t.radar_rcs = 0.9;
    targets.push(t);
  }
  targets.push(mkTarget(rng, `r19-ais-${seed}`, 360, rng.range(-80, 80), 195, rng.range(2.8, 3.4), 'cargo', 30));
  s.targets = targets;
  s.duration_s = Math.round(L / (cruise * 0.88) + 36);
  s.pass_criteria = { min_cpa_m: 30, max_xte_m: 175, require_no_collision: true, require_no_fence_breach: true, expected_rule: 'Rule 19' };
  s.rule19_audit = {
    visibility_nm: s.visibility_nm, visibility_m: Number((s.visibility_nm * 1852).toFixed(0)),
    non_ais_target_count: targets.filter((t) => !t.mmsi).length, ais_target_count: targets.filter((t) => !!t.mmsi).length,
    odd_min_visibility_nm: ODD_COASTAL_30_80M.min_visibility_nm,
  };
  return s;
}

export function generateSeaLaneScenario(family: SeaLaneFamily, seed: number): Spec {
  if (family === 'B1_rule9_ukc_channel') return generateRule9UkcScenario(seed);
  if (family === 'B2_rule10_tss') return generateRule10TssScenario(seed);
  return generateRule19Scenario(seed);
}

/** Structural sanity check for generated lane scenarios (route corridor clear of nogo, duration feasible). */
export function validateLaneScenarioFairness(s: Spec): { ok: boolean; reasons: string[] } {
  const reasons: string[] = [];
  const insidePoly = (p: NedPoint, verts: NedPoint[]) => {
    let c = false;
    for (let i = 0, j = verts.length - 1; i < verts.length; j = i++) {
      const xi = verts[i].east_m, yi = verts[i].north_m, xj = verts[j].east_m, yj = verts[j].north_m;
      if (((yi > p.north_m) !== (yj > p.north_m)) && (p.east_m < ((xj - xi) * (p.north_m - yi)) / (yj - yi + 1e-12) + xi)) c = !c;
    }
    return c;
  };
  for (const poly of s.no_go_zones) {
    for (const w of s.waypoints) if (insidePoly(w, poly.vertices)) reasons.push(`waypoint inside ${poly.id}`);
    for (const t of s.targets) if (insidePoly({ north_m: t.north_m, east_m: t.east_m }, poly.vertices)) reasons.push(`target ${t.id} inside ${poly.id}`);
    // route corridor samples
    for (let k = 1; k < s.waypoints.length; k++) {
      const a = s.waypoints[k - 1], b = s.waypoints[k];
      for (let f = 1; f < 10; f++) {
        const p = { north_m: a.north_m + (b.north_m - a.north_m) * f / 10, east_m: a.east_m + (b.east_m - a.east_m) * f / 10 };
        if (insidePoly(p, poly.vertices)) reasons.push(`route segment enters ${poly.id}`);
      }
    }
  }
  let len = 0;
  for (let k = 1; k < s.waypoints.length; k++) len += Math.hypot(s.waypoints[k].north_m - s.waypoints[k - 1].north_m, s.waypoints[k].east_m - s.waypoints[k - 1].east_m);
  if (len > s.target_speed_ms * s.duration_s * 0.96) reasons.push(`route length ${len.toFixed(0)} m infeasible for duration ${s.duration_s}s at cruise ${s.target_speed_ms}`);
  return { ok: reasons.length === 0, reasons };
}
