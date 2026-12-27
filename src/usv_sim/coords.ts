/**
 * Coordinate conversions, angle utilities, and CPA/TCPA geometry.
 *
 * Anti-pitfall rule (from CLAUDE.md):
 * ALL heading -> (North, East) trig calls live here.
 * Business modules must NOT scatter Math.cos(heading) / Math.sin(heading).
 */

import type { ColregsEncounter, CpaResult, NedPoint, Wgs84Coord } from './types.ts';

export const DEG2RAD = Math.PI / 180;
export const RAD2DEG = 180 / Math.PI;
export const MS2KN = 1.94384449244;
export const KN2MS = 1 / MS2KN;
export const M2NM = 1 / 1852;
export const EARTH_RADIUS_M = 6378137.0;
export const EARTH_FLAT_E2 = 0.0066943799901413165;

/** Wrap angle to [0, 2*PI) */
export function angleWrapRad(rad: number): number {
  const twoPi = 2 * Math.PI;
  const r = rad % twoPi;
  return r < 0 ? r + twoPi : r;
}

/** Wrap angle to [0, 360) */
export function angleWrapDeg(deg: number): number {
  const d = deg % 360;
  return d < 0 ? d + 360 : d;
}

/** Signed shortest angle difference (target - current) in (-PI, PI] */
export function angleDiffRad(target: number, current: number): number {
  let diff = (target - current) % (2 * Math.PI);
  if (diff > Math.PI) diff -= 2 * Math.PI;
  if (diff <= -Math.PI) diff += 2 * Math.PI;
  return diff;
}

/** Signed shortest angle difference in degrees (-180, 180] */
export function angleDiffDeg(targetDeg: number, currentDeg: number): number {
  return angleDiffRad(targetDeg * DEG2RAD, currentDeg * DEG2RAD) * RAD2DEG;
}

/**
 * Single authoritative conversion from maritime Heading (0=North, CW+)
 * to NED unit vector (north, east).
 */
export function headingToNedUnit(heading_rad: number): NedPoint {
  return {
    north_m: Math.cos(heading_rad),
    east_m: Math.sin(heading_rad),
  };
}

/**
 * Convert NED velocity/displacement vector (north, east) to maritime Heading [0, 2*PI).
 */
export function nedVectorToHeading(north: number, east: number): number {
  return angleWrapRad(Math.atan2(east, north));
}

/**
 * Convert WGS-84 (lat, lon, alt) to local NED relative to origin.
 * Uses WGS-84 meridian and prime vertical radii of curvature (sub-millimeter accuracy within tens of km).
 */
export function wgs84ToNed(coord: Wgs84Coord, origin: Wgs84Coord): { north_m: number; east_m: number; down_m: number } {
  const lat0 = origin.lat_deg * DEG2RAD;
  const sinLat = Math.sin(lat0);
  const denom = Math.sqrt(1 - EARTH_FLAT_E2 * sinLat * sinLat);
  const rn = EARTH_RADIUS_M / denom;
  const rm = (EARTH_RADIUS_M * (1 - EARTH_FLAT_E2)) / (denom * denom * denom);

  const dLat = (coord.lat_deg - origin.lat_deg) * DEG2RAD;
  const dLon = (coord.lon_deg - origin.lon_deg) * DEG2RAD;

  return {
    north_m: dLat * rm,
    east_m: dLon * rn * Math.cos(lat0),
    down_m: origin.alt_m - coord.alt_m,
  };
}

/**
 * Convert local NED back to WGS-84 relative to origin.
 */
export function nedToWgs84(
  ned: { north_m: number; east_m: number; down_m?: number },
  origin: Wgs84Coord
): Wgs84Coord {
  const lat0 = origin.lat_deg * DEG2RAD;
  const sinLat = Math.sin(lat0);
  const denom = Math.sqrt(1 - EARTH_FLAT_E2 * sinLat * sinLat);
  const rn = EARTH_RADIUS_M / denom;
  const rm = (EARTH_RADIUS_M * (1 - EARTH_FLAT_E2)) / (denom * denom * denom);

  return {
    lat_deg: origin.lat_deg + (ned.north_m / rm) * RAD2DEG,
    lon_deg: origin.lon_deg + (ned.east_m / (rn * Math.cos(lat0))) * RAD2DEG,
    alt_m: origin.alt_m - (ned.down_m ?? 0),
  };
}

/** Distance between two NED points [m] */
export function nedDistance(a: NedPoint, b: NedPoint): number {
  const dn = b.north_m - a.north_m;
  const de = b.east_m - a.east_m;
  return Math.hypot(dn, de);
}

/** Compute signed cross-track error from point P to directed segment A -> B [m] (positive = right of track) */
export function crossTrackError(p: NedPoint, a: NedPoint, b: NedPoint): number {
  const abN = b.north_m - a.north_m;
  const abE = b.east_m - a.east_m;
  const len = Math.hypot(abN, abE);
  if (len < 1e-6) return nedDistance(p, a);
  const apN = p.north_m - a.north_m;
  const apE = p.east_m - a.east_m;
  // In NED (N=up, E=right), right-hand normal of (abN, abE) is (-abE, abN)
  return (-abE * apN + abN * apE) / len;
}

/** Ray-casting point-in-polygon test in NED plane */
export function pointInPolygon(p: NedPoint, vertices: NedPoint[]): boolean {
  if (vertices.length < 3) return false;
  let inside = false;
  for (let i = 0, j = vertices.length - 1; i < vertices.length; j = i++) {
    const xi = vertices[i].east_m;
    const yi = vertices[i].north_m;
    const xj = vertices[j].east_m;
    const yj = vertices[j].north_m;
    const intersect =
      yi > p.north_m !== yj > p.north_m &&
      p.east_m < ((xj - xi) * (p.north_m - yi)) / (yj - yi + 1e-12) + xi;
    if (intersect) inside = !inside;
  }
  return inside;
}

/** Minimum distance from point P to polygon boundary (0 if inside) */
export function distanceToPolygon(p: NedPoint, vertices: NedPoint[]): number {
  if (pointInPolygon(p, vertices)) return 0;
  let minD = Infinity;
  for (let i = 0; i < vertices.length; i++) {
    const a = vertices[i];
    const b = vertices[(i + 1) % vertices.length];
    const d = distanceToSegment(p, a, b);
    if (d < minD) minD = d;
  }
  return minD;
}

export function distanceToSegment(p: NedPoint, a: NedPoint, b: NedPoint): number {
  const abN = b.north_m - a.north_m;
  const abE = b.east_m - a.east_m;
  const lenSq = abN * abN + abE * abE;
  if (lenSq < 1e-9) return nedDistance(p, a);
  const t = Math.max(
    0,
    Math.min(1, ((p.north_m - a.north_m) * abN + (p.east_m - a.east_m) * abE) / lenSq)
  );
  const projN = a.north_m + t * abN;
  const projE = a.east_m + t * abE;
  return Math.hypot(p.north_m - projN, p.east_m - projE);
}

/** Classify COLREGs encounter geometry between ownship and a moving target */
export function classifyColregsEncounter(
  relBearingDeg: number,
  targetAspectDeg: number,
  ownSpeedMs: number,
  targetSpeedMs: number,
  targetEngagedFishing = false
): { encounter: ColregsEncounter; rule_label: string } {
  if (targetSpeedMs < 0.2) {
    return { encounter: 'obstacle', rule_label: 'Rule 8 · 障碍/锚泊避让' };
  }

  // Normalize to (-180, 180]
  const rb = ((relBearingDeg + 180) % 360 + 360) % 360 - 180;
  const aspect = ((targetAspectDeg + 180) % 360 + 360) % 360 - 180;

  // COLREGs Rule 18(a)(iii): power-driven vessel must keep out of the way of a vessel engaged in fishing
  // (takes precedence over crossing stand-on / head-on symmetry, except when overtaken from astern)
  if (targetEngagedFishing) {
    if (Math.abs(rb) > 112.5 && targetSpeedMs > ownSpeedMs * 0.9) {
      return { encounter: 'overtaken', rule_label: 'Rule 13/17 · 被追越直航' };
    }
    return { encounter: 'fishing_give_way', rule_label: 'Rule 18(a) · 让路作业渔船' };
  }

  // Rule 14 Head-on: target nearly ahead (|rb| <= 18°) and looking nearly straight at us (|aspect| <= 20°)
  if (Math.abs(rb) <= 18 && Math.abs(aspect) <= 22) {
    return { encounter: 'head_on', rule_label: 'Rule 14 · 对遇各自右转' };
  }

  // Rule 13 Overtaking: we are approaching from >22.5° abaft target's beam (|aspect| > 112.5°) and faster
  if (Math.abs(aspect) > 112.5 && ownSpeedMs > targetSpeedMs * 0.9) {
    return { encounter: 'overtaking', rule_label: 'Rule 13 · 追越让路' };
  }

  // Overtaken: target is abaft our beam (|rb| > 112.5°) and faster
  if (Math.abs(rb) > 112.5 && targetSpeedMs > ownSpeedMs * 0.9) {
    return { encounter: 'overtaken', rule_label: 'Rule 13/17 · 被追越直航' };
  }

  // Rule 15 Crossing: target on our starboard bow (0° < rb <= 112.5°) => Give-way
  if (rb > 0 && rb <= 112.5) {
    return { encounter: 'crossing_give_way', rule_label: 'Rule 15/16 · 交叉让路船' };
  }

  // Target on our port bow (-112.5° <= rb < 0°) => Stand-on
  if (rb < 0 && rb >= -112.5) {
    return { encounter: 'crossing_stand_on', rule_label: 'Rule 17 · 交叉直航船' };
  }

  return { encounter: 'none', rule_label: 'Rule 8 · 保持瞭望' };
}

/**
 * Exact analytical CPA and TCPA calculation in NED plane.
 * Formula:
 *   r = P_t - P_o
 *   v = V_t - V_o
 *   TCPA = -(r · v) / (v · v)   (clamped to >= 0 if diverging -> current range)
 *   CPA  = || r + v * TCPA ||
 */
export function computeCpaTcpa(
  ownPos: NedPoint,
  ownHeadingRad: number,
  ownSogMs: number,
  ownCogRad: number,
  targetId: string,
  targetName: string,
  targetPos: NedPoint,
  targetHeadingRad: number,
  targetSpeedMs: number,
  warnDistM = 120,
  dangerDistM = 55,
  targetEngagedFishing = false
): CpaResult {
  const dn = targetPos.north_m - ownPos.north_m;
  const de = targetPos.east_m - ownPos.east_m;
  const range_m = Math.hypot(dn, de);
  const bearing_rad = nedVectorToHeading(dn, de);
  const rel_bearing_rad = angleDiffRad(bearing_rad, ownHeadingRad);

  // Target aspect: bearing of ownship from target's bow
  const ownFromTargetBearing = nedVectorToHeading(-dn, -de);
  const targetAspectDeg = angleDiffRad(ownFromTargetBearing, targetHeadingRad) * RAD2DEG;

  const ownUnit = headingToNedUnit(ownCogRad);
  const tgtUnit = headingToNedUnit(targetHeadingRad);
  const vRelN = tgtUnit.north_m * targetSpeedMs - ownUnit.north_m * ownSogMs;
  const vRelE = tgtUnit.east_m * targetSpeedMs - ownUnit.east_m * ownSogMs;

  const vSq = vRelN * vRelN + vRelE * vRelE;
  let tcpa_s = 0;
  let cpa_m = range_m;

  if (vSq > 1e-6) {
    tcpa_s = -(dn * vRelN + de * vRelE) / vSq;
    if (tcpa_s >= 0) {
      cpa_m = Math.hypot(dn + vRelN * tcpa_s, de + vRelE * tcpa_s);
    } else {
      cpa_m = range_m;
    }
  }

  const { encounter, rule_label } = classifyColregsEncounter(
    rel_bearing_rad * RAD2DEG,
    targetAspectDeg,
    ownSogMs,
    targetSpeedMs,
    targetEngagedFishing
  );

  let risk_level: CpaResult['risk_level'] = 'safe';
  if (tcpa_s >= 0 && tcpa_s < 180) {
    if (cpa_m <= dangerDistM || range_m <= dangerDistM) {
      risk_level = 'danger';
    } else if (cpa_m <= warnDistM || range_m <= warnDistM) {
      risk_level = 'caution';
    }
  } else if (range_m <= dangerDistM) {
    risk_level = 'danger';
  }

  return {
    target_id: targetId,
    target_name: targetName,
    range_m,
    bearing_rad,
    rel_bearing_rad,
    cpa_m,
    tcpa_s,
    encounter,
    rule_label,
    risk_level,
  };
}
