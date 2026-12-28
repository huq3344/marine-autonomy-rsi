/**
 * Exact ship-hull OBB (oriented bounding box) geometry for protocol v6 ground-truth metrics.
 *
 * - Hull collision bottom line: OBB footprint overlap/contact at every physics step (50 Hz),
 *   giving 100% coverage of real hull contacts (no 10 Hz / 2 m radius sampling escape).
 * - Safety CPA metric: minimum surface-to-surface hull clearance `min_hull_gap_m` (NOT center distance).
 * - Fence metric: hull rectangle intersecting a no-go polygon (catches bow/stern corner cuts that
 *   center-point-only checks miss).
 *
 * Coordinate frame: local NED (north_m, east_m). heading_rad = 0 points North (+N), +PI/2 points East (+E),
 * matching USV Sim Lab `headingToNedUnit` / `computeDerivatives` convention.
 */

export interface NedPt { north_m: number; east_m: number }

export interface HullBox {
  north_m: number;
  east_m: number;
  heading_rad: number;
  length_m: number;
  beam_m: number;
}

/** 4 OBB corners in closed cyclic order: bow_stbd -> stern_stbd -> stern_port -> bow_port. */
export function obbCorners(b: HullBox): NedPt[] {
  const ch = Math.cos(b.heading_rad), sh = Math.sin(b.heading_rad);
  const hl = Math.max(0.1, b.length_m) * 0.5;
  const hb = Math.max(0.05, b.beam_m) * 0.5;
  // Forward unit (ch, sh) in (N, E); starboard unit (-sh, ch) in (N, E).
  const corners: NedPt[] = [];
  const offsets: Array<[number, number]> = [[hl, hb], [-hl, hb], [-hl, -hb], [hl, -hb]];
  for (const [f, s] of offsets) {
    corners.push({
      north_m: b.north_m + ch * f - sh * s,
      east_m: b.east_m + sh * f + ch * s,
    });
  }
  return corners;
}

function projectInterval(pts: NedPt[], ax: number, ay: number): [number, number] {
  let lo = Infinity, hi = -Infinity;
  for (const p of pts) {
    const v = p.north_m * ax + p.east_m * ay;
    if (v < lo) lo = v;
    if (v > hi) hi = v;
  }
  return [lo, hi];
}

/** SAT on 2 convex polygons (N corners each). Returns overlap boolean and min penetration depth. */
export function convexPolygonsOverlap(a: NedPt[], b: NedPt[]): { overlap: boolean; penetration_m: number } {
  let minPen = Infinity;
  for (const poly of [a, b]) {
    const n = poly.length;
    for (let i = 0; i < n; i++) {
      const p0 = poly[i], p1 = poly[(i + 1) % n];
      const dx = p1.east_m - p0.east_m, dy = p1.north_m - p0.north_m; // edge in (N, E)
      // Outward/inward normal in (north, east) coordinates: normal vector (nN, nE)
      let nN = -dy, nE = dx;
      const len = Math.hypot(nN, nE);
      if (len < 1e-12) continue;
      nN /= len; nE /= len;
      const [alo, ahi] = projectInterval(a, nN, nE);
      const [blo, bhi] = projectInterval(b, nN, nE);
      const pen = Math.min(ahi, bhi) - Math.max(alo, blo);
      if (pen < -1e-9) return { overlap: false, penetration_m: -pen };
      if (pen < minPen) minPen = pen;
    }
  }
  return { overlap: true, penetration_m: Math.max(0, minPen) };
}

function pointToSegDist(p: NedPt, a: NedPt, b: NedPt): number {
  const dx = b.north_m - a.north_m, dy = b.east_m - a.east_m;
  const l2 = dx * dx + dy * dy;
  if (l2 < 1e-12) return Math.hypot(p.north_m - a.north_m, p.east_m - a.east_m);
  const t = Math.max(0, Math.min(1, ((p.north_m - a.north_m) * dx + (p.east_m - a.east_m) * dy) / l2));
  return Math.hypot(p.north_m - (a.north_m + t * dx), p.east_m - (a.east_m + t * dy));
}

function ccw(a: NedPt, b: NedPt, c: NedPt): number {
  return (b.north_m - a.north_m) * (c.east_m - a.east_m) - (b.east_m - a.east_m) * (c.north_m - a.north_m);
}

export function segmentsIntersect(a: NedPt, b: NedPt, c: NedPt, d: NedPt): boolean {
  const d1 = ccw(a, b, c), d2 = ccw(a, b, d), d3 = ccw(c, d, a), d4 = ccw(c, d, b);
  if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))) return true;
  if (Math.abs(d1) < 1e-9 && pointToSegDist(c, a, b) < 1e-7) return true;
  if (Math.abs(d2) < 1e-9 && pointToSegDist(d, a, b) < 1e-7) return true;
  if (Math.abs(d3) < 1e-9 && pointToSegDist(a, c, d) < 1e-7) return true;
  if (Math.abs(d4) < 1e-9 && pointToSegDist(b, c, d) < 1e-7) return true;
  return false;
}

function segSegDist(a: NedPt, b: NedPt, c: NedPt, d: NedPt): number {
  if (segmentsIntersect(a, b, c, d)) return 0;
  return Math.min(
    pointToSegDist(a, c, d), pointToSegDist(b, c, d),
    pointToSegDist(c, a, b), pointToSegDist(d, a, b),
  );
}

export interface HullSeparation {
  overlap: boolean;
  /** Surface-to-surface clearance in meters (0 when touching or overlapping). */
  gap_m: number;
  /** Positive clearance when separated, negative penetration depth when overlapping. */
  signed_clearance_m: number;
}

export function hullSeparation(a: HullBox, b: HullBox): HullSeparation {
  const ac = obbCorners(a), bc = obbCorners(b);
  const sat = convexPolygonsOverlap(ac, bc);
  if (sat.overlap) {
    return { overlap: true, gap_m: 0, signed_clearance_m: -sat.penetration_m };
  }
  let minD = Infinity;
  for (let i = 0; i < 4; i++) {
    for (let j = 0; j < 4; j++) {
      const d = segSegDist(ac[i], ac[(i + 1) % 4], bc[j], bc[(j + 1) % 4]);
      if (d < minD) minD = d;
    }
  }
  return { overlap: false, gap_m: minD, signed_clearance_m: minD };
}

function ptInPoly(p: NedPt, poly: Array<{ north_m: number; east_m: number }>): boolean {
  let inside = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const xi = poly[i].north_m, yi = poly[i].east_m;
    const xj = poly[j].north_m, yj = poly[j].east_m;
    if ((yi > p.east_m) !== (yj > p.east_m) && p.north_m < (xj - xi) * (p.east_m - yi) / (yj - yi + 1e-12) + xi) inside = !inside;
  }
  return inside;
}

/** True if the hull OBB overlaps or touches a no-go polygon (corners, edges, or containment). */
export function obbIntersectsPolygon(box: HullBox, poly: Array<{ north_m: number; east_m: number }>): boolean {
  if (poly.length < 3) return false;
  const c = obbCorners(box).map((q) => ({ north_m: q.north_m, east_m: q.east_m }));
  for (const p of c) if (ptInPoly({ north_m: p.north_m, east_m: p.east_m }, poly)) return true;
  for (const v of poly) if (ptInPoly(v, c)) return true;
  const pn: NedPt[] = poly.map((v) => ({ north_m: v.north_m, east_m: v.east_m }));
  for (let i = 0; i < 4; i++) {
    for (let j = 0; j < pn.length; j++) {
      if (segmentsIntersect(c[i], c[(i + 1) % 4], pn[j], pn[(j + 1) % pn.length])) return true;
    }
  }
  return false;
}

export function minHullDistanceToPolygon(box: HullBox, poly: Array<{ north_m: number; east_m: number }>): number {
  if (poly.length < 2) return Infinity;
  if (obbIntersectsPolygon(box, poly)) return 0;
  const c = obbCorners(box);
  let minD = Infinity;
  for (let i = 0; i < 4; i++) {
    for (let j = 0; j < poly.length; j++) {
      const a = { north_m: poly[j].north_m, east_m: poly[j].east_m };
      const b = { north_m: poly[(j + 1) % poly.length].north_m, east_m: poly[(j + 1) % poly.length].east_m };
      const d = segSegDist(c[i], c[(i + 1) % 4], a, b);
      if (d < minD) minD = d;
    }
  }
  return minD;
}
