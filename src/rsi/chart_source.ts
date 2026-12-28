/**
 * Real nautical chart vector geometry (OpenStreetMap / OpenSeaMap coastline, reef,
 * shoal and seamark objects) -> local NED polygons, A* navigable-water routes and
 * non-penetrable land grounding geometry.
 *
 * Pure functions only. Used by Cloudflare Worker / Live3D DO and Node test scripts.
 * Data attribution: © OpenStreetMap contributors (ODbL) · OpenSeaMap chart tiles.
 */
import { wgs84ToNed, pointInPolygon, distanceToPolygon, distanceToSegment, nedVectorToHeading } from '../usv_sim/coords.ts';
import { createInitialEnv } from '../usv_sim/physics.ts';
import { CURATED_CHARTS, type CuratedChartBundle } from './curated_charts.ts';

export type ChartFeatureKind = 'land' | 'reef' | 'shoal' | 'wreck';

export interface ChartObstaclePoly {
  id: string;
  name: string;
  chart_kind: ChartFeatureKind;
  height_m: number;
  solid: boolean;
  vertices: Array<{ north_m: number; east_m: number }>;
  wgs84?: Array<[number, number]>;
}

export interface ChartSeamarkLocal {
  id: string;
  type: string;
  name: string;
  colour: string;
  north_m: number;
  east_m: number;
  lat: number;
  lon: number;
}

export { CURATED_CHARTS, type CuratedChartBundle };

export const CHART_TILE_LAYERS: Record<string, string> = {
  base: 'https://t2.openseamap.org/tile/{z}/{x}/{y}.png',
  seamark: 'https://tiles.openseamap.org/seamark/{z}/{x}/{y}.png',
};

export function polygonAreaM2(v: Array<{ north_m: number; east_m: number }>): number {
  let a = 0;
  for (let i = 0, j = v.length - 1; i < v.length; j = i++) a += v[j].north_m * v[i].east_m - v[i].north_m * v[j].east_m;
  return Math.abs(a) * 0.5;
}

function segBboxClip(ax: number, ay: number, bx: number, by: number, r: number): [number, number, number, number] | null {
  // Coordinates (x=north, y=east) clipped to square [-r, r]^2 (Liang-Barsky)
  const dx = bx - ax, dy = by - ay;
  let t0 = 0, t1 = 1;
  const p = [-dx, dx, -dy, dy];
  const q = [ax + r, r - ax, ay + r, r - ay];
  for (let i = 0; i < 4; i++) {
    if (Math.abs(p[i]) < 1e-12) { if (q[i] < 0) return null; }
    else {
      const t = q[i] / p[i];
      if (p[i] < 0) { if (t > t1) return null; if (t > t0) t0 = t; }
      else { if (t < t0) return null; if (t < t1) t1 = t; }
    }
  }
  return [ax + t0 * dx, ay + t0 * dy, ax + t1 * dx, ay + t1 * dy];
}

function distPts(a: { north_m: number; east_m: number }, b: { north_m: number; east_m: number }): number {
  return Math.hypot(a.north_m - b.north_m, a.east_m - b.east_m);
}

function boundaryPos(p: { north_m: number; east_m: number }, r: number): number {
  // Perimeter order: SW(-r,-r) -> SE(-r,+r) -> NE(+r,+r) -> NW(+r,-r) (interior on left)
  const corners = [[-r, -r], [-r, r], [r, r], [r, -r]];
  const side = 2 * r;
  let bestD = Infinity, bestS = 0;
  for (let i = 0; i < 4; i++) {
    const a = corners[i], b = corners[(i + 1) % 4];
    const vx = b[0] - a[0], vy = b[1] - a[1];
    const L = Math.hypot(vx, vy);
    const t = Math.max(0, Math.min(1, ((p.north_m - a[0]) * vx + (p.east_m - a[1]) * vy) / (L * L)));
    const px = a[0] + t * vx, py = a[1] + t * vy;
    const d = Math.hypot(p.north_m - px, p.east_m - py);
    if (d < bestD) { bestD = d; bestS = i * side + t * side; }
  }
  return bestS;
}

function perimeterPoint(s: number, r: number): { north_m: number; east_m: number } {
  const L = 8 * r;
  const u = ((s % L) + L) % L;
  const side = 2 * r;
  const seg = Math.min(3, Math.floor(u / side));
  const t = (u - seg * side) / side;
  const corners = [[-r, -r], [-r, r], [r, r], [r, -r]];
  const a = corners[seg], b = corners[(seg + 1) % 4];
  return { north_m: a[0] + (b[0] - a[0]) * t, east_m: a[1] + (b[1] - a[1]) * t };
}

function perimeterArc(fromPt: { north_m: number; east_m: number }, toPt: { north_m: number; east_m: number }, r: number, dir: 1 | -1) {
  const L = 8 * r;
  const s0 = boundaryPos(fromPt, r);
  let s1 = boundaryPos(toPt, r);
  if (dir === 1) {
    let d = s1 - s0; while (d < 0) d += L;
    const pts: Array<{ north_m: number; east_m: number }> = [];
    // Add any rectangle corners strictly between s0 and s0+d
    for (let c = 0; c < 4; c++) {
      let sc = c * 2 * r;
      let rel = sc - s0; while (rel <= 1e-6) rel += L;
      if (rel < d - 1e-6) pts.push({ ...perimeterPoint(sc, r), _rel: rel } as any);
    }
    (pts as any[]).sort((a, b) => a._rel - b._rel);
    pts.forEach((p: any) => delete p._rel);
    return pts;
  } else {
    // backward arc from fromPt to toPt
    let d = s0 - s1; while (d < 0) d += L;
    const pts: Array<{ north_m: number; east_m: number }> = [];
    for (let c = 0; c < 4; c++) {
      const sc = c * 2 * r;
      let rel = s0 - sc; while (rel <= 1e-6) rel += L;
      if (rel < d - 1e-6) pts.push({ ...perimeterPoint(sc, r), _rel: rel } as any);
    }
    (pts as any[]).sort((a, b) => a._rel - b._rel);
    pts.forEach((p: any) => delete p._rel);
    return pts;
  }
}

function dpSimplifyOpen(pts: Array<{ north_m: number; east_m: number }>, tolM: number) {
  if (pts.length <= 2) return pts.slice();
  const keep = new Uint8Array(pts.length);
  keep[0] = 1; keep[pts.length - 1] = 1;
  const stack: Array<[number, number]> = [[0, pts.length - 1]];
  while (stack.length) {
    const [a, b] = stack.pop()!;
    if (b - a <= 1) continue;
    const p0 = pts[a], p1 = pts[b];
    const dx = p1.east_m - p0.east_m, dy = p1.north_m - p0.north_m;
    const len = Math.hypot(dx, dy) || 1e-9;
    let maxD = -1, idx = -1;
    for (let i = a + 1; i < b; i++) {
      const d = Math.abs((pts[i].east_m - p0.east_m) * dy - (pts[i].north_m - p0.north_m) * dx) / len;
      if (d > maxD) { maxD = d; idx = i; }
    }
    if (maxD > tolM && idx > a) { keep[idx] = 1; stack.push([a, idx], [idx, b]); }
  }
  return pts.filter((_, i) => keep[i]);
}

/** Douglas-Peucker on closed rings (split at approximate diameter endpoints); preserves sharp capes. */
function decimateRing(ring: Array<{ north_m: number; east_m: number }>, maxVerts = 320, tolM = 10): Array<{ north_m: number; east_m: number }> {
  const clean: Array<{ north_m: number; east_m: number }> = [];
  for (const p of ring) {
    if (!clean.length || distPts(clean[clean.length - 1], p) >= 1.0) clean.push(p);
  }
  if (clean.length > 2 && distPts(clean[0], clean[clean.length - 1]) < 1.0) clean.pop();
  if (clean.length <= 3) return clean;
  let iA = 0, best = -1;
  for (let i = 1; i < clean.length; i++) { const d = distPts(clean[0], clean[i]); if (d > best) { best = d; iA = i; } }
  let iB = 0; best = -1;
  for (let i = 0; i < clean.length; i++) { const d = distPts(clean[iA], clean[i]); if (d > best) { best = d; iB = i; } }
  const arc = (s: number, e: number) => {
    const out = [];
    for (let k = s; ; k = (k + 1) % clean.length) { out.push(clean[k]); if (k === e) break; }
    return out;
  };
  const half1 = arc(iA, iB), half2 = arc(iB, iA);
  let out = clean;
  let tol = tolM;
  for (let iter = 0; iter < 8; iter++) {
    const h1 = dpSimplifyOpen(half1, tol), h2 = dpSimplifyOpen(half2, tol);
    const merged = h1.slice(0, -1).concat(h2.slice(0, -1));
    out = merged;
    if (out.length <= maxVerts || out.length < 3) break;
    tol *= 1.7;
  }
  if (out.length < 3) return clean.slice(0, 3);
  return out;
}

function signedAreaCCW(ring: Array<{ north_m: number; east_m: number }>): number {
  // Cartesian (x=east, y=north): positive => CCW loop with interior on left
  let a = 0;
  for (let i = 0, j = ring.length - 1; i < ring.length; j = i++) a += ring[j].east_m * ring[i].north_m - ring[i].east_m * ring[j].north_m;
  return a * 0.5;
}

function ccwIntersect(ax: number, ay: number, bx: number, by: number, cx: number, cy: number, dx: number, dy: number): boolean {
  const cross = (px: number, py: number, qx: number, qy: number, rx: number, ry: number) => (qx - px) * (ry - py) - (qy - py) * (rx - px);
  const d1 = cross(ax, ay, bx, by, cx, cy), d2 = cross(ax, ay, bx, by, dx, dy);
  const d3 = cross(cx, cy, dx, dy, ax, ay), d4 = cross(cx, cy, dx, dy, bx, by);
  return ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
}

/** True when a polygon ring has no non-adjacent edge intersections (safe for 3D triangulation). */
function isSimplePolygon(ring: Array<{ north_m: number; east_m: number }>): boolean {
  const n = ring.length;
  if (n < 3) return false;
  for (let i = 0; i < n; i++) {
    const a = ring[i], b = ring[(i + 1) % n];
    if (distPts(a, b) < 0.5) return false;
    for (let j = i + 2; j < n; j++) {
      if (i === 0 && j === n - 1) continue;
      const c = ring[j], d = ring[(j + 1) % n];
      if (ccwIntersect(a.east_m, a.north_m, b.east_m, b.north_m, c.east_m, c.north_m, d.east_m, d.north_m)) return false;
    }
  }
  return true;
}

/**
 * Convert OpenStreetMap coastline ways into closed land polygons that align 1:1 with
 * OpenSeaMap raster tiles (both rendered from OSM natural=coastline ways).
 *
 * Deterministic directed chain stitching (never reverses OSM coastline direction, since
 * land lies on the LEFT of each way):
 * - Ways are chained end->start by exact node_id first, then <=35m endpoint proximity.
 * - Closed loops become direct land rings; open chains are clipped to a 7.1km square box
 *   (well inside the +-7.4km Overpass fetch box) and closed along the CCW perimeter arc
 *   from chain end to chain start (interior on left = land side), far outside default view.
 * - Every candidate is verified by interior grid points (guaranteed inside ring via
 *   pointInPolygon) voting with nearest-segment OSM left-side land test, plus Douglas-Peucker
 *   simplification and strict non-self-intersection check. No Natural Earth polygons.
 */
export function polygonizeChartBundle(bundle: CuratedChartBundle, radiusM = 1950) {
  void radiusM;
  const origin = bundle.center;
  type Pt = { north_m: number; east_m: number };
  const nodeCoord = new Map<number, Pt>();
  for (const w of bundle.ways) {
    if (!w.node_ids) continue;
    for (let i = 0; i < w.node_ids.length && i < w.coords.length; i++) {
      const id = w.node_ids[i];
      if (!nodeCoord.has(id)) {
        const p = wgs84ToNed({ lat_deg: w.coords[i][0], lon_deg: w.coords[i][1] }, origin);
        nodeCoord.set(id, { north_m: p.north_m, east_m: p.east_m });
      }
    }
  }

  interface WSeg { id: number; nodeIds: number[]; pts: Pt[] }
  const coastWays: WSeg[] = [];
  const classSegs: Array<{ n: number; e: number; dn: number; de: number; lenSq: number }> = [];
  for (const w of bundle.ways) {
    if (w.kind !== 'coastline' || !w.node_ids) continue;
    const n = Math.min(w.node_ids.length, w.coords.length);
    if (n < 2) continue;
    const pts: Pt[] = [];
    for (let i = 0; i < n; i++) {
      const p = nodeCoord.get(w.node_ids[i])!;
      if (!pts.length || distPts(pts[pts.length - 1], p) >= 0.3) pts.push(p);
    }
    if (pts.length < 2) continue;
    coastWays.push({ id: w.id, nodeIds: w.node_ids.slice(0, n), pts });
    for (let i = 0; i < n - 1; i++) {
      const a = nodeCoord.get(w.node_ids[i]), b = nodeCoord.get(w.node_ids[i + 1]);
      if (!a || !b) continue;
      const dn = b.north_m - a.north_m, de = b.east_m - a.east_m;
      const lenSq = dn * dn + de * de;
      if (lenSq >= 4) classSegs.push({ n: a.north_m, e: a.east_m, dn, de, lenSq });
    }
  }

  function isPointOnLandSide(q: Pt): boolean {
    let bestD = Infinity, bestCross = 0;
    for (let i = 0; i < classSegs.length; i++) {
      const s = classSegs[i];
      let t = ((q.east_m - s.e) * s.de + (q.north_m - s.n) * s.dn) / s.lenSq;
      if (t < 0) t = 0; else if (t > 1) t = 1;
      const dx = q.east_m - (s.e + t * s.de), dy = q.north_m - (s.n + t * s.dn);
      const d2 = dx * dx + dy * dy;
      if (d2 < bestD) { bestD = d2; bestCross = s.de * (q.north_m - s.n) - s.dn * (q.east_m - s.e); }
    }
    return bestCross > 0;
  }

  // Longest contiguous run of segments clipped to square box B (preserving direction)
  function clipChainToBox(pts: Pt[], r: number): Pt[] {
    let best: Pt[] = [], cur: Pt[] = [], curLen = 0, bestLen = 0;
    for (let i = 0; i < pts.length - 1; i++) {
      const cl = segBboxClip(pts[i].north_m, pts[i].east_m, pts[i + 1].north_m, pts[i + 1].east_m, r);
      if (!cl) {
        if (curLen > bestLen) { best = cur; bestLen = curLen; }
        cur = []; curLen = 0;
        continue;
      }
      const p0 = { north_m: cl[0], east_m: cl[1] }, p1 = { north_m: cl[2], east_m: cl[3] };
      if (!cur.length || distPts(cur[cur.length - 1], p0) > 2) {
        if (curLen > bestLen) { best = cur; bestLen = curLen; }
        cur = [p0, p1]; curLen = distPts(p0, p1);
      } else {
        cur.push(p1); curLen += distPts(cur[cur.length - 2], p1);
      }
    }
    if (curLen > bestLen) { best = cur; bestLen = curLen; }
    return best;
  }

  const B = 7100;
  const winLim = 5000;
  const perimeterArcCCW = (sFrom: number, sTo: number): Pt[] => {
    const L = 8 * B;
    let delta = (sTo - sFrom) % L;
    if (delta < 0) delta += L;
    const items: Array<{ s: number; p: Pt }> = [];
    for (let c = 0; c < 4; c++) {
      const sc = c * 2 * B;
      let rel = (sc - sFrom) % L; if (rel < 0) rel += L;
      if (rel > 0.5 && rel < delta - 0.5) items.push({ s: sFrom + rel, p: perimeterPoint(sc, B) });
    }
    items.sort((a, b) => a.s - b.s);
    const out: Pt[] = [perimeterPoint(sFrom, B)];
    let prevS = sFrom;
    const pushBetween = (targetS: number, targetP: Pt) => {
      const dS = targetS - prevS;
      if (dS < 0.5) { prevS = targetS; return; }
      const nDiv = Math.max(1, Math.ceil(dS / 1400));
      const pPrev = perimeterPoint(prevS, B);
      for (let k = 1; k <= nDiv; k++) {
        const t = k / nDiv;
        if (k === nDiv) out.push(targetP);
        else out.push({ north_m: pPrev.north_m + (targetP.north_m - pPrev.north_m) * t, east_m: pPrev.east_m + (targetP.east_m - pPrev.east_m) * t });
      }
      prevS = targetS;
    };
    for (const it of items) pushBetween(it.s, it.p);
    pushBetween(sFrom + delta, perimeterPoint(sFrom + delta, B));
    if (out.length > 2 && distPts(out[0], out[out.length - 1]) < 0.5) out.pop();
    return out;
  };

  // Global shortest-gap-first undirected chain stitching (geometry may reverse a chain;
  // land vs water is classified later from original OSM coastline direction segments).
  interface Chain { pts: Pt[]; closed: boolean }
  const cleanChain = (pts: Pt[]): Pt[] => {
    const out: Pt[] = [];
    for (const p of pts) if (!out.length || distPts(out[out.length - 1], p) >= 0.5) out.push(p);
    return out;
  };
  const chains: Chain[] = coastWays.map((w) => {
    const pts = cleanChain(w.pts);
    const closed = w.nodeIds[0] === w.nodeIds[w.nodeIds.length - 1] || distPts(pts[0], pts[pts.length - 1]) <= 25;
    if (closed && pts.length > 2 && distPts(pts[0], pts[pts.length - 1]) < 0.5) pts.pop();
    return { pts, closed };
  });

  for (let pass = 0; pass < 20; pass++) {
    interface Join { gap: number; i: number; j: number; mode: number }
    const joins: Join[] = [];
    for (let i = 0; i < chains.length; i++) {
      const ci = chains[i];
      const a0 = ci.pts[0], a1 = ci.pts[ci.pts.length - 1];
      if (!ci.closed) {
        const dSelf = distPts(a0, a1);
        if (dSelf <= 45 && ci.pts.length >= 4) joins.push({ gap: dSelf, i, j: i, mode: 0 });
      }
      for (let j = i + 1; j < chains.length; j++) {
        const cj = chains[j];
        if (ci.closed || cj.closed) continue;
        const b0 = cj.pts[0], b1 = cj.pts[cj.pts.length - 1];
        const dAA = distPts(a1, b0); if (dAA <= 45) joins.push({ gap: dAA, i, j, mode: 0 }); // ci.end -> cj.start
        const dAB = distPts(a1, b1); if (dAB <= 45) joins.push({ gap: dAB, i, j, mode: 1 }); // ci.end -> rev(cj.end)
        const dBA = distPts(a0, b1); if (dBA <= 45) joins.push({ gap: dBA, i, j, mode: 2 }); // cj.end -> ci.start
        const dBB = distPts(a0, b0); if (dBB <= 45) joins.push({ gap: dBB, i, j, mode: 3 }); // rev(cj.end) -> ci.start
      }
    }
    if (!joins.length) break;
    joins.sort((x, y) => x.gap - y.gap);
    const usedIdx = new Uint8Array(chains.length);
    const nextChains: Chain[] = [];
    for (const jn of joins) {
      if (usedIdx[jn.i] || usedIdx[jn.j]) continue;
      usedIdx[jn.i] = 1; usedIdx[jn.j] = 1;
      const ci = chains[jn.i];
      if (jn.i === jn.j) {
        const pts = ci.pts.slice();
        if (pts.length > 2 && distPts(pts[0], pts[pts.length - 1]) < 2) pts.pop();
        nextChains.push({ pts, closed: true });
      } else {
        const cj = chains[jn.j];
        let pts: Pt[];
        if (jn.mode === 0) pts = ci.pts.concat(cj.pts);
        else if (jn.mode === 1) pts = ci.pts.concat(cj.pts.slice().reverse());
        else if (jn.mode === 2) pts = cj.pts.concat(ci.pts);
        else pts = cj.pts.slice().reverse().concat(ci.pts);
        pts = cleanChain(pts);
        nextChains.push({ pts, closed: false });
      }
    }
    for (let i = 0; i < chains.length; i++) if (!usedIdx[i]) nextChains.push(chains[i]);
    chains.length = 0;
    chains.push(...nextChains);
    if (usedIdx.every((v) => v === 1)) { /* all merged */ }
    // Continue passes until no joins; break early only if no joins next iteration
    if (joins.length === 0) break;
    // Stop if a pass produced no merges (all skipped)
    if (nextChains.length === chains.length && false) break;
    // Detect convergence by checking if no non-closed pair joins remain within 45m next loop
    const remainingJoins = (() => {
      for (let a = 0; a < chains.length; a++) {
        if (chains[a].closed) continue;
        for (let b = a + 1; b < chains.length; b++) {
          if (chains[b].closed) continue;
          const ca = chains[a], cb = chains[b];
          if (Math.min(distPts(ca.pts[ca.pts.length - 1], cb.pts[0]), distPts(ca.pts[ca.pts.length - 1], cb.pts[cb.pts.length - 1]), distPts(ca.pts[0], cb.pts[0]), distPts(ca.pts[0], cb.pts[cb.pts.length - 1])) <= 45) return true;
        }
        const ca = chains[a];
        if (ca.pts.length >= 4 && distPts(ca.pts[0], ca.pts[ca.pts.length - 1]) <= 45) return true;
      }
      return false;
    })();
    if (!remainingJoins) break;
  }

  function interiorLandVote(ring: Pt[], minRatio: number): { ok: boolean; ratio: number } {
    let minN = Infinity, maxN = -Infinity, minE = Infinity, maxE = -Infinity;
    for (const p of ring) {
      if (p.north_m < minN) minN = p.north_m; if (p.north_m > maxN) maxN = p.north_m;
      if (p.east_m < minE) minE = p.east_m; if (p.east_m > maxE) maxE = p.east_m;
    }
    const cand: Pt[] = [];
    const G = 16;
    for (let ix = 0; ix < G; ix++) {
      for (let iy = 0; iy < G; iy++) {
        const q = { north_m: minN + (maxN - minN) * ((ix + 0.5) / G), east_m: minE + (maxE - minE) * ((iy + 0.5) / G) };
        if (pointInPolygon(q, ring)) cand.push(q);
      }
    }
    const probes: Pt[] = [];
    if (cand.length >= 6) {
      const stride = Math.max(1, Math.floor(cand.length / 48));
      for (let i = 0; i < cand.length && probes.length < 48; i += stride) probes.push(cand[i]);
    } else {
      for (let i = 0; i < ring.length; i++) {
        const a = ring[i], b = ring[(i + 1) % ring.length];
        const dn = b.north_m - a.north_m, de = b.east_m - a.east_m, L = Math.hypot(dn, de);
        if (L < 15) continue;
        const q = { north_m: (a.north_m + b.north_m) * 0.5 + (de / L) * 18, east_m: (a.east_m + b.east_m) * 0.5 - (dn / L) * 18 };
        if (pointInPolygon(q, ring)) probes.push(q);
      }
    }
    if (probes.length < 2) return { ok: false, ratio: 0 };
    let landVotes = 0;
    for (const q of probes) if (isPointOnLandSide(q)) landVotes++;
    const ratio = landVotes / probes.length;
    return { ok: ratio >= minRatio, ratio };
  }

  const landRings: Array<{ ring: Pt[]; area: number }> = [];
  let closedChains = 0;
  for (const ch of chains) {
    const raw = ch.pts;
    if (raw.length < 3) continue;
    let ring: Pt[] = [];
    if (ch.closed) {
      closedChains++;
      ring = raw.slice();
    } else {
      const clipped = clipChainToBox(raw, B);
      if (clipped.length < 2) continue;
      const endP = clipped[clipped.length - 1], startP = clipped[0];
      const sE = boundaryPos(endP, B), sS = boundaryPos(startP, B);
      const rE = distPts(endP, perimeterPoint(sE, B)), rS = distPts(startP, perimeterPoint(sS, B));
      if (rE <= 1200 && rS <= 1200) {
        const arc = perimeterArcCCW(sE, sS);
        if (arc.length < 2) continue;
        ring = clipped.concat(arc);
        const cleanR: Pt[] = [];
        for (const p of ring) if (!cleanR.length || distPts(cleanR[cleanR.length - 1], p) >= 1.0) cleanR.push(p);
        if (cleanR.length > 2 && distPts(cleanR[0], cleanR[cleanR.length - 1]) < 1.0) cleanR.pop();
        ring = cleanR;
      } else {
        const chord = distPts(startP, endP);
        if (chord > 1500 || chord < 5) continue;
        ring = clipped.slice();
      }
    }
    if (ring.length < 3) continue;
    let signed = signedAreaCCW(ring);
    if (signed < 0) { ring = ring.slice().reverse(); signed = -signed; }
    if (signed < 400) continue;
    const vote = interiorLandVote(ring, 0.7);
    if (!vote.ok) continue;
    landRings.push({ ring, area: signed });
  }

  landRings.sort((a, b) => b.area - a.area);
  const polys: ChartObstaclePoly[] = [];
  for (const lr of landRings) {
    if (polys.length >= 95) break;
    let dec = decimateRing(lr.ring, 380, 11);
    if (!isSimplePolygon(dec)) dec = decimateRing(lr.ring, 750, 4);
    if (dec.length < 3 || !isSimplePolygon(dec)) continue;
    const area = polygonAreaM2(dec);
    if (area < 350) continue;
    polys.push({
      id: `chart-land-${polys.length + 1}`,
      name: lr.area > 800000 ? '真实岛屿/大陆岸线' : '海图岛礁',
      chart_kind: 'land',
      height_m: Math.min(75, Math.max(14, Math.sqrt(area) * 0.25)),
      solid: true,
      vertices: dec.map((v) => ({ north_m: Math.round(v.north_m), east_m: Math.round(v.east_m) })),
    });
  }

  for (const w of bundle.ways) {
    if (w.kind !== 'reef' && w.kind !== 'shoal') continue;
    if (w.node_ids && w.node_ids.length >= 4 && w.node_ids[0] !== w.node_ids[w.node_ids.length - 1]) continue;
    const ring = w.coords.map(([lat, lon]) => { const p = wgs84ToNed({ lat_deg: lat, lon_deg: lon }, origin); return { north_m: p.north_m, east_m: p.east_m }; });
    if (ring.length < 4 || polygonAreaM2(ring) < 800) continue;
    const kind: ChartFeatureKind = w.kind;
    let dec = decimateRing(ring, 90, 8);
    if (!isSimplePolygon(dec)) dec = ring.slice(0, 90);
    if (dec.length < 3 || !isSimplePolygon(dec)) continue;
    polys.push({
      id: `chart-${kind}-${w.id}`, name: w.name || (kind === 'reef' ? '礁石区' : '浅滩浅水区'),
      chart_kind: kind, height_m: kind === 'reef' ? 2.4 : 0, solid: kind === 'reef',
      vertices: dec.map((v) => ({ north_m: Math.round(v.north_m), east_m: Math.round(v.east_m) })),
    });
  }

  const seamarks: ChartSeamarkLocal[] = [];
  const smSeen = new Set<string>();
  for (const s of bundle.seamarks) {
    if (smSeen.has(s.id) || seamarks.length >= 120) continue;
    const p = wgs84ToNed({ lat_deg: s.lat, lon_deg: s.lon }, origin);
    if (Math.hypot(p.north_m, p.east_m) > winLim) continue;
    smSeen.add(s.id);
    seamarks.push({ id: s.id, type: s.type, name: s.name, colour: s.colour, north_m: p.north_m, east_m: p.east_m, lat: s.lat, lon: s.lon });
  }

  return { landPolys: polys, seamarks };
}

const polyBboxCache = new WeakMap<object, [number, number, number, number]>();
function polyBbox(poly: ChartObstaclePoly): [number, number, number, number] {
  let b = polyBboxCache.get(poly);
  if (b) return b;
  let minN = Infinity, maxN = -Infinity, minE = Infinity, maxE = -Infinity;
  for (const v of poly.vertices) {
    if (v.north_m < minN) minN = v.north_m; if (v.north_m > maxN) maxN = v.north_m;
    if (v.east_m < minE) minE = v.east_m; if (v.east_m > maxE) maxE = v.east_m;
  }
  b = [minN, maxN, minE, maxE];
  polyBboxCache.set(poly, b);
  return b;
}

/** Minimum clearance from a point to solid land/reef polygons (0 inside) */
export function minLandClearance(p: { north_m: number; east_m: number }, polys: ChartObstaclePoly[], solidOnly = true): number {
  let best = Infinity;
  for (const poly of polys) {
    if (solidOnly && !poly.solid) continue;
    const [minN, maxN, minE, maxE] = polyBbox(poly);
    const dN = p.north_m < minN ? minN - p.north_m : (p.north_m > maxN ? p.north_m - maxN : 0);
    const dE = p.east_m < minE ? minE - p.east_m : (p.east_m > maxE ? p.east_m - maxE : 0);
    if (dN * dN + dE * dE >= best * best) continue; // bbox distance >= best -> polygon cannot improve
    const d = pointInPolygon(p, poly.vertices) ? 0 : distanceToPolygon(p, poly.vertices);
    if (d < best) best = d;
    if (best === 0) return 0;
  }
  return best;
}

/** Segment line-of-sight clearance check (samples every stepM metres) */
export function segmentClearance(a: { north_m: number; east_m: number }, b: { north_m: number; east_m: number }, polys: ChartObstaclePoly[], stepM = 18): number {
  const L = distPts(a, b);
  const n = Math.max(1, Math.ceil(L / stepM));
  let best = Infinity;
  for (let i = 0; i <= n; i++) {
    const t = i / n;
    const c = minLandClearance({ north_m: a.north_m + (b.north_m - a.north_m) * t, east_m: a.east_m + (b.east_m - a.east_m) * t }, polys, true);
    if (c < best) best = c;
    if (best === 0) return 0;
  }
  return best;
}

/**
 * Resolve non-penetrable grounding: if hull point enters solid land/reef (or comes
 * closer than hullRadiusM), push it back out along the shortest exit normal.
 */
export function resolveSolidGrounding(
  north: number, east: number,
  polys: ChartObstaclePoly[],
  hullRadiusM = 6.0,
): { north: number; east: number; grounded: boolean; depth_m: number } {
  let n = north, e = east, anyG = false, maxDepth = 0;
  for (let pass = 0; pass < 3; pass++) {
    for (const poly of polys) {
      if (!poly.solid) continue;
      const [minN, maxN, minE, maxE] = polyBbox(poly);
      const dNb = n < minN ? minN - n : (n > maxN ? n - maxN : 0);
      const dEb = e < minE ? minE - e : (e > maxE ? e - maxE : 0);
      if (dNb * dNb + dEb * dEb >= hullRadiusM * hullRadiusM) continue;
      const p = { north_m: n, east_m: e };
      const inside = pointInPolygon(p, poly.vertices);
      const bd = distanceToPolygon(p, poly.vertices);
      if (!inside && bd >= hullRadiusM) continue;
      // Find closest point on boundary segments
      let bestD = Infinity, cpx = 0, cpe = 0;
      for (let i = 0; i < poly.vertices.length; i++) {
        const a = poly.vertices[i], b = poly.vertices[(i + 1) % poly.vertices.length];
        const abN = b.north_m - a.north_m, abE = b.east_m - a.east_m;
        const L2 = abN * abN + abE * abE || 1e-9;
        const t = Math.max(0, Math.min(1, ((n - a.north_m) * abN + (e - a.east_m) * abE) / L2));
        const qx = a.north_m + t * abN, qy = a.east_m + t * abE;
        const d = Math.hypot(n - qx, e - qy);
        if (d < bestD) { bestD = d; cpx = qx; cpe = qy; }
      }
      let dirN = cpx - n, dirE = cpe - e;
      const L = Math.hypot(dirN, dirE);
      if (inside && L > 1e-6) { dirN /= L; dirE /= L; }
      else if (!inside && L > 1e-6) { dirN = -dirN / L; dirE = -dirE / L; }
      else { dirN = 1; dirE = 0; }
      n = cpx + dirN * hullRadiusM;
      e = cpe + dirE * hullRadiusM;
      anyG = true;
      maxDepth = Math.max(maxDepth, inside ? bestD : hullRadiusM - bd);
    }
  }
  return { north: n, east: e, grounded: anyG, depth_m: maxDepth };
}

// ---------------- A* water-grid route planner ----------------

class MinHeap {
  a: Array<[number, number]> = [];
  push(item: [number, number]) {
    this.a.push(item);
    let i = this.a.length - 1;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (this.a[p][0] <= this.a[i][0]) break;
      const t = this.a[p]; this.a[p] = this.a[i]; this.a[i] = t; i = p;
    }
  }
  pop(): [number, number] | undefined {
    if (!this.a.length) return undefined;
    const top = this.a[0], last = this.a.pop()!;
    if (this.a.length) {
      this.a[0] = last;
      let i = 0;
      for (;;) {
        const l = 2 * i + 1, r = l + 1;
        let s = i;
        if (l < this.a.length && this.a[l][0] < this.a[s][0]) s = l;
        if (r < this.a.length && this.a[r][0] < this.a[s][0]) s = r;
        if (s === i) break;
        const t = this.a[s]; this.a[s] = this.a[i]; this.a[i] = t; i = s;
      }
    }
    return top;
  }
}

function planWaterRoute(polys: ChartObstaclePoly[], seed: number): { start: { north_m: number; east_m: number; heading_rad: number }; waypoints: Array<{ north_m: number; east_m: number }>; lengthM: number; minClearanceM: number } | null {
  const R = 1450;
  const cell = 35;
  const N = Math.floor((2 * R) / cell) + 1;
  const toXY = (ix: number, iy: number) => ({ north_m: -R + ix * cell, east_m: -R + iy * cell });
  const toIJ = (p: { north_m: number; east_m: number }) => ({
    ix: Math.max(1, Math.min(N - 2, Math.round((p.north_m + R) / cell))),
    iy: Math.max(1, Math.min(N - 2, Math.round((p.east_m + R) / cell))),
  });
  const pass = new Uint8Array(N * N);
  const clearance = new Float32Array(N * N);
  for (let ix = 0; ix < N; ix++) {
    for (let iy = 0; iy < N; iy++) {
      const p = toXY(ix, iy);
      let c = minLandClearance(p, polys, true);
      // Also avoid shoal shallow zones by >= 45m
      let shoalPen = false;
      for (const poly of polys) {
        if (poly.chart_kind !== 'shoal') continue;
        if (pointInPolygon(p, poly.vertices) || distanceToPolygon(p, poly.vertices) < 45) shoalPen = true;
      }
      clearance[ix * N + iy] = c;
      pass[ix * N + iy] = c >= 70 && !shoalPen ? 1 : 0;
    }
  }

  // Deterministic PRNG (mulberry32)
  let s = (seed * 2654435761) >>> 0 || 12345;
  const rnd = () => { s = (s + 0x6D2B79F5) >>> 0; let t = s; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };

  const candidates: Array<{ ix: number; iy: number }> = [];
  for (let ix = 2; ix < N - 2; ix++) for (let iy = 2; iy < N - 2; iy++) {
    if (pass[ix * N + iy] && clearance[ix * N + iy] >= 85) candidates.push({ ix, iy });
  }
  if (candidates.length < 20) return null;

  const h = (x0: number, y0: number, x1: number, y1: number) => Math.hypot(x1 - x0, y1 - y0) * cell;
  const dirs = [[-1, 0, 1], [1, 0, 1], [0, -1, 1], [0, 1, 1], [-1, -1, 1.4142], [-1, 1, 1.4142], [1, -1, 1.4142], [1, 1, 1.4142]];

  function astar(a: { ix: number; iy: number }, b: { ix: number; iy: number }): Array<{ north_m: number; east_m: number }> | null {
    const total = N * N;
    const gScore = new Float64Array(total).fill(Infinity);
    const came = new Int32Array(total).fill(-1);
    const closed = new Uint8Array(total);
    const startId = a.ix * N + a.iy, goalId = b.ix * N + b.iy;
    gScore[startId] = 0;
    const heap = new MinHeap();
    heap.push([h(a.ix, a.iy, b.ix, b.iy), startId]);
    while (heap.a.length) {
      const cur = heap.pop()!;
      const id = cur[1];
      if (closed[id]) continue;
      if (id === goalId) {
        const out: Array<{ north_m: number; east_m: number }> = [];
        let k = id;
        while (k >= 0) { out.push(toXY(Math.floor(k / N), k % N)); k = came[k]; }
        out.reverse();
        return out;
      }
      closed[id] = 1;
      const ix = Math.floor(id / N), iy = id % N;
      for (const [dx, dy, w] of dirs) {
        const nx = ix + dx, ny = iy + dy;
        if (nx < 1 || ny < 1 || nx >= N - 1 || ny >= N - 1) continue;
        const nid = nx * N + ny;
        if (!pass[nid] || closed[nid]) continue;
        if (dx !== 0 && dy !== 0 && (!pass[ix * N + ny] || !pass[nx * N + iy])) continue;
        const ng = gScore[id] + w * cell;
        if (ng < gScore[nid]) {
          gScore[nid] = ng; came[nid] = id;
          heap.push([ng + h(nx, ny, b.ix, b.iy), nid]);
        }
      }
    }
    return null;
  }

  let bestRoute: { path: Array<{ north_m: number; east_m: number }>; len: number; score: number } | null = null;
  for (let attempt = 0; attempt < 140; attempt++) {
    const a = candidates[Math.floor(rnd() * candidates.length)];
    const b = candidates[Math.floor(rnd() * candidates.length)];
    const straight = Math.hypot(a.ix - b.ix, a.iy - b.iy) * cell;
    if (straight < 620 || straight > 1650) continue;
    const raw = astar(a, b);
    if (!raw || raw.length < 14) continue;
    let len = 0;
    for (let i = 1; i < raw.length; i++) len += distPts(raw[i - 1], raw[i]);
    if (len < 820 || len > 2600) continue;
    // Line-of-sight simplification with >= 85m water clearance
    const simp: Array<{ north_m: number; east_m: number }> = [raw[0]];
    let i = 0;
    while (i < raw.length - 1) {
      let j = raw.length - 1;
      for (; j > i + 1; j--) {
        if (segmentClearance(raw[i], raw[j], polys, 14) >= 74) break;
      }
      simp.push(raw[j]);
      i = j;
    }
    if (simp.length < 3 || simp.length > 13) continue;
    // Nudge intermediate waypoints toward deeper local water (max clearance)
    for (let k = 1; k < simp.length - 1; k++) {
      let bestP = simp[k], bestC = minLandClearance(simp[k], polys, true);
      for (let ang = 0; ang < 16; ang++) {
        const th = (ang / 16) * Math.PI * 2;
        for (const rad of [35, 70, 110]) {
          const cand = { north_m: simp[k].north_m + Math.cos(th) * rad, east_m: simp[k].east_m + Math.sin(th) * rad };
          const c = minLandClearance(cand, polys, true);
          if (c > bestC + 5 && segmentClearance(simp[k - 1], cand, polys, 14) >= 74 && segmentClearance(cand, simp[k + 1], polys, 14) >= 74) {
            bestP = cand; bestC = c;
          }
        }
      }
      simp[k] = bestP;
    }
    let minC = Infinity;
    for (let k = 0; k < simp.length; k++) minC = Math.min(minC, minLandClearance(simp[k], polys, true));
    for (let k = 1; k < simp.length; k++) minC = Math.min(minC, segmentClearance(simp[k - 1], simp[k], polys, 15));
    // Seagoing route quality: penalize abrupt sharp turns (>55 deg) and short dashed legs (<180 m)
    let turnPenalty = 0, shortLegPenalty = 0;
    for (let k = 1; k < simp.length - 1; k++) {
      const h1 = Math.atan2(simp[k].east_m - simp[k - 1].east_m, simp[k].north_m - simp[k - 1].north_m);
      const h2 = Math.atan2(simp[k + 1].east_m - simp[k].east_m, simp[k + 1].north_m - simp[k].north_m);
      const turnDeg = Math.abs(((h2 - h1 + Math.PI * 3) % (Math.PI * 2)) - Math.PI) * 180 / Math.PI;
      turnPenalty += Math.max(0, turnDeg - 55) * 1.2;
      const legL = distPts(simp[k], simp[k + 1]);
      shortLegPenalty += Math.max(0, 180 - legL) * 0.25;
    }
    const score = minC * 3 + Math.min(len, 2000) * 0.02 - Math.abs(simp.length - 5) * 15 - turnPenalty - shortLegPenalty;
    if (!bestRoute || score > bestRoute.score) bestRoute = { path: simp, len, score };
  }
  if (!bestRoute) {
    // Fallback: exhaustive scan over water candidates with relaxed corridor constraints
    outer: for (let i = 0; i < candidates.length; i += 3) {
      for (let j = 0; j < candidates.length; j += 7) {
        const a = candidates[i], b = candidates[j];
        const straight = Math.hypot(a.ix - b.ix, a.iy - b.iy) * cell;
        if (straight < 550) continue;
        const raw = astar(a, b);
        if (!raw || raw.length < 12) continue;
        const simp: Array<{ north_m: number; east_m: number }> = [raw[0]];
        let k = 0;
        while (k < raw.length - 1) {
          let m = raw.length - 1;
          for (; m > k + 1; m--) if (segmentClearance(raw[k], raw[m], polys, 16) >= 58) break;
          simp.push(raw[m]); k = m;
        }
        if (simp.length < 3 || simp.length > 16) continue;
        bestRoute = { path: simp, len: straight, score: 0 };
        break outer;
      }
    }
  }
  if (!bestRoute) return null;
  const p0 = bestRoute.path[0], p1 = bestRoute.path[1];
  return {
    start: { north_m: p0.north_m, east_m: p0.east_m, heading_rad: nedVectorToHeading(p1.north_m - p0.north_m, p1.east_m - p0.east_m) },
    waypoints: bestRoute.path.slice(1).map((p) => ({ north_m: Number(p.north_m.toFixed(1)), east_m: Number(p.east_m.toFixed(1)) })),
    lengthM: Number(bestRoute.len.toFixed(0)),
    minClearanceM: Number(minLandClearance(p0, polys, true).toFixed(1)),
  };
}

/** Reusable grid A* water path between two arbitrary local NED points, with LOS simplification. */
export function findWaterPathAstar(
  polys: ChartObstaclePoly[],
  from: { north_m: number; east_m: number },
  to: { north_m: number; east_m: number },
  minClearM = 60,
): Array<{ north_m: number; east_m: number }> | null {
  const straightDist = Math.hypot(to.north_m - from.north_m, to.east_m - from.east_m);
  const cell = 30;
  const half = Math.min(3600, Math.max(1100, straightDist * 0.5 + 650));
  const R = Math.ceil(half / cell) * cell;
  const cx = (from.north_m + to.north_m) * 0.5, cy = (from.east_m + to.east_m) * 0.5;
  const N = Math.floor((2 * R) / cell) + 1;
  const toXY = (ix: number, iy: number) => ({ north_m: cx - R + ix * cell, east_m: cy - R + iy * cell });
  const pass = new Uint8Array(N * N);
  for (let ix = 0; ix < N; ix++) {
    for (let iy = 0; iy < N; iy++) {
      const p = toXY(ix, iy);
      if (minLandClearance(p, polys, true) < minClearM) continue;
      let shoal = false;
      for (const poly of polys) {
        if (poly.chart_kind !== 'shoal') continue;
        if (pointInPolygon(p, poly.vertices) || distanceToPolygon(p, poly.vertices) < 40) { shoal = true; break; }
      }
      pass[ix * N + iy] = shoal ? 0 : 1;
    }
  }
  const nearestPassable = (pt: { north_m: number; east_m: number }) => {
    const ix0 = Math.max(1, Math.min(N - 2, Math.round((pt.north_m - (cx - R)) / cell)));
    const iy0 = Math.max(1, Math.min(N - 2, Math.round((pt.east_m - (cy - R)) / cell)));
    if (pass[ix0 * N + iy0]) return { ix: ix0, iy: iy0 };
    for (let rad = 1; rad <= 12; rad++) {
      for (let dx = -rad; dx <= rad; dx++) for (let dy = -rad; dy <= rad; dy++) {
        const nx = ix0 + dx, ny = iy0 + dy;
        if (nx < 1 || ny < 1 || nx >= N - 1 || ny >= N - 1) continue;
        if (pass[nx * N + ny]) return { ix: nx, iy: ny };
      }
    }
    return null;
  };
  const s = nearestPassable(from), g = nearestPassable(to);
  if (!s || !g) return null;
  const total = N * N;
  const gScore = new Float64Array(total).fill(Infinity);
  const came = new Int32Array(total).fill(-1);
  const closed = new Uint8Array(total);
  const startId = s.ix * N + s.iy, goalId = g.ix * N + g.iy;
  gScore[startId] = 0;
  const heap = new MinHeap();
  const h = (ax: number, ay: number, bx: number, by: number) => Math.hypot(ax - bx, ay - by) * cell;
  heap.push([h(s.ix, s.iy, g.ix, g.iy), startId]);
  const dirs = [[-1, 0, 1], [1, 0, 1], [0, -1, 1], [0, 1, 1], [-1, -1, 1.4142], [-1, 1, 1.4142], [1, -1, 1.4142], [1, 1, 1.4142]];
  while (heap.a.length) {
    const cur = heap.pop()!;
    const id = cur[1];
    if (closed[id]) continue;
    if (id === goalId) {
      const raw: Array<{ north_m: number; east_m: number }> = [];
      let k = id;
      while (k >= 0) { raw.push(toXY(Math.floor(k / N), k % N)); k = came[k]; }
      raw.reverse();
      raw[0] = { ...from }; raw[raw.length - 1] = { ...to };
      const simp: Array<{ north_m: number; east_m: number }> = [raw[0]];
      let i = 0;
      while (i < raw.length - 1) {
        let j = raw.length - 1;
        for (; j > i + 1; j--) if (segmentClearance(raw[i], raw[j], polys, 14) >= minClearM) break;
        simp.push(raw[j]); i = j;
      }
      return simp;
    }
    closed[id] = 1;
    const ix = Math.floor(id / N), iy = id % N;
    for (const [dx, dy, w] of dirs) {
      const nx = ix + dx, ny = iy + dy;
      if (nx < 1 || ny < 1 || nx >= N - 1 || ny >= N - 1) continue;
      const nid = nx * N + ny;
      if (!pass[nid] || closed[nid]) continue;
      const ng = gScore[id] + w * cell;
      if (ng < gScore[nid]) { gScore[nid] = ng; came[nid] = id; heap.push([ng + h(nx, ny, g.ix, g.iy), nid]); }
    }
  }
  return null;
}

/** Per-leg recommended cruise speed profile (m/s) derived from minimum corridor land clearance. */
export function computeLegSpeedProfile(
  fromPos: { north_m: number; east_m: number },
  waypoints: Array<{ north_m: number; east_m: number }>,
  polys: ChartObstaclePoly[],
): number[] {
  const out: number[] = [];
  for (let i = 0; i < waypoints.length; i++) {
    const a = i === 0 ? fromPos : waypoints[i - 1];
    const b = waypoints[i];
    let minC = 9999;
    const L = distPts(a, b);
    const steps = Math.max(2, Math.ceil(L / 35));
    for (let s = 0; s <= steps; s++) {
      const t = s / steps;
      const p = { north_m: a.north_m + (b.north_m - a.north_m) * t, east_m: a.east_m + (b.east_m - a.east_m) * t };
      minC = Math.min(minC, minLandClearance(p, polys, true));
    }
    out.push(minC >= 180 ? 4.4 : minC >= 135 ? 3.8 : minC >= 100 ? 3.2 : 2.6);
  }
  return out;
}

/**
 * Safe round-trip continuation route (replaces naive reverse() U-turn):
 * inserts a deep-water turn entry point and verifies/re-routes every leg so no leg cuts across land.
 */
export function planContinuationRoute(
  fromPos: { north_m: number; east_m: number },
  prevWaypoints: Array<{ north_m: number; east_m: number }>,
  originStart: { north_m: number; east_m: number },
  polys: ChartObstaclePoly[],
  seed = 1,
): { waypoints: Array<{ north_m: number; east_m: number }>; lengthM: number; minClearanceM: number } {
  // 1. Deep-water curved turn entry point (~150m away), heading roughly toward return corridor
  const retFirst = [...prevWaypoints].reverse().find((w) => distPts(fromPos, w) > 120) ?? originStart;
  const desiredBrg = Math.atan2(retFirst.east_m - fromPos.east_m, retFirst.north_m - fromPos.north_m);
  let bestTurn = { north_m: fromPos.north_m + Math.cos(desiredBrg) * 150, east_m: fromPos.east_m + Math.sin(desiredBrg) * 150 };
  let bestScore = -1e9;
  for (let k = 0; k < 24; k++) {
    const ang = desiredBrg + (k / 24) * Math.PI * 2;
    for (const rad of [140, 180, 230]) {
      const p = { north_m: fromPos.north_m + Math.cos(ang) * rad, east_m: fromPos.east_m + Math.sin(ang) * rad };
      if (minLandClearance(p, polys, true) < 85) continue;
      if (segmentClearance(fromPos, p, polys, 14) < 70) continue;
      const align = Math.cos(Math.atan2(p.east_m - fromPos.east_m, p.north_m - fromPos.north_m) - desiredBrg);
      const sc = minLandClearance(p, polys, true) * 2 + align * 60 - rad * 0.05;
      if (sc > bestScore) { bestScore = sc; bestTurn = p; }
    }
  }

  const rawAnchors = [bestTurn, ...prevWaypoints.slice(0, -1).reverse(), originStart];
  const anchors: Array<{ north_m: number; east_m: number }> = [];
  let prevA = fromPos;
  for (const a of rawAnchors) {
    if (distPts(prevA, a) < 80) continue;
    anchors.push(a);
    prevA = a;
  }
  if (!anchors.length || distPts(anchors[anchors.length - 1], originStart) > 30) anchors.push({ ...originStart });

  // 2. Connect anchors with land-clear legs (A* fallback when straight segment is blocked)
  const assembled: Array<{ north_m: number; east_m: number }> = [];
  let cur = fromPos;
  for (const a of anchors) {
    if (distPts(cur, a) < 60) continue;
    if (segmentClearance(cur, a, polys, 14) >= 65) {
      assembled.push(a); cur = a; continue;
    }
    const via = findWaterPathAstar(polys, cur, a, 60);
    if (via && via.length >= 2) {
      for (const p of via.slice(1)) assembled.push({ north_m: Number(p.north_m.toFixed(1)), east_m: Number(p.east_m.toFixed(1)) });
      cur = assembled[assembled.length - 1];
    }
  }
  // Final verification filter: drop any point that creates an unsafe leg
  const clean: Array<{ north_m: number; east_m: number }> = [];
  let lastP = fromPos;
  for (const p of assembled) {
    if (distPts(lastP, p) < 60) continue;
    if (segmentClearance(lastP, p, polys, 14) >= 60 || clean.length === 0) { clean.push(p); lastP = p; }
  }
  if (!clean.length) clean.push({ north_m: originStart.north_m, east_m: originStart.east_m });
  let lengthM = 0, minClearM = Infinity;
  let lp = fromPos;
  for (const p of clean) { lengthM += distPts(lp, p); minClearM = Math.min(minClearM, segmentClearance(lp, p, polys, 14)); lp = p; }
  return { waypoints: clean, lengthM: Number(lengthM.toFixed(0)), minClearanceM: Number(minClearM.toFixed(1)) };
}

export function getCuratedBundleById(id: string): CuratedChartBundle | undefined {
  return CURATED_CHARTS.find((b) => b.id === id);
}

/** Build a real-chart scenario whose geometry matches OpenSeaMap tiles 1:1. */
export type VoyageScale = 'short' | 'normal' | 'long';

export interface VoyagePlanLeg {
  index: number; from_name: string; to_name: string;
  distance_m: number; cruise_speed_ms: number; min_clearance_m: number;
}

export interface AiVoyagePlanInfo {
  seed: number; scale: VoyageScale;
  origin_name: string; dest_name: string; origin_label: string;
  waypoint_names: string[];
  total_distance_km: number; eta_min: number; min_clearance_m: number;
  via_seamarks_count: number; legs: VoyagePlanLeg[];
  planner: string;
}

interface VoyageNode { pt: { north_m: number; east_m: number }; name: string; isSeamark: boolean }

// Cache passability grid per polygon array (arrays come from cached polygonizeChartBundle, so identity is stable).
const voyageGridCache = new WeakMap<object, { n: number; half: number; cell: number; pass: Uint8Array }>();
function getVoyageGrid(
  polys: ChartObstaclePoly[],
  n: number, half: number, cell: number,
  isDeepWater: (p: { north_m: number; east_m: number }, minSolid: number) => boolean,
): Uint8Array {
  const hit = voyageGridCache.get(polys);
  if (hit && hit.n === n && hit.half === half && hit.cell === cell) return hit.pass;
  const pass = new Uint8Array(n * n);
  for (let ix = 0; ix < n; ix++) for (let iy = 0; iy < n; iy++) {
    pass[ix * n + iy] = isDeepWater({ north_m: -half + ix * cell, east_m: -half + iy * cell }, 85) ? 1 : 0;
  }
  voyageGridCache.set(polys, { n, half, cell, pass });
  return pass;
}

const chartGeoCache = new Map<string, { radiusM: number; landPolys: ChartObstaclePoly[]; seamarks: ChartSeamarkLocal[] }>();
function cachedPolygonizeChartBundle(bundle: CuratedChartBundle, radiusM: number) {
  const key = `${bundle.id}:${radiusM}`;
  let g = chartGeoCache.get(key);
  if (!g) {
    g = polygonizeChartBundle(bundle, radiusM);
    chartGeoCache.set(key, g);
  }
  return g;
}

/**
 * AI random real-chart voyage planner:
 * picks origin/destination and 1–5 intermediate voyage nodes (preferring real named OpenSeaMap seamarks
 * such as lighthouses/buoys/anchorages) and plans each leg on the water grid via A* with solid-land
 * clearance >= 62 m, LOS simplification, leg speed profile and ETA. Deterministic by seed; bounded A* budget.
 */
export function planAiVoyagePlan(
  polys: ChartObstaclePoly[],
  seamarks: ChartSeamarkLocal[],
  seed: number,
  opts?: { scale?: VoyageScale; preferSeamarks?: boolean },
): {
  start: { north_m: number; east_m: number; heading_rad: number };
  waypoints: Array<{ north_m: number; east_m: number }>;
  lengthM: number; minClearanceM: number; speedProfile: number[]; plan: AiVoyagePlanInfo;
} | null {
  const scale: VoyageScale = opts?.scale ?? 'normal';
  const preferSeamarks = opts?.preferSeamarks ?? true;
  let s = (seed * 2654435761) >>> 0 || 987654321;
  const rnd = () => { s = (s + 0x6D2B79F5) >>> 0; let t = s; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };

  const isDeepWater = (p: { north_m: number; east_m: number }, minSolid: number) => {
    if (minLandClearance(p, polys, true) < minSolid) return false;
    for (const poly of polys) {
      if (poly.chart_kind !== 'shoal') continue;
      if (pointInPolygon(p, poly.vertices) || distanceToPolygon(p, poly.vertices) < 45) return false;
    }
    return true;
  };
  // Keep all voyage nodes inside the 3D chart overlay extent (±2500 m) and the planner grid (±2400 m).
  const MAX_NODE_R = 2450;
  const safePointNear = (p: { north_m: number; east_m: number }, minSolid = 85) => {
    if (Math.hypot(p.north_m, p.east_m) <= MAX_NODE_R && isDeepWater(p, minSolid)) return { north_m: Number(p.north_m.toFixed(1)), east_m: Number(p.east_m.toFixed(1)) };
    let best: { north_m: number; east_m: number } | null = null, bestC = minSolid - 1;
    for (let a = 0; a < 16; a++) {
      const th = (a / 16) * Math.PI * 2;
      for (const rad of [60, 110, 165, 220]) {
        const cand = { north_m: p.north_m + Math.cos(th) * rad, east_m: p.east_m + Math.sin(th) * rad };
        if (Math.hypot(cand.north_m, cand.east_m) > MAX_NODE_R) continue;
        const c = minLandClearance(cand, polys, true);
        if (c >= bestC && isDeepWater(cand, minSolid)) { best = cand; bestC = c; }
      }
    }
    return best ? { north_m: Number(best.north_m.toFixed(1)), east_m: Number(best.east_m.toFixed(1)) } : null;
  };

  const seamarkNodes: VoyageNode[] = [];
  for (const sm of seamarks) {
    const nm = (sm.name || '').trim();
    if (!nm) continue;
    const sp = safePointNear({ north_m: sm.north_m, east_m: sm.east_m }, 120);
    if (!sp) continue;
    if (seamarkNodes.some((n) => distPts(n.pt, sp) < 150 || n.name === nm)) continue;
    seamarkNodes.push({ pt: sp, name: nm, isSeamark: true });
  }
  const waterNodes: VoyageNode[] = [];
  for (let i = 0; i < 160 && waterNodes.length < 64; i++) {
    const r = Math.sqrt(rnd()) * 2250, th = rnd() * Math.PI * 2;
    const p = { north_m: Math.cos(th) * r, east_m: Math.sin(th) * r };
    if (isDeepWater(p, 95) && !waterNodes.some((n) => distPts(n.pt, p) < 260)) {
      waterNodes.push({ pt: { north_m: Number(p.north_m.toFixed(1)), east_m: Number(p.east_m.toFixed(1)) }, name: '深水航道点', isSeamark: false });
    }
  }
  if (waterNodes.length < 4) return null;

  const cfgByScale = {
    short: { viaRange: [1, 2] as [number, number], minTotal: 900, maxTotal: 1900, targetLen: 1350, hopTarget: 650, desiredWps: 4 },
    normal: { viaRange: [2, 4] as [number, number], minTotal: 1650, maxTotal: 3500, targetLen: 2500, hopTarget: 760, desiredWps: 6 },
    long: { viaRange: [3, 5] as [number, number], minTotal: 2800, maxTotal: 5200, targetLen: 4000, hopTarget: 880, desiredWps: 8 },
  };
  const cfg = cfgByScale[scale] || cfgByScale.normal;
  const wPick = (arr: VoyageNode[], exclude: VoyageNode[]) => {
    const avail = arr.filter((n) => !exclude.some((e) => e.pt === n.pt));
    if (!avail.length) return null;
    let sum = 0;
    for (const n of avail) sum += n.isSeamark ? (preferSeamarks ? 5 : 1.1) : 1;
    let r = rnd() * sum;
    for (const n of avail) { r -= n.isSeamark ? (preferSeamarks ? 5 : 1.1) : 1; if (r <= 0) return n; }
    return avail[avail.length - 1];
  };

  // Precompute ONE shared passability grid for all A* + grid-line LOS checks in this voyage plan (fast, bounded CPU).
  // Cached per chart polygon set so repeated AI voyage re-plans in the same DO isolate skip the polygon scan.
  const G_CELL = 45, G_HALF = 2500, G_N = Math.floor((2 * G_HALF) / G_CELL) + 1;
  const gPass = getVoyageGrid(polys, G_N, G_HALF, G_CELL, isDeepWater);
  const gSnap = (p: { north_m: number; east_m: number }) => {
    const ix = Math.max(1, Math.min(G_N - 2, Math.round((p.north_m + G_HALF) / G_CELL)));
    const iy = Math.max(1, Math.min(G_N - 2, Math.round((p.east_m + G_HALF) / G_CELL)));
    if (gPass[ix * G_N + iy]) return { ix, iy };
    for (let rad = 1; rad <= 10; rad++) for (let dx = -rad; dx <= rad; dx++) for (let dy = -rad; dy <= rad; dy++) {
      const nx = ix + dx, ny = iy + dy;
      if (nx < 1 || ny < 1 || nx >= G_N - 1 || ny >= G_N - 1) continue;
      if (gPass[nx * G_N + ny]) return { ix: nx, iy: ny };
    }
    return null;
  };
  const gLos = (ax: number, ay: number, bx: number, by: number) => {
    const dx = Math.abs(bx - ax), dy = Math.abs(by - ay), sx = ax < bx ? 1 : -1, sy = ay < by ? 1 : -1;
    let x = ax, y = ay, err = dx - dy, steps = 0;
    while (true) {
      if (!gPass[x * G_N + y]) return false;
      if (x === bx && y === by) return true;
      if (++steps > 500) return false;
      const px = x, py = y, e2 = err * 2;
      if (e2 > -dy) { err -= dy; x += sx; }
      if (e2 < dx) { err += dx; y += sy; }
      if (x !== px && y !== py && (!gPass[px * G_N + y] || !gPass[x * G_N + py])) return false;
    }
  };
  const gAstar = (from: { north_m: number; east_m: number }, to: { north_m: number; east_m: number }) => {
    const s = gSnap(from), g = gSnap(to);
    if (!s || !g) return null;
    const gScore = new Float64Array(G_N * G_N).fill(Infinity), came = new Int32Array(G_N * G_N).fill(-1), closed = new Uint8Array(G_N * G_N);
    const startId = s.ix * G_N + s.iy, goalId = g.ix * G_N + g.iy;
    gScore[startId] = 0;
    const heap = new MinHeap();
    const heur = (ax: number, ay: number, bx: number, by: number) => Math.hypot(ax - bx, ay - by) * G_CELL;
    heap.push([heur(s.ix, s.iy, g.ix, g.iy), startId]);
    const dirs = [[-1, 0, 1], [1, 0, 1], [0, -1, 1], [0, 1, 1], [-1, -1, 1.4142], [-1, 1, 1.4142], [1, -1, 1.4142], [1, 1, 1.4142]];
    let found = false;
    while (heap.a.length) {
      const cur = heap.pop()!, id = cur[1];
      if (closed[id]) continue;
      if (id === goalId) { found = true; break; }
      closed[id] = 1;
      const ix = Math.floor(id / G_N), iy = id % G_N;
      for (const [dx, dy, w] of dirs) {
        const nx = ix + dx, ny = iy + dy;
        if (nx < 1 || ny < 1 || nx >= G_N - 1 || ny >= G_N - 1) continue;
        const nid = nx * G_N + ny;
        if (!gPass[nid] || closed[nid]) continue;
        if (dx !== 0 && dy !== 0 && (!gPass[ix * G_N + ny] || !gPass[nx * G_N + iy])) continue;
        const ng = gScore[id] + w * G_CELL;
        if (ng < gScore[nid]) { gScore[nid] = ng; came[nid] = id; heap.push([ng + heur(nx, ny, g.ix, g.iy), nid]); }
      }
    }
    if (!found) return null;
    const raw: Array<{ north_m: number; east_m: number }> = [];
    for (let k = goalId; k >= 0; k = came[k]) { raw.push({ north_m: -G_HALF + Math.floor(k / G_N) * G_CELL, east_m: -G_HALF + (k % G_N) * G_CELL }); if (k === startId) break; }
    raw.reverse();
    if (!raw.length) return null;
    const rawIds: number[] = [];
    for (let k = goalId; k >= 0; k = came[k]) { rawIds.push(k); if (k === startId) break; }
    rawIds.reverse();
    // Grid-based line-of-sight simplification (microseconds per segment, no polygon scans)
    const simpIds: number[] = [rawIds[0]];
    let i = 0;
    while (i < rawIds.length - 1) {
      let j = rawIds.length - 1;
      for (; j > i + 1; j--) {
        if (gLos(Math.floor(rawIds[i] / G_N), rawIds[i] % G_N, Math.floor(rawIds[j] / G_N), rawIds[j] % G_N)) break;
      }
      simpIds.push(rawIds[j]); i = j;
    }
    const simp: Array<{ north_m: number; east_m: number }> = simpIds.map((id) => ({ north_m: -G_HALF + Math.floor(id / G_N) * G_CELL, east_m: -G_HALF + (id % G_N) * G_CELL }));
    simp[0] = { ...from }; simp[simp.length - 1] = { ...to };
    return simp;
  };

  let astarCalls = 0;
  let best: { startPt: { north_m: number; east_m: number }; wps: Array<{ north_m: number; east_m: number }>; names: string[]; originName: string; destName: string; originLabel: string; seamarksCount: number; totalLen: number; minC: number; legDist: number[]; legClear: number[]; score: number } | null = null;

  for (let attempt = 0; attempt < 24; attempt++) {
    // 1) Destination first: real named seamark (lighthouse / buoy / anchorage) strongly preferred when enabled.
    const wantSeamarkDest = preferSeamarks && seamarkNodes.length >= 2 && rnd() < 0.82;
    const destNode: VoyageNode | null = wantSeamarkDest
      ? seamarkNodes[Math.floor(rnd() * seamarkNodes.length)]
      : wPick(seamarkNodes.length ? seamarkNodes : waterNodes, []);
    if (!destNode) break;

    // 2) Origin: another real seamark (preferred, open water >= 200 m, away from chart edge) or a deep-water node.
    const originSeamarks = seamarkNodes.filter((n) =>
      n !== destNode && distPts(n.pt, destNode.pt) >= 500 && Math.hypot(n.pt.north_m, n.pt.east_m) <= 1900 &&
      minLandClearance(n.pt, polys, true) >= 200);
    const originWaters = waterNodes.filter((n) => distPts(n.pt, destNode.pt) >= 500);
    const openWaters = originWaters.filter((n) => minLandClearance(n.pt, polys, true) >= 150);
    let originNode: VoyageNode | null = null;
    if (originSeamarks.length && (rnd() < 0.85 || !originWaters.length)) originNode = wPick(originSeamarks, []);
    else originNode = wPick(openWaters.length ? openWaters : originWaters, []);
    if (!originNode) continue;

    const straightD = distPts(originNode.pt, destNode.pt);
    if (straightD < cfg.minTotal * 0.5 || straightD > cfg.maxTotal * 1.05) continue;

    // 3) Intermediate via nodes placed along the origin→destination corridor, preferring real seamarks nearby.
    const hopCount = Math.round(straightD / cfg.hopTarget);
    const nVia = Math.max(cfg.viaRange[0], Math.min(cfg.viaRange[1], hopCount - 1 + (rnd() < 0.35 ? 1 : 0)));
    const chain: VoyageNode[] = [originNode];
    const usedNodes: VoyageNode[] = [originNode, destNode];
    const dn = destNode.pt.north_m - originNode.pt.north_m, de = destNode.pt.east_m - originNode.pt.east_m;
    const lenD = Math.hypot(dn, de) || 1;
    const perpN = -de / lenD, perpE = dn / lenD;
    for (let k = 1; k <= nVia; k++) {
      const t = k / (nVia + 1);
      const jitter = (rnd() - 0.5) * Math.min(scale === 'long' ? 950 : 560, straightD * (scale === 'long' ? 0.36 : 0.24));
      const ideal = {
        north_m: originNode.pt.north_m + dn * t + perpN * jitter,
        east_m: originNode.pt.east_m + de * t + perpE * jitter,
      };
      const prev = chain[chain.length - 1];
      const validVia = (n: VoyageNode) =>
        !usedNodes.includes(n) && distPts(n.pt, prev.pt) >= 240 && distPts(n.pt, destNode.pt) >= 230 &&
        Math.hypot(n.pt.north_m, n.pt.east_m) <= MAX_NODE_R;
      let pick: VoyageNode | null = null;
      const nearSeamarks = seamarkNodes.filter((n) => validVia(n) && distPts(n.pt, ideal) <= 620);
      if (nearSeamarks.length && rnd() < (preferSeamarks ? 0.78 : 0.3)) {
        pick = nearSeamarks[Math.floor(rnd() * nearSeamarks.length)];
      }
      if (!pick) {
        const nearWater = waterNodes.filter((n) => validVia(n) && distPts(n.pt, ideal) <= 620);
        if (nearWater.length) pick = nearWater.reduce((a, b) => (distPts(a.pt, ideal) <= distPts(b.pt, ideal) ? a : b));
      }
      if (!pick) {
        const safe = safePointNear(ideal, 80);
        if (safe) {
          const cand: VoyageNode = { pt: safe, name: '深水航道点', isSeamark: false };
          if (validVia(cand) && distPts(cand.pt, ideal) <= 700) pick = cand;
        }
      }
      if (!pick) break;
      chain.push(pick); usedNodes.push(pick);
    }
    if (chain.length < 2) continue;
    const fullChain = [...chain, destNode];

    // Straight-hop sanity check before spending A* calls
    let straightSum = 0, hopOk = true;
    const maxHop = Math.max(cfg.hopTarget * 2.0, 1900);
    for (let k = 1; k < fullChain.length; k++) {
      const d = distPts(fullChain[k - 1].pt, fullChain[k].pt);
      straightSum += d;
      if (d < 180 || d > maxHop) { hopOk = false; break; }
    }
    if (!hopOk || straightSum < cfg.minTotal * 0.45 || straightSum > cfg.maxTotal * 1.35) continue;

    // Plan each leg (fast LOS shortcut when corridor is already clear)
    const pts: Array<{ north_m: number; east_m: number }> = [];
    const anchorLabelByIdx = new Map<number, string>();
    let anchorIdx = 0;
    anchorLabelByIdx.set(0, fullChain[0].name === '深水航道点' ? '起航水域 A' : `${fullChain[0].name}`);
    for (let k = 1; k < fullChain.length; k++) {
      const a = fullChain[k - 1].pt, b = fullChain[k].pt;
      let seg: Array<{ north_m: number; east_m: number }> | null = null;
      if (segmentClearance(a, b, polys, 22) >= 70) seg = [a, b];
      else { astarCalls++; seg = gAstar(a, b); }
      if (!seg || seg.length < 2) { pts.length = 0; break; }
      const startJ = k === 1 ? 0 : 1;
      for (let j = startJ; j < seg.length; j++) {
        const pt = { north_m: Number(seg[j].north_m.toFixed(1)), east_m: Number(seg[j].east_m.toFixed(1)) };
        if (pts.length && distPts(pts[pts.length - 1], pt) < 60 && !(k === fullChain.length - 1 && j === seg.length - 1)) continue;
        pts.push(pt);
      }
      anchorIdx = pts.length - 1;
      anchorLabelByIdx.set(anchorIdx, fullChain[k].name === '深水航道点' ? '' : fullChain[k].name);
    }
    if (pts.length < 3 || anchorIdx !== pts.length - 1) continue;

    // Build waypoints (everything after origin start) and aligned human-readable labels
    const startPt = pts[0];
    const wps: Array<{ north_m: number; east_m: number }> = [];
    const names: string[] = [];
    let turnCounter = 0, seamarksCount = 0;
    for (let i = 1; i < pts.length; i++) {
      if (wps.length && distPts(wps[wps.length - 1], pts[i]) < 150 && i < pts.length - 1) continue;
      wps.push(pts[i]);
      const isLast = i === pts.length - 1;
      const lbl = anchorLabelByIdx.get(i) || (isLast ? '目的地深水点' : `转向航点 ${++turnCounter}`);
      names.push(lbl);
      if (seamarkNodes.some((n) => n.name === lbl)) seamarksCount++;
    }
    if (wps.length < 2 || wps.length > 11) continue;
    if (originNode.isSeamark) seamarksCount++; // count origin harbour/seamark node too
    const originLabel = originNode.name === '深水航道点' ? '起航水域 A' : `${originNode.name} 起航点`;

    // Candidate screening: corridor clearance & total length only (speed profile / per-leg detail computed once for the winner)
    const legDist: number[] = [];
    const legClear: number[] = [];
    let minC = minLandClearance(startPt, polys, true);
    let totalLen = 0;
    let prevPt = startPt;
    for (let i = 0; i < wps.length; i++) {
      const b = wps[i];
      const d = distPts(prevPt, b);
      const lc = segmentClearance(prevPt, b, polys, 22);
      minC = Math.min(minC, lc);
      totalLen += d;
      legDist.push(d); legClear.push(lc);
      prevPt = b;
    }
    if (minC < 56 || totalLen < cfg.minTotal * 0.65 || totalLen > cfg.maxTotal * 1.45) continue;

    const turnPenalty = (() => {
      let p = 0;
      const seq = [startPt, ...wps];
      for (let i = 1; i < seq.length - 1; i++) {
        const h1 = Math.atan2(seq[i].east_m - seq[i - 1].east_m, seq[i].north_m - seq[i - 1].north_m);
        const h2 = Math.atan2(seq[i + 1].east_m - seq[i].east_m, seq[i + 1].north_m - seq[i].north_m);
        const tDeg = Math.abs(((h2 - h1 + Math.PI * 3) % (Math.PI * 2)) - Math.PI) * 180 / Math.PI;
        p += Math.max(0, tDeg - 60) * 1.1;
      }
      return p;
    })();
    const score = minC * 2.5 + seamarksCount * (preferSeamarks ? 95 : 40) - Math.abs(totalLen - cfg.targetLen) * 0.25 - turnPenalty - Math.abs(wps.length - cfg.desiredWps) * 45;
    if (!best || score > best.score) {
      best = {
        startPt, wps, names, originName: originNode.name === '深水航道点' ? '随机起航水域' : originNode.name,
        destName: destNode.name === '深水航道点' ? '随机目的地水域' : destNode.name, originLabel,
        seamarksCount, totalLen, minC, legDist, legClear, score,
      };
    }
    const wantWps = scale === 'short' ? 2 : 4;
    const destNamed = best ? best.destName !== '随机目的地水域' : false;
    if (attempt >= 5 && best && best.seamarksCount >= (preferSeamarks ? 2 : 1) && best.minC >= 72 && best.wps.length >= wantWps && (!preferSeamarks || destNamed) && astarCalls < 16) break;
  }

  if (!best) return null;
  const legSpeeds = computeLegSpeedProfile(best.startPt, best.wps, polys);
  const legs: VoyagePlanLeg[] = [];
  let etaSec = 0, prevPt = best.startPt, prevName = best.originLabel;
  for (let i = 0; i < best.wps.length; i++) {
    const spd = legSpeeds[i] ?? 4.0;
    const d = best.legDist[i] ?? 0;
    etaSec += d / Math.max(0.6, spd);
    legs.push({
      index: i + 1, from_name: prevName, to_name: best.names[i], distance_m: Math.round(d),
      cruise_speed_ms: spd, min_clearance_m: Number((best.legClear[i] ?? 0).toFixed(1)),
    });
    prevPt = best.wps[i]; prevName = best.names[i];
  }
  void prevPt;
  return {
    start: {
      north_m: Number(best.startPt.north_m.toFixed(2)), east_m: Number(best.startPt.east_m.toFixed(2)),
      heading_rad: nedVectorToHeading(best.wps[0].north_m - best.startPt.north_m, best.wps[0].east_m - best.startPt.east_m),
    },
    waypoints: best.wps, lengthM: Math.round(best.totalLen), minClearanceM: Number(best.minC.toFixed(1)),
    speedProfile: legSpeeds,
    plan: {
      seed, scale, origin_name: best.originName, dest_name: best.destName, origin_label: best.originLabel,
      waypoint_names: best.names, total_distance_km: Number((best.totalLen / 1000).toFixed(2)),
      eta_min: Number((etaSec / 60).toFixed(1)), min_clearance_m: Number(best.minC.toFixed(1)), via_seamarks_count: best.seamarksCount,
      legs, planner: '海图网格 A* + 真实灯浮/锚地节点 + 净距/曲率/航速优化',
    },
  };
}

export function buildRealChartScenario(
  bundle: CuratedChartBundle,
  seed = 20261228,
  opts?: { simTraffic?: boolean; voyageScale?: VoyageScale; preferSeamarks?: boolean },
) {
  const radiusM = Math.min(2000, bundle.radius_km * 1000 - 50);
  const { landPolys, seamarks } = cachedPolygonizeChartBundle(bundle, radiusM);
  const voyageScale: VoyageScale = opts?.voyageScale ?? 'normal';
  const preferSeamarks = opts?.preferSeamarks ?? true;
  const aiRoute = planAiVoyagePlan(landPolys, seamarks, seed, { scale: voyageScale, preferSeamarks });
  const fb = !aiRoute ? planWaterRoute(landPolys, seed) : null;
  if (!aiRoute && !fb) throw new Error(`No navigable water route found in chart area ${bundle.id}`);
  const routeStart = aiRoute ? aiRoute.start : fb!.start;
  const routeWps = aiRoute ? aiRoute.waypoints : fb!.waypoints;
  const routeLenM = aiRoute ? aiRoute.lengthM : fb!.lengthM;
  const speedProfile = aiRoute ? aiRoute.speedProfile : computeLegSpeedProfile(routeStart, routeWps, landPolys);
  let voyagePlan: AiVoyagePlanInfo;
  if (aiRoute) voyagePlan = aiRoute.plan;
  else {
    const names = routeWps.map((_, i) => (i === routeWps.length - 1 ? '水道终点水域' : `水道转向航点 ${i + 1}`));
    const legs: VoyagePlanLeg[] = [];
    let prev: { north_m: number; east_m: number } = routeStart, prevName = '水道起航点', etaSec = 0, total = 0, minC = Infinity;
    routeWps.forEach((w, i) => {
      const d = distPts(prev, w), lc = segmentClearance(prev, w, landPolys, 16);
      minC = Math.min(minC, lc); total += d; etaSec += d / Math.max(0.6, speedProfile[i] || 4);
      legs.push({ index: i + 1, from_name: prevName, to_name: names[i], distance_m: Math.round(d), cruise_speed_ms: speedProfile[i] || 4, min_clearance_m: Number(lc.toFixed(1)) });
      prev = w; prevName = names[i];
    });
    voyagePlan = {
      seed, scale: voyageScale, origin_name: '水道起航水域', dest_name: '水道终点水域', origin_label: '水道起航点',
      waypoint_names: names, total_distance_km: Number((total / 1000).toFixed(2)), eta_min: Number((etaSec / 60).toFixed(1)),
      min_clearance_m: Number(minC.toFixed(1)), via_seamarks_count: 0, legs, planner: '海图网格 A* 水道航线规划（兜底）',
    };
  }

  const no_go_zones = landPolys.map((p) => ({
    id: p.id, name: p.name, vertices: p.vertices.map((v) => ({ north_m: Number(v.north_m.toFixed(2)), east_m: Number(v.east_m.toFixed(2)) })),
    chart_kind: p.chart_kind, height_m: p.height_m, solid: p.solid, is_chart_obstacle: true,
  }));

  // Simulated waterway-shuttle traffic: waypoints [A, B, A] with both legs verified clear of land.
  // USV cloneTargets requires t.waypoints array and stepTargets advances wp_index along waypoints.
  const targets: any[] = [];
  if (opts?.simTraffic !== false) {
    const anchors = [routeStart, ...routeWps];
    const candidates: Array<{ a: { north_m: number; east_m: number }; b: { north_m: number; east_m: number } }> = [];
    for (const anchor of anchors) {
      for (let ring = 140; ring <= 320; ring += 90) {
        for (let a = 0; a < 8; a++) {
          const ang = (a / 8) * Math.PI * 2 + (seed % 17) * 0.05;
          const p1 = { north_m: anchor.north_m + Math.cos(ang) * ring * 0.5, east_m: anchor.east_m + Math.sin(ang) * ring * 0.5 };
          const p2 = { north_m: anchor.north_m - Math.cos(ang) * ring * 0.5, east_m: anchor.east_m - Math.sin(ang) * ring * 0.5 };
          const len = Math.hypot(p2.north_m - p1.north_m, p2.east_m - p1.east_m);
          if (len < 160 || len > 700) continue;
          if (Math.hypot(p1.north_m - routeStart.north_m, p1.east_m - routeStart.east_m) < 220) continue;
          if (Math.hypot(p2.north_m - routeStart.north_m, p2.east_m - routeStart.east_m) < 220) continue;
          if (minLandClearance(p1, landPolys, true) < 80 || minLandClearance(p2, landPolys, true) < 80) continue;
          if (segmentClearance(p1, p2, landPolys, 12) < 70) continue;
          candidates.push({ a: p1, b: p2 });
        }
      }
    }
    const stride = Math.max(1, Math.floor(candidates.length / 7));
    const picked: typeof candidates = [];
    for (let i = seed % Math.max(1, stride); i < candidates.length && picked.length < 8; i += stride) picked.push(candidates[i]);
    for (let k = 0; k < Math.min(2, picked.length); k++) {
      const { a, b } = picked[(k * 3) % picked.length];
      const hRad = Math.atan2(b.east_m - a.east_m, b.north_m - a.north_m) + 2 * Math.PI;
      targets.push({
        id: `sim-traffic-${seed}-${k}`, name: k === 0 ? '仿真货船(水道往返)' : '仿真渔船(水道往返)',
        kind: k === 0 ? 'cargo' : 'wooden_fishing', behavior: 'waypoint',
        north_m: Number(a.north_m.toFixed(2)), east_m: Number(a.east_m.toFixed(2)),
        heading_rad: hRad % (Math.PI * 2), speed_ms: k === 0 ? 3.0 : 1.8,
        waypoints: [a, b, a].map((p) => ({ north_m: Number(p.north_m.toFixed(2)), east_m: Number(p.east_m.toFixed(2)) })),
        wp_index: 0, safety_radius_m: k === 0 ? 32 : 18,
        length_m: k === 0 ? 42 : 16, beam_m: k === 0 ? 10 : 5, ais_active: true, mmsi: 413990000 + (seed % 900) + k,
        engaged_fishing: k === 1, nav_status: k === 0 ? 0 : 7, radar_rcs: k === 0 ? 25 : 6, radar_echo_strength: 0.8,
        radar_clutter_spread_m: 3, radar_intermittent: false,
      });
    }
  }

  const env = createInitialEnv({
    wind_speed_ms: 3.2, wind_dir_rad: 0.8, wind_gust_ms: 4.5,
    current_speed_ms: 0.25, current_dir_rad: 2.1, current_var_amp_ms: 0.03, wave_hs_m: 0.45, wave_period_s: 5.2,
  } as any);

  return {
    id: `chart-${bundle.id}-${seed}`,
    name: `真实海图 · ${bundle.name}`,
    category: 'R4_narrow_channel',
    family: 'open_seamap_chart',
    description: `接入 OpenSeaMap 真实电子海图与 OSM 矢量岛礁（${bundle.name}），AI 航次规划：${voyagePlan.origin_name} → ${voyagePlan.dest_name}（${voyagePlan.total_distance_km} km / ${voyagePlan.waypoint_names.length + 1} 点 / 最小净距 ${voyagePlan.min_clearance_m} m）；AIS 可接 Pelyr 实时船位。`,
    model: 'nomoto',
    env,
    duration_s: 540,
    target_speed_ms: 4.0,
    origin: { ...bundle.center },
    ownship_init: { north_m: Number(routeStart.north_m.toFixed(2)), east_m: Number(routeStart.east_m.toFixed(2)), heading_rad: routeStart.heading_rad, speed_ms: 3.2 },
    waypoints: routeWps,
    targets,
    no_go_zones,
    scheduled_faults: [],
    pass_criteria: { min_cpa_m: 40, max_xte_m: 220, require_no_collision: true, require_no_fence_breach: true },
    chart_meta: {
      area_id: bundle.id, area_name: bundle.name, center: bundle.center, radius_km: bundle.radius_km,
      source: bundle.source, attribution: bundle.attribution, fetched_at: bundle.fetched_at,
      land_poly_count: landPolys.length, seamark_count: seamarks.length, seamarks,
      route_length_m: routeLenM, route_seed: seed, synthetic_traffic_count: targets.length,
      leg_speed_profile_ms: speedProfile, voyage_plan: voyagePlan, voyage_scale: voyageScale, prefer_seamarks: preferSeamarks,
    },
  } as any;
}
