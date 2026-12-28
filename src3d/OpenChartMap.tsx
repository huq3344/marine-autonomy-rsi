/**
 * Interactive 2D real nautical chart (OpenSeaMap raster + OSM vector shoreline + live AIS).
 * Lives entirely in our own src3d/ wrapper — USV Sim Lab files are untouched.
 *
 * - Base tiles:    https://t2.openseamap.org/tile/{z}/{x}/{y}.png
 * - Seamark tiles: https://tiles.openseamap.org/seamark/{z}/{x}/{y}.png
 * Both fetched through same-origin Cloudflare cache proxy /api/chart/tile/... first,
 * with direct OpenSeaMap fallback. North is always up; Web-Mercator alignment is exact.
 */
import React, { useCallback, useEffect, useRef, useState } from 'react';

const DEG2RAD = Math.PI / 180;
const RAD2DEG = 180 / Math.PI;
const R_EARTH = 6378137.0;
const E_FLAT_E2 = 0.0066943799901413165;

export interface OpenChartOrigin { lat_deg: number; lon_deg: number; alt_m?: number }
interface NedPt { north_m: number; east_m: number }
export interface OpenChartZone {
  id: string; name?: string; vertices: NedPt[];
  chart_kind?: string; is_chart_obstacle?: boolean; solid?: boolean;
}
export interface OpenChartSeamark {
  id?: string | number; type?: string; name?: string; colour?: string;
  north_m: number; east_m: number; lat?: number; lon?: number;
}
export interface RealAisMapItem {
  mmsi: number; name?: string; lat?: number; lon?: number;
  disp_lat: number; disp_lon: number;
  sog_ms: number; cog_deg: number; heading_deg?: number;
  age_s: number; is_dr: boolean; is_fishing?: boolean; length_m?: number;
}

export interface OpenChartMapProps {
  origin: OpenChartOrigin;
  ownship: { north_m: number; east_m: number; heading_rad?: number; cog_rad?: number; sog_ms?: number };
  waypoints: NedPt[];
  noGoZones: OpenChartZone[];
  ownTrail?: NedPt[];
  seamarks?: OpenChartSeamark[];
  realAis?: RealAisMapItem[];
  simTargets?: Array<{ id: string; north_m: number; east_m: number; heading_rad?: number; cog_rad?: number; speed_ms?: number }>;
  activeWpIndex?: number;
  areaName?: string;
  aisStatusText?: string;
  aisState?: string;
  showTrail?: boolean;
  showPredictor?: boolean;
}

interface TileEntry {
  img: HTMLImageElement;
  state: 'loading' | 'ok' | 'error';
  triedFallback: boolean;
  timer?: ReturnType<typeof setTimeout>;
}

interface ViewState { lat: number; lon: number; z: number }

function clamp(v: number, a: number, b: number) { return Math.max(a, Math.min(b, v)); }

function projectMerc(lat: number, lon: number, z: number): { x: number; y: number } {
  const size = 256 * 2 ** z;
  const sinLat = Math.sin(clamp(lat, -85.0511, 85.0511) * DEG2RAD);
  return {
    x: ((lon + 180) / 360) * size,
    y: (0.5 - Math.log((1 + sinLat) / (1 - sinLat)) / (4 * Math.PI)) * size,
  };
}

function unprojectMerc(x: number, y: number, z: number): { lat: number; lon: number } {
  const size = 256 * 2 ** z;
  const lon = (x / size) * 360 - 180;
  const n = Math.PI - (2 * Math.PI * y) / size;
  const lat = RAD2DEG * Math.atan(0.5 * (Math.exp(n) - Math.exp(-n)));
  return { lat, lon };
}

function mPerPxAt(lat: number, z: number): number {
  return (2 * Math.PI * R_EARTH * Math.cos(lat * DEG2RAD)) / (256 * 2 ** z);
}

/** Exact inverse of local NED -> WGS84 using WGS-84 radii of curvature (matches USV coords.ts). */
function nedToWgs(north_m: number, east_m: number, origin: OpenChartOrigin): { lat: number; lon: number } {
  const lat0 = origin.lat_deg * DEG2RAD;
  const sinLat = Math.sin(lat0);
  const denom = Math.sqrt(1 - E_FLAT_E2 * sinLat * sinLat);
  const rn = R_EARTH / denom;
  const rm = (R_EARTH * (1 - E_FLAT_E2)) / (denom * denom * denom);
  return {
    lat: origin.lat_deg + (north_m / rm) * RAD2DEG,
    lon: origin.lon_deg + (east_m / (rn * Math.cos(lat0))) * RAD2DEG,
  };
}

function tileUpstreamUrl(layer: 'base' | 'seamark', z: number, x: number, y: number): string {
  return layer === 'base'
    ? `https://t2.openseamap.org/tile/${z}/${x}/${y}.png`
    : `https://tiles.openseamap.org/seamark/${z}/${x}/${y}.png`;
}

export function OpenChartMap(props: OpenChartMapProps) {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const hostRef = useRef<HTMLDivElement>(null);
  const propsRef = useRef(props);
  propsRef.current = props;

  const originKey = `${props.origin.lat_deg.toFixed(4)},${props.origin.lon_deg.toFixed(4)}`;
  const [view, setView] = useState<ViewState>(() => ({ lat: props.origin.lat_deg, lon: props.origin.lon_deg, z: 14 }));
  const viewRef = useRef(view);
  viewRef.current = view;

  const [followOwn, setFollowOwn] = useState(false);
  const followRef = useRef(followOwn);
  followRef.current = followOwn;

  const [showSeamarks, setShowSeamarks] = useState(true);
  const [showVector, setShowVector] = useState(true);
  const [showSim, setShowSim] = useState(false);
  const [showLabels, setShowLabels] = useState(true);
  const optsRef = useRef({ showSeamarks, showVector, showSim, showLabels });
  optsRef.current = { showSeamarks, showVector, showSim, showLabels };

  const [cursorCoord, setCursorCoord] = useState<{ lat: number; lon: number } | null>(null);
  const [tileStatText, setTileStatText] = useState('瓦片加载中…');
  const tileStatRef = useRef('');
  const tileCache = useRef<Map<string, TileEntry>>(new Map());
  const sizeRef = useRef({ w: 800, h: 600 });
  const dragRef = useRef<{ active: boolean; sx: number; sy: number; startX: number; startY: number }>({
    active: false, sx: 0, sy: 0, startX: 0, startY: 0,
  });
  const rafRef = useRef<number | null>(null);

  // Reset view when chart area origin changes
  useEffect(() => {
    setFollowOwn(false);
    setView({ lat: props.origin.lat_deg, lon: props.origin.lon_deg, z: 14 });
  }, [originKey]);

  const getTile = useCallback((layer: 'base' | 'seamark', z: number, x: number, y: number): TileEntry => {
    const maxTile = 2 ** z;
    const wx = ((x % maxTile) + maxTile) % maxTile;
    const key = `${layer}/${z}/${wx}/${y}`;
    const cache = tileCache.current;
    const hit = cache.get(key);
    if (hit) return hit;
    const entry: TileEntry = { img: new Image(), state: 'loading', triedFallback: false };
    entry.img.crossOrigin = 'anonymous';
    const clearTimer = () => { if (entry.timer) { clearTimeout(entry.timer); entry.timer = undefined; } };
    const armTimer = (ms: number) => {
      clearTimer();
      entry.timer = setTimeout(() => {
        if (entry.state !== 'loading') return;
        if (!entry.triedFallback) {
          entry.triedFallback = true;
          entry.img.src = tileUpstreamUrl(layer, z, wx, y);
          armTimer(10000);
        } else {
          entry.state = 'error';
          scheduleDraw();
        }
      }, ms);
    };
    entry.img.onload = () => {
      clearTimer();
      entry.state = 'ok';
      scheduleDraw();
    };
    entry.img.onerror = () => {
      clearTimer();
      if (!entry.triedFallback && entry.state === 'loading') {
        entry.triedFallback = true;
        entry.img.src = tileUpstreamUrl(layer, z, wx, y);
        armTimer(10000);
      } else {
        entry.state = 'error';
        scheduleDraw();
      }
    };
    armTimer(12000);
    entry.img.src = `/api/chart/tile/${layer}/${z}/${wx}/${y}.png`;
    cache.set(key, entry);
    // Bound cache to ~600 tiles (oldest inserted first)
    if (cache.size > 600) {
      const firstKey = cache.keys().next().value;
      if (firstKey && firstKey !== key) cache.delete(firstKey);
    }
    return entry;
  }, []);

  const draw = useCallback(() => {
    const canvas = canvasRef.current;
    const host = hostRef.current;
    if (!canvas || !host) return;
    const rect = host.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(100, rect.width), h = Math.max(100, rect.height);
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
      canvas.width = Math.round(w * dpr);
      canvas.height = Math.round(h * dpr);
    }
    sizeRef.current = { w, h };
    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    const p = propsRef.current;
    const opts = optsRef.current;
    const vw = viewRef.current;
    if (followRef.current) {
      const ownW = nedToWgs(p.ownship.north_m, p.ownship.east_m, p.origin);
      vw.lat = ownW.lat; vw.lon = ownW.lon;
    }

    const z = clamp(Math.round(vw.z), 11, 17);
    const centerPx = projectMerc(vw.lat, vw.lon, z);
    const leftPx = centerPx.x - w / 2, topPx = centerPx.y - h / 2;
    const toScreen = (lat: number, lon: number) => {
      const q = projectMerc(lat, lon, z);
      return { x: q.x - leftPx, y: q.y - topPx };
    };
    const nedScreen = (pt: NedPt) => {
      const wgs = nedToWgs(pt.north_m, pt.east_m, p.origin);
      return toScreen(wgs.lat, wgs.lon);
    };

    // Sea background (OpenSeaMap water tone while tiles stream)
    ctx.fillStyle = '#b7d7e5';
    ctx.fillRect(0, 0, w, h);

    const tx0 = Math.floor(leftPx / 256) - 1, tx1 = Math.floor((leftPx + w) / 256) + 1;
    const ty0 = Math.max(0, Math.floor(topPx / 256) - 1), ty1 = Math.min(2 ** z - 1, Math.floor((topPx + h) / 256) + 1);

    let okCnt = 0, errCnt = 0, loadCnt = 0;
    const drawLayer = (layer: 'base' | 'seamark', alpha: number) => {
      ctx.save();
      ctx.globalAlpha = alpha;
      for (let ty = ty0; ty <= ty1; ty++) {
        for (let tx = tx0; tx <= tx1; tx++) {
          const e = getTile(layer, z, tx, ty);
          if (e.state === 'ok') {
            ctx.drawImage(e.img, Math.floor(tx * 256 - leftPx), Math.floor(ty * 256 - topPx), 257, 257);
          }
        }
      }
      ctx.restore();
    };
    drawLayer('base', 1);

    // Count stats across visible tiles of both layers
    for (let ty = ty0; ty <= ty1; ty++) {
      for (let tx = tx0; tx <= tx1; tx++) {
        for (const layer of ['base', 'seamark'] as const) {
          const e = getTile(layer, z, tx, ty);
          if (e.state === 'ok') okCnt++;
          else if (e.state === 'error') errCnt++;
          else loadCnt++;
        }
      }
    }

    // Vector obstacle outlines (exact geometry sent to Rust no_go_zones)
    if (opts.showVector) {
      for (const zone of p.noGoZones || []) {
        if (!Array.isArray(zone.vertices) || zone.vertices.length < 3) continue;
        const kind = zone.chart_kind || 'land';
        ctx.beginPath();
        zone.vertices.forEach((v, i) => {
          const s = nedScreen(v);
          if (i === 0) ctx.moveTo(s.x, s.y); else ctx.lineTo(s.x, s.y);
        });
        ctx.closePath();
        if (kind === 'shoal') {
          ctx.fillStyle = 'rgba(20,184,166,0.12)';
          ctx.fill();
          ctx.strokeStyle = '#0d9488';
          ctx.lineWidth = 1.4;
          ctx.setLineDash([5, 4]);
          ctx.stroke();
          ctx.setLineDash([]);
        } else if (kind === 'reef') {
          ctx.fillStyle = 'rgba(249,115,22,0.22)';
          ctx.fill();
          ctx.strokeStyle = '#ea580c';
          ctx.lineWidth = 1.8;
          ctx.stroke();
        } else {
          // Translucent highlight + strong amber outline so user can verify alignment with raster land
          ctx.fillStyle = 'rgba(250,204,21,0.10)';
          ctx.fill();
          ctx.strokeStyle = '#d97706';
          ctx.lineWidth = 1.6;
          ctx.stroke();
        }
      }
    }

    // Seamark raster overlay on top of base & vector outlines
    if (opts.showSeamarks) drawLayer('seamark', 0.92);

    // Planned route polyline + waypoints
    const ownXY = nedScreen({ north_m: p.ownship.north_m, east_m: p.ownship.east_m });
    if (Array.isArray(p.waypoints) && p.waypoints.length > 0) {
      ctx.save();
      ctx.beginPath();
      ctx.moveTo(ownXY.x, ownXY.y);
      p.waypoints.forEach((wp) => {
        const s = nedScreen(wp);
        ctx.lineTo(s.x, s.y);
      });
      ctx.strokeStyle = 'rgba(255,255,255,0.85)';
      ctx.lineWidth = 4;
      ctx.stroke();
      ctx.strokeStyle = '#7c3aed';
      ctx.lineWidth = 2.2;
      ctx.setLineDash([8, 5]);
      ctx.stroke();
      ctx.setLineDash([]);

      p.waypoints.forEach((wp, i) => {
        const s = nedScreen(wp);
        const active = i === (p.activeWpIndex ?? 0);
        const passed = i < (p.activeWpIndex ?? 0);
        ctx.beginPath();
        ctx.arc(s.x, s.y, active ? 8 : 6, 0, Math.PI * 2);
        ctx.fillStyle = active ? '#f59e0b' : passed ? '#94a3b8' : '#ffffff';
        ctx.fill();
        ctx.strokeStyle = active ? '#92400e' : '#7c3aed';
        ctx.lineWidth = 2;
        ctx.stroke();
        if (opts.showLabels) {
          ctx.font = 'bold 10px ui-monospace, monospace';
          ctx.fillStyle = '#4c1d95';
          ctx.strokeStyle = 'rgba(255,255,255,0.9)';
          ctx.lineWidth = 3;
          const txt = `WP${i + 1}`;
          ctx.strokeText(txt, s.x + 9, s.y - 6);
          ctx.fillText(txt, s.x + 9, s.y - 6);
        }
      });
      ctx.restore();
    }

    // Own trail
    if (opts.showTrail && Array.isArray(p.ownTrail) && p.ownTrail.length > 1) {
      ctx.save();
      ctx.beginPath();
      p.ownTrail.forEach((pt, i) => {
        const s = nedScreen(pt);
        if (i === 0) ctx.moveTo(s.x, s.y); else ctx.lineTo(s.x, s.y);
      });
      ctx.strokeStyle = '#0284c7';
      ctx.lineWidth = 2;
      ctx.stroke();
      ctx.restore();
    }

    // Simulated traffic (optional, distinct blue circles)
    if (opts.showSim && Array.isArray(p.simTargets)) {
      for (const t of p.simTargets) {
        const s = nedScreen({ north_m: t.north_m, east_m: t.east_m });
        ctx.save();
        ctx.translate(s.x, s.y);
        ctx.beginPath();
        ctx.arc(0, 0, 5, 0, Math.PI * 2);
        ctx.fillStyle = '#2563eb';
        ctx.fill();
        ctx.strokeStyle = '#fff';
        ctx.lineWidth = 1.5;
        ctx.stroke();
        ctx.restore();
      }
    }

    // Real AIS vessels (emerald arrows + 6-min COG predictor + name/speed/age labels)
    const aisList = Array.isArray(p.realAis) ? p.realAis : [];
    // Prioritize label rendering by distance to screen center
    const sortedAis = [...aisList].sort((a, b) => {
      const sa = toScreen(a.disp_lat, a.disp_lon), sb = toScreen(b.disp_lat, b.disp_lon);
      return Math.hypot(sa.x - w / 2, sa.y - h / 2) - Math.hypot(sb.x - w / 2, sb.y - h / 2);
    });
    let drawnLabels = 0;
    sortedAis.forEach((v) => {
      const s = toScreen(v.disp_lat, v.disp_lon);
      if (s.x < -80 || s.y < -80 || s.x > w + 80 || s.y > h + 80) return;
      const hdg = ((v.heading_deg ?? v.cog_deg) || 0) * DEG2RAD;
      const cog = (v.cog_deg || 0) * DEG2RAD;

      // 6-minute predicted track (360s * sog)
      if (v.sog_ms > 0.2 && opts.showPredictor) {
        const vecM = v.sog_ms * 360;
        const cosLat = Math.max(0.2, Math.cos(v.disp_lat * DEG2RAD));
        const end = toScreen(
          v.disp_lat + (Math.cos(cog) * vecM) / 111320,
          v.disp_lon + (Math.sin(cog) * vecM) / (111320 * cosLat),
        );
        ctx.save();
        ctx.beginPath();
        ctx.moveTo(s.x, s.y);
        ctx.lineTo(end.x, end.y);
        ctx.strokeStyle = v.is_dr ? 'rgba(217,119,6,0.85)' : 'rgba(5,150,105,0.9)';
        ctx.lineWidth = 1.6;
        ctx.setLineDash([4, 3]);
        ctx.stroke();
        ctx.restore();
      }

      ctx.save();
      ctx.translate(s.x, s.y);
      ctx.rotate(hdg);
      ctx.beginPath();
      ctx.moveTo(0, -11);
      ctx.lineTo(7, 8);
      ctx.lineTo(0, 4.5);
      ctx.lineTo(-7, 8);
      ctx.closePath();
      ctx.fillStyle = v.is_dr ? '#f59e0b' : v.is_fishing ? '#10b981' : '#059669';
      ctx.fill();
      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 1.8;
      ctx.stroke();
      ctx.restore();

      // DR dashed link back to last reported position
      if (v.is_dr && typeof v.lat === 'number' && typeof v.lon === 'number') {
        const rep = toScreen(v.lat, v.lon);
        if (Math.hypot(rep.x - s.x, rep.y - s.y) > 4) {
          ctx.save();
          ctx.beginPath();
          ctx.arc(rep.x, rep.y, 2.5, 0, Math.PI * 2);
          ctx.fillStyle = '#d97706';
          ctx.fill();
          ctx.setLineDash([2, 2]);
          ctx.strokeStyle = '#d97706';
          ctx.beginPath(); ctx.moveTo(rep.x, rep.y); ctx.lineTo(s.x, s.y); ctx.stroke();
          ctx.restore();
        }
      }

      if (opts.showLabels && drawnLabels < 24) {
        drawnLabels++;
        const name = (v.name || `MMSI ${v.mmsi}`).slice(0, 22);
        const kn = (v.sog_ms * 1.943844).toFixed(1);
        const line2 = `${kn} kn · ${v.age_s}s${v.is_dr ? ' DR' : ''}`;
        ctx.save();
        ctx.font = 'bold 11px system-ui, sans-serif';
        const tw = Math.max(ctx.measureText(name).width, ctx.measureText(line2).width) + 10;
        ctx.fillStyle = v.is_dr ? 'rgba(255,251,235,0.90)' : 'rgba(236,253,245,0.90)';
        ctx.fillRect(s.x + 10, s.y - 24, tw, 31);
        ctx.strokeStyle = v.is_dr ? '#d97706' : '#059669';
        ctx.lineWidth = 1;
        ctx.strokeRect(s.x + 10, s.y - 24, tw, 31);
        ctx.fillStyle = '#064e3b';
        ctx.fillText(name, s.x + 15, s.y - 12);
        ctx.font = '10px ui-monospace, monospace';
        ctx.fillText(line2, s.x + 15, s.y + 2);
        ctx.restore();
      }
    });

    // Vector seamarks when raster overlay is off (or subtle markers)
    if (!opts.showSeamarks && Array.isArray(p.seamarks)) {
      for (const sm of p.seamarks.slice(0, 60)) {
        const s = nedScreen({ north_m: sm.north_m, east_m: sm.east_m });
        const t = String(sm.type || '');
        ctx.fillStyle = t.includes('port') ? '#dc2626' : t.includes('starboard') ? '#16a34a' : '#eab308';
        ctx.beginPath(); ctx.arc(s.x, s.y, 4, 0, Math.PI * 2); ctx.fill();
        ctx.strokeStyle = '#111827'; ctx.lineWidth = 1; ctx.stroke();
      }
    }

    // Ownship symbol on top
    const hdgRad = p.ownship.heading_rad ?? 0;
    const cogRad = p.ownship.cog_rad ?? hdgRad;
    const sog = p.ownship.sog_ms ?? 0;
    if (opts.showPredictor && sog > 0.15) {
      const mDist = sog * 180; // 3 min
      const predW = nedToWgs(p.ownship.north_m + Math.cos(cogRad) * mDist, p.ownship.east_m + Math.sin(cogRad) * mDist, p.origin);
      const predS = toScreen(predW.lat, predW.lon);
      ctx.save();
      ctx.beginPath(); ctx.moveTo(ownXY.x, ownXY.y); ctx.lineTo(predS.x, predS.y);
      ctx.strokeStyle = '#0e7490'; ctx.lineWidth = 2; ctx.stroke();
      ctx.beginPath(); ctx.arc(predS.x, predS.y, 3, 0, Math.PI * 2); ctx.fillStyle = '#0e7490'; ctx.fill();
      ctx.restore();
    }
    ctx.save();
    ctx.translate(ownXY.x, ownXY.y);
    ctx.rotate(hdgRad);
    ctx.beginPath();
    ctx.moveTo(0, -16); ctx.lineTo(9, 11); ctx.lineTo(0, 6); ctx.lineTo(-9, 11);
    ctx.closePath();
    ctx.fillStyle = '#06b6d4';
    ctx.fill();
    ctx.strokeStyle = '#082f49';
    ctx.lineWidth = 2.4;
    ctx.stroke();
    ctx.restore();
    if (opts.showLabels) {
      ctx.save();
      ctx.font = 'bold 11px system-ui, sans-serif';
      ctx.strokeStyle = 'rgba(255,255,255,0.95)'; ctx.lineWidth = 3;
      ctx.strokeText('本船 USV', ownXY.x + 14, ownXY.y + 18);
      ctx.fillStyle = '#0e7490';
      ctx.fillText('本船 USV', ownXY.x + 14, ownXY.y + 18);
      ctx.restore();
    }

    const statStr = errCnt > 0 && loadCnt === 0
      ? `海图瓦片 部分回退/失败(${errCnt})`
      : loadCnt > 0 ? `海图瓦片 加载中 (${okCnt}/${okCnt + loadCnt + errCnt})` : `OpenSeaMap 海图在线 (${okCnt} 瓦片)`;
    if (statStr !== tileStatRef.current) {
      tileStatRef.current = statStr;
      setTileStatText(statStr);
    }
  }, [getTile]);

  const scheduleDraw = useCallback(() => {
    if (rafRef.current != null) return;
    rafRef.current = requestAnimationFrame(() => {
      rafRef.current = null;
      draw();
    });
  }, [draw]);

  // Redraw on every prop/view/option update
  useEffect(() => {
    scheduleDraw();
  }, [props, view, showSeamarks, showVector, showSim, showLabels, scheduleDraw]);

  // ResizeObserver for host size changes
  useEffect(() => {
    const host = hostRef.current;
    if (!host || typeof ResizeObserver === 'undefined') return;
    const ro = new ResizeObserver(() => scheduleDraw());
    ro.observe(host);
    return () => ro.disconnect();
  }, [scheduleDraw]);

  useEffect(() => () => { if (rafRef.current != null) cancelAnimationFrame(rafRef.current); }, []);

  const zoomAtCenter = (delta: number) => {
    setView((v) => ({ ...v, z: clamp(v.z + delta, 11, 17) }));
  };

  const handleWheel = (e: React.WheelEvent<HTMLDivElement>) => {
    e.preventDefault();
    const host = hostRef.current;
    if (!host) return;
    const rect = host.getBoundingClientRect();
    const mx = e.clientX - rect.left, my = e.clientY - rect.top;
    const dir = e.deltaY < 0 ? 1 : -1;
    setFollowOwn(false);
    setView((vw) => {
      const nextZ = clamp(vw.z + dir, 11, 17);
      if (nextZ === vw.z) return vw;
      const c0 = projectMerc(vw.lat, vw.lon, vw.z);
      const underWorldX = c0.x + (mx - rect.width / 2);
      const underWorldY = c0.y + (my - rect.height / 2);
      const scale = 2 ** (nextZ - vw.z);
      const newCx = underWorldX * scale - (mx - rect.width / 2);
      const newCy = underWorldY * scale - (my - rect.height / 2);
      const ll = unprojectMerc(newCx, newCy, nextZ);
      return { lat: ll.lat, lon: ll.lon, z: nextZ };
    });
  };

  const handlePointerDown = (e: React.PointerEvent<HTMLDivElement>) => {
    if ((e.target as HTMLElement).closest('button, select')) return;
    e.currentTarget.setPointerCapture(e.pointerId);
    dragRef.current = {
      active: true, sx: e.clientX, sy: e.clientY,
      startX: projectMerc(viewRef.current.lat, viewRef.current.lon, viewRef.current.z).x,
      startY: projectMerc(viewRef.current.lat, viewRef.current.lon, viewRef.current.z).y,
    };
  };

  const handlePointerMove = (e: React.PointerEvent<HTMLDivElement>) => {
    const host = hostRef.current;
    if (!host) return;
    const rect = host.getBoundingClientRect();
    const vw = viewRef.current;
    const c = projectMerc(vw.lat, vw.lon, vw.z);
    const cur = unprojectMerc(c.x + (e.clientX - rect.left - rect.width / 2), c.y + (e.clientY - rect.top - rect.height / 2), vw.z);
    setCursorCoord({ lat: cur.lat, lon: cur.lon });

    const d = dragRef.current;
    if (!d.active) return;
    const dx = e.clientX - d.sx, dy = e.clientY - d.sy;
    if (Math.hypot(dx, dy) > 3 && followRef.current) setFollowOwn(false);
    const ll = unprojectMerc(d.startX - dx, d.startY - dy, vw.z);
    setView({ ...vw, lat: ll.lat, lon: ll.lon });
  };

  const handlePointerUp = (e: React.PointerEvent<HTMLDivElement>) => {
    dragRef.current.active = false;
    try { e.currentTarget.releasePointerCapture(e.pointerId); } catch { /* noop */ }
  };

  // Scale bar (~110px target)
  const mpp = mPerPxAt(view.lat, view.z);
  const rawM = 110 * mpp;
  const niceSteps = [25, 50, 100, 200, 500, 1000, 2000, 5000, 10000];
  const barM = niceSteps.reduce((best, s) => (Math.abs(s - rawM) < Math.abs(best - rawM) ? s : best), 1000);
  const barPx = barM / mpp;
  const barLabel = barM >= 1852 ? `${(barM / 1852).toFixed(barM % 1852 === 0 ? 0 : 1)} 海里` : barM >= 1000 ? `${(barM / 1000).toFixed(1)} km` : `${barM} m`;

  const liveAisCount = (props.realAis ?? []).length;
  const drCount = (props.realAis ?? []).filter((v) => v.is_dr).length;
  const areaCenterText = `${props.origin.lat_deg.toFixed(4)}°N, ${props.origin.lon_deg.toFixed(4)}°E`;

  return (
    <div className="relative flex-1 min-h-0 w-full bg-[#b7d7e5] overflow-hidden select-none flex flex-col" data-testid="open-chart-root">
      <div
        ref={hostRef}
        onWheel={handleWheel}
        onPointerDown={handlePointerDown}
        onPointerMove={handlePointerMove}
        onPointerUp={handlePointerUp}
        onPointerCancel={handlePointerUp}
        onPointerLeave={() => setCursorCoord(null)}
        className={`relative flex-1 min-h-0 w-full touch-none ${dragRef.current.active ? 'cursor-grabbing' : 'cursor-grab'}`}
        data-testid="open-chart-viewport"
      >
        <canvas ref={canvasRef} className="absolute inset-0 w-full h-full" data-testid="open-chart-canvas" />

        {/* Top-left control cluster */}
        <div className="absolute top-2 left-2 flex flex-wrap items-center gap-1.5 max-w-[calc(100%-16px)] pointer-events-auto">
          <div className="px-2 py-1 rounded bg-[#0b1624]/88 text-white text-[11px] font-medium shadow border border-cyan-400/30 flex items-center gap-2">
            <span className="inline-block w-2 h-2 rounded-full bg-emerald-400" />
            <span>OpenSeaMap 真实海图</span>
            <span className="text-cyan-200 font-mono text-[10px]">{areaCenterText}</span>
          </div>
          <div className="flex items-center rounded overflow-hidden shadow border border-slate-700 bg-[#0b1624]/90 text-white text-xs">
            <button onClick={() => zoomAtCenter(1)} title="放大" className="px-2.5 py-1 hover:bg-cyan-900 cursor-pointer font-bold">+</button>
            <span className="px-1.5 font-mono text-[11px] text-cyan-200">Z{view.z}</span>
            <button onClick={() => zoomAtCenter(-1)} title="缩小" className="px-2.5 py-1 hover:bg-cyan-900 cursor-pointer font-bold">−</button>
          </div>
          <button
            onClick={() => { setFollowOwn(false); setView({ lat: props.origin.lat_deg, lon: props.origin.lon_deg, z: 14 }); }}
            className="px-2 py-1 rounded bg-[#0b1624]/90 text-slate-100 border border-slate-600 text-[11px] shadow cursor-pointer hover:border-cyan-400"
          >复位海区</button>
          <button
            onClick={() => setFollowOwn((v) => !v)}
            className={`px-2 py-1 rounded text-[11px] shadow border cursor-pointer ${followOwn ? 'bg-cyan-700 border-cyan-300 text-white' : 'bg-[#0b1624]/90 text-slate-100 border-slate-600'}`}
          >{followOwn ? '✓ 跟随本船' : '跟随本船'}</button>
        </div>

        {/* Top-right layer toggles */}
        <div className="absolute top-11 left-2 sm:top-2 sm:left-auto sm:right-2 flex flex-wrap items-center gap-1 text-[10px] max-w-[320px] justify-end">
          {([
            [showSeamarks, setShowSeamarks, '航标层'],
            [showVector, setShowVector, '矢量岛礁线'],
            [showLabels, setShowLabels, '标签'],
            [showSim, setShowSim, '仿真船'],
          ] as Array<[boolean, (v: boolean) => void, string]>).map(([on, setter, label]) => (
            <button
              key={label}
              onClick={() => setter(!on)}
              className={`px-1.5 py-0.5 rounded border cursor-pointer shadow ${on ? 'bg-cyan-900/95 border-cyan-400 text-cyan-100' : 'bg-slate-900/85 border-slate-600 text-slate-300'}`}
            >{label}</button>
          ))}
        </div>

        {/* Area / AIS status pill */}
        {(props.areaName || props.aisStatusText) && (
          <div className="absolute top-20 left-2 sm:top-11 max-w-[380px] px-2 py-1 rounded bg-[#0b1624]/86 text-[10px] text-slate-100 border border-slate-600/70 shadow space-y-0.5">
            {props.areaName && <div className="text-cyan-200 font-semibold">{props.areaName} · <span className="font-normal text-slate-300">{tileStatText}</span></div>}
            {props.aisStatusText && (
              <div className={props.aisState === 'live' ? 'text-emerald-300' : props.aisState === 'error' || props.aisState === 'rate_limited' ? 'text-amber-300' : 'text-slate-300'}>
                AIS: {props.aisStatusText}
              </div>
            )}
            {liveAisCount > 0 && (
              <div className="text-emerald-200 font-mono">视域内真实 AIS {liveAisCount} 艘{drCount > 0 ? `（其中 ${drCount} 艘为 DR 推算船位）` : ''}</div>
            )}
          </div>
        )}

        {/* Legend bottom-left above scale */}
        <div className="absolute bottom-12 left-2 rounded bg-white/88 text-slate-800 text-[10px] px-2 py-1 border border-slate-400/60 shadow space-y-0.5 leading-tight">
          <div className="flex items-center gap-1.5"><span className="inline-block w-3 h-0 border-t-2 border-amber-600" /> 矢量陆地/岛礁（送入 Rust 避障的同一份几何）</div>
          <div className="flex items-center gap-1.5"><span className="inline-block w-2 h-2 rounded-full bg-emerald-600" /> 真实 AIS 船位 · <span className="text-amber-700 font-semibold">橙色=DR 推算</span></div>
          <div className="flex items-center gap-1.5"><span className="inline-block w-0 h-0 border-l-[5px] border-l-transparent border-r-[5px] border-r-transparent border-b-[10px] border-b-cyan-500" /> 本船 · 紫色虚线=规划航线</div>
        </div>

        {/* Scale bar + coordinates */}
        <div className="absolute bottom-2 left-2 flex flex-col gap-1 text-[10px] font-mono text-slate-900">
          <div className="px-1.5 py-0.5 bg-white/85 rounded w-fit">
            比例 <div className="h-1.5 border-x-2 border-b-2 border-slate-900" style={{ width: `${Math.round(barPx)}px` }} /> <span>{barLabel}</span>
          </div>
          <div className="px-1.5 py-0.5 bg-white/85 rounded w-fit">
            光标 {cursorCoord ? `${cursorCoord.lat.toFixed(5)}°N, ${cursorCoord.lon.toFixed(5)}°E` : '拖动平移 · 滚轮缩放'}
          </div>
        </div>

        {/* Required attribution */}
        <div className="absolute bottom-2 right-2 max-w-[58%] text-right px-1.5 py-0.5 rounded bg-white/88 text-slate-700 text-[9px] leading-tight">
          © OpenSeaMap contributors · © OpenStreetMap contributors (ODbL)
          <div className="text-[8px] text-slate-500">开放海图仅供仿真与辅助态势参考，不能替代官方 ENC 法定航海图</div>
        </div>
      </div>
    </div>
  );
}

export default OpenChartMap;
