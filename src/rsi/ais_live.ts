/**
 * Real AIS data source integration — Pelyr OPEN-AIS (primary) + optional AISstream
 * compatibility (AISstream announced end-of-service on 2026-12-31).
 *
 * - HTTPS GET https://api.pelyr.com/v1/vessels?bbox=west,south,east,north&max=N
 *   Authorization: Bearer pk_... (server-side only; key never sent to browsers).
 * - Free plan HTTPS budget: 2 requests / 60s sliding window per account -> poll every 32s.
 * - Units from official Pelyr docs: sog in KNOTS (convert *0.514444 -> m/s), cog in deg,
 *   position.lat/lon in WGS84 degrees, ts ISO timestamp.
 * - Between polls positions are extrapolated by COG/SOG and explicitly flagged is_dr.
 */
import { wgs84ToNed, nedToWgs84 } from '../usv_sim/coords.ts';

export const KN_TO_MS = 1 / 1.94384449244; // 0.514444...
export const PELYR_REST_URL = 'https://api.pelyr.com/v1/vessels';
export const PELYR_FREE_POLL_INTERVAL_MS = 32_000;

export interface LiveAisVessel {
  mmsi: number;
  name: string;
  lat: number;
  lon: number;
  sog_ms: number;
  cog_deg: number;
  heading_deg: number;
  nav_status: number;
  ship_type: number;
  length_m: number;
  beam_m: number;
  is_fishing: boolean;
  ts_ms: number;
  license?: string;
}

export interface LiveAisProjected extends LiveAisVessel {
  /** Position extrapolated by COG/SOG from last report to nowMs */
  disp_lat: number;
  disp_lon: number;
  age_s: number;
  is_dr: boolean;
  /** Position in scenario local NED relative to given origin */
  north_m: number;
  east_m: number;
}

export interface AisFeedStatus {
  provider: 'off' | 'pelyr';
  configured: boolean;
  enabled: boolean;
  connected: boolean;
  state: 'disabled' | 'no_key' | 'connecting' | 'live' | 'stale' | 'error' | 'rate_limited';
  status_text: string;
  bbox?: [number, number, number, number];
  bbox_radius_km: number;
  last_poll_at: string | null;
  next_poll_at: string | null;
  last_http_status: number | null;
  vessels_cached: number;
  vessels_in_view: number;
  dr_count: number;
  attribution: string;
}

function validCoord(lat: any, lon: any): boolean {
  return Number.isFinite(Number(lat)) && Number.isFinite(Number(lon)) && Math.abs(Number(lat)) <= 90 && Math.abs(Number(lon)) <= 180 && !(Math.abs(Number(lat)) < 1e-6 && Math.abs(Number(lon)) < 1e-6);
}

function cleanSogMs(raw: any): number {
  const kn = Number(raw);
  if (!Number.isFinite(kn) || kn < 0 || kn > 80) return 0; // AIS max valid SOG 102.2 kn; filter noise
  return kn * KN_TO_MS;
}

function cleanCog(deg: any, fallback = 0): number {
  const v = Number(deg);
  return Number.isFinite(v) && v >= 0 && v < 360 ? v : fallback;
}

function shipCategory(shipType: number, name: string) {
  const n = name.toUpperCase();
  const fish = shipType === 30 || /FISH|渔/i.test(n);
  const isCargo = (shipType >= 60 && shipType <= 99) || shipType === 70 || shipType === 80;
  return { is_fishing: fish, kind3d: fish ? 'wooden_fishing' : isCargo ? 'cargo' : 'workboat' };
}

export function parsePelyrVessels(body: any): LiveAisVessel[] {
  const list = Array.isArray(body?.vessels) ? body.vessels : Array.isArray(body) ? body : [];
  const out: LiveAisVessel[] = [];
  for (const item of list) {
    const pos = item?.position ?? item;
    const st = item?.static ?? {};
    const lat = Number(pos?.lat), lon = Number(pos?.lon);
    if (!validCoord(lat, lon)) continue;
    const mmsi = Number(item?.mmsi ?? pos?.mmsi);
    if (!Number.isFinite(mmsi) || mmsi <= 0) continue;
    const ts = pos?.ts ? Date.parse(pos.ts) : NaN;
    const ts_ms = Number.isFinite(ts) ? ts : Date.now();
    const sog_ms = cleanSogMs(pos?.sog);
    const cog_deg = cleanCog(pos?.cog);
    const heading = Number(pos?.heading);
    const heading_deg = Number.isFinite(heading) && heading >= 0 && heading < 360 ? heading : cog_deg;
    const name = String(st?.name || pos?.name || '').trim();
    const ship_type = Number.isFinite(Number(st?.type)) ? Number(st.type) : 0;
    const { is_fishing } = shipCategory(ship_type, name);
    const lenRaw = Number(st?.length);
    const beamRaw = Number(st?.beam);
    const defaultLen = ship_type >= 70 && ship_type < 90 ? 120 : is_fishing ? 24 : 45;
    const length_m = Number.isFinite(lenRaw) && lenRaw >= 6 && lenRaw <= 500 ? lenRaw : defaultLen;
    const beam_m = Number.isFinite(beamRaw) && beamRaw >= 2 && beamRaw <= 80 ? beamRaw : Math.max(5, Math.min(22, length_m * 0.15));
    out.push({
      mmsi, name: name || `MMSI ${mmsi}`, lat, lon, sog_ms, cog_deg, heading_deg,
      nav_status: Number.isFinite(Number(pos?.nav_status)) ? Number(pos.nav_status) : 0,
      ship_type, length_m, beam_m, is_fishing, ts_ms, license: pos?.license ? String(pos.license) : undefined,
    });
  }
  return out;
}

export function projectLiveAis(vessels: LiveAisVessel[], nowMs: number, origin: { lat_deg: number; lon_deg: number }, maxAgeS = 900): LiveAisProjected[] {
  const out: LiveAisProjected[] = [];
  for (const v of vessels) {
    const age_s = Math.max(0, (nowMs - v.ts_ms) / 1000);
    if (age_s > maxAgeS) continue;
    // Extrapolate using last known COG/SOG (cap propagation dt at 600s)
    const dt = Math.min(600, age_s);
    const rad = v.cog_deg * Math.PI / 180;
    const dN = Math.cos(rad) * v.sog_ms * dt;
    const dE = Math.sin(rad) * v.sog_ms * dt;
    // dN / dE are in meters; use WGS-84 ellipsoid inverse so degrees are exact (no extra rad->deg factor)
    const wgs = nedToWgs84({ north_m: dN, east_m: dE }, { lat_deg: v.lat, lon_deg: v.lon, alt_m: 0 });
    const disp_lat = wgs.lat_deg;
    const disp_lon = wgs.lon_deg;
    const ned = wgs84ToNed({ lat_deg: disp_lat, lon_deg: disp_lon }, { ...origin, alt_m: 0 });
    out.push({
      ...v, disp_lat, disp_lon, age_s: Math.round(age_s), is_dr: age_s > 40,
      north_m: ned.north_m, east_m: ned.east_m,
    });
  }
  return out;
}

export function makeBbox(centerLat: number, centerLon: number, radiusKm: number): [number, number, number, number] {
  const dLat = radiusKm / 111.32;
  const dLon = radiusKm / (111.32 * Math.max(0.2, Math.cos(centerLat * Math.PI / 180)));
  return [
    Number((centerLon - dLon).toFixed(4)), Number((centerLat - dLat).toFixed(4)),
    Number((centerLon + dLon).toFixed(4)), Number((centerLat + dLat).toFixed(4)),
  ];
}

export class PelyrPoller {
  private vessels = new Map<number, LiveAisVessel>();
  private nextPollMs = 0;
  private inFlight = false;
  private lastPollMs: number | null = null;
  private lastHttpStatus: number | null = null;
  private lastError = '';
  private etag = '';
  private lastCenterLat = NaN;
  private lastCenterLon = NaN;

  loadFromStorage(saved: any) {
    if (Array.isArray(saved?.vessels)) for (const v of saved.vessels) if (v && v.mmsi) this.vessels.set(v.mmsi, v);
    this.lastPollMs = saved?.lastPollMs ?? null;
    // Never reuse an ETag when the vessel cache is empty (would 304 forever with 0 vessels).
    this.etag = this.vessels.size > 0 ? (saved?.etag ?? '') : '';
  }

  exportForStorage() {
    return { vessels: Array.from(this.vessels.values()).slice(0, 1500), lastPollMs: this.lastPollMs, etag: this.etag };
  }

  status(provider: 'off' | 'pelyr', apiKey: string, bboxRadiusKm: number, inViewCount: number, drCount: number, nowMs = Date.now()): AisFeedStatus {
    const configured = apiKey.trim().length > 0;
    const enabled = provider !== 'off' && configured;
    const connected = enabled && (this.lastHttpStatus === 200 || (this.lastHttpStatus === 304 && this.vessels.size > 0)) && !this.lastError;
    let state: AisFeedStatus['state'] = 'connecting';
    let status_text = '等待首次拉取实时 AIS';
    if (provider === 'off') { state = 'disabled'; status_text = '实时 AIS 已关闭（使用仿真交通流）'; }
    else if (!configured) { state = 'no_key'; status_text = '未配置 Pelyr API Key — 点击面板「配置 Key」填入免费密钥（pk_...）'; }
    else if (this.lastHttpStatus === 429 || /429|rate/i.test(this.lastError)) { state = 'rate_limited'; status_text = `已达 Pelyr 免费限速，按 Retry-After 退避（${this.lastError || 'HTTP 429'}）`; }
    else if (this.lastError && !connected) { state = 'error'; status_text = `AIS 拉取异常：${this.lastError}`; }
    else if (connected) {
      const ageS = this.lastPollMs ? Math.round((nowMs - this.lastPollMs) / 1000) : 0;
      if (ageS > 150) { state = 'stale'; status_text = `上次 AIS 拉取 ${ageS}s 前，等待下次刷新`; }
      else { state = 'live'; status_text = `实时 AIS 在线 · 缓存 ${this.vessels.size} 艘 · 视域内 ${inViewCount} 艘（含 DR 推算 ${drCount} 艘）`; }
    }
    return {
      provider, configured, enabled, connected, state, status_text,
      bbox_radius_km: bboxRadiusKm,
      last_poll_at: this.lastPollMs ? new Date(this.lastPollMs).toISOString() : null,
      next_poll_at: enabled ? new Date(this.nextPollMs).toISOString() : null,
      last_http_status: this.lastHttpStatus,
      vessels_cached: this.vessels.size, vessels_in_view: inViewCount, dr_count: drCount,
      attribution: 'Real-time AIS via Pelyr OPEN-AIS · © OpenSeaMap & OpenStreetMap contributors (ODbL)',
    };
  }

  getSnapshot(centerLat: number, centerLon: number, radiusKm: number, nowMs = Date.now()) {
    const all = projectLiveAis(Array.from(this.vessels.values()), nowMs, { lat_deg: centerLat, lon_deg: centerLon });
    return all.filter((v) => Math.abs(v.north_m) <= radiusKm * 1000 * 1.3 && Math.abs(v.east_m) <= radiusKm * 1000 * 1.3);
  }

  async pollIfDue(opts: { provider: 'off' | 'pelyr'; apiKey: string; centerLat: number; centerLon: number; radiusKm: number; force?: boolean }): Promise<boolean> {
    const { provider, apiKey, centerLat, centerLon, radiusKm, force } = opts;
    if (provider === 'off' || !apiKey.trim() || this.inFlight) return false;
    const now = Date.now();
    // Re-query immediately if area moved significantly (> 6 km)
    const movedKm = Number.isFinite(this.lastCenterLat)
      ? Math.hypot((centerLat - this.lastCenterLat) * 111.32, (centerLon - this.lastCenterLon) * 111.32 * Math.cos(centerLat * Math.PI / 180))
      : 999;
    const due = force || now >= this.nextPollMs || (movedKm > Math.min(8, radiusKm * 0.8) && now >= this.lastPollMs! + 32_000) || !this.lastPollMs;
    if (!due) return false;
    if (this.lastPollMs && now - this.lastPollMs < PELYR_FREE_POLL_INTERVAL_MS - 500 && !force) return false;
    if (this.lastPollMs && now - this.lastPollMs < PELYR_FREE_POLL_INTERVAL_MS - 500) {
      // Even forced refresh respects minimum 31.5s gap so we never trigger account rate limit
      return false;
    }

    this.inFlight = true;
    const bbox = makeBbox(centerLat, centerLon, radiusKm);
    try {
      const headers: Record<string, string> = { Authorization: `Bearer ${apiKey.trim()}`, Accept: 'application/json' };
      if (this.etag && this.vessels.size > 0 && bbox.join(',') === `${this.lastBboxKey}`) headers['If-None-Match'] = this.etag;
      const resp = await fetch(`${PELYR_REST_URL}?bbox=${bbox.join(',')}&max=500`, {
        headers, signal: AbortSignal.timeout(20000),
      });
      this.lastHttpStatus = resp.status;
      this.lastPollMs = Date.now();
      this.lastCenterLat = centerLat; this.lastCenterLon = centerLon;
      this.lastBboxKey = bbox.join(',');
      if (resp.status === 304) {
        this.lastError = '';
        if (this.vessels.size === 0) this.etag = '';
        this.nextPollMs = Date.now() + PELYR_FREE_POLL_INTERVAL_MS;
        return true;
      }
      const retryAfter = Number(resp.headers.get('Retry-After')) || 0;
      const etag = resp.headers.get('ETag'); if (etag) this.etag = etag;
      if (!resp.ok) {
        const txt = await resp.text().catch(() => '');
        this.lastError = `HTTP ${resp.status} ${txt.slice(0, 120)}`;
        this.nextPollMs = Date.now() + Math.max(retryAfter * 1000 + 2000, resp.status === 429 ? 68_000 : 45_000);
        return false;
      }
      const body: any = await resp.json();
      const parsed = parsePelyrVessels(body);
      this.vessels.clear();
      for (const v of parsed) this.vessels.set(v.mmsi, v);
      this.lastError = '';
      this.nextPollMs = Date.now() + PELYR_FREE_POLL_INTERVAL_MS;
      return true;
    } catch (e: any) {
      this.lastError = String(e?.message ?? e).slice(0, 140);
      if (this.lastPollMs == null) this.lastPollMs = Date.now();
      this.nextPollMs = Date.now() + 45_000;
      return false;
    } finally {
      this.inFlight = false;
    }
  }

  private lastBboxKey = '';
}
