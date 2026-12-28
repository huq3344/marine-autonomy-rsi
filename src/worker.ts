/**
 * Cloudflare Worker entry: REST API for the AI-injection RSI training lab.
 * Static frontend is served by Cloudflare Pages (`pages/`), calling this API
 * cross-origin via CORS.
 */
import bridgeModule from './bridge.wasm';
import { FAMILIES, generateScenario, mutateScenario, RNG, makeFault, ALL_FAULTS, type Spec } from './rsi/scenario_gen.ts';
import { WasmBridge, runEpisode } from './rsi/evaluator.ts';
import { baseGene, type Gene } from './rsi/genes.ts';
import { V6_PERCEPTION } from './rsi/raw_perception.ts';
import { CURATED_CHARTS, getCuratedBundleById } from './rsi/chart_source.ts';

export { RsiTrainer } from './trainer.ts';
export { Live3D } from './live3d_do.ts';

interface Env {
  TRAINER: DurableObjectNamespace;
  LIVE3D: DurableObjectNamespace;
  GITHUB_TOKEN?: string;
  GITHUB_REPO?: string;
  GH_BRANCH?: string;
}

const CORS = {
  'Access-Control-Allow-Origin': '*',
  'Access-Control-Allow-Methods': 'GET,POST,OPTIONS',
  'Access-Control-Allow-Headers': 'Content-Type',
  'Content-Type': 'application/json; charset=utf-8',
};

function json(obj: any, status = 200): Response {
  return new Response(JSON.stringify(obj), { status, headers: CORS });
}

function stub(env: Env) {
  const id = env.TRAINER.idFromName('global-rsi-trainer');
  return env.TRAINER.get(id);
}

// Short-lived per-isolate champion cache so burst /api/preview requests do not all queue on the busy training DO.
let previewChampionCache: { gene: Gene | null; at: number } = { gene: null, at: 0 };

export default {
  async fetch(req: Request, env: Env, ctx: any): Promise<Response> {
    const url = new URL(req.url);
    const path = url.pathname;
    if (req.method === 'OPTIONS') return new Response(null, { status: 204, headers: CORS });

    try {
      if (path === '/' || path === '/health') {
        return json({
          ok: true,
          service: 'marine-autonomy-rsi-worker',
          lab: 'Rust marine-autonomy × USV Sim Lab 联合数字孪生实验室',
          transport: 'Rust marine-autonomy compiled to WASM (NDJSON in-memory bridge, TCP-protocol identical)',
          physics: 'USV Sim Lab native RK4 50Hz + SensorSuite + 11 fault types (unmodified logic)',
          endpoints: ['/api/status', '/api/start', '/api/pause', '/api/config', '/api/inject', '/api/preview', '/api/sync', '/api/reset-champion'],
        });
      }

      // OpenSeaMap electronic nautical chart endpoints (same-origin tile proxy + real vector bundles)
      if (path.startsWith('/api/chart/tile/')) {
        const m = path.match(/^\/api\/chart\/tile\/(base|seamark)\/(\d+)\/(\d+)\/(\d+)\.png$/);
        if (!m) return json({ ok: false, error: 'invalid tile path, expected base|seamark/{z}/{x}/{y}.png' }, 400);
        const layer = m[1], z = Number(m[2]), x = Number(m[3]), y = Number(m[4]);
        if (z < 0 || z > 19 || x < 0 || y < 0 || x >= 2 ** z || y >= 2 ** z) return json({ ok: false, error: 'tile out of range' }, 400);
        const cache = (caches as any).default;
        const cacheKey = new Request(`https://chart-tile-cache.internal/${layer}/${z}/${x}/${y}.png`);
        const hit = await cache.match(cacheKey);
        if (hit) {
          const h = new Headers(hit.headers);
          h.set('Access-Control-Allow-Origin', '*');
          h.set('X-Chart-Cache', 'HIT');
          return new Response(hit.body, { status: 200, headers: h });
        }
        const upstream = layer === 'base'
          ? `https://t2.openseamap.org/tile/${z}/${x}/${y}.png`
          : `https://tiles.openseamap.org/seamark/${z}/${x}/${y}.png`;
        try {
          const r = await fetch(upstream, {
            headers: { 'User-Agent': 'marine-autonomy-rsi/1.0 (OpenSeaMap nautical chart viewer)' },
            cf: { cacheTtl: 86400 },
            signal: AbortSignal.timeout(12000),
          } as any);
          if (!r.ok) return new Response('OpenSeaMap upstream tile unavailable', { status: 502, headers: { 'Access-Control-Allow-Origin': '*' } });
          const buf = await r.arrayBuffer();
          const out = new Response(buf, {
            status: 200,
            headers: {
              'Content-Type': 'image/png', 'Cache-Control': 'public, max-age=86400',
              'Access-Control-Allow-Origin': '*', 'X-Chart-Cache': 'MISS',
              'X-Chart-Attribution': 'OpenSeaMap / OpenStreetMap contributors (ODbL)',
            },
          });
          ctx.waitUntil(cache.put(cacheKey, out.clone()));
          return out;
        } catch {
          return new Response('OpenSeaMap upstream fetch error', { status: 502, headers: { 'Access-Control-Allow-Origin': '*' } });
        }
      }
      if (path === '/api/chart/presets') {
        return new Response(JSON.stringify({
          ok: true,
          attribution: '© OpenStreetMap contributors (ODbL) · © OpenSeaMap contributors · Natural Earth (Public Domain)',
          layers: {
            base_template: '/api/chart/tile/base/{z}/{x}/{y}.png',
            seamark_template: '/api/chart/tile/seamark/{z}/{x}/{y}.png',
            upstream_base: 'https://t2.openseamap.org/tile/{z}/{x}/{y}.png',
            upstream_seamark: 'https://tiles.openseamap.org/seamark/{z}/{x}/{y}.png',
          },
          presets: CURATED_CHARTS.map((b) => ({ id: b.id, name: b.name, description: b.description, center: b.center, radius_km: b.radius_km, attribution: b.attribution })),
        }), { status: 200, headers: { ...CORS, 'Cache-Control': 'public, max-age=3600' } });
      }
      if (path === '/api/chart/bundle' && req.method === 'GET') {
        const id = url.searchParams.get('id') || 'zhoushan';
        const bundle = getCuratedBundleById(id) || CURATED_CHARTS[0];
        return new Response(JSON.stringify({ ok: true, bundle }), {
          status: 200, headers: { ...CORS, 'Cache-Control': 'public, max-age=3600' },
        });
      }

      // Immediate single-scenario cloud evaluation with current champion (and optional v6 baseline comparison)
      if (path === '/api/preview' && req.method === 'POST') {
        const body: any = await req.json().catch(() => ({}));
        let sc: Spec;
        if (body.scenario && Array.isArray(body.scenario.waypoints) && body.scenario.waypoints.length >= 2) {
          sc = body.scenario as Spec;
        } else {
          const family = typeof body.family === 'string' && FAMILIES.includes(body.family)
            ? body.family : FAMILIES[Math.floor(Math.random() * FAMILIES.length)];
          const seed = Number(body.seed) > 0 ? Number(body.seed) : (Math.floor(Date.now() % 50_000_000) + 30_000_000);
          const intensity = Math.max(0, Math.min(1, Number(body.intensity ?? 0.35)));
          const mode = (['jitter', 'adversarial', 'crossover'].includes(body.mode) ? body.mode : 'adversarial') as 'jitter' | 'adversarial' | 'crossover';
          const base = generateScenario(family, seed, { tag: 'manual_preview', gen: 0 });
          sc = intensity > 0.02 ? mutateScenario(base, seed + 101, Math.max(0.1, intensity), mode) : base;
          const fault = body.fault && body.fault !== 'none' && (ALL_FAULTS as string[]).includes(body.fault) ? body.fault : null;
          if (fault) {
            const rng = new RNG(seed + 999);
            const extra = makeFault(rng, fault as any, rng.range(15, 35), sc.duration_s - 15, 77);
            sc.scheduled_faults = sc.scheduled_faults.filter((f: any) => f.type !== fault).concat(extra);
          }
          sc.id = `preview-${family}-${seed}`;
          sc.lineage = { seed, gen: 0, tag: `preview:${mode}${fault ? ':' + fault : ''}` };
        }

        const doStub = stub(env);
        let champion: Gene | null = previewChampionCache.gene;
        const cacheFresh = !!champion && (Date.now() - previewChampionCache.at) < 60_000;
        if (!cacheFresh || body.forceRefreshChampion) {
          const ctrl = new AbortController();
          const timer = setTimeout(() => ctrl.abort(), 4000);
          try {
            const stResp = await doStub.fetch('https://internal/status', { signal: ctrl.signal } as any);
            const st: any = await stResp.json();
            if (st && st.champion) {
              champion = st.champion;
              previewChampionCache = { gene: champion, at: Date.now() };
            }
          } catch {
            // Training DO is inside a synchronous WASM slice; fall back to cached champion if available.
          } finally {
            clearTimeout(timer);
          }
        }
        if (!champion) {
          return json({ ok: false, retryable: true, error: '训练实例正在执行训练分片，读取冠军参数超时，请稍后重试' }, 503);
        }
        const championCacheAgeS = Number(((Date.now() - previewChampionCache.at) / 1000).toFixed(1));

        const compare = body.compare !== false;
        const basePerc = body.perceptionMode === 'nmea' ? { ...V6_PERCEPTION, mode: 'nmea' as const } : V6_PERCEPTION;
        const percOpt = body.perception === false ? undefined : (body.perceptionConfig && typeof body.perceptionConfig === 'object' ? { ...basePerc, ...body.perceptionConfig } : basePerc);

        // Run WASM episodes inside a dedicated preview Durable Object instance (separate from training DO).
        const previewStub = env.TRAINER.get(env.TRAINER.idFromName('preview-episode-runner'));
        const evalCtrl = new AbortController();
        const evalTimer = setTimeout(() => evalCtrl.abort(), 25_000);
        let evalData: any;
        try {
          const evalResp = await previewStub.fetch('https://preview.internal/preview-episodes', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ scenario: sc, champion, compare, perception: percOpt ?? false, captureTrace: true }),
            signal: evalCtrl.signal,
          } as any);
          evalData = await evalResp.json();
          if (!evalResp.ok || !evalData?.ok) {
            return json({ ok: false, retryable: true, error: evalData?.error || `预览评估实例返回 HTTP ${evalResp.status}` }, 502);
          }
        } finally {
          clearTimeout(evalTimer);
        }
        const outChamp = evalData.championOut;
        const outBase = evalData.baselineOut;

        const brief = (r: any) => r ? {
          safety_pass: r.safety_pass, strict_all: r.strict_all, strict_goal: r.strict_goal,
          final_wp_reached: r.final_wp_reached, final_wp_dist_m: r.final_wp_dist_m,
          min_range_m: r.min_range_m, max_xte_m: r.max_xte_m, mean_xte_m: r.mean_xte_m,
          collisions: r.collisions, fence_breaches: r.fence_breaches, rule_cited: r.rule_cited,
          failsafe_triggered: r.failsafe_triggered, fail_codes: r.fail_codes, reward: r.reward,
          triggered_rules: r.triggered_rules, route_completion: r.route_completion,
          trail: r.trail, targets_trail: r.targets_trail, wall_ms: r.wall_ms,
          perc_mean_tracks: r.perc_mean_tracks, perc_bad_frames: r.perc_bad_frames, shield_interventions: r.shield_interventions,
          hull_contact_steps: r.hull_contact_steps, fence_breach_steps: r.fence_breach_steps,
          min_hull_gap_m: r.min_hull_gap_m, min_hull_signed_clearance_m: r.min_hull_signed_clearance_m,
          cpa_min_margin_m: r.cpa_min_margin_m, non_finite_steps: r.non_finite_steps,
          voyage_eligible: r.voyage_eligible, effective_voyage: r.effective_voyage, effective_mission: r.effective_mission,
          bridge_build_id: r.bridge_build_id,
        } : null;

        const scenarioView = {
          id: sc.id, name: sc.name, family: sc.family, description: sc.description, model: sc.model,
          duration_s: sc.duration_s, target_speed_ms: sc.target_speed_ms,
          waypoints: sc.waypoints, no_go_zones: sc.no_go_zones,
          ownship_init: sc.ownship_init, pass_criteria: sc.pass_criteria,
          scheduled_faults: sc.scheduled_faults, origin: sc.origin,
          targets: (sc.targets ?? []).map((t: any) => ({
            id: t.id, name: t.name, kind: t.kind, north_m: t.north_m, east_m: t.east_m,
            heading_rad: t.heading_rad, speed_ms: t.speed_ms, behavior: t.behavior, length_m: t.length_m,
          })),
        };

        const previewSummary = {
          scenario_id: sc.id, family: sc.family, ts: new Date().toISOString(),
          champion_strict: outChamp.strict_all, champion_goal: outChamp.final_wp_reached,
          baseline_strict: outBase?.strict_all ?? null, baseline_goal: outBase?.final_wp_reached ?? null,
        };
        try {
          ctx?.waitUntil?.(doStub.fetch('https://internal/preview-record', {
            method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(previewSummary),
          }).catch(() => {}));
        } catch {}

        return json({
          ok: true,
          champion_cache_age_s: championCacheAgeS,
          bridge_build_id: outChamp.bridge_build_id,
          perception_mode: percOpt ? (percOpt.mode || 'raw_plots') : 'off',
          scenario: scenarioView,
          champion_gene: champion,
          baseline: brief(outBase),
          champion: brief(outChamp),
        });
      }

      // Real-time 3D supervisor WebSocket bridge -> Live3D Durable Object
      if (path === '/ws3d') {
        if (req.headers.get('Upgrade')?.toLowerCase() !== 'websocket') {
          return json({ ok: false, error: 'expected websocket upgrade' }, 426);
        }
        const id = env.LIVE3D.idFromName('global-live3d-supervisor-v2');
        const doStub = env.LIVE3D.get(id);
        return doStub.fetch('https://internal/ws', req);
      }

      // Load a specific scenario spec (e.g. from the AI training UI injection list) into live 3D stream
      if (path === '/api/live3d/load-spec' && req.method === 'POST') {
        const id = env.LIVE3D.idFromName('global-live3d-supervisor-v2');
        const doStub = env.LIVE3D.get(id);
        const resp = await doStub.fetch('https://internal/load-spec', {
          method: 'POST', headers: { 'Content-Type': 'application/json' }, body: await req.text(),
        });
        const text = await resp.text();
        return new Response(text, { status: resp.status, headers: CORS });
      }
      if ((path === '/api/live3d/ais-config' && req.method === 'POST') || (path === '/api/live3d/load-chart' && req.method === 'POST')) {
        const id = env.LIVE3D.idFromName('global-live3d-supervisor-v2');
        const doStub = env.LIVE3D.get(id);
        const sub = path.endsWith('ais-config') ? '/ais-config' : '/load-chart';
        const resp = await doStub.fetch('https://internal' + sub, {
          method: 'POST', headers: { 'Content-Type': 'application/json' }, body: await req.text(),
        });
        return new Response(await resp.text(), { status: resp.status, headers: CORS });
      }
      if (path === '/api/live3d/status') {
        const id = env.LIVE3D.idFromName('global-live3d-supervisor-v2');
        const doStub = env.LIVE3D.get(id);
        const resp = await doStub.fetch('https://internal/status');
        const text = await resp.text();
        return new Response(text, { status: resp.status, headers: CORS });
      }

      // Forward standard control/training routes to the singleton Durable Object
      if (path.startsWith('/api/')) {
        const target = 'https://internal/' + path.slice('/api/'.length) + url.search;
        const resp = await stub(env).fetch(target, {
          method: req.method,
          headers: { 'Content-Type': req.headers.get('Content-Type') || 'application/json' },
          body: req.method === 'GET' || req.method === 'HEAD' ? undefined : await req.arrayBuffer(),
        });
        const text = await resp.text();
        return new Response(text, { status: resp.status, headers: CORS });
      }

      return json({ ok: false, error: `unknown route ${path}` }, 404);
    } catch (e: any) {
      return json({ ok: false, error: String(e?.message ?? e) }, 500);
    }
  },
};
