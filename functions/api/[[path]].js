// Pages Function: same-origin API gateway on *.pages.dev.
// Forwards browser /api/* requests inside Cloudflare's network to the Worker API,
// so clients on networks where *.workers.dev is unreachable can still use the full lab.
const WORKER_ORIGIN = 'https://marine-autonomy-rsi.huq3333-hotmail.workers.dev';

export async function onRequest(context) {
  const { request, params } = context;
  const corsHeaders = {
    'Access-Control-Allow-Origin': '*',
    'Access-Control-Allow-Methods': 'GET,POST,OPTIONS',
    'Access-Control-Allow-Headers': 'Content-Type',
  };
  if (request.method === 'OPTIONS') {
    return new Response(null, { status: 204, headers: corsHeaders });
  }
  const url = new URL(request.url);
  const sub = Array.isArray(params.path) ? params.path.join('/') : (params.path || '');
  const target = `${WORKER_ORIGIN}/api/${sub}${url.search}`;
  const headers = new Headers(request.headers);
  headers.delete('host');
  const init = {
    method: request.method,
    headers,
    body: request.method === 'GET' || request.method === 'HEAD' ? undefined : request.body,
    redirect: 'manual',
  };
  try {
    const resp = await fetch(target, init);
    const outHeaders = new Headers(resp.headers);
    for (const [k, v] of Object.entries(corsHeaders)) outHeaders.set(k, v);
    // Keep long-lived edge/browser caching for static nautical chart tiles & preset bundles
    if (!sub.startsWith('chart/tile/') && !sub.startsWith('chart/bundle') && !sub.startsWith('chart/presets')) {
      outHeaders.set('Cache-Control', 'no-store');
    }
    return new Response(resp.body, { status: resp.status, headers: outHeaders });
  } catch (e) {
    return new Response(JSON.stringify({ ok: false, error: `Pages 网关回源失败: ${String(e?.message || e).slice(0, 160)}` }), {
      status: 502,
      headers: { 'Content-Type': 'application/json; charset=utf-8', 'Cache-Control': 'no-store', ...corsHeaders },
    });
  }
}
