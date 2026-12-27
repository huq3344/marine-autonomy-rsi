// Pages Function: same-origin API gateway on *.pages.dev.
// Forwards browser /api/* requests inside Cloudflare's network to the Worker API,
// so clients on networks where *.workers.dev is unreachable can still use the full lab.
const WORKER_ORIGIN = 'https://marine-autonomy-rsi.huq3333-hotmail.workers.dev';

export async function onRequest(context) {
  const { request, params } = context;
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
  const resp = await fetch(target, init);
  const outHeaders = new Headers(resp.headers);
  outHeaders.set('Access-Control-Allow-Origin', '*');
  outHeaders.set('Cache-Control', 'no-store');
  return new Response(resp.body, { status: resp.status, headers: outHeaders });
}
