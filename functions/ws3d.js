// Pages Function WebSocket gateway for the cloud 3D live supervisor.
// Proxies wss://<pages-host>/ws3d to the Worker -> Live3D Durable Object inside Cloudflare's network.
const WORKER_WS_URL = 'https://marine-autonomy-rsi.huq3333-hotmail.workers.dev/ws3d';

export async function onRequest(context) {
  const req = context.request;
  if (req.headers.get('Upgrade')?.toLowerCase() !== 'websocket') {
    return new Response('expected websocket upgrade on /ws3d', { status: 426 });
  }
  const target = new Request(WORKER_WS_URL, req);
  target.headers.set('Upgrade', 'websocket');
  return fetch(target);
}
