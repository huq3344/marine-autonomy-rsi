// Resilient WebSocket gateway on Pages for the cloud 3D live supervisor.
// Instead of `return fetch(target)` (which pipes bytes natively with zero JS callbacks, letting the
// proxy isolate get evicted after ~170s and dropping the browser WS with 1006), this uses a local
// WebSocketPair endpoint and JS bidirectional forwarding so:
//   1) JS events fire continuously, keeping the Pages proxy isolate active;
//   2) if the upstream Pages->Worker WS leg recycles, it reconnects a fresh upstream socket WITHOUT
//      closing the browser-facing WebSocket (clients stay online, red badge never flashes);
//   3) when the browser really closes, upstream is closed cleanly (no leaked DO viewers).

const WORKER_WS_URL = 'https://marine-autonomy-rsi.huq3333-hotmail.workers.dev/ws3d';
const OPEN = 1;

export async function onRequest(context) {
  const req = context.request;
  if (req.headers.get('Upgrade')?.toLowerCase() !== 'websocket') {
    return new Response('expected websocket upgrade on /ws3d', { status: 426 });
  }

  const pair = new WebSocketPair();
  const [client, server] = [pair[0], pair[1]];
  server.accept();

  let closed = false;
  let up = null;
  let connecting = null;
  let reconnectTimer = null;
  const pending = [];

  const cleanup = () => {
    if (closed) return;
    closed = true;
    if (reconnectTimer !== null) { clearTimeout(reconnectTimer); reconnectTimer = null; }
    const sock = up;
    up = null;
    if (sock) { try { sock.close(1000, 'browser gone'); } catch { /* ignore */ } }
  };

  const attachUpstream = (ws) => {
    const prev = up;
    if (prev && prev !== ws) { try { prev.close(1000, 'replaced'); } catch { /* ignore */ } }
    up = ws;
    ws.addEventListener('message', (ev) => {
      if (closed || server.readyState !== OPEN) return;
      try { server.send(ev.data); } catch { cleanup(); }
    });
    ws.addEventListener('close', () => {
      if (up === ws) up = null;
      if (closed) return;
      scheduleReconnect(250);
    });
    ws.addEventListener('error', () => {
      try { ws.close(); } catch { /* ignore */ }
      if (up === ws) up = null;
      if (!closed) scheduleReconnect(500);
    });
  };

  const scheduleReconnect = (delayMs) => {
    if (closed || reconnectTimer !== null) return;
    reconnectTimer = setTimeout(() => {
      reconnectTimer = null;
      if (!closed && !up) void connectUpstream();
    }, delayMs);
  };

  const runConnect = async () => {
    const resp = await fetch(WORKER_WS_URL, { headers: { Upgrade: 'websocket' } });
    if (closed) {
      if (resp.webSocket) { try { resp.webSocket.close(1000); } catch { /* ignore */ } }
      return false;
    }
    if (resp.status !== 101 || !resp.webSocket) return false;
    const ws = resp.webSocket;
    ws.accept();
    attachUpstream(ws);
    while (pending.length && up === ws && ws.readyState === OPEN) {
      try { ws.send(pending.shift()); } catch { break; }
    }
    return true;
  };

  const connectUpstream = () => {
    if (closed) return Promise.resolve();
    if (connecting) return connecting;
    connecting = runConnect()
      .catch(() => false)
      .then((ok) => {
        connecting = null;
        if (!ok && !closed) scheduleReconnect(1200);
      });
    if (context.waitUntil) context.waitUntil(connecting);
    return connecting;
  };

  server.addEventListener('message', (ev) => {
    if (closed) return;
    if (up && up.readyState === OPEN) {
      try { up.send(ev.data); return; } catch { /* fall through to queue */ }
    }
    if (pending.length < 20) pending.push(ev.data);
    if (!up && !connecting) scheduleReconnect(50);
  });

  server.addEventListener('close', cleanup);
  server.addEventListener('error', cleanup);

  await connectUpstream();
  return new Response(null, { status: 101, webSocket: client });
}
