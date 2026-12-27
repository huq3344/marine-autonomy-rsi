window.LAB_CONFIG = {
  // Empty string = call same-origin Pages Function gateway (/api/*), which forwards
  // to the Worker inside Cloudflare's network (works even if *.workers.dev is blocked).
  // Alternatively set full Worker URL, e.g. 'https://marine-autonomy-rsi.<sub>.workers.dev'.
  apiBase: '',
};
