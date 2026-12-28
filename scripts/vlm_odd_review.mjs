#!/usr/bin/env node
/**
 * Offline VLM tooling for marine-autonomy-rsi (Protocol v5, Step 4).
 *
 * HARD BOUNDARIES (enforced in code):
 *  - OFFLINE ONLY: never runs in the real-time control loop and never calls the live autopilot step API.
 *  - Cloud calls require explicit user env vars VLM_API_BASE / VLM_API_KEY / VLM_MODEL.
 *    API key is ONLY sent in the `Authorization: Bearer` header — never in URLs, logs, or saved files.
 *  - Rate / budget: `odd` sampling is restricted to 0.1..0.5 Hz in simulation time, has a wall-clock
 *    minimum gap between API requests, and a hard `--max-calls` budget cap per run.
 *  - Failure safety: HTTP error, timeout, invalid JSON or schema violation -> conservative fallback
 *    { odd_status:'uncertain', recommended_action:'handover_baseline' }. Fallback NEVER issues a speed/turn command.
 *  - Gene suggestions (review): filtered to GENE_BOUNDS / POLICY_GENE_BOUNDS keys and clamped to bounds.
 *    Saved to a local review JSON only; never overwrites the champion gene automatically.
 *  - Scenario proposals (propose): strict whitelist over FAMILIES, ALL_FAULTS, mode {jitter,adversarial,crossover},
 *    intensity [0.1,1]. Saved locally as preview Specs; with explicit `--apply --trainer-url <base>` they are sent ONLY
 *    to the existing trainer `POST /api/inject` endpoint (train-only queue, <=25% of training batch slots by trainer design).
 *    This script NEVER touches src/rsi/blind_bench.ts or `cloud_val_sealed` / `sealed_blind` lineages.
 *
 * Subcommands:
 *   node scripts/vlm_odd_review.mjs odd     --input frames.json [--hz 0.2] [--max-calls 20] [--min-wall-gap-ms 2000] [--out reports/vlm_odd.jsonl]
 *   node scripts/vlm_odd_review.mjs review  --input episode.json [--out reports/vlm_review.json]
 *   node scripts/vlm_odd_review.mjs propose --prompt "密集渔船群+阵风" [--max-proposals 4] [--out reports/vlm_proposals.json] [--apply --trainer-url https://...]
 *
 * Input `frames.json` for `odd`: array of snapshots `{ ts_ms | t_s | sim_time_s, own, tracks, weather, visibility_nm, sea_state, image_path? }`.
 */
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { pathToFileURL } from 'node:url';
import * as esbuild from 'esbuild';

// ---------------- Constants & strict schemas ----------------
export const ODD_STATUSES = ['nominal', 'marginal', 'degraded', 'out_of_odd', 'uncertain'];
export const ODD_ACTIONS = ['continue_ah', 'increase_caution_and_speed_margin', 'reduce_speed', 'prepare_baseline_handover', 'handover_baseline'];
export const ODD_HAZARDS = [
  'restricted_visibility', 'dense_traffic', 'small_unlit_craft', 'fishing_fleet_activity',
  'ais_dropout_or_inconsistency', 'navi_hazard_near_route', 'gnss_degradation',
  'strong_current_or_wind', 'sea_state_high', 'none_observed', 'vlm_uncertain',
];
export const PROPOSAL_MODES = ['jitter', 'adversarial', 'crossover'];

const ODD_SYSTEM_PROMPT = [
  'You are a conservative marine autonomous navigation ODD supervisor, NOT a rudder controller.',
  'Return ONLY one JSON object with exact keys:',
  '{"odd_status":"nominal|marginal|degraded|out_of_odd|uncertain",',
  ' "hazards":["restricted_visibility"|"dense_traffic"|"small_unlit_craft"|"fishing_fleet_activity"|"ais_dropout_or_inconsistency"|"navi_hazard_near_route"|"gnss_degradation"|"strong_current_or_wind"|"sea_state_high"|"none_observed"],',
  ' "recommended_action":"continue_ah|increase_caution_and_speed_margin|reduce_speed|prepare_baseline_handover|handover_baseline",',
  ' "confidence":0.0..1.0, "rationale":"short Chinese explanation <=120 chars"}.',
  'If sensor information is conflicting, incomplete, or conditions may exceed ODD, output odd_status=uncertain or out_of_odd and recommended_action=handover_baseline.',
  'Never output rudder angles, engine RPM, or free-form commands.',
].join('\n');

const REVIEW_SYSTEM_PROMPT = [
  'You are a ship-autonomy safety test engineer doing OFFLINE episode review. Return ONLY JSON:',
  '{"summary":"Chinese summary <=300 chars",',
  ' "failure_modes":["short tag", ...],',
  ' "gene_suggestions":{"gene_key":number, ...}}.',
  'Only suggest numeric gene keys provided in the prompt allowlist (safe radius, CPA horizon, policy weights, etc.).',
  'Never suggest disabling the safety shield. Do not output any scenario labels or blind-test seeds.',
].join('\n');

const PROPOSE_SYSTEM_PROMPT = [
  'You are an adversarial maritime COLREGs test designer working OFFLINE on training scenarios only.',
  'Return ONLY JSON: {"proposals":[{"family":<FAMILIES item>,"intensity":0.1..1.0,',
  '"mode":"jitter|adversarial|crossover","fault":<ALL_FAULTS item or null>,"rationale":"..."}]}.',
  'Only use family/mode/fault values from the provided lists. Proposals go ONLY into the training injection queue.',
  'Never request blind test seeds, validation tags, or real-time control parameters.',
].join('\n');

// ---------------- Module loader for TS gene/scenario bounds ----------------
let _modsPromise = null;
export function loadScenarioAndGeneModules(rootDir = defaultRoot()) {
  if (_modsPromise) return _modsPromise;
  _modsPromise = (async () => {
    const cacheDir = path.join(os.tmpdir(), 'marine_rsi_vlm_v5');
    fs.mkdirSync(cacheDir, { recursive: true });
    const gPath = JSON.stringify(path.join(rootDir, 'src/rsi/genes.ts').replace(/\\/g, '/'));
    const sPath = JSON.stringify(path.join(rootDir, 'src/rsi/scenario_gen.ts').replace(/\\/g, '/'));
    await esbuild.build({
      stdin: {
        contents: `export * from ${gPath}; export { FAMILIES, ALL_FAULTS, generateScenario, mutateScenario } from ${sPath};`,
        resolveDir: rootDir, loader: 'ts',
      },
      bundle: true, platform: 'node', format: 'esm', outfile: path.join(cacheDir, `mods_${process.pid}.mjs`), logLevel: 'silent',
    });
    return import(pathToFileURL(path.join(cacheDir, `mods_${process.pid}.mjs`)).href);
  })();
  return _modsPromise;
}
function defaultRoot() {
  return path.resolve(path.dirname(new URL(import.meta.url).pathname.replace(/^\/([A-Za-z]:)/, '$1')), '..');
}

// ---------------- Pure helpers (unit-testable without network) ----------------
export function redactSecrets(text, apiKey) {
  let s = String(text ?? '');
  if (apiKey && apiKey.length >= 4) s = s.split(apiKey).join('[REDACTED]');
  return s.replace(/Bearer\s+[A-Za-z0-9._~+/=-]+/gi, 'Bearer [REDACTED]');
}

export function clamp(v, lo, hi) {
  const n = Number(v);
  if (!Number.isFinite(n)) return lo;
  return Math.max(lo, Math.min(hi, n));
}

/** Deterministic simulation-time ODD frame sampler enforcing 0.1..0.5 Hz rate (interval = 1/hz). */
export function sampleOddFrames(frames, hz = 0.2, maxFrames = 1000) {
  const fHz = clamp(hz, 0.1, 0.5);
  const minGapMs = 1000 / fHz - 1e-6;
  const withTs = (Array.isArray(frames) ? frames : []).map((f, i) => {
    const ts = Number.isFinite(Number(f?.ts_ms)) ? Number(f.ts_ms)
      : Number.isFinite(Number(f?.t_s)) ? Number(f.t_s) * 1000
      : Number.isFinite(Number(f?.sim_time_s)) ? Number(f.sim_time_s) * 1000 : i * 1000;
    return { f, ts, i };
  }).sort((a, b) => a.ts - b.ts || a.i - b.i);
  const out = [];
  let lastTs = -Infinity;
  for (const item of withTs) {
    if (item.ts - lastTs >= minGapMs) {
      out.push(item.f);
      lastTs = item.ts;
      if (out.length >= Math.max(1, Math.floor(maxFrames))) break;
    }
  }
  return out;
}

/** Extract the first balanced {...} JSON object from model text (handles markdown fences). */
export function extractJsonObject(text) {
  const s = String(text ?? '').replace(/```json\s*/gi, '').replace(/```/g, '');
  const start = s.indexOf('{');
  if (start < 0) throw new Error('no JSON object start in model output');
  let depth = 0, inStr = false, esc = false;
  for (let i = start; i < s.length; i++) {
    const ch = s[i];
    if (inStr) {
      if (esc) esc = false;
      else if (ch === '\\') esc = true;
      else if (ch === '"') inStr = false;
      continue;
    }
    if (ch === '"') inStr = true;
    else if (ch === '{') depth++;
    else if (ch === '}') {
      depth--;
      if (depth === 0) return JSON.parse(s.slice(start, i + 1));
    }
  }
  throw new Error('unbalanced JSON object in model output');
}

export function fallbackOdd(reason) {
  return {
    odd_status: 'uncertain', hazards: ['vlm_uncertain'], recommended_action: 'handover_baseline',
    confidence: 0, rationale: String(reason ?? 'fallback').slice(0, 200), source: 'fallback', valid: false,
  };
}

export function validateOddResponse(obj) {
  if (!obj || typeof obj !== 'object' || Array.isArray(obj)) return fallbackOdd('non_object_response');
  const oddStatus = ODD_STATUSES.includes(obj.odd_status) ? obj.odd_status : null;
  const action = ODD_ACTIONS.includes(obj.recommended_action) ? obj.recommended_action : null;
  if (!oddStatus || !action) return fallbackOdd('invalid_odd_enum');
  const rawHaz = Array.isArray(obj.hazards) ? obj.hazards : [];
  const hazards = [...new Set(rawHaz.filter((h) => ODD_HAZARDS.includes(h)))].slice(0, 10);
  // Conservative safety consistency: degraded / out_of_odd can never recommend plain "continue_ah".
  let rec = action;
  if ((oddStatus === 'out_of_odd' || oddStatus === 'degraded') && rec === 'continue_ah') rec = 'handover_baseline';
  if (oddStatus === 'uncertain' && rec === 'continue_ah') rec = 'prepare_baseline_handover';
  const rationale = typeof obj.rationale === 'string' ? obj.rationale.replace(/[\r\n]+/g, ' ').slice(0, 240) : '';
  return { odd_status: oddStatus, hazards: hazards.length ? hazards : ['none_observed'], recommended_action: rec, confidence: Number(clamp(obj.confidence, 0, 1).toFixed(3)), rationale, source: 'vlm', valid: true };
}

export async function validateReviewResponse(obj, rootDir = defaultRoot()) {
  const mods = await loadScenarioAndGeneModules(rootDir);
  const allowedBounds = { ...mods.GENE_BOUNDS };
  const policyBounds = { ...mods.POLICY_GENE_BOUNDS };
  const out = {
    summary: typeof obj?.summary === 'string' ? obj.summary.replace(/[\r\n]+/g, ' ').slice(0, 600) : '无有效摘要',
    failure_modes: Array.isArray(obj?.failure_modes) ? obj.failure_modes.filter((x) => typeof x === 'string').map((x) => x.slice(0, 80)).slice(0, 10) : [],
    gene_suggestions: {},
    dropped_gene_keys: [],
  };
  if (obj && typeof obj.gene_suggestions === 'object' && obj.gene_suggestions !== null) {
    for (const [k, v] of Object.entries(obj.gene_suggestions)) {
      // Never allow VLM to touch shield toggle or controller timestep via review suggestions
      if (['use_shield', 'dt_s'].includes(k) || typeof v !== 'number' || !Number.isFinite(v)) { out.dropped_gene_keys.push(k); continue; }
      if (k in allowedBounds) out.gene_suggestions[k] = mods.clampGene(k, v);
      else if (k in policyBounds) out.gene_suggestions[k] = mods.clampPolicyKey(k, v);
      else out.dropped_gene_keys.push(k);
    }
  }
  out.valid = typeof obj?.summary === 'string' || Object.keys(out.gene_suggestions).length > 0;
  if (!out.valid) { out.summary = '复盘响应无效，已拒绝全部参数建议（保持当前冠军基因不变）'; out.failure_modes = ['invalid_review_schema']; }
  return out;
}

export async function validateProposalsResponse(obj, rootDir = defaultRoot()) {
  const mods = await loadScenarioAndGeneModules(rootDir);
  const arr = obj && Array.isArray(obj.proposals) ? obj.proposals : [];
  const clean = [];
  for (const p of arr) {
    if (!p || typeof p !== 'object') continue;
    const family = mods.FAMILIES.includes(p.family) ? p.family : null;
    if (!family) continue; // drop unknown family instead of silently randomizing
    const mode = PROPOSAL_MODES.includes(p.mode) ? p.mode : 'jitter';
    const intensity = Math.round(clamp(p.intensity ?? 0.5, 0.1, 1.0) * 100) / 100;
    const fault = p.fault && p.fault !== 'none' && mods.ALL_FAULTS.includes(p.fault) ? p.fault : null;
    const count = Math.round(clamp(p.count ?? 2, 1, 4));
    clean.push({
      family, mode, intensity, fault, count,
      rationale: typeof p.rationale === 'string' ? p.rationale.replace(/[\r\n]+/g, ' ').slice(0, 200) : '',
    });
  }
  return clean;
}

/**
 * Locally instantiate preview Specs for clean proposals and verify they are tagged as training-only
 * and cannot collide with sealed blind / cloud_val_sealed scenario IDs or seeds.
 */
export async function buildProposalPreviews(proposals, rootDir = defaultRoot()) {
  const mods = await loadScenarioAndGeneModules(rootDir);
  const previews = [];
  proposals.forEach((p, idx) => {
    // Safe local preview seed space [92M, 99M): disjoint from blind seeds (41M + i*7919) and cloud_val (6.5M + i*17)
    const seed = 92_000_000 + idx * 7919 + Math.round(p.intensity * 1000);
    const base = mods.generateScenario(p.family, seed, { tag: 'vlm_offline_preview_train_only', gen: -1 });
    const sc = p.intensity > 0 ? mods.mutateScenario(base, seed + 7, p.intensity, p.mode) : base;
    const tag = String(sc.lineage?.tag ?? '');
    if (tag.includes('sealed_blind') || tag.includes('cloud_val_sealed') || String(sc.id).startsWith('bblind')) {
      throw new Error(`safety invariant violated: proposal mapped to reserved lineage ${tag}`);
    }
    previews.push({
      id: `vlm-prev-${idx}-${p.family}-${seed}`,
      lineage: { seed, gen: -1, tag: 'vlm_offline_preview_train_only' },
      family: sc.family, duration_s: sc.duration_s, visibility_nm: sc.visibility_nm,
      target_count: (sc.targets ?? []).length, fault_count: (sc.scheduled_faults ?? []).length,
      summary: { mode: p.mode, intensity: p.intensity, fault: p.fault, rationale: p.rationale },
      // NOTE: full Spec is NOT auto-posted to trainer; --apply sends whitelist parameters to /api/inject only.
    });
  });
  return previews;
}

// ---------------- OpenAI-compatible HTTP client ----------------
export function resolveEndpoint(baseUrl) {
  const u = String(baseUrl ?? '').trim().replace(/\/+$/, '');
  if (!u) throw new Error('VLM_API_BASE is required (set env VLM_API_BASE or pass --base)');
  return u.endsWith('/chat/completions') ? u : `${u}/chat/completions`;
}

export async function callVlmJson({ base, apiKey, model, systemPrompt, userText, imagePath, timeoutMs = 20000, minWallGapMs = 0, rateState, fetchImpl }) {
  if (!apiKey) throw new Error('VLM_API_KEY is required (env var only; never pass key on CLI or in URL)');
  const endpoint = resolveEndpoint(base);
  const doFetch = fetchImpl ?? globalThis.fetch;
  if (rateState && minWallGapMs > 0) {
    const waitMs = Math.max(0, (rateState.lastCallEndMs ?? 0) + minWallGapMs - Date.now());
    if (waitMs > 0) await new Promise((r) => setTimeout(r, waitMs));
  }
  const content = [{ type: 'text', text: userText }];
  if (imagePath && fs.existsSync(imagePath)) {
    const ext = path.extname(imagePath).toLowerCase();
    const mime = ext === '.jpg' || ext === '.jpeg' ? 'image/jpeg' : 'image/png';
    content.push({ type: 'image_url', image_url: { url: `data:${mime};base64,${fs.readFileSync(imagePath).toString('base64')}` } });
  }
  const body = {
    model: model || 'gpt-4o-mini',
    temperature: 0.1,
    max_tokens: 800,
    messages: [{ role: 'system', content: systemPrompt }, { role: 'user', content }],
  };
  const ctrl = new AbortController();
  const timer = setTimeout(() => ctrl.abort(), timeoutMs);
  try {
    const res = await doFetch(endpoint, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json', Authorization: `Bearer ${apiKey}` },
      body: JSON.stringify(body),
      signal: ctrl.signal,
    });
    const rawText = await res.text();
    if (!res.ok) {
      const err = new Error(`VLM HTTP ${res.status}: ${redactSecrets(rawText.slice(0, 300), apiKey)}`);
      err.httpStatus = res.status;
      throw err;
    }
    let json;
    try { json = JSON.parse(rawText); } catch { throw new Error('VLM response body is not valid JSON'); }
    const msgContent = json?.choices?.[0]?.message?.content;
    const txt = typeof msgContent === 'string' ? msgContent : (Array.isArray(msgContent) ? msgContent.map((p) => p?.text ?? '').join('') : '');
    return extractJsonObject(txt);
  } catch (err) {
    throw new Error(redactSecrets(err?.message ?? String(err), apiKey));
  } finally {
    clearTimeout(timer);
    if (rateState) rateState.lastCallEndMs = Date.now();
  }
}

// ---------------- Subcommand runners (exported for tests) ----------------
export async function runOddCommand(opts) {
  const inputFrames = typeof opts.input === 'string' ? JSON.parse(fs.readFileSync(opts.input, 'utf8')) : opts.input;
  const list = Array.isArray(inputFrames) ? inputFrames : (Array.isArray(inputFrames?.frames) ? inputFrames.frames : []);
  const hz = clamp(opts.hz ?? 0.2, 0.1, 0.5);
  const maxCalls = Math.round(clamp(opts.maxCalls ?? 20, 1, 500));
  const selected = sampleOddFrames(list, hz, maxCalls);
  const results = [];
  const rateState = { lastCallEndMs: 0 };
  for (let i = 0; i < selected.length; i++) {
    const f = selected[i];
    const payload = { frame_index: i, sim_ts_ms: f.ts_ms ?? (f.t_s != null ? f.t_s * 1000 : f.sim_time_s != null ? f.sim_time_s * 1000 : null), own: f.own ?? f.state ?? null, visibility_nm: f.visibility_nm ?? null, sea_state: f.sea_state ?? f.env ?? null, weather: f.weather ?? null, tracks: f.tracks ?? f.observations ?? null, note: f.note ?? null };
    let odd;
    try {
      const raw = await callVlmJson({
        base: opts.base, apiKey: opts.apiKey, model: opts.model, timeoutMs: opts.timeoutMs ?? 20000,
        minWallGapMs: opts.minWallGapMs ?? 2000, rateState,
        systemPrompt: ODD_SYSTEM_PROMPT,
        userText: `低频语义 ODD 监督（仅枚举输出）。当前船舶/海况/航迹摘要如下：\n${JSON.stringify(payload).slice(0, 12000)}`,
        imagePath: f.image_path,
      });
      odd = validateOddResponse(raw);
      if (!odd.valid) odd = fallbackOdd('schema_validation_failed');
    } catch (err) {
      odd = fallbackOdd(`vlm_call_failed: ${redactSecrets(err?.message, opts.apiKey).slice(0, 120)}`);
    }
    results.push({ ts_ms: payload.sim_ts_ms, sample_hz: hz, ...odd });
  }
  if (opts.out) {
    fs.mkdirSync(path.dirname(opts.out), { recursive: true });
    fs.writeFileSync(opts.out, results.map((r) => JSON.stringify(r)).join('\n') + (results.length ? '\n' : ''), 'utf8');
  }
  return results;
}

export async function runReviewCommand(opts) {
  const ep = typeof opts.input === 'string' ? JSON.parse(fs.readFileSync(opts.input, 'utf8')) : opts.input;
  const mods = await loadScenarioAndGeneModules(opts.rootDir ?? defaultRoot());
  const allowKeys = [...Object.keys(mods.GENE_BOUNDS), ...Object.keys(mods.POLICY_GENE_BOUNDS)];
  let raw;
  try {
    raw = await callVlmJson({
      base: opts.base, apiKey: opts.apiKey, model: opts.model, timeoutMs: opts.timeoutMs ?? 30000,
      systemPrompt: REVIEW_SYSTEM_PROMPT,
      userText: `离线复盘以下训练回合指标/摘要。gene_suggestions 仅允许使用这些键：${allowKeys.join(', ')}。禁止建议关闭 Simplex 护盾。\n${JSON.stringify(ep).slice(0, 24000)}`,
    });
  } catch (err) {
    const failed = { summary: `VLM 复盘调用失败，未修改任何基因：${redactSecrets(err?.message, opts.apiKey).slice(0, 120)}`, failure_modes: ['vlm_unavailable'], gene_suggestions: {}, dropped_gene_keys: [], valid: false };
    if (opts.out) { fs.mkdirSync(path.dirname(opts.out), { recursive: true }); fs.writeFileSync(opts.out, JSON.stringify(failed, null, 2)); }
    return failed;
  }
  const clean = await validateReviewResponse(raw, opts.rootDir ?? defaultRoot());
  // Re-check against embedded PPO / Simplex defaults: keep pol_mode inside valid policy arm bounds only (bounds already enforce 0..2).
  if (opts.out) { fs.mkdirSync(path.dirname(opts.out), { recursive: true }); fs.writeFileSync(opts.out, JSON.stringify(clean, null, 2)); }
  return clean;
}

export async function runProposeCommand(opts) {
  const mods = await loadScenarioAndGeneModules(opts.rootDir ?? defaultRoot());
  const maxProposals = Math.round(clamp(opts.maxProposals ?? 4, 1, 8));
  let raw;
  try {
    raw = await callVlmJson({
      base: opts.base, apiKey: opts.apiKey, model: opts.model, timeoutMs: opts.timeoutMs ?? 30000,
      systemPrompt: PROPOSE_SYSTEM_PROMPT,
      userText: `提出不超过 ${maxProposals} 个新训练测试场景提案。FAMILIES 白名单：${mods.FAMILIES.join(', ')}；ALL_FAULTS 白名单：${mods.ALL_FAULTS.join(', ')}；mode 仅允许 jitter/adversarial/crossover。设计者关注点：${String(opts.prompt ?? '复杂多船交叉会遇与渔区感知歧义').slice(0, 600)}`,
    });
  } catch (err) {
    const cleanErr = [];
    if (opts.out) { fs.mkdirSync(path.dirname(opts.out), { recursive: true }); fs.writeFileSync(opts.out, JSON.stringify({ ok: false, error: redactSecrets(err?.message, opts.apiKey), applied: false, proposals: [] }, null, 2)); }
    return { ok: false, applied: false, proposals: cleanErr, error: redactSecrets(err?.message, opts.apiKey) };
  }
  const clean = (await validateProposalsResponse(raw, opts.rootDir ?? defaultRoot())).slice(0, maxProposals);
  const previews = await buildProposalPreviews(clean, opts.rootDir ?? defaultRoot());
  const appliedResponses = [];
  if (opts.apply) {
    if (!opts.trainerUrl) throw new Error('--apply requires --trainer-url');
    const injEndpoint = resolveInjectEndpoint(opts.trainerUrl);
    // Only allow posting whitelist parameters to the trainer's /inject endpoint (train queue <=25% slots).
    for (const p of clean) {
      const body = { family: p.family, count: p.count, intensity: p.intensity, mode: p.mode, fault: p.fault ?? 'none', fromArchive: false };
      const r = await (opts.fetchImpl ?? fetch)(injEndpoint, {
        method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
      });
      const j = await r.json().catch(() => ({ ok: false }));
      appliedResponses.push({ status: r.status, ok: r.ok && j?.ok !== false, queue_length: j?.queue_length ?? null, requested: body });
    }
  }
  const result = { ok: clean.length > 0, applied: Boolean(opts.apply), proposals: clean, previews, injected: appliedResponses, guard: 'train-only injectQueue (<=25% batch slots); sealed blind & cloud_val_sealed untouched' };
  if (opts.out) { fs.mkdirSync(path.dirname(opts.out), { recursive: true }); fs.writeFileSync(opts.out, JSON.stringify(result, null, 2)); }
  return result;
}

export function resolveInjectEndpoint(trainerBase) {
  const u = String(trainerBase ?? '').trim().replace(/\/+$/, '');
  if (!u) throw new Error('empty trainer url');
  const url = new URL(u);
  if (url.search || url.hash) throw new Error('trainer url must not contain query/hash');
  if (url.pathname.endsWith('/inject')) return url.toString();
  const basePath = url.pathname.replace(/\/+$/, '');
  // Accept a bare origin or .../api base; map to existing /api/inject route.
  return `${url.origin}${basePath.endsWith('/api') ? basePath : `${basePath}/api`}/inject`;
}

// ---------------- CLI ----------------
function parseArgs(argv) {
  const out = { _: [] };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i];
    if (a.startsWith('--')) {
      const k = a.slice(2).replace(/-([a-z])/g, (_, c) => c.toUpperCase());
      const next = argv[i + 1];
      if (next === undefined || next.startsWith('--')) out[k] = true;
      else { out[k] = next; i++; }
    } else out._.push(a);
  }
  return out;
}

async function main() {
  const args = parseArgs(process.argv.slice(2));
  const cmd = args._[0];
  const envCfg = {
    base: process.env.VLM_API_BASE, apiKey: process.env.VLM_API_KEY, model: process.env.VLM_MODEL,
    timeoutMs: Number(process.env.VLM_TIMEOUT_MS ?? 20000),
  };
  if (!['odd', 'review', 'propose'].includes(cmd)) {
    console.error('Usage: node scripts/vlm_odd_review.mjs <odd|review|propose> --input ... [--hz 0.2] [--max-calls N] [--apply --trainer-url URL]');
    process.exit(2);
  }
  const common = {
    base: args.base ?? envCfg.base,
    apiKey: process.env.VLM_API_KEY, // key intentionally ONLY from env, never CLI
    model: args.model ?? envCfg.model,
    timeoutMs: Number(args.timeoutMs ?? envCfg.timeoutMs),
    out: args.out ? path.resolve(args.out) : undefined,
  };
  let res;
  if (cmd === 'odd') {
    if (!args.input) { console.error('odd requires --input <frames.json>'); process.exit(2); }
    res = await runOddCommand({ ...common, input: path.resolve(args.input), hz: Number(args.hz ?? 0.2), maxCalls: Number(args.maxCalls ?? 20), minWallGapMs: Number(args.minWallGapMs ?? 2000) });
    console.log(JSON.stringify({ ok: true, command: 'odd', frames_processed: res.length, conservative_fallbacks: res.filter((r) => !r.valid).length, out: common.out ?? null }, null, 2));
  } else if (cmd === 'review') {
    if (!args.input) { console.error('review requires --input <episode.json>'); process.exit(2); }
    res = await runReviewCommand({ ...common, input: path.resolve(args.input) });
    console.log(JSON.stringify(res, null, 2));
  } else {
    res = await runProposeCommand({
      ...common, prompt: (args.prompt ?? args._.slice(1).join(' ')) || undefined,
      maxProposals: Number(args.maxProposals ?? 4), apply: Boolean(args.apply), trainerUrl: args.trainerUrl,
    });
    console.log(JSON.stringify({ ok: res.ok, applied: res.applied, proposals: res.proposals.length, injected: res.injected?.map((x) => ({ status: x.status, ok: x.ok, queue_length: x.queue_length })) }, null, 2));
  }
}

const invokedDirectly = process.argv[1] && import.meta.url === pathToFileURL(path.resolve(process.argv[1])).href;
if (invokedDirectly) main().catch((e) => { console.error(String(e?.message ?? e)); process.exit(1); });
