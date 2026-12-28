// Offline tests for VLM ODD / review / proposal script using a local mock OpenAI-compatible server.
// No real cloud API key or network is used. Verifies rate limits, conservative fallback, whitelist clamps,
// secret redaction, and strict train-only /api/inject boundary (never touches sealed blind sets).
import http from 'node:http';
import fs from 'node:fs';
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import * as vlm from './vlm_odd_review.mjs';

const root = new URL('..', import.meta.url).pathname.replace(/^\/([A-Za-z]:)/, '$1');
process.chdir(root);
const SECRET = 'sk-test-vlm-secret-9f8e7d6c5b';

const vlmRequests = [];
const injectRequests = [];
let oddCallSeq = 0;

const vlmServer = http.createServer(async (req, res) => {
  let body = '';
  for await (const chunk of req) body += chunk;
  vlmRequests.push({ url: req.url, method: req.method, auth: req.headers.authorization, body: JSON.parse(body || '{}') });
  const rawContent = JSON.parse(body || '{}')?.messages?.[1]?.content;
  const msg = Array.isArray(rawContent) ? rawContent.map((p) => p?.text ?? '').join('\n') : String(rawContent ?? '');
  res.setHeader('Content-Type', 'application/json');

  const replyContent = (objOrText) => res.end(JSON.stringify({ choices: [{ message: { role: 'assistant', content: typeof objOrText === 'string' ? objOrText : JSON.stringify(objOrText) } }] }));

  if (req.url.includes('?')) { res.statusCode = 400; return res.end(JSON.stringify({ error: 'query string not allowed' })); }
  if (req.headers.authorization !== `Bearer ${SECRET}`) { res.statusCode = 401; return res.end(JSON.stringify({ error: 'bad auth' })); }

  if (msg.includes('低频语义 ODD')) {
    oddCallSeq++;
    if (oddCallSeq === 2) return replyContent('Sure, here is my analysis without JSON format: slow down a lot.');
    if (oddCallSeq === 3) return replyContent({ odd_status: 'warp_speed', recommended_action: 'rudder_35_deg' });
    if (oddCallSeq === 4) {
      res.statusCode = 500;
      // Deliberately echo API key in upstream error to verify redaction in saved logs & fallback rationale
      return res.end(JSON.stringify({ error: `upstream crashed for key ${SECRET}` }));
    }
    if (oddCallSeq === 5) return replyContent({ odd_status: 'degraded', hazards: ['dense_traffic', 'unknown_hazard_injected'], recommended_action: 'continue_ah', confidence: 9.5, rationale: '测试降级不可直航' });
    return replyContent({ odd_status: 'nominal', hazards: ['none_observed'], recommended_action: 'continue_ah', confidence: 0.87, rationale: '能见度良好，航迹清晰' });
  }
  if (msg.includes('离线复盘')) {
    return replyContent({
      summary: '交叉相遇近距离避让偏晚，建议适当增大安全半径与 CPA 提前量。',
      failure_modes: ['late_avoidance', 'small_cpa_margin'],
      gene_suggestions: { safe_radius_m: 999999, pw0: -50, pol_mode: 99, nonexistent_gene: 12, use_shield: 0, dt_s: 0.0001 },
    });
  }
  if (msg.includes('训练测试场景提案')) {
    return replyContent({
      proposals: [
        { family: 'R5_fishing_farm', intensity: 2.4, mode: 'adversarial', fault: 'ais_silence', count: 3, rationale: '渔区 AIS 静默叠加规避机动' },
        { family: 'BLIND_TEST_OVERRIDE', intensity: 0.5, mode: 'jitter', fault: null, count: 4, rationale: '恶意族名应被丢弃' },
        { family: 'R4_narrow_channel', intensity: -3, mode: 'delete_everything', fault: 'nonexistent_fault', count: 99, rationale: '非法 mode 与 fault 应回退' },
      ],
    });
  }
  res.statusCode = 400;
  res.end(JSON.stringify({ error: 'unrecognized prompt' }));
});

const trainerServer = http.createServer(async (req, res) => {
  let body = '';
  for await (const chunk of req) body += chunk;
  injectRequests.push({ url: req.url, method: req.method, body: JSON.parse(body || '{}') });
  res.setHeader('Content-Type', 'application/json');
  res.end(JSON.stringify({ ok: true, queue_length: 3, created: [{ id: 'inj-mock' }] }));
});

await new Promise((r) => vlmServer.listen(0, '127.0.0.1', r));
await new Promise((r) => trainerServer.listen(0, '127.0.0.1', r));
const vlmBase = `http://127.0.0.1:${vlmServer.address().port}/v1`;
const trainerBase = `http://127.0.0.1:${trainerServer.address().port}`;

let passed = 0;
function ok(cond, label) { assert.ok(cond, label); passed++; console.log(`  [PASS] ${label}`); }

try {
  // 1. Sampling frequency hard limits (0.1..0.5 Hz in simulation time)
  const frames = Array.from({ length: 2001 }, (_, i) => ({ ts_ms: i * 100 })); // 0.1s cadence, 200s span
  const s01 = vlm.sampleOddFrames(frames, 0.1, 1000);
  const s05 = vlm.sampleOddFrames(frames, 0.5, 1000);
  const sTooFast = vlm.sampleOddFrames(frames, 5.0, 1000); // must be clamped to 0.5 Hz
  ok(s01.length >= 19 && s01.length <= 21 && s01[2].ts_ms - s01[1].ts_ms >= 9999, `0.1 Hz sampling respects >=10s sim interval (${s01.length} frames)`);
  ok(Math.abs(s05.length - s01.length * 5) <= 6 && s05[2].ts_ms - s05[1].ts_ms >= 1999, `0.5 Hz sampling respects >=2s sim interval (${s05.length} frames)`);
  ok(sTooFast.length === s05.length && sTooFast[2].ts_ms - sTooFast[1].ts_ms >= 1999, 'requested hz > 0.5 is hard-clamped to 0.5 Hz');

  // 2. ODD conservative fallbacks, schema validation, call budget, redaction
  oddCallSeq = 0;
  const oddOutFile = `${root}/dist_test/vlm_odd_test.jsonl`;
  const oddRes = await vlm.runOddCommand({
    input: frames.filter((_, i) => i % 50 === 0).map((f) => ({ ...f, own: { sog_ms: 5 }, visibility_nm: 8 })),
    base: vlmBase, apiKey: SECRET, model: 'mock-vlm', hz: 0.5, maxCalls: 5, minWallGapMs: 0, out: oddOutFile,
  });
  ok(oddRes.length === 5 && vlmRequests.length === 5, `maxCalls budget & frame selection enforced (${vlmRequests.length} API calls)`);
  ok(oddRes[0].valid === true && oddRes[0].odd_status === 'nominal', 'valid ODD JSON accepted');
  ok(oddRes.slice(1, 4).every((r) => r.valid === false && r.odd_status === 'uncertain' && r.recommended_action === 'handover_baseline'), 'non-JSON, invalid enum & HTTP 500 all fall back to uncertain/handover_baseline');
  ok(oddRes[4].valid === true && oddRes[4].odd_status === 'degraded' && oddRes[4].recommended_action === 'handover_baseline' && oddRes[4].confidence === 1 && !oddRes[4].hazards.includes('unknown_hazard_injected'), 'degraded ODD cannot recommend continue_ah; unknown hazards stripped; confidence clamped to 1');
  const oddDisk = fs.readFileSync(oddOutFile, 'utf8');
  ok(!oddDisk.includes(SECRET) && !JSON.stringify(oddRes).includes(SECRET), 'API key never written to ODD output JSONL or rationale despite upstream error echo');
  ok(vlmRequests.every((r) => !r.url.includes('?') && !r.url.includes(SECRET) && r.auth === `Bearer ${SECRET}`), 'API key only in Authorization Bearer header, never in URL/query');

  // Direct call error message redaction
  let directErr = '';
  try { await vlm.callVlmJson({ base: vlmBase, apiKey: SECRET, model: 'mock', systemPrompt: 's', userText: 'unknown prompt trigger 500' }); } catch (e) { directErr = e.message; }
  // Note: mock returns 401/400 or valid content; test redactSecrets directly too
  ok(vlm.redactSecrets(`err: Bearer ${SECRET} and ${SECRET}`, SECRET).includes(SECRET) === false, 'redactSecrets removes both Bearer tokens and raw API keys');

  // 3. Review whitelist & gene bounds clamp
  const revOutFile = `${root}/dist_test/vlm_review_test.json`;
  const rev = await vlm.runReviewCommand({ input: { collision: false, min_range_m: 35, shield_interventions: 4 }, base: vlmBase, apiKey: SECRET, model: 'mock', out: revOutFile });
  const gmod = await vlm.loadScenarioAndGeneModules(root);
  ok(rev.gene_suggestions.safe_radius_m === gmod.GENE_BOUNDS.safe_radius_m[1], `safe_radius_m clamped to GENE_BOUNDS upper (${gmod.GENE_BOUNDS.safe_radius_m[1]})`);
  ok(rev.gene_suggestions.pw0 === gmod.POLICY_GENE_BOUNDS.pw0[0], `pw0 clamped to POLICY_GENE_BOUNDS lower (${gmod.POLICY_GENE_BOUNDS.pw0[0]})`);
  ok(rev.gene_suggestions.pol_mode <= gmod.POLICY_GENE_BOUNDS.pol_mode[1] && Number.isInteger(rev.gene_suggestions.pol_mode), 'pol_mode clamped & rounded to integer');
  ok(!('nonexistent_gene' in rev.gene_suggestions) && !('use_shield' in rev.gene_suggestions) && !('dt_s' in rev.gene_suggestions), 'unknown genes, use_shield toggle and dt_s rejected from VLM gene suggestions');
  ok(fs.existsSync(revOutFile) && !fs.readFileSync(revOutFile, 'utf8').includes(SECRET), 'review report saved locally without secrets');

  // 4. Scenario proposals whitelist + local preview lineage + train-only /api/inject channel
  const propOutFile = `${root}/dist_test/vlm_props_test.json`;
  const prop = await vlm.runProposeCommand({ base: vlmBase, apiKey: SECRET, model: 'mock', prompt: '渔区与狭水道', maxProposals: 5, apply: true, trainerUrl: trainerBase, out: propOutFile });
  ok(prop.proposals.length === 2 && prop.proposals.every((p) => gmod.FAMILIES.includes(p.family)), 'unknown family BLIND_TEST_OVERRIDE dropped; only FAMILIES whitelisted families survive');
  ok(prop.proposals[0].intensity === 1 && prop.proposals[0].count <= 4, 'proposal intensity clamped to 1 and count bounded <=4');
  ok(prop.proposals[1].mode === 'jitter' && prop.proposals[1].fault === null && prop.proposals[1].intensity === 0.1, 'invalid mode/fault fall back safely and negative intensity clamped to 0.1');
  ok(prop.previews.every((p) => p.lineage.tag === 'vlm_offline_preview_train_only' && !String(p.id).startsWith('bblind')), 'local preview Specs use train-only lineage and never blind ids');
  ok(injectRequests.length === 2 && injectRequests.every((r) => r.method === 'POST' && r.url === '/api/inject'), 'apply sent ONLY to trainer /api/inject endpoint');
  const allowedBodyKeys = new Set(['family', 'count', 'intensity', 'mode', 'fault', 'fromArchive']);
  ok(injectRequests.every((r) => Object.keys(r.body).every((k) => allowedBodyKeys.has(k)) && r.body.fromArchive === false && gmod.ALL_FAULTS.includes(r.body.fault) || (r.body.fault === 'none' && Object.keys(r.body).every((k) => allowedBodyKeys.has(k)))), 'injected bodies contain ONLY whitelist scenario parameters (no lineage/tag/seed/spec overrides)');
  const savedProp = fs.readFileSync(propOutFile, 'utf8');
  ok(!savedProp.includes(SECRET) && !JSON.stringify(prop.previews).includes('sealed_blind') && !JSON.stringify(prop.previews).includes('cloud_val_sealed') && injectRequests.every((r) => !JSON.stringify(r.body).includes('sealed_blind') && !JSON.stringify(r.body).includes('cloud_val_sealed')), 'proposal previews/injections contain no secrets and no sealed blind / cloud_val labels');

  assert.throws(() => vlm.resolveInjectEndpoint('https://x.example.com?seed=41000001'), /query/);
  assert.equal(vlm.resolveInjectEndpoint('https://x.example.com'), 'https://x.example.com/api/inject');
  assert.equal(vlm.resolveInjectEndpoint('https://x.example.com/api/inject'), 'https://x.example.com/api/inject');
  ok(true, 'resolveInjectEndpoint rejects query strings and normalizes to /api/inject');

  // 5. CLI end-to-end with env key (exit 0, key absent from stdout/stderr)
  const cliOut = `${root}/dist_test/vlm_cli_test.jsonl`;
  oddCallSeq = 1; // next call will be nominal (or 6)
  fs.writeFileSync(`${root}/dist_test/vlm_cli_input.json`, JSON.stringify(frames.slice(0, 200)));
  const run2 = spawnSync(process.execPath, ['scripts/vlm_odd_review.mjs', 'odd', '--input', `${root}/dist_test/vlm_cli_input.json`, '--hz', '0.2', '--max-calls', '1', '--min-wall-gap-ms', '0', '--out', cliOut], {
    encoding: 'utf8',
    env: { ...process.env, VLM_API_BASE: vlmBase, VLM_API_KEY: SECRET, VLM_MODEL: 'mock-vlm-cli' },
  });
  ok(run2.status === 0, `CLI odd subcommand exits 0 (stderr=${run2.stderr.trim().slice(0, 120)})`);
  ok(!run2.stdout.includes(SECRET) && !run2.stderr.includes(SECRET) && !fs.readFileSync(cliOut, 'utf8').includes(SECRET), 'CLI stdout/stderr/output file never leak VLM_API_KEY');

  console.log(`\nVLM OFFLINE TOOL TESTS PASSED: ${passed} checks`);
} finally {
  vlmServer.close();
  trainerServer.close();
}
