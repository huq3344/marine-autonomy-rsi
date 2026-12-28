// Online protocol-v6 verification against production Pages gateway + Worker WASM bridge:
//  1) USV-30 (all 30 BENCHMARK_SCENARIOS) evaluated with cloud incumbent champion + V6_PERCEPTION
//     via POST /api/preview (v6 OBB truth, graded CPA, effective_voyage fields).
//  2) Repeat determinism check: re-running identical scenarios online yields identical metrics.
//  3) Cross-environment parity: cloud Worker runEpisode vs local Node runEpisode on the same
//     bridge.wasm, same gene and same V6_PERCEPTION produces identical results.
import fs from 'node:fs';
import path from 'node:path';
import assert from 'node:assert/strict';
import * as esbuild from 'esbuild';

const ROOT = path.resolve(path.dirname(new URL(import.meta.url).pathname.replace(/^\/([A-Za-z]:)/, '$1')), '..');
const outDir = path.join(ROOT, 'dist_test', 'online_v6');
fs.mkdirSync(outDir, { recursive: true });
const wasmB64 = fs.readFileSync(path.join(ROOT, 'src', 'bridge.wasm')).toString('base64');

await esbuild.build({
  entryPoints: ['src/rsi/evaluator.ts', 'src/rsi/raw_perception.ts', 'src/usv_sim/scenarios.ts'],
  bundle: true, platform: 'node', format: 'esm', outdir: outDir, outExtension: { '.js': '.mjs' }, entryNames: '[name]', logLevel: 'silent',
  plugins: [{
    name: 'wasm-module',
    setup(build) {
      build.onResolve({ filter: /bridge\.wasm$/ }, () => ({ path: 'bridge.wasm', namespace: 'wasm-mod' }));
      build.onLoad({ filter: /.*/, namespace: 'wasm-mod' }, () => ({
        contents: `const u8 = Uint8Array.from(atob(${JSON.stringify(wasmB64)}), c => c.charCodeAt(0)); export default new WebAssembly.Module(u8);`,
        loader: 'js',
      }));
    },
  }],
});
const u = (n) => 'file://' + path.join(outDir, n).replace(/\\/g, '/');
const { runEpisode, WasmBridge } = await import(u('evaluator.mjs'));
const { V6_PERCEPTION } = await import(u('raw_perception.mjs'));
const { BENCHMARK_SCENARIOS } = await import(u('scenarios.mjs'));
assert.equal(BENCHMARK_SCENARIOS.length, 30);

const GATEWAY = process.env.RSI_GATEWAY || 'https://marine-autonomy-rsi.pages.dev';
async function fetchJson(url, init = {}, timeoutMs = 90000) {
  const ctrl = new AbortController();
  const timer = setTimeout(() => ctrl.abort(new Error('timeout')), timeoutMs);
  try {
    const r = await fetch(url, { ...init, signal: ctrl.signal });
    const text = await r.text();
    let j = null;
    try { j = JSON.parse(text); } catch {}
    if (!r.ok || !j) {
      const code = (text.match(/Error\s+\d{3,4}/) || [''])[0] || (j && j.error) || text.slice(0, 60);
      throw new Error(`HTTP ${r.status} ${code}`);
    }
    return j;
  } finally { clearTimeout(timer); }
}
async function previewOnline(scenario, compare = false) {
  let lastErr = null;
  for (let attempt = 0; attempt < 3; attempt++) {
    try {
      return await fetchJson(`${GATEWAY}/api/preview`, {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ scenario, compare }),
      }, 120000);
    } catch (e) {
      lastErr = e;
      await new Promise((r) => setTimeout(r, 1500 * (attempt + 1)));
    }
  }
  throw lastErr;
}
const geneId = (g) => JSON.stringify(g);

const st = await fetchJson(`${GATEWAY}/api/status`);
assert.equal(st.protocol_version, 6, 'online DO protocol_version must be 6');
console.log(`Online status ok: phase=${st.phase}, running=${st.running}, bridge=${st.bridge_build_id}`);

const results = new Array(30).fill(null);
const tStart = Date.now();
let cursor = 0;
async function workerLoop() {
  while (cursor < 30) {
    const idx = cursor++;
    const t0 = Date.now();
    const r = await previewOnline(BENCHMARK_SCENARIOS[idx], idx === 0);
    assert.equal(r.ok, true);
    assert.equal(r.perception_mode, 'raw_plots');
    results[idx] = {
      index: idx,
      id: BENCHMARK_SCENARIOS[idx].id,
      wall_s: Number(((Date.now() - t0) / 1000).toFixed(2)),
      champion_gene: r.champion_gene,
      bridge_build_id: r.bridge_build_id,
      perception_mode: r.perception_mode,
      champion: Object.fromEntries(Object.entries(r.champion).filter(([k]) => !['trail', 'targets_trail', 'triggered_rules'].includes(k))),
      baseline: idx === 0 && r.baseline ? Object.fromEntries(Object.entries(r.baseline).filter(([k]) => !['trail', 'targets_trail', 'triggered_rules'].includes(k))) : undefined,
    };
    const c = results[idx].champion;
    console.log(`[${String(idx).padStart(2)}] ${results[idx].id} safe=${c.safety_pass} effV=${c.effective_voyage} goal=${c.final_wp_reached} hullSteps=${c.hull_contact_steps} minHull=${c.min_hull_gap_m} (${results[idx].wall_s}s)`);
  }
}
await previewOnline(BENCHMARK_SCENARIOS[0], true); // warm champion cache on entry isolate
await Promise.all([workerLoop(), workerLoop()]);
const wallTotalS = Number(((Date.now() - tStart) / 1000).toFixed(1));

// Group by champion_gene (gene may be promoted mid-run by DO; never mix genes in one pass-rate claim)
const groups = new Map();
for (const r of results) {
  const k = geneId(r.champion_gene);
  if (!groups.has(k)) groups.set(k, []);
  groups.get(k).push(r);
}
const groupSummaries = [...groups.entries()].map(([k, arr]) => {
  const pure = arr.filter((x) => x.champion.voyage_eligible);
  const effV = pure.filter((x) => x.champion.effective_voyage).length;
  const safeN = arr.filter((x) => x.champion.safety_pass).length;
  const hullCol = arr.filter((x) => (x.champion.hull_contact_steps || 0) > 0).length;
  const hullFence = arr.filter((x) => (x.champion.fence_breach_steps || 0) > 0).length;
  const nonFinite = arr.filter((x) => (x.champion.non_finite_steps || 0) > 0).length;
  return {
    group_size: arr.length,
    pure_voyage_n: pure.length,
    effective_voyage_count: effV,
    effective_voyage_rate: pure.length ? effV / pure.length : null,
    safety_pass_count: safeN,
    hull_collision_episodes: hullCol,
    hull_fence_episodes: hullFence,
    non_finite_episodes: nonFinite,
    fails: arr.filter((x) => !x.champion.safety_pass || !x.champion.effective_voyage).map((x) => `${x.index}:${x.id}`),
    pol_mode: JSON.parse(k).pol_mode,
    shield_min_cpa_m: JSON.parse(k).shield_min_cpa_m,
  };
});
console.log('Gene-group summaries:', JSON.stringify(groupSummaries, null, 2));

// Determinism: pick 4 indices (including collision-sensitive ones) and run twice more online
const detIdx = [2, 7, 11, 24];
const determinism = [];
for (const idx of detIdx) {
  const a = await previewOnline(BENCHMARK_SCENARIOS[idx], false);
  const b = await previewOnline(BENCHMARK_SCENARIOS[idx], false);
  const keys = ['safety_pass', 'reward', 'hull_contact_steps', 'fence_breach_steps', 'final_wp_dist_m', 'min_hull_gap_m', 'cpa_min_margin_m', 'effective_voyage', 'max_xte_m'];
  const sameAB = a.champion_gene && JSON.stringify(a.champion_gene) === JSON.stringify(b.champion_gene)
    && keys.every((k) => JSON.stringify(a.champion[k]) === JSON.stringify(b.champion[k]));
  // Also compare to first pass when the gene matches
  const sameAsFirst = JSON.stringify(results[idx].champion_gene) === JSON.stringify(a.champion_gene)
    && keys.every((k) => JSON.stringify(a.champion[k]) === JSON.stringify(results[idx].champion[k]));
  determinism.push({ index: idx, id: BENCHMARK_SCENARIOS[idx].id, two_consecutive_identical: sameAB, matches_first_pass: sameAsFirst });
  console.log(`Determinism #${idx} (${BENCHMARK_SCENARIOS[idx].id}): consecutive=${sameAB}, matchesFirst=${sameAsFirst}`);
  assert(sameAB, `two consecutive online runs must be identical for scenario ${idx}`);
}

// Local vs cloud cross-environment parity for 3 scenarios using exact returned champion_gene
const bridgeMod = new WebAssembly.Module(fs.readFileSync(path.join(ROOT, 'src', 'bridge.wasm')));
const parity = [];
for (const idx of [0, 2, 11]) {
  const rec = results[idx];
  const br = new WasmBridge(bridgeMod);
  const local = runEpisode(br, BENCHMARK_SCENARIOS[idx], rec.champion_gene, { perception: V6_PERCEPTION });
  const keys = ['safety_pass', 'reward', 'hull_contact_steps', 'fence_breach_steps', 'final_wp_dist_m', 'min_hull_gap_m', 'cpa_min_margin_m', 'effective_voyage', 'max_xte_m'];
  const diffs = keys.filter((k) => JSON.stringify(local[k]) !== JSON.stringify(rec.champion[k])).map((k) => ({ key: k, local: local[k], cloud: rec.champion[k] }));
  parity.push({ index: idx, id: rec.id, exact_match: diffs.length === 0, diffs });
  console.log(`Cloud vs Local parity #${idx} (${rec.id}): exact=${diffs.length === 0}`, diffs);
}

const fullGroup = groupSummaries.find((g) => g.group_size === 30);
const report = {
  generated_at: new Date().toISOString(),
  gateway: GATEWAY,
  bridge_build_id: st.bridge_build_id,
  protocol_version: st.protocol_version,
  perception_config: V6_PERCEPTION,
  planned_episodes: 30,
  completed_episodes: results.filter(Boolean).length,
  wall_total_s: wallTotalS,
  gene_group_count: groupSummaries.length,
  gene_groups: groupSummaries,
  full_30_same_champion_pass: fullGroup ? {
    pure_voyage_n: fullGroup.pure_voyage_n,
    effective_voyage_count: fullGroup.effective_voyage_count,
    effective_voyage_rate: fullGroup.effective_voyage_rate,
    meets_95pct_gate: fullGroup.pure_voyage_n === 27 && (fullGroup.effective_voyage_rate ?? 0) >= 0.95 - 1e-9,
    hull_collision_episodes: fullGroup.hull_collision_episodes,
    hull_fence_episodes: fullGroup.hull_fence_episodes,
  } : null,
  determinism_all_pass: determinism.every((d) => d.two_consecutive_identical),
  determinism,
  local_cloud_parity_all_exact: parity.every((p) => p.exact_match),
  local_cloud_parity: parity,
  episodes: results,
};
const outFile = path.join(ROOT, 'reports', 'online_v6_usv30_verification.json');
fs.mkdirSync(path.dirname(outFile), { recursive: true });
fs.writeFileSync(outFile, JSON.stringify(report, null, 2));
console.log(`Saved ${outFile}`);
assert(report.determinism_all_pass, 'online determinism failed');
assert(report.local_cloud_parity_all_exact, 'local vs cloud parity mismatch (check if bridge build differs or champion gene mismatch)');
console.log('ONLINE V6 VERIFICATION COMPLETE');
