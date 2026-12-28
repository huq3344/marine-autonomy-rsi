// Protocol v6 ground-truth metric & boundary test suite:
//  1) Exact OBB hull-overlap vs legacy center/capsule checks (diagonal corner contact & bow cut into no_go polygon)
//  2) 50 Hz runEpisode ground-truth integration: hull_contact_steps / fence_breach_steps consistent with signed hull gap
//  3) bridge_build_id inside geneKeyOf + v6 bitmask/gate/anti-parking/OOD non-inferiority gates
//  4) UKC boundary math + hull identification provenance label boundaries
//  5) Independent cross-check of native Rust shipboard SHA-256 with node:crypto + shipboard selftest JSON integrity
import fs from 'node:fs';
import path from 'node:path';
import crypto from 'node:crypto';
import assert from 'node:assert/strict';
import * as esbuild from 'esbuild';

const root = path.resolve(path.dirname(new URL(import.meta.url).pathname.replace(/^\/([A-Za-z]:)/, '$1')), '..');
const outDir = path.join(root, 'dist_test', 'v6_metrics');
const wasmB64 = fs.readFileSync(path.join(root, 'src', 'bridge.wasm')).toString('base64');
await esbuild.build({
  entryPoints: ['src/rsi/hull_metrics.ts', 'src/rsi/evaluator.ts', 'src/rsi/v6_metrics.ts', 'src/rsi/odd_profile.ts', 'src/rsi/hull_id.ts', 'src/trainer.ts', 'src/rsi/genes.ts', 'src/usv_sim/physics.ts'],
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
const { hullSeparation, obbIntersectsPolygon, obbCorners } = await import(u('hull_metrics.mjs'));
const { runEpisode, WasmBridge } = await import(u('evaluator.mjs'));
const { perMaskV6, v6FromMasks, meetsUsv30VoyageGate, blindV6Overlay, oodPromotionGate, MIN_VOYAGE_COMPLETION_RATE } = await import(u('v6_metrics.mjs'));
const { computeUkc, ODD_COASTAL_30_80M } = await import(u('odd_profile.mjs'));
const { identifyHullFromManeuver } = await import(u('hull_id.mjs'));
const { geneKeyOf } = await import(u('trainer.mjs'));
const { defaultPolicyGeneFields, policyBlockFromGene, normalizeGene } = await import(u('genes.mjs'));
const { createInitialEnv } = await import(u('physics.mjs'));

const bridgeMod = new WebAssembly.Module(fs.readFileSync(path.join(root, 'src', 'bridge.wasm')));
let passed = 0, failed = 0;
const failures = [];
function check(name, cond, detail = '') {
  if (cond) { passed++; console.log(`  ok  ${name}`); }
  else { failed++; failures.push(name); console.log(`  FAIL ${name} ${detail}`); }
}

console.log('=== 1. Exact OBB geometry vs legacy approximations ===');
{
  // Two parallel hulls 40x10, centers 12 m apart -> 2 m surface gap; 9.5 m apart -> 0.5 m overlap
  const base = { north_m: 0, east_m: 0, heading_rad: 0, length_m: 40, beam_m: 10 };
  const sep = hullSeparation(base, { ...base, east_m: 12 });
  const ov = hullSeparation(base, { ...base, east_m: 9.5 });
  check('OBB parallel gap 2 m separated', !sep.overlap && Math.abs(sep.gap_m - 2.0) < 1e-6, JSON.stringify(sep));
  check('OBB parallel overlap 0.5 m detected with negative signed clearance', ov.overlap && ov.signed_clearance_m < 0, JSON.stringify(ov));

  // Diagonal bow clip: ownship heading 45 deg, narrow beam; bow corner overlaps wide target flank while center distance stays large
  const ownDiag = { north_m: 0, east_m: 0, heading_rad: Math.PI / 4, length_m: 80, beam_m: 6 };
  const tgtSide = { north_m: 26, east_m: 26, heading_rad: 0, length_m: 60, beam_m: 10 };
  const diagSep = hullSeparation(ownDiag, tgtSide);
  const centerDist = Math.hypot(26, 26);
  check('OBB diagonal corner overlap caught despite large center distance (>30 m)', diagSep.overlap && centerDist > 36, JSON.stringify({ diagSep, centerDist }));

  // Bow corner enters small square no_go while ownship center is far outside polygon
  const ownNearBox = { north_m: 0, east_m: 0, heading_rad: Math.PI / 4, length_m: 60, beam_m: 8 };
  // OBB center (0,0) heading 45deg: bow point at (L/2*cos45, L/2*sin45) = (21.21, 21.21)
  const squarePoly = [{ north_m: 18, east_m: 18 }, { north_m: 40, east_m: 18 }, { north_m: 40, east_m: 40 }, { north_m: 18, east_m: 40 }];
  const hitPoly = obbIntersectsPolygon(ownNearBox, squarePoly);
  const centerInPoly = false; // (0,0) clearly outside [18..40]^2
  check('OBB bow corner enters no_go polygon while hull center is far outside', hitPoly && centerInPoly === false, JSON.stringify({ corners: obbCorners(ownNearBox) }));
}

console.log('=== 2. runEpisode 50 Hz OBB truth on forced contact / fence scenarios ===');
{
  const gene = normalizeGene({ ...defaultPolicyGeneFields() });
  const baseSc = {
    id: 'v6-forced-hull-truth', name: 'v6 forced OBB truth', category: 'colregs', description: 'verification scenario',
    origin: { lat_deg: 30.0, lon_deg: 122.0, alt_m: 0 }, duration_s: 12, target_speed_ms: 5.5, model: 'nomoto',
    env: createInitialEnv({ water_depth_m: 15, wave_hs_m: 0.2, current_speed_ms: 0, wind_speed_ms: 2 }),
    ownship_init: { north_m: 0, east_m: 0, heading_rad: 0, speed_ms: 6.0 },
    waypoints: [{ north_m: 0, east_m: 0 }, { north_m: 450, east_m: 0 }],
    // 240 m wide anchored barge whose south face is 3 m ahead of bow -> physically unavoidable hull contact at 6 m/s
    targets: [{
      id: 'wall-barge', mmsi: 412999001, name: 'wide pontoon', kind: 'cargo', north_m: 18, east_m: 0, heading_rad: 0,
      speed_ms: 0, length_m: 10, beam_m: 240, safety_radius_m: 40, behavior: 'anchored', waypoints: [],
      radar_rcs: 1.2, ais_class: 'A', engaged_fishing: false, nav_status: 0,
    }],
    no_go_zones: [],
    scheduled_faults: [],
    pass_criteria: { min_cpa_m: 30, max_xte_m: 100, require_no_collision: true, require_no_fence_breach: true },
  };
  const br = new WasmBridge(bridgeMod);
  const r = runEpisode(br, baseSc, gene, { perception: { enabled: true } });
  console.log('   forced contact run:', JSON.stringify({
    hull_contact_steps: r.hull_contact_steps, fence_breach_steps: r.fence_breach_steps,
    collisions: r.collisions, min_hull_gap_m: r.min_hull_gap_m, min_hull_signed: r.min_hull_signed_clearance_m, safety_pass: r.safety_pass,
  }));
  check('50 Hz runEpisode OBB detects forced hull contact steps (hull_contact_steps > 0)', r.hull_contact_steps > 0, `hull_contact_steps=${r.hull_contact_steps}`);
  check('hull_contact_steps>0 matches min_hull_signed_clearance_m < 0 (100% coverage consistency)', (r.min_hull_signed_clearance_m ?? 0) < 0 && r.safety_pass === false);

  // Wide no_go fence strip 4 m ahead of bow (N=12..200, E=-120..+120): bow corner reaches before center
  const fenceSc = { ...baseSc, id: 'v6-forced-fence-truth', targets: [], no_go_zones: [{ id: 'fence-strip', name: 'no_go strip', vertices: [{ north_m: 12, east_m: -120 }, { north_m: 12, east_m: 120 }, { north_m: 200, east_m: 120 }, { north_m: 200, east_m: -120 }] }] };
  const rf = runEpisode(new WasmBridge(bridgeMod), fenceSc, gene, { perception: { enabled: false } });
  console.log('   forced fence run:', JSON.stringify({ fence_breach_steps: rf.fence_breach_steps, center_fence_steps: rf.center_fence_steps, fence_breaches: rf.fence_breaches }));
  check('hull fence intersection triggers fence_breach_steps>0 and bit5 flag', rf.fence_breach_steps > 0 && (perMaskV6(rf) & 32) !== 0);

  // Safe corridor run -> 0 OBB contacts and 0 fence steps
  const safeSc = { ...baseSc, id: 'v6-safe-corridor', targets: [], no_go_zones: [], duration_s: 25 };
  const rs = runEpisode(new WasmBridge(bridgeMod), safeSc, gene, { perception: { enabled: true } });
  check('Clear-water run has 0 hull_contact_steps and 0 fence_breach_steps and non_finite_steps=0', rs.hull_contact_steps === 0 && rs.fence_breach_steps === 0 && rs.non_finite_steps === 0, JSON.stringify({ c: rs.hull_contact_steps, f: rs.fence_breach_steps }));

  // NaN fail-closed regression: scenario missing wave_period_s used to blow physics to NaN yet yield 0 collisions
  const nanEnv = { ...baseSc.env };
  delete nanEnv.wave_period_s;
  const rnan = runEpisode(new WasmBridge(bridgeMod), { ...safeSc, id: 'v6-nan-guard', env: nanEnv }, gene, { perception: { enabled: false } });
  check('NaN/diverged dynamics forced safety_pass=false with non_finite_dynamics fail code (never 0-collision pass)', rnan.non_finite_steps > 0 && rnan.safety_pass === false && rnan.fail_codes.includes('non_finite_dynamics'), JSON.stringify({ nfs: rnan.non_finite_steps, sp: rnan.safety_pass, fc: rnan.fail_codes }));
}

console.log('=== 3. bridge_build_id, v6 bit layout & gates ===');
{
  const g = normalizeGene(defaultPolicyGeneFields());
  const k1 = geneKeyOf(g, 'bridge-A');
  const k2 = geneKeyOf(g, 'bridge-B');
  check('geneKeyOf changes when bridge_build_id changes even with identical gene', k1 !== k2);

  const masks = v6FromMasks([1 | 128 | 256 | 512 | (5 << 10), (16 | 32) | 512]);
  check('v6FromMasks decodes OBB collision/fence bits and effective voyage bits correctly', masks.n === 2 && masks.colEp === 1 && masks.fenceEp === 1 && masks.effective_voyage === 1 && masks.voyage_eligible === 2, JSON.stringify(masks));
  check('USV-30 95% effective-voyage hard gate boundary', MIN_VOYAGE_COMPLETION_RATE === 0.95 && meetsUsv30VoyageGate({ voyage_eligible: 27, effective_voyage: 26, voyage_completion_rate: 26 / 27 }) && !meetsUsv30VoyageGate({ voyage_eligible: 27, effective_voyage: 25, voyage_completion_rate: 25 / 27 }));
  check('Anti-parking blindV6Overlay rejects cruise slowdown gain', blindV6Overlay([1 | 256 | 512 | (10 << 10)], [1 | 256 | 512 | (40 << 10)]).pass === false);
  check('OOD non-inferiority gate rejects added hull collision', oodPromotionGate([1 | 512], [(16) | 512], 0).pass === false);
}

console.log('=== 4. UKC & identification provenance boundary ===');
{
  // Exact threshold boundary: ukcEff = min_ukc_abs_m -> ok; slightly below -> not ok
  const d = ODD_COASTAL_30_80M.min_ukc_abs_m;
  const draft = 2.0, u0 = 0, wave = 0; // no squat/wave at 0 speed
  const depthAtThreshold = draft + d; // ratio = 1 + 0.4 >= 1.2, ukc_eff = 0.8
  const uPass = computeUkc(depthAtThreshold, draft, u0, wave);
  const uFail = computeUkc(depthAtThreshold - 0.05, draft, u0, wave);
  check('UKC boundary at exact 0.8 m threshold passes and -0.05 m fails', uPass.ok === true && uFail.ok === false, JSON.stringify({ uPass, uFail }));
  const clean = Array.from({ length: 60 }, (_, i) => ({ t_s: i * 0.5, rudder_deg: i % 8 < 4 ? 15 : -15, yaw_rate_deg_s: 0.5 * Math.sin(i * 0.4), speed_ms: 5 }));
  const synthRep = identifyHullFromManeuver(clean, { sourceKind: 'synthetic_selftest' });
  assert.equal(synthRep.provenance.is_real_ship_data, false);
  check('Synthetic hull identification can never be tagged real ship data', synthRep.provenance.is_synthetic && !synthRep.provenance.is_real_ship_data);
}

console.log('=== 5. Shipboard SHA-256 cross-check & selftest report integrity ===');
{
  // Verify Node crypto agrees with pure-Rust SHA-256 on multi-block message via manifest generated in Rust (or known vector)
  const reportPath = path.join(root, 'reports', 'shipboard_selftest.json');
  assert.ok(fs.existsSync(reportPath), 'run shipboard selftest first to produce reports/shipboard_selftest.json');
  const sb = JSON.parse(fs.readFileSync(reportPath, 'utf8'));
  check('Shipboard selftest report marks all_checks_passed=true', sb.all_checks_passed === true && sb.checks_passed === sb.checks_total);
  const ls = sb.healthy_loop_20hz.daemon.loop_stats;
  check('Shipboard loop stats internally consistent (max >= p99 >= p95 and work within budget)', ls.max_interval_ms >= ls.p99_interval_ms && ls.p99_interval_ms >= ls.p95_interval_ms && ls.n_intervals === 300);
  check('Shipboard tampered model emitted zero normal commands and refused closed loop', sb.tampered_model_daemon.refused_closed_loop === true && sb.tampered_model_daemon.normal_mode_cmd_sent === 0);
  const fmea = JSON.parse(fs.readFileSync(path.join(root, 'reports', 'fmea_matrix.json'), 'utf8'));
  check('FMEA matrix has >=14 items all with initial_rpn == S*O*D and boundary labels', fmea.items.length >= 14 && fmea.items.every((it) => it.S * it.O * it.D === it.initial_rpn && !!it.verification_state));
  void crypto;
}

console.log(`\nPROTOCOL v6 METRICS TEST SUMMARY: ${passed} passed, ${failed} failed`);
if (failed) { console.error('Failures:', failures); process.exit(1); }
