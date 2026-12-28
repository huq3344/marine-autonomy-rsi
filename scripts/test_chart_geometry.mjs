import * as esbuild from 'esbuild';
esbuild.buildSync({ entryPoints: ['src/rsi/chart_source.ts'], bundle: true, platform: 'node', format: 'esm', outfile: 'dist_test/chart_source.mjs' });
const m = await import('../dist_test/chart_source.mjs');
const { pointInPolygon } = await import('../src/usv_sim/coords.ts').catch(() => ({}));
for (const b of m.CURATED_CHARTS) {
  const { landPolys, seamarks } = m.polygonizeChartBundle(b, 1950);
  const landArea = landPolys.reduce((s, p) => s + m.polygonAreaM2(p.vertices), 0);
  const boxArea = 4 * 1.95 * 1000 * 1.95 * 1000;
  let ok = 0, minClearAll = Infinity, wpCounts = [];
  for (let seed = 101; seed <= 110; seed++) {
    try {
      const sc = m.buildRealChartScenario(b, seed, { simTraffic: false });
      ok++;
      wpCounts.push(sc.waypoints.length);
      for (const w of sc.waypoints) minClearAll = Math.min(minClearAll, m.minLandClearance(w, landPolys, true));
    } catch (e) { console.log('FAIL seed', seed, e.message); }
  }
  // Grounding test: shoot points at first 5 large islands from outside; they must never remain inside
  let groundPass = true;
  for (const poly of landPolys.slice(0, 5)) {
    const cx = poly.vertices.reduce((a, v) => a + v.north_m, 0) / poly.vertices.length;
    const cy = poly.vertices.reduce((a, v) => a + v.east_m, 0) / poly.vertices.length;
    const g = m.resolveSolidGrounding(cx, cy, landPolys, 6);
    // Import pointInPolygon via bundled module? check polygon area manually via ray cast
    const inside = (p, verts) => { let c = false; for (let i = 0, j = verts.length - 1; i < verts.length; j = i++) { const xi = verts[i].east_m, yi = verts[i].north_m, xj = verts[j].east_m, yj = verts[j].north_m; if (((yi > p.north_m) !== (yj > p.north_m)) && (p.east_m < (xj - xi) * (p.north_m - yi) / (yj - yi + 1e-12) + xi)) c = !c; } return c; };
    if (inside({ north_m: g.north, east_m: g.east }, poly.vertices)) groundPass = false;
  }
  console.log(`${b.id.padEnd(15)} landPolys=${String(landPolys.length).padStart(2)} landArea%=${(100 * landArea / boxArea).toFixed(1).padStart(5)} seamarks=${seamarks.length} routesOk=${ok}/10 wpRange=${Math.min(...wpCounts)}-${Math.max(...wpCounts)} minWpClear=${minClearAll.toFixed(0)}m groundResolveOK=${groundPass}`);
}
