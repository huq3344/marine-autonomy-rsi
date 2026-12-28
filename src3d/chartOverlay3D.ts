/**
 * 3D rendering helpers for real nautical chart data (OpenSeaMap + OSM vector geometry).
 * Lives entirely in our own src3d/ wrapper — original USV Sim Lab files are untouched.
 *
 * - Solid island/rock landform meshes built from the EXACT chart no_go polygons
 *   passed to Rust (so visual geometry === decision constraint geometry).
 * - IALA-style buoys & lighthouses at real seamark positions.
 * - OpenSeaMap base + seamark raster tiles projected onto the 3D sea surface in
 *   Web-Mercator coordinates (north-up aligned).
 *
 * P0 smoothness pass (visual style unchanged):
 * - Terrain is merged into a handful of material buckets (<= 7 draw calls vs ~150).
 * - Seamarks use shared geometries/materials via InstancedMesh (<= 11 draw calls vs ~135).
 * - Chart tiles load fully before a single CanvasTexture upload (no per-tile re-upload).
 */
import * as THREE from 'three';

function disposeGroupResources(obj: THREE.Object3D) {
  obj.traverse((o) => {
    const m = o as THREE.Mesh;
    if (m.isMesh || (o as THREE.Line).isLine) {
      m.geometry?.dispose();
      const mat = m.material as THREE.Material | THREE.Material[] | undefined;
      if (Array.isArray(mat)) mat.forEach((x) => x.dispose());
      else mat?.dispose();
    }
  });
}

interface NedPt { north_m: number; east_m: number }

const FEATURE_STYLE: Record<string, { top: number; side: number; line: number }> = {
  land: { top: 0x3f5d3a, side: 0x4b4a45, line: 0xfbbf24 },
  reef: { top: 0x6b6258, side: 0x44403c, line: 0xf97316 },
  shoal: { top: 0x14b8a6, side: 0x0d9488, line: 0x2dd4bf },
};

export function rebuildChartTerrainGroup(group: THREE.Group, zones: any[]): void {
  disposeGroupResources(group);
  group.clear();

  // Material buckets: all polygons of the same feature kind share one merged geometry.
  // Non-indexed triangles -> computeVertexNormals() yields identical flat face normals.
  const landCap: number[] = [];
  const reefCap: number[] = [];
  const shoalCap: number[] = [];
  const landSide: number[] = [];
  const reefSide: number[] = [];
  const landLine: number[] = [];
  const reefLine: number[] = [];

  for (const z of zones || []) {
    const kind = String(z.chart_kind || (z.is_chart_obstacle ? 'land' : 'fence'));
    if (kind === 'fence' || !Array.isArray(z.vertices) || z.vertices.length < 3) continue;
    const verts: NedPt[] = z.vertices;
    const hTop = kind === 'shoal' ? 0.45 : Math.max(3, Math.min(48, Number(z.height_m) || 18));

    if (kind === 'shoal') {
      // Shallow water / shoal: flat translucent turquoise patch
      const contour = verts.map((v) => new THREE.Vector2(v.east_m, v.north_m));
      const tris = THREE.ShapeUtils.triangulateShape(contour, []);
      for (const t of tris) {
        for (const idx of t) shoalCap.push(verts[idx].east_m, 0.55, -verts[idx].north_m);
      }
      continue;
    }

    const isReef = kind === 'reef';
    const capDst = isReef ? reefCap : landCap;
    const sideDst = isReef ? reefSide : landSide;
    const lineDst = isReef ? reefLine : landLine;

    // Land / reef solid landform: triangulated plateau cap + outward-sloped rock skirts
    const contour = verts.map((v) => new THREE.Vector2(v.east_m, v.north_m));
    const tris = THREE.ShapeUtils.triangulateShape(contour, []);
    let area2 = 0;
    for (let i = 0; i < verts.length; i++) {
      const a = verts[i], b = verts[(i + 1) % verts.length];
      area2 += a.east_m * b.north_m - b.east_m * a.north_m;
    }
    const orient = area2 >= 0 ? 1 : -1; // CCW in (east,north) -> outward normal (dn, -de)
    const edgeN: Array<[number, number]> = [];
    for (let i = 0; i < verts.length; i++) {
      const a = verts[i], b = verts[(i + 1) % verts.length];
      const dn = b.north_m - a.north_m, de = b.east_m - a.east_m, L = Math.hypot(dn, de) || 1;
      edgeN.push([(dn / L) * orient, (-de / L) * orient]);
    }
    const outNx: number[] = [], outNy: number[] = [];
    for (let i = 0; i < verts.length; i++) {
      const p = edgeN[(i + edgeN.length - 1) % edgeN.length], q = edgeN[i];
      let nx = p[0] + q[0], ny = p[1] + q[1];
      const L = Math.hypot(nx, ny) || 1;
      nx /= L; ny /= L;
      // Limit miter overshoot on sharp capes
      if (nx * q[0] + ny * q[1] < 0.5) { nx = q[0]; ny = q[1]; }
      outNx.push(nx); outNy.push(ny);
    }

    for (const t of tris) {
      for (const idx of t) {
        const v = verts[idx];
        // Exact polygon boundary (no centroid scaling) so visible cap === obstacle geometry
        const rel = 0.86 + 0.14 * Math.sin(v.east_m * 0.017 + v.north_m * 0.013);
        capDst.push(v.east_m, hTop * rel, -v.north_m);
      }
    }

    for (let i = 0; i < verts.length; i++) {
      const a = verts[i], b = verts[(i + 1) % verts.length];
      const j = (i + 1) % verts.length;
      // Outward normal from signed polygon orientation; flare skirt by fixed 22m
      const tx0 = a.east_m, tn0 = a.north_m;
      const tx1 = b.east_m, tn1 = b.north_m;
      const bx0 = tx0 + outNx[i] * 22, bn0 = tn0 + outNy[i] * 22;
      const bx1 = tx1 + outNx[j] * 22, bn1 = tn1 + outNy[j] * 22;
      sideDst.push(
        tx0, hTop * 0.86, -tn0, bx0, -6, -bn0, bx1, -6, -bn1,
        tx0, hTop * 0.86, -tn0, bx1, -6, -bn1, tx1, hTop * 0.86, -tn1,
      );
      // Shoreline segment (beach / warning waterline) as explicit line segment pairs
      lineDst.push(bx0, 0.7, -bn0, bx1, 0.7, -bn1);
    }
  }

  const addMesh = (pos: number[], mat: THREE.Material) => {
    if (pos.length === 0) return;
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
    g.computeVertexNormals();
    group.add(new THREE.Mesh(g, mat));
  };
  const addLine = (pos: number[], color: number, opacity: number) => {
    if (pos.length === 0) return;
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
    group.add(new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color, transparent: true, opacity })));
  };

  const capStd = (color: number) =>
    new THREE.MeshStandardMaterial({ color, roughness: 0.92, metalness: 0.02, flatShading: true, side: THREE.DoubleSide });
  const sideStd = (color: number) =>
    new THREE.MeshStandardMaterial({ color, roughness: 0.95, flatShading: true, side: THREE.DoubleSide });

  addMesh(landCap, capStd(FEATURE_STYLE.land.top));
  addMesh(reefCap, capStd(FEATURE_STYLE.reef.top));
  addMesh(
    shoalCap,
    new THREE.MeshBasicMaterial({ color: FEATURE_STYLE.shoal.top, transparent: true, opacity: 0.22, side: THREE.DoubleSide, depthWrite: false })
  );
  addMesh(landSide, sideStd(0x4f5c40));
  addMesh(reefSide, sideStd(FEATURE_STYLE.reef.side));
  addLine(landLine, 0xfbbf24, 0.85);
  addLine(reefLine, 0xfb923c, 0.95);
}

// ---------------- Seamarks: shared geometry/materials + InstancedMesh ----------------

const SEAMARK_GEO = {
  lhTower: new THREE.CylinderGeometry(1.4, 2.2, 14, 10).translate(0, 6.5, 0),
  lhCap: new THREE.CylinderGeometry(1.6, 1.6, 1.8, 10).translate(0, 14.2, 0),
  body: new THREE.CylinderGeometry(1.1, 1.6, 2.4, 10).translate(0, 1.1, 0),
  mast: new THREE.CylinderGeometry(0.25, 0.45, 3.4, 8).translate(0, 3.6, 0),
  beacon: new THREE.SphereGeometry(0.65, 8, 6),
};

const SEAMARK_MAT = {
  red: new THREE.MeshStandardMaterial({ color: 0xdc2626, roughness: 0.5 }),
  green: new THREE.MeshStandardMaterial({ color: 0x16a34a, roughness: 0.5 }),
  yellow: new THREE.MeshStandardMaterial({ color: 0xfacc15, roughness: 0.5 }),
  white: new THREE.MeshStandardMaterial({ color: 0xf8fafc, roughness: 0.6 }),
};

const BEACON_MAT = {
  red: new THREE.MeshBasicMaterial({ color: 0xff3344 }),
  green: new THREE.MeshBasicMaterial({ color: 0x22ff88 }),
  yellow: new THREE.MeshBasicMaterial({ color: 0xffe066 }),
};

const SEAMARK_BUCKET_DEFS: Array<{ key: string; geo: THREE.BufferGeometry; mat: THREE.Material }> = [
  { key: 'lh_tower', geo: SEAMARK_GEO.lhTower, mat: SEAMARK_MAT.white },
  { key: 'lh_cap', geo: SEAMARK_GEO.lhCap, mat: SEAMARK_MAT.red },
  { key: 'body_red', geo: SEAMARK_GEO.body, mat: SEAMARK_MAT.red },
  { key: 'body_green', geo: SEAMARK_GEO.body, mat: SEAMARK_MAT.green },
  { key: 'body_yellow', geo: SEAMARK_GEO.body, mat: SEAMARK_MAT.yellow },
  { key: 'mast_red', geo: SEAMARK_GEO.mast, mat: SEAMARK_MAT.red },
  { key: 'mast_green', geo: SEAMARK_GEO.mast, mat: SEAMARK_MAT.green },
  { key: 'mast_yellow', geo: SEAMARK_GEO.mast, mat: SEAMARK_MAT.yellow },
  { key: 'beacon_red', geo: SEAMARK_GEO.beacon, mat: BEACON_MAT.red },
  { key: 'beacon_green', geo: SEAMARK_GEO.beacon, mat: BEACON_MAT.green },
  { key: 'beacon_yellow', geo: SEAMARK_GEO.beacon, mat: BEACON_MAT.yellow },
];

/** Removes seamark instances without disposing module-shared geometries/materials. */
export function disposeSeamarkGroup(group: THREE.Group): void {
  for (let i = group.children.length - 1; i >= 0; i--) {
    const c = group.children[i];
    group.remove(c);
    const inst = c as THREE.InstancedMesh;
    if ((inst as unknown as { isInstancedMesh?: boolean }).isInstancedMesh) inst.dispose();
  }
}

export function rebuildSeamarkGroup(group: THREE.Group, seamarks: any[]): void {
  disposeSeamarkGroup(group);
  const list = (seamarks || []).slice(0, 45);
  if (list.length === 0) return;

  const buckets = new Map<string, THREE.Matrix4[]>();
  const push = (key: string, east: number, y: number, north: number) => {
    let arr = buckets.get(key);
    if (!arr) { arr = []; buckets.set(key, arr); }
    const m = new THREE.Matrix4();
    m.makeTranslation(east, y, -north);
    arr.push(m);
  };

  for (const s of list) {
    const t = String(s.type || '');
    const isLighthouse = t.includes('lighthouse');
    const isPort = t.includes('port') || String(s.colour).includes('red');
    const isStbd = t.includes('starboard') || String(s.colour).includes('green');
    const matKey = isPort ? 'red' : isStbd ? 'green' : 'yellow';
    const east = Number(s.east_m) || 0;
    const north = Number(s.north_m) || 0;
    // Original group offset y = 0.4 + child local y offsets
    if (isLighthouse) {
      push('lh_tower', east, 0.4 + 6.5, north);
      push('lh_cap', east, 0.4 + 14.2, north);
      push(`beacon_${matKey}`, east, 0.4 + 15.5, north);
    } else {
      push(`body_${matKey}`, east, 0.4 + 1.1, north);
      push(`mast_${matKey}`, east, 0.4 + 3.6, north);
      push(`beacon_${matKey}`, east, 0.4 + 5.5, north);
    }
  }

  for (const def of SEAMARK_BUCKET_DEFS) {
    const mats = buckets.get(def.key);
    if (!mats || mats.length === 0) continue;
    const inst = new THREE.InstancedMesh(def.geo, def.mat, mats.length);
    for (let i = 0; i < mats.length; i++) inst.setMatrixAt(i, mats[i]);
    inst.instanceMatrix.needsUpdate = true;
    inst.frustumCulled = false;
    group.add(inst);
  }
}

// ---------------- OpenSeaMap raster tile projection onto 3D sea surface ----------------

function mercatorPx(lat: number, lon: number, z: number): { px: number; py: number; mPerPx: number } {
  const n = 2 ** z;
  const size = n * 256;
  const sinLat = Math.sin(Math.max(-85, Math.min(85, lat)) * Math.PI / 180);
  const px = ((lon + 180) / 360) * size;
  const py = (0.5 - Math.log((1 + sinLat) / (1 - sinLat)) / (4 * Math.PI)) * size;
  const mPerPx = (2 * Math.PI * 6378137 * Math.cos(lat * Math.PI / 180)) / size;
  return { px, py, mPerPx };
}

export function createSeaChartOverlay() {
  const group = new THREE.Group();
  group.name = 'openseamap_chart_overlay';
  let lastOriginKey = '';
  let disposed = false;
  let generation = 0;
  const meshes: THREE.Mesh[] = [];
  const textures: THREE.CanvasTexture[] = [];

  function clearPlanes() {
    generation += 1; // invalidate any in-flight tile loads from the previous chart
    for (const m of meshes) { group.remove(m); m.geometry.dispose(); (m.material as THREE.Material).dispose(); }
    for (const t of textures) t.dispose();
    meshes.length = 0; textures.length = 0;
  }

  function loadTile(urls: string[], gen: number): Promise<HTMLImageElement | null> {
    return new Promise((resolve) => {
      let settled = false;
      const finish = (img: HTMLImageElement | null) => {
        if (settled) return;
        settled = true;
        window.clearTimeout(timer);
        resolve(gen === generation && !disposed ? img : null);
      };
      const timer = window.setTimeout(() => finish(null), 10000);
      const tryLoad = (idx: number) => {
        if (settled) return;
        if (disposed || gen !== generation || idx >= urls.length) { finish(null); return; }
        const img = new Image();
        img.crossOrigin = 'anonymous';
        img.onload = () => finish(img);
        img.onerror = () => tryLoad(idx + 1);
        img.src = urls[idx];
      };
      tryLoad(0);
    });
  }

  async function buildPlane(
    gen: number,
    origin: { lat_deg: number; lon_deg: number },
    layer: 'base' | 'seamark',
    z: number,
    halfSpanM: number,
    y: number,
    opacity: number
  ) {
    const c0 = mercatorPx(origin.lat_deg, origin.lon_deg, z);
    const spanPx = halfSpanM / c0.mPerPx;
    const tx0 = Math.floor((c0.px - spanPx) / 256), tx1 = Math.floor((c0.px + spanPx) / 256);
    const ty0 = Math.floor((c0.py - spanPx) / 256), ty1 = Math.floor((c0.py + spanPx) / 256);
    const nx = tx1 - tx0 + 1, ny = ty1 - ty0 + 1;
    if (nx * ny > 36) return;

    // Kick off all tile fetches in parallel, then compose once -> a single texture upload.
    const jobs: Array<{ dx: number; dy: number; urls: string[] }> = [];
    for (let ty = ty0; ty <= ty1; ty++) {
      for (let tx = tx0; tx <= tx1; tx++) {
        if (tx < 0 || ty < 0 || tx >= 2 ** z || ty >= 2 ** z) continue;
        const dx = (tx - tx0) * 256, dy = (ty - ty0) * 256;
        const urls = layer === 'base'
          ? [`/api/chart/tile/base/${z}/${tx}/${ty}.png`, `https://t2.openseamap.org/tile/${z}/${tx}/${ty}.png`]
          : [`/api/chart/tile/seamark/${z}/${tx}/${ty}.png`, `https://tiles.openseamap.org/seamark/${z}/${tx}/${ty}.png`];
        jobs.push({ dx, dy, urls });
      }
    }
    const results = await Promise.all(jobs.map((j) => loadTile(j.urls, gen)));
    if (disposed || gen !== generation) return;

    const canvas = document.createElement('canvas');
    canvas.width = nx * 256; canvas.height = ny * 256;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    let drawn = 0;
    for (let i = 0; i < jobs.length; i++) {
      const img = results[i];
      if (img) { ctx.drawImage(img, jobs[i].dx, jobs[i].dy); drawn += 1; }
    }
    if (drawn === 0) return;

    const tex = new THREE.CanvasTexture(canvas);
    tex.colorSpace = THREE.SRGBColorSpace;
    textures.push(tex);

    const planeW = canvas.width * c0.mPerPx, planeH = canvas.height * c0.mPerPx;
    const geo = new THREE.PlaneGeometry(planeW, planeH);
    geo.rotateX(-Math.PI / 2);
    const mat = new THREE.MeshBasicMaterial({ map: tex, transparent: true, opacity, depthWrite: false });
    const mesh = new THREE.Mesh(geo, mat);
    const tileGridCenterPx = (tx0 * 256 + canvas.width / 2);
    const tileGridCenterPy = (ty0 * 256 + canvas.height / 2);
    const eastOff = (tileGridCenterPx - c0.px) * c0.mPerPx;
    const northOff = -(tileGridCenterPy - c0.py) * c0.mPerPx;
    mesh.position.set(eastOff, y, -northOff);
    mesh.renderOrder = layer === 'base' ? 1 : 2;
    group.add(mesh);
    meshes.push(mesh);
  }

  return {
    group,
    update(origin: { lat_deg: number; lon_deg?: number; lon?: number } | null, visible: boolean) {
      group.visible = !!origin && visible;
      if (!origin) return;
      const lon = Number(origin.lon_deg ?? origin.lon ?? 0);
      const key = `${origin.lat_deg.toFixed(3)},${lon.toFixed(3)}`;
      if (key === lastOriginKey) return;
      lastOriginKey = key;
      clearPlanes();
      const gen = generation;
      // Zoom 14 covers ~4-5km box in ~4x4 tiles -> crisp nautical chart texture on water
      void buildPlane(gen, { lat_deg: origin.lat_deg, lon_deg: lon }, 'base', 14, 2500, 0.42, 0.52);
      void buildPlane(gen, { lat_deg: origin.lat_deg, lon_deg: lon }, 'seamark', 14, 2500, 0.5, 0.9);
    },
    dispose() {
      disposed = true;
      clearPlanes();
    },
  };
}
