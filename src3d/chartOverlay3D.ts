/**
 * 3D rendering helpers for real nautical chart data (OpenSeaMap + OSM vector geometry).
 * Lives entirely in our own src3d/ wrapper — original USV Sim Lab files are untouched.
 *
 * - Solid island/rock landform meshes built from the EXACT chart no_go polygons
 *   passed to Rust (so visual geometry === decision constraint geometry).
 * - IALA-style buoys & lighthouses at real seamark positions.
 * - OpenSeaMap base + seamark raster tiles projected onto the 3D sea surface in
 *   Web-Mercator coordinates (north-up aligned).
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

  const waterlinePts: THREE.Vector3[] = [];
  const landLineMat = new THREE.LineBasicMaterial({ color: 0xfbbf24, transparent: true, opacity: 0.85 });
  const reefLineMat = new THREE.LineBasicMaterial({ color: 0xfb923c, transparent: true, opacity: 0.95 });

  for (const z of zones || []) {
    const kind = String(z.chart_kind || (z.is_chart_obstacle ? 'land' : 'fence'));
    if (kind === 'fence' || !Array.isArray(z.vertices) || z.vertices.length < 3) continue;
    const verts: NedPt[] = z.vertices;
    const style = FEATURE_STYLE[kind] || FEATURE_STYLE.land;
    const hTop = kind === 'shoal' ? 0.45 : Math.max(3, Math.min(48, Number(z.height_m) || 18));

    if (kind === 'shoal') {
      // Shallow water / shoal: flat translucent turquoise patch with amber-cyan outline
      const contour = verts.map((v) => new THREE.Vector2(v.east_m, v.north_m));
      const tris = THREE.ShapeUtils.triangulateShape(contour, []);
      const pos: number[] = [];
      for (const t of tris) {
        for (const idx of t) pos.push(verts[idx].east_m, 0.55, -verts[idx].north_m);
      }
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
      g.computeVertexNormals();
      const m = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color: style.top, transparent: true, opacity: 0.22, side: THREE.DoubleSide, depthWrite: false }));
      group.add(m);
      continue;
    }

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

    const topPos: number[] = [];
    for (const t of tris) {
      for (const idx of t) {
        const v = verts[idx];
        // Exact polygon boundary (no centroid scaling) so visible cap === obstacle geometry
        const rel = 0.86 + 0.14 * Math.sin(v.east_m * 0.017 + v.north_m * 0.013);
        topPos.push(v.east_m, hTop * rel, -v.north_m);
      }
    }
    const topGeo = new THREE.BufferGeometry();
    topGeo.setAttribute('position', new THREE.Float32BufferAttribute(topPos, 3));
    topGeo.computeVertexNormals();
    const topMat = new THREE.MeshStandardMaterial({
      color: style.top, roughness: 0.92, metalness: 0.02, flatShading: true, side: THREE.DoubleSide,
    });
    const topMesh = new THREE.Mesh(topGeo, topMat);
    group.add(topMesh);

    const sidePos: number[] = [];
    const sandPts: THREE.Vector3[] = [];
    for (let i = 0; i < verts.length; i++) {
      const a = verts[i], b = verts[(i + 1) % verts.length];
      // Outward normal from signed polygon orientation; flare skirt by fixed 22m (not 10% of centroid distance)
      const tx0 = a.east_m, tn0 = a.north_m;
      const tx1 = b.east_m, tn1 = b.north_m;
      const bx0 = tx0 + outNx[i] * 22, bn0 = tn0 + outNy[i] * 22;
      const bx1 = tx1 + outNx[(i + 1) % verts.length] * 22, bn1 = tn1 + outNy[(i + 1) % verts.length] * 22;
      sidePos.push(
        tx0, hTop * 0.86, -tn0, bx0, -6, -bn0, bx1, -6, -bn1,
        tx0, hTop * 0.86, -tn0, bx1, -6, -bn1, tx1, hTop * 0.86, -tn1,
      );
      sandPts.push(new THREE.Vector3(bx0, 0.7, -bn0));
    }
    const sideGeo = new THREE.BufferGeometry();
    sideGeo.setAttribute('position', new THREE.Float32BufferAttribute(sidePos, 3));
    sideGeo.computeVertexNormals();
    const sideMesh = new THREE.Mesh(sideGeo, new THREE.MeshStandardMaterial({
      color: kind === 'land' ? 0x4f5c40 : style.side, roughness: 0.95, flatShading: true, side: THREE.DoubleSide,
    }));
    group.add(sideMesh);

    // Shoreline ring (beach / warning waterline)
    sandPts.push(sandPts[0].clone());
    const lineGeo = new THREE.BufferGeometry().setFromPoints(sandPts);
    group.add(new THREE.Line(lineGeo, kind === 'reef' ? reefLineMat : landLineMat));
    void waterlinePts;
  }
}

export function rebuildSeamarkGroup(group: THREE.Group, seamarks: any[]): void {
  disposeGroupResources(group);
  group.clear();
  const list = (seamarks || []).slice(0, 45);
  const redMat = new THREE.MeshStandardMaterial({ color: 0xdc2626, roughness: 0.5 });
  const greenMat = new THREE.MeshStandardMaterial({ color: 0x16a34a, roughness: 0.5 });
  const yellowMat = new THREE.MeshStandardMaterial({ color: 0xfacc15, roughness: 0.5 });
  const whiteMat = new THREE.MeshStandardMaterial({ color: 0xf8fafc, roughness: 0.6 });

  for (const s of list) {
    const t = String(s.type || '');
    const isLighthouse = t.includes('lighthouse');
    const isPort = t.includes('port') || String(s.colour).includes('red');
    const isStbd = t.includes('starboard') || String(s.colour).includes('green');
    const mat = isPort ? redMat : isStbd ? greenMat : yellowMat;
    const g = new THREE.Group();
    if (isLighthouse) {
      const tower = new THREE.Mesh(new THREE.CylinderGeometry(1.4, 2.2, 14, 10), whiteMat);
      tower.position.y = 6.5;
      const cap = new THREE.Mesh(new THREE.CylinderGeometry(1.6, 1.6, 1.8, 10), redMat);
      cap.position.y = 14.2;
      g.add(tower, cap);
    } else {
      const body = new THREE.Mesh(new THREE.CylinderGeometry(1.1, 1.6, 2.4, 10), mat);
      body.position.y = 1.1;
      const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.25, 0.45, 3.4, 8), mat);
      mast.position.y = 3.6;
      g.add(body, mast);
    }
    const beacon = new THREE.Mesh(
      new THREE.SphereGeometry(0.65, 8, 6),
      new THREE.MeshBasicMaterial({ color: isPort ? 0xff3344 : isStbd ? 0x22ff88 : 0xffe066 }),
    );
    beacon.position.y = isLighthouse ? 15.5 : 5.5;
    g.add(beacon);
    g.position.set(Number(s.east_m) || 0, 0.4, -(Number(s.north_m) || 0));
    group.add(g);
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
  const meshes: THREE.Mesh[] = [];
  const textures: THREE.CanvasTexture[] = [];

  function clearPlanes() {
    for (const m of meshes) { group.remove(m); m.geometry.dispose(); (m.material as THREE.Material).dispose(); }
    for (const t of textures) t.dispose();
    meshes.length = 0; textures.length = 0;
  }

  function buildPlane(origin: { lat_deg: number; lon_deg: number }, layer: 'base' | 'seamark', z: number, halfSpanM: number, y: number, opacity: number) {
    const c0 = mercatorPx(origin.lat_deg, origin.lon_deg, z);
    const spanPx = halfSpanM / c0.mPerPx;
    const tx0 = Math.floor((c0.px - spanPx) / 256), tx1 = Math.floor((c0.px + spanPx) / 256);
    const ty0 = Math.floor((c0.py - spanPx) / 256), ty1 = Math.floor((c0.py + spanPx) / 256);
    const nx = tx1 - tx0 + 1, ny = ty1 - ty0 + 1;
    if (nx * ny > 36) return;
    const canvas = document.createElement('canvas');
    canvas.width = nx * 256; canvas.height = ny * 256;
    const ctx = canvas.getContext('2d')!;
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

    for (let ty = ty0; ty <= ty1; ty++) {
      for (let tx = tx0; tx <= tx1; tx++) {
        if (tx < 0 || ty < 0 || tx >= 2 ** z || ty >= 2 ** z) continue;
        const dx = (tx - tx0) * 256, dy = (ty - ty0) * 256;
        const urls = layer === 'base'
          ? [`/api/chart/tile/base/${z}/${tx}/${ty}.png`, `https://t2.openseamap.org/tile/${z}/${tx}/${ty}.png`]
          : [`/api/chart/tile/seamark/${z}/${tx}/${ty}.png`, `https://tiles.openseamap.org/seamark/${z}/${tx}/${ty}.png`];
        const load = (idx: number) => {
          if (disposed || idx >= urls.length) return;
          const img = new Image();
          img.crossOrigin = 'anonymous';
          img.onload = () => {
            if (disposed) return;
            ctx.drawImage(img, dx, dy);
            tex.needsUpdate = true;
          };
          img.onerror = () => load(idx + 1);
          img.src = urls[idx];
        };
        load(0);
      }
    }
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
      // Zoom 14 covers ~4-5km box in ~4x4 tiles -> crisp nautical chart texture on water
      buildPlane({ lat_deg: origin.lat_deg, lon_deg: lon }, 'base', 14, 2500, 0.42, 0.52);
      buildPlane({ lat_deg: origin.lat_deg, lon_deg: lon }, 'seamark', 14, 2500, 0.5, 0.9);
    },
    dispose() {
      disposed = true;
      clearPlanes();
    },
  };
}
