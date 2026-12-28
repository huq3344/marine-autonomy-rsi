/**
 * P1: static mesh batching for the procedural USV ownship model (read-only USV source untouched).
 *
 * `createUsvModel()` builds ~79 separate meshes inside `bodyGroup`, most sharing a handful of PBR
 * materials. Merging static meshes (including those inside static sub-groups like the wheelhouse
 * glazing group) by material cuts ~50+ draw calls per frame while leaving animated sub-assemblies
 * (rudder / propeller / radar / EO gimbal / EO FOV cone), light bulbs, sprites and point lights
 * untouched. Custom GLB import hides `bodyGroup` and is unaffected; GLB export still exports the
 * merged bodyGroup (identical look, fewer primitives).
 */
import * as THREE from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import type { UsvRig } from '@usv/twin3d/usvModel';

export interface UsvBatchStats {
  before: number;
  after: number;
  mergedBuckets: number;
}

export function batchUsvStaticMeshes(usv: UsvRig): UsvBatchStats {
  const body = usv.bodyGroup;
  if (!body) return { before: 0, after: 0, mergedBuckets: 0 };

  const skip = new Set<THREE.Object3D>();
  for (const n of [usv.rudderPivot, usv.propellerNode, usv.radarBar, usv.eoGimbal, usv.eoFovCone]) {
    if (n) skip.add(n);
  }

  let beforeCount = 0;
  body.traverse((o) => { if ((o as THREE.Mesh).isMesh) beforeCount += 1; });

  const isSkipped = (o: THREE.Object3D): boolean => {
    let cur: THREE.Object3D | null = o;
    while (cur && cur !== body) {
      if (skip.has(cur)) return true;
      cur = cur.parent;
    }
    return false;
  };

  body.updateMatrixWorld(true);
  const bodyInv = new THREE.Matrix4().copy(body.matrixWorld).invert();
  const localMat = new THREE.Matrix4();

  interface Bucket {
    mat: THREE.Material;
    geos: THREE.BufferGeometry[];
    castShadow: boolean;
    receiveShadow: boolean;
    sources: THREE.Mesh[];
  }
  const buckets = new Map<string, Bucket>();
  const candidates: THREE.Mesh[] = [];
  body.traverse((o) => {
    const mesh = o as THREE.Mesh;
    if (!mesh.isMesh) return;
    if (isSkipped(mesh)) return;
    const mat = mesh.material as THREE.Material | THREE.Material[] | undefined;
    if (!mat || Array.isArray(mat)) return;
    if ((mat as THREE.MeshBasicMaterial).isMeshBasicMaterial) return; // bulb meshes: unique colors
    const srcGeo = mesh.geometry;
    if (!srcGeo || !srcGeo.attributes?.position) return;

    const hasUv = !!srcGeo.attributes.uv;
    const key = `${mat.uuid}|${hasUv ? 'uv' : 'nouv'}`;
    let g: THREE.BufferGeometry;
    try {
      g = srcGeo.index ? srcGeo.toNonIndexed() : srcGeo.clone();
      localMat.copy(bodyInv).multiply(mesh.matrixWorld);
      g.applyMatrix4(localMat);
      for (const name of Object.keys(g.attributes)) {
        if (name !== 'position' && name !== 'normal' && name !== 'uv') g.deleteAttribute(name);
      }
      if (!g.attributes.normal) g.computeVertexNormals();
    } catch {
      return;
    }
    let b = buckets.get(key);
    if (!b) {
      b = { mat, geos: [], castShadow: false, receiveShadow: false, sources: [] };
      buckets.set(key, b);
    }
    b.geos.push(g);
    b.castShadow = b.castShadow || mesh.castShadow;
    b.receiveShadow = b.receiveShadow || mesh.receiveShadow;
    b.sources.push(mesh);
    candidates.push(mesh);
  });

  if (candidates.length < 2) return { before: beforeCount, after: beforeCount, mergedBuckets: 0 };

  let mergedBuckets = 0;
  const mergedMeshes: THREE.Mesh[] = [];
  const toRemove: THREE.Mesh[] = [];

  for (const b of buckets.values()) {
    if (b.geos.length < 2) {
      b.geos.forEach((g) => g.dispose());
      continue;
    }
    let merged: THREE.BufferGeometry | null = null;
    try {
      merged = mergeGeometries(b.geos, false);
    } catch {
      merged = null;
    }
    if (!merged) {
      b.geos.forEach((g) => g.dispose());
      continue;
    }
    b.geos.forEach((g) => g.dispose());
    merged.computeBoundingSphere();
    const mesh = new THREE.Mesh(merged, b.mat);
    mesh.castShadow = b.castShadow;
    mesh.receiveShadow = b.receiveShadow;
    mesh.name = `usv_static_merged_${mergedBuckets}`;
    mergedMeshes.push(mesh);
    mergedBuckets += 1;
    for (const src of b.sources) toRemove.push(src);
  }

  if (toRemove.length === 0) return { before: beforeCount, after: beforeCount, mergedBuckets: 0 };

  for (const src of toRemove) {
    src.parent?.remove(src);
    // Material instances stay alive (reused by merged meshes); original geometry is replaced
    src.geometry.dispose();
  }
  for (const m of mergedMeshes) body.add(m);

  let afterCount = 0;
  body.traverse((o) => { if ((o as THREE.Mesh).isMesh) afterCount += 1; });
  return { before: beforeCount, after: afterCount, mergedBuckets };
}
