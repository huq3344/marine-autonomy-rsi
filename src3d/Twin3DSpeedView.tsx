/**
 * 3D Digital Twin Visualizer (Three.js + WebGL2)
 * Follows threejs skill disciplines:
 * - Isolated canvas mount ref outside React HUD overlays
 * - Software WebGL guard (`isSoftwareGl`) + `afterDraw(tick)` pacing
 * - RoomEnvironment PMREM IBL reflections
 * - Zero GC allocations inside render loop
 * - Zero CSS backdrop-filter over WebGL
 * - Collapsible bottom control dock (hotkey H for Zen/Cinema mode)
 */

import React, { useEffect, useRef, useState } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import {
  Camera,
  ChevronDown,
  ChevronUp,
  CloudFog,
  Compass,
  Download,
  Eye,
  Layers,
  Pause,
  Play,
  RotateCcw,
  ShieldAlert,
  Upload,
} from 'lucide-react';
import type {
  Twin3DSnapshot,
  TwinCameraMode,
  TwinEnvPreset,
  TwinPerfMode,
  TwinTargetTrack,
} from '@usv/twin3d/contract';
import {
  nedHeadingToThreeDir,
  nedPoseToThreeQuat,
  nedToThreePos,
} from '@usv/twin3d/coords';
import {
  createDebugLayers,
  DEFAULT_DEBUG_LAYERS,
  type DebugLayerToggles,
} from '@usv/twin3d/debugLayers';
import { createOceanSystem, ENV_PRESETS, sampleOceanHeight, sampleOceanSurface, type OceanSurfaceSample } from './oceanPro';
import {
  buildTargetVesselMesh,
  rebuildNoGoZonesGroup,
  rebuildWaypointsGroup,
} from '@usv/twin3d/trafficModels';
import { rebuildChartTerrainGroup, rebuildSeamarkGroup, createSeaChartOverlay, disposeSeamarkGroup } from './chartOverlay3D';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import { createUsvModel } from '@usv/twin3d/usvModel';
import { batchUsvStaticMeshes } from './usvBatch';
import {
  computeTwinRadarEcho,
  encodeTwinTargetAis,
  getBeaconFlashIntensity,
  isFisheryScenario,
} from '@usv/twin3d/targetEncoding';
import { angleWrapDeg, MS2KN, RAD2DEG } from '@usv/sim/coords';
import type { FaultType, ScenarioConfig } from '@usv/sim/types';

export interface Twin3DViewProps {
  snapshot: Twin3DSnapshot;
  scenarios: ScenarioConfig[];
  scenarioId: string;
  onSelectScenario: (id: string) => void;
  isRunning: boolean;
  onToggleRun: () => void;
  onReset: () => void;
  speedMult: number;
  onChangeSpeed: (sp: number) => void;
  manualFaults: FaultType[];
  onToggleFault: (ft: FaultType) => void;
  onTriggerStrongGust: () => void;
  replayCount: number;
  replayIndex: number | null;
  onScrubReplay: (idx: number | null) => void;
  isMockMode: boolean;
  onToggleMockMode: (m: boolean) => void;
  onStepStarboard20: () => void;
  mockRudderHold: boolean;
  initialPreset?: TwinEnvPreset;
  initialCamera?: TwinCameraMode;
  targetSpeedMs?: number;
  showChartOverlay?: boolean;
}

const FAULT_LIST: Array<{ type: FaultType; label: string }> = [
  { type: 'gnss_loss', label: 'GNSS 丢失' },
  { type: 'gnss_spoof', label: 'GNSS 欺骗跳变' },
  { type: 'ais_silence', label: 'AIS 沉默' },
  { type: 'ais_ghost', label: 'AIS 幽灵目标' },
  { type: 'radar_fail', label: '雷达失效' },
  { type: 'rudder_jam', label: '卡舵 +20°' },
  { type: 'link_loss', label: '通信中断' },
];

const CAMERA_MODES: Array<{ id: TwinCameraMode; label: string }> = [
  { id: 'chase', label: '追尾' },
  { id: 'orbit', label: '轨道' },
  { id: 'fpv', label: '桥楼 FPV' },
  { id: 'topdown', label: '俯视北向' },
];

const ENV_LIST: Array<{ id: TwinEnvPreset; label: string }> = [
  { id: 'day', label: '昼' },
  { id: 'dusk', label: '黄昏' },
  { id: 'night', label: '夜' },
  { id: 'fog', label: '大雾' },
];

// Reusable math scratch objects (zero GC in animation loop)
const _targetOwnPos = new THREE.Vector3();
const _interpOwnPos = new THREE.Vector3();
const _targetOwnQuat = new THREE.Quaternion();
const _interpOwnQuat = new THREE.Quaternion();
const _fwdDir = new THREE.Vector3();
const _camGoalPos = new THREE.Vector3();
const _camGoalLook = new THREE.Vector3();
const _projVec = new THREE.Vector3();
const _tgtPos = new THREE.Vector3();
const _tgtQuat = new THREE.Quaternion();
const _surfOwn: OceanSurfaceSample = { height: 0, slopeX: 0, slopeZ: 0 };
const _surfTgt: OceanSurfaceSample = { height: 0, slopeX: 0, slopeZ: 0 };

interface TargetVisual {
  mesh: THREE.Group;
  beacons: Array<{ mat: THREE.MeshBasicMaterial; baseColor: THREE.Color; isHalo: boolean }>;
  /** Per-instance cloned materials (beacon flashes / AIS ghost fade) disposed on removal */
  ownMats: THREE.Material[];
  radarBlob: THREE.Mesh;
  radarBlobMat: THREE.MeshBasicMaterial;
  aisPulse: THREE.Mesh;
  aisPulseMat: THREE.MeshBasicMaterial;
  kind: string;
  lengthM: number;
  beamM: number;
  isGhost: boolean;
  labelEl: HTMLDivElement;
  phase: number;
  smoothX: number;
  smoothZ: number;
  smoothHdg: number;
  placed: boolean;
  labelStyleKey: string;
  labelText: string;
  labelVisible: boolean;
  lastX: number;
  lastY: number;
}

interface TargetProto {
  group: THREE.Group;
  geometries: THREE.BufferGeometry[];
  materials: THREE.Material[];
}

// Shared ring geometries for radar blob / AIS pulse (one allocation for all targets)
const TARGET_BLOB_GEO = new THREE.RingGeometry(0.45, 1.0, 28);
TARGET_BLOB_GEO.rotateX(-Math.PI / 2);
const TARGET_PULSE_GEO = new THREE.RingGeometry(0.84, 1.0, 32);
TARGET_PULSE_GEO.rotateX(-Math.PI / 2);

/**
 * Builds a reusable prototype for one vessel kind/size:
 * static child meshes are baked into merged geometries bucketed by material
 * (cargo ship: ~25-40 meshes -> ~6 draw calls). Beacon meshes stay individual
 * because their materials flash per instance; every instance clones materials
 * for beacons (and for AIS ghost transparency) while sharing geometry.
 */
function buildTargetPrototype(kind: string, lengthM: number, beamM: number): TargetProto {
  const raw = buildTargetVesselMesh(kind as any, lengthM, beamM);
  raw.updateMatrixWorld(true);

  const materials: THREE.Material[] = [];
  const seenMats = new Set<THREE.Material>();
  const geometries: THREE.BufferGeometry[] = [];
  const proto = new THREE.Group();
  proto.name = `target_proto_${kind}`;

  const buckets = new Map<THREE.Material, THREE.BufferGeometry[]>();
  const beaconMeshes: THREE.Mesh[] = [];
  raw.traverse((o) => {
    const m = o as THREE.Mesh;
    if (!m.isMesh) return;
    const mat = (Array.isArray(m.material) ? m.material[0] : m.material) as THREE.Material;
    if (!seenMats.has(mat)) {
      seenMats.add(mat);
      materials.push(mat);
    }
    const role = m.userData?.beaconRole;
    if (role === 'net_beacon' || role === 'beacon_halo') {
      beaconMeshes.push(m);
      return;
    }
    const g = m.geometry.index ? m.geometry.toNonIndexed() : m.geometry.clone();
    g.applyMatrix4(m.matrixWorld);
    for (const name of Object.keys(g.attributes)) {
      if (name !== 'position' && name !== 'normal') g.deleteAttribute(name);
    }
    if (!g.attributes.normal) g.computeVertexNormals();
    let arr = buckets.get(mat);
    if (!arr) {
      arr = [];
      buckets.set(mat, arr);
    }
    arr.push(g);
  });

  // Raw non-beacon geometries are no longer needed (cloned/merged above)
  raw.traverse((o) => {
    const m = o as THREE.Mesh;
    if (!m.isMesh) return;
    const role = m.userData?.beaconRole;
    if (role === 'net_beacon' || role === 'beacon_halo') return;
    m.geometry.dispose();
  });

  for (const [mat, geos] of buckets.entries()) {
    let merged: THREE.BufferGeometry | null = null;
    if (geos.length === 1) {
      merged = geos[0];
    } else {
      merged = mergeGeometries(geos, false);
      if (merged) geos.forEach((g) => g.dispose());
    }
    if (merged) {
      merged.computeBoundingSphere();
      proto.add(new THREE.Mesh(merged, mat));
      geometries.push(merged);
    } else {
      for (const g of geos) {
        proto.add(new THREE.Mesh(g, mat));
        geometries.push(g);
      }
    }
  }

  // Beacon meshes: prototype carries the template material (never rendered directly);
  // instances clone the material for flashing animation.
  for (const b of beaconMeshes) {
    const mesh = new THREE.Mesh(b.geometry, b.material as THREE.Material);
    mesh.position.copy(b.position);
    mesh.quaternion.copy(b.quaternion);
    mesh.scale.copy(b.scale);
    mesh.userData.beaconRole = b.userData.beaconRole;
    mesh.userData.beaconKind = b.userData.beaconKind;
    proto.add(mesh);
    if (!geometries.includes(b.geometry)) geometries.push(b.geometry);
  }

  return { group: proto, geometries, materials };
}

function disposeGroupResources(obj: THREE.Object3D): void {
  obj.traverse((o) => {
    const m = o as THREE.Mesh;
    if (m.isMesh || (o as THREE.Line).isLine) {
      m.geometry?.dispose();
      const mat = m.material;
      if (Array.isArray(mat)) mat.forEach((x) => x.dispose());
      else mat?.dispose();
    }
  });
}

function detectSoftwareWebGL(): boolean {
  try {
    const c = document.createElement('canvas');
    const gl = c.getContext('webgl2');
    if (!gl) return true;
    const ext = gl.getExtension('WEBGL_debug_renderer_info');
    const param = ext ? ext.UNMASKED_RENDERER_WEBGL : gl.RENDERER;
    const gpu = String(gl.getParameter(param));
    gl.getExtension('WEBGL_lose_context')?.loseContext();
    return /SwiftShader|llvmpipe|softpipe|Software|Basic Render/i.test(gpu);
  } catch {
    return true;
  }
}

export const Twin3DSpeedView: React.FC<Twin3DViewProps> = ({
  snapshot,
  scenarios,
  scenarioId,
  onSelectScenario,
  isRunning,
  onToggleRun,
  onReset,
  speedMult,
  onChangeSpeed,
  manualFaults,
  onToggleFault,
  onTriggerStrongGust,
  replayCount,
  replayIndex,
  onScrubReplay,
  isMockMode,
  onToggleMockMode,
  onStepStarboard20,
  mockRudderHold,
  initialPreset = 'day',
  initialCamera = 'chase',
  targetSpeedMs,
  showChartOverlay = false,
}) => {
  const mountRef = useRef<HTMLDivElement>(null);
  const labelsHostRef = useRef<HTMLDivElement>(null);
  const glbInputRef = useRef<HTMLInputElement>(null);

  const [envPreset, setEnvPreset] = useState<TwinEnvPreset>(initialPreset);
  const [camMode, setCamMode] = useState<TwinCameraMode>(initialCamera);
  const [perfMode, setPerfMode] = useState<TwinPerfMode>('high');
  const [toggles, setToggles] = useState<DebugLayerToggles>(DEFAULT_DEBUG_LAYERS);
  const [dockOpen, setDockOpen] = useState(true);
  const [activePopover, setActivePopover] = useState<null | 'layers' | 'faults' | 'scenario'>(null);
  const [showEvidence, setShowEvidence] = useState(false);
  const [glbStatus, setGlbStatus] = useState<string>('程序化默认 USV');

  // Keep latest props & states in refs so WebGL scene never tears down on React updates
  const snapRef = useRef<Twin3DSnapshot>(snapshot);
  snapRef.current = snapshot;
  const chartOverlayRef = useRef<boolean>(showChartOverlay);
  chartOverlayRef.current = showChartOverlay;
  const envPresetRef = useRef<TwinEnvPreset>(envPreset);
  envPresetRef.current = envPreset;
  const camModeRef = useRef<TwinCameraMode>(camMode);
  camModeRef.current = camMode;
  const togglesRef = useRef<DebugLayerToggles>(toggles);
  togglesRef.current = toggles;
  const perfRef = useRef<TwinPerfMode>(perfMode);
  perfRef.current = perfMode;
  const loadGlbFnRef = useRef<((url: string) => Promise<void>) | null>(null);
  const exportGlbFnRef = useRef<(() => Promise<ArrayBuffer>) | null>(null);
  const perfStatsRef = useRef<HTMLDivElement>(null);

  // P0: track snapshot arrival time + measured sim-time rate so the WebGL loop can
  // extrapolate ownship/targets between 5Hz snapshots (and stay still when paused).
  const snapArrivalRef = useRef<number>(performance.now());
  const simRateRef = useRef<number>(1);
  const prevSnapSimRef = useRef<{ snap: Twin3DSnapshot; simT: number } | null>(null);
  useEffect(() => {
    const nowMs = performance.now();
    const prev = prevSnapSimRef.current;
    if (!prev) {
      prevSnapSimRef.current = { snap: snapshot, simT: snapshot.sim_time_s };
      snapArrivalRef.current = nowMs;
      simRateRef.current = 1;
      return;
    }
    if (prev.snap === snapshot) return;
    const dSim = snapshot.sim_time_s - prev.simT;
    const dReal = (nowMs - snapArrivalRef.current) / 1000;
    if (dReal > 0.02) {
      if (dSim > 1e-4) simRateRef.current = Math.max(0.5, Math.min(12, dSim / dReal));
      else simRateRef.current = 0; // paused / reset / replay seek: no extrapolation
    }
    snapArrivalRef.current = nowMs;
    prevSnapSimRef.current = { snap: snapshot, simT: snapshot.sim_time_s };
  }, [snapshot]);

  // Hotkey H toggles Zen/Cinema mode
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (['INPUT', 'SELECT', 'TEXTAREA'].includes((e.target as HTMLElement)?.tagName)) return;
      if (e.key === 'h' || e.key === 'H') setDockOpen((v) => !v);
      else if (e.key === '1') setCamMode('chase');
      else if (e.key === '2') setCamMode('orbit');
      else if (e.key === '3') setCamMode('fpv');
      else if (e.key === '4') setCamMode('topdown');
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, []);

  // Main Three.js setup (mounts once)
  useEffect(() => {
    const container = mountRef.current;
    const labelsHost = labelsHostRef.current;
    if (!container || !labelsHost) return;

    const isSoftwareGl = detectSoftwareWebGL();
    const renderer = new THREE.WebGLRenderer({
      antialias: !isSoftwareGl,
      powerPreference: 'high-performance',
    });
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.05;
    renderer.setPixelRatio(1);
    renderer.shadowMap.enabled = !isSoftwareGl;
    renderer.shadowMap.type = THREE.PCFShadowMap;
    renderer.setSize(container.clientWidth, container.clientHeight);
    container.appendChild(renderer.domElement);

    const scene = new THREE.Scene();
    const initP = ENV_PRESETS[envPresetRef.current];
    scene.background = new THREE.Color(initP.fogColor);
    scene.fog = new THREE.FogExp2(initP.fogColor, initP.fogDensity);

    // P1: sky-matched PMREM environment (baked from our atmospheric sky dome on each preset change)
    const pmrem = new THREE.PMREMGenerator(renderer);

    const camera = new THREE.PerspectiveCamera(
      52,
      Math.max(1, container.clientWidth) / Math.max(1, container.clientHeight),
      0.5,
      2600
    );
    camera.position.set(0, 26, 48);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = !isSoftwareGl;
    controls.dampingFactor = 0.08;
    controls.maxPolarAngle = Math.PI * 0.49;
    controls.minDistance = 8;
    controls.maxDistance = 680;
    controls.enabled = false;

    // 3-point warm/cool outdoor maritime lighting rig
    const sunLight = new THREE.DirectionalLight(initP.sunColor, initP.sunIntensity);
    const sunOffset = new THREE.Vector3(initP.sunDir[0], initP.sunDir[1], initP.sunDir[2]).multiplyScalar(120);
    sunLight.position.copy(sunOffset);
    sunLight.castShadow = !isSoftwareGl;
    sunLight.shadow.camera.near = 10;
    sunLight.shadow.camera.far = 360;
    sunLight.shadow.bias = -0.0005;
    sunLight.shadow.normalBias = 0.02;
    function applyShadowQuality() {
      if (isSoftwareGl) return;
      const high = perfRef.current === 'high';
      const size = high ? 2048 : 1024;
      const extent = high ? 78 : 90;
      if (sunLight.shadow.mapSize.x !== size) {
        sunLight.shadow.mapSize.set(size, size);
        if (sunLight.shadow.map) {
          sunLight.shadow.map.dispose();
          sunLight.shadow.map = null;
        }
      }
      const cam = sunLight.shadow.camera;
      cam.left = -extent;
      cam.right = extent;
      cam.top = extent;
      cam.bottom = -extent;
      cam.updateProjectionMatrix();
    }
    applyShadowQuality();
    scene.add(sunLight);
    scene.add(sunLight.target);

    const hemiLight = new THREE.HemisphereLight(initP.hemiSky, initP.hemiGround, initP.hemiIntensity);
    scene.add(hemiLight);

    // P1 ocean + atmospheric sky dome + far-ocean ring skirt
    const ocean = createOceanSystem(!isSoftwareGl);
    scene.add(ocean.skyMesh, ocean.mesh, ocean.farMesh);

    // Sky-matched IBL: bake PMREM directly from the live sky dome material
    const envScene = new THREE.Scene();
    const envSphereGeo = new THREE.SphereGeometry(50, 32, 16);
    const envSphere = new THREE.Mesh(envSphereGeo, ocean.skyMesh.material);
    envScene.add(envSphere);
    let envRT: THREE.WebGLRenderTarget | null = null;
    function refreshSkyEnv() {
      const next = pmrem.fromScene(envScene, 0.03);
      if (envRT) envRT.dispose();
      envRT = next;
      scene.environment = next.texture;
    }

    // Real chart terrain, seamarks and OpenSeaMap chart texture overlay (NO fake decorative islands)
    const chartTerrainGroup = new THREE.Group();
    const seamarkGroup = new THREE.Group();
    const seaChart = createSeaChartOverlay();
    scene.add(chartTerrainGroup, seamarkGroup, seaChart.group);

    // Waypoints & no-go zone groups
    const wpGroup = new THREE.Group();
    const ngzGroup = new THREE.Group();
    scene.add(wpGroup, ngzGroup);
    let lastWpRef: unknown = null;
    let lastWpKey = '';
    let lastNgzRef: unknown = null;
    let lastNgzKey = '';
    let lastSeamarksRef: unknown = null;
    let lastSeamarksKey = '';

    // Ownship procedural USV rig
    const usv = createUsvModel();
    // P1: merge static body meshes by material (~50 fewer draw calls; animated parts & GLB import unaffected)
    const usvBatch = batchUsvStaticMeshes(usv);
    scene.add(usv.root);
    loadGlbFnRef.current = usv.loadCustomGlb;
    exportGlbFnRef.current = usv.exportCurrentGlb;
    // P0: 3 nav PointLights force extra per-fragment light loops on every StandardMaterial;
    // emissive lamp meshes + sprites keep the same look at a fraction of the shading cost.
    for (const pl of usv.navPointLights) pl.visible = false;

    // Autopilot X-Ray debug layers
    const debugLayers = createDebugLayers();
    scene.add(debugLayers.root);

    // === SpeedSense visual enhancement (added in our cloud wrapper copy only; USV source untouched) ===
    // World-anchored sea foam flecks + stern propwash particles give real parallax/motion cues to boat speed.
    const makeFoamPoints = (count: number, baseSize: number, opacityBase: number) => {
      const geo = new THREE.BufferGeometry();
      const pos = new Float32Array(count * 3);
      const alpha = new Float32Array(count);
      for (let i = 0; i < count; i++) { pos[i * 3 + 1] = -500; }
      geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
      geo.setAttribute('aAlpha', new THREE.BufferAttribute(alpha, 1));
      const mat = new THREE.ShaderMaterial({
        transparent: true,
        depthWrite: false,
        uniforms: { uSize: { value: baseSize }, uOpacity: { value: opacityBase } },
        vertexShader: `
          attribute float aAlpha;
          varying float vAlpha;
          uniform float uSize;
          void main() {
            vAlpha = aAlpha;
            vec4 mv = modelViewMatrix * vec4(position, 1.0);
            gl_PointSize = clamp(uSize * (240.0 / max(1.0, -mv.z)), 1.0, 36.0);
            gl_Position = projectionMatrix * mv;
          }
        `,
        fragmentShader: `
          varying float vAlpha;
          uniform float uOpacity;
          void main() {
            vec2 uv = gl_PointCoord - vec2(0.5);
            float d = length(uv) + 0.06 * sin(uv.x * 21.0) * sin(uv.y * 19.0);
            float a = smoothstep(0.48, 0.16, d) * vAlpha * uOpacity;
            if (a < 0.01) discard;
            gl_FragColor = vec4(0.94, 0.99, 1.0, a);
          }
        `,
      });
      const points = new THREE.Points(geo, mat);
      points.frustumCulled = false;
      scene.add(points);
      return { points, geo, mat, pos, alpha, count };
    };

    const FOAM_N = isSoftwareGl ? 1500 : 2800;
    const seaFoam = makeFoamPoints(FOAM_N, 1.55, 0.88);
    const seaFoamInit = new Uint8Array(FOAM_N);
    let foamAlphaDirty = true;

    const WAKE_N = isSoftwareGl ? 1800 : 3400;
    const wakeFoam = makeFoamPoints(WAKE_N, 1.95, 0.95);
    const wakeVel = new Float32Array(WAKE_N * 3);
    const wakeAge = new Float32Array(WAKE_N);
    const wakeLife = new Float32Array(WAKE_N);
    const wakeMaxAlpha = new Float32Array(WAKE_N);
    for (let i = 0; i < WAKE_N; i++) { wakeAge[i] = 99; wakeLife[i] = 3; }
    let wakeCursor = 0;
    let wakeDistAcc = 0;
    const _shipFwd = new THREE.Vector3();
    let prevOwnX = _interpOwnPos.x, prevOwnZ = _interpOwnPos.z;

    function updateSpeedSenseParticles(dt: number, snap: Twin3DSnapshot, elapsedS: number) {
      const cx = _interpOwnPos.x, cz = _interpOwnPos.z;
      const stw = Math.max(0, snap.ownship.stw_ms || 0);
      const sog = Math.max(0, snap.ownship.sog_ms || 0);
      const waveHs = snap.env.wave_hs_m ?? 1;
      const R = 92;
      const fPos = seaFoam.pos, fAlpha = seaFoam.alpha;
      nedHeadingToThreeDir(snap.ownship.heading_rad, _shipFwd);

      for (let i = 0; i < FOAM_N; i++) {
        const k = i * 3;
        if (!seaFoamInit[i]) {
          const ang = Math.random() * Math.PI * 2;
          const rr = 10 + Math.sqrt(Math.random()) * R;
          fPos[k] = cx + Math.cos(ang) * (4 + rr);
          fPos[k + 2] = cz + Math.sin(ang) * (4 + rr);
          seaFoamInit[i] = 1;
          fAlpha[i] = 0.5 + Math.random() * 0.5;
          foamAlphaDirty = true;
        }
        const dx = fPos[k] - cx, dz = fPos[k + 2] - cz;
        if (dx * dx + dz * dz > R * R) {
          const ahead = 30 + Math.random() * 62;
          const lateral = (Math.random() - 0.5) * 2 * 88;
          fPos[k] = cx + _shipFwd.x * ahead - _shipFwd.z * lateral;
          fPos[k + 2] = cz + _shipFwd.z * ahead + _shipFwd.x * lateral;
        }
        fPos[k + 1] = sampleOceanHeight(fPos[k], fPos[k + 2], elapsedS, waveHs) * 0.45 + 0.14;
      }
      seaFoam.geo.attributes.position.needsUpdate = true;
      if (foamAlphaDirty) {
        seaFoam.geo.attributes.aAlpha.needsUpdate = true;
        foamAlphaDirty = false;
      }

      const speed = Math.max(sog, stw);
      const moveDist = Math.hypot(cx - prevOwnX, cz - prevOwnZ);
      prevOwnX = cx; prevOwnZ = cz;
      // Emit by actual travel distance so wake density is constant at any playback multiplier
      wakeDistAcc += Math.min(moveDist, 0.9);
      const spawnEvents = Math.min(90, Math.floor(wakeDistAcc / 0.2));
      wakeDistAcc -= spawnEvents * 0.2;

      const wPos = wakeFoam.pos, wAlpha = wakeFoam.alpha;
      for (let i = 0; i < WAKE_N; i++) {
        wakeAge[i] += dt;
        const life = wakeLife[i];
        if (wakeAge[i] >= life) { wAlpha[i] = 0; continue; }
        const k = i * 3;
        const damp = Math.exp(-dt * 1.5);
        wPos[k] += wakeVel[k] * dt;
        wPos[k + 2] += wakeVel[k + 2] * dt;
        wakeVel[k] *= damp; wakeVel[k + 2] *= damp;
        wPos[k + 1] = sampleOceanHeight(wPos[k], wPos[k + 2], elapsedS, waveHs) * 0.45 + 0.19;
        const t = wakeAge[i] / life;
        wAlpha[i] = Math.min(1, t * 8) * (1 - t) * wakeMaxAlpha[i];
      }

      const aftX = -_shipFwd.x, aftZ = -_shipFwd.z;
      const rightX = -aftZ, rightZ = aftX;
      for (let n = 0; n < spawnEvents * 4; n++) {
        const idx = wakeCursor;
        wakeCursor = (wakeCursor + 1) % WAKE_N;
        const k = idx * 3;
        const sideSign = (n % 4 === 0 || n % 4 === 3) ? 0 : (n % 4 === 1 ? 1 : -1);
        const spreadLat = sideSign * (0.7 + Math.random() * 0.9) + (Math.random() - 0.5) * 1.1;
        const backM = 5.8 + Math.random() * 1.8;
        wPos[k] = cx + aftX * backM + rightX * spreadLat;
        wPos[k + 2] = cz + aftZ * backM + rightZ * spreadLat;
        wPos[k + 1] = sampleOceanHeight(wPos[k], wPos[k + 2], elapsedS, waveHs) * 0.45 + 0.19;
        const jet = Math.max(1.0, stw * 0.42) + Math.random() * 1.2;
        const outLat = spreadLat * (0.55 + Math.random() * 0.75);
        wakeVel[k] = aftX * jet + rightX * outLat;
        wakeVel[k + 2] = aftZ * jet + rightZ * outLat;
        wakeAge[idx] = 0;
        wakeLife[idx] = 3.0 + Math.random() * 2.4 + Math.min(2.5, speed * 0.3);
        wakeMaxAlpha[idx] = Math.min(1.0, 0.5 + speed * 0.14);
      }
      wakeFoam.geo.attributes.position.needsUpdate = true;
      wakeFoam.geo.attributes.aAlpha.needsUpdate = true;
    }

    // Traffic vessels pool keyed by id
    const targetVisuals = new Map<string, TargetVisual>();

    // === P0 performance: target prototype cache, DPR governor, perf readout state ===
    const targetProtos = new Map<string, TargetProto>();
    let compilePending = false;
    let emaFrameMs = 16.7;
    let lastGovMs = performance.now() + 1500;
    let dprScale = 1;
    let currentPixelRatio = 1;
    let particleAccum = 0;
    let debugAccum = 0;
    const perfStatsEl = perfStatsRef.current;
    let statFrames = 0;
    let statLastMs = performance.now();
    let statCalls = 0;
    let statTris = 0;

    function scheduleCompile() {
      if (isSoftwareGl || compilePending) return;
      const ca = (renderer as unknown as { compileAsync?: (s: THREE.Scene, c: THREE.Camera) => Promise<unknown> }).compileAsync;
      if (typeof ca !== 'function') return;
      compilePending = true;
      try {
        Promise.resolve(ca.call(renderer, scene, camera))
          .catch(() => undefined)
          .finally(() => {
            compilePending = false;
            emaFrameMs = 16.7;
            lastGovMs = performance.now() + 700;
          });
      } catch {
        compilePending = false;
      }
    }

    function getTargetProto(kind: string, lengthM: number, beamM: number): TargetProto {
      const key = `${kind}:${Math.round(lengthM)}:${Math.round(beamM)}`;
      let proto = targetProtos.get(key);
      if (!proto) {
        proto = buildTargetPrototype(kind, lengthM, beamM);
        targetProtos.set(key, proto);
        scheduleCompile();
      }
      return proto;
    }

    function disposeTargetVisual(vis: TargetVisual) {
      scene.remove(vis.mesh);
      for (const m of vis.ownMats) m.dispose();
      scene.remove(vis.radarBlob);
      scene.remove(vis.aisPulse);
      vis.radarBlobMat.dispose();
      vis.aisPulseMat.dispose();
      vis.labelEl.remove();
    }

    function createTargetVisual(t: TwinTargetTrack, idx: number): TargetVisual {
      const proto = getTargetProto(t.kind, t.length_m, t.beam_m);
      const mesh = proto.group.clone(true);
      const ownMats: THREE.Material[] = [];
      const beacons: TargetVisual['beacons'] = [];
      const ghostMatMap = t.is_ghost ? new Map<THREE.Material, THREE.Material>() : null;
      mesh.traverse((o) => {
        const m = o as THREE.Mesh;
        if (!m.isMesh) return;
        const role = m.userData?.beaconRole;
        const srcMat = m.material as THREE.Material;
        if (role === 'net_beacon' || role === 'beacon_halo') {
          const cloned = srcMat.clone() as THREE.MeshBasicMaterial;
          m.material = cloned;
          ownMats.push(cloned);
          beacons.push({ mat: cloned, baseColor: cloned.color.clone(), isHalo: role === 'beacon_halo' });
        } else if (ghostMatMap) {
          let gm = ghostMatMap.get(srcMat);
          if (!gm) {
            const c = srcMat.clone() as THREE.MeshStandardMaterial;
            c.transparent = true;
            c.opacity = 0.45;
            ghostMatMap.set(srcMat, c);
            ownMats.push(c);
            gm = c;
          }
          m.material = gm;
        }
      });
      scene.add(mesh);

      // Dynamic waterline radar reflection / multipath clutter disc
      const radarBlobMat = new THREE.MeshBasicMaterial({
        color: t.kind === 'fish_cage' ? 0xf43f5e : t.kind === 'wooden_fishing' ? 0xfbbf24 : 0x38bdf8,
        transparent: true,
        opacity: 0.25,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      const radarBlob = new THREE.Mesh(TARGET_BLOB_GEO, radarBlobMat);
      radarBlob.position.y = 0.28;
      scene.add(radarBlob);

      // Dynamic AIS broadcast pulse ring (cyan for Type 1, emerald for Type 18, amber for Type 21 AtoN)
      const aisPulseMat = new THREE.MeshBasicMaterial({
        color: t.ais_msg_type === 21 ? 0xf59e0b : 0x22d3ee,
        transparent: true,
        opacity: 0.45,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      const aisPulse = new THREE.Mesh(TARGET_PULSE_GEO, aisPulseMat);
      aisPulse.position.y = 0.34;
      scene.add(aisPulse);

      const labelEl = document.createElement('div');
      labelEl.className =
        'absolute pointer-events-none px-1.5 py-0.5 text-[10px] font-mono tabular-nums whitespace-nowrap border';
      labelEl.style.transform = 'translate(-50%, -120%)';
      labelsHost!.appendChild(labelEl);
      return {
        mesh,
        beacons,
        ownMats,
        radarBlob,
        radarBlobMat,
        aisPulse,
        aisPulseMat,
        kind: t.kind,
        lengthM: t.length_m,
        beamM: t.beam_m,
        isGhost: !!t.is_ghost,
        labelEl,
        phase: idx * 0.73,
        smoothX: 0,
        smoothZ: 0,
        smoothHdg: t.heading_rad || 0,
        placed: false,
        labelStyleKey: '',
        labelText: '',
        labelVisible: false,
        lastX: -1,
        lastY: -1,
      };
    }

    // Adaptive render resolution: cap pixel budget and shrink DPR scale when frame time slips.
    function computeBaseRatio(): number {
      if (isSoftwareGl) return 1;
      const mode = perfRef.current;
      const cap = mode === 'high' ? 2 : 1;
      const ratio = Math.min(window.devicePixelRatio || 1, cap);
      const w = Math.max(1, container!.clientWidth);
      const h = Math.max(1, container!.clientHeight);
      const budget = mode === 'high' ? 4.2e6 : 1.8e6;
      const px = w * h * ratio * ratio;
      if (px > budget) return Math.max(0.75, Math.sqrt(budget / (w * h)));
      return ratio;
    }
    function applyRenderScale(): void {
      if (isSoftwareGl) {
        currentPixelRatio = 1;
        renderer.setPixelRatio(1);
        return;
      }
      const ratio = Math.max(0.5, computeBaseRatio() * dprScale);
      currentPixelRatio = ratio;
      renderer.setPixelRatio(ratio);
    }

    // Init interpolated pose from first snapshot
    const s0 = snapRef.current;
    nedToThreePos(
      { north_m: s0.ownship.north_m, east_m: s0.ownship.east_m, down_m: s0.ownship.down_m },
      _interpOwnPos
    );
    nedPoseToThreeQuat(
      {
        heading_rad: s0.ownship.heading_rad,
        pitch_rad: s0.ownship.pitch_rad,
        roll_rad: s0.ownship.roll_rad,
      },
      _interpOwnQuat
    );

    let appliedPreset: TwinEnvPreset | '' = '';
    let appliedCamMode: TwinCameraMode | '' = '';
    let appliedPerf: TwinPerfMode = perfRef.current;
    let lastLabelUpdateMs = 0;

    // Resize observer
    const resizeObs = new ResizeObserver(() => {
      if (!container) return;
      const w = Math.max(1, container.clientWidth);
      const h = Math.max(1, container.clientHeight);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
      applyRenderScale();
    });
    resizeObs.observe(container);

    // Software WebGL frame pacing (never setTimeout right after render)
    let frameId = 0;
    let disposed = false;
    let lastNow = performance.now();
    const clockStart = lastNow;

    function afterDraw(cb: () => void) {
      const gl = renderer.getContext() as WebGL2RenderingContext;
      const sync = gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0);
      gl.flush();
      const poll = () => {
        if (disposed) {
          if (sync) gl.deleteSync(sync);
          return;
        }
        const state = sync && gl.getSyncParameter(sync, gl.SYNC_STATUS);
        if (state === gl.UNSIGNALED) {
          frameId = window.setTimeout(poll, 5);
        } else {
          if (sync) gl.deleteSync(sync);
          frameId = window.setTimeout(cb, 80);
        }
      };
      frameId = window.setTimeout(poll, 5);
    }

    function applyEnvironmentPreset(preset: TwinEnvPreset) {
      const p = ocean.applyPreset(preset);
      refreshSkyEnv();
      scene.background = new THREE.Color(p.fogColor);
      if (scene.fog instanceof THREE.FogExp2) {
        scene.fog.color.set(p.fogColor);
        scene.fog.density = p.fogDensity;
      }
      sunLight.color.set(p.sunColor);
      sunLight.intensity = p.sunIntensity;
      sunOffset.set(p.sunDir[0], p.sunDir[1], p.sunDir[2]).multiplyScalar(120);
      hemiLight.color.set(p.hemiSky);
      hemiLight.groundColor.set(p.hemiGround);
      hemiLight.intensity = p.hemiIntensity;
      renderer.toneMappingExposure = p.exposure;
      appliedPreset = preset;
    }

    function syncTraffic(targets: TwinTargetTrack[], elapsedS: number, waveHs: number, dt: number, ageSim: number) {
      const seen = new Set<string>();
      const showFx = togglesRef.current.radarAisFx;
      const smoothA = 1 - Math.exp(-dt * 16);
      const radarValid = snapRef.current.obs.radar_valid;
      let idx = 0;
      for (const t of targets) {
        idx += 1;
        seen.add(t.id);
        let vis = targetVisuals.get(t.id);
        if (
          !vis ||
          vis.kind !== t.kind ||
          Math.abs(vis.lengthM - t.length_m) > 2 ||
          Math.abs(vis.beamM - t.beam_m) > 2 ||
          vis.isGhost !== !!t.is_ghost
        ) {
          if (vis) disposeTargetVisual(vis);
          vis = createTargetVisual(t, idx);
          targetVisuals.set(t.id, vis);
        }
        if (!vis) continue;
        // Extrapolate target motion between 5Hz snapshots (NED: north=cos(hdg)*v, east=sin(hdg)*v)
        const spd = t.speed_ms || 0;
        const hdg = t.heading_rad || 0;
        const north = t.north_m + Math.cos(hdg) * spd * ageSim;
        const east = t.east_m + Math.sin(hdg) * spd * ageSim;
        _tgtPos.set(east, 0, -north);
        if (!vis.placed) {
          vis.smoothX = _tgtPos.x;
          vis.smoothZ = _tgtPos.z;
          vis.smoothHdg = hdg;
          vis.placed = true;
        } else {
          const dx = _tgtPos.x - vis.smoothX;
          const dz = _tgtPos.z - vis.smoothZ;
          if (dx * dx + dz * dz > 120 * 120) {
            vis.smoothX = _tgtPos.x;
            vis.smoothZ = _tgtPos.z;
            vis.smoothHdg = hdg;
          } else {
            vis.smoothX += dx * smoothA;
            vis.smoothZ += dz * smoothA;
            let dh = hdg - vis.smoothHdg;
            dh = Math.atan2(Math.sin(dh), Math.cos(dh));
            vis.smoothHdg += dh * smoothA;
          }
        }
        const bobScale = t.kind === 'fish_cage' ? 0.25 : t.kind === 'buoy_array' || t.kind === 'net_marker' ? 0.62 : 0.45;
        const tSurf = sampleOceanSurface(vis.smoothX, vis.smoothZ, elapsedS, _surfTgt);
        vis.mesh.position.set(vis.smoothX, tSurf.height * bobScale, vis.smoothZ);
        const tFwdX = Math.sin(vis.smoothHdg), tFwdZ = -Math.cos(vis.smoothHdg);
        const tRgtX = Math.cos(vis.smoothHdg), tRgtZ = Math.sin(vis.smoothHdg);
        const tilt = bobScale * 1.25;
        const tPitch = Math.atan(tSurf.slopeX * tFwdX + tSurf.slopeZ * tFwdZ) * 0.6 * tilt;
        const tRoll = -Math.atan(tSurf.slopeX * tRgtX + tSurf.slopeZ * tRgtZ) * 0.65 * tilt;
        nedPoseToThreeQuat({ heading_rad: vis.smoothHdg, pitch_rad: tPitch, roll_rad: tRoll }, _tgtQuat);
        vis.mesh.quaternion.copy(_tgtQuat);

        // Animate flashing beacon lamps (IALA Special Mark yellow Fl(2) on net_marker / buoy_array)
        if (vis.beacons.length > 0) {
          const boost = ENV_PRESETS[envPresetRef.current].navLightBoost;
          const flash = getBeaconFlashIntensity(t.kind, elapsedS, vis.phase);
          for (const b of vis.beacons) {
            if (b.isHalo) {
              b.mat.opacity = Math.min(0.75, flash * (0.28 + boost * 0.14));
            } else {
              b.mat.color.copy(b.baseColor).multiplyScalar(0.35 + flash * 0.65);
            }
          }
        }

        // Compute radar echo signature via twin3d/targetEncoding.ts
        const echo = computeTwinRadarEcho(t, waveHs);
        vis.radarBlob.visible = showFx && radarValid;
        if (vis.radarBlob.visible) {
          const flicker = echo.intermittent
            ? 0.42 + 0.58 * Math.max(0, Math.sin(elapsedS * 4.5 + vis.phase))
            : 0.78 + 0.22 * Math.sin(elapsedS * 2.1 + vis.phase);
          const pulseScale = echo.clutter_spread_m * (0.9 + 0.16 * Math.sin(elapsedS * 1.9 + vis.phase));
          vis.radarBlob.position.set(vis.smoothX, 0.28, vis.smoothZ);
          vis.radarBlob.scale.set(pulseScale, 1, pulseScale);
          vis.radarBlobMat.color.setHex(
            t.kind === 'fish_cage' ? echo.echo_color_hex : t.source === 'radar' ? 0xfbbf24 : echo.echo_color_hex
          );
          vis.radarBlobMat.opacity = Math.min(
            0.55,
            (t.kind === 'fish_cage' ? 0.36 : 0.24) * (0.4 + echo.echo_strength) * flicker
          );
        }

        // Animate AIS Broadcast Pulse Ring (driven by twin3d/targetEncoding.ts; hidden when radar-only)
        const aisMeta = encodeTwinTargetAis(t);
        vis.aisPulse.visible = showFx && aisMeta.msg_type !== null;
        if (vis.aisPulse.visible) {
          const u = ((elapsedS + vis.phase) % aisMeta.pulse_period_s) / aisMeta.pulse_period_s;
          const r = 4 + u * aisMeta.pulse_max_radius_m;
          vis.aisPulse.position.set(vis.smoothX, 0.36, vis.smoothZ);
          vis.aisPulse.scale.set(r, 1, r);
          vis.aisPulseMat.color.setHex(aisMeta.pulse_color_hex);
          vis.aisPulseMat.opacity = (1 - u) * 0.55;
        }
      }

      for (const [id, vis] of targetVisuals.entries()) {
        if (!seen.has(id)) {
          disposeTargetVisual(vis);
          targetVisuals.delete(id);
        }
      }
    }

    function updateTargetLabels(targets: TwinTargetTrack[]) {
      const w = container!.clientWidth;
      const h = container!.clientHeight;
      const placed: Array<{
        vis: TargetVisual;
        sx: number;
        sy: number;
        halfW: number;
      }> = [];
      const hideLabel = (vis: TargetVisual) => {
        if (vis.labelVisible) {
          vis.labelVisible = false;
          vis.labelEl.style.display = 'none';
        }
      };

      for (const t of targets) {
        const vis = targetVisuals.get(t.id);
        if (!vis) continue;
        _projVec.copy(vis.mesh.position);
        _projVec.y +=
          t.kind === 'cargo'
            ? 10
            : t.kind === 'fish_cage'
              ? 6.2
              : t.kind === 'net_marker' || t.kind === 'buoy_array'
                ? 5.0
                : 6.5;
        _projVec.project(camera);
        if (_projVec.z > 1 || _projVec.z < -1 || Math.abs(_projVec.x) > 1.02 || Math.abs(_projVec.y) > 1.02) {
          hideLabel(vis);
          continue;
        }
        const sx = (_projVec.x * 0.5 + 0.5) * w;
        const sy = (-_projVec.y * 0.5 + 0.5) * h;
        // Avoid overlapping top telemetry HUD and bottom control dock
        if (sy < 72 || sy > h - 78 || sx < 40 || sx > w - 40) {
          hideLabel(vis);
          continue;
        }
        const isStaticHazard = t.kind === 'net_marker' || t.kind === 'fish_cage' || t.kind === 'buoy_array';
        const isFishing = t.kind === 'fishing' || t.kind === 'wooden_fishing';
        const styleKey = `${t.is_ghost ? 1 : 0}:${t.kind}:${t.risk_level}:${isFishing ? 1 : 0}:${(t as any).real_ais ? 1 : 0}`;
        if (vis.labelStyleKey !== styleKey) {
          vis.labelStyleKey = styleKey;
          const borderColor = t.is_ghost
            ? 'rgba(192,132,252,0.85)'
            : t.kind === 'fish_cage'
              ? 'rgba(244,63,94,0.85)'
              : t.kind === 'net_marker' || t.kind === 'buoy_array'
                ? 'rgba(249,115,22,0.82)'
                : t.risk_level === 'danger'
                  ? 'rgba(244,63,94,0.85)'
                  : t.risk_level === 'caution'
                    ? 'rgba(245,158,11,0.8)'
                    : isFishing
                      ? 'rgba(16,185,129,0.78)'
                      : 'rgba(56,189,248,0.5)';
          vis.labelEl.style.borderColor = (t as any).real_ais ? 'rgba(52,211,153,0.95)' : borderColor;
          vis.labelEl.style.backgroundColor = 'rgba(8,12,20,0.86)';
          vis.labelEl.style.color =
            t.kind === 'fish_cage'
              ? '#fda4af'
              : t.kind === 'net_marker' || t.kind === 'buoy_array'
                ? '#fdba74'
                : t.kind === 'wooden_fishing'
                  ? '#fde68a'
                  : '#e2e8f0';
        }
        const kindTag = t.is_ghost
          ? '[幽灵] '
          : t.kind === 'fish_cage'
            ? '[网箱] '
            : t.kind === 'buoy_array'
              ? '[浮标阵] '
              : t.kind === 'net_marker'
                ? '[网标] '
                : t.kind === 'wooden_fishing'
                  ? '[木渔] '
                  : t.kind === 'fishing'
                    ? '[渔船] '
                    : '';
        const echo = computeTwinRadarEcho(t, snapRef.current.env.wave_hs_m);
        const aisMeta = encodeTwinTargetAis(t);
        const txTag = aisMeta.tx_tag;
        const echoPct = Math.round(echo.echo_strength * 100);
        const text = isStaticHazard
          ? `${kindTag}${t.name} [${txTag}·RCS${echoPct}%] · ${t.range_m.toFixed(0)}m`
          : `${kindTag}${t.name} [${txTag}] · ${(t.speed_ms * MS2KN).toFixed(1)}kn · ${t.range_m.toFixed(0)}m · CPA ${t.cpa_m > 900 ? '—' : `${t.cpa_m.toFixed(0)}m`}`;
        const realTag = (t as any).real_ais ? `[实AIS${(t as any).is_dr ? '·DR' : ''}${(t as any).ais_age_s != null ? ' ' + (t as any).ais_age_s + 's' : ''}] ` : '';
        const fullText = realTag + text;
        if (vis.labelText !== fullText) {
          vis.labelText = fullText;
          vis.labelEl.textContent = fullText;
        }
        if (!vis.labelVisible) {
          vis.labelVisible = true;
          vis.labelEl.style.display = 'block';
        }
        let widthEst = 14;
        for (let i = 0; i < text.length; i++) widthEst += text.charCodeAt(i) > 127 ? 10 : 6;
        placed.push({ vis, sx, sy, halfW: widthEst * 0.5 });
      }

      // Vertical de-overlap pass (bottom-up so closer foreground stays anchored and far horizon lifts cleanly)
      placed.sort((a, b) => b.sy - a.sy);
      const labelH = 22;
      for (let i = 0; i < placed.length; i++) {
        const cur = placed[i];
        for (let j = 0; j < i; j++) {
          const prev = placed[j];
          const overlapX = Math.abs(cur.sx - prev.sx) < cur.halfW + prev.halfW + 6;
          if (overlapX && Math.abs(cur.sy - prev.sy) < labelH) {
            cur.sy = prev.sy - labelH;
          }
        }
        cur.sy = Math.max(72, Math.min(h - 78, cur.sy));
        cur.sx = Math.max(cur.halfW + 12, Math.min(w - cur.halfW - 12, cur.sx));
        const rx = Math.round(cur.sx * 2) / 2;
        const ry = Math.round(cur.sy * 2) / 2;
        const v = cur.vis;
        if (v.lastX !== rx || v.lastY !== ry) {
          v.lastX = rx;
          v.lastY = ry;
          v.labelEl.style.left = `${rx}px`;
          v.labelEl.style.top = `${ry}px`;
        }
      }
    }

    function updateCamera(dt: number, mode: TwinCameraMode, hdgRad: number) {
      const modeChanged = mode !== appliedCamMode;
      if (modeChanged) {
        appliedCamMode = mode;
        controls.enabled = mode === 'orbit';
        if (mode === 'orbit') {
          camera.up.set(0, 1, 0);
          controls.target.copy(_interpOwnPos);
          camera.position.set(_interpOwnPos.x + 36, _interpOwnPos.y + 24, _interpOwnPos.z + 36);
        } else if (mode === 'topdown') {
          // Strict North-up: camera.up = (0, 0, -1) guarantees North (-Z) is EXACTLY vertical UP
          camera.up.set(0, 0, -1);
          camera.position.set(_interpOwnPos.x, (snapRef.current as any).chart_info ? 1050 : 195, _interpOwnPos.z);
        } else {
          camera.up.set(0, 1, 0);
        }
      }

      if (mode === 'orbit') {
        controls.target.lerp(_interpOwnPos, Math.min(1, dt * 4));
        controls.update();
        return;
      }

      const lambda = modeChanged ? 100 : 5.5;
      if (mode === 'chase') {
        nedHeadingToThreeDir(hdgRad, _fwdDir);
        _camGoalPos.set(
          _interpOwnPos.x - _fwdDir.x * 26.5,
          _interpOwnPos.y + 10.2,
          _interpOwnPos.z - _fwdDir.z * 26.5
        );
        _camGoalLook.set(
          _interpOwnPos.x + _fwdDir.x * 18,
          _interpOwnPos.y + 1.5,
          _interpOwnPos.z + _fwdDir.z * 18
        );
        camera.position.x = THREE.MathUtils.damp(camera.position.x, _camGoalPos.x, lambda, dt);
        camera.position.y = THREE.MathUtils.damp(camera.position.y, _camGoalPos.y, lambda, dt);
        camera.position.z = THREE.MathUtils.damp(camera.position.z, _camGoalPos.z, lambda, dt);
        camera.lookAt(_camGoalLook);
      } else if (mode === 'fpv') {
        // Mounted at bridge/EO camera position looking straight over bow (-Z local)
        _camGoalPos.set(0, 3.35, -1.65).applyQuaternion(_interpOwnQuat).add(_interpOwnPos);
        _camGoalLook.set(0, 2.8, -50).applyQuaternion(_interpOwnQuat).add(_interpOwnPos);
        camera.position.copy(_camGoalPos);
        camera.lookAt(_camGoalLook);
      } else if (mode === 'topdown') {
        // Strict tactical North-up view: North (-Z) is screen UP, East (+X) is screen RIGHT
        camera.up.set(0, 0, -1);
        camera.position.set(_interpOwnPos.x, (snapRef.current as any).chart_info ? 1050 : 195, _interpOwnPos.z);
        camera.lookAt(_interpOwnPos.x, 0, _interpOwnPos.z);
      }
    }

    function tick() {
      if (disposed) return;
      const now = performance.now();
      const rawMs = now - lastNow;
      const dt = Math.min(0.1, Math.max(0.001, rawMs / 1000));
      lastNow = now;
      const elapsedS = (now - clockStart) / 1000;

      const snap = snapRef.current;

      if (appliedPreset !== envPresetRef.current) {
        applyEnvironmentPreset(envPresetRef.current);
      }
      if (appliedPerf !== perfRef.current) {
        appliedPerf = perfRef.current;
        dprScale = 1;
        applyRenderScale();
        applyShadowQuality();
        emaFrameMs = 16.7;
        lastGovMs = now + 800;
      }

      // Rebuild waypoints/no-go zones only when the snapshot array reference changes (slim frames reuse refs)
      if (snap.waypoints !== lastWpRef) {
        lastWpRef = snap.waypoints;
        const wpKey = snap.waypoints.map((w) => `${w.north_m.toFixed(1)},${w.east_m.toFixed(1)}`).join('|');
        if (wpKey !== lastWpKey) {
          lastWpKey = wpKey;
          rebuildWaypointsGroup(wpGroup, snap.waypoints);
        }
      }
      if (snap.no_go_zones !== lastNgzRef) {
        lastNgzRef = snap.no_go_zones;
        const ngzKey = snap.no_go_zones
          .map((z) => `${z.id}:${z.vertices.map((v) => `${v.north_m.toFixed(0)},${v.east_m.toFixed(0)}`).join(';')}`)
          .join('|');
        if (ngzKey !== lastNgzKey) {
          lastNgzKey = ngzKey;
          rebuildNoGoZonesGroup(ngzGroup, (snap.no_go_zones as any[]).filter((z) => !z.is_chart_obstacle));
          rebuildChartTerrainGroup(chartTerrainGroup, snap.no_go_zones as any[]);
          scheduleCompile();
        }
      }
      const seamarks = (snap as any).chart_info?.seamarks ?? null;
      if (seamarks !== lastSeamarksRef) {
        lastSeamarksRef = seamarks;
        const smList: any[] = seamarks || [];
        const smKey = smList
          .map((s) => `${s.id ?? ''}:${Number(s.north_m).toFixed(1)}:${Number(s.east_m).toFixed(1)}`)
          .join('|');
        if (smKey !== lastSeamarksKey) {
          lastSeamarksKey = smKey;
          rebuildSeamarkGroup(seamarkGroup, smList);
          scheduleCompile();
        }
      }
      seaChart.update(
        (snap as any).chart_info?.center ?? null,
        chartOverlayRef.current && !!(snap as any).chart_info,
      );

      // Extrapolate ownship between 5Hz snapshots, then critically-damped smooth follow (no step jumps)
      const own = snap.ownship;
      const snapAgeReal = (now - snapArrivalRef.current) / 1000;
      const ageSim = snapAgeReal > 0.6 ? 0 : Math.max(0, Math.min(0.5, snapAgeReal * simRateRef.current));
      const ownHdg = own.heading_rad + own.yaw_rate_rads * ageSim;
      const ownNorth = own.north_m + Math.cos(own.cog_rad) * own.sog_ms * ageSim;
      const ownEast = own.east_m + Math.sin(own.cog_rad) * own.sog_ms * ageSim;
      const ownX = ownEast, ownZ = -ownNorth;
      // P1: exact GPU wave surface -> vertical elevation + wave-slope pitch/roll
      const ownSurf = sampleOceanSurface(ownX, ownZ, elapsedS, _surfOwn);
      _targetOwnPos.set(ownX, -own.down_m + ownSurf.height, ownZ);
      const ownDx = _targetOwnPos.x - _interpOwnPos.x;
      const ownDz = _targetOwnPos.z - _interpOwnPos.z;
      const posAlpha = 1 - Math.exp(-dt * 16);
      if (ownDx * ownDx + ownDz * ownDz > 150 * 150) {
        _interpOwnPos.copy(_targetOwnPos);
      } else {
        _interpOwnPos.lerp(_targetOwnPos, posAlpha);
      }

      const ownFwdX = Math.sin(ownHdg), ownFwdZ = -Math.cos(ownHdg);
      const ownRgtX = Math.cos(ownHdg), ownRgtZ = Math.sin(ownHdg);
      const wavePitch = Math.atan(ownSurf.slopeX * ownFwdX + ownSurf.slopeZ * ownFwdZ) * 0.55;
      const waveRoll = -Math.atan(ownSurf.slopeX * ownRgtX + ownSurf.slopeZ * ownRgtZ) * 0.6;
      nedPoseToThreeQuat(
        {
          heading_rad: ownHdg,
          pitch_rad: own.pitch_rad + wavePitch,
          roll_rad: own.roll_rad + waveRoll,
        },
        _targetOwnQuat
      );
      _interpOwnQuat.slerp(_targetOwnQuat, 1 - Math.exp(-dt * 16));

      usv.root.position.copy(_interpOwnPos);
      usv.root.quaternion.copy(_interpOwnQuat);

      // Keep shadow frustum centered on ownship (previously fixed at origin ±90m)
      sunLight.position.copy(_interpOwnPos).add(sunOffset);
      sunLight.target.position.copy(_interpOwnPos);

      const presetP = ENV_PRESETS[envPresetRef.current];
      usv.updateActuators(
        dt,
        snap.ownship.rudder_actual_rad,
        snap.ownship.thrust_actual,
        snap.ownship.stw_ms,
        presetP.navLightBoost
      );
      usv.setEoFovVisible(togglesRef.current.eoFov);
      usv.setAxesVisible(togglesRef.current.localAxes);

      // Update ocean shader driven by live EnvState
      ocean.update(
        elapsedS,
        snap.env.wind_dir_rad,
        snap.env.wind_speed_ms,
        snap.env.wave_hs_m,
        snap.env.wave_period_s,
        _interpOwnPos
      );

      // Sync traffic vessels (extrapolated + smoothed between snapshots)
      syncTraffic(snap.targets, elapsedS, snap.env.wave_hs_m, dt, ageSim);

      // Update autopilot X-Ray debug overlays at 30Hz (accumulated dt keeps animation speed identical)
      debugAccum += dt;
      if (debugAccum >= 1 / 30) {
        debugLayers.update(snap, _interpOwnPos, debugAccum, togglesRef.current);
        debugAccum = 0;
      }

      // Update SpeedSense sea-foam reference & stern wake particles at 30Hz
      particleAccum += dt;
      if (particleAccum >= 1 / 30) {
        updateSpeedSenseParticles(particleAccum, snap, elapsedS);
        particleAccum = 0;
      }

      // Update camera
      updateCamera(dt, camModeRef.current, snap.ownship.heading_rad);

      // Render
      renderer.render(scene, camera);

      // Adaptive resolution governor + lightweight perf readout (imperative DOM, zero React re-render)
      statFrames += 1;
      if (!isSoftwareGl && rawMs > 0 && rawMs < 250) {
        emaFrameMs = emaFrameMs * 0.94 + rawMs * 0.06;
      }
      statCalls = renderer.info.render.calls;
      statTris = renderer.info.render.triangles;
      if (!isSoftwareGl && now - lastGovMs > 1500) {
        lastGovMs = now;
        let changed = false;
        if (emaFrameMs > 20.5 && dprScale > 0.6) {
          dprScale = Math.max(0.6, dprScale * 0.86);
          changed = true;
        } else if (emaFrameMs < 13.8 && dprScale < 1) {
          dprScale = Math.min(1, dprScale * 1.07);
          if (1 - dprScale < 0.02) dprScale = 1;
          changed = true;
        }
        if (changed) applyRenderScale();
      }
      if (now - statLastMs > 500) {
        const spanS = Math.max(0.001, (now - statLastMs) / 1000);
        const fps = statFrames / spanS;
        const avgMs = (spanS * 1000) / Math.max(1, statFrames);
        statFrames = 0;
        statLastMs = now;
        if (perfStatsEl) {
          perfStatsEl.textContent = `${fps.toFixed(0)} FPS · ${avgMs.toFixed(1)}ms · DC ${statCalls} · ${(statTris / 1000).toFixed(0)}k tri · DPR ${currentPixelRatio.toFixed(2)}${dprScale < 0.995 ? ` (${Math.round(dprScale * 100)}%)` : ''}`;
          perfStatsEl.dataset.fps = fps.toFixed(1);
          perfStatsEl.dataset.frameMs = avgMs.toFixed(2);
          perfStatsEl.dataset.calls = String(statCalls);
          perfStatsEl.dataset.triangles = String(statTris);
          perfStatsEl.dataset.dpr = currentPixelRatio.toFixed(3);
          perfStatsEl.dataset.dprScale = dprScale.toFixed(3);
          perfStatsEl.dataset.usvMeshes = `${usvBatch.after}/${usvBatch.before}`;
        }
      }

      // Update lightweight DOM floating labels at ~15 Hz
      if (now - lastLabelUpdateMs > 66) {
        lastLabelUpdateMs = now;
        updateTargetLabels(snap.targets);
      }

      if (isSoftwareGl) afterDraw(tick);
      else frameId = requestAnimationFrame(tick);
    }

    applyEnvironmentPreset(envPresetRef.current);
    applyRenderScale();
    if (!isSoftwareGl) {
      renderer.compile(scene, camera);
    }
    tick();

    return () => {
      disposed = true;
      cancelAnimationFrame(frameId);
      clearTimeout(frameId);
      resizeObs.disconnect();
      seaFoam.geo.dispose();
      seaFoam.mat.dispose();
      wakeFoam.geo.dispose();
      wakeFoam.mat.dispose();
      scene.remove(seaFoam.points, wakeFoam.points);
      controls.dispose();
      ocean.dispose();
      usv.dispose();
      debugLayers.dispose();
      if (envRT) envRT.dispose();
      pmrem.dispose();
      envSphereGeo.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === container) {
        container.removeChild(renderer.domElement);
      }
      targetVisuals.forEach((v) => {
        disposeTargetVisual(v);
      });
      targetVisuals.clear();
      for (const proto of targetProtos.values()) {
        for (const g of proto.geometries) g.dispose();
        for (const m of proto.materials) m.dispose();
      }
      targetProtos.clear();
      seaChart.dispose();
      disposeGroupResources(chartTerrainGroup);
      disposeSeamarkGroup(seamarkGroup);
    };
  }, []);

  const handleGlbUpload = async (e: React.ChangeEvent<HTMLInputElement>) => {
    const file = e.target.files?.[0];
    if (!file || !loadGlbFnRef.current) return;
    const url = URL.createObjectURL(file);
    try {
      setGlbStatus(`加载中: ${file.name}`);
      await loadGlbFnRef.current(url);
      setGlbStatus(`已加载: ${file.name}`);
    } catch {
      setGlbStatus('加载失败，已回退默认模型');
    } finally {
      URL.revokeObjectURL(url);
      e.target.value = '';
    }
  };

  const handleGlbExport = async () => {
    if (!exportGlbFnRef.current) return;
    try {
      setGlbStatus('正在导出 GLB...');
      const buf = await exportGlbFnRef.current();
      const blob = new Blob([buf], { type: 'model/gltf-binary' });
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url;
      a.download = 'usv_sim_lab_usv.glb';
      document.body.appendChild(a);
      a.click();
      a.remove();
      window.setTimeout(() => URL.revokeObjectURL(url), 1000);
      setGlbStatus(`已导出 (${Math.round(buf.byteLength / 1024)} KB)`);
    } catch {
      setGlbStatus('导出 GLB 失败');
    }
  };

  const hdgDeg = angleWrapDeg(snapshot.ownship.heading_rad * RAD2DEG);
  const rudderDeg = snapshot.ownship.rudder_actual_rad * RAD2DEG;
  const sogKn = snapshot.ownship.sog_ms * MS2KN;
  const stwKn = snapshot.ownship.stw_ms * MS2KN;
  const thrustPct = snapshot.ownship.thrust_actual * 100;

  const fsmColor =
    snapshot.fsm_state === 'EMERGENCY'
      ? 'text-rose-400 border-rose-500/60 bg-rose-950/80'
      : snapshot.fsm_state === 'DEGRADED'
        ? 'text-amber-300 border-amber-500/60 bg-amber-950/80'
        : snapshot.fsm_state === 'AUTO'
          ? 'text-emerald-300 border-emerald-500/50 bg-[#080C14]/85'
          : 'text-slate-300 border-slate-600 bg-[#080C14]/85';

  return (
    <div
      className="relative flex-1 min-h-0 w-full overflow-hidden bg-[#080C14]"
      data-twin3d-cam={camMode}
      data-twin3d-preset={envPreset}
    >
      {/* Isolated WebGL canvas mount — sibling HUD never triggers canvas teardown */}
      <div ref={mountRef} className="absolute inset-0 w-full h-full" />

      {/* 2D Projected floating vessel labels host */}
      <div ref={labelsHostRef} className="absolute inset-0 pointer-events-none overflow-hidden" />

      {/* Bridge/EO FPV Reticle & Compass Overlay */}
      {camMode === 'fpv' && (
        <div className="absolute inset-0 pointer-events-none flex items-center justify-center">
          <div className="relative w-64 h-36 border border-cyan-400/35">
            <div className="absolute left-1/2 top-0 bottom-0 w-px bg-cyan-400/25 -translate-x-1/2" />
            <div className="absolute top-1/2 left-0 right-0 h-px bg-cyan-400/25 -translate-y-1/2" />
            <div className="absolute -top-6 left-1/2 -translate-x-1/2 font-mono text-[11px] text-cyan-300 tabular-nums bg-[#080C14]/80 px-2 py-0.5 whitespace-nowrap">
              EO/FPV · HDG {hdgDeg.toFixed(1)}°
            </div>
          </div>
        </div>
      )}

      {/* Top-down North indicator arrow */}
      {camMode === 'topdown' && (
        <div className="absolute top-16 left-4 pointer-events-none flex flex-col items-center text-[10px] font-mono text-cyan-300 bg-[#080C14]/80 border border-[#1E293B] px-2 py-1">
          <span>▲ N (0°)</span>
          <span className="text-slate-400">左红 / 右绿</span>
        </div>
      )}

      {/* Minimal Top Status Bar (zero backdrop-filter over WebGL) */}
      <div className="absolute top-3 left-3 right-3 flex items-start justify-between gap-3 pointer-events-none">
        <div className="flex flex-wrap items-center gap-2 pointer-events-auto bg-[#080C14]/88 border border-[#1E293B] px-3 py-1.5 text-xs">
          <span className="font-mono tabular-nums text-slate-300">
            T+{snapshot.sim_time_s.toFixed(1)}s
          </span>
          <span className="text-slate-600">|</span>
          <span className={`font-mono text-[11px] px-1.5 py-0.5 border ${fsmColor}`}>
            {snapshot.fsm_state}
          </span>
          <span className="text-slate-300 font-medium">{snapshot.behavior}</span>
          <span className="text-cyan-300">{snapshot.colreg_rule}</span>
          <button
            type="button"
            onClick={() => setShowEvidence((v) => !v)}
            className="text-[11px] text-slate-300 hover:text-cyan-300 underline decoration-slate-600 cursor-pointer whitespace-nowrap"
          >
            证据包
          </button>
          <span
            ref={perfStatsRef}
            data-testid="twin3d-perf-stats"
            title="3D 渲染性能：FPS · 平均帧耗时 · DrawCalls · 三角形 · 实际像素比"
            className="font-mono text-[10px] text-cyan-300/90 tabular-nums whitespace-nowrap border-l border-[#1E293B] pl-2"
          >
            3D — FPS
          </span>
          {isMockMode && (
            <span className="text-[11px] font-mono text-amber-300 border border-amber-500/40 px-1.5">
              MOCK
            </span>
          )}
          {snapshot.actuator.limited && (
            <span className="text-[11px] font-mono text-amber-300">
              ▲ L0 限幅: {snapshot.actuator.limit_reason ?? 'SATURATED'}
            </span>
          )}
        </div>

        {/* Compact Telemetry Strip (Top Right) */}
        <div className="pointer-events-auto bg-[#080C14]/88 border border-[#1E293B] px-3 py-1.5 flex items-center gap-4 text-[11px] font-mono tabular-nums">
          <div className="flex items-center gap-1">
            <Compass className="w-3.5 h-3.5 text-cyan-400" />
            <span className="text-cyan-300 font-semibold">{hdgDeg.toFixed(1)}°</span>
          </div>
          <div>
            <span className="text-slate-400 mr-1">SOG</span>
            <span className="text-slate-100">{sogKn.toFixed(1)}kn</span>
          </div>
          <div>
            <span className="text-slate-400 mr-1">STW</span>
            <span className="text-slate-100">{stwKn.toFixed(1)}kn</span>
          </div>
          <div>
            <span className="text-slate-400 mr-1">舵角</span>
            <span className={Math.abs(rudderDeg) > 28 ? 'text-amber-300' : 'text-slate-100'}>
              {rudderDeg >= 0 ? '+' : ''}
              {rudderDeg.toFixed(1)}°
            </span>
          </div>
          <div>
            <span className="text-slate-400 mr-1">推力</span>
            <span className="text-slate-100">{thrustPct.toFixed(0)}%</span>
          </div>
          <div className="flex items-center gap-2 border-l border-[#1E293B] pl-3">
            <span className={snapshot.obs.gnss_valid ? 'text-emerald-400' : 'text-rose-400'}>GNSS</span>
            <span className={snapshot.obs.ais_valid ? 'text-emerald-400' : 'text-amber-400'}>AIS</span>
            <span className={snapshot.obs.radar_valid ? 'text-emerald-400' : 'text-rose-400'}>RAD</span>
            <span className={snapshot.obs.link_ok ? 'text-emerald-400' : 'text-rose-400'}>LNK</span>
          </div>
        </div>
      </div>

      {/* SpeedSense Large Telemetry Gauge (top-right, below compact strip) */}
      {camMode !== 'fpv' && (() => {
        const sogMs = snapshot.ownship.sog_ms;
        const stwMs = snapshot.ownship.stw_ms;
        const spdFull = 12;
        const spdPct = Math.max(0, Math.min(100, (sogMs / spdFull) * 100));
        const tgtPct = targetSpeedMs ? Math.max(0, Math.min(100, (targetSpeedMs / spdFull) * 100)) : null;
        const rud = snapshot.ownship.rudder_actual_rad * RAD2DEG;
        const rudPct = Math.max(-50, Math.min(50, (rud / 35) * 50));
        const rudZh = Math.abs(rud) < 0.4 ? '正舵' : (rud > 0 ? '右舵' : '左舵');
        return (
          <div className="pointer-events-none absolute top-14 right-3 w-60 bg-[#080C14]/88 border border-cyan-500/35 rounded-md px-3 py-2.5 flex flex-col gap-2 font-mono text-xs shadow-lg">
            <div className="flex items-baseline justify-between">
              <span className="text-[11px] text-cyan-300/90 font-semibold">对地航速 SOG</span>
              <span className="text-[10px] text-slate-400">{sogKn.toFixed(1)} kn</span>
            </div>
            <div className="flex items-baseline gap-1.5">
              <span className="text-3xl font-bold text-cyan-200 tabular-nums leading-none">{sogMs.toFixed(2)}</span>
              <span className="text-xs text-cyan-300">m/s</span>
              <span className="ml-auto text-[11px] text-slate-400">指令 {targetSpeedMs != null ? targetSpeedMs.toFixed(1) : '—'}</span>
            </div>
            <div className="relative h-2 rounded bg-slate-800 overflow-hidden">
              <div className="h-full bg-gradient-to-r from-sky-500 to-cyan-300 rounded" style={{ width: `${spdPct}%` }} />
              {tgtPct != null && <div className="absolute top-0 bottom-0 w-0.5 bg-amber-300" style={{ left: `${tgtPct}%` }} />}
            </div>
            <div className="flex justify-between text-[10px] text-slate-400">
              <span>对水 STW {stwMs.toFixed(2)} m/s</span>
              <span>流速 {(snapshot.env.current_speed_ms ?? 0).toFixed(2)}</span>
            </div>
            <div className="border-t border-slate-700/70 pt-1.5 flex items-center justify-between">
              <span className="text-slate-400 text-[11px]">{rudZh}</span>
              <span className={`text-base font-bold tabular-nums ${Math.abs(rud) > 25 ? 'text-amber-300' : 'text-slate-100'}`}>
                {Math.abs(rud).toFixed(1)}°
              </span>
            </div>
            <div className="relative h-1.5 bg-slate-800 rounded overflow-hidden">
              <div className="absolute left-1/2 top-0 bottom-0 w-px bg-slate-500" />
              <div className={`absolute top-0 bottom-0 rounded ${rud >= 0 ? 'bg-emerald-400' : 'bg-amber-400'}`}
                style={rud >= 0 ? { left: '50%', width: `${rudPct}%` } : { left: `${50 + rudPct}%`, width: `${-rudPct}%` }} />
            </div>
            <div className="flex justify-between text-[11px] pt-0.5">
              <span className="text-slate-400">推力 <b className="text-emerald-300 text-sm">{thrustPct.toFixed(0)}%</b></span>
              <span className="text-slate-400">航向 <b className="text-slate-100">{hdgDeg.toFixed(1)}°</b></span>
            </div>
          </div>
        );
      })()}

      {/* Evidence Summary Popover */}
      {showEvidence && (
        <div className="absolute top-14 left-3 max-w-md bg-[#080C14]/94 border border-[#1E293B] p-3 text-xs flex flex-col gap-1.5">
          <div className="flex items-center justify-between">
            <span className="font-semibold text-cyan-300">{snapshot.colreg_rule}</span>
            <button
              type="button"
              onClick={() => setShowEvidence(false)}
              className="text-slate-400 hover:text-slate-100 cursor-pointer"
            >
              关闭
            </button>
          </div>
          <p className="text-slate-300 leading-relaxed">{snapshot.evidence_summary}</p>
          <div className="font-mono text-[11px] text-slate-400 flex gap-4 pt-1 border-t border-[#1E293B]">
            <span>XTE {snapshot.xte_m.toFixed(1)}m</span>
            <span>
              CPA {snapshot.closest_cpa_m > 900 ? '—' : `${snapshot.closest_cpa_m.toFixed(0)}m`} / TCPA{' '}
              {snapshot.closest_cpa_m > 900 ? '—' : `${snapshot.closest_tcpa_s.toFixed(0)}s`}
            </span>
          </div>
        </div>
      )}

      {/* Collapsible Unified Bottom Control Dock */}
      <div
        className="absolute inset-x-0 bottom-4 flex flex-col items-center pointer-events-none px-4 z-10 transition-transform duration-200"
        style={{ transform: `translateY(${dockOpen ? '0' : 'calc(100% - 28px)'})` }}
      >
        {/* Collapse Toggle Tab */}
        <button
          type="button"
          onClick={() => setDockOpen((v) => !v)}
          className="pointer-events-auto px-3 py-1 bg-[#080C14]/92 border border-b-0 border-[#1E293B] text-[11px] text-slate-300 hover:text-cyan-300 flex items-center gap-1 cursor-pointer whitespace-nowrap"
        >
          {dockOpen ? <ChevronDown className="w-3 h-3" /> : <ChevronUp className="w-3 h-3" />}
          {dockOpen ? '隐藏控制栏 (H)' : '展开控制栏 (H)'}
        </button>

        {/* Active Popover Drawer above dock */}
        {dockOpen && activePopover === 'layers' && (
          <div className="pointer-events-auto mb-1.5 w-full max-w-[680px] bg-[#080C14]/95 border border-[#1E293B] p-3 text-xs flex flex-col gap-2.5">
            <div className="flex items-center justify-between">
              <span className="font-medium text-slate-200">透视调试叠加层</span>
              <div className="flex items-center gap-2">
                <span className="text-[11px] text-slate-400">{glbStatus}</span>
                <input
                  ref={glbInputRef}
                  type="file"
                  accept=".glb,.gltf"
                  className="hidden"
                  onChange={handleGlbUpload}
                />
                <button
                  type="button"
                  onClick={handleGlbExport}
                  className="flex items-center gap-1 px-2 py-1 border border-[#1E293B] bg-[#0E1522] text-slate-200 hover:border-cyan-400 cursor-pointer text-[11px] whitespace-nowrap"
                >
                  <Download className="w-3 h-3" />
                  导出 GLB
                </button>
                <button
                  type="button"
                  onClick={() => glbInputRef.current?.click()}
                  className="flex items-center gap-1 px-2 py-1 border border-[#1E293B] bg-[#0E1522] text-slate-200 hover:border-cyan-400 cursor-pointer text-[11px] whitespace-nowrap"
                >
                  <Upload className="w-3 h-3" />
                  加载 GLB
                </button>
              </div>
            </div>
            <div className="grid grid-cols-2 sm:grid-cols-4 gap-2">
              {(
                [
                  ['truthVsObs', '真值 vs 观测虚影'],
                  ['planning', '轨迹 / 预测 / CPA'],
                  ['safetyHalo', '安全外环 / 限幅'],
                  ['envVectors', '风 / 流 3D 矢量'],
                  ['radarRings', '雷达距离环 / 扫掠'],
                  ['radarAisFx', '雷达回波 / AIS脉冲'],
                  ['eoFov', 'EO 光电视锥'],
                  ['localAxes', '船体坐标轴 XYZ'],
                ] as const
              ).map(([k, label]) => (
                <label
                  key={k}
                  className="flex items-center gap-1.5 text-[11px] text-slate-300 cursor-pointer whitespace-nowrap"
                >
                  <input
                    type="checkbox"
                    checked={toggles[k]}
                    onChange={(e) => setToggles((prev) => ({ ...prev, [k]: e.target.checked }))}
                    className="accent-cyan-500"
                  />
                  {label}
                </label>
              ))}
            </div>

            {/* One-Click Fishery Scenario Switcher */}
            <div className="pt-2 border-t border-[#1E293B] flex flex-col gap-1.5">
              <div className="flex items-center justify-between text-[11px]">
                <span className="font-medium text-amber-300">渔业场景一键切换</span>
                <span className="text-slate-500">木质渔船 · 黄色网标灯 · 网箱 · AIS 21</span>
              </div>
              <div className="grid grid-cols-2 gap-1.5">
                {scenarios.filter(isFisheryScenario).slice(0, 6).map((s) => {
                  const active = s.id === scenarioId;
                  const shortName = s.name.replace(/^\d+\s*·\s*/, '');
                  return (
                    <button
                      key={s.id}
                      type="button"
                      onClick={() => onSelectScenario(s.id)}
                      className={`px-2 py-1.5 text-left text-[11px] border cursor-pointer truncate transition-colors ${
                        active
                          ? 'border-amber-400 bg-amber-950/65 text-amber-200 font-medium'
                          : 'border-[#1E293B] bg-[#0E1522] text-slate-300 hover:border-amber-500/60 hover:text-amber-100'
                      }`}
                      title={s.name}
                    >
                      {active ? '● ' : ''}
                      {shortName}
                    </button>
                  );
                })}
              </div>
            </div>

            {/* Live Radar Echo & AIS !AIVDM Encoding Preview for Fishery Targets */}
            {snapshot.targets.length > 0 && (
              <div className="pt-2 border-t border-[#1E293B] flex flex-col gap-1">
                <div className="flex items-center justify-between text-[10px] text-slate-400 font-mono">
                  <span>3D 目标雷达回波 / AIS !AIVDM 实时编码</span>
                  <span>Hs {snapshot.env.wave_hs_m.toFixed(2)}m</span>
                </div>
                <div className="flex flex-col gap-1 max-h-28 overflow-y-auto">
                  {(() => {
                    const seenKinds = new Set<string>();
                    const priority: TwinTargetTrack[] = [];
                    const rest: TwinTargetTrack[] = [];
                    for (const t of snapshot.targets) {
                      const key = `${t.kind}:${t.ais_active && t.source !== 'radar' ? t.ais_msg_type ?? 'ais' : 'rad'}`;
                      if (!seenKinds.has(key)) {
                        seenKinds.add(key);
                        priority.push(t);
                      } else {
                        rest.push(t);
                      }
                    }
                    return [...priority, ...rest].slice(0, 6);
                  })().map((t) => {
                    const echo = computeTwinRadarEcho(t, snapshot.env.wave_hs_m);
                    const ais = encodeTwinTargetAis(t);
                    return (
                      <div
                        key={t.id}
                        className="flex items-center gap-2 text-[10px] font-mono bg-[#0B111D] border border-[#1E293B]/80 px-2 py-1"
                      >
                        <span className="text-slate-200 shrink-0 w-20 truncate" title={t.name}>
                          {t.name}
                        </span>
                        <span
                          className={`shrink-0 px-1 border ${
                            ais.msg_type === 21
                              ? 'border-amber-500/50 text-amber-300'
                              : ais.msg_type === 18
                                ? 'border-emerald-500/50 text-emerald-300'
                                : ais.msg_type === 1
                                  ? 'border-cyan-500/50 text-cyan-300'
                                  : 'border-rose-500/50 text-rose-300'
                          }`}
                        >
                          {ais.tx_tag}
                        </span>
                        <span className="text-amber-200/90 shrink-0 tabular-nums">
                          RCS {Math.round(echo.echo_strength * 100)}%
                        </span>
                        <span className="text-slate-400 truncate flex-1" title={ais.sentence ?? echo.signature_label}>
                          {ais.sentence ? `${ais.sentence.slice(0, 34)}…` : echo.signature_label}
                        </span>
                        <span className={ais.checksum_ok ? 'text-emerald-400 shrink-0' : 'text-slate-500 shrink-0'}>
                          {ais.sentence ? (ais.checksum_ok ? 'OK' : 'ERR') : 'NO-AIS'}
                        </span>
                      </div>
                    );
                  })}
                </div>
              </div>
            )}
          </div>
        )}

        {dockOpen && activePopover === 'faults' && (
          <div className="pointer-events-auto mb-1.5 w-full max-w-[680px] bg-[#080C14]/95 border border-[#1E293B] p-3 text-xs flex flex-col gap-2">
            <div className="flex items-center justify-between">
              <span className="font-medium text-amber-300 flex items-center gap-1.5">
                <ShieldAlert className="w-3.5 h-3.5" />
                实时故障与环境突变注入
              </span>
              <div className="flex items-center gap-2">
                <button
                  type="button"
                  onClick={onTriggerStrongGust}
                  className="px-2 py-1 text-[11px] border border-amber-500/40 bg-amber-950/50 text-amber-200 hover:bg-amber-900/60 cursor-pointer"
                >
                  强阵风浪预设
                </button>
                <button
                  type="button"
                  onClick={() => setEnvPreset('fog')}
                  className="px-2 py-1 text-[11px] border border-slate-500/50 bg-slate-800 text-slate-200 hover:bg-slate-700 cursor-pointer flex items-center gap-1"
                >
                  <CloudFog className="w-3 h-3" />
                  大雾骤降
                </button>
              </div>
            </div>
            <div className="grid grid-cols-3 sm:grid-cols-4 gap-1.5">
              {FAULT_LIST.map((f) => {
                const active = manualFaults.includes(f.type);
                return (
                  <button
                    key={f.type}
                    type="button"
                    onClick={() => onToggleFault(f.type)}
                    className={`px-2 py-1.5 text-[11px] border text-left cursor-pointer whitespace-nowrap truncate ${
                      active
                        ? 'bg-rose-950/80 border-rose-500/70 text-rose-200'
                        : 'bg-[#0E1522] border-[#1E293B] text-slate-300 hover:border-slate-500'
                    }`}
                  >
                    {active ? '✖ ' : ''}
                    {f.label}
                  </button>
                );
              })}
            </div>
          </div>
        )}

        {dockOpen && activePopover === 'scenario' && (
          <div className="pointer-events-auto mb-1.5 w-full max-w-[680px] bg-[#080C14]/95 border border-[#1E293B] p-3 text-xs flex flex-col gap-2.5">
            <div className="flex flex-wrap items-center gap-2">
              <select
                value={scenarioId}
                onChange={(e) => onSelectScenario(e.target.value)}
                className="flex-1 min-w-[200px] bg-[#0E1522] border border-[#1E293B] px-2.5 py-1.5 text-xs text-slate-100"
              >
                {scenarios.map((s) => (
                  <option key={s.id} value={s.id}>
                    {s.name}
                  </option>
                ))}
              </select>
              <button
                type="button"
                onClick={() => onToggleMockMode(!isMockMode)}
                className={`px-2.5 py-1.5 border text-[11px] cursor-pointer whitespace-nowrap ${
                  isMockMode
                    ? 'border-amber-500/60 bg-amber-950/60 text-amber-200'
                    : 'border-[#1E293B] bg-[#0E1522] text-slate-300'
                }`}
              >
                {isMockMode ? '● Mock 演示中' : '切换 Mock 演示'}
              </button>
              <button
                type="button"
                onClick={onStepStarboard20}
                className={`px-2.5 py-1.5 border text-[11px] cursor-pointer whitespace-nowrap ${
                  mockRudderHold
                    ? 'border-cyan-400 bg-cyan-950/70 text-cyan-200'
                    : 'border-[#1E293B] bg-[#0E1522] text-slate-300 hover:border-cyan-500'
                }`}
              >
                {mockRudderHold ? '解除右舵 +20°' : '阶跃右舵 +20° 自检'}
              </button>
            </div>
            <div className="flex items-center gap-3 text-[11px] font-mono">
              <span className="text-slate-400 whitespace-nowrap">回放 ({replayCount})</span>
              <input
                type="range"
                min={0}
                max={Math.max(0, replayCount - 1)}
                value={replayIndex ?? Math.max(0, replayCount - 1)}
                disabled={replayCount < 2}
                onChange={(e) => onScrubReplay(parseInt(e.target.value, 10))}
                className="sim-slider flex-1"
              />
              {replayIndex !== null && (
                <button
                  type="button"
                  onClick={() => onScrubReplay(null)}
                  className="text-cyan-300 hover:text-cyan-200 whitespace-nowrap cursor-pointer"
                >
                  返回实时
                </button>
              )}
            </div>
          </div>
        )}

        {/* Main Horizontal Control Dock */}
        <div className="pointer-events-auto max-w-full bg-[#080C14]/94 border border-[#1E293B] px-3 py-2 flex items-center gap-2 overflow-x-auto">
          {/* Play / Reset / Speed */}
          <button
            type="button"
            onClick={onToggleRun}
            aria-label={isRunning ? '暂停' : '运行'}
            className="p-1.5 border border-[#1E293B] bg-[#0E1522] text-cyan-300 hover:bg-slate-800 cursor-pointer shrink-0"
          >
            {isRunning ? <Pause className="w-3.5 h-3.5" /> : <Play className="w-3.5 h-3.5" />}
          </button>
          <button
            type="button"
            onClick={onReset}
            aria-label="重置"
            className="p-1.5 border border-[#1E293B] bg-[#0E1522] text-slate-300 hover:text-white cursor-pointer shrink-0"
          >
            <RotateCcw className="w-3.5 h-3.5" />
          </button>
          <select
            aria-label="倍速"
            value={speedMult}
            onChange={(e) => onChangeSpeed(parseInt(e.target.value, 10))}
            className="bg-[#0E1522] border border-[#1E293B] px-1.5 py-1 text-[11px] font-mono text-slate-200 shrink-0"
          >
            {[1, 2, 5, 10].map((sp) => (
              <option key={sp} value={sp}>
                {sp}x
              </option>
            ))}
          </select>

          <span className="h-5 w-px bg-[#1E293B] shrink-0" />

          {/* 4 Camera Presets */}
          <div className="flex items-center border border-[#1E293B] bg-[#0E1522] shrink-0">
            <Camera className="w-3 h-3 text-slate-400 mx-1.5" />
            {CAMERA_MODES.map((m) => (
              <button
                key={m.id}
                type="button"
                onClick={() => setCamMode(m.id)}
                className={`px-2 py-1 text-[11px] cursor-pointer whitespace-nowrap ${
                  camMode === m.id
                    ? 'bg-cyan-500/25 text-cyan-300 font-semibold'
                    : 'text-slate-400 hover:text-slate-200'
                }`}
              >
                {m.label}
              </button>
            ))}
          </div>

          <span className="h-5 w-px bg-[#1E293B] shrink-0" />

          {/* 4 Environment Presets */}
          <div className="flex items-center border border-[#1E293B] bg-[#0E1522] shrink-0">
            {ENV_LIST.map((ep) => (
              <button
                key={ep.id}
                type="button"
                onClick={() => setEnvPreset(ep.id)}
                className={`px-2 py-1 text-[11px] cursor-pointer whitespace-nowrap ${
                  envPreset === ep.id
                    ? 'bg-amber-500/25 text-amber-200 font-semibold'
                    : 'text-slate-400 hover:text-slate-200'
                }`}
              >
                {ep.label}
              </button>
            ))}
          </div>

          <span className="h-5 w-px bg-[#1E293B] shrink-0" />

          {/* Perf Mode */}
          <button
            type="button"
            onClick={() => setPerfMode((p) => (p === 'high' ? 'balanced' : 'high'))}
            className="px-2 py-1 border border-[#1E293B] bg-[#0E1522] text-[11px] text-slate-300 hover:text-white cursor-pointer whitespace-nowrap shrink-0"
          >
            {perfMode === 'high' ? '高画质' : '流畅模式'}
          </button>

          {/* Drawer Toggle Buttons */}
          <button
            type="button"
            onClick={() => setActivePopover((p) => (p === 'layers' ? null : 'layers'))}
            className={`flex items-center gap-1 px-2.5 py-1 border text-[11px] cursor-pointer whitespace-nowrap shrink-0 ${
              activePopover === 'layers'
                ? 'border-cyan-400 bg-cyan-950/60 text-cyan-200'
                : 'border-[#1E293B] bg-[#0E1522] text-slate-300 hover:text-white'
            }`}
          >
            <Layers className="w-3 h-3" />
            图层
          </button>
          <button
            type="button"
            onClick={() => setActivePopover((p) => (p === 'faults' ? null : 'faults'))}
            className={`flex items-center gap-1 px-2.5 py-1 border text-[11px] cursor-pointer whitespace-nowrap shrink-0 ${
              activePopover === 'faults' || manualFaults.length > 0
                ? 'border-amber-500/60 bg-amber-950/50 text-amber-200'
                : 'border-[#1E293B] bg-[#0E1522] text-slate-300 hover:text-white'
            }`}
          >
            <ShieldAlert className="w-3 h-3" />
            故障{manualFaults.length > 0 ? `(${manualFaults.length})` : ''}
          </button>
          <button
            type="button"
            onClick={() => setActivePopover((p) => (p === 'scenario' ? null : 'scenario'))}
            className={`flex items-center gap-1 px-2.5 py-1 border text-[11px] cursor-pointer whitespace-nowrap shrink-0 ${
              activePopover === 'scenario'
                ? 'border-cyan-400 bg-cyan-950/60 text-cyan-200'
                : 'border-[#1E293B] bg-[#0E1522] text-slate-300 hover:text-white'
            }`}
          >
            <Eye className="w-3 h-3" />
            场景/回放
          </button>
        </div>
      </div>
    </div>
  );
};
