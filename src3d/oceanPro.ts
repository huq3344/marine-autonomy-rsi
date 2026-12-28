/**
 * P1 maritime-grade ocean + atmospheric sky override (lives entirely in our own src3d/ wrapper;
 * original USV Sim Lab files stay untouched).
 *
 * - 6-component Gerstner ocean with analytic normals, sky-gradient Fresnel reflection,
 *   multi-lobe sun glitter, crest subsurface scattering, noise-broken whitecaps, 100m nautical grid
 *   and FogExp2 horizon blend.
 * - CPU `sampleOceanSurface` / `sampleOceanHeight` mirror the EXACT GPU wave model (same directions,
 *   lengths, amplitudes, steepness, phase speeds) so ownship, target vessels and foam ride the real surface.
 * - Procedural sky dome: zenith/horizon gradient, sun azimuth warm band, drifting clouds, night stars,
 *   sun/moon disc + glow; also used to bake a sky-matched PMREM environment map.
 * - Low-cost far-ocean ring skirt hides the main plane edge at horizon / top-down views.
 */
import * as THREE from 'three';
import type { TwinEnvPreset } from '@usv/twin3d/contract';
import { ENV_PRESETS, type EnvPresetParams } from '@usv/twin3d/oceanShader';
import { nedHeadingToThreeDir } from '@usv/twin3d/coords';

export { ENV_PRESETS };
export type { EnvPresetParams };

interface ProExtras {
  cloudCover: number;
  starAmount: number;
  fogAmount: number;
  sunPower: number;
  sunGlow: number;
}

const PRO_EXTRAS: Record<TwinEnvPreset, ProExtras> = {
  day: { cloudCover: 0.42, starAmount: 0.0, fogAmount: 0.0, sunPower: 1.0, sunGlow: 1.0 },
  dusk: { cloudCover: 0.50, starAmount: 0.06, fogAmount: 0.04, sunPower: 1.1, sunGlow: 1.15 },
  night: { cloudCover: 0.30, starAmount: 0.75, fogAmount: 0.10, sunPower: 0.42, sunGlow: 0.35 },
  fog: { cloudCover: 0.86, starAmount: 0.0, fogAmount: 1.0, sunPower: 0.12, sunGlow: 0.16 },
};

// ---------------- Shared wave model (keep GLSL & JS in lockstep) ----------------

const NUM_WAVES = 6;
// Per-wave: [length factor, amplitude factor, steepness Q, time factor]
const WAVE_PARAMS: ReadonlyArray<readonly [number, number, number, number]> = [
  [1.0, 0.5, 0.3, 1.0],
  [0.63, 0.25, 0.24, 1.12],
  [0.41, 0.14, 0.18, 1.37],
  [0.28, 0.075, 0.13, 1.71],
  [0.19, 0.042, 0.09, 2.05],
  [0.13, 0.024, 0.06, 2.41],
];

// Direction rotations: d1, d2(+31.4°), d3(-43.8°), d4(+90°), d5(-19.9°), d6(+36.9°)
const DIR_ROT: ReadonlyArray<readonly [number, number]> = [
  [1.0, 0.0],
  [0.85, 0.52],
  [0.72, -0.69],
  [0.0, 1.0],
  [0.94, -0.34],
  [0.8, 0.6],
];

// Live wave uniforms mirrored for CPU sampling (updated by ocean.update each frame)
let _waveAmp = 0.35;
let _waveLen = 36.0;
let _waveDirX = 0.7;
let _waveDirZ = 0.7;
let _waveTime = 0;

interface WaveComp {
  dx: number;
  dz: number;
  k: number;
  c: number;
  amp: number;
  qa: number;
  qk: number;
  tFactor: number;
}

const _comps: WaveComp[] = Array.from({ length: NUM_WAVES }, () => ({
  dx: 0, dz: 0, k: 0, c: 0, amp: 0, qa: 0, qk: 0, tFactor: 1,
}));

function rebuildComps(): void {
  const d1x = _waveDirX, d1z = _waveDirZ;
  const l1 = Math.hypot(d1x, d1z) || 1;
  const nx = d1x / l1, nz = d1z / l1;
  const baseAmp = Math.max(0.02, _waveAmp);
  const baseLen = Math.max(8.0, _waveLen);
  for (let i = 0; i < NUM_WAVES; i++) {
    const [lx, ly] = DIR_ROT[i];
    let dx = nx * lx - nz * ly;
    let dz = nx * ly + nz * lx;
    const dl = Math.hypot(dx, dz) || 1;
    dx /= dl; dz /= dl;
    const [lenF, ampF, steep, tF] = WAVE_PARAMS[i];
    const wl = Math.max(baseLen * lenF, 2.0);
    const k = (Math.PI * 2) / wl;
    const c = Math.sqrt(9.80665 / k);
    const amp = baseAmp * ampF;
    const comp = _comps[i];
    comp.dx = dx; comp.dz = dz; comp.k = k; comp.c = c; comp.amp = amp;
    comp.qa = steep * amp;
    comp.qk = steep * amp * k;
    comp.tFactor = tF;
  }
}
rebuildComps();

export interface OceanSurfaceSample {
  height: number;
  slopeX: number;
  slopeZ: number;
}

/**
 * Exact CPU evaluation of the GPU Gerstner surface at world (x, z):
 * 2 fixed-point iterations invert horizontal (choppy) displacement, then analytic normal -> slope.
 */
export function sampleOceanSurface(x: number, z: number, elapsedS: number, out: OceanSurfaceSample): OceanSurfaceSample {
  const t = elapsedS * 1.0;
  let px = x, pz = z;
  for (let iter = 0; iter < 2; iter++) {
    let ox = 0, oz = 0;
    for (let i = 0; i < NUM_WAVES; i++) {
      const w = _comps[i];
      const f = w.k * (w.dx * px + w.dz * pz - w.c * (t * w.tFactor));
      const cosF = Math.cos(f);
      ox += w.qa * w.dx * cosF;
      oz += w.qa * w.dz * cosF;
    }
    px = x - ox;
    pz = z - oz;
  }
  let h = 0, dhdx = 0, dhdz = 0, dDxdx = 0, dDxdz = 0, dDzdx = 0, dDzdz = 0;
  for (let i = 0; i < NUM_WAVES; i++) {
    const w = _comps[i];
    const f = w.k * (w.dx * px + w.dz * pz - w.c * (t * w.tFactor));
    const sinF = Math.sin(f);
    const cosF = Math.cos(f);
    h += w.amp * sinF;
    dhdx += w.k * w.amp * w.dx * cosF;
    dhdz += w.k * w.amp * w.dz * cosF;
    dDxdx -= w.qk * w.dx * w.dx * sinF;
    dDxdz -= w.qk * w.dx * w.dz * sinF;
    dDzdx -= w.qk * w.dz * w.dx * sinF;
    dDzdz -= w.qk * w.dz * w.dz * sinF;
  }
  // T_x = dP/dx = (1 + dDxdx, dhdx, dDzdx), T_z = dP/dz = (dDxdz, dhdz, 1 + dDzdz)
  const txx = 1 + dDxdx, txy = dhdx, txz = dDzdx;
  const tzx = dDxdz, tzy = dhdz, tzz = 1 + dDzdz;
  // N = cross(T_z, T_x) (upward-facing)
  const nx = tzy * txz - tzz * txy;
  const ny = tzz * txx - tzx * txz;
  const nz = tzx * txy - tzy * txx;
  const invNy = 1 / (Math.abs(ny) < 1e-5 ? (ny < 0 ? -1e-5 : 1e-5) : ny);
  out.height = h;
  out.slopeX = -nx * invNy;
  out.slopeZ = -nz * invNy;
  return out;
}

const _fastOut: OceanSurfaceSample = { height: 0, slopeX: 0, slopeZ: 0 };

/**
 * Fast height-only sampling at rest (x, z) — matches the GPU wave model to within a few cm
 * (horizontal choppiness omitted). Used for foam/wake particles where 6 sin calls is enough.
 */
export function sampleOceanHeight(x: number, z: number, elapsedS: number, _waveHsM?: number): number {
  let h = 0;
  const t = elapsedS;
  for (let i = 0; i < NUM_WAVES; i++) {
    const w = _comps[i];
    const f = w.k * (w.dx * x + w.dz * z - w.c * (t * w.tFactor));
    h += w.amp * Math.sin(f);
  }
  return h;
}

/** Convenience wrapper returning height only (accurate path). */
export function sampleOceanSurfaceHeight(x: number, z: number, elapsedS: number): number {
  sampleOceanSurface(x, z, elapsedS, _fastOut);
  return _fastOut.height;
}

// ---------------- GLSL ----------------

const OCEAN_VERTEX_SHADER = /* glsl */ `
  uniform float uTime;
  uniform float uWaveAmp;
  uniform float uWaveLen;
  uniform vec2 uWaveDir;

  varying vec3 vWorldPos;
  varying vec3 vNormal;
  varying float vCrest;
  varying float vFogDepth;

  void addWave(vec2 dir, float steep, float wl, float amp, float time, float fade, vec2 p, inout vec3 disp, inout vec3 tx, inout vec3 tz) {
    float k = 6.2831853 / max(wl, 2.0);
    float c = sqrt(9.80665 / k);
    vec2 d = normalize(dir);
    float f = k * (dot(d, p) - c * time);
    float sinF = sin(f);
    float cosF = cos(f);
    float a = amp * fade;
    float ka = k * a;
    float qa = steep * a;
    float qk = qa * k;
    disp += vec3(d.x * qa * cosF, a * sinF, d.y * qa * cosF);
    tx += vec3(-qk * d.x * d.x * sinF, ka * d.x * cosF, -qk * d.x * d.y * sinF);
    tz += vec3(-qk * d.x * d.y * sinF, ka * d.y * cosF, -qk * d.y * d.y * sinF);
  }

  void main() {
    vec4 wp0 = modelMatrix * vec4(position, 1.0);
    vec3 p = wp0.xyz;
    vec2 p2 = p.xz;
    float dist = length(p2 - cameraPosition.xz);
    float baseAmp = max(0.02, uWaveAmp);
    float baseLen = max(8.0, uWaveLen);

    vec2 d1 = normalize(uWaveDir);
    vec2 d2 = normalize(vec2(d1.x * 0.85 - d1.y * 0.52, d1.x * 0.52 + d1.y * 0.85));
    vec2 d3 = normalize(vec2(d1.x * 0.72 + d1.y * 0.69, -d1.x * 0.69 + d1.y * 0.72));
    vec2 d4 = normalize(vec2(-d1.y, d1.x));
    vec2 d5 = normalize(vec2(d1.x * 0.94 + d1.y * 0.34, -d1.x * 0.34 + d1.y * 0.94));
    vec2 d6 = normalize(vec2(d1.x * 0.80 - d1.y * 0.60, d1.x * 0.60 + d1.y * 0.80));

    vec3 disp = vec3(0.0);
    vec3 tx = vec3(1.0, 0.0, 0.0);
    vec3 tz = vec3(0.0, 0.0, 1.0);

    addWave(d1, 0.30, baseLen,        baseAmp * 0.500, uTime,        1.0 - smoothstep(240.0, 950.0, dist), p2, disp, tx, tz);
    addWave(d2, 0.24, baseLen * 0.63, baseAmp * 0.250, uTime * 1.12, 1.0 - smoothstep(200.0, 820.0, dist), p2, disp, tx, tz);
    addWave(d3, 0.18, baseLen * 0.41, baseAmp * 0.140, uTime * 1.37, 1.0 - smoothstep(160.0, 660.0, dist), p2, disp, tx, tz);
    addWave(d4, 0.13, baseLen * 0.28, baseAmp * 0.075, uTime * 1.71, 1.0 - smoothstep(120.0, 520.0, dist), p2, disp, tx, tz);
    addWave(d5, 0.09, baseLen * 0.19, baseAmp * 0.042, uTime * 2.05, 1.0 - smoothstep(80.0, 330.0, dist), p2, disp, tx, tz);
    addWave(d6, 0.06, baseLen * 0.13, baseAmp * 0.024, uTime * 2.41, 1.0 - smoothstep(45.0, 210.0, dist), p2, disp, tx, tz);

    vec3 displaced = p + disp;
    vWorldPos = displaced;
    vNormal = normalize(cross(tz, tx));
    vCrest = clamp((disp.y / max(baseAmp, 0.05)) * 0.5 + 0.5, 0.0, 1.0);

    vec4 mvPos = viewMatrix * vec4(displaced, 1.0);
    vFogDepth = -mvPos.z;
    gl_Position = projectionMatrix * mvPos;
  }
`;

const OCEAN_FRAGMENT_SHADER = /* glsl */ `
  uniform float uTime;
  uniform vec3 uDeepColor;
  uniform vec3 uShallowColor;
  uniform vec3 uSkyTop;
  uniform vec3 uSkyHorizon;
  uniform vec3 uSunColor;
  uniform vec3 uSunDir;
  uniform vec3 uFoamTint;
  uniform vec3 uFogColor;
  uniform float uFogDensity;
  uniform float uWaveAmp;
  uniform float uSunPower;

  varying vec3 vWorldPos;
  varying vec3 vNormal;
  varying float vCrest;
  varying float vFogDepth;

  float hash21(vec2 p) {
    p = fract(p * vec2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return fract(p.x * p.y);
  }

  float vnoise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    float a = hash21(i);
    float b = hash21(i + vec2(1.0, 0.0));
    float c = hash21(i + vec2(0.0, 1.0));
    float d = hash21(i + vec2(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
  }

  vec3 skyGradient(vec3 dir) {
    float h = clamp(dir.y, 0.0, 1.0);
    return mix(uSkyHorizon, uSkyTop, pow(h, 0.55));
  }

  void main() {
    vec2 p = vWorldPos.xz;
    float s1 = sin(dot(p, vec2(0.11, 0.07)) + uTime * 1.15);
    float s2 = sin(dot(p, vec2(-0.08, 0.14)) - uTime * 0.92);
    float s3 = sin(dot(p, vec2(0.23, -0.17)) + uTime * 1.55);
    float s4 = sin(dot(p, vec2(-0.29, -0.21)) - uTime * 1.85);
    float s5 = sin(dot(p, vec2(0.61, 0.47)) + uTime * 2.35);
    float s6 = sin(dot(p, vec2(-0.53, 0.68)) - uTime * 2.75);
    float rippleFade = 1.0 - smoothstep(180.0, 620.0, vFogDepth);
    vec3 ripple = vec3(
      s1 * 0.032 + s3 * 0.022 + s5 * 0.012,
      0.0,
      s2 * 0.032 + s4 * 0.022 + s6 * 0.012
    ) * rippleFade;
    float rFoam = (s1 + s2 + s3 * 0.5) * 0.14;

    vec3 N = normalize(vNormal + ripple);
    vec3 V = normalize(cameraPosition - vWorldPos);
    vec3 L = normalize(uSunDir);
    vec3 H = normalize(L + V);

    float ndotv = max(dot(N, V), 0.0);
    float fresnel = 0.02 + 0.98 * pow(1.0 - ndotv, 5.0);

    // Crest subsurface scattering when looking toward the sun through thin wave tops
    float crest = smoothstep(0.55, 0.95, vCrest);
    float sss = pow(max(dot(N, L), 0.0), 2.0) * crest * 0.55;

    vec3 waterBody = mix(uDeepColor, uShallowColor, clamp(vCrest * 0.46 + sss * 0.40, 0.0, 1.0));
    float diff = max(dot(N, L), 0.0);
    waterBody *= (0.74 + 0.32 * diff);

    // Sky-gradient reflection + sun glow along reflection vector
    vec3 R = reflect(-V, N);
    R.y = abs(R.y);
    vec3 reflCol = skyGradient(R);
    reflCol += uSunColor * pow(max(dot(R, L), 0.0), 24.0) * 0.32 * uSunPower;
    vec3 col = mix(waterBody, reflCol, clamp(fresnel, 0.0, 0.88));

    // Multi-lobe sun glitter (fade overhead glare in steep top-down view)
    float topdownFade = smoothstep(0.95, 0.56, V.y);
    float ndoth = max(dot(N, H), 0.0);
    float spec = pow(ndoth, 320.0) * 1.35 * topdownFade * uSunPower;
    float broadSpec = pow(ndoth, 42.0) * 0.14 * topdownFade * uSunPower;
    col += uSunColor * (spec + broadSpec);

    // Whitecaps broken up with procedural noise streaks
    float foamNoise = vnoise(p * 0.42 + vec2(uTime * 0.11, -uTime * 0.07));
    float foamMask = smoothstep(0.70, 0.97, vCrest + rFoam + (foamNoise - 0.5) * 0.16) * clamp(uWaveAmp * 1.25, 0.05, 0.78);
    col = mix(col, uFoamTint, foamMask * 0.55);

    // Subtle 100m nautical reference grid carved into the sea surface
    vec2 grid = abs(fract(vWorldPos.xz / 100.0 - 0.5) - 0.5) / max(fwidth(vWorldPos.xz / 100.0), vec2(0.0001));
    float gridLine = 1.0 - min(min(grid.x, grid.y), 1.0);
    float gridFade = 1.0 - smoothstep(140.0, 520.0, vFogDepth);
    col = mix(col, uFoamTint, gridLine * gridFade * 0.085);

    // Exponential squared fog matching scene.fog FogExp2
    float fogFactor = 1.0 - exp(-uFogDensity * uFogDensity * vFogDepth * vFogDepth);
    col = mix(col, uFogColor, clamp(fogFactor, 0.0, 1.0));

    gl_FragColor = vec4(col, 1.0);
  }
`;

const FAR_VERTEX_SHADER = /* glsl */ `
  varying float vFogDepth;
  void main() {
    vec4 mv = viewMatrix * modelMatrix * vec4(position, 1.0);
    vFogDepth = -mv.z;
    gl_Position = projectionMatrix * mv;
  }
`;

const FAR_FRAGMENT_SHADER = /* glsl */ `
  uniform vec3 uDeepColor;
  uniform vec3 uShallowColor;
  uniform vec3 uSkyHorizon;
  uniform vec3 uFogColor;
  uniform float uFogDensity;
  varying float vFogDepth;
  void main() {
    vec3 base = mix(uDeepColor, uShallowColor, 0.28);
    vec3 col = mix(base, uSkyHorizon, 0.58);
    float fogFactor = 1.0 - exp(-uFogDensity * uFogDensity * vFogDepth * vFogDepth);
    col = mix(col, uFogColor, clamp(fogFactor, 0.0, 1.0));
    gl_FragColor = vec4(col, 1.0);
  }
`;

const SKY_VERTEX_SHADER = /* glsl */ `
  varying vec3 vLocalDir;
  void main() {
    vLocalDir = normalize(position);
    gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
  }
`;

const SKY_FRAGMENT_SHADER = /* glsl */ `
  uniform vec3 uTopColor;
  uniform vec3 uHorizonColor;
  uniform vec3 uSunColor;
  uniform vec3 uSunDir;
  uniform float uSunGlow;
  uniform float uTime;
  uniform float uCloudCover;
  uniform float uStarAmount;
  uniform float uFogAmount;

  varying vec3 vLocalDir;

  float hash21(vec2 p) {
    p = fract(p * vec2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return fract(p.x * p.y);
  }

  float cloudField(vec2 p, float t) {
    float n = 0.0;
    n += sin(p.x * 0.85 + sin(p.y * 0.65 + t * 0.04) * 1.5) * 0.50;
    n += sin(p.y * 1.55 - p.x * 0.55 + sin(p.x * 0.45 - t * 0.03) * 1.2) * 0.30;
    n += sin((p.x + p.y) * 2.70 + t * 0.06) * 0.14;
    return n * 0.5 + 0.5;
  }

  void main() {
    vec3 dir = normalize(vLocalDir);
    float h = max(dir.y, 0.0);
    vec3 L = normalize(uSunDir);
    float sunDot = max(dot(dir, L), 0.0);

    vec3 col = mix(uHorizonColor, uTopColor, pow(h, 0.55));

    // Warm scattering band near the horizon on the sun side
    vec2 az = normalize(vec2(dir.x, dir.z) + vec2(1e-5));
    vec2 laz = normalize(vec2(L.x, L.z) + vec2(1e-5));
    float sunAz = max(dot(az, laz), 0.0);
    col += uSunColor * pow(sunAz, 4.0) * (1.0 - smoothstep(0.0, 0.42, h)) * 0.22 * uSunGlow;

    // Drifting procedural clouds
    if (dir.y > 0.005) {
      vec2 cuv = dir.xz / (dir.y + 0.16) * 1.35 + vec2(uTime * 0.004, uTime * 0.002);
      float cf = cloudField(cuv, uTime);
      float cover = mix(0.95, 0.25, clamp(uCloudCover, 0.0, 1.0));
      float dens = smoothstep(cover, cover + 0.32, cf) * smoothstep(0.0, 0.22, dir.y);
      float lit = 0.55 + 0.45 * pow(sunDot, 2.0);
      vec3 cloudCol = mix(uHorizonColor * 0.86, uSunColor, 0.35 * lit) * (0.78 + 0.30 * lit);
      cloudCol = mix(cloudCol, uHorizonColor, uFogAmount * 0.75);
      col = mix(col, cloudCol, dens * mix(0.72, 0.45, uFogAmount));
    }

    // Night stars
    if (uStarAmount > 0.01 && dir.y > 0.02) {
      vec2 sp = dir.xz / (dir.y + 0.35) * 130.0;
      vec2 sid = floor(sp);
      vec2 sf = fract(sp) - 0.5;
      float rnd = hash21(sid);
      float star = step(0.994, rnd) * smoothstep(0.28, 0.02, length(sf));
      col += vec3(0.82, 0.90, 1.0) * star * uStarAmount * (0.55 + 0.45 * hash21(sid + 7.3)) * smoothstep(0.02, 0.22, dir.y);
    }

    // Sun / moon disc + halo
    col += uSunColor * (smoothstep(0.99935, 0.99975, sunDot) * 1.55 + pow(sunDot, 220.0) * 0.42 + pow(sunDot, 18.0) * 0.14) * uSunGlow;

    // Blend below horizon into horizon haze so no gap shows behind the far-ocean ring
    col = mix(uHorizonColor, col, smoothstep(-0.02, 0.03, dir.y));
    gl_FragColor = vec4(col, 1.0);
  }
`;

export interface ProOceanSystem {
  mesh: THREE.Mesh;
  skyMesh: THREE.Mesh;
  farMesh: THREE.Mesh;
  uniforms: Record<string, THREE.IUniform>;
  skyUniforms: Record<string, THREE.IUniform>;
  update: (
    elapsedS: number,
    windDirRad: number,
    windSpeedMs: number,
    waveHsM: number,
    wavePeriodS: number,
    centerPos: THREE.Vector3
  ) => void;
  applyPreset: (preset: TwinEnvPreset) => EnvPresetParams;
  dispose: () => void;
}

const _dirTmp = new THREE.Vector3();

export function createOceanSystem(highQuality = true): ProOceanSystem {
  const segs = highQuality ? 160 : 88;
  const geom = new THREE.PlaneGeometry(2400, 2400, segs, segs);
  geom.rotateX(-Math.PI / 2);

  const initPreset = ENV_PRESETS.day;
  const extras = PRO_EXTRAS.day;
  const uniforms: Record<string, THREE.IUniform> = {
    uTime: { value: 0 },
    uWaveAmp: { value: 0.35 },
    uWaveLen: { value: 36.0 },
    uWaveDir: { value: new THREE.Vector2(0.7, 0.7) },
    uDeepColor: { value: new THREE.Color(initPreset.waterDeep) },
    uShallowColor: { value: new THREE.Color(initPreset.waterShallow) },
    uSkyTop: { value: new THREE.Color(initPreset.skyTop) },
    uSkyHorizon: { value: new THREE.Color(initPreset.skyHorizon) },
    uSunColor: { value: new THREE.Color(initPreset.sunColor) },
    uSunDir: { value: new THREE.Vector3(...initPreset.sunDir) },
    uFoamTint: { value: new THREE.Color(initPreset.foamTint) },
    uFogColor: { value: new THREE.Color(initPreset.fogColor) },
    uFogDensity: { value: initPreset.fogDensity },
    uSunPower: { value: extras.sunPower },
  };

  const mat = new THREE.ShaderMaterial({
    uniforms,
    vertexShader: OCEAN_VERTEX_SHADER,
    fragmentShader: OCEAN_FRAGMENT_SHADER,
    side: THREE.FrontSide,
  });

  const mesh = new THREE.Mesh(geom, mat);
  mesh.name = 'gerstner_ocean_pro';
  mesh.frustumCulled = false;

  // Far-ocean ring skirt: fills beyond the 2400m detailed plane with horizon-matched water color
  const farGeo = new THREE.RingGeometry(1100, 7000, 64, 1);
  farGeo.rotateX(-Math.PI / 2);
  const farUniforms: Record<string, THREE.IUniform> = {
    uDeepColor: uniforms.uDeepColor,
    uShallowColor: uniforms.uShallowColor,
    uSkyHorizon: uniforms.uSkyHorizon,
    uFogColor: uniforms.uFogColor,
    uFogDensity: uniforms.uFogDensity,
  };
  const farMat = new THREE.ShaderMaterial({
    uniforms: farUniforms,
    vertexShader: FAR_VERTEX_SHADER,
    fragmentShader: FAR_FRAGMENT_SHADER,
    side: THREE.DoubleSide,
  });
  const farMesh = new THREE.Mesh(farGeo, farMat);
  farMesh.name = 'far_ocean_skirt';
  farMesh.position.y = -0.25;
  farMesh.frustumCulled = false;

  const skyGeo = new THREE.SphereGeometry(1400, 48, 24);
  const skyUniforms: Record<string, THREE.IUniform> = {
    uTopColor: { value: new THREE.Color(initPreset.skyTop) },
    uHorizonColor: { value: new THREE.Color(initPreset.skyHorizon) },
    uSunColor: { value: new THREE.Color(initPreset.sunColor) },
    uSunDir: { value: new THREE.Vector3(...initPreset.sunDir) },
    uSunGlow: { value: extras.sunGlow },
    uTime: { value: 0 },
    uCloudCover: { value: extras.cloudCover },
    uStarAmount: { value: extras.starAmount },
    uFogAmount: { value: extras.fogAmount },
  };
  const skyMat = new THREE.ShaderMaterial({
    uniforms: skyUniforms,
    vertexShader: SKY_VERTEX_SHADER,
    fragmentShader: SKY_FRAGMENT_SHADER,
    side: THREE.BackSide,
    depthWrite: false,
  });
  const skyMesh = new THREE.Mesh(skyGeo, skyMat);
  skyMesh.name = 'sky_dome_pro';
  skyMesh.frustumCulled = false;

  return {
    mesh,
    skyMesh,
    farMesh,
    uniforms,
    skyUniforms,
    update(elapsedS, windDirRad, windSpeedMs, waveHsM, wavePeriodS, centerPos) {
      uniforms.uTime.value = elapsedS;
      skyUniforms.uTime.value = elapsedS;

      const sx = Math.round(centerPos.x / 100) * 100;
      const sz = Math.round(centerPos.z / 100) * 100;
      mesh.position.set(sx, 0, sz);
      farMesh.position.set(centerPos.x, -0.25, centerPos.z);
      skyMesh.position.set(centerPos.x, 0, centerPos.z);

      // Wave propagates downwind (windDirRad is meteorological FROM -> +PI for TOWARD)
      nedHeadingToThreeDir(windDirRad + Math.PI, _dirTmp);
      (uniforms.uWaveDir.value as THREE.Vector2).set(_dirTmp.x, _dirTmp.z);
      const amp = Math.max(0.06, Math.min(1.6, waveHsM * 0.72 + windSpeedMs * 0.025));
      const wl = Math.max(14, Math.min(68, wavePeriodS * wavePeriodS * 1.1 + windSpeedMs * 0.8));
      uniforms.uWaveAmp.value = amp;
      uniforms.uWaveLen.value = wl;

      // Mirror exact params for CPU surface sampling
      _waveAmp = amp;
      _waveLen = wl;
      _waveDirX = _dirTmp.x;
      _waveDirZ = _dirTmp.z;
      _waveTime = elapsedS;
      rebuildComps();
    },
    applyPreset(preset) {
      const p = ENV_PRESETS[preset];
      const ex = PRO_EXTRAS[preset];
      (uniforms.uDeepColor.value as THREE.Color).set(p.waterDeep);
      (uniforms.uShallowColor.value as THREE.Color).set(p.waterShallow);
      (uniforms.uSkyTop.value as THREE.Color).set(p.skyTop);
      (uniforms.uSkyHorizon.value as THREE.Color).set(p.skyHorizon);
      (uniforms.uSunColor.value as THREE.Color).set(p.sunColor);
      (uniforms.uSunDir.value as THREE.Vector3).set(...p.sunDir);
      (uniforms.uFoamTint.value as THREE.Color).set(p.foamTint);
      (uniforms.uFogColor.value as THREE.Color).set(p.fogColor);
      uniforms.uFogDensity.value = p.fogDensity;
      uniforms.uSunPower.value = ex.sunPower;

      (skyUniforms.uTopColor.value as THREE.Color).set(p.skyTop);
      (skyUniforms.uHorizonColor.value as THREE.Color).set(p.skyHorizon);
      (skyUniforms.uSunColor.value as THREE.Color).set(p.sunColor);
      (skyUniforms.uSunDir.value as THREE.Vector3).set(...p.sunDir);
      skyUniforms.uSunGlow.value = ex.sunGlow;
      skyUniforms.uCloudCover.value = ex.cloudCover;
      skyUniforms.uStarAmount.value = ex.starAmount;
      skyUniforms.uFogAmount.value = ex.fogAmount;
      return p;
    },
    dispose() {
      geom.dispose();
      mat.dispose();
      farGeo.dispose();
      farMat.dispose();
      skyGeo.dispose();
      skyMat.dispose();
    },
  };
}
