// Pure-additive build of Cloud 3D Supervisor using USV's local Vite/React/Tailwind toolchain.
// Does NOT modify any file inside USV Sim Lab.
import path from 'node:path';
import fs from 'node:fs';
import { pathToFileURL, fileURLToPath } from 'node:url';
import { createRequire } from 'node:module';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const USV = 'C:/Users/Administrator/Downloads/usv-sim-lab-·-船舶自动驾驶数字孪生仿真台';
const req = createRequire(path.join(USV, 'package.json'));

const { build } = await import(pathToFileURL(req.resolve('vite')).href);
const reactMod = await import(pathToFileURL(req.resolve('@vitejs/plugin-react')).href);
const tailwindMod = await import(pathToFileURL(req.resolve('@tailwindcss/vite')).href);
const react = reactMod.default || reactMod;
const tailwindcss = tailwindMod.default || tailwindMod;

const outDir = path.join(ROOT, 'dist-supervisor');
fs.rmSync(outDir, { recursive: true, force: true });

await build({
  configFile: false,
  root: path.join(ROOT, 'src3d'),
  base: './',
  logLevel: 'info',
  plugins: [react(), tailwindcss()],
  resolve: {
    alias: {
      '@usv': path.join(USV, 'src'),
    },
    dedupe: ['react', 'react-dom', 'three'],
  },
  optimizeDeps: { include: ['react', 'react-dom', 'react-dom/client', 'three'] },
  build: {
    outDir,
    emptyOutDir: true,
    target: 'es2022',
    chunkSizeWarningLimit: 3000,
    rollupOptions: {
      input: { index: path.join(ROOT, 'src3d/index.html') },
      output: {
        entryFileNames: 'assets/supervisor-[hash].js',
        chunkFileNames: 'assets/[name]-[hash].js',
        assetFileNames: 'assets/[name]-[hash][extname]',
      },
    },
  },
});

// Copy static bundle into Pages asset directory under /supervisor/
const targetDir = path.join(ROOT, 'pages/supervisor');
fs.rmSync(targetDir, { recursive: true, force: true });
fs.mkdirSync(path.join(targetDir, 'assets'), { recursive: true });
let html = fs.readFileSync(path.join(outDir, 'index.html'), 'utf8');
// Keep relative ./assets paths (base './') and ensure Chinese meta encoding is preserved
fs.writeFileSync(path.join(targetDir, 'index.html'), html, 'utf8');
for (const f of fs.readdirSync(path.join(outDir, 'assets'))) {
  fs.copyFileSync(path.join(outDir, 'assets', f), path.join(targetDir, 'assets', f));
}
console.log('Built pages/supervisor:', fs.readdirSync(targetDir), fs.readdirSync(path.join(targetDir, 'assets')));
