// Bootstrap initial GitHub main branch via Git Data API using `gh api` transport.
import fs from 'node:fs';
import path from 'node:path';
import { execFileSync } from 'node:child_process';

const ROOT = path.resolve(import.meta.dirname, '..');
const REPO = 'huq3344/marine-autonomy-rsi';
const BRANCH = 'main';

function gh(args, inputBuf) {
  return execFileSync('gh', args, {
    input: inputBuf,
    encoding: 'utf8',
    maxBuffer: 64 * 1024 * 1024,
    env: { ...process.env },
  });
}
function ghJson(method, endpoint, body) {
  const out = gh(['api', '-X', method, endpoint, '--input', '-'], body ? Buffer.from(JSON.stringify(body), 'utf8') : undefined);
  return out.trim() ? JSON.parse(out) : null;
}

function walk(dir, prefix = '') {
  const out = [];
  for (const name of fs.readdirSync(dir).sort()) {
    if (['.git', '.wrangler', 'node_modules', 'target', 'dist_test', 'dist-supervisor', 'artifacts', 'reports', '__pycache__', '.pytest_cache'].includes(name)) continue;
    const full = path.join(dir, name);
    const rel = prefix ? `${prefix}/${name}` : name;
    if (fs.statSync(full).isDirectory()) out.push(...walk(full, rel));
    else if (!name.endsWith('.log') && !name.endsWith('.pyc') && name !== '.dev.vars') out.push({ rel, full });
  }
  return out;
}

const files = walk(ROOT).filter((f) => !f.rel.startsWith('.workbuddy'));
console.log('files to commit:', files.length);

let refSha = null;
try {
  const r = ghJson('GET', `repos/${REPO}/git/ref/heads/${BRANCH}`);
  refSha = r?.object?.sha ?? null;
} catch { refSha = null; }

const treeItems = [];
for (const f of files) {
  const buf = fs.readFileSync(f.full);
  const isWasm = f.rel.endsWith('.wasm');
  if (isWasm) {
    const blob = ghJson('POST', `repos/${REPO}/git/blobs`, { content: buf.toString('base64'), encoding: 'base64' });
    treeItems.push({ path: f.rel, mode: '100644', type: 'blob', sha: blob.sha });
  } else {
    treeItems.push({ path: f.rel, mode: '100644', type: 'blob', content: buf.toString('utf8') });
  }
}

const treeBody = refSha
  ? { base_tree: ghJson('GET', `repos/${REPO}/git/commits/${refSha}`).tree.sha, tree: treeItems }
  : { tree: treeItems };
const tree = ghJson('POST', `repos/${REPO}/git/trees`, treeBody);
const commit = ghJson('POST', `repos/${REPO}/git/commits`, {
  message: process.argv[2] || 'feat: update marine-autonomy-rsi cloud lab',
  tree: tree.sha,
  parents: refSha ? [refSha] : [],
});
if (refSha) {
  ghJson('PATCH', `repos/${REPO}/git/refs/heads/${BRANCH}`, { sha: commit.sha, force: false });
} else {
  ghJson('POST', `repos/${REPO}/git/refs`, { ref: `refs/heads/${BRANCH}`, sha: commit.sha });
}
console.log('COMMIT OK:', commit.sha, 'html:', commit.html_url);
