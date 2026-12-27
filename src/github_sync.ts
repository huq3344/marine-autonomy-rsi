/**
 * GitHub atomic parameter & experience persistence via the Git Data API.
 * One commit updates all tracked files atomically (no partial tree states).
 */

export interface GithubSyncInput {
  token?: string;
  repo: string;      // e.g. "huq3344/marine-autonomy-rsi"
  branch: string;    // e.g. "main"
  message: string;
  files: Record<string, string>; // path -> utf8 content
}

export interface GithubSyncResult {
  ok: boolean;
  sha?: string;
  htmlUrl?: string;
  treeSha?: string;
  branch?: string;
  updatedPaths?: string[];
  error?: string;
  skipped?: boolean;
}

async function ghFetch(token: string, path: string, method = 'GET', body?: unknown): Promise<{ status: number; data: any }> {
  const resp = await fetch(`https://api.github.com/repos/${path}`, {
    method,
    headers: {
      Authorization: `Bearer ${token}`,
      Accept: 'application/vnd.github+json',
      'User-Agent': 'marine-autonomy-rsi-worker',
      'X-GitHub-Api-Version': '2022-11-28',
      'Content-Type': 'application/json',
    },
    body: body === undefined ? undefined : JSON.stringify(body),
  });
  let data: any = null;
  const text = await resp.text();
  try { data = text ? JSON.parse(text) : null; } catch { data = { raw: text.slice(0, 500) }; }
  return { status: resp.status, data };
}

export async function commitFilesToGithub(input: GithubSyncInput): Promise<GithubSyncResult> {
  const token = (input.token ?? '').trim();
  if (!token) return { ok: false, skipped: true, error: 'GITHUB_TOKEN secret not configured on Worker' };
  const { repo, branch, message, files } = input;
  const paths = Object.keys(files);
  if (!paths.length) return { ok: true, skipped: true, error: 'nothing to commit' };

  for (let attempt = 0; attempt < 3; attempt++) {
    // 1. Read branch ref (if repo has no commits / branch missing, create root commit + ref)
    let ref = await ghFetch(token, `${repo}/git/ref/heads/${branch}`);
    let parentSha: string | undefined;
    let baseTreeSha: string | undefined;

    if (ref.status === 404 || ref.status === 422 || ref.data?.object?.sha == null) {
      const treeResp = await ghFetch(token, `${repo}/git/trees`, 'POST', {
        tree: paths.map((p) => ({ path: p, mode: '100644', type: 'blob', content: files[p] })),
      });
      if (treeResp.status !== 200 && treeResp.status !== 201) {
        return { ok: false, error: `create tree failed: HTTP ${treeResp.status} ${JSON.stringify(treeResp.data).slice(0, 300)}` };
      }
      const commitResp = await ghFetch(token, `${repo}/git/commits`, 'POST', {
        message, tree: treeResp.data.sha, parents: [],
      });
      if (commitResp.status !== 201) {
        return { ok: false, error: `create root commit failed: HTTP ${commitResp.status} ${JSON.stringify(commitResp.data).slice(0, 300)}` };
      }
      const createRef = await ghFetch(token, `${repo}/git/refs`, 'POST', {
        ref: `refs/heads/${branch}`, sha: commitResp.data.sha,
      });
      if (createRef.status !== 201) {
        // Someone else may have created the branch concurrently -> retry normal update path
        if (attempt < 2) continue;
        return { ok: false, error: `create ref failed: HTTP ${createRef.status} ${JSON.stringify(createRef.data).slice(0, 300)}` };
      }
      return {
        ok: true, sha: commitResp.data.sha,
        htmlUrl: `https://github.com/${repo}/commit/${commitResp.data.sha}`,
        treeSha: treeResp.data.sha, branch, updatedPaths: paths,
      };
    }

    parentSha = ref.data.object.sha;
    const commitInfo = await ghFetch(token, `${repo}/git/commits/${parentSha}`);
    if (commitInfo.status !== 200) {
      return { ok: false, error: `get commit failed: HTTP ${commitInfo.status}` };
    }
    baseTreeSha = commitInfo.data.tree.sha;

    const treeResp = await ghFetch(token, `${repo}/git/trees`, 'POST', {
      base_tree: baseTreeSha,
      tree: paths.map((p) => ({ path: p, mode: '100644', type: 'blob', content: files[p] })),
    });
    if (treeResp.status !== 201 && treeResp.status !== 200) {
      return { ok: false, error: `create tree failed: HTTP ${treeResp.status} ${JSON.stringify(treeResp.data).slice(0, 300)}` };
    }
    // Avoid empty commits when nothing changed
    if (treeResp.data.sha === baseTreeSha) {
      return { ok: true, skipped: true, sha: parentSha, htmlUrl: `https://github.com/${repo}/commit/${parentSha}`, branch, updatedPaths: [] };
    }
    const commitResp = await ghFetch(token, `${repo}/git/commits`, 'POST', {
      message, tree: treeResp.data.sha, parents: [parentSha],
    });
    if (commitResp.status !== 201) {
      return { ok: false, error: `create commit failed: HTTP ${commitResp.status} ${JSON.stringify(commitResp.data).slice(0, 300)}` };
    }
    const updateRef = await ghFetch(token, `${repo}/git/refs/heads/${branch}`, 'PATCH', {
      sha: commitResp.data.sha, force: false,
    });
    if (updateRef.status === 200) {
      return {
        ok: true, sha: commitResp.data.sha,
        htmlUrl: `https://github.com/${repo}/commit/${commitResp.data.sha}`,
        treeSha: treeResp.data.sha, branch, updatedPaths: paths,
      };
    }
    if ((updateRef.status === 422 || updateRef.status === 409) && attempt < 2) {
      continue; // non-fast-forward race: retry on fresh ref
    }
    return { ok: false, error: `update ref failed: HTTP ${updateRef.status} ${JSON.stringify(updateRef.data).slice(0, 300)}` };
  }
  return { ok: false, error: 'GitHub sync exhausted retries' };
}
