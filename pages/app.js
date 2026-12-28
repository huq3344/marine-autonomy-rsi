(() => {
  const GENE_BOUNDS = {
    xte_lead_m: [55, 150], xte_max_corr_deg: [16, 36], rule_side_penalty: [15, 70],
    heading_kp: [1.1, 2.5], thrust_kp: [24, 50], nogo_guard_m: [18, 45],
    clearance_pref_m: [48, 105], wp_capture_m: [20, 36], wp_pass_margin_m: [6, 17],
    loiter_enter_m: [45, 120], loiter_min_spd_m: [8, 24], loiter_gain: [0.09, 0.32],
    final_direct_bearing_m: [0, 160],
    safe_radius_m: [90, 220], cpa_horizon_s: [40, 120], thrust_base_pct: [55, 96],
  };
  const GENE_CN = {
    xte_lead_m: 'XTE 前视修正距离', xte_max_corr_deg: 'XTE 最大航向修正角', rule_side_penalty: '规则转向侧偏好惩罚',
    heading_kp: '航向比例增益', thrust_kp: '推力比例增益', nogo_guard_m: '禁航区保护距离',
    clearance_pref_m: '偏好净距', wp_capture_m: '航点捕获半径', wp_pass_margin_m: '过航点裕度',
    loiter_enter_m: '末段减速进入距离', loiter_min_spd_m: '末段最小泊位速度', loiter_gain: '末段减速增益',
    final_direct_bearing_m: '末点直指方位半径',
    safe_radius_m: '安全保护半径', cpa_horizon_s: 'CPA预测时间窗', thrust_base_pct: '基础巡航推力',
  };
  const FAM_SHORT = {
    R1_track_env: 'R1 循迹环境', R2_colregs_single: 'R2 单船规则', R3_multi_ship: 'R3 多船会遇',
    R4_narrow_channel: 'R4 狭窄航道', R5_fishing_farm: 'R5 渔区养殖', R6_sensor_act_fault: 'R6 传感/执行故障',
    R7_adversarial_turn: 'R7 机动对抗', R8_fog_high_sea: 'R8 浓雾海况', R9_mmg_mismatch: 'R9 MMG 失配',
  };
  const FAULT_CN = {
    gnss_loss: 'GNSS丢失', gnss_drift: 'GNSS漂移', gnss_spoof: 'GNSS欺骗', ais_silence: 'AIS静默',
    ais_ghost: 'AIS幽灵船', ais_mmsi_jump: 'MMSI跳变', radar_fail: '雷达失效', rudder_jam: '舵机卡死',
    rudder_slow: '舵机迟滞', thrust_decay: '推力衰减', link_loss: '通信断链',
  };

  const PAGES_GATEWAY_ORIGIN = 'https://marine-autonomy-rsi.pages.dev';
  const sanitizeBase = (v) => {
    const s = String(v || '').trim().replace(/\/+$/, '');
    return (s.startsWith('https://') || s.startsWith('http://')) ? s : '';
  };
  let apiBase = sanitizeBase(
    new URLSearchParams(location.search).get('apiBase') ||
    localStorage.getItem('lab_api_base') ||
    (window.LAB_CONFIG && window.LAB_CONFIG.apiBase) ||
    ''
  );
  let activeBase = apiBase;
  const $ = (id) => document.getElementById(id);
  $('apiBaseInput').value = apiBase;

  let latestStatus = null;
  let lastPreviewData = null;
  const injectedSpecs = [];

  function esc(s) {
    return String(s ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
  }

  function candidateBases() {
    const isHttp = location.protocol === 'http:' || location.protocol === 'https:';
    const primary = apiBase || (isHttp ? '' : PAGES_GATEWAY_ORIGIN);
    const list = [primary];
    if (isHttp && !list.includes('')) list.push('');
    if (!list.includes(PAGES_GATEWAY_ORIGIN)) list.push(PAGES_GATEWAY_ORIGIN);
    return list;
  }

  async function tryFetchOnce(base, path, method, body, timeoutMs) {
    const ctrl = new AbortController();
    const timer = setTimeout(() => ctrl.abort(new Error('请求超时')), timeoutMs);
    try {
      const t0 = performance.now();
      const resp = await fetch((base || '') + path, {
        method,
        headers: body !== undefined ? { 'Content-Type': 'application/json' } : undefined,
        body: body !== undefined ? JSON.stringify(body) : undefined,
        signal: ctrl.signal,
        cache: 'no-store',
      });
      const text = await resp.text();
      let data;
      try { data = JSON.parse(text); } catch {
        const err = new Error(`非 JSON 响应 (HTTP ${resp.status})，可能走了无 Functions 的静态服务器`);
        err.retryable = true;
        throw err;
      }
      if (!resp.ok && !data.ok) {
        const err = new Error(data.error || `HTTP ${resp.status}`);
        err.retryable = resp.status >= 500 || resp.status === 429;
        throw err;
      }
      return { data, ms: Math.round(performance.now() - t0) };
    } catch (e) {
      if (e && e.retryable !== undefined) throw e;
      const err = new Error(e?.name === 'AbortError' || /abort/i.test(String(e?.message)) ? `请求超时（>${Math.round(timeoutMs / 1000)}s）` : `网络不可达 (${e?.message || e})`);
      err.retryable = true;
      throw err;
    } finally {
      clearTimeout(timer);
    }
  }

  async function api(path, method = 'GET', body) {
    const timeoutMs = (path.includes('/api/preview') || path.includes('/api/live3d/')) ? 120000 : 35000;
    const bases = candidateBases();
    const errs = [];
    for (let i = 0; i < bases.length; i++) {
      const base = bases[i];
      try {
        const out = await tryFetchOnce(base, path, method, body, timeoutMs);
        if (i > 0) {
          // Auto-heal: persist working gateway so a stale workers.dev override is never reused.
          apiBase = base;
          activeBase = base;
          try {
            if (apiBase) localStorage.setItem('lab_api_base', apiBase);
            else localStorage.removeItem('lab_api_base');
          } catch {}
          $('apiBaseInput').value = apiBase;
        } else {
          activeBase = base;
        }
        return out;
      } catch (e) {
        errs.push(`${base || '同源'}: ${e.message}`);
        if (!e.retryable) throw e;
      }
    }
    throw new Error(`${errs[0] || '网络不可达'}（已尝试同源与 Pages 网关回退；请检查代理或点击「恢复同源网关」）`);
  }

  function setConn(ok, msg) {
    const dot = $('connDot');
    dot.classList.remove('ok', 'err');
    dot.classList.add(ok ? 'ok' : 'err');
    $('connText').textContent = msg;
  }

  let statusInFlight = false;
  async function refreshStatus() {
    if (statusInFlight) return;
    statusInFlight = true;
    try {
      const { data, ms } = await api('/api/status');
      if (!data.ok) throw new Error(data.error || 'status error');
      latestStatus = data;
      const viaLabel = activeBase === '' ? '同源网关' : activeBase.replace(/^https?:\/\//, '');
      setConn(true, `云端在线（${viaLabel}）· ${ms} ms · ${data.running ? '持续迭代运行中' : '已暂停（点击「开始持续迭代」启动 7×24 自迭代）'}`);
      renderStatus(data);
    } catch (e) {
      setConn(false, `连接失败：${e.message}`);
    } finally {
      statusInFlight = false;
    }
  }

  function fmtTime(iso) {
    if (!iso) return '';
    try { return new Date(iso).toLocaleString('zh-CN', { hour12: false }); } catch { return iso; }
  }

  function renderStatus(s) {
    $('kpiGen').textContent = `第 ${s.generation} 代`;
    $('kpiPhase').textContent = `${s.running ? '运行中' : '已暂停'} · 已完成 ${s.gen_completed} 代 · ${s.phase_label}`;
    $('phaseBar').style.width = `${Math.round((s.phase_progress || 0) * 100)}%`;
    $('kpiEps').textContent = Number(s.total_episodes).toLocaleString('zh-CN');
    $('kpiSimH').textContent = `物理仿真 ${s.sim_hours} 小时 · 累计运行 ${s.active_wall_min} min`;
    $('kpiMut').textContent = Number(s.mut_scale).toFixed(4);
    $('kpiArch').textContent = `硬例档案 ${s.hard_archive_size} 例 · 精英池 ${s.elites_count}`;
    if (s.usv30_last && s.usv30_last.n && s.usv30_last.voyage_eligible != null) {
      const u = s.usv30_last;
      const vr = u.voyage_completion_rate != null ? `${(u.voyage_completion_rate * 100).toFixed(1)}%` : `${u.final_wp_reached}/30`;
      const drillOk = Math.max(0, (u.effective_mission ?? u.effective_voyage ?? 0) - (u.effective_voyage ?? 0));
      $('kpiUsv').textContent = `${vr} 有效航次`;
      $('kpiUsvSub').textContent = `safety ${u.safety_pass}/30 · 纯航次有效 ${u.effective_voyage}/${u.voyage_eligible} (门控≥95%) · 演练有效 ${drillOk}/3 · OBB碰撞 ${u.collisions_episodes}`;
    } else {
      $('kpiUsv').textContent = '待抽检';
      $('kpiUsvSub').textContent = '协议 v6 首轮 USV-30 硬门控尚未完成（不展示迁移前旧口径数值）';
    }
    $('kpiSlice').textContent = `${s.auto_slice_episodes} 局/片`;
    $('kpiInj').textContent = `${s.inject_queue_length ?? 0} 例待训`;
    $('kpiWall').textContent = `单次 alarm 墙钟预算上限 11 s 自动分片`;
    $('startBtn').disabled = !!s.running;
    $('pauseBtn').disabled = !s.running;

    if (!s.config && s.cfg) {}
    const cfg = s.config || {};
    $('cfgPop').value = cfg.pop ?? 4;
    $('cfgTrainN').value = cfg.trainN ?? 30;
    $('cfgValN').value = cfg.valN ?? 30;
    $('cfgSlice').value = cfg.sliceEpisodes ?? 6;

    const repo = s.github_repo || 'huq3344/marine-autonomy-rsi';
    $('ghRepoLink').href = `https://github.com/${repo}`;
    $('ghRepoLink').textContent = repo;
    $('expMdLink').href = `https://github.com/${repo}/blob/${s.github_branch || 'main'}/rsi/EXPERIENCE.md`;
    if (s.last_github && s.last_github.sha) {
      const short = String(s.last_github.sha).slice(0, 8);
      $('ghCommitSpan').innerHTML = s.last_github.htmlUrl
        ? ` · 最近提交 <a href="${esc(s.last_github.htmlUrl)}" target="_blank" rel="noopener">${esc(short)}</a>（${esc(fmtTime(s.last_github.at))}）`
        : ` · 最近提交 ${esc(short)}`;
    } else if (s.last_github && s.last_github.error) {
      $('ghCommitSpan').textContent = ` · GitHub 状态：${s.last_github.error}`;
    }

    if ($('policyBox')) {
      const ps = s.policy_summary || {};
      const cw = (ps.cost_scale || []).map((x) => Number(x).toFixed(3)).join(' / ');
      const lastGate = s.last_blind_gate;
      const gateTxt = lastGate && Array.isArray(lastGate.candidates) && lastGate.candidates.length
        ? `上代盲测门控：${lastGate.candidates.map((c) => `${c.label}:${(c.blind_pass ?? c.pre_pass) ? '盲测预筛过' : '盲测淘汰'}${c.usv_gate && c.usv_gate.checked ? (c.usv_gate.pass ? '/USV-30过' : '/USV-30拒') : ''}`).join('，')}`
        : (s.champ_blind_valScore != null ? `现任盲测 valScore ${s.champ_blind_valScore}` : '');
      const perc = s.perception_summary;
      const percTxt = perc
        ? `<br/><b style="color:#34d399">协议 v6 感知融合链</b>：${esc(perc.mode || 'raw_plots → Rust TrackManager')}（漏报/虚警/延迟/遮挡） · 门控 ${perc.gate_m ?? 70}m · ARPA确认 ${perc.confirm_hits ?? 3} 点迹/限龄滑行 ${((Number(perc.non_ais_coast_ms ?? 6500)) / 1000).toFixed(1)}s · GNSS 新息完整性保护 · 最大航迹龄期 ${(Number(perc.max_age_ms || 20000) / 1000).toFixed(0)}s · 扫描周期 ${perc.scan_period_s ?? 2.1}s / 延迟 ${perc.pipeline_delay_s ?? 0.35}s`
        : '';
      const bridgeTxt = `<br/><b style="color:#a78bfa">度量真值与配对</b>：协议 v${s.protocol_version ?? 6} · 50Hz OBB 船体净距/重叠 + 分级船体 CPA · bridge_build_id <code>${esc(String(s.bridge_build_id || '').slice(0, 44))}</code>`;
      $('policyBox').innerHTML = `<b style="color:#67e8f9">学习策略 + SimplexShield 安全盾 + 桥内 L0 船体守护（硬保护强制开启）</b> · 模式：<b>${esc(ps.mode_name || String(ps.mode ?? '-'))}</b> · 代价权重乘子 [clear/track/prog/smooth] = <code>${cw}</code> · 安全盾最小 CPA <code>${ps.shield_min_cpa_m ?? '-'}</code> m · 保持驻留 <code>${ps.shield_hold_ms ?? '-'}</code> ms · 重规划间隔 <code>${ps.replan_every ?? '-'}</code> 拍 · 子空间 z(${ps.es_z_dim ?? 24}) 范数 <code>${ps.es_z_l2 ?? '-'}</code> · 直接系数 cw(${ps.direct_cw_dim ?? 12}) 范数 <code>${ps.cw_l2 ?? '-'}</code> · 搜索维度共 <b>${ps.total_evolved_params ?? 60}</b> 维${percTxt}${bridgeTxt}${gateTxt ? '<br/>' + esc(gateTxt) : ''}`;
    }
    renderGenes(s.champion, s.baseline);
    renderCurves(s.history || []);
    renderFamilies(s);
    renderLessons(s.lessons || []);
  }

  function renderGenes(champ, base) {
    const tbody = $('geneTable').querySelector('tbody');
    tbody.innerHTML = Object.keys(GENE_BOUNDS).map((k) => {
      const v = Number(champ[k]), b = Number(base[k]);
      const [lo, hi] = GENE_BOUNDS[k];
      const pct = Math.max(0, Math.min(100, ((v - lo) / (hi - lo)) * 100));
      const dv = Math.round((v - b) * 1000) / 1000;
      const dCls = dv > 0 ? 'diff-pos' : dv < 0 ? 'diff-neg' : 'muted';
      return `<tr>
        <td class="mono">${esc(k)}</td>
        <td>${esc(GENE_CN[k] || '')}</td>
        <td class="mono" style="font-weight:700;color:#38bdf8">${v}</td>
        <td class="mono muted">${b}</td>
        <td class="mono ${dCls}">${dv > 0 ? '+' : ''}${dv}</td>
        <td><span class="range-track"><span class="range-pin" style="left:${pct.toFixed(1)}%"></span></span> <span class="muted mono" style="font-size:10px">${lo}–${hi}</span></td>
      </tr>`;
    }).join('');
  }

  function renderCurves(history) {
    const c = $('curveCanvas');
    const ctx = c.getContext('2d');
    ctx.clearRect(0, 0, c.width, c.height);
    ctx.fillStyle = '#071426'; ctx.fillRect(0, 0, c.width, c.height);
    const padL = 58, padR = 24, padT = 26, padB = 38;
    const w = c.width - padL - padR, h = c.height - padT - padB;
    ctx.strokeStyle = 'rgba(30,53,82,.7)'; ctx.fillStyle = '#7f94b0'; ctx.font = '12px sans-serif';
    for (let g = 0; g <= 5; g++) {
      const y = padT + (h * g) / 5;
      ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(c.width - padR, y); ctx.stroke();
      ctx.fillText(String(Math.round(205 - (205 * g) / 5)), 10, y + 4);
    }
    if (!history || history.length === 0) {
      ctx.fillStyle = '#7f94b0'; ctx.font = '15px sans-serif';
      ctx.fillText('完成第 1 代后自动生成曲线（每代约数分钟，取决于批次大小）…', padL + 20, padT + h / 2);
      return;
    }
    const maxScore = Math.max(205, ...history.map((r) => r.validation?.[0]?.summary?.valScore || 0)) * 1.04;
    const xAt = (i) => history.length === 1 ? padL + w / 2 : padL + (w * i) / (history.length - 1);
    const yScore = (v) => padT + h - (Math.min(maxScore, v) / maxScore) * h;
    const y30 = (v) => padT + h - (v / 30) * h;
    const plot = (get, yFn, color, width) => {
      ctx.strokeStyle = color; ctx.lineWidth = width; ctx.beginPath();
      history.forEach((r, i) => { const y = get(r); if (y == null || Number.isNaN(y)) return; const x = xAt(i); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
      ctx.stroke();
    };
    plot((r) => r.validation?.[0]?.summary?.valScore, yScore, '#38bdf8', 2.4);
    plot((r) => r.usv30_champion?.strict_all, y30, '#34d399', 2);
    plot((r) => r.usv30_champion?.final_wp_reached, y30, '#facc15', 2);
    plot((r) => r.usv30_champion?.safety_pass, y30, '#a78bfa', 2);
    // Visible markers even when only 1 generation has completed
    const drawDots = (get, yFn, color) => {
      history.forEach((r, i) => {
        const yv = get(r);
        if (yv == null || Number.isNaN(yv)) return;
        ctx.beginPath(); ctx.arc(xAt(i), yFn(yv), 3.2, 0, Math.PI * 2); ctx.fillStyle = color; ctx.fill();
      });
    };
    drawDots((r) => r.validation?.[0]?.summary?.valScore, yScore, '#38bdf8');
    drawDots((r) => r.usv30_champion?.strict_all, y30, '#34d399');
    drawDots((r) => r.usv30_champion?.final_wp_reached, y30, '#facc15');
    drawDots((r) => r.usv30_champion?.safety_pass, y30, '#a78bfa');
    ctx.lineWidth = 1;
    ctx.fillStyle = '#7f94b0';
    ctx.fillText(`第 ${history[0].gen} 代`, padL, c.height - 12);
    ctx.fillText(`第 ${history[history.length - 1].gen} 代`, c.width - padR - 70, c.height - 12);
  }

  function renderFamilies(s) {
    const fams = s.last_gen_record?.champion_val_families;
    const weights = s.fam_weights || [];
    const keys = Object.keys(FAM_SHORT);
    $('famGenLabel').textContent = s.last_gen_record ? `第 ${s.last_gen_record.gen} 代验证集` : '课程权重';
    const html = keys.map((k, i) => {
      const f = fams?.[k];
      const pct = f && f.n ? Math.round((f.strict_goal / f.n) * 100) : null;
      const w = weights[i] ?? 1;
      const barPct = pct != null ? pct : Math.min(100, (w / 4) * 100);
      return `<div class="fam-row">
        <span>${esc(FAM_SHORT[k])}</span>
        <div class="fam-bar-bg"><div class="fam-bar-fg" style="width:${barPct}%"></div></div>
        <span class="mono muted">${pct != null ? `sg ${pct}% (${f.strict_goal}/${f.n})` : `权重 ${w.toFixed(2)}`} · w=${w.toFixed(2)}</span>
      </div>`;
    }).join('');
    $('famBars').innerHTML = html;
    $('famBars').classList.remove('muted');
  }

  function renderLessons(lessons) {
    if (!lessons.length) { $('lessonsFeed').innerHTML = '<span class="muted">暂无经验记录 — 点击「开始持续迭代」后自动产出。</span>'; return; }
    $('lessonsFeed').innerHTML = lessons.map((l) => `
      <div class="lesson ${esc(l.kind)}">
        <div class="lesson-head"><span>${esc(l.title)}</span><span class="muted mono" style="font-size:11px;white-space:nowrap">${esc(fmtTime(l.ts))}</span></div>
        <div class="lesson-text">${esc(l.text)}</div>
        ${l.geneDiffs && l.geneDiffs.length ? `<div class="lesson-tags">${l.geneDiffs.slice(0, 4).map((d) => `<span class="chip">${esc(d.key)} ${d.from}→${d.to}</span>`).join('')}</div>` : ''}
      </div>`).join('');
  }

  // ---------------- 2D Sea Map ----------------
  function drawSeaMap(data) {
    const c = $('seaCanvas');
    const ctx = c.getContext('2d');
    ctx.clearRect(0, 0, c.width, c.height);
    ctx.fillStyle = '#071426'; ctx.fillRect(0, 0, c.width, c.height);
    const sc = data.scenario;
    const trails = [];
    if (data.baseline?.trail) trails.push(data.baseline.trail);
    if (data.champion?.trail) trails.push(data.champion.trail);

    let minN = Infinity, maxN = -Infinity, minE = Infinity, maxE = -Infinity;
    const addPt = (n, e) => { if (n < minN) minN = n; if (n > maxN) maxN = n; if (e < minE) minE = e; if (e > maxE) maxE = e; };
    sc.waypoints.forEach((w) => addPt(w.north_m, w.east_m));
    (sc.no_go_zones || []).forEach((p) => p.vertices.forEach((v) => addPt(v.north_m, v.east_m)));
    (sc.targets || []).forEach((t) => addPt(t.north_m, t.east_m));
    trails.forEach((tr) => tr.forEach(([n, e]) => addPt(n, e)));
    addPt(sc.ownship_init.north_m, sc.ownship_init.east_m);

    const pad = 60;
    const spanN = Math.max(200, maxN - minN), spanE = Math.max(200, maxE - minE);
    const scale = Math.min((c.width - pad * 2) / spanE, (c.height - pad * 2) / spanN);
    const usedW = spanE * scale, usedH = spanN * scale;
    const ox = (c.width - usedW) / 2 - minE * scale;
    const oy = (c.height + usedH) / 2 + minN * scale; // north up (screen y inverted)
    const X = (n, e) => ox + e * scale;
    const Y = (n) => oy - n * scale;

    // Grid
    ctx.strokeStyle = 'rgba(30,53,82,.45)'; ctx.lineWidth = 1; ctx.font = '11px sans-serif'; ctx.fillStyle = '#5d7695';
    const step = niceStep(spanN / 6);
    const gridStart = Math.floor(minN / step) * step;
    for (let n = gridStart; n <= maxN + step; n += step) {
      if (Y(n) < 0 || Y(n) > c.height) continue;
      ctx.beginPath(); ctx.moveTo(0, Y(n)); ctx.lineTo(c.width, Y(n)); ctx.stroke();
      ctx.fillText(`${Math.round(n)}m`, 6, Y(n) - 3);
    }

    // No-go polygons
    for (const poly of sc.no_go_zones || []) {
      ctx.beginPath();
      poly.vertices.forEach((v, i) => { const x = X(v.north_m, v.east_m); const y = Y(v.north_m); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
      ctx.closePath();
      ctx.fillStyle = 'rgba(239,68,68,0.20)'; ctx.fill();
      ctx.strokeStyle = '#ef4444'; ctx.lineWidth = 2; ctx.stroke();
    }

    // Reference route
    ctx.setLineDash([8, 6]); ctx.strokeStyle = 'rgba(226,232,240,.8)'; ctx.lineWidth = 2; ctx.beginPath();
    sc.waypoints.forEach((w, i) => { const x = X(w.north_m, w.east_m), y = Y(w.north_m); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
    ctx.stroke(); ctx.setLineDash([]);

    // Waypoints & last 60m circle
    sc.waypoints.forEach((w, i) => {
      const x = X(w.north_m, w.east_m), y = Y(w.north_m);
      ctx.beginPath(); ctx.arc(x, y, 9, 0, Math.PI * 2); ctx.fillStyle = i === sc.waypoints.length - 1 ? '#facc15' : '#e2e8f0'; ctx.fill();
      ctx.fillStyle = '#06101d'; ctx.font = 'bold 11px sans-serif'; ctx.textAlign = 'center'; ctx.fillText(String(i + 1), x, y + 4); ctx.textAlign = 'left';
    });
    const lastWp = sc.waypoints[sc.waypoints.length - 1];
    ctx.beginPath(); ctx.arc(X(lastWp.north_m, lastWp.east_m), Y(lastWp.north_m), Math.max(2, 60 * scale), 0, Math.PI * 2);
    ctx.strokeStyle = 'rgba(250,204,21,.65)'; ctx.setLineDash([4, 4]); ctx.lineWidth = 1.5; ctx.stroke(); ctx.setLineDash([]);

    // Targets trails
    const tt = data.champion?.targets_trail || [];
    tt.forEach((tr, ti) => {
      if (!tr || tr.length < 1) return;
      ctx.strokeStyle = 'rgba(167,139,250,.65)'; ctx.lineWidth = 1.6; ctx.beginPath();
      tr.forEach(([n, e], i) => { const x = X(n, e), y = Y(n); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
      ctx.stroke();
      const last = tr[tr.length - 1];
      drawShip(ctx, X(last[0], last[1]), Y(last[0]), '#a78bfa', 6);
    });

    // Trails
    const drawTrail = (tr, color, dash) => {
      if (!tr || tr.length < 2) return;
      ctx.setLineDash(dash || []); ctx.strokeStyle = color; ctx.lineWidth = 2.6; ctx.beginPath();
      tr.forEach(([n, e], i) => { const x = X(n, e), y = Y(n); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
      ctx.stroke(); ctx.setLineDash([]);
      const last = tr[tr.length - 1];
      ctx.beginPath(); ctx.arc(X(last[0], last[1]), Y(last[0]), 5, 0, Math.PI * 2); ctx.fillStyle = color; ctx.fill();
    };
    drawTrail(data.baseline?.trail, '#fb923c', [6, 4]);
    drawTrail(data.champion?.trail, '#38bdf8', []);

    // Start marker
    drawShip(ctx, X(sc.ownship_init.north_m, sc.ownship_init.east_m), Y(sc.ownship_init.north_m), '#34d399', 8);

    ctx.fillStyle = '#93a7c3'; ctx.font = '12px sans-serif';
    ctx.fillText(`比例 ≈ ${scale.toFixed(2)} px/m ｜ 航向向上为北 (N) ｜ 时长 ${sc.duration_s}s · 目标航速 ${sc.target_speed_ms} m/s`, 14, c.height - 12);
    $('mapScenarioBadge').textContent = `${sc.family} · ${sc.model} · ${sc.duration_s}s`;
  }

  function drawShip(ctx, x, y, color, r) {
    ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2); ctx.fillStyle = color; ctx.fill();
    ctx.strokeStyle = '#071426'; ctx.lineWidth = 1.5; ctx.stroke();
  }

  function niceStep(raw) {
    const pow = Math.pow(10, Math.floor(Math.log10(Math.max(1, raw))));
    const f = raw / pow;
    if (f < 1.5) return pow; if (f < 3) return 2 * pow; if (f < 7) return 5 * pow; return 10 * pow;
  }

  function renderPreviewMetrics(d) {
    const b = d.baseline, c = d.champion;
    const mark = (v) => `<span class="${v ? 'pass-y' : 'pass-n'}">${v ? '✓ 通过' : '✗ 未过'}</span>`;
    const rows = [
      ['安全总判 safety_pass', b && mark(b.safety_pass), mark(c.safety_pass)],
      ['严格全判 strict_all（含 XTE）', b && mark(b.strict_all), mark(c.strict_all)],
      ['末航点到达（终局 <60m）', b && `${mark(b.final_wp_reached)}（距末点 ${b.final_wp_dist_m}m）`, `${mark(c.final_wp_reached)}（距末点 ${c.final_wp_dist_m}m）`],
      ['最小会遇距离 min_range', b ? `${b.min_range_m} m` : '-', `${c.min_range_m} m`],
      ['最大偏航 XTE / 预算', b ? `${b.max_xte_m} / ${d.scenario.pass_criteria.max_xte_m} m` : '-', `${c.max_xte_m} / ${d.scenario.pass_criteria.max_xte_m} m`],
      ['碰撞 / 越界样本（上游旧口径）', b ? `${b.collisions} / ${b.fence_breaches}` : '-', `${c.collisions} / ${c.fence_breaches}`],
      ['OBB 船体碰撞步数 / 船体越界步数 (50Hz)', b ? `${b.hull_contact_steps ?? '-'} / ${b.fence_breach_steps ?? '-'}` : '-', `${c.hull_contact_steps ?? '-'} / ${c.fence_breach_steps ?? '-'}`],
      ['最小船体净距 min_hull_gap_m', b ? `${b.min_hull_gap_m ?? '-'} m` : '-', `${c.min_hull_gap_m ?? '-'} m`],
      ['纯航次有效完成 effective_voyage', b ? mark(b.effective_voyage) : '-', mark(c.effective_voyage)],
      ['期望规则引用', b ? `${mark(b.rule_cited)} ${esc((b.triggered_rules || []).join(', '))}` : '-', `${mark(c.rule_cited)} ${esc((c.triggered_rules || []).join(', '))}`],
      ['塑形奖励 reward / 云端耗时', b ? `${b.reward} / ${b.wall_ms}ms` : '-', `${c.reward} / ${c.wall_ms}ms`],
    ];
    $('previewMetrics').innerHTML = `<div style="margin-bottom:4px;color:#e6f0ff"><strong>${esc(d.scenario.name || d.scenario.id)}</strong> ｜ 故障计划：${(d.scenario.scheduled_faults || []).map((f) => esc(FAULT_CN[f.type] || f.type)).join('、') || '无'} ｜ 航线：${d.scenario.waypoints.length} 航点 ｜ 禁航区：${(d.scenario.no_go_zones || []).length} ｜ 桥版本 ${esc(d.bridge_build_id || '')} · 感知 ${esc(d.perception_mode || '')}</div>
      <table class="metrics-table"><thead><tr><th>评测指标（v6 OBB 口径）</th><th>默认基因基线</th><th>当前云端冠军</th></tr></thead><tbody>${
        rows.map((r) => `<tr><td>${r[0]}</td><td class="mono">${r[1] ?? '-'}</td><td class="mono">${r[2]}</td></tr>`).join('')
      }</tbody></table>`;
  }

  // ---------------- Events ----------------
  $('injIntensity').addEventListener('input', (e) => { $('injIntLabel').textContent = Number(e.target.value).toFixed(2); });
  $('saveApiBtn').addEventListener('click', async () => {
    const raw = $('apiBaseInput').value.trim();
    apiBase = sanitizeBase(raw);
    try {
      if (apiBase) localStorage.setItem('lab_api_base', apiBase);
      else localStorage.removeItem('lab_api_base');
    } catch {}
    $('apiBaseInput').value = apiBase;
    await refreshStatus();
  });

  $('startBtn').addEventListener('click', async () => {
    try { await api('/api/start', 'POST', {}); await refreshStatus(); } catch (e) { alert('启动失败：' + e.message); }
  });
  $('pauseBtn').addEventListener('click', async () => {
    try { await api('/api/pause', 'POST', {}); await refreshStatus(); } catch (e) { alert('暂停失败：' + e.message); }
  });
  $('syncBtn').addEventListener('click', async () => {
    const btn = $('syncBtn'); btn.disabled = true; btn.textContent = '⇅ 正在提交 GitHub…';
    try {
      const { data } = await api('/api/sync', 'POST', {});
      if (data.github && data.github.ok) {
        alert(data.github.skipped ? '参数与经验无变化，GitHub 已是最新。' : `已成功原子提交到 GitHub！Commit: ${String(data.github.sha).slice(0, 8)}`);
      } else {
        alert('GitHub 同步未完成：' + (data.github?.error || data.error || '请检查 Worker GITHUB_TOKEN Secret'));
      }
      await refreshStatus();
    } catch (e) { alert('同步异常：' + e.message); }
    finally { btn.disabled = false; btn.textContent = '⇅ 立即同步 GitHub'; }
  });

  $('saveCfgBtn').addEventListener('click', async () => {
    try {
      await api('/api/config', 'POST', {
        pop: Number($('cfgPop').value), trainN: Number($('cfgTrainN').value),
        valN: Number($('cfgValN').value), sliceEpisodes: Number($('cfgSlice').value),
      });
      await refreshStatus();
      $('injectMsg').textContent = '批次配置已保存到 Durable Object（从下一阶段/下代起按新参数执行）。';
    } catch (e) { alert('保存配置失败：' + e.message); }
  });
  $('resetSeedBtn').addEventListener('click', async () => {
    if (!confirm('确认在暂停状态下将冠军参数重置为本地 7 代 RSI 种子参数？')) return;
    try { await api('/api/reset-champion', 'POST', {}); await refreshStatus(); }
    catch (e) { alert(e.message); }
  });
  $('resetV6Btn').addEventListener('click', async () => {
    if (!confirm('确认将冠军参数重置为 v6 默认基线？')) return;
    try { await api('/api/reset-champion', 'POST', { useV6Default: true }); await refreshStatus(); }
    catch (e) { alert(e.message); }
  });

  $('injectBtn').addEventListener('click', async () => {
    const btn = $('injectBtn'); btn.disabled = true;
    try {
      const { data } = await api('/api/inject', 'POST', {
        family: $('injFamily').value, mode: $('injMode').value, fault: $('injFault').value,
        intensity: Number($('injIntensity').value), count: Number($('injCount').value),
      });
      if (!data.ok) throw new Error(data.error || 'inject failed');
      (data.created || []).forEach((s) => injectedSpecs.unshift(s));
      while (injectedSpecs.length > 12) injectedSpecs.pop();
      renderInjectedList(data.queue_length);
      $('injectMsg').textContent = `已注入 ${data.created.length} 个新场景到训练队列（当前队列 ${data.queue_length} 例），点击列表中的「试跑」可立即对比轨迹。`;
      await refreshStatus();
    } catch (e) { alert('注入失败：' + e.message); }
    finally { btn.disabled = false; }
  });

  function renderInjectedList(queueLen) {
    $('kpiInj').textContent = `${queueLen ?? injectedSpecs.length} 例待训`;
    $('kpiInjSub').textContent = `本次会话生成 ${injectedSpecs.length} 例预览记录`;
    $('injectedList').innerHTML = injectedSpecs.map((s, i) => `
      <div class="inj-item">
        <div>
          <div class="mono">${esc(s.id)}</div>
          <div class="meta">${esc(FAM_SHORT[s.family] || s.family)} · ${s.model} · 目标 ${s.targets_count} · 禁航 ${s.no_go_count} · 故障: ${(s.faults || []).map((f) => FAULT_CN[f] || f).join(',') || '无'}</div>
        </div>
        <div class="btn-row" style="margin-top:0">
          <button class="btn btn-ghost btn-sm" data-try="${i}">试跑</button>
          <button class="btn btn-live btn-sm" data-live="${i}">3D 直播</button>
        </div>
      </div>`).join('');
    $('injectedList').querySelectorAll('button[data-try]').forEach((b) => {
      b.addEventListener('click', () => runPreview(injectedSpecs[Number(b.dataset.try)]));
    });
    $('injectedList').querySelectorAll('button[data-live]').forEach((b) => {
      b.addEventListener('click', () => pushToLive3D(injectedSpecs[Number(b.dataset.live)]));
    });
  }

  async function pushToLive3D(scenario) {
    if (!scenario || !Array.isArray(scenario.waypoints)) { alert('该场景缺少航点信息，无法投屏'); return; }
    try {
      const { data } = await api('/api/live3d/load-spec', 'POST', { scenario });
      if (!data.ok) throw new Error(data.error || 'load-spec failed');
      window.open('./supervisor/', '_blank');
    } catch (e) {
      alert('推送到 3D 直播失败：' + e.message);
    }
  }

  $('live3dBtn').addEventListener('click', async () => {
    const btn = $('live3dBtn'); btn.disabled = true;
    try {
      const { data } = await api('/api/live3d/load-spec', 'POST', {
        random: true, family: $('injFamily').value, fault: $('injFault').value, intensity: Number($('injIntensity').value),
      });
      if (!data.ok) throw new Error(data.error || 'load-spec failed');
      window.open('./supervisor/', '_blank');
    } catch (e) { alert('启动 3D 直播失败：' + e.message); }
    finally { btn.disabled = false; }
  });

  async function runPreview(scenario) {
    const btn = $('previewBtn'); btn.disabled = true; btn.textContent = '⚡ 云端 RK4 × Rust WASM 评测中…';
    $('mapScenarioBadge').textContent = '正在云端执行 50Hz 物理 + 10Hz 决策…';
    try {
      const payload = scenario ? { scenario, compare: true } : {
        family: $('injFamily').value === 'random' ? undefined : $('injFamily').value,
        mode: $('injMode').value, fault: $('injFault').value,
        intensity: Number($('injIntensity').value), compare: true,
      };
      const { data } = await api('/api/preview', 'POST', payload);
      if (!data.ok) throw new Error(data.error || 'preview failed');
      lastPreviewData = data;
      drawSeaMap(data);
      renderPreviewMetrics(data);
    } catch (e) {
      $('mapScenarioBadge').textContent = '试跑失败';
      $('previewMetrics').textContent = '试跑失败：' + e.message;
    } finally {
      btn.disabled = false; btn.textContent = '⚡ 立即云端试跑并对比轨迹';
    }
  }
  $('previewBtn').addEventListener('click', () => runPreview(null));

  // Initial draw placeholder & non-overlapping self-scheduling status poll
  drawSeaMap({
    scenario: { family: '示例占位', model: 'nomoto', duration_s: 110, target_speed_ms: 4.5, waypoints: [{ north_m: 0, east_m: 0 }, { north_m: 450, east_m: 300 }, { north_m: 900, east_m: 80 }], no_go_zones: [{ vertices: [{ north_m: 250, east_m: 80 }, { north_m: 360, east_m: 90 }, { north_m: 360, east_m: 190 }, { north_m: 250, east_m: 180 }] }], ownship_init: { north_m: 0, east_m: 0 }, targets: [], pass_criteria: { max_xte_m: 60 }, scheduled_faults: [] },
    champion: { trail: [[0, 0], [220, 130], [460, 250], [700, 150], [900, 80]] },
    baseline: { trail: [[0, 0], [250, 180], [500, 310], [720, 200], [915, 75]] },
  });
  async function statusLoop() {
    await refreshStatus();
    setTimeout(statusLoop, 3000);
  }
  statusLoop();
})();
