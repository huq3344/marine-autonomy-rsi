import { GENE_BOUNDS, GENE_KEYS, type Gene } from './genes.ts';
import type { RunSummary } from './evaluator.ts';

export interface Lesson {
  id: string;
  gen: number;
  ts: string;
  kind: 'promotion' | 'retain' | 'inject' | 'system';
  title: string;
  text: string;
  tag: string;
  metrics?: {
    beforeValScore?: number;
    afterValScore?: number;
    usv30Safety?: number;
    usv30Strict?: number;
    usv30Goal?: number;
  };
  geneDiffs?: Array<{ key: string; from: number; to: number; delta: number }>;
}

const GENE_CN: Record<string, string> = {
  xte_lead_m: 'XTE前视修正距离',
  xte_max_corr_deg: 'XTE最大航向修正角',
  rule_side_penalty: '规则转向侧偏好惩罚',
  heading_kp: '航向比例增益',
  thrust_kp: '推力比例增益',
  nogo_guard_m: '禁航区保护距离',
  clearance_pref_m: '偏好净距',
  wp_capture_m: '航点捕获半径',
  wp_pass_margin_m: '过航点裕度',
  loiter_enter_m: '末段减速进入距离',
  loiter_min_spd_m: '末段最小泊位速度',
  loiter_gain: '末段减速增益',
  final_direct_bearing_m: '末点直指方位半径',
  safe_radius_m: '安全保护半径',
  cpa_horizon_s: 'CPA预测时间窗',
  thrust_base_pct: '基础巡航推力百分比',
};

export function buildGenerationLesson(args: {
  gen: number;
  promoted: boolean;
  winnerLabel: string;
  oldChampion: Gene;
  newChampion: Gene;
  valResults: Array<{ label: string; s: RunSummary }>;
  bestChallengerTrain: RunSummary | null;
  usv30: RunSummary;
  mutBefore: number;
  mutAfter: number;
  consecutiveReject: number;
  hardArchiveSize: number;
  injectedUsed: number;
  tag: string;
}): Lesson {
  const vChamp = args.valResults[0]?.s;
  const challengerVals = args.valResults.slice(1);
  const bestCh = challengerVals.slice().sort((a, b) => b.s.valScore - a.s.valScore)[0]?.s;
  const diffs: Lesson['geneDiffs'] = [];
  for (const k of GENE_KEYS) {
    const from = Number(args.oldChampion[k]), to = Number(args.newChampion[k]);
    if (Math.abs(to - from) >= 0.001) {
      diffs.push({ key: k, from, to, delta: Math.round((to - from) * 1000) / 1000 });
    }
  }
  diffs.sort((a, b) => {
    const sa = GENE_BOUNDS[a.key][1] - GENE_BOUNDS[a.key][0];
    const sb = GENE_BOUNDS[b.key][1] - GENE_BOUNDS[b.key][0];
    return Math.abs(b.delta) / sb - Math.abs(a.delta) / sa;
  });
  const topDiffs = diffs.slice(0, 4).map((d) => `${GENE_CN[d.key] ?? d.key}(${d.key}) ${d.from}→${d.to}（${d.delta >= 0 ? '+' : ''}${d.delta}）`).join('；');

  let text = '';
  let title = '';
  if (args.promoted) {
    title = `第 ${args.gen} 代晋升：验证集 valScore ${vChamp?.valScore ?? '-'} → ${args.valResults.find((v) => v.label === args.winnerLabel)?.s.valScore ?? '-'}`;
    const winS = args.valResults.find((v) => v.label === args.winnerLabel)?.s;
    const famNotes: string[] = [];
    if (vChamp && winS) {
      for (const fk of Object.keys(winS.families)) {
        const a = vChamp.families[fk], b = winS.families[fk];
        if (!a || !b || !a.n) continue;
        const ds = Math.round((b.strict_goal / b.n - a.strict_goal / a.n) * 100);
        if (Math.abs(ds) >= 15) famNotes.push(`${fk} 严格达标+到港率 ${ds >= 0 ? '+' : ''}${ds}%`);
      }
    }
    text = `在共同随机数训练锦标赛与固定密封盲测集配对统计裁决（bootstrap 95% CI 下界>0 或净增到港≥3）及 USV-30 安全/strict/末航点硬门槛核验后，挑战者 ${args.winnerLabel} 胜出：盲测安全通过率 ${vChamp?.safety_pass}/${vChamp?.n}→${winS?.safety_pass}/${winS?.n}，strict_all ${vChamp?.strict_all}→${winS?.strict_all}，末航点到达 ${vChamp?.final_wp_reached}→${winS?.final_wp_reached}。` +
      `主要基因调整：${topDiffs || '微调'}。` +
      (famNotes.length ? ` 改善最显著的场景族：${famNotes.slice(0, 3).join('、')}。` : '') +
      ` 搜索策略：将扰动尺度 mutScale 由 ${args.mutBefore.toFixed(3)} 收缩至 ${args.mutAfter.toFixed(3)} 以在新冠军邻域精细开发。` +
      (args.usv30 ? ` USV-30 硬门槛核验后成绩：safety ${args.usv30.safety_pass}/30，strict ${args.usv30.strict_all}/30，纯航次有效完成 ${args.usv30.effective_voyage ?? '-'}/${args.usv30.voyage_eligible ?? 27}（完成率 ${((args.usv30.voyage_completion_rate ?? 0) * 100).toFixed(1)}%，要求≥95%），船体碰撞局 ${args.usv30.collisions_episodes}。` : '') +
      (args.injectedUsed > 0 ? ` 本代训练批次含 ${args.injectedUsed} 个手动 AI 注入场景。` : '');
  } else {
    title = `第 ${args.gen} 代保留原冠军：未通过固定盲测统计显著门控、USV-30 有效航次硬门槛或滚动 OOD 核验（连续保留 ${args.consecutiveReject} 次）`;
    text = `固定密封盲测集上原冠军基准 valScore 为 ${args.valResults[0]?.s.valScore ?? '-'}，锦标赛最强挑战者训练分 bestChallengerTrain 为 ${args.bestChallengerTrain?.valScore ?? '-'}（valScore）。协议 v6 要求：50 Hz OBB 船体碰撞/越界与分级船体 CPA 口径下盲测配对收益满足 bootstrap 95% CI 下界>0（或净增到港≥3 且场景族安全零退化）且反停船覆盖层不退化，USV-30 纯航次有效航次完成率 ≥95% 且各项不劣于现任，并在每代新抽样种子+新噪声偏移的滚动 OOD 验证中通过非劣性核验，方可晋升。` +
      (bestCh ? ` 本轮最强挑战者验证集表现为 safety ${bestCh.safety_pass}/${bestCh.n}、strict ${bestCh.strict_all}、strict_goal ${bestCh.strict_goal}、valScore ${bestCh.valScore}（碰撞 ${bestCh.collisions_episodes} 局、越界 ${bestCh.fence_episodes} 局），未满足全部晋升条件。` : '') +
      (args.consecutiveReject < 2
        ? ` 经验：训练批次的表观优势可能是对当前抽样批次的过拟合，维持泛化更稳健的原冠军（mutScale 保持 ${args.mutAfter.toFixed(3)}）。`
        : ` 经验：连续两代搜索未获可泛化增益，触发停滞发散机制，mutScale 由 ${args.mutBefore.toFixed(3)} 放大至 ${args.mutAfter.toFixed(3)} 以跳出局部最优。`) +
      ` 当前硬例档案 ${args.hardArchiveSize} 例，课程权重向短板场景族倾斜。`;
  }

  return {
    id: `g${args.gen}-${Date.now().toString(36)}`,
    gen: args.gen,
    ts: new Date().toISOString(),
    kind: args.promoted ? 'promotion' : 'retain',
    title,
    text,
    tag: args.tag,
    metrics: {
      beforeValScore: vChamp?.valScore,
      afterValScore: args.valResults.find((v) => v.label === args.winnerLabel)?.s.valScore ?? vChamp?.valScore,
      usv30Safety: args.usv30?.safety_pass,
      usv30Strict: args.usv30?.strict_all,
      usv30Goal: args.usv30?.final_wp_reached,
    },
    geneDiffs: diffs.slice(0, 6),
  };
}

export function renderExperienceMd(lessons: Lesson[], stateSummary: {
  updatedAt: string;
  generation: number;
  totalEpisodes: number;
  simHours: number;
  championGene: Gene;
  lastUsv30?: RunSummary | null;
  githubRepo?: string;
}): string {
  const lines: string[] = [];
  lines.push('# Rust marine-autonomy × USV Sim Lab 云端 RSI 训练经验总结');
  lines.push('');
  lines.push(`> 自动维护于 Cloudflare Durable Objects 持续自迭代闭环。更新时间：${stateSummary.updatedAt}`);
  lines.push(`> 当前完成代数：**第 ${stateSummary.generation} 代**；累计仿真评测：**${stateSummary.totalEpisodes} 局**（物理仿真时长约 **${stateSummary.simHours.toFixed(1)} 小时**）。`);
  lines.push(`> 在线仓库：${stateSummary.githubRepo ?? 'huq3344/marine-autonomy-rsi'}（每次晋升或手动同步自动原子提交）。`);
  lines.push('');
  const modeTxt = Number(stateSummary.championGene.pol_mode ?? 1) === 0 ? '显式代价权重' : 'PolicyModel 代价权重网络';
  lines.push('## 当前冠军 LabConfig 参数（协议 v4：原始点迹 TrackManager 融合 + 策略代价 ES + SimplexShield 安全盾）');
  lines.push('');
  lines.push('| 参数 | 中文含义 | 当前值 |');
  lines.push('| --- | --- | --- |');
  for (const k of GENE_KEYS) {
    lines.push(`| \`${k}\` | ${GENE_CN[k] ?? k} | ${stateSummary.championGene[k]} |`);
  }
  lines.push('');
  lines.push(`### 学习策略与安全盾（pol_mode: ${modeTxt}，SimplexShield 硬保护开启）`);
  lines.push(`- 代价权重乘子 [j_clear, j_track, j_prog, j_smooth]：\`${[0, 1, 2, 3].map((i) => Number(stateSummary.championGene['pw' + i] ?? 1)).join(', ')}\``);
  lines.push(`- 策略子空间坐标 z L2 范数：${Math.hypot(...Array.from({ length: 12 }, (_, i) => Number(stateSummary.championGene['pz' + i] ?? 0))).toFixed(3)}`);
  lines.push(`- SimplexShield：\`shield_min_cpa_m=${stateSummary.championGene.shield_min_cpa_m ?? 45}\`、\`shield_hold_ms=${stateSummary.championGene.shield_hold_ms ?? 8000}\`、候选重规划间隔 \`pol_replan_every=${stateSummary.championGene.pol_replan_every ?? 2}\` 控制周期`);
  if (stateSummary.lastUsv30) {
    const u = stateSummary.lastUsv30;
    lines.push('');
    lines.push(`## 最新 USV-30 基准（晋升硬门槛：safety / strict / 末航点到达均不得下降）`);
    lines.push(`- safety_pass: **${u.safety_pass}/30**，strict_all: **${u.strict_all}/30**，strict_goal: **${u.strict_goal}/30**，末航点到达: **${u.final_wp_reached}/30**，碰撞局数: **${u.collisions_episodes}**，越界局数: **${u.fence_episodes}**。`);
  }
  lines.push('');
  lines.push('## 方法论与反过拟合纪律');
  lines.push('');
  lines.push('- **决策内核同源**：Rust `marine-autonomy` 编译为 `wasm32-unknown-unknown`（零外部依赖、纯 `std`），在 Worker/DO 内调用与 TCP 服务完全相同的 `handle_message_state` NDJSON 接口（本机已做 302 条报文逐字节一致验证）。');
  lines.push('- **协议 v4 原始点迹感知融合链**：雷达极坐标点迹（含 SNR 漏报、非相关海杂波虚警、2.1s 扫描周期、0.35s 延迟、岛礁与大型船舶上层建筑遮挡）、视觉 ±58° 视场角检测与 AIS 周期广播（含丢包/沉默/MMSI 跳变）→ Rust `TrackManager` 多源关联滤波 + 非 AIS 航迹滑窗测速 + 航位推算 → 策略与安全盾。决策层不再直接看到目标列表；20% 训练槽位注入 12m/18m/26m 回转试验辨识船型参数做跨船型鲁棒训练，盲测与 USV-30 固定 6.5m 基准船型。');
  lines.push('- **共同随机数锦标赛**：同代所有候选基因在完全相同的场景批次与传感器种子上比拼，消除抽样噪声。');
  lines.push('- **协议 v2 固定密封盲测与统计晋升**：训练集（每代新采样+硬例变异+USV-30 末航点瓶颈专项）→ 固定 200 局密封盲测集（现任冠军逐局结果缓存，挑战者与现任在完全相同考题上配对）→ 统计预筛（安全不降 + bootstrap 95% CI 下界>0 或净增到港≥3 且族安全零退化）→ USV-30 硬门槛（safety/strict/末航点到达均不得下降），杜绝小样本噪声换冠军。');
  lines.push('- **持续自适应**：晋升收缩扰动尺度、连续拒绝放大扰动尺度、短板场景族课程加权、硬例档案对抗变异。');
  lines.push('');
  lines.push('## 历代自动经验记录（最新在前）');
  lines.push('');
  for (const l of lessons) {
    lines.push(`### ${l.title}`);
    lines.push('');
    lines.push(`- 时间：\`${l.ts}\` ｜ 类型：\`${l.kind}\` ｜ 标签：\`${l.tag}\``);
    lines.push(`- ${l.text}`);
    lines.push('');
  }
  return lines.join('\n');
}
