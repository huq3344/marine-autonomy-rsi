# Rust marine-autonomy × USV Sim Lab 联合数字孪生实验室（Cloudflare 云端 RSI）

本仓库承载 **Cloudflare Workers WASM + Durable Objects + Pages + GitHub 参数归档** 的船舶自动驾驶 AI 注入持续训练系统。

## 线上已部署实例（持续 7×24 自动迭代中）

- **前端（Cloudflare Pages）**：https://marine-autonomy-rsi.pages.dev/
  - 默认通过同源 Pages Function `/api/*`（`functions/api/[[path]].js`）在 Cloudflare 内网转发到 Worker —— 即使客户端网络无法直连 `*.workers.dev` 也可完整使用所有功能。
- **Worker API**：https://marine-autonomy-rsi.huq3333-hotmail.workers.dev （`RsiTrainer` Durable Object：`global-rsi-trainer`）
- **参数与经验自动归档**：本仓库 `rsi/champion_config.json`、`rsi/history.json`、`rsi/EXPERIENCE.md`（每次晋升自动原子提交；无晋升时每满 4 代检查点提交；前端「立即同步 GitHub」可随时手动提交）。

## 架构

```
┌──────────────────────────── Cloudflare Pages ────────────────────────────┐
│ pages/  「Rust marine-autonomy × USV Sim Lab 联合数字孪生实验室」AI 注入训练界面 │
│  - 开始/暂停 7×24 自迭代、批次参数、立即同步 GitHub                          │
│  - 手动注入 9 族场景 / 11 类故障 → 训练队列 + 立即云端试跑 2D 海图双轨迹对比    │
│  - 训练曲线、9 族通过率、16 基因表、自动经验总结流                            │
└──────────────────────────────────┬───────────────────────────────────────┘
                                   │ HTTPS / JSON (CORS)
┌──────────────────────────────────▼───────────────────────────────────────┐
│ Cloudflare Worker (`src/worker.ts`)                                       │
│  - `/api/status|start|pause|config|inject|sync|reset-champion` → DO        │
│  - `/api/preview` → Worker 内同步实例化 WASM，v6 基线与冠军各跑 1 局对比     │
└──────────────────────────────────┬───────────────────────────────────────┘
                                   │ Durable Object binding (`TRAINER`)
┌──────────────────────────────────▼───────────────────────────────────────┐
│ `RsiTrainer` Durable Object (`src/trainer.ts`) — SQLite 持久化 + Alarm     │
│  - 每次 alarm 跑时间盒/局数双上限的小分片，每局结束即 checkpoint             │
│  - 状态机（协议 v2）：prepare（含 USV-30 末航点失败专项硬例池）→ train      │
│           → blind（固定 200 局密封盲测：incumbent/pre/final 配对评估）        │
│           → usv30（现任与候选同题硬门槛）→ finalize → 下一轮                │
│  - 晋升硬门控（`src/rsi/blind_bench.ts`）：                                │
│      ① 盲测配对净收益显著：bootstrap 95% CI 下界 > 0，或净增到港 ≥ 3 且族安全不退化 │
│      ② USV-30 safety_pass / strict_all 不下降，且末航点 final_wp_reached ≥ 现任 │
│  - 课程权重（短板族加权）+ 硬例档案变异 + 精英池交叉/差分进化 + mutScale 自适应│
│  - GitHub Git Data API 单次原子 commit 更新 rsi/*.json 与 rsi/EXPERIENCE.md │
└───────────┬─────────────────────────────────────┬─────────────────────────┘
            │ TS 函数调用（同一 Worker/DO 内存）    │ `src/bridge.wasm`
┌───────────▼──────────────────┐   ┌──────────────▼─────────────────────────┐
│ USV Sim Lab 原生内核          │   │ Rust marine-autonomy WASM               │
│ physics.ts / sensors.ts /    │   │ crate: `wasm/` (cdylib, 零外部依赖)     │
│ scenarios.ts / coords.ts     │   │ 导出 `handle_message_state` 同一函数    │
│ (逻辑零修改，仅补 .ts 后缀)    │   │ 静态输入/输出缓冲传递 NDJSON UTF-8 字符串 │
└──────────────────────────────┘   └────────────────────────────────────────┘
```

## NDJSON 内存桥与 TCP 等价性

`marine-autonomy` 为纯 `std`、零外部 crate Rust 库，直接编译为 `wasm32-unknown-unknown`（产物约 315 KB，**0 外部 imports**）。桥接层在 WASM 固定静态缓冲区读写 UTF-8 NDJSON 报文，内部调用与 TCP 服务 `src/bin/lab_autopilot.rs` 完全一致的 `marine_autonomy::lab::handle_message_state(&mut LabServerState, line)`。仅传输介质从 socket 换为内存函数调用，报文内容与 `LabServerState` 状态机逐字节一致（本机 302 条 reset/step 报文验证 `mismatches = 0`）。

## 反作弊与场景隔离

- 决策层只收到 `SensorObservation` 推导出的 GNSS 经纬度/SOG/COG、罗经航向、计程仪 STW、舵角反馈、`link_ok`、AIS/雷达航迹、能见度。仿真真值仅用于物理积分、指标计算和 NED↔WGS84 坐标转换。
- **协议 v2 密封盲测（`src/rsi/blind_bench.ts`）**：固定 `SEALED_BLIND_SEED=20261229`、200 局（支持 200–300 配置）跨代不变盲测集（9 族轮转 + 确定性对抗/抖动变异，`bblind2-*` ID）；现任冠军结果缓存复用，挑战者与其在完全相同考题上逐局配对比较。
- **基因空间（16 个 LabConfig 参数，`src/rsi/genes.ts`）**：新增放开 `safe_radius_m`（90–220 m）、`cpa_horizon_s`（40–120 s）、`thrust_base_pct`（55–96%），默认 `pop=8`（4–16 可调）、`trainN=24`、盲测 `valN=200`（200–300）；旧 13 键基因经 `normalizeGene` 无损迁移。
- **USV-30 双重角色**：USV-30 末航点未达成的场景进入每代专项训练槽位（原题 + 对抗变异克隆），同时 USV-30 全套 30 题作为冠军晋升硬门槛（safety/strict 不降、末航点到港数不低于现任）。
- 硬例档案最多 160 例，按 DO 存储分块保存；分片局数与墙钟预算双限制（默认 ≤6 局 且 ≤11 s），并在检测到超时中断后自动减半分片局数自愈。

## 目录

- `wasm/` — 零依赖 Rust WASM 桥 crate（`Cargo.toml` path 依赖指向本地 `openpilot-1.0/marine-autonomy` 或同构路径）。
- `src/bridge.wasm` — 预编译 WASM 二进制（Wrangler 作为 `CompiledWasm` 模块直接打包）。
- `src/worker.ts` / `src/trainer.ts` / `src/github_sync.ts` — Worker 路由、`RsiTrainer` DO、GitHub Git Data API 原子提交器。
- `src/rsi/` — 场景生成/变异（`scenario_gen.ts`）、基因空间与算子（`genes.ts`）、评测器（`evaluator.ts`）、经验总结（`experience.ts`）。
- `src/usv_sim/` — USV Sim Lab 原生 `physics/sensors/scenarios/coords/types` 原样拷贝（仅将相对 import 补全 `.ts` 后缀，逻辑零修改；版权与归属归原项目）。
- `pages/` — 零外部 CDN 依赖的原生 HTML/CSS/Canvas 静态前端。
- `rsi/` — 云端自动维护的 `champion_config.json`、`history.json`、`EXPERIENCE.md`。

## 部署命令

```bash
# 构建 WASM（需 wasm32-unknown-unknown target）
cd wasm && cargo build --release --target wasm32-unknown-unknown \
  && cp target/wasm32-unknown-unknown/release/marine_wasm_bridge.wasm ../src/bridge.wasm && cd ..

# 设置 GitHub Token Secret（用于 DO 自动提交 rsi/ 文件）
gh auth token | npx wrangler secret put GITHUB_TOKEN

# 部署 Worker + Durable Object
npx wrangler deploy

# 部署 Pages 前端
npx wrangler pages project create marine-autonomy-rsi --production-branch=main || true
npx wrangler pages deploy pages --project-name=marine-autonomy-rsi --branch=main
```

## 云端 3D 实时监督台（团队直播大屏）

- **线上团队分享地址（默认入口，无需本机 19080）**：`https://marine-autonomy-rsi.pages.dev/supervisor/`
- AI 注入训练主界面：`https://marine-autonomy-rsi.pages.dev/`（顶部与注入面板均有 3D 入口；「3D 直播」按钮可把指定注入场景一键投屏到监督台）。
- **架构**：
  - 独立 Durable Object `Live3D`（单例 `global-live3d-supervisor`）在 Cloudflare 内运行 USV Sim Lab 原生 50 Hz RK4 物理 + SensorSuite + 11 类故障注入，通过同一预编译 `src/bridge.wasm` 驱动 Rust `marine-autonomy`。
  - **默认 `mode = 'ai_random'` 且 `autoCycle = true`**：每局按 `RsiTrainer` 的九族课程权重随机挑选场景族，执行 `generateScenario` + 对抗变异 + 可选定时故障，生成全新 `ai3d-<family>-<seed>` 场景无限连播（不循环固定 30 场景；`USV-30 对照` 仅作手动切换选项）。
  - **每局自动拉取最新冠军参数**：开局前通过 DO stub 读取 `RsiTrainer` `/status` 的最新 `champion` 与 `fam_weights`，将 13 个基因展开为完整 `LabConfig` 下发给 Rust `reset.config`；界面实时展示 13 项生效参数与训练代数，并提供「立即应用最新冠军重跑本局」。
  - **多人同步与 WebSocket 同源网关**：所有观众 WebSocket 连到同源 `wss://marine-autonomy-rsi.pages.dev/ws3d`，由 `functions/ws3d.js` 转发到 Worker `/ws3d` 再路由至 `Live3D`（团队浏览器无需直连 `workers.dev`）。无观众连接时定时器自动停止，DO 休眠节省资源。
  - **前端复用**：`src3d/` 通过 Vite alias `@usv` 只读引用 USV Sim Lab 的 `Twin3DView`（Three.js 3D 海浪/船模/相机）与 `NauticalChartCanvas`（ECDIS 海图）构建到 `pages/supervisor/`，USV 原目录文件零修改。
- **本地构建与验证**：
  ```bash
  node scripts/build_supervisor.mjs          # 构建 3D 监督台到 dist-supervisor/ 并拷贝至 pages/supervisor/
  node scripts/verify_live_supervisor.mjs    # Playwright 验证线上 WS、3D 渲染、随机切局与冠军基因一致性
  ```

## 第二步（已上线，协议 v3）：策略代价学习 + SimplexShield 安全盾

- **WASM 桥扩展（`wasm/src/lib.rs`，不修改 `marine-autonomy` 与 USV 任何源码）**：在 `reset` 携带 `policy` 块时启用 `ShieldedBrain` 与 `PolicyModel`：
  - `mode = 0`：显式候选代价权重 `cost_scale[4]` 乘在 Rust `weight_components`（`j_clear / j_track / j_prog / j_smooth`）上搜索；
  - `mode = 1`：Rust `PolicyModel::Weight` 上下文代价网络（12 维上下文 → 8 隐藏 → 4 权重调整量 `u ∈ [-1,1]`），与全局 `cost_scale` 联合作用；MLP 权重以固定 12 维正交子空间 `flat = base + B·z` 编码（子空间坐标 `pz0..pz11` 直接参与基因变异/交叉/差分演化），适配小种群 ES。
- **SimplexShield 安全兜底**：`use_shield = true` 在进化候选中锁定开启。每拍运行 v6 基线 `BC`、策略提案 `AH`（按 `pol_replan_every` 重规划摊薄开销）与 ODD/RTA 检查；`AH` 不安全、越界、违反转向限制或超时立即硬切回 `BC`，经 `SafetyController` 限幅后输出 `rudder_deg / thrust_pct`。
- **末端到港候选修正**：候选速度参考终航点距离与基线 loiter 速度包络缩放，并补充目标航点方位直导候选，消除纯模板满速绕终点打转；3D 监督台与主页实时展示策略模式、代价权重乘子、安全盾干预次数与接管状态。
