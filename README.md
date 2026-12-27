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
│  - 训练曲线、9 族通过率、13 基因表、自动经验总结流                            │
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
│  - 状态机：prepare → train(共同随机数锦标赛) → val(Tier B 独立抽样裁决)      │
│           → usv30(外部监控) → finalize(中文经验总结) → 下一轮              │
│  - 晋升门控：safety 不降、碰撞/越界不增、strict 容差内、valScore > +0.5      │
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
- Tier A 训练批次每代新鲜抽样 + 硬例变异 + 手动注入；Tier B 验证池由固定公式封存生成器（seed 6,500,000 系列）轮换抽样，仅用于晋升裁决；USV-30 原始 30 场景只做外部监控，不参与选择。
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
