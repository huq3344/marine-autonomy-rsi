# Rust marine-autonomy × USV Sim Lab 联合数字孪生实验室（Cloudflare 云端 RSI）

本仓库承载 **Cloudflare Workers WASM + Durable Objects + Pages + GitHub 参数归档** 的船舶自动驾驶 AI 注入持续训练系统。

## 线上已部署实例（持续 7×24 自动迭代中）

> **当前活跃协议：v6**（`protocol_version = 6`，OBB 碰撞/越界真值、USV-30 纯航次有效完成率 ≥95% 硬门控、桥版本绑定缓存、滚动 OOD 非劣门控、MMG/UKC/回放工具链与原生船载守护 crate）。当前生产级可用性结论与未完成边界详见 [`docs/PRODUCTION_READINESS_V6.md`](docs/PRODUCTION_READINESS_V6.md)。

- **前端（Cloudflare Pages）**：https://marine-autonomy-rsi.pages.dev/
  - 默认通过同源 Pages Function `/api/*`（`functions/api/[[path]].js`）在 Cloudflare 内网转发到 Worker —— 即使客户端网络无法直连 `*.workers.dev` 也可完整使用所有功能。
  - **「API 网关」输入框建议留空**：同源 Pages 网关不可达时会自动回退 `https://marine-autonomy-rsi.pages.dev`（CORS 开放），并自动清除本地缓存的旧 `workers.dev` 失效地址；直接本地双击打开 `pages/index.html`（`file://`）也会自动连接线上 Pages 网关。
  - `/api/preview` 仿真在独立预览 DO 实例（`preview-episode-runner`）内执行，与训练主实例隔离，避免 Cloudflare Free 套餐无状态 Worker 的 CPU 突发抢占（Error 1102）及训练 DO 排队。
- **Worker API**：https://marine-autonomy-rsi.huq3333-hotmail.workers.dev （`RsiTrainer` Durable Object：训练实例 `global-rsi-trainer`，预览实例 `preview-episode-runner`）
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
│  - `/api/preview` → 转发给独立预览 DO 实例跑 v6 感知与 OBB 指标对比          │
└──────────────────────────────────┬───────────────────────────────────────┘
                                   │ Durable Object binding (`TRAINER`)
┌──────────────────────────────────▼───────────────────────────────────────┐
│ `RsiTrainer` Durable Object (`src/trainer.ts`) — SQLite 持久化 + Alarm     │
│  - 每次 alarm 跑时间盒(≤11s)/局数双上限的小分片，每局结束即 checkpoint       │
│  - 状态机（协议 v6）：prepare → train → blind（封存盲测同代码 CRN 配对）      │
│           → usv30（现任与候选同题硬门槛）→ ood（滚动外分布非劣）→ finalize    │
│  - 晋升硬门控（`src/trainer.ts` + `src/rsi/v6_metrics.ts`）：               │
│      ① 盲测配对净收益显著且不劣化（`blind_bench.ts` 封存未改）               │
│      ② USV-30 纯航次(27局)有效航次完成率 ≥95%，safety/碰撞/越界不劣于现任     │
│      ③ 滚动新种子/新噪声 OOD 配对碰撞、越界不增且有效任务完成与效用非劣        │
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

## 第三步（协议 v4）：原始点迹融合感知 + 回转试验船型辨识 + NMEA/N2K SIL → UDP HIL

> 全部扩展均在自有 `wasm/src/lib.rs` 桥 crate 与 `src/rsi/` 模块内完成；Rust `marine-autonomy` 与 USV Sim Lab 原目录源码零修改（原生测试独立 `CARGO_TARGET_DIR` 下 **112 passed / 0 failed**，两原仓库 `git status` 干净）。

### 1. 原始点迹 → Rust `TrackManager` → 策略与安全盾

- **传感器仿真层**（`src/rsi/raw_perception.ts` 的 `RawPlotGenerator`）不再直接给决策层下发已关联的目标列表，而是合成含以下物理缺陷的测量：
  - **漏报**：RCS 对数与距离四次方衰减 SNR、海况杂波损耗与闪烁，低于 CFAR 阈值丢弃；木质渔船/浮标阵弱目标间歇回波；遮挡下检测概率降至 15%。
  - **遮挡**：岛礁/浅滩多边形线段求交阴影 + 前方大型船舶（`length_m > 25`）上层建筑 ±3.5° 扇区遮挡。
  - **虚警**：海杂波泊松近似抽样产生跨扫描不相关的临时点迹。
  - **延迟与周期**：雷达 2.1 s 扫描周期 + 0.35 s 管线延迟队列；AIS 按 A/ATON/B 周期广播，3.5% 丢包、位置/航速/航向噪声、`ais_silence` / `ais_mmsi_jump` 故障；视觉 ±58° FOV 与能见度日界。
- **桥内融合与决策**（`wasm/src/lib.rs`）：`reset` 携带 `perception` 时，`raw_plots` 模式经 Rust `radar_observation` / `vision_observation` / `ais_observation` 构造观测，`nmea` 模式把总线字符串送入 Rust **`SensorFeed.ingest`**（XOR 校验、AIS 重组、`parse_rmc/gga/hdt/vtg/ttm`、`N2kDecoder`）。两者统一进入 Rust **`fusion/tracker.rs` 的 `TrackManager.update`**，非 AIS 航迹在桥内用位置历史滑窗估计速度，所有航迹按龄期做 `dead_reckon` 外推后覆盖请求中的 `observations`，才送入 `PolicyBridge` / `SimplexShield`（已用“右舷假 `observations` 注入测试”验证假列表不会泄漏进决策层）。响应附带 `perc_tracks / perc_raw / perc_sentences_bad / perc_fused` 供监控显示。

### 2. 回转试验辨识水动力参数（`src/rsi/vessel_models.ts`）

标准 35° 回转试验采样实际舵角（`rudder_actual_rad`）与对水航速 `u_ms`，用 3 s 滑动窗积分最小二乘辨识含航速因子的 Nomoto 模型 `T·dr/dt + r = K·sf(u)·δ`，通过 `stepHydrodynamics` 第 6 参数 `VesselParams` 注入，不动 `physics.ts`。

| 船型 | K 真实→辨识（误差） | T(s) 真实→辨识（误差） | 拟合 R² | 战术回转直径 |
| --- | --- | --- | --- | --- |
| 6.5m 基准 USV | 0.28→0.27999（0%） | 2.4→2.3692（1.28%） | 0.9999 | 41.1 m |
| 12m 测绘无人船 | 0.21→0.20999（0%） | 3.6→3.5615（1.07%） | 0.9999 | 54.7 m |
| 18m 高速巡逻艇 | 0.36→0.35997（0.01%） | 3.1→3.0661（1.09%） | 0.9999 | 31.9 m |
| 26m 工程工作船 | 0.17→0.16998（0.01%） | 5.2→5.1472（1.02%） | 0.9998 | 68.1 m |

### 3. 训练器与监督台接入（协议 v4）

- **训练与晋升（`src/trainer.ts`）**：`train / blind / usv30` 全部统一使用 `raw_plots → TrackManager` 感知链。点迹随机种子由 `sc.id` 确定性派生，现任冠军与所有挑战者在**完全相同点迹噪声实现（CRN 共同随机数）**下逐局配对；训练批次 20% 槽位注入 12m/18m/26m 辨识船型（按场景槽位固定，同代所有候选共享同一船型难度），盲测与 USV-30 固定 6.5m 基准船型。`protocolVersion = 4` 迁移保留当前冠军基因，清空旧盲测/USV30 基线缓存重测现任，仍受协议 v2 统计显著性 + USV-30 不降硬门控约束。
- **3D 监督台（`src/live3d_do.ts` + `src3d/CloudSupervisorApp.tsx`）**：默认 `raw_plots` 感知模式，控制条可一键切换「原始点迹→TrackManager / NMEA0183·N2K 总线 / 直接观测」，面板实时展示融合航迹数、当拍原始点迹数与累计拒绝坏 NMEA 语句数。主页展示协议 v4 徽标与感知融合链说明。

### 4. NMEA/N2K 容错、SIL 对比与真实 UDP HIL（跨 OS 进程）

- **SIL 九族实测**（默认策略基因）：直接观测 v6 基线 `safety 8/9, strict 7/9, goal 3/9` → 直接观测策略+盾 `9/9, 8/9, 6/9` → **原始点迹→TrackManager→策略+盾 `9/9, 9/9, 8/9`（0 碰撞 0 越界）**。NMEA0183/N2K 总线链路为 `safety 8/9, strict 8/9, goal 6/9`，坏校验和语句零漏检、合法语句零误杀。未做跨船型训练前，26m 大船型出现 1 局擦碰（safety 8/9），验证了把跨船型参数注入训练的必要性。
- **真实 UDP HIL**：`scripts/hil_udp_autopilot.mjs` 在**独立 OS 子进程**运行（仅含 WASM 桥，无真值与物理模型），仿真植物进程通过 Node `dgram` 真实 UDP socket 与其互发 NMEA/N2K 或原始点迹数据报，并接收由 Rust `build_sentence` 编码的 `$PMACT` 舵/推力指令（逐条校验 XOR 校验和）。
  - 6 个 HIL 场景（nmea 3 + raw_plots 3）与原地 SIL 参考**轨迹完全一致**（最小实距差 0.00 m、终点距差 0.00 m）；
  - 本机 UDP 往返延迟平均 **1.52–1.60 ms**（P95 ≤ 2.6 ms），`$PMACT` 坏校验和 0；
  - 注入 **12% NMEA 坏校验和**（239 条损坏语句）压力测试下，坏语句被 Rust 全部拒绝，船舶仍 0 碰撞、0 越界安全到港（终点距 20.5 m）。

复现与产物：
```bash
node scripts/test_sil_hil.mjs          # SIL 船型辨识/容错/九族对比 + 跨进程 UDP HIL 全量测试
node scripts/test_sil_hil.mjs --only-hil # 仅重跑 UDP HIL 段
# 报告文件：reports/hull_identification.json、reports/step3_sil_hil_report.json
```

**实船分级试验规程（带安全员跟船）**：详见 [`docs/HIL_AND_SEA_TRIAL_PLAN.md`](docs/HIL_AND_SEA_TRIAL_PLAN.md)，涵盖 RS-422 / CAN ISO 11783 物理接线映射与 PGN 表、PC-to-PC HIL 升级到真实串口/CAN 硬件 HIL 台架的验收项、G0 系泊静态 → G1 港池低速（拖缆保护）→ G2 港池开阔段 → G3 开阔水域单/多船避碰（安全里程门槛）→ G4 扩大 ODD 包络的分级规程、L0 独立硬件急停与人工接管优先级、强制终止触发器与出海检查单。

> 现实边界说明：当前已完成的是数字孪生闭环、船型辨识方法验证与「跨进程真实 socket」软件 HIL。真正进入实船前，还必须完成目标实船的实测回转数据参数标定、物理 RS-422/CAN 硬件在环 24h soak 测试以及经海事/港口报备的随船安全员分级海试。

## 真实电子海图（OpenSeaMap / OSM）+ 实时 AIS（Pelyr OPEN-AIS）与防穿岛

> 全部扩展位于自有 `src/rsi/`、`src/live3d_do.ts`、`src/worker.ts`、`src3d/` 与 Pages Functions；Rust `marine-autonomy` 原 `.rs` 与 USV Sim Lab 原目录源码保持零修改。

### 1. 修复「3D 船舶直接穿过岛体」根因

- **根因**：旧 3D 视图调用了 USV 库的 `createEnvironmentProps()`，其中包含 4 座纯装饰椭球假山（灰色山体+橄榄绿顶盖）和 6 个装饰浮标；它们不在 `no_go_zones` 中，既不送入 Rust 避障，也没有物理阻挡。同时旧统计按时间步累加 `collisions / fenceBreaches`，一次进入会刷成数千次。
- **修复（双保险）**：
  1. 彻底移除装饰假岛/假浮标；3D 障碍物由与 Rust `no_go_zones` **完全相同**的海图矢量多边形三角剖分生成实体地形（岛顶、倾斜岩壁裙边、岸线环），外加 IALA 色灯浮标/灯塔模型与 OpenSeaMap 海图纹理海面投影。实现「看到的岛体 = 决策避障几何 = 物理碰撞边界」三者一致。
  2. 仿真物理层加入终端防搁浅操舵护栏（前方陆地净距 <95m 自动选最优偏转并限速）与非穿透搁浅碰撞解算 `resolveSolidGrounding`（侵入实体多边形时沿最短出口法线推回船体半径 6m 外并衰减速度）；碰撞/搁浅/越界改为接触上升沿计数（一次搁浅只记 1 次）。

### 2. 真实开放海图接入

- **2D 交互海图**（`src3d/OpenChartMap.tsx`）：Web-Mercator 绘制 OpenSeaMap 底图 `t2.openseamap.org/tile/...` 与航标层 `tiles.openseamap.org/seamark/...`，支持拖拽、滚轮以光标为中心缩放（Z11–Z17）、跟随本船/复位海区、比例尺与经纬度读数；叠加矢量岛礁轮廓、A* 水道规划航线、本船航向与航迹、真实 AIS 船位/COG 速度矢量/龄期与 DR 标记。默认主视图提供「真实海图 + 3D」「真实海图 OpenSeaMap」「3D 海浪视图」及旧 ECDIS 对照切换。
- **3D 海面海图投影**：可选 OpenSeaMap 底图与航标层 Web-Mercator 海面纹理叠加（默认关闭以免低倍率瓦片放大的文字遮挡真实 3D 岛体，可通过视图栏「3D 海图投影」手动开启）。
- **矢量岛礁与航线**：4 个真实海域预烘焙矢量库（舟山桃花岛水道、珠江口内伶仃洋、新加坡海峡、香港南丫岛西博寮水道；纯 Overpass OSM `natural=coastline` ±7.4km 岸线 + `reef/shoal` + `seamark:type`，不使用粗糙 Natural Earth 多边形）。多边形由确定性有向链端点距离升序拼接 + 7.1km 周界 CCW 径向闭合 + 内部网格探针陆侧投票 + Douglas–Peucker 保角点简化与非自交检查生成，保证与 OpenSeaMap 瓦片 1:1 对位；航线由真实陆地多边形外水域栅格 A* 规划（陆地净距 ≥70m），内置到 `src/rsi/curated_charts.ts` 与 `/api/chart/presets`、`/api/chart/bundle?id=...`，加载海图场景不依赖在线 Overpass。WS 帧中的静态 `no_go_zones`/`seamarks` 按 1Hz 全量发送（其余帧前端沿用上帧副本），兼顾兼容与带宽。
- **瓦片同源代理与缓存**：Worker `/api/chart/tile/{base|seamark}/{z}/{x}/{y}.png` 使用 `caches.default` 边缘缓存（24h）并带 ODbL 署名头；Pages Function `/api/*` 同源网关保留瓦片缓存头，浏览器端还保留 OpenSeaMap 直连回退。
- **海图模式切换**：控制条「真实海图」+ 海域下拉框，WS `set_live_options { mode: 'chart', chartAreaId, immediate: true }` 或 `POST /api/live3d/load-chart { area_id }`；原「AI 随机新场景」「USV-30 对照」保持不变。

### 3. 实时 AIS 数据源：Pelyr OPEN-AIS（替代即将停服的 AISstream）

- **选型说明**：AISstream.io 官方宣布 **2026-12-31 停止服务**，故主实时 AIS 源改为 **Pelyr OPEN-AIS**（`https://api.pelyr.com/v1/vessels`）。
- **认证与限速**：Header `Authorization: Bearer pk_...`（严禁放 query），免费档每 60s 滑窗 2 次请求（含 304），本系统按 **32s 最小间隔**轮询并带 ETag `If-None-Match`、429 `Retry-After` 退避、20s 超时保护。真实 AIS 船位按 COG/SOG 航位推算外推，超过 40s 标记 `is_dr`（琥珀色显示），超过 900s 剔除。
- **单位**：`sog` 官方单位为节（kn），桥内统一乘 `1/1.94384449244` 转 m/s；经纬度 WGS84 转换使用 WGS-84 椭球曲率半径精确反算。
- **密钥安全**：API Key 仅保存在 Live3D Durable Object 私有存储（或 Worker secret `AIS_API_KEY`），状态接口与 WS 广播只下发 `configured` 布尔值与状态文本，**绝不下发明文**；输入框使用 `type=password`。
- **反作弊边界**：真实 AIS 作为**外部 AIS 无线电传感器数据**进入三条感知链路（`raw_plots` 的 `kind:'ais'` 点迹、`nmea` 模式经 Rust `encode_ais_vdm` 生成 `$AIVDM`/PGN129038 进 `SensorFeed` → `TrackManager`、或直接 `observations`），绝不放入 `sim.targets` 物理真值列表。3D 与 2D 海图上的真实 AIS 船模由独立投影层渲染。
- **配置方式**：
  1. 3D 监督台右侧「实时 AIS（Pelyr OPEN-AIS）」卡片粘贴免费 Key（申请：<https://dashboard.pelyr.com/stream>，需单独开启 `https` 权限）；
  2. 或调用 `POST /api/live3d/ais-config { "provider": "pelyr", "apiKey": "pk_...", "bboxRadiusKm": 8 }`；
  3. 或由部署者执行 `npx wrangler secret put AIS_API_KEY`（`live3d_do.ts` 优先读取服务端 secret，其次读取 DO 中保存的 Key）。

### 4. 许可署名与现实边界

- 数据许可：**© OpenSeaMap contributors、© OpenStreetMap contributors (ODbL)**。页面与海图角落均展示署名。
- 开放海图基于 OSM 众包岸线，**仅供数字孪生仿真与辅助态势参考，不能替代官方 ENC（IHO S-57/S-101）及航海通告用于实船法定导航**。Pelyr 免费档为非商业用途、无 SLA，船位为分钟级快照而非高频连续流。

复现验证：
```bash
node scripts/test_chart_geometry.mjs   # 4 海域 × 10 种子航线水域合法性 + 实体防穿透推出
node scripts/test_ais_live.mjs         # Pelyr 单位换算/过滤/DR/限速/密钥零泄露单测
node scripts/build_supervisor.mjs      # 构建真实海图 + 3D 监督台到 pages/supervisor/
node scripts/smoke_chart_ais.mjs <URL> # 本地 Miniflare 或线上 WS/REST/瓦片代理冒烟
```

## 协议 v5：GRU h64 预测 + PPO 预训/线上 ES 精调 + vision_v2 视觉仲裁 + VLM 离线监督

> 同样坚持原 Rust `marine-autonomy` `.rs` 与原 USV Sim Lab `.ts`/配置零修改；全部扩展位于自有桥 crate `wasm/src/lib.rs`、独立训练 crate `training/gru_h64_trainer`、`src/rsi/`、`tools/vision_service/` 与 `scripts/`。原 Simplex 安全护盾全程兜底。

### 1. 线上 GRU（隐藏层 h=64）接入 WASM 桥 `brain.predictor`

- **离线重训**：`training/gru_h64_trainer` 为独立 Rust crate（纯 path 依赖上游公开 API，零外部 crate），对上游公开 `gru_forward_seq`/`gru_backward_seq` 与自定义三模态头做反向传播训练（解析梯度经数值梯度校验 `max_rel_err≈2.4e-4`，与上游 `predict_seq` 前向位置差 `<2.3e-5 m`）。训练 3400 样本 / 验证 700 样本，模态准确率 **100%**，强转向验证集平均 ADE **11.34m**（对比恒速外推 CV **79.56m**，误差降低约 **86%**，亦优于 h32 参照的 11.54m）。权重导出到 `wasm/assets/traj_predictor_h64.txt` 并在编译期内嵌进 WASM。
- **桥内接线**：`configure_policy` 将内嵌模型赋给 `LabBrain::predictor`，使候选评估 `eval_candidate_batch` 与 `SimplexShield` 的候选仿真都直接使用 `pred_path`（12 个 5s 网格点，共 60s）替代恒速外推；护盾预测兜底逻辑不变。
- **上游输入时序修正（在桥内完成，不改上游源码）**：上游 `target_hist` 默认按 0.1s 控制 tick 记录「相对移动本船的位置」，但 GRU 训练假设的是 **2.000s 间隔、目标地面位移**。桥内自建固定 `brain.origin` 坐标系下的目标绝对本地 NED 历史（线性插值位置、最短角插值航向），重采样到精确 2s 网格再注入 `target_hist`。另外修复了非 AIS 目标 JSON 带 `"mmsi":0` 导致上游历史回退键全部碰撞到 `key=0` 的问题（`mmsi==0` 时省略 `mmsi` 字段）。
- **开关**：基因/策略块 `use_gru`（默认 true）；`policy_status` 与 shielded step 响应返回 `gru_loaded`、`gru_hdim:64`、`gru_track_keys`；工具请求 `{type:'gru_predict', own_hdg_deg, samples}` 可直接测试桥内三模态输出。
- **不确定性表示边界**：当前 GRU 输出的是 **3 模态（匀速/左转/右转）概率 + 各模态速度尺度/曲率参数**（即离散模态概率与参数分布），没有额外的连续高斯 σ 协方差头；候选评估按多模态/最高概率路径传播误差，最终安全边界仍由 `SimplexShield` 净距/禁航检查保证。

### 2. 「本地 PPO 预训 + 线上免梯度 ES 精调」+ 护盾干预小惩罚

- **PPO 原点注入**：本地训练好的 IvP 代价权重策略 `policy_weight_ppo.best.txt`（`PolicyModel::Weight`，`dims 12 32 4`，不直出舵角）复制为 `wasm/assets/ppo_weight_seed.txt` 内嵌进桥。当 `use_ppo_base=true`（默认）时，ES 子空间基座改为 PPO 权重精确值（`z = 0` 时输出与原文件前向误差 `<4e-7`），ES 只在 12 维确定性随机方向上做小幅扰动（`scale = 0.045/√12`）并结合 4 维代价权重乘子 `pw` 精调。`use_ppo_base=false` 可切回旧随机基座做消融对照。
- **适应度小惩罚**：`src/rsi/evaluator.ts` 中 `computeReward` 增加 `shield_interventions × 4` 分惩罚（**上限 30 分**）。碰撞惩罚仍为 `-220`（是干预惩罚上限的 7 倍以上），只引导上层策略少提出会被护盾拦截的动作，绝不惩罚护盾本身履职。
- **协议 v5 迁移**：`src/trainer.ts` `protocolVersion` 升级为 `5`。加载旧 DO 状态时保留冠军船体控制参数，策略基因重置到 PPO 原点（`pol_mode=1, pz*=0, pw*=1`），清空未配对种群与中间盲测缓存并记录中文升级说明。**密封盲测集 `src/rsi/blind_bench.ts` 与 `blindSpecAt` 完全不动**；现任冠军在新机制下重新测量盲测基线以保证配对公平。

### 3. 独立视觉进程（1280 海平线切片 + 号灯/号型 + 捕鱼法律状态仲裁）

- **运行位置与依赖**：`tools/vision_service/vision_service.py` 是跑在船载工控机或岸基站的独立进程（**不在 Cloudflare Workers 内运行 ONNX/Python**）。
  - 默认 `--backend classical` 为零第三方依赖（纯 Python stdlib）参考检测器，便于无 GPU 环境离线测试与链路验证。
  - 生产可接 `--backend onnx --model /path/to/detector.onnx --license Apache-2.0 --classes-json classes.json`（需在该主机自行安装 `onnxruntime numpy`，脚本只解析 RT-DETR 风格 `[N,6]` 输出并将类别映射到 12 类 `MarineTargetKind`）。仓库**不分发任何模型权重**。
- **许可红线守卫**：Ultralytics 包（含其内置 RT-DETR）是 **AGPL-3.0**；原百度 `lyuwenyu/RT-DETR` 官方仓库为 **Apache-2.0**。视觉服务默认只允许 `Apache-2.0 / MIT / BSD-3-Clause` 声明许可；`--license AGPL-3.0` 或未知许可会直接拒绝启动（非零退出），除非已购买商业企业许可并显式传 `--allow-agpl`。类别映射表中的非法 `MarineTargetKind` 也会拒绝启动。
- **1280 切片复检**：整帧缩至最大宽 640 推理一次 + 海平线带切 3 块重叠区域各放大到 **1280 宽**复检 → IoU 0.45 NMS 合并（切片补出的号灯也会回填）。实测 1920 宽画面中 4×3px 远船在 640 整帧检出数为 0、经 1280 切片成功召回且针孔方位误差 <0.1°。
- **外观/号灯/号型与法律状态分离**：
  - 输出兼容上游 `VisionFrameV2::from_json_line` 的 `type:"vision_obs"` 帧（含 `kind`（12 类 `MarineTargetKind`）、`lights`（`LightColor`：Red/Green/White/Yellow/Unknown）、`light_pattern`（如 `green_over_white`、`red_over_white`、`sidelights`）、`day_shape`（如 `two_cones_apex_together`）、`bearing_rel_deg`、`waterline_row`、`ipm_range_coarse_m`）。纯红外 PGM 标 `modality:'ir'`、`light_pattern:'ir_lights'`，不虚报红绿颜色。
  - **IPM 粗测距只在可见水线且位于海平线下方时计算**，夜间纯灯号观测 `ipm_range_coarse_m=null`。桥内对视觉 IPM 置信度压到 `[0.22, 0.62]`，**绝不覆盖雷达距离**；无距离纯灯号观测只按方位（误差 <4.5°）关联已有雷达/AIS 航迹附加灯号属性，**不向 `TrackManager` 注入假距离或假航迹**。
  - 桥内捕鱼状态仲裁 `arbitrate_track_fishing`（只读感知属性，不读场景真值）：AIS `nav_status==7` → 法律宣告捕鱼；`nav_status==1` → 锚泊；明确 `nav_status==0` 时仅外观像渔船 → **判非捕鱼**（除非有渔作业灯叠或号型且 SOG ≤4.6 m/s）；无明确 AIS 时按渔灯叠/双锥号型+SOG（≤5.2 m/s）或外观+低 SOG（≤3.2 m/s）综合判定。融合规划 JSON 透传 `marine_kind`、`light_pattern`、`day_shape`、`is_fishing`、`nav_status`、`arb_reason`。
- **在线训练闭环与外部服务的接口关系**：云端 Workers 训练闭环吃的是模拟器 `RawPlotGenerator` 生成的带噪/漏报 `kind:'vision_v2'` 点迹（独立 `vrng` 随机源，**不改变雷达/AIS `this.rng` 抽样序列**，CRN 配对保持不变），在 WASM 桥内完成融合与仲裁；真实相机帧则由本外部进程处理，产出的 `vision_obs` 可直接给上游 `VisionFrameV2` 接口，或按目标列表转成 `kind:'vision_v2'` 原始点迹送入桥内 `raw_plots`。
- **用法**：
  ```bash
  # 离线单帧推理（PGM/PPM，纯 stdlib）
  python tools/vision_service/vision_service.py --image frame.ppm --meta-json '{"hfov_deg":50,"cam_height_m":8}'
  # TCP NDJSON 视觉帧服务（5 Hz，供外部感知适配器消费）
  python tools/vision_service/vision_service.py --listen 127.0.0.1:19560 --dir ./frames --hz 5
  ```

### 4. VLM 离线语义 ODD / 复盘 / 场景提案（不进实时控制环）

`scripts/vlm_odd_review.mjs` 为纯 Node 离线脚本，调用 OpenAI 兼容云端 API（GTX 1660 4GB 本机无需也无法实时跑 7B VLM）：

```bash
export VLM_API_BASE="https://your-openai-compatible-endpoint/v1"
export VLM_API_KEY="sk-..."        # 只从环境变量读取，禁止作为 CLI 参数或写入 URL
export VLM_MODEL="your-vlm-model"

# 1) 低频 0.1~0.5 Hz 枚举式语义 ODD 标注（仿真时间间隔采样 + 墙钟最小间隔 + 最大调用预算）
node scripts/vlm_odd_review.mjs odd --input frames.json --hz 0.2 --max-calls 20 --out reports/vlm_odd.jsonl
# 2) 离线回合复盘摘要与基因建议（自动按 GENE_BOUNDS / POLICY_GENE_BOUNDS clamp，未知键/护盾开关丢弃；只落盘不改冠军）
node scripts/vlm_odd_review.mjs review --input episode.json --out reports/vlm_review.json
# 3) 新测试场景提案：默认只生成本地 train-only 预览；显式 --apply 才发送到现有 trainer 的 /api/inject
node scripts/vlm_odd_review.mjs propose --prompt "浓雾中渔区小目标+阵风" --out reports/vlm_props.json
node scripts/vlm_odd_review.mjs propose --prompt "..." --apply --trainer-url https://marine-autonomy-rsi.<子域>.workers.dev
```

- **故障保守回退**：API 超时、HTTP 错误、非 JSON 输出、非法枚举值统一回退为 `{odd_status:'uncertain', recommended_action:'handover_baseline', confidence:0, valid:false}`；`degraded/out_of_odd` 状态若模型误给 `continue_ah` 会被强制改为基线交接。
- **密钥与注入边界**：Key 仅放 `Authorization: Bearer` 请求头，日志与落盘文件统一正则脱敏；提案严格白名单（`FAMILIES`、`ALL_FAULTS`、`jitter/adversarial/crossover`、强度 `[0.1,1]`），只通过现有 trainer `POST /api/inject` 发送白名单参数，由 trainer 保证 train-only `injectQueue` 最多占训练批次 **25%** 槽位；绝不写入 `blind_bench.ts`，也绝不携带 `sealed_blind` 或 `cloud_val_sealed` 标签。

### 5. 协议 v5 测试命令

```bash
node scripts/test_protocol_v5.mjs        # GRU h64、PPO z=0 精确对齐、干预惩罚、捕鱼仲裁 A/B/C 与 CRN 隔离（22 项）
node scripts/test_vision_service.mjs     # 1280 切片召回、夜间灯色分离、IR、许可守卫、TCP 服务与上游 Rust 解析对拍（17 项）
node scripts/test_vlm_odd.mjs            # 本地 mock 云端 API 测 0.1~0.5 Hz 采样、保守回退、基因 clamp、脱敏与 /inject 边界（25 项）
```

### 6. Live3D WebSocket 广播瘦身（修复周期性「连接断开，自动重连」）

根因：Live3D 每帧（10 Hz）都重复附带 `catalog`（21 个完整场景 briefSpec 含多边形顶点，单字段约 **424.5 KB**），单客户端带宽约 **3.4–4.2 MB/s**，浏览器插桩实测连接存活约 **64 s** 后收到 220 MB 流量并以 `code:1006 (wasClean:false)` 异常断开，前端固定 1.5 s 重连，形成「在线 ↔ 断开自动重连」循环。

修复（`src/live3d_do.ts`、`src3d/CloudSupervisorApp.tsx`、`src/rsi/ais_live.ts`）：
- 周期广播节流至约 **5 Hz**；`catalog` 仅在新客户端加入的首帧（单发完整快照）、强制广播（切场景/用户主动控制）或每 60 s 周期刷新时携带，其余帧 `delete frame.catalog`；`live_results` 每 10 帧下发一次；静态几何（`no_go_zones`/`seamarks`）按 `fullGeoTicksLeft` 与每 10 帧补发，前端合并保留上一份静态字段。
- 前端断线重连改为 1.5 s → 8 s 指数退避（稳定在线 >15 s 后重置退避），组件卸载时清理 `reconnectTimer`，避免旧 socket 回调重复拉起连接。
- 顺带修复 `PelyrPoller` 304 边界：缓存船列表为空时不发送 `If-None-Match`（避免空缓存 + 有效 ETag 一直 304 拿到 0 艘船）；有缓存时 HTTP 304（Not Modified）也视为在线（`state:'live'`），不再每轮 304 闪回「等待首次拉取」。
- 复验脚本：`node scripts/soak_ws_stability.mjs https://marine-autonomy-rsi.pages.dev 120`（插桩页面真实 `WebSocket`，断言上线后 0 次 `onclose`、断连徽章 0 秒、首帧含 `catalog`、无页面错误）。实测 120 s 单连接 0 断开，流量从 ~220 MB/64 s 降至约 40–57 MB/120 s（平均 ~0.4–0.5 MB/s，约 7–8 倍下降）。


### 7. 预定航次循迹与碰撞/危险警报修复（3D 实时监督台）

针对反馈「模拟主控船在无序航行、不遵守预定航次指令，碰撞模拟船舶没有任何警报」，定位并修复了以下根因链：

1. **航点与禁航岛屿坐标传参字段名错误（总根因）**：`Live3D.loadScenario` 传给 `nedToWgs84(w, origin)` 的 `origin` 是 `{lat, lon}`，而该函数读取 `origin.lat_deg / origin.lon_deg`，结果所有航点与 `no_go` 多边形都变成 `[null, null]`，被 Rust `parse_pair` 全部丢弃。WASM 内 `brain.waypoints` 为空、`wp_index` 恒为 0、规划器看不到任何陆地。现已改为 `{lat_deg, lon_deg}`。
2. **防搁浅护栏 `landGuard` 算术死锁**：旧实现无障碍时返回 `maxD=90`（低速上限只有 90 m），而触发阈值是 `c0 < 95`（`90 < 95` 恒成立），且候选转角不含 `0°`（最小 `±15°`）→ 从 t=0 起永久满右舵 18.8° 原地转圈。现已改为无障碍返回 `999`、净空触发阈值 `<70 m`、候选转角包含 `0°` 并按航线对齐评分，正常海域护栏介入占比 <5%。
3. **首航点捕获死锁与终点原地盘旋**：上游 `LabBrain` 对 `wp_index == 0` 不计算越过判定，避碰时船停在捕获半径外徘徊；桥内新增 `voyage_wp_capture_m` 捕获后处理（非最终航点进入阈值即递增 `wp_index`，Live3D 传 85 m）。航线终点通过桥新增 `set_route` 指令在保留本船位置的前提下自动切换反向往返航次（`meta.voyage.leg_no` 递增），不再绕终点减速盘旋。
4. **DO 单核 CPU 饱和导致的偶发冻结/WS 握手慢**：真实海图 59 个岸线多边形（约 1540 个顶点）直接传入 Rust `LabBrain` 后，候选航向 rollout 使单次桥 `step` 耗时从 ~1 ms 暴涨至 **~54 ms**（每 tick 225 ms，远超 100 ms 定时周期，CPU 饱和并饿死 WebSocket 握手与广播，也导致本地长仿真测试超时假象）。桥内 `wasm/src/lib.rs` 在 `reset` 时对 `no_go` 做航线走廊过滤（≤1300 m，最多 18 个）与闭合环 Douglas-Peucker 简化（容差 24 m、每多边形 ≤10 顶点、总顶点 ≤180），精确原始多边形仍由 JS 端防搁浅护栏与实体防穿透使用。单次 `step` 降至 **~6 ms**（约 8–9 倍提速）。
5. **碰撞判据与警报展示**：
   - 原判据写死中心距 `rng < 14 m`（而本船 6.5×2.2 m、货船 42×10 m，船体早已重叠仍不算碰撞）。现改为**胶囊体（stadium）船体净距 `shipHullGapM`**：两船中线段最短距离减去半宽之和，`gap ≤ 0.8 m` 计入碰撞，滞回去抖（分离至 `gap > 6 m` 或中心距 >600 m 即从接触集合清除，确保同一船再次碰撞能重新计数与报警）。同时修复了 `buildSnapshot` 中 `last_collision_age_s` 误用未定义变量 `now` 导致首次碰撞帧起广播抛错冻结的隐患。
   - 新增 `meta.live.alarms`（`critical` 碰撞/触礁、`warning` CPA 危险/越界、`info` 护栏）与 `meta.voyage`（航段号、目标 WP、距离、方位、XTE、航线节点）。
   - 前端 `CloudSupervisorApp.tsx` 新增：控制条下方常驻航行/警报横幅（碰撞与触礁红底闪烁紧急警报、分离后保留 30 s 可确认消除、CPA 危险橙色预警条）、Web Audio 双频蜂鸣警报与「警报声」开关（首次点击页面解锁 AudioContext）、右侧顶部「航次指令执行」面板（目标航点、距离、航向差、指令/实际航向、XTE、航线节点进度列表）、碰撞卡片实时显示船体净距并在碰撞时闪烁高亮。
   - 仿真目标船初始生成位置距本船起点 ≥220 m（`src/rsi/chart_source.ts`），避免开局即重叠误报。
6. **回归与验证脚本**：
   - `node scripts/test_live3d_navigation.mjs`：真实 `Live3D` + WASM 桥端到端验证 WP0 捕获推进、护栏不常锁舵、自动折返航段、碰撞 critical 警报/分离复位/再碰撞计数。
   - `node scripts/test_live3d_ui_e2e.mjs`：本地真实 `Live3D` + WebSocket 推送至 Chromium 浏览器 UI 的全链路测试（先 `node scripts/build_supervisor.mjs`），验证浏览器内航点推进、红色闪烁碰撞横幅、碰撞卡片与声音开关、分离消除、0 页面错误。

---

## 协议 v6：生产级度量正本清源与 A/B/C/D 工程扩展（2026-12-28 已上线）

完整实测数据与未完成边界清单见 [`docs/PRODUCTION_READINESS_V6.md`](docs/PRODUCTION_READINESS_V6.md)。

### A. 碰撞/越界真值与配对门控
- 50 Hz OBB（有向包围盒）碰撞与船体越界真值：`hull_contact_steps`、`fence_breach_steps`、`min_hull_signed_clearance_m`；分级船体对船体 CPA；`non_finite_steps` 非有限物理量 fail-closed 保护。
- `geneKey` 混入 `bridge_build_id`；晋升要求 27 个纯航次 `effective_voyage` ≥95%（至少 26/27），3 个故障演练局看 `effective_mission` 并触发 failsafe；滚动 OOD 非劣门控。
- 线上 USV-30 实测（当前冠军基因 + `V6_PERCEPTION`）：纯航次 **27/27（100%）** 有效完成、总有效任务 30/30、`safety_pass` 30/30、OBB 碰撞 0、越界 0；同代码复跑确定性一致、云端与本地 `runEpisode` 逐字段精确一致（`reports/online_v6_usv30_verification.json`）。

### B. ODD / MMG / UKC / 规则场景族 / 回放标定
- `src/rsi/odd_profile.ts`（UKC/风/浪/能见度/定位质量 ODD）、`src/rsi/mmg_model.ts`（标准 prime-II MMG 3-DOF 缩放）、`src/rsi/hull_id.ts`（CSV/JSON 导入、低激励拒绝、留出验证、诚实 `provenance` 标签——合成数据不可标为真实海试辨识）、`src/rsi/sea_lane_gen.ts`（UKC 转禁航与 Rule 9/10/19 三族）、`src/rsi/sensor_replay.ts`（raw_plots/NMEA 回放与 TrackManager 参数网格标定，参考真值绝不送入桥）。
- 内置 MMG 系数为工程先验非实船辨识；回放标定当前使用合成夹具，真实海试 CSV、真实雷达/AIS/NMEA 录制与官方 ECDIS S-57/S-101 海图属于待外部数据项。

### C. 直接策略 `cw[12]` 与多核大规模仿真（重要差距披露）
- 直接学习 `cw[12]`（mode 4/5）有效性检验见 `reports/es_direct_policy_check.json`；多核原生并行仿真输出 Wilson 与 Clopper-Pearson 置信区间及诚实的 `planned/completed` 计数。
- **3,600 局广泛随机场景实测**（`reports/native_random_3600.json`，3,600/3,600 跑完）：**OBB 碰撞 56 局（1.556%，CP95 上界 2.088%）**、越界 9 局、纯航次有效完成 88.89%。**尚未达到 5–10 万局 0 碰撞目标，也不能声称已具备脱离安全员的全自主商用能力。**

### D. 原生船载守护、完整 PolicyBridge 原生闭环与安全案
- **原生链接与线上完全相同的 `PolicyBridge`**：`shipboard`（独立 `[workspace]`，纯 `std`、零 crates.io 第三方依赖）通过 `shipboard/bridge_host` 以 `[lib] path = "../../wasm/src/lib.rs"` 将桥源码原生编译为 `rlib` 链接进守护进程；`native_bridge_reset`/`native_bridge_call` 仅在 `#[cfg(not(target_arch = "wasm32"))]` 编译，**`bridge.wasm` 字节零变化**（md5 均为 `6049d4bf…`）。模型包在 `weights.bin` 之外新增成对 `bridge_reset.json` + `reset_sha256` 常量时间校验；默认 `--policy 1` 直接输出桥内策略 + `TrackManager` + `SimplexShield` + L0 + 桥内自动驾驶仪的 `rudder_deg`/`thrust_pct`（桥 failsafe 发 mode=2，看门狗发并锁存 mode=1；`--policy 0` 保留原 PD 底盘自测律）。心跳在策略计算完成后刷新，策略前向卡死同样触发看门狗。
- 自测实测：10/10 Rust 单测、二进制自测 **22/22** 通过（原生 PolicyBridge 平均前向 **1.284ms**/最大 1.953ms、GRU 已加载；`pol_mode=1` MLP 环 `policy_probe` 前向通过、平均 1.082ms；420ms 阻塞看门狗预算外约 2ms 急停锁存；权重与 `bridge_reset.json` 单字节篡改拒载且正常指令 0 包）。
- **USV-30 全 30 场景外部独立进程 E2E**（`scripts/test_shipboard_policy_bridge.mjs`，报告 `reports/shipboard_policy_bridge_e2e.json`）：Node 端 50 Hz RK4 物理 + `SensorSuite` + `RawPlotGenerator` 仅把 `own` 与原始雷达/AIS/EO 点迹经 UDP 发给 30 个独立 `rsi_shipboard.exe` 进程，回收 `$PMRSI` 闭环——**142s 实时跑完 30/30，OBB 碰撞 0、越界 0、`safety_pass` 30/30、纯航次有效完成 26/27 = 96.3%（≥95% 门控达标）、3 个演练局 `effective_mission` 3/3、看门狗误触发 0**；36,400 次前向加权均值 **1.698ms**（单次最大 17.126ms，非 RTOS OS 尖峰）。同窗口 `pol_mode=1` TinyMLP 神经策略也在船端成功到达终点（20.3m，`safety_pass`）。外部进程级看门狗卡死锁存与策略包篡改拒载测试均通过。唯一与云端同步参考不同的是 `acc_gnss_spoof_blacksea` 终点 77.3m 未进 60m 门（仍 `safety_pass=true`、0 碰撞），如实披露。
- 边界：测试环境为 Windows 非 RTOS + UDP loopback（未接物理 RS-422/IEC 61162/N2K 总线与硬件继电器看门狗），RTOS WCET、HIL 台架与实船海试未完成；船端接入不消除上文 3,600 随机分布 1.556% 碰撞率这一策略泛化差距。
- FMEA 14 项与 Safety Case / ODD 规范：`reports/fmea_matrix.json`、`docs/SAFETY_CASE_AND_FMEA.md`、`docs/ODD_SPEC_AND_REAL_DATA_SPEC.md`。IMO MASS 2026 为非强制实施阶段、2032 为强制规则目标时间表，COLREGs/STCW 等现行义务不豁免。

### v6 测试与线上验证命令
```bash
node scripts/test_protocol_v5.mjs                 # 22 项（含 blind_bench.ts 封存断言）
node scripts/test_trainer_v6_gates.mjs            # 18 项 v6 晋升/迁移/OOD 门控
node scripts/test_protocol_v6_metrics.mjs         # 20 项 OBB/NaN 守卫/SHA-256/FMEA
node scripts/test_phase_b_odd_mmg_ukc.mjs         # 45 项 ODD/MMG/UKC/场景族/回放标定
node scripts/verify_online_v6.mjs                 # 线上 USV-30 30 局 + 确定性 + 云地一致性
(cd shipboard && cargo test --offline)            # 船载守护 Rust 单测（10/10）
(cd shipboard && target/release/rsi_shipboard selftest --out ../reports/shipboard_selftest.json)  # 22/22 原生自测
node scripts/test_shipboard_policy_bridge.mjs --set usv30  # USV-30 全 30 外部 shipboard 进程原生 PolicyBridge 闭环 E2E
```
