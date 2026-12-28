# 生产级可用性评估报告（协议 v6 · 2026-12-28 实测版）

> 本报告结论全部基于本地与生产云端**实际执行结果**。未跑完的规模、未接入的真实海试数据、未做的 HIL/实船验证均明确标注为未完成或待验证，绝不外推、不虚报。
>
> **一句话结论**：A/B/C/D 的软件工程链路已全部落地、测试并上线；固定基准 USV-30 与线上基准已达标，但**当前系统尚不满足「广泛随机环境下 0 碰撞 / 5–10 万局验证 / 可脱离安全员实船商业运营」的生产级目标**——3,600 局广泛随机场景实测出现 56 局 OBB 船体碰撞（1.556%）。

---

## 1. 工程红线核查（全部通过）

| 红线项 | 核查方式与结果 |
| --- | --- |
| 上游原 Rust `marine-autonomy` 零修改 | 只读引用；`wasm/` 独立桥 crate 通过 `path` 引用上游 crate，不改上游 `src` / `Cargo.toml` |
| 外部原始 USV Sim Lab 目录零修改 | 只读引用其 `physics.ts / sensors.ts / scenarios.ts` 与 Vite/React 构建链，0 文件修改 |
| 自有仓库内 `src/rsi/blind_bench.ts` 封存 | `git diff -- src/rsi/blind_bench.ts` = 0 行；`test_protocol_v5.mjs` 封存断言 22/22 通过 |
| 反作弊：决策层只用感知融合航迹 | 回放工具 `reference_truth` 仅在内存离线配对打分，绝不送入桥 `step`；`sim.targets` 真值只进评估器与 `onStep` |
| `bridge.wasm` 离线可复现编译 | `cargo build --release --target wasm32-unknown-unknown --offline` 产物与 `src/bridge.wasm` md5 一致（`6049d4bf0d3d5b3a0c4fa4e6249c441f`） |

---

## 2. 今日两项线上故障的根因与修复（已上线并浏览器实测）

### 2.1 用户反馈「连接失败：Failed to fetch」
- **线上服务本身未宕机**：干净浏览器直接打开 `https://marine-autonomy-rsi.pages.dev/` 能连上（当时 DO 忙于训练分片，`/api/status` 墙钟约 4.4–6.3s）。
- **复现出两条精确触发路径**（均报 `连接失败：Failed to fetch`）：
  1. 浏览器 `localStorage.lab_api_base` 残留了旧配置的 `https://...workers.dev` 直连地址——本机/用户代理到 `*.workers.dev` 隧道不可达（`ERR_TUNNEL_CONNECTION_FAILED`），而旧逻辑里 `localStorage` 优先级高于 `config.js` 默认同源网关；且「连接」按钮在输入框清空时不删除旧 `localStorage`。
  2. 直接双击本地 `pages/index.html`（`file://` 协议），`fetch('/api/status')` 相对地址失效。
- **并发加剧因素**：`app.js` 末尾重复注册了两次 `refreshStatus()` 与 `setInterval(2500)`，当 DO 单次响应耗时 6s 时请求不断叠加并发排队，越排越慢。
- **修复内容**：
  - 前端 `api()` 候选链自动回退（显式配置 → 同源 Pages 网关 → `https://marine-autonomy-rsi.pages.dev` CORS 网关），网络错误/超时/非 JSON 自动切换；一旦回退成功自动改写或清除 `localStorage.lab_api_base` 并同步输入框。
  - `file://` 打开时默认直连带 `Access-Control-Allow-Origin: *` 的 Pages 网关；请求带 `AbortController` 超时（状态 35s、预览 120s）。
  - 「连接」按钮在留空时正确 `removeItem`；状态轮询改为单次自调度 `setTimeout` 链并带 `statusInFlight` 防重叠守卫。
  - Pages Function `/api/*` 本地即时处理 `OPTIONS` 204 预检（不再回源排队），上游异常返回 JSON 502 而非未捕获错误页。
- **线上 Chromium 实测**（无头浏览器真实访问生产域名）：
  - 干净浏览器：`云端在线（同源网关）`、0 页面异常。
  - 预置旧 `workers.dev` `localStorage`：17.6s 内自动回退同源并清除旧缓存，`stored=null`、`云端在线`。
  - `file://` 本地双击打开：6.3s 自动指向 Pages 网关，`云端在线`、0 页面异常。

### 2.2 `/api/preview` 间歇/集中 Error 1102（`Worker exceeded resource limits`）
- **根因**：本账号为 **Cloudflare Workers Free 套餐**（API 明确拒绝 `[limits] cpu_ms`，错误码 `100328`：CPU limits are not supported for the Free plan）。无状态 Worker 对连续不中断的同步 CPU 突发有严格抢占限制：单次 110s 仿真约 1.2s CPU 或 `compare:true` 两局约 2.4s CPU 连续执行时，会被 Cloudflare 以 Error 1102 强制终止。压测期间同一 Worker 热实例累积执行后失败率显著升高，且每次请求原先都会 `await doStub.fetch('/status')` 在繁忙训练 DO 后排队 6–10s 并同时创建两套 WASM 桥实例，加重了隔离区驻留压力。
- **修复架构**：
  - 在 `RsiTrainer.fetch` 的 `loadMeta()` **之前**新增无状态路由 `/preview-episodes`：只跑 `runEpisode` 并返回结果，**绝不调用 `loadMeta`/`saveMeta`/`setAlarm`，不读写训练状态**。
  - `/api/preview` 把仿真转发到**独立的预览 DO 实例名** `idFromName('preview-episode-runner')`：与训练主实例 `global-rsi-trainer` 处于不同 DO 实例，**不在训练 11s 分片后排队，也不干扰训练进度**，同时享受 Durable Object 的高 CPU 预算（训练 DO 本身已稳定跑 11s 分片）。`runEpisode` 完全同步、内部无 `await`，复用 `this.getBridge()` 热实例不会跨局交错（本地已验证同一桥连跑两局后第三局与全新实例逐位一致）。
  - 冠军参数加 60s 隔离区缓存；读取训练 DO `/status` 加 4s `AbortSignal` 超时，超时且无缓存返回干净的 JSON 503 `{ retryable:true }`（前端自动重试/回退）；`/preview-record` 后台写入加 `.catch` 兜底。
- **验证**：修改后连续 10 次完整预览（5 次 `compare:false` + 5 次 `compare:true`）**10/10 HTTP 200**；Chromium 真实点击线上「⚡ 立即云端试跑并对比轨迹」按钮成功返回 v6 OBB 对比表、0 页面异常。

### 2.3 清除迁移前旧口径 USV-30 残留值
- 迁移块原先漏清了 `usv30Last`，导致线上 `/status` 仍挂着 v5 旧摘要（`final_wp_reached: 14`）误导 KPI。
- 已在迁移块中清空 `usv30Last` 并增加通用守卫：凡缺少 `voyage_eligible` 字段的非 v6 `usv30Last` 一律视为无效。当前线上 DO 尚未完成协议 v6 后的首个 `usv30` 阶段（报告生成时处于 `gen 13 / blind 密封盲测初赛 15/60`），前端如实显示「待抽检：协议 v6 首轮 USV-30 硬门控尚未完成（不展示迁移前旧口径数值）」。

---

## 3. 阶段 A：碰撞/越界真值与门控（软件已落地，基准已达标）

- **50 Hz OBB 真值**（`src/rsi/hull_metrics.ts`、`evaluator.ts`）：
  - 每 0.02s 物理步计算本船与所有目标的有向包围盒（OBB）重叠/有向净距，输出 `hull_contact_steps`、`min_hull_gap_m`、`min_hull_signed_clearance_m`；越界判定改为船体 OBB 与禁航多边形相交，输出 `fence_breach_steps`。
  - 强制物理测试（不可规避工况）：本船 240m 宽浮桥横挡实测 `hull_contact_steps=164`（3.28s 接触）、最小带符号净距 `-3.52m`、`safety_pass=false`；船首压禁航条带实测 `fence_breach_steps=515`（10.3s 越界），而传统中心点判据 `center_fence_steps=0`——证明角点压线只有 OBB 能完整捕获。
  - **NaN 数值发散 fail-closed 保护**：测试中发现缺少环境参数（如 `wave_period_s`）会导致物理量 NaN，而旧逻辑下 NaN 比较恒 false，会静默得出「0 碰撞 0 越界」！现已每拍检查有限性，累计 `non_finite_steps > 0` 强制 `safety_pass=false` 并写入失败码 `non_finite_dynamics`（有专项回归断言）。
- **分级船体 CPA**、**`bridge_build_id` 混入 `geneKey`**（桥代码变化自动失效旧冠军缓存）、**有效航次 ≥95% 硬门控**（27 个纯航次至少 26 个 `effective_voyage`）、**反停船低速占比惩罚**、**晋升前滚动 OOD 非劣门控**全部就位。
- **USV-30 实测结果**：
  - 离线 5 噪声偏移组（`reports/usv30_v6_seed_5noise.json`，`planned=150 / completed=150 / partial=false`）：
    - OBB 船体碰撞 **0/150**（CP95 上界 1.977%）、OBB 越界 **0/150**；
    - 纯航次有效航次 **131/135 = 97.04%**（单噪声种子偏移 0 为 **27/27 = 100%**，其余 4 组均为 26/27 = 96.3%，均 ≥95%）；`effective_mission` 146/150。
    - 诚实边界：150 局中有 1 局分级 CPA 裕度为 -2.23 m 导致 `safety_pass` 为 149/150（99.33%），未为好看放宽判据。
  - **线上生产实测**（`reports/online_v6_usv30_verification.json`，脚本 `node scripts/verify_online_v6.mjs`，通过 Pages `/api/preview` + 云端当前冠军 `pol_mode:0, shield_min_cpa_m:35` + `V6_PERCEPTION`）：
    - 30/30 局同属同一冠军基因；**27 个纯航次 `effective_voyage` 27/27 = 100%**；3 个应急演练局（断链、全船失电、多传感黑屏）全部触发有效 failsafe 且 `effective_mission=true`，故总 `effective_mission` **30/30**、`safety_pass` **30/30**；OBB 碰撞 0、越界 0、非有限步 0。
    - **同代码配对一致性**：4 个代表场景在线重复连跑两次及与首轮对比，9 项指标全部完全一致（4/4）；**云端 Worker/DO 与本地 Node 使用同一 `bridge.wasm` 同基因同感知跑 `runEpisode`，3 个场景全部关键指标逐字段精确相等**（`reward` 等数值完全一致）。
  - 线上 DO 自身状态机也已通过 v5→v6 自动迁移：`protocol_version=6`、桥构建号正确、`V6_PERCEPTION(gate=70m, confirm_hits=3, coast=6.5s)`、`policy_summary.controller_stack` 已动态对齐为 `gate70m/confirm3/coast6.5s`，`running=true`、`last_error=null` 持续迭代。

---

## 4. 阶段 B：ODD / MMG / UKC / 规则场景族 / 回放标定（软件完成，真实数据待外部）

- **ODD 配置**（`src/rsi/odd_profile.ts`）：风速、浪高、能见度、定位质量、UKC（绝对 ≥0.8m 且比值 ≥1.2，含 `1e-9` 浮点容差防 `2.8-2.0` 误判）与监督要求显式定义。
- **MMG 3-DOF 与水动力辨识**（`src/rsi/mmg_model.ts`、`hull_id.ts`）：
  - 修正了 prime system II 无因次力/力矩基准缩放（旧缩放横摆阻尼放大约 55 倍）。修正后 L30/L55/L80 回转直径约 4.72L / 4.51L / 4.43L，一阶 Nomoto 合成 Z 形拟合 `T` 为 1.91 / 3.46 / 4.85 s（随船长单调递增），留出验证 `skill_vs_train_mean_r ≈ 0.99`。
  - 支持外部 CSV/JSON 操纵性数据导入、低激励拒绝（`identifiability_ok=false`）与递归最小二乘（RLS）在线估计；`provenance` 标签严格区分 `synthetic_fixture` / `external_csv` / `ship_trial`，合成数据**永远无法**被标成真实海试辨识（有单测断言）。
  - 诚实边界：内置系数仍是 `engineering_mmg_scaling_prior_not_real_ship_identified` 工程先验，**不是实船辨识值**。
- **UKC → 禁航与 Rule 9/10/19 场景族**（`src/rsi/sea_lane_gen.ts`）：24/24 结构公平性检查通过；水深边界修正改为无递归夹紧计算。实跑 B1（UKC）与 B3（Rule 19 浓雾）`safety_pass=true` 且规则引用正确；**B2（Rule 10 分道通航种子 22）最小船体净距 8.5m、分级 CPA 裕度 -12.65m 被评估器如实判 `safety_pass=false`**，未改判据粉饰。
- **雷达/AIS/NMEA 回放与感知标定**（`src/rsi/sensor_replay.ts`）：raw_plots 与 nmea 双链回放、参数网格标定（正确选回 `confirm_hits=3, gate_m=70`）；合成夹具下航迹连续率 0.9834、9 次单帧海杂波虚警产生 0 个确认虚警簇、首次确认延迟均值 1.333s。**当前回放输入均为合成夹具（标签如实标注），尚未导入真实雷达/AIS/NMEA 录制文件或 ECDIS S-57/S-101 官方海图**。
- 测试：`node scripts/test_phase_b_odd_mmg_ukc.mjs` **45/45 通过**。

---

## 5. 阶段 C：策略自由度扩展与大规模原生仿真（软件完成；大规模随机结果未达标，如实披露）

- **直接策略系数 `cw[12]` 学习检验**（`reports/es_direct_policy_check.json`）：跳出原 12 维代价权重子空间直接优化 mode 4（候选打分器 `cw[12]`）与 mode 5（有界航向/航速策略 `cw[12]`），配合 SimplexShield / L0 兜底。小样本留出检验：mode 5 留出净收益 **+25.19**（正增益），mode 4 小样本留出出现退化——说明更大规模训练有效，但不能凭训练集增益就认定泛化。PPO 预训练原点沿用已有 `ppoOriginPolicyFields()` 与桥内预训练 GRU，**没有虚构新做的大规模离线行为克隆**。
- **多核原生并行仿真**（`scripts/native_parallel_sim.mjs`）：支持 worker 并发、`planned_episodes` 与 `completed_episodes` 精确区分（`partial` 标志）、Wilson 95% CI 与 Clopper-Pearson 95% 上界。
- **3,600 局广泛随机场景正式结果**（`reports/native_random_3600.json`，强度 0.25–0.65，8 worker，计划 3,600 / 完成 3,600，`partial=false`，净墙钟 1,604.1s，吞吐 2.244 局/s）：
  - **OBB 船体碰撞 56/3600 = 1.556%**（Wilson 95% CI **1.20%–2.01%**，Clopper-Pearson 95% 上界 **2.088%**）；
  - OBB 越界 **9/3600 = 0.25%**；`safety_pass` **3320/3600 = 92.22%**；分级 CPA 通过 3336/3600 = 92.67%；
  - 纯航次有效航次 **3151/3545 = 88.89%**（Wilson 95% CI 87.81%–89.88%）；`effective_mission` 3203/3600 = 88.97%；平均低速占比 1.2%。
- **关键差距结论**：
  1. USV-30 固定 30 场景上的 0 碰撞与 97–100% 有效航次**没有泛化到广泛随机场景分布**（随机分布下 `R9_mmg_mismatch` 失配族最小船体净距仅 2.7m 并发生擦碰等）。
  2. 距离用户目标「≥5–10 万局 0 碰撞」：实际只跑了 **3,600 局（目标的 3.6%–7.2%）**，且实测碰撞率下外推到 10 万局预期会有约 1,500 局碰撞，**绝非 0 碰撞**。把 CP95 上界压到 0.1% 以下也远不能靠这 3,600 局达成。

---

## 6. 阶段 D：原生船载守护、完整 PolicyBridge 原生闭环、模型包校验、FMEA 与安全案（软件与本地实测完成，HIL/实船待做）

### 6.1 `shipboard` 已原生链接与云端完全相同的 `PolicyBridge` 代码（2026-12-28 完成）

- **解决「船载端不跑训练策略，训练与执行脱节」短板**：`shipboard` 不再是原先单纯的权重参数化 PD 测试控制律（原 PD 律仅保留为 `--policy 0` 的安全底盘自测模式），而是把与线上 `bridge.wasm` **同一份源码** `wasm/src/lib.rs`（含 `PolicyBridge`、策略候选/MLP/GRU 前向、`TrackManager` 融合、`SimplexShield`、L0 禁航船体保护、终端包络与桥内航向/速度自动驾驶仪）**原生编译链接进 `rsi_shipboard.exe` 进程内闭环执行**。
- **实现方式（不改动 wasm 二进制、不改上游 crate 元数据）**：
  - 独立包装 crate `shipboard/bridge_host`（`bridge_native_host`）：以 `[lib] path = "../../wasm/src/lib.rs"` 把桥 `lib.rs` 直接作为 crate root 原生编译为 `rlib`（因此 `wasm/Cargo.toml` 无需加 `rlib`、crate 元数据哈希不变），并以 path 依赖只读链接 `marine-autonomy`；全链路 **纯 `std`、零 crates.io 第三方依赖**。
  - `wasm/src/lib.rs` 末尾仅新增带 `#[cfg(not(target_arch = "wasm32"))]` 的 `native_bridge_reset` / `native_bridge_call`（`OnceLock<Mutex<()>>` 串行保护内部状态，共用 `dispatch_line`）。原生调用走 `dispatch_line` 不经过固定输入缓冲上限。已重编 `wasm32-unknown-unknown` 验证 `marine_wasm_bridge.wasm` 与 `src/bridge.wasm` **md5 精确一致：`6049d4bf0d3d5b3a0c4fa4e6249c441f`**。
  - 模型包新增成对 `reset_file=bridge_reset.json` + `reset_sha256`（SHA-256 常量时间校验），包内保存完整 reset 配置（训练基因产出的 `policyBlockFromGene`、`fullLabConfig` 参数、`V6_PERCEPTION`、航线与禁航区）。闭环启动前先验哈希再 `native_bridge_reset`（`ok:false` 或缺字段一律拒载闭环、只发 mode=1 急停）。
  - 控制回路：守护硬节拍 20 Hz，默认每 2 拍（10 Hz，`dt_s=0.1`）执行一次桥策略前向并取 `rudder_deg`/`thrust_pct` 经 `$PMRSI`（mode=0）输出；桥 `failsafe` 输出 mode=2（舵 0、推力 0），外部看门狗触发输出并锁存 mode=1（舵 0、推力 0）。**心跳 `last_hb` 在策略前向计算完成后才刷新**（记录完成时刻墙钟），因此神经网络前向阻塞同样会被看门狗抓停。
  - 输入总线支持两类：UDP JSON `ship_obs`（本船导航 + 原始 `raw_plots` / `observations` + `link_ok` + `visibility_nm`，UDP 缓冲 64 KiB）或 NMEA RMC/HDT + **新增 RSA 舵角反馈（`$PMRSA`）**。调试中发现 NMEA-only 陪练最初不发舵角反馈，桥内自动驾驶仪舵机速率限制器读到舵角恒 0 导致转向过慢——补齐真实舵机 22°/s 限速与 RSA 反馈后闭环收敛正常（这本身验证了桥内物理速率限制器逻辑确实在船端生效）。

### 6.2 守护二进制自测与 USV-30 外部进程端到端实测结果

- **`cargo test --offline` 10/10 通过、`cargo build --release --offline` 0 warning、二进制 `selftest` 22/22 通过**（`reports/shipboard_selftest.json`，退出码 0）：
  - 健康 20 Hz PD 底盘环 15 s：平均周期 50.001ms、p99 50.5ms、最大 50.561ms、超期 0；UDP NMEA 闭环正常。
  - 人为注入 **420ms** 控制线程阻塞（预算 120ms）：独立看门狗在预算外 **2ms** 触发 mode=1 急停并锁存，恢复后 0 条 mode=0 指令，`emergency_thrust_nonzero=0`，如实记录 max interval 420.665ms 与 1 次超期。
  - 篡改 `weights.bin` 1 字节、篡改 `bridge_reset.json` 1 字节：均拒绝闭环，`normal_mode_cmd_sent=0`，只发应急包。
  - **原生 PolicyBridge（mode 0 冠军配置 + GRU）自测环**：120 次策略前向，平均 **1.284ms**、最大 **1.953ms**，`gru_loaded=true` 且 120/120 拍 `gru_enabled=true`，航向从初始 40° 向正北航点收敛到 **15.32°**，0 看门狗误触发。
  - **原生 PPO TinyMLP 神经策略（`pol_mode=1`，非零 `z`）自测环**：`policy_probe` 直接前向校验通过，40 次策略前向平均 **1.082ms**、最大 **1.448ms**，正常闭环指令发出且看门狗未触发。
- **USV-30 全 30 场景外部独立 `shipboard` 进程端到端闭环**（`node scripts/test_shipboard_policy_bridge.mjs --set usv30`，报告 `reports/shipboard_policy_bridge_e2e.json`）：
  - **真实跨进程架构**：Node 端以 50 Hz RK4 推进 USV Sim Lab 物理 + `SensorSuite` + `RawPlotGenerator`（雷达/AIS/EO 原始点迹，带漏报/虚警/延迟/遮挡），每 0.1s 以 UDP `ship_obs` 发送**仅本船导航与原始点迹**给 30 个独立启动的 `rsi_shipboard.exe` 进程；守护进程内跑原生 `PolicyBridge` + `TrackManager` + `SimplexShield` + L0 + 自动驾驶仪，再经 UDP `$PMRSI` 返回舵角/推力指令（另有只读 `policy_telemetry` 供 VDR/离线打分）。决策层**绝不接触 `targets` 真值**（真值仅用于合成物理传感器信号与事后 50 Hz OBB 离线打分）。所有模型包在启动前预打包完成，避免串行打包挤占 2s 传感器看门狗启动窗口。
  - **30 个并发进程在 142.0s 实时墙钟内全部跑完（30/30 `completed`）**，`bridge_build_id` 全部为 `bridge-v6-20261228-l0hull-cpa-ap9-final-default`（与线上完全一致）：
    - **纯航次有效航次 `effective_voyage` = 26/27 = 96.30%**（在原生船载端跨过 ≥95% 生产门控；对比云端同步 WASM 为 27/27，`effective_voyage` 一致 29/30、`safety_pass` 一致 30/30）；
    - **3/3 故障演练局 `effective_mission` 全部达标**（`fault_link_loss`、`acc_dali_blackout_bridge`、`fault_multi_sensor_blackout` 均触发 failsafe 且安全通过；它们按 v6 规则不计入纯航次分母）；
    - **OBB 船体碰撞 0 局（0 碰撞步）、OBB 禁航越界 0 局（0 越界步）、`non_finite` 0 局、`safety_pass` 30/30、看门狗误触发 0 次、NMEA 校验错 0、`$PMRSI` 校验错 0、遥测序号倒退 0**；
    - **策略前向实测耗时（36,400 次前向）**：全部 30 进程加权平均 **1.698ms/次**，单次最大 **17.126ms**（OS 调度尖峰，仍低于 50ms 控制拍预算）；20Hz 守护环最大 p99 间隔 **50.698ms**，最大单拍工作耗时 38.275ms，总超期 1 拍（非 RTOS Windows 上如实披露）；
    - **唯一与云端不同的纯航次**：索引 21 `acc_gnss_spoof_blacksea`（GNSS 欺骗防御工况），船端终点距目标 **77.3m**（<60m 才算到达，末段船速降至 0.51m/s），云端同步基线为 27.0m。该差异来自 UDP 实时传输的采样相位/指令保持时延与同步内存 WASM 调用不同；该船仍保持 **0 碰撞、0 越界、`safety_pass=true`**，我们如实保留而不删改场景。
    - **同窗口并发的神经策略 `pol_mode=1`（PPO-base + 冠军 `z` 向量 TinyMLP 前向 + GRU + SimplexShield）**：`colregs_head_on` 执行 1,075 次前向，平均 **1.462ms**、最大 **3.666ms**，`policy_mlp_probe_ok=true`、`safety_pass=true`、成功到达终点（距终点 **20.3m**），证明神经 MLP 权重前向本身也在船端实时闭环工作。
  - **外部进程级安全验证**：PolicyBridge 模式下注入 420ms 控制线程卡死 → 看门狗在 120ms 预算外 **3ms** 急停并锁存，外部陪练收到 103 条 mode=1（推力 0）且之后 mode=0 指令 **0** 条；篡改策略 `bridge_reset.json` 1 字节 → 独立进程退出码 2 拒绝闭环、正常指令 0 条、线上仅见 mode=1 急停包。三项 E2E 附加测试与 USV-30 完整流程退出码 **0**。
- **安全工程文档与 FMEA**：
  - `reports/fmea_matrix.json`：14 项失效模式，全部经脚本核验 `initial_rpn === S*O*D`。明确写明软件无法兜底的项目（如 FMEA-13 执行器本体失效只能靠硬件冗余/机械急停）。
  - `docs/SAFETY_CASE_AND_FMEA.md`、`docs/ODD_SPEC_AND_REAL_DATA_SPEC.md`：GSN 式安全声明分解、L0 硬件 → shipboard → SimplexShield → 策略分层、CP95 统计常识、实船试验数据规范（本次已同步原生 PolicyBridge 集成事实与证据数据）。
- **明确边界（未做项绝不虚报）**：
  - 原生接入解决的是「训练出的策略栈在船端守护进程里真正执行并受哈希/看门狗约束」，**不会自动治愈策略在广泛随机分布上的泛化碰撞率**（上文 3,600 随机局 56 次碰撞 1.556% 仍是策略训练本身未达标项）。
  - 看门狗、闭环与节拍数据来自 **Windows 非实时 OS + UDP loopback**，不是实时操作系统（RTOS）或船载嵌入式控制器；未接物理 RS-422 / IEC 61162 / NMEA-2000 总线、未做双通道硬件看门狗继电器、HIL 台架与实船海试均**未完成**。

---

## 7. 法规与认证不可替代边界

- **IMO MASS 法规时间表**：IMO 海上自主水面船舶（MASS）法规非强制实施阶段面向 **2026 年**（后续相关规则推进以 IMO 正式文件为准），强制性 MASS 规则目标时间表为 **2032 年**。即便在过渡期内，船舶仍需满足适用的 **SOLAS / COLREGs / STCW / MARPOL** 等现行国际公约要求，自主系统不能豁免避碰责任或最低配员/值班要求。
- **责任与安全员**：在当前软件成熟度下（尤其广泛随机碰撞率 1.556%、无船级社审图认证、无 HIL 与实船测试证据），**必须保留合格船员监督、人工接管链路与独立硬件 L0 急停**；任何「无需安全员的全自主商业航运」表述在本阶段均不成立。
- **船级社与主管机关**：实船商用前须完成船级社原理认可（AiP）/入级审图、型式认可、FAT/SAT、HIL 故障注入验证及主管机关批准的海上试航与法定检验。

---

## 8. 测试与验证命令汇总

| 验证项 | 命令 | 结果 |
| --- | --- | --- |
| 协议 v5 封存与桥契约 | `node scripts/test_protocol_v5.mjs` | 22/22 通过（含 `blind_bench.ts` 零 diff） |
| 训练器 v6 门控与迁移 | `node scripts/test_trainer_v6_gates.mjs` | 18/18 通过 |
| v6 OBB 度量 / NaN 守卫 / SHA-256 / FMEA | `node scripts/test_protocol_v6_metrics.mjs` | 20/20 通过 |
| 阶段 B（ODD/MMG/UKC/场景族/回放标定） | `node scripts/test_phase_b_odd_mmg_ukc.mjs` | 45/45 通过 |
| 船载守护 Rust 单测与自测 | `cd shipboard && cargo test --offline` / `target/release/rsi_shipboard.exe selftest` | 10/10 单测；22/22 自测（含原生 PolicyBridge 与 MLP 环） |
| 原生 PolicyBridge 外部进程 USV-30 E2E | `node scripts/test_shipboard_policy_bridge.mjs --set usv30` | 30/30 跑完，碰撞/越界 0，纯航次 26/27（96.3%），演练 3/3，策略前向均值 1.698ms；看门狗与篡改 E2E 均通过 |
| 离线 USV-30 5 噪声原生并行 | `scripts/native_parallel_sim.mjs --mode usv30` | 150/150 完成，碰撞 0、纯航次 97.04% |
| 线上 USV-30 / 确定性 / 云地一致性 | `node scripts/verify_online_v6.mjs` | 27/27 纯航次有效、确定性 4/4、云地 3/3 精确一致 |
| 离线随机分布泛化 | `scripts/native_parallel_sim.mjs --mode random --episodes 3600 ...` | 3,600/3,600 完成，**碰撞 56 局（1.556%）未达标** |

---

## 9. 若要继续逼近「生产级」，后续必须完成的硬路径

1. **针对广泛随机碰撞的机理归因与再训练**：从 3,600 局随机碰撞样例（尤其 `R9_mmg_mismatch`、`R2_colregs_single`）中提取硬例分布，扩大 `cw[12]`/候选策略训练规模与域随机化覆盖（船长 MMG 失配、传感器噪声/虚警/漏警联合分布），先在不降有效航次门控的前提下把随机分布碰撞率降到接近 0，再跑 ≥5–10 万局 0 碰撞正式验收并报告 CP95 上界。
2. **原生 `shipboard` 迁移至目标船载硬件与 HIL**：`PolicyBridge`（含 GRU/MLP、TrackManager、SimplexShield、L0 与桥内自动驾驶仪）已原生链接进守护进程并完成 USV-30 全 30 场景外部进程 E2E（纯航次 96.3%、0 碰撞/0 越界）；下一步是在目标 RTOS / PREEMPT_RT 船载控制器上做 WCET 与最坏抖动验证、接入物理 RS-422/N2K 总线与双通道硬件看门狗继电器、完成 HIL 故障注入矩阵。
3. **真实数据闭环**：导入实船 Z 形/回转试验 CSV 做留出辨识并替换先验 `provenance`；导入真实雷达点迹/AIS/NMEA 录制文件回放标定 TrackManager 参数；接入官方 ECDIS S-57/S-101 海图水深并做船级社认可的数据源合规审查。
4. **云套餐与容量规划**：当前 Cloudflare Free 套餐对无状态 Worker CPU 突发极敏感，虽已用独立预览 DO 绕过，长期正式商用服务应升级 Workers Paid 并按需设置 `cpu_ms`、将训练/评估负载拆分至多实例队列。
