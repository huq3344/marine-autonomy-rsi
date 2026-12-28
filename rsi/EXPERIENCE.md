# Rust marine-autonomy × USV Sim Lab 云端 RSI 训练经验总结

> 自动维护于 Cloudflare Durable Objects 持续自迭代闭环。更新时间：2026-12-28T03:46:58.948Z
> 当前完成代数：**第 12 代**；累计仿真评测：**27248 局**（物理仿真时长约 **1029.1 小时**）。
> 在线仓库：https://github.com/huq3344/marine-autonomy-rsi（每次晋升或手动同步自动原子提交）。

## 当前冠军 LabConfig 参数（协议 v4：原始点迹 TrackManager 融合 + 策略代价 ES + SimplexShield 安全盾）

| 参数 | 中文含义 | 当前值 |
| --- | --- | --- |
| `xte_lead_m` | XTE前视修正距离 | 101.747 |
| `xte_max_corr_deg` | XTE最大航向修正角 | 36 |
| `rule_side_penalty` | 规则转向侧偏好惩罚 | 35.02 |
| `heading_kp` | 航向比例增益 | 2.351 |
| `thrust_kp` | 推力比例增益 | 33.126 |
| `nogo_guard_m` | 禁航区保护距离 | 23.615 |
| `clearance_pref_m` | 偏好净距 | 80.404 |
| `wp_capture_m` | 航点捕获半径 | 34.975 |
| `wp_pass_margin_m` | 过航点裕度 | 8.764 |
| `loiter_enter_m` | 末段减速进入距离 | 56.173 |
| `loiter_min_spd_m` | 末段最小泊位速度 | 12.994 |
| `loiter_gain` | 末段减速增益 | 0.137 |
| `final_direct_bearing_m` | 末点直指方位半径 | 66.352 |
| `safe_radius_m` | 安全保护半径 | 150 |
| `cpa_horizon_s` | CPA预测时间窗 | 60 |
| `thrust_base_pct` | 基础巡航推力百分比 | 76 |

### 学习策略与安全盾（pol_mode: PolicyModel 代价权重网络，SimplexShield 硬保护开启）
- 代价权重乘子 [j_clear, j_track, j_prog, j_smooth]：`1, 1, 1, 1`
- 策略子空间坐标 z L2 范数：0.000
- SimplexShield：`shield_min_cpa_m=45`、`shield_hold_ms=8000`、候选重规划间隔 `pol_replan_every=2` 控制周期

## 最新 USV-30 基准（晋升硬门槛：safety / strict / 末航点到达均不得下降）
- safety_pass: **30/30**，strict_all: **30/30**，strict_goal: **14/30**，末航点到达: **14/30**，碰撞局数: **0**，越界局数: **0**。

## 方法论与反过拟合纪律

- **决策内核同源**：Rust `marine-autonomy` 编译为 `wasm32-unknown-unknown`（零外部依赖、纯 `std`），在 Worker/DO 内调用与 TCP 服务完全相同的 `handle_message_state` NDJSON 接口（本机已做 302 条报文逐字节一致验证）。
- **协议 v4 原始点迹感知融合链**：雷达极坐标点迹（含 SNR 漏报、非相关海杂波虚警、2.1s 扫描周期、0.35s 延迟、岛礁与大型船舶上层建筑遮挡）、视觉 ±58° 视场角检测与 AIS 周期广播（含丢包/沉默/MMSI 跳变）→ Rust `TrackManager` 多源关联滤波 + 非 AIS 航迹滑窗测速 + 航位推算 → 策略与安全盾。决策层不再直接看到目标列表；20% 训练槽位注入 12m/18m/26m 回转试验辨识船型参数做跨船型鲁棒训练，盲测与 USV-30 固定 6.5m 基准船型。
- **共同随机数锦标赛**：同代所有候选基因在完全相同的场景批次与传感器种子上比拼，消除抽样噪声。
- **协议 v2 固定密封盲测与统计晋升**：训练集（每代新采样+硬例变异+USV-30 末航点瓶颈专项）→ 固定 200 局密封盲测集（现任冠军逐局结果缓存，挑战者与现任在完全相同考题上配对）→ 统计预筛（安全不降 + bootstrap 95% CI 下界>0 或净增到港≥3 且族安全零退化）→ USV-30 硬门槛（safety/strict/末航点到达均不得下降），杜绝小样本噪声换冠军。
- **持续自适应**：晋升收缩扰动尺度、连续拒绝放大扰动尺度、短板场景族课程加权、硬例档案对抗变异。

## 历代自动经验记录（最新在前）

### 手动 AI 注入 4 个场景（族：随机混合，模式：adversarial，强度 0.55）

- 时间：`2026-12-28T02:24:36.291Z` ｜ 类型：`inject` ｜ 标签：`inject`
- 已加入待训练注入队列（当前队列 4 例，下代训练批次自动混入最多 25% 槽位并参与硬例档案演化）。场景 ID：inj-R7_adversarial_turn-38932096, inj-R5_fishing_farm-25808617, inj-R5_fishing_farm-48381295, inj-R1_track_env-49384375。

### 协议升级 v5（第四步）：GRU(h64) 轨迹预测进候选/护盾 + 本地 PPO 预训种子 + ES 子空间精调 + 护盾干预小惩罚

- 时间：`2026-12-28T01:35:08.708Z` ｜ 类型：`system` ｜ 标签：`protocol-v5`
- WASM 桥内嵌离线训练的 64 隐层三模态 GRU（w/τ/vscale 物理先验解码）并赋给 LabBrain.predictor，桥内以固定 NED 系 2.000s 重采样目标运动学历史，使 eval_candidate_batch 候选推演与 SimplexShield 均消费 GRU 预测路径（替代纯恒速外推）。策略网络以本地 PPO 预训权重 policy_weight_ppo.best.txt 为精确 z=0 基座做子空间 ES 免梯度精调；适应度新增每次护盾干预扣 4 分（封顶 30 分，远低于碰撞 -220 分）。迁移保留冠军船体控制参数、重置策略基座到 PPO 原点并清空旧盲测/USV30 缓存，在固定密封盲测场景集（场景种子不变）与 USV-30 下重新配对测量现任冠军与候选。

### 协议升级 v4（第三步）：原始点迹 TrackManager 融合感知 + 跨船型鲁棒训练闭环

- 时间：`2026-12-27T16:33:07.156Z` ｜ 类型：`system` ｜ 标签：`protocol-v4`
- 传感器仿真不再直接下发已关联目标列表，而是输出含漏报（SNR/海杂波门限/木船弱反射间歇）、虚警（非相关海杂波点迹）、延迟（0.35s 管线延迟+2.1s 扫描周期）、遮挡（岛礁多边形阴影+大船上建遮挡）的雷达/视觉原始点迹与 AIS 广播，经 WASM 桥送入 Rust fusion/tracker.rs 的 TrackManager 关联滤波、非 AIS 航迹滑窗测速与航位推算后，才进入学习策略+SimplexShield 决策。盲测与 USV-30 保持 6.5m 基准船型固定考题，但所有参与方（现任与候选）在完全相同的点迹随机种子实现（共同随机数 CRN）下配对；训练批次 20% 槽位注入辨识出的 12m/18m/26m 跨船型水动力参数（同样按槽位共享配对）。v3→v4 迁移保留当前冠军基因，清空旧盲测/USV30 缓存并在新感知链路下重测现任基线。

### 训练连续异常已自动暂停，等待人工检查

- 时间：`2026-12-27T15:51:21.778Z` ｜ 类型：`system` ｜ 标签：`error`
- 最近错误：TypeError: Cannot read properties of undefined (reading 'push')
    at RsiTrainer.runBlindPhase (worker.js:4938:31)
    at RsiTrainer.runBoundedSlice (worker.js:4727:18)
    at RsiTrainer.alarm (worker.js:4602:20)（连续 12 次）。状态已持久化，修复后可从断点恢复。

### 协议升级 v3（第二步）：演化策略代价权重 + PolicyModel + SimplexShield 安全盾闭环

- 时间：`2026-12-27T15:39:46.787Z` ｜ 类型：`system` ｜ 标签：`protocol-v3`
- 候选不再只调 16 个 LabConfig 标量，而是同时演化「候选代价分量权重（j_clear/j_track/j_prog/j_smooth）+ PolicyModel 上下文代价权重网络（12 维上下文→8 隐藏→4 权重调整量，固定 12 维子空间 ES 编码）+ SimplexShield 参数（shield_min_cpa_m / shield_hold_ms）」，并锁定 SimplexShield 全程开启兜底（AH 学习提案不安全时硬切回 v6 基线 BC）。候选包含末航点末端速度包络缩放与方位直导候选，避免绕终点打转。v2→v3 迁移清空旧基线缓存，现任冠军在相同新控制器+安全盾桥接下重测固定盲测与 USV-30 后再配对晋升。

### 训练连续异常已自动暂停，等待人工检查

- 时间：`2026-12-27T15:22:45.356Z` ｜ 类型：`system` ｜ 标签：`error`
- 最近错误：Cannot read properties of undefined (reading 'push')（连续 12 次）。状态已持久化，修复后可从断点恢复。

### 训练协议升级为 v2：固定 200 局密封盲测集 + 统计显著晋升 + USV-30 硬门槛

- 时间：`2026-12-27T15:15:56.294Z` ｜ 类型：`system` ｜ 标签：`protocol-v2`
- 取消每代随机换题的 30 局验证与 +0.5 分噪声晋升；改为固定密封盲测集（现任冠军结果缓存复用），配对 bootstrap 95% CI 下界>0 或净增到港≥3 且族安全零退化方可进入 USV-30 核验；USV-30 safety/strict/末航点到港必须不下降。种群扩至 8，新增 safe_radius_m / cpa_horizon_s / thrust_base_pct 三个可调基因（共 16 个），训练池混入 USV-30 末航点失败场景专项强化。

### 第 12 代晋升：验证集 valScore 187.667 → 198.333

- 时间：`2026-12-27T15:11:32.275Z` ｜ 类型：`promotion` ｜ 标签：`promotion`
- 在共同随机数锦标赛与独立验证抽样裁决中，挑战者 challenger_2_cand3 以安全优先门控胜出：安全通过率 28/30→30/30，strict_all 28→29，末航点到达 26→28。主要基因调整：XTE最大航向修正角(xte_max_corr_deg) 19.2→33.893（+14.693）；偏好净距(clearance_pref_m) 52.878→80.404（+27.526）；XTE前视修正距离(xte_lead_m) 113.122→86.354（-26.768）；推力比例增益(thrust_kp) 42.053→35.24（-6.813）。 改善最显著的场景族：R2_colregs_single 严格达标+到港率 +17%、R6_sensor_act_fault 严格达标+到港率 +100%、R1_track_env 严格达标+到港率 -50%。 搜索策略：将扰动尺度 mutScale 由 0.206 收缩至 0.185 以在新冠军邻域精细开发。 外部盲监控 USV-30（不参与选择）：safety 30/30，strict 30/30，末航点 17/30。

### 第 11 代保留原冠军：验证集未过安全晋升门控（连续保留 1 次）

- 时间：`2026-12-27T15:07:40.255Z` ｜ 类型：`retain` ｜ 标签：`retain`
- 验证集原冠军基准 valScore 为 195，锦标赛最强挑战者训练分 bestChallengerTrain 为 188.5（valScore）。但晋级需在独立验证集同时满足 safety_pass 不下降、碰撞/越界局数不增加、strict_all 降幅不超过容差、且 valScore 高出 >0.5。 本轮最强挑战者验证集表现为 safety 27/30、strict 27、strict_goal 24、valScore 180.5（碰撞 2 局、越界 0 局），未满足全部晋升条件。 经验：训练批次的表观优势可能是对当前抽样批次的过拟合，维持泛化更稳健的原冠军（mutScale 保持 0.206）。 当前硬例档案 126 例，课程权重向短板场景族倾斜。

### 第 10 代晋升：验证集 valScore 191.167 → 196

- 时间：`2026-12-27T15:03:49.506Z` ｜ 类型：`promotion` ｜ 标签：`promotion`
- 在共同随机数锦标赛与独立验证抽样裁决中，挑战者 challenger_1_cand1 以安全优先门控胜出：安全通过率 30/30→30/30，strict_all 28→29，末航点到达 25→26。主要基因调整：航点捕获半径(wp_capture_m) 25.539→33.929（+8.39）；过航点裕度(wp_pass_margin_m) 16.625→11.294（-5.331）；推力比例增益(thrust_kp) 35.293→42.053（+6.76）；航向比例增益(heading_kp) 2.163→2.406（+0.243）。 改善最显著的场景族：R5_fishing_farm 严格达标+到港率 +50%、R3_multi_ship 严格达标+到港率 +25%。 搜索策略：将扰动尺度 mutScale 由 0.229 收缩至 0.206 以在新冠军邻域精细开发。 外部盲监控 USV-30（不参与选择）：safety 30/30，strict 30/30，末航点 24/30。

### 第 9 代保留原冠军：验证集未过安全晋升门控（连续保留 1 次）

- 时间：`2026-12-27T14:58:13.074Z` ｜ 类型：`retain` ｜ 标签：`retain`
- 验证集原冠军基准 valScore 为 201.333，锦标赛最强挑战者训练分 bestChallengerTrain 为 188（valScore）。但晋级需在独立验证集同时满足 safety_pass 不下降、碰撞/越界局数不增加、strict_all 降幅不超过容差、且 valScore 高出 >0.5。 本轮最强挑战者验证集表现为 safety 29/30、strict 29、strict_goal 26、valScore 193.167（碰撞 1 局、越界 0 局），未满足全部晋升条件。 经验：训练批次的表观优势可能是对当前抽样批次的过拟合，维持泛化更稳健的原冠军（mutScale 保持 0.229）。 当前硬例档案 105 例，课程权重向短板场景族倾斜。

### 第 8 代保留原冠军：验证集未过安全晋升门控（连续保留 0 次）

- 时间：`2026-12-27T14:54:16.783Z` ｜ 类型：`retain` ｜ 标签：`retain`
- 验证集原冠军基准 valScore 为 201.333，锦标赛最强挑战者训练分 bestChallengerTrain 为 182（valScore）。但晋级需在独立验证集同时满足 safety_pass 不下降、碰撞/越界局数不增加、strict_all 降幅不超过容差、且 valScore 高出 >0.5。 本轮最强挑战者验证集表现为 safety 30/30、strict 30、strict_goal 27、valScore 199.5（碰撞 0 局、越界 0 局），未满足全部晋升条件。 经验：训练批次的表观优势可能是对当前抽样批次的过拟合，维持泛化更稳健的原冠军（mutScale 保持 0.229）。 当前硬例档案 97 例，课程权重向短板场景族倾斜。

### 第 7 代保留原冠军：验证集未过安全晋升门控（连续保留 1 次）

- 时间：`2026-12-27T14:50:03.762Z` ｜ 类型：`retain` ｜ 标签：`retain`
- 验证集原冠军基准 valScore 为 201.333，锦标赛最强挑战者训练分 bestChallengerTrain 为 182.5（valScore）。但晋级需在独立验证集同时满足 safety_pass 不下降、碰撞/越界局数不增加、strict_all 降幅不超过容差、且 valScore 高出 >0.5。 本轮最强挑战者验证集表现为 safety 30/30、strict 30、strict_goal 28、valScore 201.333（碰撞 0 局、越界 0 局），未满足全部晋升条件。 经验：训练批次的表观优势可能是对当前抽样批次的过拟合，维持泛化更稳健的原冠军（mutScale 保持 0.188）。 当前硬例档案 85 例，课程权重向短板场景族倾斜。

### 第 6 代保留原冠军：验证集未过安全晋升门控（连续保留 0 次）

- 时间：`2026-12-27T14:45:48.477Z` ｜ 类型：`retain` ｜ 标签：`retain`
- 验证集原冠军基准 valScore 为 197.667，锦标赛最强挑战者训练分 bestChallengerTrain 为 185.667（valScore）。但晋级需在独立验证集同时满足 safety_pass 不下降、碰撞/越界局数不增加、strict_all 降幅不超过容差、且 valScore 高出 >0.5。 本轮最强挑战者验证集表现为 safety 28/30、strict 28、strict_goal 25、valScore 186.333（碰撞 1 局、越界 0 局），未满足全部晋升条件。 经验：训练批次的表观优势可能是对当前抽样批次的过拟合，维持泛化更稳健的原冠军（mutScale 保持 0.188）。 当前硬例档案 73 例，课程权重向短板场景族倾斜。

### 第 5 代保留原冠军：验证集未过安全晋升门控（连续保留 1 次）

- 时间：`2026-12-27T14:41:23.017Z` ｜ 类型：`retain` ｜ 标签：`retain`
- 验证集原冠军基准 valScore 为 198.333，锦标赛最强挑战者训练分 bestChallengerTrain 为 185.5（valScore）。但晋级需在独立验证集同时满足 safety_pass 不下降、碰撞/越界局数不增加、strict_all 降幅不超过容差、且 valScore 高出 >0.5。 本轮最强挑战者验证集表现为 safety 30/30、strict 29、strict_goal 26、valScore 196.5（碰撞 0 局、越界 0 局），未满足全部晋升条件。 经验：训练批次的表观优势可能是对当前抽样批次的过拟合，维持泛化更稳健的原冠军（mutScale 保持 0.154）。 当前硬例档案 60 例，课程权重向短板场景族倾斜。

### 第 4 代晋升：验证集 valScore 203.167 → 205

- 时间：`2026-12-27T14:37:16.498Z` ｜ 类型：`promotion` ｜ 标签：`promotion`
- 在共同随机数锦标赛与独立验证抽样裁决中，挑战者 challenger_2_cand3 以安全优先门控胜出：安全通过率 30/30→30/30，strict_all 30→30，末航点到达 29→30。主要基因调整：过航点裕度(wp_pass_margin_m) 13.228→16.625（+3.397）；末段最小泊位速度(loiter_min_spd_m) 17.89→13.814（-4.076）；XTE前视修正距离(xte_lead_m) 83.18→102.676（+19.496）；XTE最大航向修正角(xte_max_corr_deg) 26.007→22.456（-3.551）。 改善最显著的场景族：R6_sensor_act_fault 严格达标+到港率 +50%。 搜索策略：将扰动尺度 mutScale 由 0.171 收缩至 0.154 以在新冠军邻域精细开发。 外部盲监控 USV-30（不参与选择）：safety 30/30，strict 30/30，末航点 24/30。

### 第 3 代保留原冠军：验证集未过安全晋升门控（连续保留 1 次）

- 时间：`2026-12-27T14:33:16.463Z` ｜ 类型：`retain` ｜ 标签：`retain`
- 验证集原冠军基准 valScore 为 194.667，锦标赛最强挑战者训练分 bestChallengerTrain 为 174.833（valScore）。但晋级需在独立验证集同时满足 safety_pass 不下降、碰撞/越界局数不增加、strict_all 降幅不超过容差、且 valScore 高出 >0.5。 本轮最强挑战者验证集表现为 safety 29/30、strict 29、strict_goal 25、valScore 191.333（碰撞 0 局、越界 0 局），未满足全部晋升条件。 经验：训练批次的表观优势可能是对当前抽样批次的过拟合，维持泛化更稳健的原冠军（mutScale 保持 0.171）。 当前硬例档案 34 例，课程权重向短板场景族倾斜。

### 第 2 代保留原冠军：验证集未过安全晋升门控（连续保留 0 次）

- 时间：`2026-12-27T14:28:38.925Z` ｜ 类型：`retain` ｜ 标签：`retain`
- 验证集原冠军基准 valScore 为 190.5，锦标赛最强挑战者训练分 bestChallengerTrain 为 182.333（valScore）。但晋级需在独立验证集同时满足 safety_pass 不下降、碰撞/越界局数不增加、strict_all 降幅不超过容差、且 valScore 高出 >0.5。 本轮最强挑战者验证集表现为 safety 28/30、strict 28、strict_goal 26、valScore 188.667（碰撞 0 局、越界 0 局），未满足全部晋升条件。 经验：训练批次的表观优势可能是对当前抽样批次的过拟合，维持泛化更稳健的原冠军（mutScale 保持 0.171）。 当前硬例档案 20 例，课程权重向短板场景族倾斜。

### 第 1 代保留原冠军：验证集未过安全晋升门控（连续保留 1 次）

- 时间：`2026-12-27T14:24:24.738Z` ｜ 类型：`retain` ｜ 标签：`retain`
- 验证集原冠军基准 valScore 为 197.167，锦标赛最强挑战者训练分 bestChallengerTrain 为 186.167（valScore）。但晋级需在独立验证集同时满足 safety_pass 不下降、碰撞/越界局数不增加、strict_all 降幅不超过容差、且 valScore 高出 >0.5。 本轮最强挑战者验证集表现为 safety 30/30、strict 28、strict_goal 27、valScore 197.167（碰撞 0 局、越界 0 局），未满足全部晋升条件。 经验：训练批次的表观优势可能是对当前抽样批次的过拟合，维持泛化更稳健的原冠军（mutScale 保持 0.140）。 当前硬例档案 9 例，课程权重向短板场景族倾斜。

### 手动 AI 注入 3 个场景（族：R8_fog_high_sea，模式：adversarial，强制附加故障：gnss_spoof，强度 0.60）

- 时间：`2026-12-27T14:19:25.045Z` ｜ 类型：`inject` ｜ 标签：`inject`
- 已加入待训练注入队列（当前队列 3 例，下代训练批次自动混入最多 25% 槽位并参与硬例档案演化）。场景 ID：inj-R8_fog_high_sea-23060644, inj-R8_fog_high_sea-51176325, inj-R8_fog_high_sea-45522262。

