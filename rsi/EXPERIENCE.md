# Rust marine-autonomy × USV Sim Lab 云端 RSI 训练经验总结

> 自动维护于 Cloudflare Durable Objects 持续自迭代闭环。更新时间：2026-12-27T14:37:16.498Z
> 当前完成代数：**第 4 代**；累计仿真评测：**960 局**（物理仿真时长约 **34.9 小时**）。
> 在线仓库：https://github.com/huq3344/marine-autonomy-rsi（每次晋升或手动同步自动原子提交）。

## 当前冠军参数（13 个有效 LabConfig 基因）

| 参数 | 中文含义 | 当前值 |
| --- | --- | --- |
| `xte_lead_m` | XTE前视修正距离 | 102.676 |
| `xte_max_corr_deg` | XTE最大航向修正角 | 22.456 |
| `rule_side_penalty` | 规则转向侧偏好惩罚 | 26.954 |
| `heading_kp` | 航向比例增益 | 2.163 |
| `thrust_kp` | 推力比例增益 | 35.293 |
| `nogo_guard_m` | 禁航区保护距离 | 29.567 |
| `clearance_pref_m` | 偏好净距 | 60.071 |
| `wp_capture_m` | 航点捕获半径 | 25.539 |
| `wp_pass_margin_m` | 过航点裕度 | 16.625 |
| `loiter_enter_m` | 末段减速进入距离 | 50.859 |
| `loiter_min_spd_m` | 末段最小泊位速度 | 13.814 |
| `loiter_gain` | 末段减速增益 | 0.09 |
| `final_direct_bearing_m` | 末点直指方位半径 | 69.789 |

## 最新外部监控（USV-30 原始基准，不参与训练选择）
- safety_pass: **30/30**，strict_all: **30/30**，strict_goal: **24/30**，末航点到达: **24/30**，碰撞局数: **0**，越界局数: **0**。

## 方法论与反过拟合纪律

- **决策内核同源**：Rust `marine-autonomy` 编译为 `wasm32-unknown-unknown`（零外部依赖、纯 `std`），在 Worker/DO 内调用与 TCP 服务完全相同的 `handle_message_state` NDJSON 接口（本机已做 302 条报文逐字节一致验证）。
- **物理与传感器同源**：USV Sim Lab 原生 50 Hz RK4 水动力与 `SensorSuite` 故障注入原样在 Worker/DO 内运行；决策层仅消费 GNSS/罗经/STW/SOG/link_ok/AIS/雷达观测，绝不读取真值。
- **共同随机数锦标赛**：同代所有候选基因在完全相同的场景批次与传感器种子上比拼，消除抽样噪声。
- **三级隔离晋升**：训练集（每代新采样+硬例变异+手动注入）→ 确定性封存验证池轮换抽样（仅裁决晋升）→ 封存盲测池与 USV-30 外部监控（绝不反向调参）。晋升硬约束：safety 不降、碰撞/越界局数不增、strict 降幅在容差内、valScore 至少 +0.5。
- **持续自适应**：晋升收缩扰动尺度、连续拒绝放大扰动尺度、短板场景族课程加权、硬例档案对抗变异。

## 历代自动经验记录（最新在前）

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

