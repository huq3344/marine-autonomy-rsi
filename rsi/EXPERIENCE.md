# Rust marine-autonomy × USV Sim Lab 云端 RSI 训练经验总结

> 自动维护于 Cloudflare Durable Objects 持续自迭代闭环。更新时间：2026-12-27T14:19:16.153Z
> 当前完成代数：**第 0 代**；累计仿真评测：**0 局**（物理仿真时长约 **0.0 小时**）。
> 在线仓库：https://github.com/huq3344/marine-autonomy-rsi（每次晋升或手动同步自动原子提交）。

## 当前冠军参数（13 个有效 LabConfig 基因）

| 参数 | 中文含义 | 当前值 |
| --- | --- | --- |
| `xte_lead_m` | XTE前视修正距离 | 83.18 |
| `xte_max_corr_deg` | XTE最大航向修正角 | 26.007 |
| `rule_side_penalty` | 规则转向侧偏好惩罚 | 23.884 |
| `heading_kp` | 航向比例增益 | 2.133 |
| `thrust_kp` | 推力比例增益 | 36.538 |
| `nogo_guard_m` | 禁航区保护距离 | 33.136 |
| `clearance_pref_m` | 偏好净距 | 64.99 |
| `wp_capture_m` | 航点捕获半径 | 28.075 |
| `wp_pass_margin_m` | 过航点裕度 | 13.228 |
| `loiter_enter_m` | 末段减速进入距离 | 60.718 |
| `loiter_min_spd_m` | 末段最小泊位速度 | 17.89 |
| `loiter_gain` | 末段减速增益 | 0.124 |
| `final_direct_bearing_m` | 末点直指方位半径 | 78.368 |

## 方法论与反过拟合纪律

- **决策内核同源**：Rust `marine-autonomy` 编译为 `wasm32-unknown-unknown`（零外部依赖、纯 `std`），在 Worker/DO 内调用与 TCP 服务完全相同的 `handle_message_state` NDJSON 接口（本机已做 302 条报文逐字节一致验证）。
- **物理与传感器同源**：USV Sim Lab 原生 50 Hz RK4 水动力与 `SensorSuite` 故障注入原样在 Worker/DO 内运行；决策层仅消费 GNSS/罗经/STW/SOG/link_ok/AIS/雷达观测，绝不读取真值。
- **共同随机数锦标赛**：同代所有候选基因在完全相同的场景批次与传感器种子上比拼，消除抽样噪声。
- **三级隔离晋升**：训练集（每代新采样+硬例变异+手动注入）→ 确定性封存验证池轮换抽样（仅裁决晋升）→ 封存盲测池与 USV-30 外部监控（绝不反向调参）。晋升硬约束：safety 不降、碰撞/越界局数不增、strict 降幅在容差内、valScore 至少 +0.5。
- **持续自适应**：晋升收缩扰动尺度、连续拒绝放大扰动尺度、短板场景族课程加权、硬例档案对抗变异。

## 历代自动经验记录（最新在前）

