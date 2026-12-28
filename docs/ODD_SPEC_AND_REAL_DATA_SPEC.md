# 目标 ODD 规范、实船操纵辨识数据规范与传感器回放标定规范

> 版本：v1.0（协议 v6 / 阶段 B & D 软件交付物）
> 关联代码：
> - ODD 与 UKC：`src/rsi/odd_profile.ts`
> - MMG 3-DOF 水动力模型：`src/rsi/mmg_model.ts`
> - 操纵数据辨识与在线 RLS：`src/rsi/hull_id.ts`
> - 海图/COLREGs 场景族：`src/rsi/sea_lane_gen.ts`
> - 传感器录制回放与感知标定：`src/rsi/sensor_replay.ts`
> - 原生船载守护：`shipboard/`（Rust crate，可执行文件 `rsi_shipboard`）

---

## 1. 目标 ODD（`ODD-COASTAL-30-80M-v1`）

| 维度 | 允许范围 / 门限 | 代码位置与说明 |
|---|---|---|
| 目标船型长度 | 30–80 m 客货船（配套 L30 / L55 / L80 三档 MMG 参数模板） | `odd_profile.ts`、`mmg_model.ts` |
| 允许运行场景 | `open_coastal` 开阔近海、`designated_channel` 指定航道（Rule 9）、`rule10_tss` 分道通航（Rule 10）、`restricted_visibility_rule19_monitored` 有人监督的受限能见度（Rule 19） | `allowed_regimes` |
| 风速 | ≤ 16.0 m/s | `max_wind_ms`（`checkOddState`） |
| 有义波高 Hs | ≤ 3.0 m | `max_wave_hs_m` |
| 能见度 | 硬下限 ≥ 0.2 nm（全速自主目标包线建议 ≥ 0.5 nm，0.2–0.5 nm 对应 Rule 19 减速有人监督域） | `min_visibility_nm` |
| 位置质量 | 定位置信度/质量指标 ≥ 0.35 | `min_position_quality` |
| 富余水深 UKC | 动 UKC（扣除 Barrass squat 与 0.5·Hs 波峰富余）≥ 20% 吃水 **且** ≥ 0.8 m 绝对富余 | `min_ukc_ratio = 1.2`、`min_ukc_abs_m = 0.8`、`computeUkc` |
| 监督要求 | **必须有监督（`requires_supervision: true`）** | `odd_profile.ts` |

超 ODD 判据由 `checkOddState({wind_ms, wave_hs_m, visibility_nm, position_quality}, profile)` 返回 `ok=false` 与违规列表，作为转入最小风险状态（减速、择安全水域锚泊/漂航并请求人工接管）的软件输入依据。注意：**最小风险机动策略在真实船上的执行与人工接管流程待 HIL 与实船验证**。

---

## 2. 外部实船操纵试验数据规范（用于 `hull_id.ts` 真实辨识）

### 2.1 为什么必须收集专门操纵试验数据
船舶水动力导数（一阶 Nomoto 的回转增益 `K` 与时间常数 `T`，或 MMG 三自由度导数）高度依赖**装载吃水与纵倾、船长方形系数、主机功率与转速、舵面积比、水深吃水比 H/T、风流海况**。当前仓库内置的 `MMG_HULL_PRESETS` 标注为 `engineering_mmg_scaling_prior_not_real_ship_identified`，**只能作为先验，不能当作实船参数**。必须用实船操舵记录经留出验证后辨识。

### 2.2 标准试验科目建议（需具备资质船员与海试安全方案执行）
1. **Z 形操舵试验（Zigzag 10°/10°、20°/20°）**：每种航速（例如半速 3 m/s、服务航速 5–6 m/s）各做左舷起始与右舷起始至少 2 组；记录第一执行角超调与第二超调。
2. **回转试验（Turning Circle 满舵 ±25°~35° 左右各至少 1 次，持续 2–3 个回转周期）**：用于估计回转直径、进距与稳态角速度。
3. **螺旋/逆螺旋试验（Spiral）**（如适用）：检验直线稳定性与非线性偏航阻尼。
4. **主机加减速/停车试验**：用于推力滞后与低速停船距离标定。

### 2.3 采样率、时长与字段要求
- **采样频率**：≥ 2 Hz（建议 5–10 Hz；舵角阶跃段若只有 0.5 Hz 会显著恶化中心差分求角加速度 `r_dot` 的精度）。
- **单段时长**：每个试验段 ≥ 180–300 s，连续覆盖多个完整操舵反转周期。
- **CSV 格式**（逗号、分号或空白分隔均可，`parseCsvManeuver` 自动识别并转换 `_rad` 列）：

```csv
t_s,rudder_deg,yaw_rate_deg_s,speed_ms,heading_deg,sway_ms
0.0,0.00,0.012,5.20,90.10,0.00
0.2,2.15,0.031,5.21,90.12,0.01
```

| 必需列（别名见 `parseCsvManeuver`） | 说明 |
|---|---|
| `t_s`（或 `time_s`, `timestamp_s`） | 相对秒数；若日志为 `timestamp_ms` 请用 JSON 入口，解析器会自动换算并重定基到 t=0 |
| `rudder_deg`（或 `rudder_rad`, `delta_rad`, `rudder`） | 右舵为正（与航向顺时针增加、`r > 0` 对应）。若实船日志左舵为正，必须先统一符号！ |
| `yaw_rate_deg_s`（或 `yaw_rate_rad_s`, `gyro_z`） | 右旋偏航角速度（右转为正） |
| `speed_ms`（可选但强烈建议） | 对地或对水航速（m/s，记录来源并在试验记录中注明） |
| `heading_deg`（可选） | 罗经航向（度）；若缺失，辨识器用角速度积分推算 |
| `sway_ms`（可选） | 横漂速度（m/s），提供时启用 sway-yaw 交叉回归列 |

- **JSON 入口**：`parseJsonManeuver` 支持数组或 `{samples|records|data: [...]}`，字段兼容 `rudder_rad`/`yaw_rate_rad_s`/`timestamp_ms`。

### 2.4 激励充分性、留出验证与反自证规则
- **可辨识性硬门（`identifiability_ok`）**：训练段舵角标准差必须 > 1.5° 且拟合 `1/T` 稳定为正。舵角几乎不变的直线巡航日志会被明确判为 `identifiability_ok=false`，**不允许强行给出看似精确的 K/T**。
- **时间连续切分**：按时间前 `1 - holdoutRatio`（默认 70%）为训练集，尾部连续 30% 为留出集（禁止随机打散跨时间泄漏）。留出指标包含开环角速度 RMSE/MAE、积分航向 RMSE 以及相对“训练均值”基线的技能分 `skill_vs_train_mean_r`（>0 表示优于常值基线）。
- **来源标签不可伪造**：
  - `sourceKind: 'synthetic_selftest'` → `is_synthetic: true, is_real_ship_data: false`（仅验证估计算法本身）；
  - `sourceKind: 'external_csv' | 'external_json'` → `is_synthetic: false, is_real_ship_data: false`（外部导入但未声明为实船海试）；
  - 只有调用方明确声明 `sourceKind: 'ship_trial'` 时 `is_real_ship_data` 才为 `true`，且报告同时提示必须结合海况/装载条件审查留出指标。本仓库测试套件仅用合成数值做标签单测，并在注释中写明不是真实海试。

---

## 3. 真实雷达 / AIS / NMEA 录制回放与感知标定规范（`sensor_replay.ts`）

### 3.1 日志文件格式：`rsi_sensor_log_v1`（JSONL，每行一个 JSON 对象）
支持三类行（外加 `#` 注释行）：
1. 元信息行（首行建议写入）：
   ```json
   {"type":"meta","origin":{"lat_deg":30.0,"lon_deg":122.0},"mode":"raw_plots","provenance":{"source":"recorded_radar_ais","is_real_sensor_recording":true,"recorded_from":"XX轮X波段雷达网关","recorded_at":"2026-XX-XX","note":"海试原始点迹导出"}}
   ```
   **防伪造保护**：`parseSensorJsonl` 只有当 `source === 'recorded_radar_ais'` 且显式 `is_real_sensor_recording === true` 时才保留该标记为 `true`；若 `source` 是 `synthetic_fixture` 即使写 `is_real_sensor_recording: true` 也会被强制改为 `false`（已单测验证）。
2. 参考真值行（`type: "reference"`，**绝不进入桥 `step` 请求**，只用于离线评分）：
   ```json
   {"type":"reference","track_ref":"ship_A","ts_ms":1000,"lat":30.0045,"lon":122.0012,"mmsi":412345678}
   ```
   非 AIS 黑船参考可不带 `mmsi`（或给离线人工标注编号 `track_ref`）。`lat/lon` 也可换成局部坐标 `north_m/east_m`（相对 `origin` 的北/东米数）。
3. 回放帧行：
   - `mode = "raw_plots"`：
     ```json
     {"ts_ms":1000,"own":{"lat":30.0,"lon":122.0,"heading_deg":15.0,"cog_deg":15.2,"sog_ms":4.5,"gnss_valid":true},"raw_plots":[{"kind":"radar","bearing_deg":42.0,"range_m":620.5,"snr_db":17.2},{"kind":"ais","mmsi":412345678,"lat":30.0044,"lon":122.0013,"sog_ms":5.1,"cog_deg":195.0,"heading_deg":195.0}]}
     ```
     注意：桥内雷达点迹 `bearing_deg` 为**真方位角**（相对正北顺时针）；若原始记录给的是相对方位 `bearing_rel_deg`，回放器会自动加本船航向 `heading_deg` 归一化转换（有单测断言）。
   - `mode = "nmea"`：给 `io_lines` 字符串数组，如 `$GPRMC...`、`$GPHDT...`、`$RATTM...`（真方位/真航向 `T` 标识）、`$AIVDM...`、N2K CAN 帧。回放器同时测试了 $AIVDM 与 $RATTM 经桥内 `SensorFeed` 摄入融合的真实链路。
   - 也支持纯 NMEA 日志行：JSONL 每行写 `{"ts_ms":1234567890000,"sentence":"$RATTM,..."}`，回放器按 `ts_ms` 聚合成帧；纯 `$` 开头的文本行由 `parseSensorJsonl` 直接按 `ts_ms=0` 聚合（无时间戳纯文本不携带帧间隔，正式标定请提供主机接收时间戳）。

### 3.2 桥内融合链与评估指标
- 回放调用桥 `reset` 时 `perception.mode = bundle.mode`（日志传输模式优先，不会被感知超参里的 `mode` 误覆盖），`policy: {enabled: false}`；每拍 `step` 传 `observations: []`（不直接喂任何目标航迹！），由桥内 `run_perception` 自行把 `raw_plots`/`io_lines` → 观测 → `TrackManager` → ARPA 确认滤波 → 输出 `perc_fused` 数组。
- 指标定义（`ReplayMetrics`）：
  - `track_continuity_ratio`：在参考真值出现帧中，于匹配半径（默认 120 m）内找到对应融合航迹的比例；
  - `mean_first_confirm_delay_s` 与 `per_track_continuity`：各目标首次确认延迟与个体连续率；
  - `position_rmse_m / position_mae_m / position_p95_m`：配对成功样本的位置误差；
  - `ais_mmsi_match_rate`：AIS 参考目标匹配上的航迹 MMSI 一致率；
  - `mean_unmatched_fused_per_frame` 与 `spurious_episode_count`：未匹配到任何参考目标的融合航迹观测密度与聚类虚警簇数。

### 3.3 感知参数标定与反过拟合规程
使用 `calibratePerceptionOnReplay(brFactory, trainBundles, grid, opts)` 对 `gate_m`、`confirm_hits`、`non_ais_coast_ms`、`vel_window_ms` 做小网格搜索：
- 硬约束门：`position_rmse_m <= max_rmse_m`（默认 45 m）、`mean_unmatched_per_frame <= max_unmatched_per_frame`（默认 2.0）、`mean_continuity >= min_continuity`；
- 目标函数：连续率主项减去虚警密度、位置 RMSE 与虚警簇数惩罚。
- **铁律（反过拟合）**：
  1. 必须在多段**独立录制**的实船雷达/AIS 日志上分别标定（`brFactory` 每次返回全新 `WasmBridge` 实例保证实例级状态隔离）；
  2. 本段合成夹具回放测出连续率 0.9834、位置 RMSE 0.14 m（raw_plots）/ 0.46 m（nmea）只能证明回放→桥融合→指标打分这条软件链路正确，**绝不能写进实船性能指标**；
  3. 在标定训练日志上选出的最优参数，必须再在**另一批不同日期/海况/航线**的留出录制日志上复测达标后才能锁定参数。

---

## 4. 原生船载守护进程构建、自测与运行命令

```bash
cd shipboard
export PATH="$HOME/.cargo/bin:$PATH"

# 离线原生编译与单元测试（独立 Cargo workspace，不触碰上游 Cargo.toml / Cargo.lock）
cargo build --release --offline
cargo test --offline

# 一键完整自测（22 项：含原生 PolicyBridge 与 pol_mode=1 MLP 闭环、420 ms 阻塞看门狗、权重与 bridge_reset 篡改拒载）
# 输出 JSON 实测报告到 reports/shipboard_selftest.json
./target/release/rsi_shipboard selftest --out ../reports/shipboard_selftest.json

# 打包「原生 PolicyBridge 模型包」：把桥 reset 请求（含 policy/config/perception/origin/waypoints/no_go）连同其 SHA-256 写入包
./target/release/rsi_shipboard pack \
  --package /path/to/verified_policy_pkg \
  --model-id rsi_policy_v6_bridge_native \
  --reset /path/to/bridge_reset.json

# 运行完整原生 PolicyBridge 闭环（默认 --policy 1；模型包须含 manifest.txt + weights.bin + bridge_reset.json）
./target/release/rsi_shipboard run \
  --package /path/to/verified_policy_pkg \
  --model-id rsi_policy_v6_bridge_native \
  --bind 0.0.0.0:19001 --peer 192.168.1.50:19000 \
  --hz 20 --duration 3600 --policy 1 --cruise 5.2

# 仅做旧版 PD 安全底盘联调时显式指定 --policy 0（此时用普通 write_model_package 打包、无需 bridge_reset.json）
./target/release/rsi_shipboard run \
  --package /path/to/pd_pkg --model-id rsi_policy_v6_head \
  --bind 0.0.0.0:19001 --peer 192.168.1.50:19000 \
  --hz 20 --duration 3600 --policy 0 --setpoint 45

# USV-30 全 30 外部独立 shipboard 进程 × 50 Hz RK4 物理 + 原始点迹 UDP 闭环端到端验证
# 在仓库根目录执行：node scripts/test_shipboard_policy_bridge.mjs --set usv30
```

模型包目录文件结构：
- `weights.bin`：小端 `f32` 权重序列（须非空、4 字节对齐、全部有限且绝对值不超过 `max_abs_weight`）；
- `bridge_reset.json`（策略模式必需）：完整桥 `reset` 请求 JSON（含训练策略块 `policy`、`config`、`perception`、`origin`、`waypoints`、`no_go`），由守护进程原生送入 `PolicyBridge` reset；
- `manifest.txt`：键值对格式（`reset_file` 与 `reset_sha256` 必须成对出现才加载为策略模型包，缺任一则在策略模式下拒载）：
  ```text
  model_id=rsi_policy_v6_bridge_native
  weights_file=weights.bin
  weights_sha256=<64位hex的weights.bin SHA-256>
  max_abs_weight=10.0
  reset_file=bridge_reset.json
  reset_sha256=<64位hex的bridge_reset.json SHA-256>
  ```

**待 HIL / 实船验证项清单（本阶段软件自测未覆盖）**：
- 目标船载实时控制器（如 NXP i.MX / x86 实时 Linux PREEMPT_RT / VxWorks）上的最坏执行时间（WCET）与最坏调度抖动（原生 PolicyBridge 在 Windows loopback 实测前向均值约 1.1–3.0ms、USV-30 并发均值 1.698ms、单次最大 17.126ms，不能当作 RTOS WCET）；
- 物理 RS-422 / IEC 61162-1 串行总线或经认证的 NMEA-2000 网络下的电磁干扰、断线、重连测试；
- 硬件继电器级看门狗（独立安全 PLC 切断油门/舵机使能）的断链响应时间。
