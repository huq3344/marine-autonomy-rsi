# Rust marine-autonomy × USV Sim Lab 云端 RSI 训练经验总结

> 初始经验档案（2026-12-27T14:11:02Z）。云端 Worker 部署后，RsiTrainer Durable Object 将在每次参数晋升与手动同步时自动原子更新本文件与 `rsi/champion_config.json`、`rsi/history.json`。

## 初始种子来源（本机 RK4 RSI 前 7 代成果迁移）
- 本机 7 代训练产生 5 次晋升、2 次保留；冠军基因已作为云端 `SEED_CHAMPION_GENE` 初始参数。
- 关键发现：原 v6 控制器的末航点擦边绕圈（终局距末点约 54–56 m，高于 50 m 减速线且未进捕获圈）由新增终端参数 `final_direct_bearing_m`、`loiter_enter_m`、`loiter_gain` 显著改善。
- 种子冠军在本机 USV-30 上取得 safety 30/30、strict 30/30、末航点 24/30（v6 默认基线为 22/30）。

## 云端持续进化纪律
- 反作弊：决策层仅消费 SensorObservation（GNSS/罗经/STW/SOG/link_ok/AIS/雷达观测/能见度）。
- 三级隔离：共同随机数训练锦标赛 → 确定性封存验证池轮换抽样裁决晋升 → USV-30 原始基准外部监控。
- 安全优先门控：safety_pass 不降、碰撞/越界局数不增、strict 降幅在容差内、valScore > 冠军 + 0.5 方可替换冠军。
