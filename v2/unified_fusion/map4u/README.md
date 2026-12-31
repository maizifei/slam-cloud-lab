# Map-4U — Stadtgarten 独立评分、GNSS 恢复与源地图修复

## Map-4T 收口
Run 52972678096，8/8 作业通过。H/G 共用 175191 IMU 和 8628 LIO CDR；均实际 buffered 8624 LIO 因子、0 关联拒绝，仅 3 个 graph 初始化前与 1 个真实末尾 80 ms 不足未尝试。G 真实 buffered GNSS 3198，0 关联拒绝，16787 global outputs；3532 admitted, 3524 matched, 326 matched before/around heading lock without factor, 8 admitted but unmatched (aggregate only, no per-fix receipt). 两组 17440 HF 输出，最大间隔 54.876 ms。H 最大步长 0.1014 m，G 1.3666 m，后者发生在最长 192 s 固定解中断恢复，首批实际因子创新 1.6228/1.6327 m。仅时间关联不能证明具体内部更新因果。地图因子皆为零。
Map4T 前缀地图 101115 points / 119 packets，47 次全为 rank reject（作业成功代表否定结果有效）。完整源地图仍不具备全局资格。

## 本地新证据
- 官方 pinned Seq2 CSV 的 19 个测量控制点，读取在实际运行之后，仅使用 G 原始 heading 锁定的 ENU 变换、H 共用该变换及 LIO->H 仅锁定前 310 个共同传感器位姿的绑定。原始 G global export 与实际本地位姿+杆臂+heading transform 最大位置差低于 2e-7 m。官方历史 48.22 m 地球高转换约定，未做 query fit。全部同一控制点：LIO/H/G XYZ RMSE 1.798/2.787/0.755 m；水平 0.960/2.754/0.699 m；最长固定解间隔内 5 点 XYZ 1.702/2.437/1.196 m。非正式精度，稀疏点、临时 GNSS covariance 和重建时间仍限制结论。
- 完整 map 0.25 m 从全 47 rank reject 转为 29 support/13 residual/4 seed_disagreement/1 rank；中位近邻覆盖率 1.62% (120s prefix) -> 45.86% (full)。因果最多 15 扫描累积和 0.15m 点云（300s prefix/full）均仍无实际通过。更完整覆盖是必要而非充分条件；不降 rank/支持率/残差门阈。
- Seq1 320460 IMU，15781 LIO，8714/8720 fixed 在真实 IMU 时间内可调度（6 个超出末尾）；天然 IMU 334.264576 ms gap，不补数据，原始 LIO quaternion unit normalization 最大 0.0003882292。保留 Map4T 假设 covariance 与 delivery 50ms after source first actual tick。

## Map-4U 并行
1. 冻结 Map-4T 结果独立评分、恢复因子回执分析（两 CPU jobs）。
2. source-only map 覆盖、密度及 1/5/15 历史 scan 叠加，在同一 47 观测时点、同一诊断 seed 下各自重跑；不能使用 query reference，不能产出 map factor。更密地图为探索变量而非准入修改。
3. Seq2 G-recovery（adapter.gnss_quality_mode off->recovery）和 G-sigma050（仅 adapter.min_sigma [0.03,0.03,0.06]->[0.5,0.5,0.75]）同一完整已序列化 CDR、运行时签名 HF、同一 core/no map；原 G 保持冻结。分别记录 actual buffered/rejected、恢复前后步长、19 控制点误差。假设参数仅用于灵敏度实验，不作为正式协方差或生产配置。
4. Seq1 shared tape -> H/G 两组独立 1x，使用原 CDR 数值、原 core、原 25ms association gate；核验实际因子、自然 gap 与 HF 输出 gap 的时间区间，不改 Map4T strict gate。全长原始 IMU 1602s，用 2200s wall timeout，真实 IMU gap 不补帧。源 G/H 完成后，仅按 source G 实际 HF pose 与 source deskewed packets 建 diagnostic 0.25m map；无 query 数据参与，source survey 18/18 固定划分比较，source GNSS posterior 残差是 in-sample，不当独立验证。候选地图即使改善也不自动开放融合准入。
5. 两 Seq2 G candidates 完成后进行独立评分对照；无需等 Seq1 或地图作业。

冻结 R4、17 序列基线、HF 核心、Map4T 结果保持。实际 ROS runtime 与 corrected source map 待云端，已本地运行稀疏 score/恢复/geometry 与 Seq1 数值计划。没有查询真值传给 runtime/geometry jobs；score jobs 只读取已完成轨迹和独立控制点。
