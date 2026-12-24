# 三数据集 LIO + GNSS + HF 配对精度评测报告 v0.2

日期：2026-12-24；阶段：C3-A3-S；冻结基线，非算法晋级。

## 1. 评测范围与结论

17 条有效配对序列：RTK-SLAM 4、MSN-DE 5、i2Nav-Robot 8。全部 3D RMSE 改善。i2Nav 全部 GNSS 序列已完成，Parking01/02 无 GNSS，另设局部轨道。MSN-DE 尚未完成全部17条准入。不同真值和对齐协议不混合计算总体 RMSE。

## 2. 精度总表

单位 m；改善 = 100×(1−HF/LIO)。RTK 高程假设48.22 m，另列48.5 m敏感性。

| 数据集 | 序列 | 样本 | LIO 3D | HF 3D | LIO XY | HF XY | LIO Z | HF Z | 3D改善 | HF P95 | HF 最大 | HF末端 |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| RTK-SLAM | construction_seq1 | 16 | 0.313 | 0.294 | 0.225 | 0.143 | 0.218 | 0.257 | 5.99% | 0.405 | 1.091 | 0.176 |
| RTK-SLAM | construction_seq2 | 16 | 0.286 | 0.139 | 0.241 | 0.069 | 0.153 | 0.121 | 51.23% | 0.198 | 0.251 | 0.020 |
| RTK-SLAM | stadtgarten_seq1 | 36 | 1.135 | 0.747 | 1.104 | 0.725 | 0.265 | 0.181 | 34.20% | 1.811 | 2.584 | 0.046 |
| RTK-SLAM | stadtgarten_seq2 | 19 | 1.785 | 0.850 | 0.935 | 0.790 | 1.520 | 0.313 | 52.39% | 1.662 | 1.838 | 1.024 |
| MSN-DE | 03_1128_outdoor_campus | 543 | 1.956 | 0.457 | 1.245 | 0.440 | 1.508 | 0.123 | 76.63% | 0.785 | 0.885 | 0.042 |
| MSN-DE | 07_1128_outdoor_campus | 559 | 2.546 | 2.053 | 1.879 | 1.972 | 1.718 | 0.568 | 19.37% | 4.138 | 4.624 | 0.066 |
| MSN-DE | 06_1128_outdoor_campus | 582 | 2.963 | 0.876 | 1.730 | 0.859 | 2.405 | 0.170 | 70.43% | 1.671 | 1.831 | 0.019 |
| MSN-DE | 01_0705_outdoor_open-sky | 675 | 1.177 | 0.214 | 1.015 | 0.210 | 0.594 | 0.042 | 81.77% | 0.378 | 0.789 | 0.145 |
| MSN-DE | 02_0702_outdoor_open-sky | 651 | 5.044 | 0.155 | 5.002 | 0.151 | 0.650 | 0.035 | 96.92% | 0.227 | 0.396 | 0.034 |
| i2Nav | building00 | 11539 | 8.181 | 2.229 | 7.718 | 0.989 | 2.713 | 1.998 | 72.75% | 4.843 | 5.088 | 0.269 |
| i2Nav | playground00 | 12496 | 4.524 | 0.212 | 4.066 | 0.064 | 1.983 | 0.202 | 95.31% | 0.447 | 0.510 | 0.461 |
| i2Nav | parking00 | 10909 | 1.184 | 0.595 | 1.049 | 0.525 | 0.549 | 0.280 | 49.77% | 1.072 | 1.781 | 0.155 |
| i2Nav | building01 | 13189 | 2.969 | 0.637 | 1.877 | 0.470 | 2.300 | 0.431 | 78.53% | 1.123 | 1.930 | 0.505 |
| i2Nav | street01 | 12124 | 16.709 | 0.332 | 13.543 | 0.312 | 9.788 | 0.114 | 98.01% | 0.894 | 1.350 | 0.118 |
| i2Nav | street00 | 13188 | 11.157 | 0.232 | 10.980 | 0.148 | 1.982 | 0.179 | 97.92% | 0.334 | 0.420 | 0.223 |
| i2Nav | street02 | 13249 | 17.811 | 0.342 | 14.468 | 0.295 | 10.387 | 0.174 | 98.08% | 0.607 | 0.766 | 0.308 |
| i2Nav | building02 | 17610 | 25.096 | 1.240 | 23.614 | 1.131 | 8.497 | 0.509 | 95.06% | 3.371 | 6.299 | 0.090 |

## 3. 分数据集统计

| 数据集 | 序列数 | 3D改善 | XY改善 | Z改善 | 平均序列3D改善率 | HF 3D范围 |
|---|---:|---:|---:|---:|---:|---|
| RTK-SLAM | 4 | 4 | 4 | 3 | 35.95% | 0.139–0.850 |
| MSN-DE | 5 | 5 | 4 | 5 | 69.03% | 0.155–2.053 |
| i2Nav | 8 | 8 | 8 | 8 | 85.68% | 0.212–2.229 |

## 4. RTK 高程敏感性

| 序列 | 48.5 LIO 3D | 48.5 HF 3D | 48.5 Z改善 |
|---|---:|---:|---:|
| construction_seq1 | 0.439 | 0.397 | 1.94% |
| construction_seq2 | 0.473 | 0.213 | 50.40% |
| stadtgarten_seq1 | 1.176 | 0.797 | 18.56% |
| stadtgarten_seq2 | 2.003 | 0.823 | 87.02% |

## 5. 局部运动及连续性

| 数据集 | 序列 | 1s RPE LIO→HF (m) | 10s RPE LIO→HF (m) | HF最大相邻位移(m) |
|---|---|---|---|---:|
| RTK-SLAM | construction_seq1 | 未提供 | 未提供 | 0.111 |
| RTK-SLAM | construction_seq2 | 未提供 | 未提供 | 0.098 |
| RTK-SLAM | stadtgarten_seq1 | 未提供 | 未提供 | 1.009 |
| RTK-SLAM | stadtgarten_seq2 | 未提供 | 未提供 | 1.497 |
| MSN-DE | 03_1128_outdoor_campus | 0.043 → 0.043 | 0.317 → 0.224 | 0.133 |
| MSN-DE | 07_1128_outdoor_campus | 0.121 → 0.150 | 0.898 → 0.946 | 1.769 |
| MSN-DE | 06_1128_outdoor_campus | 0.058 → 0.054 | 0.447 → 0.343 | 0.205 |
| MSN-DE | 01_0705_outdoor_open-sky | 0.095 → 0.096 | 0.260 → 0.185 | 0.159 |
| MSN-DE | 02_0702_outdoor_open-sky | 0.112 → 0.048 | 1.016 → 0.108 | 0.155 |
| i2Nav | building00 | 0.162 → 0.061 | 1.582 → 0.479 | 0.594 |
| i2Nav | playground00 | 0.089 → 0.022 | 0.868 → 0.049 | 0.106 |
| i2Nav | parking00 | 0.034 → 0.054 | 0.317 → 0.245 | 1.030 |
| i2Nav | building01 | 0.062 → 0.043 | 0.587 → 0.240 | 0.694 |
| i2Nav | street01 | 0.125 → 0.022 | 1.221 → 0.120 | 0.151 |
| i2Nav | street00 | 0.155 → 0.014 | 1.524 → 0.061 | 0.101 |
| i2Nav | street02 | 0.139 → 0.020 | 1.355 → 0.094 | 0.145 |
| i2Nav | building02 | 0.256 → 0.056 | 2.504 → 0.437 | 0.718 |

## 6. 协议与限制

- Ubuntu 24.04 / ROS2 Jazzy，原生1×回放，地图禁用，冻结前端和后端；同次回放纯LIO对照。RTK/MSN 与 i2Nav 的数据适配和质量门控不同。
- RTK：独立稀疏测量控制点87个；高程基准未最终确认，两种假设并列。新序列未证明与历史数据库字节完全等价。
- MSN：参考轨迹与GNSS可能相关；仅已准入的5条，不能代表全量；Campus07 水平误差恶化。
- i2Nav：初始20秒分别进行航向和平移对齐，留出区间评价；另有HF仅平移对齐伴随指标。参考独立性未确认，绝对地理精度未认证，历史缓冲计数不是精确回调计数。100%覆盖仅指选定共同区间，不是全序列。Street00/02各删除首时间戳的第二条重复记录，原始哈希与修复记录保存在转换契约。
- RPE为平移位移误差；最大相邻位移受采样率和真实运动影响，不等同于GNSS恢复跳变。

## 7. 优化与回归计划

P0：Building00垂直误差、Building02水平及局部异常位移、Parking00短时RPE恶化、Campus07水平误差、Stadtgarten连续性。Construction1垂直误差对高程假设敏感。Street三条、Playground00、Open01/02作为良好条件回归。先完成MSN Campus/Transition准入，再进行受控GNSS退化、运动补偿跳变、因子残差和姿态误差诊断；不依据单一序列调参晋级。

## 8. 可追溯证据

- [c3/rtk-summary.json](https://github.com/maizifei/slam-cloud-lab/blob/main/v2/benchmark_pair/c3/rtk-summary.json) — Git blob SHA `d340530d05668027d19eb27262eaf4797b49bb60`
- [c3/msn-summary.json](https://github.com/maizifei/slam-cloud-lab/blob/main/v2/benchmark_pair/c3/msn-summary.json) — Git blob SHA `0391c5e05ad4a30f2a9ad2dea2702a3caf0999f8`
- [c3/i2nav-summary.json](https://github.com/maizifei/slam-cloud-lab/blob/main/v2/benchmark_pair/c3/i2nav-summary.json) — Git blob SHA `66d683277e3ca8f5aea3ec67e61dece487c9eda5`
- [c2/c2a-ci-summary.json](https://github.com/maizifei/slam-cloud-lab/blob/main/v2/benchmark_pair/c2/c2a-ci-summary.json) — Git blob SHA `58e84f6e2549a94502c34490f380249a555622d7`

- i2Nav Building00 来自 C2-A（51087814317）；Building01/Parking00/Playground00：51361591424；Street01：51496384529；Street00/02：51510851844；Building02：51523647309。
- RTK 汇总：51265195967；MSN 汇总：51302948332，Campus03 原生运行51297351425。
- Parking01/02 无GNSS审计：51518151231。
