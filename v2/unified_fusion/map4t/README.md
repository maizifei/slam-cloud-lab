# Map-4T — Stadtgarten：源地图诊断、局部匹配与真实 HF H/G 对照

## Map-4S 收口（run 52954652269）

6 个作业成功、2 个失败。两条原速纯 LIO 全量回放及 IMU/LiDAR 回调顺序均通过；Seq1 独立源地图 809441 点，未做闭环。地图全局资格为否：GNSS-ENU 训练/留出 0.255264/2.842938 m（门限 0.25/0.30 m），独立 Survey-UTM 0.407288/0.605651 m。查询重叠筛选因此未执行注册，不能解释为物理区域不重叠。两失败皆为 sidecar_audit.py:10 断言错误（行数含一行注释表头，与数值观测数差 1），非下载或实际 GNSS 观测失效。原产物均已校验 ZIP digest、成员树，并锁定。原 Map-4S 结果和 Construction 稀疏对照保留在 MAP4S_CLOSEOUT.json。

本地复算：Seq1 16029 文本行/16028 观测/8720 fixed；Seq2 8769/8768/3541。固定解最大间隔 251.7/192.0 s。源全程鲁棒训练（不使用留出集做拟合）仍不通过（2.845 m 留出）；前 120 s 训练 0.03814 m / 留出 0.07171 m，提示局部几何可诊断但不证明全局地图合格。末段 1400–1600 s 固定配准残差 3.769 m，最大 14.484 m；源测量跳动与累计漂移仍须区别，不能直接定因。独立 survey 留出残差也保留。

## Map-4T 执行图

- Seq1/Seq2 GNSS 时间线各自独立；准确区分注释行与数值观测。
- 源-only 地理配准分析：原固定 60/40、Huber 训练-only IRLS、固定历时窗口、逐点独立 survey 留出。原全局门限与否决不变。
- 120 s prefix 子图几何 shadow：依据源自身局部 GNSS split，重新建仅包含 Seq1 首 120 s 的点云。查询观测用 30 s 拟合与 15 s 留出作为独立诊断 seed（本地观测初 15 s 运动不足；插值配对最大间隔放宽到 0.6 s，仅 shadow），同一 K12-MS-guard；不读取查询真值，不入 HF，不宣称通过全局初始条件、绝对精度或实时延迟。
- Seq2，共享原始数值 IMU 175191、LIO 8628、fixed 3541 中 3540 在 IMU 时间范围进入 tape。IMU 使用已归档 SI 值（scale=1，非新物理标定）；LIO 四元数仅单位化（最大原始 norm 误差 0.00016749）；保留原始观测时间戳，LIO/GNSS 送达为 source+50ms 后首个真实 IMU tick。不声称原始 CDR 或接收延迟，重序列化后 H/G 共用 CDR 完全一致。GNSS 方差沿用临时 0.04/0.04/0.09 m² 假设，不以 BLT 字段为协方差；IMU orientation unavailable；无合成 tail。末尾观测的真实 80ms 延时可用性单独计数。
- H = IMU + LIO；G-native = IMU + LIO + receiver-fixed GNSS。共享输入准备完成立即并行实际 1x ROS2 后端回放；地图、anchor、fixture 完全关闭。冻结的 HF core/diag adapter 使用 Map4M 已签名产物，同一参数、前后运行时二进制校验。仅此前回放脚本的超时由 740 s 调到 1200 s（序列长 876 s）。测量关联 gate 25ms 不改；区分实际 buffered、adapter attempted、startup rejection、真实末尾不可达；记录连续性和优化更新。
- 配对审计只在真实输出上验证共用 CDR、实际因子与 no-map 不变量。GNSS 方差、时间因果建模和地理配准暂未获得正式评测资格。无查询真值参与运行。绝不将本轮 shadow 或 H/G 的机制结果升级为正式定位精度。

R4、17 条冻结基线、原融合核心、旧 run 均不修改。本轮新增文件独立；下一轮根据实际 H/G 与 shadow 结果，决定源地图闭环/分块修复及地图因子实际入图路径。
