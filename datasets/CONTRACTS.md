# Dataset Contracts

## Registry v1 discovery schema
`catalog/registry.json` 是统一发现索引，`schema_version=1` 与 V1 historical registry 的版本号是不同 schema。以 `schemas/registry.schema.json` 和 `cli.validate` 为结构及一致性检查入口。

- dataset: id/name/provider/source（URL、Secret 名称、source lock ID）、evidence、sequences、notes。
- sequence: canonical id、aliases、stage、evidence、tracks、bundle_route、notes；源文件 hash scope 必须说明 publisher metadata 或实际 payload。可选 duration/source_file 不代表其他属性已验证。
- evidence: 机器可读 provenance ID，解析到 commit/path/blob SHA；review 表示已审阅内容或仅见路径。Git blob SHA 不是 raw data SHA256。
- track: status/reference/evidence/notes。缺失轨道 = 未索引可核验结果，不表示明确不可用。
- bundle_route: null 或 v2_data_legacy；后者仅映射已有 v2/data/catalog.json 的精确序列，不能自动执行。
- generic_execution=false、automatic_promotion=false、reference_evaluator_only=true 是本阶段不可放宽的 policy。

| 状态 | 语义 |
|---|---|
| discovered | 仅发现 |
| inventoried | 已有序列/文件清单记录；未宣称完整下载 |
| historically_replayed | 已有冻结评测结果 |
| diagnostic_replayed | 有受限诊断试验/数据准备收据 |
| historical_result | 已有配对控制结果，非通用 LIO recipe |
| frozen_reproduced_strict | C3 冻结精度及严格关联通过；参考语义与原门限保留 |
| frozen_reproduced_diagnostic | C3 精度复现、严格关联例外 |
| diagnostic_only | 诊断使用，未闭合正式物理或参考门 |
| branch_execution_diagnostic | 专项分支执行已有收据，不是通用执行许可 |

## Data-plane contract（继续采用现有 v2 格式）
已有实现 `v2/data/bundle.py` 与 `v2/data/common.py` 定义 `bundle-manifest.json`、sensors/、reference/、calibration.json、conversion.json、source-receipt.json。检查全部文件 SHA256、topic type/count、来源与转换 snapshot；保留既有 contract_key 算法和 pinned converter，不把发现索引字段加入旧 hash 输入。独立地图/图像可在未来新的版本化 bundle profile 中扩展，不能强制旧包改结构。

物理约束：源时间与 bag/header 双时钟保留；LiDAR 点时/scan start/end；IMU SI 与轴约定；明确 T_A_B 方向、观测位置和参考点、GNSS datum/质量/杆臂；地图来源/独立 session/坐标/覆盖；reference 类型（稀疏点、条件位置、局部稠密、SE3、独立性）。评测器可读 reference，运行时只暴露传感器、标定、声明的地图和允许的初值。不得用 GT 构造后续算法输入，禁止将未验证绝对位姿和条件参考汇总为跨数据集 RMSE。

## Execution admission（独立决策）
只读发现索引不替代已有 immutable recipe gate。未来通用 prepare/verify 路由需要独立验证 source, conversion, calibration/reference, runtime 和 recipe pins；诊断结果不自动晋级。必须区分 cold source、cache/artifact 恢复，且验证 exact payload hashes；不能认为 GitHub Cache/Artifact 是永久镜像。
