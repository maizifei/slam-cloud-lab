# 新数据集接入记录模板（复制后填写）

本记录用于补充 [接入 SOP](../ONBOARDING.md) 与 [数据契约](../CONTRACTS.md)，不替代现有冻结 recipe、数据准备凭证或执行审核。所有未验证项保持 `unknown / unverified / not_applicable` 并记录原因；不以默认参数、成功下载或诊断精度推断正式资格。

## 1. 基本身份与来源

| 字段 | 填写 |
|---|---|
| dataset canonical ID / 全称 | |
| 官方发布页、版本、许可证/使用限制 | |
| 来源 Provider / remote 路径 | |
| 所需 Secrets **名称**（不填值） | |
| 数据规模（全量/抽样/单序列）、Actions 时间/磁盘预算 | |
| source lock 位置与哈希范围 | |
| 数据适用的评测轨道及关键限制 | |

来源预检与实际 payload 必须分开记录。原始数据、真值、认证文件、凭据不提交到 Git。

## 2. 序列与地图库存

| canonical sequence ID | 历史 alias（唯一） | 采集 session / 场景 | source path | bytes | 实际 payload SHA256 / 发布者 hash | duration | 状态 |
|---|---|---|---|---:|---|---:|---|
| | | | | | | | discovered |

地图不是自动等同于查询序列。需要另行记录明确的 map/query session 配对及是否独立。

| query sequence ID | map session / asset ID | 来源（官方/独立采集/同序列） | map frame | 独立性/覆盖 | 资格 |
|---|---|---|---|---|---|
| | | | | unverified | |

## 3. 物理语义与数据合同

| 项目 | 已验证值与单位/方向/基准 | 证据及固定 commit/path/blob | 未闭合限制 |
|---|---|---|---|
| LiDAR 型号、topic/type、帧、扫描周期 | | | |
| LiDAR point time、scan/start/end 语义 | | | |
| IMU 型号、topic/type、rate、单位/轴约定 | | | |
| LiDAR/IMU/GNSS 时钟及同步、时间偏置 | | | |
| 外参 T_A_B 的定义（B 到 A）、测量方法 | | | |
| GNSS fix 类型、质量字段、datum、杆臂/航向 | | | |
| 参考类型、reference point、坐标、独立性 | | | |
| 地图坐标/独立性、覆盖、初始化规则 | | | |
| 归一化版本与 pinned source snapshot | | | |
| bag timestamp 与 header timestamp 关系 | | | |

不得以候选 IMU 换算比例或未验证 GNSS 时间关联冒充物理标定。评测器地面真值只属于 evaluator；算法端只可见明确允许的传感器、标定、地图及初值。

## 4. 接入路径与门控证据

| 门控 | 验收产出 | 状态（not_started/pass/fail/blocked） | 固定 evidence |
|---|---|---|---|
| Discovery | 官方来源、稳定 ID、适用轨道 | | |
| Source | 认证范围、实际读文件、完整 source lock | | |
| Inventory | 关键文件和序列清单、体量 | | |
| Contract | 物理语义、已知/未知/证据 | | |
| Normalize | pinned converter、原/目标 inventory、bundle manifest、每文件 SHA256 | | |
| Verify | payload 完整性、topic/type/count、点/时间语义 | | |
| Consume | cold publish/warm restore、角色白名单、真实只读消费、独立 evaluator | | |
| Qualify | 最小运行与全序列回放、关联及参考限制、失败证据 | | |
| Register | registry provenance、独立 ID/alias、生成目录、CI | | |
| Review | 精确 recipe/track/sequence/profile/map 配对、执行范围 | | |

源锁、转换收据、几何资产锁、运行收据之间必须通过明确的 ID/哈希串联；不覆盖旧结果，不把短期缓存当永久数据保存。

## 5. 提交与评测申请

- [ ] 来源与版本有清晰授权、冻结证据及可复现获取路径。
- [ ] registry 中 canonical ID 不重名、alias 不歧义、证据 fixed commit/path/blob。
- [ ] 生成目录与一致性检查：`python -m datasets.cli render` 和 `python -m datasets.cli validate --check-doc`。
- [ ] 数据准备凭证可验证（参考与算法输入隔离）；原始提交无凭据/原始数据。
- [ ] 每条轨道明确 status、reference scope、物理限制；未知不自动晋级。
- [ ] 有实际 scope-aware 执行凭证时，才另行审核精确路由/请求；发现目录与数据准备通过不等于运行资格。

审阅后的现有路线可使用 `datasets.benchmark` 查询规划；只有明确提交、并通过相应 gate 的 reviewed dispatch 请求才能触发对应实际矩阵运行。新数据集、新配置、新地图配对必须先补齐各自资格，不可直接套用其他数据集的参数或准入结论。

## 6. 结果与保留问题

| task/run | 路径与证据哈希 | 实际运行结果（注明抽样或全序列） | 可主张的结论 | 仍阻塞事项 |
|---|---|---|---|---|
| | | | | |

最后审阅人：____　数据准备资格：____　独立运行资格：____　正式评测晋级：____。

不允许只依据计划、诊断结果、缓存恢复或候选数据准备勾选正式评测晋级。
