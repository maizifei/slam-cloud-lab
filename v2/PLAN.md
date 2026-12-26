# slam-cloud-lab v2 任务计划

更新时间 2026-12-22（北京时间）。**P0 已完成并验收，P1 已启动，按 V2-04 → V2-05 → V2-06 → V2-07 顺序推进。**此表为 v2 研发主线。每项完成时记录提交、Actions Run、证据和未决事项。保留所有 v1 冻结分支，禁止自动晋升算法。

| ID | 优先级 | 任务 | 验收标准 | 状态 |
|---|---|---|---|---|
| V2-00 | P0 | 建立开发任务线 | v2 分支、计划表和明确的后续验收条件 | 已通过 |
| V2-01 | P0 | 历史证据收口 | 临期 Run12、Run14、B1/B2 原始 ZIP 校验及备份；历史 Run/Attempt/Artifact 索引；小型指标与参数持久化 | 已通过（紧凑证据及原始关键备份） |
| V2-02 | P0 | 每轮实验自动归档 | 成功、失败、取消、重复执行均有独立记录；缺失证据显式标记；可查询 SHA、指标及产物 | 已通过（真实回放自动归档） |
| V2-03 | P0 | 统一请求与可执行计划 | A 的 6 序列 24 案例等价；重复、未知变体、错误频率、无合格案例、未验证 SHA 下载前拒绝；请求驱动工作流选择；发出实际执行回执 | 已通过（计划、CI、真实调度与回执） |
| V2-04 | P1 | B2 兼容回放及共用 GNSS 模块 | 原基线与共享 Gate 的真实数据配对验证，检查因子关联、权重和轨迹；统一策略代码，兼容配置保留 | 通过（RTK/MSN 原速和 i2Nav 1×；2× 不具备资格） |
| V2-05 | P1 | Campus07 重复性 | 固定输入与配置的重复试验；定位关联和因子序列差异；i2Nav 单独 1× 验证 | 通过（筛查门槛；非确定性保留已知风险） |
| V2-06 | P1 | 数据来源和标准化分离 | 抽取 provider、包转换和独立参考；新增同格式序列无须改算法或 YAML；冷恢复/缓存校验通过 | 已通过（A/B1/B2-R 集成验收；跨 Run 存储仍有期限） |
| V2-06-C | P1 | FusionPortableV2 数据源扩展与适配 | rclone 经 Actions 认证读取、完整下载、独立 bundle 与恢复、原速融合资格；按场景能力登记，不改变旧数据集或算法 | 阶段收口（C1/C2-A/C2-B/C3-A/C3-B-A 通过；C3-B-B-R 三臂准确投递与运行资格通过；C3-C 数据质量与条件参考审查通过，GNSS/独立 reference 未获资格；C3-D1 坐标诊断、C3-D2 完整新序列索引通过；C4-A payload 语义通过；C4-B-R 完整标准化和两臂60s LIO runtime 通过；C4-C max_end 全长通过、max_start 末尾2帧丢失；C4-C-R 两臂完整回放资格通过；C4-D1 条件参考评价通过；C5-A能力准入通过；两序列 runtime/conditional 通过，GNSS/独立精度/正式融合资格阻塞，待明确语义证据再推进） |
| V2-07 | P1 | 地图链路修复 | 固定地图前端重复性及健康观测 HF 隔离检查；独立局部里程计和地图位姿接入；禁用 GNSS 的 B 合格 | 进行中（A1-R 短窗通过；R2 字段语义通过但通信门控失败；R4 全长重复完全一致但发散；A1-D1 90s 三臂通过；R5 完整输入仍发散；D2 确认初值敏感、五臂定位均未通过；转独立 LIO+地图观测；A2-A-R 局部 LIO/原子 packet/隔离通过，59/59 map low overlap；A2-B1 重力初值改善但健康门未过；A2-B1-D 稠密匹配34/59 vs 2/59，历史C高地图支持；A2-B2-A 留出52/54 vs 35/54但启动支持/区分度失败；本地全航向搜索47.5°、启动100%、固定变换留出中位99.94%；A2-B2-B 输入与真实匹配器构建通过但隔离脚本失败、未进入搜索/配对；A2-B2-B-R 正式三臂通过（54/54留出、0.106m残差、启动47.5°）；A2-B2-C1 七臂验收通过、35异常零误接受、全部首个正常包恢复；C2正式验收通过；A2-C0-A/R 两次环境兼容拦截（Git ownership、Jazzy clock QoS），A-R2 同条件重试，C0-B HF短窗待解锁，B尚未合格） |
| V2-08 | P2 | 统一三种融合配置 | 单代码基座，A/B/C 明确观测语义、初始化与源可用性；C 地图-ENU 注册和切换测试；FPV2 仅进入经资格验证的配置 | 待开始 |
| V2-09 | P2 | 能力驱动 benchmark | 场景级注册、按配置生成矩阵、留出场景、跨配置配对消融；含合格的 FPV2 场景；无合格案例显式拒绝 | 待开始 |

## P0 边界

- 原有三套可复用 v1 配方作为经过验收的执行器保持原样。v2 计划用完整内容哈希约束配方，允许按数据集选择；每个执行器目前仍执行其固定序列/变体/频率/倍率。任何未验证候选 SHA 或请求与实际配方不符时直接失败。
- P0 不改变 HF 估计器、默认权重或历史基线。数据集/序列/API 和通用候选版本的细粒度扩展在 P1/P2。
- 小型证据保存在 `evidence/v2`。较大地图、轨迹不进入公共 Git。原始关键 ZIP 私有备份及 Actions 90 天恢复包用于 Run14 后续。完整重放产生的新数据与诊断包仍受数据使用权限及存储保留期限约束。
- 实验持久化记录与算法质量结论分别管理。Actions 成功不自动代表精度合格。

## P0 已获得证据

- 开发分支 `feature/slam-cloud-lab-v2`，独立归档分支 `evidence/v2`。
- [首次历史归档](https://github.com/maizifei/slam-cloud-lab/actions/runs/50587738668)：通过，123 个完整 job 元数据记录、196 个产物记录，95 个产物已抽取紧凑证据。其余按状态区分无白名单成员、延后处理、体积限制等。
- [A 轮预览](https://github.com/maizifei/slam-cloud-lab/actions/runs/50588004260)：通过，计划 24 个案例、三个重型子工作流均正确跳过。
- [P0 CI](https://github.com/maizifei/slam-cloud-lab/actions/runs/50588004311)：通过，验证请求和归档契约。
- [Run14 恢复包](https://github.com/maizifei/slam-cloud-lab/actions/runs/50588004266/artifacts/17350846022)：原始四个 ZIP 的摘要与历史 Artifact 一致，保存 90 天。另有文件库中 12 份关键历史 ZIP 的私有备份，校验和见 historical-backup.json。
- [PR #1](https://github.com/maizifei/slam-cloud-lab/pull/1) 已合并 main。v1 工作流逐字节保持原样，v2 保存独立配置和归档。
- [main 计划预览](https://github.com/maizifei/slam-cloud-lab/actions/runs/50588234150) 已通过新版按 attempt 命名的计划和回执。
- [P0 真实调度](https://github.com/maizifei/slam-cloud-lab/actions/runs/50588249667) 已通过。单独选择 i2Nav Building00 的四变体完整 2× 回放，实际 RTK-SLAM 和 MSN-DE 作业跳过。实验条件已写入请求 `V2-P0-EXEC-I2NAV.json`。baseline、strict_cov、innovation、recovery、统一比较、执行回执全部成功，未自动晋升任何配置。
- [历史补录](https://github.com/maizifei/slam-cloud-lab/actions/runs/50588359513) 已通过，账本有 138 次执行记录、204 个产物，160 个 compact_saved。临期的三份早期 jazzy-build-evidence 已提取 51、27、19 份紧凑文件。无可归档成员、原始大包或未归类探测产物明确记录原因。
- [恢复包续存验收](https://github.com/maizifei/slam-cloud-lab/actions/runs/50588484091/artifacts/17350761449) 已通过，强制从前一个恢复包重建，四个原始 ZIP 均校验通过。每周检查，在距离到期不足 21 天时续存。

## P0 收口与下一步

- [最终 CI（11 项检查）](https://github.com/maizifei/slam-cloud-lab/actions/runs/50588699583) 全部通过。
- [真实执行回执](https://github.com/maizifei/slam-cloud-lab/blob/1b6a8efe1579ff057c7827f4248c922b448422cc/v2-ledger/artifacts/17350973259/files/execution-receipt.json)（证据位于 evidence/v2 分支）：计划和实际作业状态完全一致，计划 4 案例，4 个回放作业全成功；缺失预期产物 0，`dispatch_integrity_pass=true`，`promotion=false`。
- [真实回放自动归档](https://github.com/maizifei/slam-cloud-lab/actions/runs/50589771427) 成功（workflow_run 自动触发），本轮 8 个产物均为 compact_saved，包括输入准备、四组融合证据、[对比结果](https://github.com/maizifei/slam-cloud-lab/blob/1b6a8efe1579ff057c7827f4248c922b448422cc/v2-ledger/artifacts/17351371353/files/comparison.json)、可执行计划和回执。
- [收口账本快照](https://github.com/maizifei/slam-cloud-lab/blob/1b6a8efe1579ff057c7827f4248c922b448422cc/v2-ledger/INDEX.md)：146 次 Run/Attempt 记录、211 个产物记录，其中 166 个已保存紧凑证据；22 个无白名单成员、17 个未分类仅元数据、1 个超体积限制、5 个原始数据/恢复包不直接归档。索引不是完整数据仓库。
- [持续更新实验索引](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/INDEX.md)。以 Run ID、Attempt、实验请求 ID 或分支/SHA 查找证据。原始大包仍需在 Actions 有效期内下载，或由已验证的私有备份/专门恢复包恢复。
- P0 只验收三套固定执行器的计划能力、i2Nav 四变体的实际调度以及证据收口，不把其他两套执行器在 v2 下的真实回放或算法质量验收视为已完成。P1 从 V2-04 开始，首先限制改动范围并执行 B2 与共享 GNSS Gate 的配对兼容回归，再推进 V2-05/V2-06/V2-07；不改变已验证的 v1 默认基线。

## P1 · V2-04-A 兼容回归（阶段性收口）

- [请求及门槛](p1/request.json)：RTK-SLAM Construction01 10 Hz 原速、MSN-DE Campus06 1 Hz 原速、i2Nav Building00 1 Hz 2×。每组使用原有 recovery 策略，legacy/shared 两臂在同一 runner 和同一只读归一化输入上顺次执行，三数据集并行。RTK/MSN 的 C00 均使用历史 e2c_default；i2Nav 独立使用原 recovery。只改门控实现，不改权重、Hold、连续性、外参、图、前端或回放倍率。
- 共享 C++ Gate 迁入 `v2/algorithm/gnss_quality.h`，从 B2 精确复制。三类冻结头、estimator 哈希均校验；重编译两个隔离 adapter，保留原有底层缓存。策略参数显式选择 native_10hz/msn_1hz_legacy/i2nav_1hz_legacy，不将两个 1 Hz 策略混同。
- 接纳时间戳、原因/状态、实际 sigma、提交与因子关联、同时间全局轨迹差异、RTK/MSN exact callback 为门控；i2Nav 运行完整性沿用原门控，因子比较需实际日志。兼容性工程筛查阈值预先固定于请求（不是产品精度验收标准）。两组 LIO/局部 HF 轨迹差异独立报告。原版与共享版比较不能代替 V2-05 同版本重复性验证。
- 没有自动晋升。保留历史 v1 workflow、源码和构建参数，P1 临时执行器以其冻结配方为基础；P1-06 再统一构建、获取和回放编排，不提前重构所有链路。
- [V2-P1-04-A 自动调度](https://github.com/maizifei/slam-cloud-lab/actions/runs/50614475263) 已启动（提交 `e06cbfe36006e7549286c62b99583c897ea625bf`）。[冻结 B2 等价性与三种迁移契约](https://github.com/maizifei/slam-cloud-lab/actions/runs/50614475263/job/156178032809) 已通过；[P0 回归 CI](https://github.com/maizifei/slam-cloud-lab/actions/runs/50614475229) 通过。三数据集真实配对正在执行，不提前宣告 V2-04 通过。
- A 轮 RTK-SLAM 在真实构建阶段前严格源码校验拦截，未开始融合回放；根因是冻版本实际执行额外运行 R2R2 可靠传输/回执和 E2D 参考系随机游走两组 adapter 源码补丁，B2 原预检只覆盖生成阶段；同时冻版 replay.sh 要求 C00 等叶目录绑定 DDS domain。A-R 仅修复执行集成：校验实际 replay 阶段的完整 header/estimator SHA，预检从冻结脚本精确推导两组初始化，保留 C00 目录；加入实际 factor-buffered 日志检查。不改变 B2 共享策略和门槛。RTK/MSN 重试，i2Nav A 轮保持运行，不重复提交。
- [V2-P1-04-A-R](https://github.com/maizifei/slam-cloud-lab/actions/runs/50616158546) 由提交 `df4fa7b07f7ef3d8f9c44d549631fb1791455ef3` 自动触发并排队（等待 A 轮结束）。本地实测从冻结脚本提取 adapter 编辑，native 与 MSN 完整 replay 阶段的 SHA 和迁移均通过，自动化预检再次验证后才重跑。不要求用户手工触发。等待两轮报告；V2-05 尚未启动。
- A 轮最终结果：RTK/MSN 同一 replay-stage SHA 防护失败；i2Nav 两臂完整运行，1100 左右质量事件中的共同时间戳为 1099/1099，提交 880/880（时间戳完全一致），880/880 OEM7 因子成功关联，LIO 差异为 0，全局轨迹差异 RMS 0.2945 m、P95 0.8159 m，全部轨迹门槛通过。但完整原因/状态/接纳一致率 97.09% < 98%，实际 sigma 相对差异 P95 16.31% > 5%。冻结门控算法等价性与闭环运行等价性必须区分；不提升候选。A-R 预检（实际 replay 阶段哈希、五种 B2 等价性）通过，并已启动 RTK/MSN 重试。新增只读诊断 I2-DIAG 用原始 ZIP SHA 校验后定位最早状态/门控差异，不放宽门槛。
- [I2-DIAG](https://github.com/maizifei/slam-cloud-lab/actions/runs/50617471079) 已通过：接纳决策 1099/1099 完全一致，原因不同 32 次、状态 20 次。首次原因变化在首个 Gate 日志后 426 s，但 HF 局部轨迹在首个 Gate 前 47.14 s 已有微小差异、前 19.59 s 已出现 >1 cm 差异；首次 Gate 输入的 residual 与 covariance age 已不同（0.0962 vs 0.1103 s）。这表明闭环差异先于 Gate 输出差异，不能归因为共享 Gate 的状态机逻辑修改。先复用 P0 的同版本 recovery 原始结果做同条件跨 Run 重复性诊断；不放宽兼容门槛，不宣布 V2-04 完成。
- [I2-REPEAT](https://github.com/maizifei/slam-cloud-lab/actions/runs/50617741790) 已通过诊断执行：严格校验 P0 与 A 的归一化输入哈希、上游 SHA、有效配置及 2× full recovery 条件。在两次**同一旧实现**跨 Run 比较中，门控完整决策一致率 97.27%、sigma 相对差异 P95 19.77%、全局轨迹差异 RMS 0.3040 m；同样未满足预设 98%/5% 门槛。相比旧版/共享版 97.09%/16.31%/0.2945 m，已确认旧版本本身具有同量级闭环重复性波动，不能将 A 的差异归因于共享 Gate。该结果是跨 runner 诊断，不是同 runner 多轮统计，也不据此调整门槛。i2Nav 兼容迁移的源码/决策等价性已获证，严格闭环资格仍未通过。待 A-R RTK/MSN 实际结果后收口 V2-04，再处理 V2-05 的控制变量重复性；不晋升任何新版本。

- [自动归档账本](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/INDEX.md) 已核验 A、I2-DIAG 和 I2-REPEAT 产物写入 evidence/v2。收口时快照 `fc474c6805455ab334a3760f42fca6440ecf2693`：163 次 Run/Attempt、228 个产物、183 个紧凑证据，A-R 尚在运行。直接查阅 [i2Nav A 对比](https://github.com/maizifei/slam-cloud-lab/tree/evidence/v2/v2-ledger/artifacts/17362253583/files)、[首次差异诊断](https://github.com/maizifei/slam-cloud-lab/tree/evidence/v2/v2-ledger/artifacts/17363130044/files)、[同版本控制对照](https://github.com/maizifei/slam-cloud-lab/tree/evidence/v2/v2-ledger/artifacts/17361674941/files)。下一次先检查 A-R 的真实回放与严格门控，不重复 i2Nav 完整比较，不绕过重复性阻塞。

### V2-04 A-R 真实回放收口

[A-R 完整运行](https://github.com/maizifei/slam-cloud-lab/actions/runs/50616158546) 六个作业成功。核对自动归档中的实际 comparison.json，两个 compatibility_pass 均为 true，回放输入、有效参数、GNSS 提交时间戳、实际 buffered factor、关联和回调完整性均通过。沿用原先 98% 决策一致率、5% sigma 相对差异 P95 等筛查门槛，未放宽。

| 指标 | RTK-SLAM Construction01 | MSN-DE Campus06 |
|---|---:|---:|
| Gate 事件共同时间戳 | 1670/1670 | 304/304 |
| 完整决策一致率 | 100% | 98.3553% |
| sigma 相对差异 P95 | 7.34e-8 | 4.34e-7 |
| GNSS 因子提交 | 1651/1651 | 287/287 |
| LIO 位置差异 RMS | 0 | 0 |
| HF 全局位置差异 RMS | 0.000620 m | 0.042025 m |
| HF 全局位置差异 P95 | 0.00002794 m | 0.006499 m |
| HF 全局位置差异 peak | 0.024109 m | 0.509922 m |

MSN-DE 仍有 5 次完整门控决策不同，sigma 相对差异最大 9.63（约 963%）；P95 门槛通过不等价于尾部完全一致。保留为重复性治理待查项，不晋升。i2Nav 已有同版本重复运行同量级差异证据，因此转入 V2-05 验证原速和同 runner 固定二进制；V2-04 共享源码迁移已实现，RTK/MSN 已取得资格，i2Nav 2× 严格闭环资格未通过、不得默认为已验收。只有重复性门控结果支持时才进入新版本资格验证，不改 V1 默认和 P0 冻结配方。

- [RTK-SLAM comparison.json](https://github.com/maizifei/slam-cloud-lab/blob/b120e15a91da644363fb46fa24c206b5ff765115/v2-ledger/artifacts/17363244299/files/pair/comparison.json)
- [MSN-DE comparison.json](https://github.com/maizifei/slam-cloud-lab/blob/b120e15a91da644363fb46fa24c206b5ff765115/v2-ledger/artifacts/17363429100/files/pair/comparison.json)
- A-R 八个产物已自动归档紧凑证据，账本快照 b120e15a91da644363fb46fa24c206b5ff765115，167 次 Run/Attempt、232 个产物、187 个 compact_saved。

## P1 · V2-05-A 重复性治理

[固定请求](p1/repeat/request.json)，MSN 与 i2Nav 并行。先不改任何融合参数或估计器逻辑。

- Campus07：冻结 Run13 1 Hz C00/e2c_default，1× 完整回放，三次使用同一 runner、同一 R2R2/E2D adapter 二进制、同一 LIO 二进制、同一已转换 bag。每次 exact callback 回执校验、相同 C00 DDS domain、比较三组两两差异。原 RTK-only 平移校准的条件 ENU 天线参考，共同参考时间戳上报告三次 RMSE 及极差，不能当作独立 GT 或显著性检验。
- i2Nav Building00：冻结旧 recovery 模式改为单独 1× full，先同 runner、同一 binary 连续两次完整回放；与 P0 历史 2× 结果分开报告，不将倍率与候选算法同时改变。若两次旧版重复性过关，再自动执行一次共享 Gate 1×（同输入/同 runner，候选 binary 独立构建），与两次旧版分别比较；否则记录明确 skip，不额外重复消耗资源。不自动晋升。
- 继承 V2-04 相同预设量化门槛；额外记录首个 HF/LIO/门控输入差异、原因/状态、sigma 尾部、实际 buffered factor 的关联状态时间戳（不是未记录的 GTSAM key ID）、factor status 顺序摘要和 quaternion 角差。时间戳/顺序差异用于定位机制，不把单次时序差异自动归因为算法错误。
- 诊断程序的执行成功与 repeatability_pass/candidate_compatibility_pass 严格区分。二进制、参数、数据质量、回放和证据缺失均不能获得通过。三次/两次重复仅适合筛查和定位，不能据此估计可靠总体方差。先评估实际结果再考虑调度或算法修改，V2-06 和 V2-07 尚未推进。
- [V2-P1-05-A](https://github.com/maizifei/slam-cloud-lab/actions/runs/50622526352) 已自动触发（提交 b7ddbe2c5d000290bf32d4b9640c7f77cba3db34）。[预检](https://github.com/maizifei/slam-cloud-lab/actions/runs/50622526352/job/156203152858) 与 [P0 CI](https://github.com/maizifei/slam-cloud-lab/actions/runs/50622526270) 已通过，Campus07、i2Nav 并行准备。另增加 P1-04 原始产物 SHA 校验后的轻量回溯诊断，验证新关联时间戳解析器并定位 MSN06 sigma 尾部，不重复真实回放。
- [V2-P1-05-A-PRIOR-DIAG](https://github.com/maizifei/slam-cloud-lab/actions/runs/50622756362) 已完成并自动归档，[完整诊断 JSON](https://github.com/maizifei/slam-cloud-lab/blob/c20fdb1142adbafa16fa7ee6c3622d600ad13cf8/v2-ledger/artifacts/17365110072/files/comparison.json)。三份原始产物的 SHA 均校验通过，验证真实日志的关联时间戳解析。RTK 8922、MSN 6566 个 matched buffered 因子的关联状态时间戳完全一致，factor status 日志顺序一致；MSN 有 5 个 sigma 相对差异超过 5% 的 epoch，最大 963.15% 出现在首个 Gate 后 542 s，legacy trusted/innovation_pass vs shared candidate/soft_recovery（sigma_x 0.0300 vs 0.3186 m），故不能只看 P95。i2Nav 13312 个匹配 buffered 因子全部状态一致，但 11304 个关联状态时间戳差异 >1 us，关联偏移差 P95 19.96 ms，日志中的因子状态顺序不同。HF 局部轨迹 >1 cm 差异早于首个 Gate 19.59 s，LIO 位置仍完全一致。这是回放/后端状态关联不一致的证据，尚不能单凭此确定调度、初始化或优化器底层的唯一原因。P1-05-A 的 i2Nav 1× 同版本控制实验继续运行；不抢跑新调参实验。

### V2-05-A 验收与阶段性结论

[V2-P1-05-A](https://github.com/maizifei/slam-cloud-lab/actions/runs/50622526352) 六作业成功，8 个产物已归档索引。MSN 3 次（3 个配对）、i2Nav 原速 2 次（1 个配对）全部 repeatability_pass=true；i2Nav 自动执行共享 Gate 候选，与两次旧版均通过 candidate_compatibility_pass，原门槛未改。证据：[MSN 重复性](https://github.com/maizifei/slam-cloud-lab/blob/a209d7f8878cc5241fa4f13b15b9cdcc41ca34b0/v2-ledger/artifacts/17366342778/files/repeat/repeatability.json)、[MSN 条件参考](https://github.com/maizifei/slam-cloud-lab/blob/a209d7f8878cc5241fa4f13b15b9cdcc41ca34b0/v2-ledger/artifacts/17366342778/files/repeat/paired_metrics.json)、[i2Nav 重复性与候选](https://github.com/maizifei/slam-cloud-lab/blob/a209d7f8878cc5241fa4f13b15b9cdcc41ca34b0/v2-ledger/artifacts/17367517329/files/repeat/repeatability.json)。

| 配对 | 决策一致率 | sigma 相对 P95 | HF 全局位置差异 RMS | P95 | peak |
|---|---:|---:|---:|---:|---:|
| MSN r1/r2 | 100% | 2.24e-8 | 0.00414 m | 0.00724 m | 0.13058 m |
| MSN r1/r3 | 99.6633% | 6.03e-12 | 0.33703 m | 0.74073 m | 1.96709 m |
| MSN r2/r3 | 99.6633% | 2.25e-8 | 0.33687 m | 0.74052 m | 1.96674 m |
| i2Nav r1/r2 1× | 98.1802% | 0.2310% | 0.02426 m | 0.03619 m | 0.54180 m |
| i2Nav r1/candidate | 98.9081% | 0.2799% | 0.02077 m | 0.04846 m | 0.54208 m |
| i2Nav r2/candidate | 98.7261% | 0.2093% | 0.02262 m | 0.04825 m | 0.32826 m |

全部 LIO 轨迹字节一致；MSN 6183、i2Nav 13312 个匹配 buffered 因子关联状态时间戳完全一致。i2Nav 原速的同版本 RMS 2.43 cm，候选 2.08/2.26 cm，相较此前 2× 同版本 30.40 cm 和候选 29.45 cm 明显改善；跨 Run 与同 runner/原速条件同时变化，不能量化回放倍率的独立因果贡献。原速下 i2Nav 仍有 factor status 日志顺序和 covariance age 差异、sigma 尾部最大 257.2%。MSN 同版本 r3 全局轨迹差异最大 1.967 m（接近 2 m 门槛）；560 个公共 ENU 天线条件参考 RMSE 为 2.05082/2.05146/1.81755 m，极差 0.23391 m；sigma 单个 epoch 尾部最大 314.5%，首个 Gate 前 HF 已变化，关联时间戳相同。因此仅确认工程筛查资格，不声称确定性或解决 HF 底层调度问题，RMSE 改善小于既有重复波动不能单轮晋升。正式后续基准优先使用原速；i2Nav 2× 仅保留历史及探索试验，未通过兼容资格。无算法晋升、保持 v1 默认。V2-04/V2-05 阶段收口，V2-06 可继续。

## P1 · V2-06-A 独立数据层

三类已验证数据源保持既有源锁与传感器语义。新增 `v2/data` 数据源注册、provider 接口、数据格式 normalizer、统一只含 sensors 的 ROS2 bag、隔离 reference 和 calibration、转换与源回执、内容哈希/实际 SQLite topic/type/count 验证。CLI 分为 plan/acquire/recover-check/normalize/verify；真实 job 不构建 HF、Super-LIO 或 GTSAM。RTK 仅构建 Livox 自定义消息 wire schema，不引入完整驱动。MSN 冻结转换器只迁出物理标定及 PC2/CustomMsg 解码配置依赖，严格源片段匹配，不再写入算法 YAML。i2Nav 首选经 hash 校验的 normalized/现有工作流产物，其次 reduced cache，否则使用锁定 OneDrive 清单的独立获取与 ROS1 reduce/ROS2 转换。
- [数据请求](data/request.json) 初次选 RTK Construction02 和 MSN Campus07 冷取及完整转换，i2Nav Building00 恢复/校验。三案例独立并行，真实计数与冻结历史验收一致，无重型融合回放；不把历史恢复报告成新下载。
- 同格式已经注册的 RTK 三序列和 MSN 两序列可直接换请求矩阵；新增未登记序列必须提供校验与预期计数，对于不同传感器/语义需新增或扩展 normalizer。Kaggle 当前冻结 Campus 多卷格式；OneDrive Building00 冻结转换器仍需为新场景验证时间基准/外参和 source spec。不是宣称所有新数据集已无需修改适配代码。
- 本轮只上传紧凑数据包 manifest、source receipt、conversion、calibration，不重复上传或缓存大型完整数据，避免挤出已有效的 v1 缓存。下一阶段 V2-06-B 接入独立 runner consumer 与按 contract key 的持久化/缓存策略，验证不读取 reference、端到端真实融合回放、同内容 parity 和冷/热缓存；A 的真实结果未完成前不称 V2-06 已通过。


- [V2-P1-06-A 自动调度](https://github.com/maizifei/slam-cloud-lab/actions/runs/50632085721)，提交 `f075363d3788f3feec530645181b5097c52e134d`。[数据契约预检](https://github.com/maizifei/slam-cloud-lab/actions/runs/50632085721/job/156232959447) 4 项测试、请求解析均通过；[P0 回归 CI](https://github.com/maizifei/slam-cloud-lab/actions/runs/50632085781) 通过，三组真实数据准备正在执行。V2-05-A 八个产物均已核验 compact_saved（包括 raw ZIP 的紧凑成员，不等于原始 ZIP 永久保存）。

### V2-06-A 结果及定向重试

[A 完整运行](https://github.com/maizifei/slam-cloud-lab/actions/runs/50632085721)：4 作业中计划及 RTK-SLAM、i2Nav 三作业成功，MSN-DE 失败于 Normalize。四产物均已自动归档（账本快照 f64de264576b9b47c178f6bcac9ca250117e10f0），失败仅归档源回执，未生成完整 bundle，不能作为通过证据。

| 数据集 | 实际数据获取结果 | 完整转换/数据包校验 | 实际消息数量 |
|---|---|---|---|
| RTK Construction02 | 冷下载 10,656,112,640 B，源 SHA256 与冻结锁一致 | 通过，独立运行，无算法构建 | LiDAR 5878 / IMU 119819 / GNSS Fix 1382 |
| i2Nav Building00 | normalized 恢复，完整冻结 payload SHA256 通过；不是新下载 | 通过，reference 与 sensors 分目录校验 | LiDAR 12442 / IMU 248858 / OEM7 1244 / F9P 1244 |
| MSN Campus07 | 冷取成功，原始 bag 7,088,016,151 B，ZIP CRC、raw SHA256、sidecar 与归档目录锁通过 | 失败，未开始完整转换 | 不报告未生成的标准化计数 |

- [RTK 数据包](https://github.com/maizifei/slam-cloud-lab/blob/f64de264576b9b47c178f6bcac9ca250117e10f0/v2-ledger/artifacts/17368354018/files/data-evidence/bundle-manifest.json)、[i2Nav 数据包](https://github.com/maizifei/slam-cloud-lab/blob/f64de264576b9b47c178f6bcac9ca250117e10f0/v2-ledger/artifacts/17368313580/files/data-evidence/bundle-manifest.json)、[MSN 源回执](https://github.com/maizifei/slam-cloud-lab/blob/f64de264576b9b47c178f6bcac9ca250117e10f0/v2-ledger/artifacts/17368337471/files/source-receipt.json)。
- MSN 失败根因：前轮将完整算法 YAML 中的 frames 提取为数据标定字典后，两个冻结 decoder 内 summary 的 antenna_in_imu / base_in_imu 仍调用旧 base['frames']。实际 CustomMsg 路径抛 NameError；PC2 路径存在同类遗漏。A 的语法检查没有覆盖执行依赖；不是数据源损坏或估计器问题。
- A-R 定向修复两个 decoder 的 summary 引用，并对两个实际冻结脚本执行 AST、未定义全局符号检查、summary 标定字段表达式运行及编译回归；旧变量或算法配置路径遗留时在预检失败。新锁定 A 实际获取 Campus07 的 5 个原始文件 SHA256，后续下载必须逐个一致。真实 A-R 只选择 Campus07，复用同一数据层工作流并显式指定独立 retry 请求，避免重跑已经通过的 RTK/i2Nav；不修改算法或门控。共享数据层代码哈希变化使新 contract_key 更新，旧 A 证据仍与原提交唯一关联，不将旧包伪装成新键下的包。
- V2-06-B 待 A-R 真实全流程通过后进入统一执行器和缓存集成；A 不保存完整 normalized 数据包，只保留紧凑 hash/元数据。现有 i2Nav normalized 缓存已证明完整性校验，不能理解成三套数据都已完成新 bundle cache 冷/热恢复验收。

- [A-R 已自动触发](https://github.com/maizifei/slam-cloud-lab/actions/runs/50634697375)，提交 `8364ddcbb723a9d669349ba081b144706e3b8cf0`；[真实冻结 decoder 契约预检](https://github.com/maizifei/slam-cloud-lab/actions/runs/50634697375/job/156241165377) 六项测试均通过，[P0 回归 CI](https://github.com/maizifei/slam-cloud-lab/actions/runs/50634697228) 通过。仅 Campus07 冷下载与转换正在执行。未晋升任何算法/配置。

### V2-06-A-R 最终验收

[A-R Run](https://github.com/maizifei/slam-cloud-lab/actions/runs/50634697375) 两个作业全部成功，2 个产物均 compact_saved，账本快照 `8054a671b092da38f4f081f3a909510c81865436`。
[Campus07 bundle](https://github.com/maizifei/slam-cloud-lab/blob/8054a671b092da38f4f081f3a909510c81865436/v2-ledger/artifacts/17370071868/files/data-evidence/bundle-manifest.json)：591.302525261 s，5913 LiDAR / 118266 IMU / 346 GNSS，fixed input coverage=1.0，5 个源文件 SHA 与 A 冷下载完全一致；DB3 与 metadata.yaml SHA 均与 [历史 P1-05-A 转换](https://github.com/maizifei/slam-cloud-lab/blob/a209d7f8878cc5241fa4f13b15b9cdcc41ca34b0/v2-ledger/artifacts/17366342778/files/repeat/converted_hashes.txt) 完全一致。i2Nav 冻结恢复的 DB3 亦经历史 payload lock 验证。RTK A 的 metadata 与历史一致，但不同历史 DB3 SHA 不同，不能声称字节等价；B1 检验历史每流精确 header stamp digest 及四路实收回执。三组独立数据层均通过，A 收口；i2Nav 为恢复验证，不是本轮冷下载。

### V2-06-B1：统一 native consumer 与本地 CAS 验收

- [固定请求](runner/request.json) 自动触发 RTK Construction02 与 MSN Campus07 两个并行 job。共同 native Runner，显式 10 Hz/1 Hz 冻结 transport；原速完整 C00/e2c_default、baseline gravity，冻结旧 adapter SHA 校验并独立重编，不改变算法、参数策略或默认配置。
- 数据层单独 checkout 冻结 decoder，不读取算法 YAML。provider 冷获取、标准化、校验后按 contract_key 原子转入同文件系统私有 CAS；清除原始 decoder workspace，暖恢复只校验 manifest/payload、只提供 sensor/calibration 的只读硬链接输入；不再执行 provider。root-only CAS 与非特权融合 replay UID 隔离，实际运行前检查 UID 不能进入 reference store、不能写传感器文件。独立 evaluator 在 replay 退出后读取参考，RTK 官方控制点与 MSN 条件 ENU 天线参考各用原定义。
- 严格门槛：与历史 metadata 及 IMU/LiDAR/GNSS 每流 header stamp digest 一致，MSN 额外要求 DB3 完全相同；四路收发精确一致、稳定启动 gate、有效轨迹、LIO received/submitted >=98%/97%、锁定航向、实际因子成功关联且无超 25ms/拒绝。每组一轮仅验证集成和指标可计算，不是同 runner 旧/新配对精度等价或候选晋升；保留已有 P1-05 重复性波动。
- B1 的本地 CAS 在 Actions runner 生命周期内有效。跨 Run 大型标准化数据存储尚未验收：不擅自额外向公开仓库/cache 发布原始数据，现有 i2Nav normalized 恢复机制保留。B2 迁移 i2Nav 执行器到同一 runner 输入契约，验证跨运行恢复路径及确定长期存储策略；之后才推进 V2-07 地图定位链路。保留 P0/v1 工作流及默认基线。


- [V2-P1-06-B1 自动调度](https://github.com/maizifei/slam-cloud-lab/actions/runs/50640448991)（提交 `5af4e08cfa257be52095139cf23612b5dda293b7`）已启动。[数据与 runner 契约预检](https://github.com/maizifei/slam-cloud-lab/actions/runs/50640448991/job/156259227155) 通过（6+2 项测试），[P0 回归 CI](https://github.com/maizifei/slam-cloud-lab/actions/runs/50640448956) 通过。RTK/MSN 两组真实 job 已进入队列；待回放、实际关联、精度评价及归档结果后再验收 B1。未触发 B2 或 V2-07。

### V2-06-B1 最终验收

[Run 50640448991](https://github.com/maizifei/slam-cloud-lab/actions/runs/50640448991) 三作业全部成功。两组紧凑证据已 compact_saved，账本快照 `526a5ffd082f0f2488fabc3d1dec0b82b124bada`。[RTK](https://github.com/maizifei/slam-cloud-lab/tree/526a5ffd082f0f2488fabc3d1dec0b82b124bada/v2-ledger/artifacts/17372672978/files/evidence/native) / [MSN](https://github.com/maizifei/slam-cloud-lab/tree/526a5ffd082f0f2488fabc3d1dec0b82b124bada/v2-ledger/artifacts/17373022054/files/evidence/native)。

| 指标 | RTK Construction02 | MSN Campus07 |
|---|---:|---:|
| LIO received / submitted / raw LiDAR | 5867 / 5863 / 5878 | 5906 / 5902 / 5913 |
| GNSS buffered | 1105 | 281 |
| 关联拒绝 / 超25 ms | 0 / 0 | 0 / 0 |
| 三维 RMSE (m) | 0.13928091 | 1.81758816 |
| 参考 | 16/16 官方控制点 | 560 条件 ENU 天线参考历元 |

历史 metadata 与每流 header stamp hash、四路真实 callback、稳定启动、私有 CAS 冷发布/热恢复、引用隔离、回放及评价全部通过；MSN DB3 与历史字节一致，RTK 未断言字节等价。MSN fixed-reference 326 历元 RMSE 0.733502 m，整体 RMSE 在 P1-05 原速重复性范围内。单轮非精度配对资格，不晋升算法。B1 收口。

### V2-06-B2：i2Nav consumer、跨 Run 恢复及存储边界

- [固定请求](runner/i2nav-request.json) Building00 完整 1× legacy recovery，冻结 snapshot `b2e3378c238f8ba184e7be587a6ad7fe7a1e216f`、P1-05 实际上游五 SHA 与 adapter source hash。独立原版 estimator overlay 编译，不改变 v1 算法参数或门控。
- [恢复注册表](runner/recovery_catalog.json) 绑定 i2Nav Building00 数据契约到已有 normalized artifact 17313891155 / 历史 Run 50497642432，校验 id/name/run/digest，过期或下载失败才使用原 normalized Actions cache 精确 key；两者均缺失则明确失败，不自动访问 OneDrive、不再上传大型数据。经当前独立 data CLI recover-check/normalize/verify 比对 A 历史六个 payload 文件的 SHA256（sensors、reference、calibration、conversion），source-receipt 单独记录恢复来源。当前 contract_key 来自当前数据契约，不从历史 key 或算法 SHA 硬编码。
- 复用 B1 的 publish/restore/check_input、私有 CAS、只读 sensor-only view。冻结 hf_short.py 源 SHA/唯一锚点校验，仅替换输入路径和从 manifest/calibration 构造旧 metadata/标定 DTO；以进程关闭边界拆分 replay 与独立 evaluator，后者重用原 20 s 对齐公式、原 full-run gate。真实 replay 用非特权 UID；参考仅 root evaluator 在 replay 返回后读。保留 OEM7 主 GNSS，F9P 原始输入留存但不融合；无独立 RTK fixed 声明。
- 验收：真实跨 Run normalized 恢复、当前数据契约完整校验、旧 payload 完全一致、原速 full-run gates（含 monitor、覆盖率、航向、轨迹连续性及参考重叠）、实际 buffered LIO/OEM7 因子计数一致、零关联拒绝且偏移 <=25 ms，计算原评估指标。i2Nav 冻结 transport 的监控计数不等于 B1 四路 estimator 内部精确回调，回执明确 exact_callbacks=null；不擅自改变 transport 协议。只验证集成，不为精度晋升。
- 存储策略：小型 manifest/receipt/config/metric 长期归档；现有授权 workflow-only normalized artifact/cache 是有期限的跨 Run 快速恢复，冷 miss 时后续应交由既有独立 data workflow 重建。未新增公开全量数据镜像或通用持久 CAS；RTK/MSN 跨 Run 全量数据缓存仍待有权限且容量足够的后端。保留这个限制，不把 B2 结果宣传为无限期三数据集缓存。B2 验收后进入 V2-07。


- [V2-P1-06-B2 自动调度](https://github.com/maizifei/slam-cloud-lab/actions/runs/50643953601)（提交 `5625b2d28090a895148f4c68bfb8de0bccca4562`）；[契约预检](https://github.com/maizifei/slam-cloud-lab/actions/runs/50643953601/job/156270229487) 6+5 项测试及计划解析、上传步骤已成功。真实 Building00 full 1× 恢复/replay/evaluation 等待执行；[P0 CI](https://github.com/maizifei/slam-cloud-lab/actions/runs/50643953679) 已调度。不得提前宣布 B2 通过或 V2-07 开始。


### V2-06-C：FusionPortableV2（FPV2）新增数据集任务线

- 2026-12-20 用户确认已通过 Google Drive rclone 在仓库 Actions Secrets 中配置访问凭据。此为配置完成声明，不是 Actions 已成功读取或完整下载的验收结果。历史 [FPV2-A-R1](https://github.com/maizifei/slam-cloud-lab/actions/runs/50457712093) 小文件探测和 [FPV2-B-R2](https://github.com/maizifei/slam-cloud-lab/actions/runs/50465329270) 参考/标定元数据探测成功；[FPV2-B](https://github.com/maizifei/slam-cloud-lab/actions/runs/50458468006) 与 [B-R1](https://github.com/maizifei/slam-cloud-lab/actions/runs/50459567502) 的传感器大文件下载未通过。新凭据与历史匿名路径区分，不继承其下载资格。
- [子任务、验收门槛与数据能力计划](data/fpv2-onboarding.md)：C1 认证获取/完整文件验证 → C2 数据及参考语义调查 → C3 独立 provider/normalizer 与 bundle/CAS → C4 原速真实回放资格；C0 为用户确认的前置配置。严格区分数据源可用、数据适配通过、回放资格及算法精度。当前仅记录计划，不发出运行请求。
- 作为 V2-06 数据层扩展的独立支线，优先收口已启动的 B2，不打断三套旧基线或阻塞不依赖 FPV2 的 V2-07。后续 C1/C2 可与原地图链路验证独立并行，受 runner 与下载预算约束；V2-07 先用已锁定旧地图链路，FPV2 仅在独立先验地图、时空语义和参考资格成立时接入。
- V2-08/V2-09 按实际序列能力选择 FPV2 的 LIO-only / A（LIO+GNSS+HF）/ B（LIO+地图定位+HF）/ C（LIO+地图定位+GNSS+HF），C 额外要求可信地图-ENU 注册；数据参考不作为融合输入。没有合格案例时显式拒绝，不向 executable catalog 提前登记，不自动晋升算法。


### V2-06-B2 结果分析与 B2-R

- [B2 Run 50643953601](https://github.com/maizifei/slam-cloud-lab/actions/runs/50643953601)：plan 成功；fusion 在恢复阶段失败，未启动 replay/evaluator。原始 normalized artifact 身份核验、完整下载、恢复校验、当前标准化及 verify 均通过；[数据包和比较](https://github.com/maizifei/slam-cloud-lab/tree/cab2ad4b4862c0ffc8cd1ce91e86fb3295a0afb0/v2-ledger/artifacts/17373970544/files/dataset-work/data-evidence)。实际 DB3 5,088,364,168 B；12442 LiDAR、248858 IMU、OEM7/F9P 各 1244；内容与 [A 轮独立归档](https://github.com/maizifei/slam-cloud-lab/blob/f64de264576b9b47c178f6bcac9ca250117e10f0/v2-ledger/artifacts/17368313580/files/data-evidence/bundle-manifest.json) 六项 SHA256 全部一致。不是新 OneDrive 下载，也未通过实际 isolated replay、local CAS/recovery、因子、精度门槛。
- 根因：`recovery_catalog.json` 中 `reference/truth_mid360_enu_flu.tum` 的历史 SHA256 漏写末段中的 `d4e7`，长度 60 而非 64；其余五项与 A/B2 实际归档完全匹配。此为锁录入错误，不能放宽/绕过 hash 验收。三份本轮产物均已 compact_saved，账本 `cab2ad4b4862c0ffc8cd1ce91e86fb3295a0afb0`。
- B2-R 仅据 A 的固定归档修正 1 项哈希；plan 前置检查六个锁路径和 64 位小写十六进制，CI 从固定历史账本提交稀疏 checkout 实际 A manifest 对照，并测试短哈希、非法值、缺失/额外路径及错误内容。历史校验失败输出具体文件名。新增不可变 `runner/i2nav-retry.json`，新 ID `V2-P1-06-B2-R`；原请求留存，回执沿用实际请求 ID。保持原始恢复 artifact、原始 rate=1、冻结算法/参数、隔离、门槛与 fallback 完全不变。按既有计划先收口 B2，再进入 V2-07 与 FPV2 C1/C2；不重跑已通过的 RTK/MSN。不提前宣称 B2 或 P1 通过。

- [V2-P1-06-B2-R 自动调度](https://github.com/maizifei/slam-cloud-lab/actions/runs/50703009408)（提交 `5cdd60e08ac9d3ca4a04b458244922876711519c`）：[预检及历史 A manifest 交叉校验](https://github.com/maizifei/slam-cloud-lab/actions/runs/50703009408/job/156456001519) 已通过，[P0 回归 CI](https://github.com/maizifei/slam-cloud-lab/actions/runs/50703009399) 已通过；[实际 Building00 full 1× job](https://github.com/maizifei/slam-cloud-lab/actions/runs/50703009408/job/156456085577) 已开始，尚无融合结果。原 B2 的 reference 锁错误已修复，不代表本轮回放自动通过。原跨 Run normalized artifact 的记录到期时间为 2026-12-22 14:16 UTC；优先完成此次恢复，如后续两级恢复均缺失须由独立数据层重建。


### V2-06-B2-R 最终验收（2026-12-21）

- [Run 50703009408](https://github.com/maizifei/slam-cloud-lab/actions/runs/50703009408) 两作业全部成功；[紧凑证据](https://github.com/maizifei/slam-cloud-lab/tree/dca4b709dd0a3b7d265db7fc5a92585aad73ec81/v2-ledger/artifacts/17397659568/files/evidence/i2nav-b2)，实际执行回执 replay/evaluation/association=true、promotion=false。修复后六个历史 payload SHA 全通过；5.09 GB DB3 从原 Run 50497642432 artifact 17313891155 认证恢复，无 OneDrive provider 调用；local CAS publish/warm restore、只读传感器 view 与非特权 UID 隔离通过。15 项 full-run gate 全部 true。

| i2Nav Building00 full 1× | 实际结果 |
|---|---:|
| IMU / OEM7 monitor | 248858 / 1244 |
| LIO received / submitted / bag frames | 12436 / 12432 / 12442 |
| OEM7 factor buffered | 880 |
| LIO factor buffered | 12432 |
| 关联拒绝 / 最大偏移 | 0 / 10.270 ms |
| 全局输出样本 / 最大 gap | 23791 / 50.787 ms |
| 原始时长 / 回放墙钟 | 1244.295 / 1247.905 s |
| 初次 global 输出 | 54.766 s |

| 同时间共同参考（11739 样本、1173.804 s） | LIO 初始20s yaw+平移 | HF 初始20s仅平移 |
|---|---:|---:|
| 3D RMSE (m) | 8.11143 | 2.20852 |
| 水平 RMSE (m) | 7.65234 | 0.97415 |
| 垂直 RMSE (m) | 2.69015 | 1.98207 |
| 末端误差 (m) | 18.80189 | 0.28140 |

全程 yaw 对齐诊断 LIO 3.79342 m / HF 1.97979 m，仅作事后诊断。真值为 ADIS-derived reference 转 MID360 IMU ENU；HF 只用初始20s平移评价，非绝对地理精度，无新算法候选。exact_callbacks=null，legacy monitor 与实际 factor audit 不等于 B1 四路内部精确回调。通过 V2-06-B2 的工程集成门槛，不宣称更强重复性或算法晋升。V2-06 原三数据源 A/B 阶段收口；i2Nav 跨 Run artifact 可用性到 2026-12-22 14:16 UTC，已有 normalized cache 仅 fallback、未证实长期留存；RTK/MSN 不新增全量跨 Run 存储。若源和 cache 都不可用则独立 data workflow 重建。

### V2-06-C1 FPV2 认证探测

- 用户此前已确认 Secret 配置。历史对话曾约定 Secret 名 `RCLONE_CONFIG`、Google Drive remote `gdrive`，这是本轮待验证的接口约定而非已证实的实际授权。只在运行时读取该 Secret，parse 配置但不输出；严格限定已知发布目录，只有配置的 scoped root 指纹匹配用户给出的目标文件夹才允许直接读取根目录。无个人目录枚举、无写入云盘、无持久化凭据或原始数据。只有真实小参考文件和一个预算内完整传感器归档（size/可用 MD5/本地 SHA256/归档完整性）均通过才获得 C1；过配额/超时/错误配置显式失败。
- [独立请求](data/fpv2/c1-request.json)，[获取探测](data/fpv2/probe.py)，自动触发不影响原三数据集的 contract key；原始包只在临时目录，不进入公开 Git/cache/artifact。C2/C3/C4 未启动，C1 不等于可执行 benchmark 资格。

- [V2-P1-06-C1](https://github.com/maizifei/slam-cloud-lab/actions/runs/50708105875) 自动触发（提交 `08d0dbc62f8df80e5371fb9a6e40ba290e46211d`）；预检和工具安装成功，但认证获取步骤在完整下载前失败，上传 326 B [脱敏回执](https://github.com/maizifei/slam-cloud-lab/actions/runs/50708105875/artifacts/17399048195)。当前未获得 FPV2 下载资格。只需核对配置的非敏感 Secret 名/remote 名，不提供凭据内容。C1 不阻塞 V2-07。

## P1 · V2-07 地图链路修复

### 先验事实（不是新实验）

- [Run14-B](https://github.com/maizifei/slam-cloud-lab/actions/runs/49937830989) 使用 Construction Seq1 冻结 Super-LIO 先验地图，416818 点，6,669,278 B，独立 Seq2 查询没有参与建图；地图无在线 GNSS，4DoF map–ENU 校准来自 Seq1 固定 RTK，仅用于既有离线评价。地图产品从 P0 已恢复的 90 天 checkpoint 读取，不重新建图。
- [Run14-C](https://github.com/maizifei/slam-cloud-lab/actions/runs/49950057641) 原速独立地图定位 5843/5878，16/16 checkpoints，固定变换 3D RMSE=0.111924 m；同起点初值来自 Seq1 map pose（假设，不是测得静止航向），不是无初值重定位 benchmark。
- [Run14-D](https://github.com/maizifei/slam-cloud-lab/actions/runs/49955149814) 实时 map localization 原始输出与 HF 都严重发散：raw 412401.63 m、HF 412420.40 m RMSE。HF 收到的 pose 与实际 raw 输出一致；[D-R1](https://github.com/maizifei/slam-cloud-lab/actions/runs/49962045421) 单独前端仍发散（相比 C 144001.45 m RMS），健康 C pose+IMU tape 的 HF checkpoint RMSE 0.119666 m，但 HF-map 对 raw pose RMS 0.205285 m > 0.15 m 门槛，precision_pass=false。必须分别处理前端初始化/时序/重复性，及后端健康地图观测接入；不能称问题已解决，不调整已有严格阈值，不启动 C 或自动晋升。

### V2-07-A1 · 固定地图前端短窗控制实验

- [固定请求](map/a1-request.json)：原 Run14-D-R1 冻结源码、同一 Super-LIO relocation 二进制、Seq1 PCD 与 C localization YAML 原始 SHA、统一 data CLI 冷取 Seq2、核验当前 bundle 与 B1 历史 ROS2 metadata、local CAS 只读传感器 view。使用 [已锁定 P0 checkpoint](https://github.com/maizifei/slam-cloud-lab/actions/runs/50588484091/artifacts/17350761449) 恢复原始 B/C ZIP（如失败按原 ZIP 摘要回退）；实际地图 6,669,278 B，轨迹和配置独立锁定；本地用真实原始备份验证了两份 ZIP、map 和配置。
- 两次同 runner 原速前 90 s 独立 replay（相同 binary、initial pose、map、bag、DDS domain，进程重启）；新增明确的 IMU/LiDAR 订阅 discovery barrier，同时 recorder ready 和 Map init success。保留旧 record_pose.py 与实际滤波器状态、日志。仅发布 IMU+LiDAR，不运行 HF，不发布 GNSS；原生 map_pose 仍不是独立 LIO。将 C 历史轨迹及官方 reference 置于 root-only store，非特权 replay UID 无法读且不能更改 sensor/map/配置。参考在两次回放后仅离线比较，不作为在线输入。
- 短窗门槛预置：至少 700 历史 C 查询位姿，两个 arm 分别匹配和输出 >=95% 窗内历史数量（最近邻 <=70 ms）、与 C 及彼此 RMS <=0.20 m、map norm <1000 m、max step <=2 m；记录首个 0.2/0.5/1/5/10/100 m 偏差时刻。仅短窗工程筛查，非精度 GT、非全序列 B 资格、非精确内部 callback 验收。失败时保留两次实际结果，明确 gate=false，不扩大算力重复整段发散。通过才推进 full 原速重复性。D-R1 健康 pose tape HF 的独立 A2 诊断将保持精度 gate、分析因子时间关联与初始化，再发展独立局部 LIO/地图绝对观测 consumer；不得用 C 评价参考替代在线独立 map 匹配。
- [执行与诊断脚本](map/a1.py)，[受控回放](map/replay_front.sh)。两个本地契约测试、实际备份 B/C 读取、workflow YAML 与 shell 语法均通过。Actions 真实回放待验证。

- [V2-P1-07-A1 自动调度](https://github.com/maizifei/slam-cloud-lab/actions/runs/50708789834)（提交 `ba289a41dbee3d9823b7d585dcadd4192b9a7203`）：[plan/契约预检](https://github.com/maizifei/slam-cloud-lab/actions/runs/50708789834/job/156474322617) 及 [P0 CI](https://github.com/maizifei/slam-cloud-lab/actions/runs/50708789775) 已通过；[实际短窗回放 job](https://github.com/maizifei/slam-cloud-lab/actions/runs/50708789834/job/156474409430) 已启动，未产生短窗结果。V2-07 尚未通过，未运行 HF 地图融合或 C 配置。
- [C1 脱敏回执](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17399048195/files/source-receipt.json) 已 compact_saved（Reconcile 50708789831 成功）；实际 failure=`expected RCLONE_CONFIG Secret not present`，Actions 返回空值，未启动 rclone 认证/枚举/下载。等待用户确认实际 Secret 名及 remote 名，仅非敏感标识；不猜测或重复下载。无 FPV2 数据资格。


### V2-06-C1-R（2026-12-21）

用户确认 GitHub Actions Secret 名为 `GOOGLEDRIVE_RCLONE_CONFIG`，remote 为 `gdrive`。首次 C1 失败源于 workflow 引用了错误的 Secret 名称，不是 Google Drive 认证、配额或数据文件故障（实际未访问 Drive）。C1-R 使用独立 [固定请求](data/fpv2/c1-retry.json)，仅修正 workflow Secret 绑定与脱敏缺失诊断，保留原请求、数据集目录、scoped root 指纹、只读、预算、完整 archive 检验及全部验收门槛。不改变算法、现有数据源或远程文件，不自动晋升；Actions 运行时认证与下载结果仍需独立验收。

- [V2-P1-06-C1-R 自动调度](https://github.com/maizifei/slam-cloud-lab/actions/runs/50709820887)（提交 `2657bf6e28eca9d76b13b2a2cc1bdc2d71395d27`）：[获取 job](https://github.com/maizifei/slam-cloud-lab/actions/runs/50709820887/job/156477538815) 的 3 项探测契约测试已通过，[P0 回归 CI](https://github.com/maizifei/slam-cloud-lab/actions/runs/50709820849) 已通过；真实认证与完整归档下载仍待回执，不能提前宣告 C1 通过。

### V2-06-C1-R2 目录结构诊断

[C1-R Run 50709820887](https://github.com/maizifei/slam-cloud-lab/actions/runs/50709820887) 的 [实际脱敏回执](https://github.com/maizifei/slam-cloud-lab/actions/runs/50709820887/artifacts/17400255801) 已核验 `auth_pass=true`、`inventory_pass=false`、`failure=release structure not verified`：正确 Secret 与 remote 已通过认证及限定目录的 listing，未开始文件下载。C1-R 首次仅在结构通过后写 inventory，缺少实际返回目录证据；C1-R2 在完整资格检查前持久化已授权目录内脱敏相对路径列表，只在 fingerprint 匹配时尝试已授权 scope root，识别唯一实际 traj/map 父目录（允许大小写与封装目录）；多个候选或缺少结构直接失败。不枚举个人 Drive 根，不猜路径，不放宽完整下载与 checksum/归档校验。独立 [C1-R2 请求](data/fpv2/c1-r2-request.json)，认证成功不等于 FPV2 数据接入通过。

- [C1-R2 自动触发](https://github.com/maizifei/slam-cloud-lab/actions/runs/50710116796)（提交 `8cba7e6fbdf09153f6c2187b88511b3fc265059e`），4 项本地数据获取预检通过，Actions 已进入队列；[P0 CI](https://github.com/maizifei/slam-cloud-lab/actions/runs/50710116733) 已触发。实际目录发现与完整下载待验收。


### V2-06-C1-R3 真实目录与固定同序列下载（2026-12-21）

[C1-R2 Run 50710116796](https://github.com/maizifei/slam-cloud-lab/actions/runs/50710116796) 认证成功（auth_pass=true，scoped_root_fingerprint_matches=true，listing_scope=named_release）。[已持久化 inventory](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17400430816/files/inventory.json) 共 481 项；[回执](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17400430816/files/source-receipt.json) 的失败为 no full sensor archive within budget：旧逻辑错误地将 groundtruth 作为完整发布目录，原始传感器归档实际在其同级 sensor_data/，参考在 groundtruth/traj/，地图在 groundtruth/map/。不是认证失败、归档过大或下载失败；此前未开始完整下载。

C1-R3 新增独立固定请求，基于真实清单选最小的完整 raw sensor archive 与同序列参考，排除 KITTI360 格式、地图与不匹配参考。

| 角色 | 相对路径 | bytes | remote MD5 |
|---|---|---:|---|
| raw sensor | `sensor_data/ugv_parking02.7z` | 1969161129 | `194c3d0896f276be5689dc200c5268e8` |
| reference | `groundtruth/traj/ugv_parking02.txt` | 264551 | `016c9a22b2599be80d03ecc57cda6420` |

先验证目录、同序列、锁定 size/MD5 和预算，再完整下载两文件、逐文件 size/MD5/SHA256、7z t 完整性验证，只持久化脱敏 inventory/source receipt；不保留原始包、不注册 executable catalog、不改变已有数据层或算法。C2 必须单独检查真实内容、时间语义及参考独立性，C3 才进行 provider/normalizer 集成。当前 C1 尚未通过。

- [C1-R3 固定请求](data/fpv2/c1-r3-request.json)；保持 Secret=`GOOGLEDRIVE_RCLONE_CONFIG`、remote=`gdrive`。5 项本地预检通过后提交自动触发。

- [C1-R3 自动调度 Run 50710516964](https://github.com/maizifei/slam-cloud-lab/actions/runs/50710516964)（提交 `4e9129bc91048425ba2055a9c823e069a16c29b6`）；[P0 CI Run 50710516989](https://github.com/maizifei/slam-cloud-lab/actions/runs/50710516989) 已自动触发；5 项本地测试及 Python/YAML 语法检查通过。完整下载和归档检查仍需实际运行回执，不视为数据资格通过。


### C1-R3-R runner 工具安装重试

[C1-R3 Run 50710516964](https://github.com/maizifei/slam-cloud-lab/actions/runs/50710516964) 的 5 项 probe 契约预检以及 [P0 CI](https://github.com/maizifei/slam-cloud-lab/actions/runs/50710516989) 通过，获取 job 在 apt-get update 因 runner 预置的 packages.microsoft.com Ubuntu noble InRelease 返回 HTTP 403，退出码 100。未执行认证或下载。C1-R3-R 只修正工具安装：优先复用 runner 已安装的 rclone/7z，确实缺失时仅使用 runner 自带 Ubuntu 官方签名源安装所需包；不关闭签名校验，不修改 Secrets 或数据锁、校验/时间/容量门槛。独立重试请求 `v2/data/fpv2/c1-r3-retry.json` 保留原同序列 pair。

- [C1-R3-R Run 50710722847](https://github.com/maizifei/slam-cloud-lab/actions/runs/50710722847) 已自动启动（提交 `979c03bf0f00f038b0eb9ed85bd1f60116b43100`）；5 项本地预检通过，[P0 CI Run 50710722804](https://github.com/maizifei/slam-cloud-lab/actions/runs/50710722804) 通过。尚待实际完整下载回执。


### V2-06-C1 资格验收及 V2-06-C2-A 数据内容调查（2026-12-21）

[C1-R3-R Run 50710722847](https://github.com/maizifei/slam-cloud-lab/actions/runs/50710722847) 成功完成；[已持久化的真实回执](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17400386537/files/source-receipt.json) 中 auth_pass、inventory_pass、small_file_pass、full_archive_pass 全为 true，promotion=false。C1-R2 的 481 项限定目录清单仍为目录证据。逐文件 SHA256、MD5、大小已锁定：

| 文件 | bytes | 真实 SHA256 | 下载+摘要耗时 |
|---|---:|---|---:|
| groundtruth/traj/ugv_parking02.txt | 264551 | `10651a8c10b7188e68ff0362e25b795d38ba0cb20dc4c9570355e2fd50e8501a` | 2.555 s |
| sensor_data/ugv_parking02.7z | 1969161129 | `226ff132a22ccc804d91927b1b8d5ba9cb00eb11a6a53aff6a92b436232eff99` | 21.063 s |

传感器包 7z t passed；无需用户重新配置 Secret。单次耗时不保证其他序列/后续每轮下载速度。C1 数据获取资格已通过；未注册 executable catalog 或建立算法 benchmark。

C2-A 只做实际数据内容调查：在独立 GitHub Actions 数据 job 中按 C1 SHA256 + inventory MD5/size 重新获取同一 raw/reference pair 及两个 release dataset_cfg YAML。限定 10 GiB 解包预算和最多 8 个 bag，路径/链接/重复结构先检查；只解包 bag 成员，ROS1 bag v2 索引或 ROS2 SQLite 读取 topic/type/count、记录时间首尾、平均频率、gap/重复时间戳、实际 bag SHA256；独立分析参考列结构与第一列数值范围、release YAML 的同序列标定线索。不解码传感器 header/point time，不将 bag record time 当作采样时钟，不推定 GNSS 质量、参考独立性、地图注册、坐标系或标定实际适用性。未知存储格式或预算不符显式失败并保留有限 inventory。C2-B 将依据真实 C2-A 证据逐项解码/核对传感器语义、标定版本与地图/参考来源及逐场景能力表，C2 完整验收后才做 C3 provider/normalizer，C4 才回放。仅记录 compact resolved-plan、qualification、archive_members，原始包/解包内容/参考/凭据不上传，无算法构建。

- C2-A [固定请求](data/fpv2/c2a-request.json) 与 [调查程序](data/fpv2/inspect_source.py)；9 项本地契约/合成索引测试及 Python、workflow YAML/shell 语法通过。真实包结构尚待运行结果。自动 evidence workflow 已加入 FPV2 format discovery。


### V2-07-A1-R 工程前置失败修正（2026-12-21）

[原 A1 Run 50708789834](https://github.com/maizifei/slam-cloud-lab/actions/runs/50708789834) 的 plan、ROS2 环境、依赖、native cache 恢复、ROS build、自检、ROS cache 保存均成功；[回放 job](https://github.com/maizifei/slam-cloud-lab/actions/runs/50708789834/job/156474409430) 在 Freeze binary 步骤的 `git rev-parse HEAD` 因容器与 checkout 文件所有者不同而报 dubious ownership，发生在 P0 map checkpoint 恢复、数据获取和两次回放之前。没有真实轨迹或精度/重复性结果，不能归因于定位算法或调参。compact artifact 17399008888 仅含计划，保留原失败。

新增 [A1-R 固定重试请求](map/a1-retry-request.json)，与原 A1 除 experiment_id 外完全一致。仅将容器中已知实际 algorithm checkout 和 dataset-work checkout 的 canonical path 加入 Git safe.directory，保留各自严格 SHA 核验（无 wildcard），不改算法版本、数据契约、map 原始 SHA256、config、初始化、原速/90s/两次独立回放、隔离或全部验收门槛。ROS cache 可尝试恢复，实际命中需回执确认。2 项地图契约测试及 workflow YAML/shell 检查通过。A1-R 只有真实双次重复性结果达标才推进全程检查/A2 后续诊断；不宣称 B 合格。

- [V2-P1-06-C2-A 自动运行](https://github.com/maizifei/slam-cloud-lab/actions/runs/50712608416)（提交 `92fc44dd428423bb0375b724825d3505d8ca7fab`），实际格式调查结果待验收。

- [V2-P1-07-A1-R 自动运行](https://github.com/maizifei/slam-cloud-lab/actions/runs/50712608443)（同一提交），真实短窗回放尚未验收。两个数据/地图任务独立并行，[P0 CI](https://github.com/maizifei/slam-cloud-lab/actions/runs/50712608380) 与 [evidence reconcile](https://github.com/maizifei/slam-cloud-lab/actions/runs/50712608401) 已触发。


### V2-06-C2-A 真实数据调查验收与 C2-B（2026-12-21）

[C2-A Run 50712608416](https://github.com/maizifei/slam-cloud-lab/actions/runs/50712608416) 成功，[compact qualification](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17400094586/files/qualification.json) 已 compact_saved，收到完全匹配 C1 SHA256 的 1,969,161,129 B 归档，内含唯一 ROS1 bag v2 `ugv_parking02.bag`（7,541,787,934 B，SHA256 `68d626e00824ddd7daa204c5ad64d159b37d39c743f97c996ae427d21518b424`），40 topics、约 80 s。参考 2424 行、8 数值列、首列单调；所有原始语义尚须实证。

| 观测 | records | bag record Hz |
|---|---:|---:|
| /os_cloud_node/points | 800 | 9.999 |
| /os_cloud_node/imu/data_raw | 7999 | 100.016 |
| /stim300/imu/data_raw | 16000 | 200.000 |
| /3dm_ins/imu/data_raw | 39264 | 490.826 |
| /3dm_ins/gnss_left/fix | 160 | 2.000 |
| /3dm_ins/gnss_right/fix | 160 | 2.000 |
| /3dm_ins/nav/dual_antenna_status | 2425 | 30.303 |
| /3dm_ins/nav/heading | 2425 | 30.303 |
| /3dm_ins/nav/odom | 2425 | 30.303 |
| /mini_hercules/encoder | 7264 | 90.798 |

官方[论文 §3.3, §5, Table 4, §6.2](https://journals.sagepub.com/doi/full/10.1177/02783649241303525) 说明 ugv_parking02 为室外 UGV 场景、6-DoF INS 参考（同一双天线 RTK/IMU 系统），并非地下车库或独立激光跟踪真值；官方[下载说明](https://fusionportable.github.io/dataset/fusionportable_v2_data/) 明确 UGV 标定目录为 `20230426_calib`。参考须标注 conditional_INS，不得宣称独立 GNSS 融合精度；/nav/heading 是 INS filter 输出，不当作未经融合的双天线航向，dual_antenna_status 与 raw fix 需解析有效位和实际状态。地图产品论文有 Leica 扫描地图，但具体覆盖、独立注册及线上可用初值未验证。不能把 underground_parking 地图直接用于本序列。

C2-B [固定请求](data/fpv2/c2b-request.json) 锁定 C2-A 实际 bag SHA、四个已验证文件、13 个关键 topic 类型/count/MD5，以及官方 UGV 标定目录 README/body_imu/ouster00/ouster00_imu/3dm_imu 五个 Drive 文件的 inventory size+MD5。在独立 data job 对 ROS1 chunk 实际消息按内嵌 message definition 解码（保留 MD5/definition digest、字段/枚举），验证真实消息数量；记录 header 时间倒序/重复、record-header ns 差、跨 IMU/LiDAR 最近邻时间差；点云布局与每帧最多64个确定性抽样点时间字段统计（单位和 scan-end 仍需确认）；IMU 向量和协方差；NavSatFix 状态与协方差、fix_info、INS dual/heading/status、左右 fix 时间及有限坐标的 ECEF 距离诊断（非标定杆臂或实测航向）；/tf_static 边及变换一致性，标定 YAML 结构；参考与 INS odom 的时间匹配和未注册坐标差只作诊断。所有资格在人工/后续证据确认前保持候选、不晋升、不登记 executable catalog。原始包、解包、GT 轨迹、Secrets 不上传；compact qualification/bag_audit/resolved-plan 归档。14 项本地契约/合成消息测试、Python 与 YAML/shell 语法通过，真实 payload 待运行。

后续 C2-C 视本轮数据决定独立参考和 prior map track：官方 ugv_transition00/01 使用 laser tracker 的 3-DoF 参考，属于 GNSS-denied 候选，原始包分别约 14.78/11.46 GB，超过当前获取预算；不得直接扩大 runner 磁盘或冒充同序列独立真值，需独立 source lock/磁盘预算评估、覆盖与 GNSS 观测核验。其他场景按 capability-driven admission 处理。C3 provider/normalizer 和 C4 算法回放仅在各自数据语义确认后推进。


### V2-07-A1-R 短窗验收与 A1-F 完整序列（2026-12-21）

[A1-R Run 50712608443](https://github.com/maizifei/slam-cloud-lab/actions/runs/50712608443) 成功，[repeatability](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17400849431/files/evidence/v2-map-a1/repeatability.json) 和 [gate](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17400849431/files/evidence/v2-map-a1/gate.json) compact_saved。原生 ROS cache 命中、P0 map checkpoint 恢复、统一 data CLI 冷获取/归一化/verify/local CAS warm restore、非特权 UID reference隔离、2 次独立 DDS readiness barrier 与原速 90s replay 全通过。每次 852/852 历史 C 匹配，span 86.6963s，和 C/彼此位置 RMSE=0 m，最大步长 0.499963 m、最大 norm 24.9264 m；原始 artifact [17401995616](https://github.com/maizifei/slam-cloud-lab/actions/runs/50712608443/artifacts/17401995616) ZIP SHA/CRC 已独立复核，两份 localization_imu.tum 文件 SHA256 都为 `1a0cf6633b4ce44878d93976d2e52c45d82c0699045f6a86f30adf3fd97d0ef1`。两个独立日志均先出现 2 次初始 ICP fail，随后 converged succeed，说明显式 readiness 控制下启动可重复。该结论只针对短窗位置轨迹重复性，C 不是独立 GT；GNSS/HF 未运行，full map 和 B 未验收。

A1-F [独立完整序列请求](map/a1-full-request.json)，保持算法 snapshot、地图、初始化、calibration、decoder、contract key 和原速、独立重启/隔离。额外锁定 A1-R 实际 relocation_node SHA256 `8f9157b451ff3a957815bac24f77d47d841577f25c25a20b86c9ab0ad9a23a6d`、sensor DB SHA256 `5bd2450fe5903c0cac525eaf44fe8e94539a30e3d2417c119eba394bdfc1f444`、C 历史轨迹 SHA256 `18f82b89fe7c73448c41aa10606a590bc0b7df3a37d397ec08e42cd7fa8bb4bc`；若缓存重建二进制不一致，显式拒绝本轮可比性。全序列原速约 599.5s，历史 C 5843 点、轨迹 span 595.802s。两次无截断完整 replay（只 IMU+LiDAR），每次历史覆盖及双向匹配 >=95%，位置 RMSE<=0.20m，首尾与 C 差<=0.5s，最大 pose norm<1000m、step<=2m、gap<=1s；双次之间双向匹配及 RMSE 同一门槛。实际输出 digest 与完整诊断持久化，不调算法、不使用 GT 作为在线观测，不运行 HF。4 项本地门槛测试确认短窗不可能冒充完整验收，Python/shell/YAML 通过。全程通过后才推进 A2 的健康 map observation / HF 隔离检查；A1-F 通过也不能自动宣告 B 合格。

- [V2-P1-06-C2-B 自动运行 50715715882](https://github.com/maizifei/slam-cloud-lab/actions/runs/50715715882)（提交 `b9bb3244ebd95582f58990ba11dbb68715f0e5da`）；[P0 CI](https://github.com/maizifei/slam-cloud-lab/actions/runs/50715715821) 通过，真实 payload 调查仍待验收。

- [V2-P1-07-A1-F 自动运行 50715715829](https://github.com/maizifei/slam-cloud-lab/actions/runs/50715715829)（同一提交）；与 C2-B 独立并行，完整双次轨迹和门控待验收。

### V2-06-C2-B 验收与 C3-A 规划（2026-12-21）
- [C2-B 50715715882](https://github.com/maizifei/slam-cloud-lab/actions/runs/50715715882) 通过；[永久 qualification](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17401978354/files/qualification.json) 与 [bag audit](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17401978354/files/bag_audit.json)。13 streams counts 一致；Ouster 800 organized clouds，点时间 uint32 t，Ouster IMU 7999、STIM 16000、3DM 39264。左 fix_info 99 fixed / 61 float，右 160 float；NavSatFix.status 不能区分 fixed/float。双接收机时间差约 78.7 ms；INS 参考时间匹配 2424/2424（最大约 242 ns），仍为条件性参考，非独立真值。不得把 INS 状态/航向当独立 GNSS 观测。
- C3-A：先保持原始 LiDAR/IMU stamp、数据字段、消息记录时间的候选规范化，标定与 reference 隔离；不接 GNSS、不进入正式 catalog、不启动算法。C3-B 验证 Ouster 时间/帧语义、前端适配与版本化 registry，后续 GNSS 质量同步与参考坐标语义单独审查。

### V2-07-A1-F 未到回放与 A1-F-R 输入门控（2026-12-21）
- [A1-F 50715715829](https://github.com/maizifei/slam-cloud-lab/actions/runs/50715715829) 在输入准备阶段失败：旧 DB3 SHA 5bd2450fe590... 与新 7c9474a24076... 不同；原始源、decoder、算法二进制、地图、标定和 metadata 已通过锁定，消息计数一致，不足以认定逻辑等价。旧 A1-R 没有消息级 digest，不能补称已证明等价。
- A1-F-R：同一 checksum-locked raw source 两次独立 normalization；严格比较 metadata、topic schema、record ns 与依 ID 顺序的 serialized CDR 全局/分 topic 摘要；新容器 SHA 锁定 replay 前后。保留两次完整原速回放和原来 historical C 的双向误差/覆盖、连续性门控；不改算法，不放宽精度门控。仅在完整通过后进入 A2 map+HF，B/C 未晋级。

- [V2-P1-07-A1-F-R 50719378193](https://github.com/maizifei/slam-cloud-lab/actions/runs/50719378193) 已自动触发（提交 `e8b547825ca4acbf051b5cd5c8cee271f0e1eb5b`）；[P0 CI 50719378187](https://github.com/maizifei/slam-cloud-lab/actions/runs/50719378187) 通过。地图完整回放结果待验收。地图与 FPV2 分开运行。
- C3-A 固定请求和候选 provider/normalizer 已实现；候选 sensor view 仅 800 点云 + 7999 Ouster IMU + 16000 STIM IMU + 39264 3DM IMU，原始 record/header/time field、全部点云字节与 IMU 协方差按 topic ordered semantic digest 与 ROS2 落盘后反序列化核对。ROS1 Header.seq 无 ROS2 对应字段。raw/reference 隔离，runner-local publish/restore，并验证非特权用户权限；无持久化大包、无算法回放、无融合资格。正式 catalog/旧 key 不改。 

- [V2-P1-06-C3-A 自动运行 50719845532](https://github.com/maizifei/slam-cloud-lab/actions/runs/50719845532)（提交 `79dd2dedd5cd4adbd7888323bf533fe11d979031`）；[P0 CI 50719845550](https://github.com/maizifei/slam-cloud-lab/actions/runs/50719845550) 通过，[ledger reconcile 50719845572](https://github.com/maizifei/slam-cloud-lab/actions/runs/50719845572) 已启动。真实候选转换、反序列化和隔离验收待结果。本地候选 2 tests passed / 1 ROS2 test deferred to Jazzy，地图 4 tests 和 logical SQLite 1 test passed，workflow shell/YAML 解析通过。

### 2026-12-21 · C3-A 验收与 A1-F-R2 语义核验
- [C3-A 50719845532](https://github.com/maizifei/slam-cloud-lab/actions/runs/50719845532) 全部通过；[qualification](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17403877398/files/qualification.json) 和 [conversion](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17403877398/files/conversion.json)。800+7999+16000+39264=64063 消息，ROS1→ROS2 逐 topic 完整字段 readback 摘要相等，cold publish/warm restore 与 reference isolation PASS。尚未算法运行或晋升；保留 original header/record/t，未确认 scan header origin。
- [A1-F-R 50719378193](https://github.com/maizifei/slam-cloud-lab/actions/runs/50719378193) 两次归一化均通过，但 [bag audit](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17403684973/files/dataset-work/data-evidence/bag_audit.json) 显示 127079 消息计数、类型、首末记录时间、metadata 完全一致，三个 topic 的原始 CDR hash 均不同，未进入回放；可能是 CDR padding，未证实。
- A1-F-R2 增加 ROS Jazzy 实际反序列化全部 Imu/NavSatFix/CustomMsg 字段、时间戳、全量点与保留字段、顺序、topic schema、metadata 的固定格式有序摘要；仍记录原始 CDR 和 DB SHA 差异。只有字段语义严格一致才允许回放，当前 DB 容器 SHA 仍锁定 replay 前后，历史 C 与双回放精度门槛不变。不能补称历史 A1-R 数据逻辑等价。地图算法/参数冻结，若字段 digest 仍不一致则停在数据层调查。

- [V2-P1-07-A1-F-R2 50721681854](https://github.com/maizifei/slam-cloud-lab/actions/runs/50721681854) 已自动触发（提交 `58b70d422590ebc3e7f21622b4d173e638e3eeb2`），[P0 CI 50721681760](https://github.com/maizifei/slam-cloud-lab/actions/runs/50721681760) 已通过；本地地图 4 项和语义校验 2 项测试通过，Jazzy 实际消息 roundtrip 在 runner 执行。真实双归一化字段与轨迹待验收。
- C3-B-A 按源代码定位 consumer 风险：Super-LIO `c13c5de2b7c714f1a7242fb9867d41a9ead53c74` 的 Ouster(7) 分支按 filter_rate 遍历，使用 header + t*1e-9，frame end 采用最后有效点并非最大 t；deskew 以该 end 推进状态，存在组织化点云中更晚点无正确运动补偿的可能。需真实 800 帧审计确认。
- C3-B-A 固定 C3-A 摘要与源锁，独立复验候选 bundle；消费者使用只读 view，在 pinned Super-LIO 源上核对字段、time origin、end 定义、extrinsic use 和 IMU synchronization，以 NTU 原生 Ouster 参数子集（stride3，2~150m）统计每帧最后/最大 accepted t、晚点数、非单调计数、候选 header 起/末两种解释与三路 IMU bracket、初段 IMU norm。静态 TF T_L_I 与标定一致，consumer 实际用 p_I=R_I_L*p_L+t_I_L，应使用逆变换；本例 R=I，t_I_L=(-0.006253,0.011775,-0.007645)m。绝不凭 record-header 诊断给 header origin 定论。不运行 estimator 或晋升；C3-B-B 待证据决定最小时间修正及原速回放，C3-C 仍是 GNSS 观测独立资格。

- [V2-P1-06-C3-B-A 50722080851](https://github.com/maizifei/slam-cloud-lab/actions/runs/50722080851) 已自动触发（提交 `7d61490881bda74c28f11b74ea03b2123e94a4b2`），[P0 CI 50722080854](https://github.com/maizifei/slam-cloud-lab/actions/runs/50722080854) 通过，[ledger reconcile 50722080845](https://github.com/maizifei/slam-cloud-lab/actions/runs/50722080845) 已启动。3 项本地 consumer tests passed，Python/YAML/shell syntax checks passed；真实 800 帧验证仍待结果，未进入算法回放。与 A1-F-R2 并行。

### 2026-12-21 · A1-F-R2 / C3-B-A 实验验收
- [A1-F-R2 50721681854](https://github.com/maizifei/slam-cloud-lab/actions/runs/50721681854): [bag audit](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17406940500/files/evidence/v2-map-full-r2/data-evidence/bag_audit.json) 127079 messages，三 topic 全字段、header/record time、顺序、schema、metadata 完全一致；CDR 和 DB3 文件 SHA 仍不同。验证 R2 两次独立归一化的测量语义等价，不追溯宣告早期 A1-R 等价，也不证明所有差异是 padding。
- [原始日志 17406446744](https://github.com/maizifei/slam-cloud-lab/actions/runs/50721681854/artifacts/17406446744) checksum verified a8c632e787d4fc44e9f4e3077456459b967fb07ecd8720e5104667be61b5a8f2；两次定位节点与 416818 点 map init 成功，recorder.ready 存在，但短生命周期 ros2 topic info --no-daemon 对 /livox/imu 和 /rtk/livox_lidar 均输出 Unknown topic；未进入 bag play，两次 runtime_exit=1，无轨迹，非精度失败。A2 不晋级。
- R3 [语义锁](map/rtk-semantic-lock.json) 来自 R2 的实际双独立摘要；每次新的单次归一化仍对全量字段与 metadata 逐摘要匹配，冻结当前 DB3 SHA replay 前后；不再重复双归一化。改为 [persistent rclpy graph barrier](runner/graph_barrier.py) 持续等待可靠 publisher 与实际 super_lio 对应 subscriber 的匹配并记录 endpoint 和 odom recorder graph，探针不发布任何 sensor 消息，保留真实 DDS 验收。冻结原 binary/map/config、2 次完整 1x 和原有精度门槛。
- [C3-B-A 50722080851](https://github.com/maizifei/slam-cloud-lab/actions/runs/50722080851) [bag audit](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17405565318/files/consumer/bag_audit.json) 全部 800 帧存在非单调 accepted t、last != max；14,039,871 accepted points 中 618,330 (4.40%) 晚于原 consumer end，last→max 平均 8.947ms、最大 20.622ms。header 间隔 100.001ms、raw/accepted max t 均约 99.902ms；record-header +13.597ms，record-(header+max) -86.305ms，未证明共同 clock 或 header origin。Ouster/ STIM/3DM bracket 覆盖分别 798/799/799 of 800（两种 framing 假设均同）。C3-B-B 先使用 Ouster IMU，最小 max-offset 修复与显式 start/end 假设，不修改标准 catalog 或 GNSS/HF。

- [A1-F-R3 50727561211](https://github.com/maizifei/slam-cloud-lab/actions/runs/50727561211) 已自动触发（`85a10ea915fa328e58ab1585d4631bd28c80664c`），仍待真实轨迹验收。
- C3-B-B [固定实验](data/fpv2/c3bb-request.json)：同一 pinned Super-LIO 编译、同一 C3-A 候选语义锁与原始时序、同一 Ouster IMU 及标定，三个独立进程/ROS domain 依次原速回放。legacy_last_start 保留旧行为，max_start 仅修正 scan end，max_end 同时测试 header 为帧末假设。只修改 Ouster 消费者实验 checkout，默认仍是 legacy，正式 catalog/算法/benchmark 不晋升。NTU 参数固定，统一将 hash capacity 设为 2M 并关闭 map/dense 可视化，降低 CI 资源消耗，不调滤波器噪声。持续 DDS 匹配前置检查、每帧时间策略日志、输入与 binary 前后摘要、完整 TUM，两个修正臂各至少 760 帧收包、720 有限严格递增有效位姿、跨度≥70s、最大间隔≤1s、最大步长≤2m、四元数有效；baseline 仅诊断，不做精度或 header origin 定论，GNSS/HF/参考完全隔离。失败保留证据。2 项 replay 本地测试及 Python/YAML/shell syntax checks passed；实际编译/回放待 Actions。

- [地图 R3 P0 CI 50727561272](https://github.com/maizifei/slam-cloud-lab/actions/runs/50727561272) 通过。[C3-B-B 自动运行 50728171098](https://github.com/maizifei/slam-cloud-lab/actions/runs/50728171098) 已启动（`939905a9797ec04113eeddd53d91a4dd8ae60673`）；[P0 CI 50728171160](https://github.com/maizifei/slam-cloud-lab/actions/runs/50728171160)、[ledger 50728171121](https://github.com/maizifei/slam-cloud-lab/actions/runs/50728171121) 已启动。后续先核对 R3 原速两次全长轨迹的既有门限；若通过才启动 A2 B-mode HF 隔离；C3-B-B 先核对三个 arm 的 timing receipt/运行完整性、真实 pose span、连续性与相对轨迹；即使两种 corrected 策略运行正常，仍需独立时间来源证据与参考关联才能选择 header 语义，并在 C3-C 独立验证真正 GNSS 观测及参考隔离，禁止以融合 INS 作为 GNSS 观测。不得绕过 P1 gate 启动 P2 或默认晋升。

### 2026-12-21 · A1-F-R3 与 C3-B-B 验收
- [A1-F-R3 50727561211](https://github.com/maizifei/slam-cloud-lab/actions/runs/50727561211) 未进入真实回放，prepare 发现 current fields do not match R2 lock；[R3 compact 17407542942](https://github.com/maizifei/slam-cloud-lab/actions/runs/50727561211/artifacts/17407542942) ZIP SHA d9ca92174921b9668a0f09267afd04b75b1c6469751cb1e0a48a5fc4718e1be3 已验证。[R2 compact 17406940500](https://github.com/maizifei/slam-cloud-lab/actions/runs/50721681854/artifacts/17406940500) ZIP SHA edbdeb470e623b40f9395040026f5c08e221ee45448acf726d0f457673e751ad 已验证。Python 直接读取 ZIP 中的 JSON，R2 first/second 和 R3 current 在 version、metadata、完整 logical 均精确相等；R3 锁文件在 JavaScript 中处理纳秒整数时产生精度损失，五个边界相差 16/12/95/-103/-36 ns（actual minus lock）。无需改变算法、数据语义或精度门槛。
- R4 使用经 SHA 验证 R2 原始 ZIP 中精确 int64，锁文件边界为十进制字符串，运行时要求 Python int 并精确比较，锁全字段摘要、schema、metadata；保存 R3 真正 snapshot 作为 fixture。4 项本地测试通过，1ns 偏差/float/摘要或容器改变均拒绝。继续原来两次完整 1x、冻结 localizer/map/config，沿用 R3 持续 DDS match；A2 尚不晋级。
- [C3-B-B 50728171098](https://github.com/maizifei/slam-cloud-lab/actions/runs/50728171098) [compact 17407937836](https://github.com/maizifei/slam-cloud-lab/actions/runs/50728171098/artifacts/17407937836) 与 [raw logs 17407503549](https://github.com/maizifei/slam-cloud-lab/actions/runs/50728171098/artifacts/17407503549) 均完成 SHA 校验；3 臂真实运行，DDS graph/初始化/bag exit 均通过；legacy/max_start/max_end 实际接收 638/589/792，轨迹 630/580/783，跨度 78.79/78.91/78.91s； max gap 0.210/0.300/0.201s，最大步长 0.898/1.299/0.858m，路径 242.07/247.39/236.96m，末位置各不相同。max_end 单臂 runtime_pass=true，另外两臂收包及 pose coverage 不足；所有收到帧 timing_error=0。三组实际观测不同，因此不能据此确定 header origin 或精度。Pinned source 的 IMU / PointCloud2 subscriber 均 best_effort，而 graph probe reliable-compatible 不代表已完整传输。C3-B-B-R 需要独立锁定传输与完整回放后才可比较。正式 catalog/融合/默认算法未改变。

- [A1-F-R4 自动运行 50738929326](https://github.com/maizifei/slam-cloud-lab/actions/runs/50738929326) 已启动（`b615408721dcbcb4e4f6c5d1e3965b97fda29f77`），真实 fixture/plan 测试通过，[P0 CI 50738929284](https://github.com/maizifei/slam-cloud-lab/actions/runs/50738929284) 通过；进入真实独立归一化。地图 R4 未改变 replay_r3.sh。
- C3-B-B-R [固定请求](data/fpv2/c3bb-retry-request.json)：在 C3-B-B 已验证实际 patch SHA 上仅加入实验可选 reliable IMU/PointCloud2 subscriber（默认仍 best_effort）、明确可靠/volatile bag publisher QoS（depth 500/20 保持原 subscriber 深度）和回调前 exact sec/nsec receipt。仍同一 Ouster IMU、同一三臂 timing policy、同一 pinned source、标定、NTU 参数和 1x；三臂均要求与输入 bag 800 LiDAR/7999 IMU 有序 int64 纳秒摘要逐条一致，无缺失/重复/乱序，全部 800 帧通过 timing/consumer log，保留原正确策略 pose/continuity 门槛；原速播放预设实测耗时 78–105s 宽门槛（含启动 delay），不自动降速。仅当三臂实际输入及收包完整才输出同 numeric timestamp 插值、仅平移起点对齐的相对差异诊断；不是 GT/PTP 时钟证明。原始 callback receipt 和轨迹在 Actions 90 天，紧凑 sensor_delivery_audit 与有效配置长期 ledger。4 新测试、2 原有测试与 Python/YAML/shell 校验通过；本地恢复严格 source SHA 并验证旧 patch 和新增 patch 精确哈希，真实 C++ 构建及 ROS2 回放待 Actions。若仍无法完整交付，先定位实际缺失/顺序/速度，考虑封闭式可靠回放，而不放宽门槛；C3-C GNSS 与 A2 HF 尚未启动。

- [V2-P1-06-C3-B-B-R 自动运行 50739378558](https://github.com/maizifei/slam-cloud-lab/actions/runs/50739378558) 已启动（提交 `4a489c649fa926924da11b24cda15d3a3ed2d44f`），[P0 CI 50739378739](https://github.com/maizifei/slam-cloud-lab/actions/runs/50739378739) 已通过。上一轮 R3 与 C3-B-B 两个失败 Run、紧凑证据均已自动持久化；本轮审查时 [账本](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/INDEX.md) 264 次运行、286 个产物、240 个 compact_saved。大包/完整轨迹仍受各自 Actions 期限约束。下一轮按 R4 轨迹门槛和 C3-B-B-R 精确投递/运行门槛判断，成功才进入 A2 与下一阶段 C3-C；无 header 或 GNSS 证据不晋升。

### 2026-12-21 · A1-F-R4 与 C3-B-B-R 实验收口
- [A1-F-R4 50738929326](https://github.com/maizifei/slam-cloud-lab/actions/runs/50738929326) [原始产物 17413995759](https://github.com/maizifei/slam-cloud-lab/actions/runs/50738929326/artifacts/17413995759) SHA256 90758d0cc8e9b25b232d7e29dd4f547b2b21165439947d1c4971a5ea166f8575 verified；[compact 17413563242](https://github.com/maizifei/slam-cloud-lab/actions/runs/50738929326/artifacts/17413563242) SHA256 00a7cdfbba142741242bca950144d86081543f478fdb137949c295d8f6099104 verified。exact R2 lock、input prepare、read-only map、DDS match、两个全长回放均通过；各 5851 poses，span 596.616s、gap max 0.136s、trajectory SHA identical、pair RMSE 0，然而 max_norm 1689113.57m、max_step 726.74m、与 C 双向 RMSE 698421.45m。不是输入校验、进程失败或重复性失败，而是可重复严重发散。C 参考轨迹 5843 samples、max norm 59.0m、max step .500m；不是独立 GT。
- R4 ICP init 19368 点失败(score 1.52099)，19320 点成功(1.47837)，首输出 1764590370.33957；历史 C/A1-R 相同 19426/19331/19354 点三次匹配，score 1.5478/1.51136/1.49374，第三次成功，首输出 1764590371.153631。R4 第一共同 C timestamp 已差 0.2155m，约 40.02s 后 100m，90s 约 7577m。初始 ICP 分数更低但发散；因果未确定，早期输入、初始窗口、后续有效平面约束需区分，不能再盲重放 600s 或仅调 fitness 阈值。A2 不晋级。
- A1-D1 [固定请求](map/a1-startup-diag-request.json) 复用 R4 语义锁及原 map/config、gravity baseline、frozen binary SHA，再对三个 exact upstream git blobs 仅加入 opt-in reliable QoS/逐次 sec+nsec callback、init 每帧/匹配 attempt、每次 Observe 有效约束计数/信息 trace/RHS/state norm 的只读诊断，独立 build overlay，不改 ICP/ESKF 数值逻辑。1 个 best_effort 对照、2 个 reliable arm，同 publisher reliable QoS，90s 1x，实际 bag 记录前缀精确 receipt 与回放 callback 按序逐条匹配，两个 reliable arms 继续原有 short gate + 双向 C/pair RMSE≤0.2m；即使通过也只获得 short screen，完整 R5 需其后验证，不启动 HF。4 项本地测试通过，实际 upstream blob hash patch shape 验证通过，workflow shell/YAML/Python parse 通过；C++ 编译/回放待 Actions。诊断约束 telemetry 的计数是最后记录的迭代 mask，而非独立真值或产品质量指标。
- [C3-B-B-R 50739378558](https://github.com/maizifei/slam-cloud-lab/actions/runs/50739378558) [compact 17412656390](https://github.com/maizifei/slam-cloud-lab/actions/runs/50739378558/artifacts/17412656390) SHA256 8810134967d40d5dd484857e76bd7db15cf72f4940304f693436270f9d1a8274 与 [raw 17412621729](https://github.com/maizifei/slam-cloud-lab/actions/runs/50739378558/artifacts/17412621729) SHA256 7a6008d393d9bc59d630f1f43c914f617f4b059ded35af49f87341ac3b470f53 verified。3 臂全部 800 lidar/7999 imu 完全精确有序 header receipt、0 缺失/重复/乱序；pose 791/790/790，max gap .111/.116/.110s，max step .541/.485/.498m，path 245.96/245.57/236.26m，wall 83.84/83.83/83.83s，runtime/acceptance/delivery gate 全部通过。相同数值 timestamp 的平移对齐相对轨迹差异 RMS 5.410/4.305/8.840m（legacy-max_start/legacy-max_end/max_start-max_end），仍不可作为精度或 header origin 证明。C3-C 可执行独立 evaluator 和 raw GNSS 质量/杆臂证据，禁止 INS nav/heading 当 GNSS 观测，未晋升 catalog 或融合。

- [A1-D1 自动运行 50747355076](https://github.com/maizifei/slam-cloud-lab/actions/runs/50747355076) 已启动；提交 `e9dad98e7297ecbb52cd6f4a2549d7ef5e6abc0b`；[P0 CI 50747355066](https://github.com/maizifei/slam-cloud-lab/actions/runs/50747355066) 已通过。
- C3-C [固定请求](data/fpv2/c3c-request.json)：不重复编译 LIO 或回放；实际验证 C3-B-B-R raw/compact 及 C2-B audit ZIP SHA256、合同 key、三臂回调时间序列和 pose count，复用这些轨迹；Google Drive provider 只读重新获取原始锁定包/标定/参考，7.54GB bag SHA256 精确匹配后按 C2-B wire schema 解码原 GNSS/INS。headerless fix_info 按同天线 bag record timestamp 双向唯一 nearest ≤10ms 配对，不把 status=0 当 RTK fixed；审查 fixed/float、covariance、fixed 连续段及跨传感器时间覆盖、dual status 与天线标定线索。离线 evaluator 三臂同 10Hz 公共有效交叠、前 20s 刚体无尺度位置 fit（秩不足拒绝），仅后段报告条件位置残差及 5s 位移模长差；另与 raw INS 比较以核验参考关联。它不是独立 GT/准确度/SE3 RPE 或 scan header origin 证明，不能用于自动选择策略或融合。4 本地单元测试及真实三个 ZIP SHA、C3-B-B-R 7999/800 帧回调摘要与 791/790/790 轨迹读取检查通过；Actions 原始数据解码及评估未完成。紧凑 qualification/gnss_audit/evaluation/source receipt 持久化；无原始真值、数据或凭据上传。不改变 catalog、旧 data contract 或算法，C4/A track 仍需杆臂、时钟、独立评价证据与明确审批。

- [C3-C 自动运行 50748150175](https://github.com/maizifei/slam-cloud-lab/actions/runs/50748150175) 已触发（提交 `b3d49539bb8c2da68932916dc7222c727218ee81`）；独立 [P0 CI 50748149677](https://github.com/maizifei/slam-cloud-lab/actions/runs/50748149677) 与 [evidence ledger 50748149823](https://github.com/maizifei/slam-cloud-lab/actions/runs/50748149823) 已触发。C3-C 和 A1-D1 两条任务互不依赖并行；下一轮依据质量关联/条件参考结果及地图短窗 receipt/约束诊断选择推进 C4 / A1-R5，禁止从动作执行成功直接进入 A2、V2-08/09。

### 2026-12-21 · A1-D1 / C3-C 结果审查
- [V2-P1-07-A1-D1 50747355076](https://github.com/maizifei/slam-cloud-lab/actions/runs/50747355076) [raw 17415796937](https://github.com/maizifei/slam-cloud-lab/actions/runs/50747355076/artifacts/17415796937) SHA256 4abf8eb683afa78d20183fc83a38098b36d04cf88141e2850b7b0f7a944ce718；[compact 17415612349](https://github.com/maizifei/slam-cloud-lab/actions/runs/50747355076/artifacts/17415612349) SHA256 2af50c6bd8333c916707ccbf712fb95d0ae9938c0d341a7b4607d6de0eac155d verified。三臂（BE/REL1/REL2）完全精确有序投递 884 lidar/17989 IMU，852 poses、86.696s、max norm 24.926m、max step .500m，三条轨迹 SHA256 1a0cf6633b4ce44878d93976d2e52c45d82c0699045f6a86f30adf3fd97d0ef1 相同，C 的 852 poses 双向 RMSE 0，三臂启动窗口相同（19426/19331/19354 点，1.54780/1.51136/1.49374，第三次接受），3363 OBS iteration records/852 frames、最少 125 有效约束、0 zero/nonfinite。与历史 C/A1-R 一致，而 R4 第二次错误初始化后发散。BE 同样通过，不能将修复归因为 reliable；诊断构建、逐条回调日志和播放条件不同，根因尚未因果隔离。只通过短窗，不晋升 B/A2。
- [V2-P1-06-C3-C 50748150175](https://github.com/maizifei/slam-cloud-lab/actions/runs/50748150175) [compact 17414199576](https://github.com/maizifei/slam-cloud-lab/actions/runs/50748150175/artifacts/17414199576) SHA256 192dbf2978400bcc0d1851979e0ef867dd119723efac58070bfbaeff02fe7226 verified。左右 GNSS 160/160 unique mutual record-time pairs；fixed 99(61.875%)/0，float 61/160，left fixed run 40.00s/0.498s/7.514s，max gap 12.497s。关联 P95 0.315/0.374ms；仍无 GNSS antenna TF/杆臂，headerless quality 仅诊断。参考 2424 timestamps 与 raw INS 最近 header 最大 119ns，但 raw INS 前缀/后段位置 residual 11.740/13.307m，具体坐标/参考点未经确认，原始坐标不可视作统一米制。三臂 common 790 grid / fit 200 / held out 590：legacy/max_start/max_end held-out position RMS 5.244/10.754/2.542m，5s displacement magnitude difference RMS .883/1.162/1.492m；不同指标排序冲突，非独立 ATE/SE3 RPE，不确定 scan header origin。不晋升 GNSS/HF/benchmark；后续 C3-D 检验 raw INS 坐标表达和候选独立参考数据集。
- A1-F-R5 [请求](map/a1-full-r5-request.json)：只将 D1 的 reliable arm 扩展至全序列重复两次；实际恢复并核对 D1 原始 ZIP、patch、source SHA、合同 key、精确 90s 回调前缀、启动 telemetry 以及 852 pose 参考；记录重建 diagnostic binary 与 D1 SHA 是否一致，两个 arm 始终同一已审核构建。保持 1× 与数据/地图/config/algorithm/语义锁及旧全长 gate：双向 C 与配对 .2m 以内、覆盖≥95%、最大步长≤2m、gap≤1s、norm<1000m、与 C 首末差≤.5s；另要求完整 callback receipt、D1 启动窗口/ICP telemetry 一致、90s D1 prefix 双向 .2m、有效有限地图约束记载。原始数据只读，D1/C 不可见，未启动 HF/GNSS、不默认晋升。14 本地 map 单元测试、真实 D1 ZIP 与合同/轨迹/回调摘要、YAML/bash syntax 通过；实际 Actions 编译与全长回放待确认。

- [A1-F-R5 自动运行 50750823021](https://github.com/maizifei/slam-cloud-lab/actions/runs/50750823021) 已启动（提交 `ec3ae332f7a086ecb6616b616817d8e9743366a3`）；[P0 CI 50750823071](https://github.com/maizifei/slam-cloud-lab/actions/runs/50750823071) 通过。
- C3-D [固定请求](data/fpv2/c3d-request.json) 分两个互不依赖 Actions job：D1 复用 C3-C 与 C2-B 摘要，重新取得 exact raw parking02，按真实 wire schema 读 GNSS 与 INS，测试 x=lat/y=lon、x=lon/y=lat、ECEF 三种假设，须两天线各≥150 个 header nearest≤100ms 且物理距离 P95≤20m、唯一候选才做 local ENU diagnostic 及条件参考 fit/held-out；不把 raw 未知单位当米，不发布绝对坐标，不预设杆臂/融合资格。D2 并行向新场景扩展：C1-R2 原始 inventory SHA256 锁定 ugv_transition01 11,460,922,572B 归档、346,543B 原始 reference；上轮 ubuntu runner free 约 89GiB，允许单个最大12GiB归档、解包总计≤55GiB、保留≥8GiB、最多4个 ROS1 bag，实际 free 不足停止，不申请更大/付费 runner。先取得小参考、校验已锁 MD5/size 并生成 SHA；完整下载/归档成员审查/受限解包并按真实索引记录 topic/type/计数/时间，核对参考列与 bag 记录数值时间范围；不实际运行算法或宣称 laser tracker 独立性、点云语义/时钟资格，后续再按数据证据选择 C4。两组工作仅保留 compact/源锁，数据不入 Git/artifact。4 本地合成单测及真实 C1-R2 inventory/C3-C 源锁验证、Python/YAML/bash syntax 通过。地图 R5 不阻塞 FPV2 两个 job。

- [C3-D 自动运行 50751505896](https://github.com/maizifei/slam-cloud-lab/actions/runs/50751505896) 已启动（提交 `240c3ce1c07754017ff949bcbadabd5811568e85`）；[P0 CI 50751505389](https://github.com/maizifei/slam-cloud-lab/actions/runs/50751505389) 与 [ledger 50751505948](https://github.com/maizifei/slam-cloud-lab/actions/runs/50751505948) 通过。两 job 独立 fail-fast=false；地图 R5 正在真实归一化。
- P0 ledger 小型检索修复：审查时 280 次运行、295 个 artifacts、248 compact_saved；A1-D1 与 C3-C 紧凑证据均已保存，但 C3-C/C3-B-B-R 的 experiment ID 列为空（嵌套 request、多 resolved-plan）。现在优先核对显式 V2 run-name，识别已归档 qualification/repeatability/嵌套 request、唯一子 task ID；generic 无法唯一判定仍保留 unknown。3 项单测通过，实际 C3-C/C3-B-B-R 产物解析正确。自动 ledger 重建待 Actions 结果；不改已有原始实验事实和 artifact 期限。

- [C3-D1 parking job](https://github.com/maizifei/slam-cloud-lab/actions/runs/50751505896/job/156609277039) 在本轮推进中已成功，[compact 17416831345](https://github.com/maizifei/slam-cloud-lab/actions/runs/50751505896/artifacts/17416831345) SHA256 c902546b59df42bb785ad5d60969c75f812882907928efb90afd44500e5666cf verified。唯一物理候选 `x_lon_y_lat_z_alt`：两天线各160 header pairs，nav-to-antenna distance P95 1.808/2.250m，frame 3dm_nav_wgs84 child 3dm_nav；WGS84→ECEF→ENU 后 path 241.544m，前20s位置残差 RMS .06947m、留出 RMS .12366m/P95 .17573m/max .18293m、5s位移模长 RMS .15032m。此前 raw INS 13.307 数值残差不可解释为米，已纠正；新结果支持 reference 和 fused INS 同源/紧密关联的诊断，不构成独立 GT 证明，不能当 GNSS 杆臂估计；GPS YAML 仅 frame_id/gps_topic/hz/type/vel_topic，无杆臂。C3-D2 transition 正在获取/审查；不改变 executable catalog、算法、GNSS/HF 或 header origin。

- 检索修复 [P0 CI 50751900499](https://github.com/maizifei/slam-cloud-lab/actions/runs/50751900499) 和 [ledger 50751900512](https://github.com/maizifei/slam-cloud-lab/actions/runs/50751900512) 均成功，实际账本已显示 C3-C 的正确 experiment_id；检查时 285 runs / 297 artifacts / 250 compact_saved。D1 raw 仍有 14 天期限，其他紧凑件按 Actions TTL 和 durable ledger 记录。


### 2026-12-21 · A1-F-R5 / C3-D2 结果审查与下一轮
- [A1-F-R5 50750823021](https://github.com/maizifei/slam-cloud-lab/actions/runs/50750823021) 计划与真实回放完成，严格 evaluator 失败。下载核对 [raw 17418731640](https://github.com/maizifei/slam-cloud-lab/actions/runs/50750823021/artifacts/17418731640) SHA256 3b31441ef7aeeb2ffaabe42bccd818555f6bd853d5f90daa2132958c733e6405 与 [compact 17419345223](https://github.com/maizifei/slam-cloud-lab/actions/runs/50750823021/artifacts/17419345223) SHA256 cbc32462af6a7e8080e857d338a47ae8e02f13b3c842aa1a12d618c526b33596。与 D1 完全相同 diagnostic binary SHA256 4ed5e8b20e17547fcfe1afa9c230767fb65aff086e583b3e4d8c79bbc5492cb9、语义锁、启动窗口及输入。Arm1 完全精确有序接收 5878/5878 LiDAR、119819/119819 IMU；5843 poses，max step 408.07m、max norm 995488m、历史 C RMS 415935m，5445/5843 零约束帧。Arm2 丢 105 LiDAR/2063 IMU，后段约10.9s gap，但初始发散与 arm1 一致；因此初始发散不是投递缺失导致。
- D1/R5 初始 ICP 三次均为 19426/19331/19354 点，第三次接受，首输出 timestamp 1764590371.153631；第三次评分 1.493735177566569 vs 1.4937298571214563，首 pose 差约19µm。R5 相对 D1 的先验地图轨迹差约4.476s达.236m、5.6s达1.04m、10.186s达10.06m、40.516s达101.1m；37.587s 后有效约束<20，40.514s 零约束，90s RMS 1731.38m。历史 C/D1 均非独立 GT。TBB 线程局部累加及 NN/门限、ESKF 状态传播是待隔离的假设；不同 runner 的 CPU 浮点行为尚未验证。停止盲目重复全序列，不更改旧权重或晋升 A2/B。
- A1-D2 [请求](map/a1-numeric-diag-request.json)：同一个隔离编译、原输入和 map、60s 1× reliable，共五臂（baseline×2，ICP 成功后 ESKF 初始 x ±20µm、TBB max_allowed_parallelism=1）。严守 D1 header prefix 精确顺序和原语义锁，记实际施加量、初值窗口、逐迭代有效约束/信息矩阵对角线/RHS、原 filter state、CPU 信息、轨迹双向差异；D1 和历史 C 只在评估端可见。判定执行完整性与历史筛查分离；即使全部通过也不自动晋升。若微扰或串行对照仍无法隔离，下一步检查滤波数值/退化状态，独立 prior-map 观测健康 gate 与 LIO+map 解耦架构，不继续 600s 重跑。
- [C3-D2 50751505896](https://github.com/maizifei/slam-cloud-lab/actions/runs/50751505896) [compact 17416832297](https://github.com/maizifei/slam-cloud-lab/actions/runs/50751505896/artifacts/17416832297) SHA256 d5e8190af754876b38eeae8a91d1e5dfc4f47e8274192c6838e66fa186b16d13 已校验。ugv_transition01 归档 11,460,922,572B，single raw bag 32,645,006,567B SHA256 3d3dcb6cbffdd2266cd03e99026209eb3334fa052a36969b79c113a71639de28；reference 346543B SHA256 cb1ba33fc3df91309aed7826f6d7d7a1dc47f5616a94eec3b49d9f3a6c0b742e，6245 行×8，数值时间范围 395.39s；LiDAR 3749/IMU 37490，STIM300 75200，3DM 184225，两天线各750 fix/fix_info，INS 11361。约375s bag；5940 reference 数值时间戳落在 LiDAR record time 范围，尚非传感器时钟证据。通过完整获取与 raw index，不代表独立 GT、GNSS 或算法资格。
- C4-A [请求](data/fpv2/c4a-request.json)：严格验证 D2 compact SHA、C1-R2 inventory 与 C3-A 7 个标定/元数据源锁，然后同一 provider 精确获取 transition 两个对象与小型标定证据，55GiB 解包上限、至少8GiB余量，匹配 bag SHA。复用通用 ROS1 schema/decoder/aggregate，精确审查 13 个 topic 的类型、MD5、逐条 payload 计数、真实 header、点内时间字段、TF、三路 IMU、左右 GNSS fix/quality 连续段，比较 parking wire definition。只以锁定 release metadata/TF 检查标定候选；不直接继承 parking 的外参或 scan header 原点。参考格式/四元数范数/时戳覆盖及 INS 坐标假设仅做诊断，不把其当作精度。C4-B 才按真实配置与时钟证据进入候选规范化和原速 LIO 对照。尚未改变 executable catalog 或 GNSS、HF 算法。
- 本地 17 项 map、3 项 transition、5 项旧语义单测通过；真实 D2 ZIP 可解析、13 topic lock 通过，两个 C++ 精确原始 blob 的补丁形状、请求计划解析、YAML 与 shell syntax 通过。真实 C++ 编译、回放以及 32.65GB payload 审查待 Actions；不自动晋升任何新版本。

- 自动触发 [A1-D2 50761433000](https://github.com/maizifei/slam-cloud-lab/actions/runs/50761433000)（plan job 已通过，五臂实测启动），[C4-A 50761433016](https://github.com/maizifei/slam-cloud-lab/actions/runs/50761433016)（审查 job 已启动），上游提交 `61e195f857c91525a9b27423ac06dd04710ea2a6`；[P0 CI 50761432972](https://github.com/maizifei/slam-cloud-lab/actions/runs/50761432972) 合同检查通过。已核验 evidence/v2 账本的 [R5 持久化 manifest](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17419345223/manifest.json) 与 [D2 持久化 manifest](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17416832297/manifest.json) 均 compact_saved；实验结论仍严格等待新任务真实输出。


### 2026-12-21 · A1-D2 / C4-A 结果与架构转向

- [A1-D2 50761433000](https://github.com/maizifei/slam-cloud-lab/actions/runs/50761433000)，[compact 17421482898](https://github.com/maizifei/slam-cloud-lab/actions/runs/50761433000/artifacts/17421482898) SHA256 6a0f73809a15790d604364a7bbcfe8db320289bd114aeb6567961ad4b67794bf，[raw 17420844507](https://github.com/maizifei/slam-cloud-lab/actions/runs/50761433000/artifacts/17420844507) SHA256 5948e4ca132dd6618396ba4e3e5c6b1d8e04e5d2a876f856468b6ce3d9785220，Actions 全部成功，compact 已核验 durable ledger；五臂可靠 exact receipt、557 poses，56.64s，全部 short_reference_screen_pass=false。baseline1/2 与 TBB serial 位置 pair RMS=0；各 vs D1 RMS222.174m、max norm783.616m、159/557 zero constraints；+20.027µm RMS127.858m/max533.219m/94 zero；−20.027µm RMS25.257m/max24.095m/0 zero、min used125。相对 baseline +/− 位置 RMS293.457/215.088m。均非独立 ATE。TBB 单线程不改变本轮失稳，且 20µm 级扰动改变后续轨迹；有效约束数不是正确定位证明。结束 A1 原 Localization 默认候选重跑，不宣称具体 ESKF 根因已识别；保留冻结原历史与 LIO 基线。
- **V2-07-A2 方向**：独立局部 LIO（不读取先验地图）→原生去畸变 IMU 帧末云+同一状态 pose、时间戳→独立地图定位观测→健康 gate（匹配质量、可观测性、时序、协方差与恢复）→独立 HF absolute map factor。地图定位丢失时 LIO 不停止、不改写局部状态；HF 仅消费经资格验证的观测。A2-A 实际冻结地图和 query 验证前两部分；A2-B 接下来检查点面可观测性、错误匹配与离群拒绝/恢复、增加显式 frame/time/协方差契约和在线独立 matcher；A2-C 再接 HF 进行禁用 GNSS 的 B 试验，A2-D 全序列/不同场景，V2-08 才推进三融合 profile。均无自动晋升。
- [A2-A 固定请求](map/a2-split-request.json)：保留 R2 精确 bag lock、D1 60s header prefix、Seq1 prior map/Seq2 query、gravity baseline、同一初始位置候选但不得使用 query GT。独立隔离 overlay 仅修改 ROS reliable receipt 和每10帧发送一次已去畸变/下采样 IMU frame CloudPose，记录 state stamp/实际 scan end 差而非伪造相同；mapping mode 不读取 prior map。记录每帧原 LIO pose，原子 packet 必须与相同时间戳 pose 完全对应（允许且显式记录 lazy publisher 初始化丢首包至多一条）；LIO 停止后才允许 matcher 只读 prior map 和写保护的 packet。独立 PCL point-to-point ICP（0.2m voxel、1m correspondence、35迭代），初步 gate：converged、0.5m邻近覆盖≥45%、inlier RMS≤.30m、相对 LIO 初值修正≤2m/15deg。通过才更新 matcher 自己的 T_map_odom，拒绝则保持完整 SE3；两臂 nominal 和第15–24 packet 强制缺失，不向 LIO/HF 发送结果。记录实时耗时、候选接受与恢复、输入哈希，初筛要求 nominal≥50%且丢失段后有接受；不等同点面可观测性、独立精度或 HF 资格。实际 C++ 编译与回放待 Actions，当前不切换默认算法。
- [C4-A 50761433016](https://github.com/maizifei/slam-cloud-lab/actions/runs/50761433016) [compact 17421615432](https://github.com/maizifei/slam-cloud-lab/actions/runs/50761433016/artifacts/17421615432) SHA256 2a4abd0046e69f92c5de1dd04b19630521e09b04fe661df415fc02fba3f02542，durable ledger 已核对。13 selected schema definition match parking，3749 lidar /37490 Ouster imu /75200 STIM300 /184225 3DM 明确 header 无倒序/重复，Ouster t sampled span median 99,899,660，候选 ns；lidar nearest Ouster IMU P95 5.986 ms 非硬同步证据。90240 TF records 稳定 T_L_I=[.006253,-.011775,.007645]、R=I，与 candidate YAML 一致；dataset_info.yaml 是旧版其他场景，不证明新序列 release assignment。左 fix 748/750 quality record pairs，fixed30/750=4%、float478（fixed runs4.50/9.56s），右750/750，fixed0、float459；左右 GNSS spatial separation P95 169.67m，INS WGS84 假设对两天线 P95 182.11/118.13m，物理 proximity gate 未通过，不宣称 GNSS heading/lever arm 或 INS independent GT。6245 reference 四元数仅1种且norm1，5940/5941落入lidar/imu header范围，位置参考候选、方向未知。准备 LIO candidate，不注册可执行 fusion benchmark。
- [C4-B 固定请求](data/fpv2/c4b-request.json)：锁 C4-A compact，9 source files和四路原始 ROS1 schema SHA、计数、实际序列静态 TF 与 candidate YAML 一致，独立 sequence-specific contract；复用 gdrive.acquire、normalize_candidate.convert 和 bundle/native publish/restore API，归一化完整 3749/37490/75200/184225 原始消息，逐条 CDR 读回语义 hash 精确匹配。25GiB normalized output预算、8GiB reserve、原 bag SHA、删除压缩包后换取空间，不上传数据；private reference 及 raw/store 对 fpv2-check 不可访问，仅 read-only sensor view。随后冻结 upstream Super-LIO Ouster patch 两个 60s 1× time hypotheses max_start/max_end，原生 header 精确 prefix、可靠 QoS、轨迹 gap/step、wall/scan acceptance、pair diagnostics，不默认判定 header 原点或精度，不启用 GNSS/HF。C4-C 依据新数据证据决定完整回放、参考配准及 GNSS 资格。
- 数据扩展边界修正：此前 C4-A 加入可选 capture 到停车序列 fingerprint 依赖 inspect_semantics.py，导致历史 C3-A key 可能变化。已恢复原文件逐字节，capture dispatcher 独立放在 transition_semantics.py，复用相同 wire decoder/Aggregate。实测 parking02 contract key 恢复至历史 0fc02b6321014b06c1737cd80517fb7e62213193a134918037d72bffc59c4edd；不改 C3-A request、provider、原算法、默认配置或 executable catalog。后续对多场景的通用 provider/转换/runner 做独立贡献，避免历史 case contract 受无关新增逻辑影响。
- 本地 19 项 map 单测、2 项 C4-B、3 项 C4-A、5 项旧语义单测通过；实际 C4-A durable JSON payload 9 source locks/4 wire locks/TF 和 candidate spec 解析通过，source shape、请求解析、YAML 和所有 shell steps bash -n 通过。PCL/ROS C++ 编译与真实回放仅在 Actions，尚未验收。

- 本轮自动启动 [A2-A 50768548731](https://github.com/maizifei/slam-cloud-lab/actions/runs/50768548731)（plan job 已通过，real map job 正在初始化），[C4-B 50768548729](https://github.com/maizifei/slam-cloud-lab/actions/runs/50768548729)（真实 build/normalized replay job 已启动），提交 `a3cd10463824ae38ce73545e45e783062bf5117d`；[P0 CI 50768548782](https://github.com/maizifei/slam-cloud-lab/actions/runs/50768548782) 已通过。原 D2/C4-A [持久化账本](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/INDEX.md) compact_saved；本轮后续先审查 A2-A 局部/同帧 packet 和独立 matcher 两臂健康结果、C4-B 完整 normalization/60s callback，再决定后续，不提前晋升。

### 2026-12-21 · A2-A / C4-B 工程故障复盘与定向重试

- [A2-A 50768548731](https://github.com/maizifei/slam-cloud-lab/actions/runs/50768548731)：plan、原冻结 binary/cache/source 验证通过，隔离构建步骤在执行 patch_split.py 时退出。日志 `ValueError: source shape mismatch: cloud_pose.cloud.header.stamp = toRosTime(state.timestamp);`。真实上游 c13c5de2 ROSWrapper Git blob d246f35164f3def62dcc62bffa3b8e2bdb76606b 内，body/world CloudPose 函数各有同一赋值；单次匹配保护正确拒绝歧义，不是 ICP、LIO 算法或地图数据失败。没有新轨迹、地图接受率或恢复证据。compact [17422978925](https://github.com/maizifei/slam-cloud-lab/actions/runs/50768548731/artifacts/17422978925) SHA256 0e0108f74cb2130fd6d4391b4bea9806e092ca3b81b86c1c6941f2163bc69776；[durable manifest](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17422978925/manifest.json) compact_saved。
- [C4-B 50768548729](https://github.com/maizifei/slam-cloud-lab/actions/runs/50768548729)：ROS2 Jazzy、依赖、冻结 Super-LIO Ouster patch 和实际 compile 均通过；normalize 在拉取 C4-A ZIP 前出现 ModuleNotFoundError，compact [17423941257](https://github.com/maizifei/slam-cloud-lab/actions/runs/50768548729/artifacts/17423941257) SHA256 03b16a1a4fe751b8d920e98c7f6698e9118192c4d91597a7ff44cc2ff83c8268；[durable qualification](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17423941257/files/normalization/qualification.json) 明确 normalization_pass=false、algorithm_run=false。源代码确定跨目录路径缺陷：coordinate_discovery.fetch_zip 内导入 v2/map_checkpoint.py，而直接调用该 helper 不执行原 main 的 sys.path 初始化，normalize_candidate 仅加入 data/plugins/runner；无源获取回执，不能归因 Google Drive/Secret 或数据 wire，更不能判断时间假设。
- **A2-A-R** [不可变 retry request](map/a2-split-retry.json)：保留原 A2-A request、D2/D1 证据、60s 1×、stride10、地图/数据/历史/算法/阈值和强制缺失门槛，只将补丁锚定 world CloudPose 独有 topic+序列化上下文，保留 body 发布函数原样，两文件先全部完成 blob/形状核验才写入；增加 map plan job 真实固定 upstream patch preflight（不分配后续大任务直到通过）。回归测双赋值、缺失/重复 anchor、retry scope；实际两个精确 Git blob 通过 patch、未做 ROS/PCL 实编译。仍仅证明 independent local LIO + map packet contract、nominal/drop health，未接 HF。
- **C4-B-R** [不可变 retry request](data/fpv2/c4b-retry-request.json)：显式解析 v2 共享 archive helper，在不依赖 cwd/PYTHONPATH 的子进程测试 helper 的真实 import/调用，实际 C4-A ZIP 摘要验证、9 source locks/4 wire locks/TF parse 成功。Actions 在无 data credentials 的预检步骤验证实际 C4-A artifact 和 candidate key，再编译、转包；正常化再次比较 preflight key，失败回执加入安全阶段标签和缺失模块（不输出 secret）。保持完整 source raw 32.65GB、预算、4 路原始数据不变、传感器只读 view 和独立 reference、两臂 60s 1×，不改 normalized payload 或算法/门槛。新增依赖指纹记录 archive/helper 的代码；停车 C3-A key 仍精确为 0fc02b6321014b06c1737cd80517fb7e62213193a134918037d72bffc59c4edd。不注册 executable benchmark。
- 本地 21 map、4 transition normalize、3 transition semantics、5 旧语义测试通过（33 项），实际 C4-A ZIP 摘要与 schema/source locks 确认，真实上游 blob patch 通过，YAML/bash syntax 通过；C++/ROS 运行、25GiB 规模归一化未验收。此轮只修复两个真实前置错误；不要重跑已成功的 A1-D2 或 C4-A。A2-A-R 健康门通过才推进 A2-B（点面可观测性、异常拒绝和独立地图观测契约），再接 HF B；C4-B-R 通过才推进 C4-C（完整 LIO runtime、独立位置参考与时钟资质），GNSS 与 profile B/C 仍按能力单独验收。若重试仍被前置工程问题阻断，先做独立低成本 preflight/compile，不重新做全量数据下载。

- 自动调度： [A2-A-R 50771119416](https://github.com/maizifei/slam-cloud-lab/actions/runs/50771119416) 的 [plan/真实 upstream patch preflight job](https://github.com/maizifei/slam-cloud-lab/actions/runs/50771119416/job/156673787830) 已成功，真实构建/回放 job 156673869162 已启动；[C4-B-R 50771119701](https://github.com/maizifei/slam-cloud-lab/actions/runs/50771119701) 正在安装依赖，等待实际 ZIP preflight/完整归一化；[P0 CI 50771119312](https://github.com/maizifei/slam-cloud-lab/actions/runs/50771119312) 已通过。固定工作提交 `1cfa6a773d4ed2ded816c37855e0bb254d9a5ca1`，无需人工触发；两条线独立并行。下一轮按真实产物判定，不把启动等同验收。

### 2026-12-21 · A2-A-R / C4-B-R 真实验收与下一阶段

- [A2-A-R 50771119416](https://github.com/maizifei/slam-cloud-lab/actions/runs/50771119416) 全部 Actions 步骤成功；[compact 17425059335](https://github.com/maizifei/slam-cloud-lab/actions/runs/50771119416/artifacts/17425059335) SHA256 a0079e82387722c94e5f0963cef43d863c50f23d8e34df079abb33f296949a08，[raw 17426256563](https://github.com/maizifei/slam-cloud-lab/actions/runs/50771119416/artifacts/17426256563) SHA256 a4493a3fb7dabd03d7c14357a63be9dcb6443695bacca0d1e3262532e5f0c683，两份真实 ZIP 均校验。compact [durable ledger](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17425059335/manifest.json) compact_saved。589 LiDAR/11989 IMU 完整有序回调，581 pose、59 atomic packet，pose identity pass，max gap .135794s、max step .20355m、state vs scan end max .005537s，首包未丢。nominal 0/59 accepted，全 low_overlap；drop 10 forced_missing+49 low_overlap、恢复0；拒绝全 SE3 未变化。diagnostic_complete=true、candidate_health_screen_pass=false。原始 nominal CSV overlap min/median/P95/max .1243/.2106/.3536/.3704（未达 .45），inlier RMSE .2671/.2938/.3070/.3099m，correction median .8836m/6.7504deg、fit_ms median192.97/P95 254.90。不存在独立精度结论，也非 LIO 发散。配置 seed roll/pitch=0，而首 packet LIO pitch约-19deg；冻结 upstream SuperLIOReLoc::kf_init 明确将 re_init_pose.R 与重力对齐去 yaw 的 rot 相乘，再用 NDT+ICP 多帧做初始化。因此原独立 matcher 把配置角直接作为完整 IMU map pose，存在语义差异；是否为 low overlap 主因待配对实验。保留原始 gate、map SHA、源锁及局部 LIO，不降低 overlap。
- **A2-B1 [固定请求](map/a2b1-request.json)**：单次原60s局部 LIO，上一轮 compact/raw SHA、callback prefix 和局部 pose 精确时间关联检验；读取历史原始输出仅 evaluator。有名义原始单帧 ICP、原始 drop、重力一致 seed 单帧 ICP、重力 seed 最近3 packet 通过 T_Icurrent_Ipast 运动补偿累积 ICP、累积 NDT（1m/25iters）→同 ICP、NDT arm 强制中断10 packet并清空累积历史。固定初值位置，不读 query truth，所有候选以同一当前单帧点云评价；保留 .45/.30m/2m/15deg gate 和 rejected transform 持续不变。计算近邻局部平面法向、尺度化 J=[n,(p-t)×n/10m]、H平均与六特征值，≥100平面且 min/max≥.001 初筛（非协方差/精度，不宣称已实现最终 point-to-plane 优化），输出 NDT 候选接受比例及 drop 后可观测接受，不自动晋升。真实编译后执行 C++ 重力/单平面退化夹具；源锁预检、map/参考隔离与原始 packet hash复核。若几何和健康筛查通过，再 A2-B2 误匹配/退化门控、frame/time/covariance、在线 matcher；A2-C 才接 HF B。仍无 HF/GNSS。
- [C4-B-R 50771119701](https://github.com/maizifei/slam-cloud-lab/actions/runs/50771119701)，[compact 17427316052](https://github.com/maizifei/slam-cloud-lab/actions/runs/50771119701/artifacts/17427316052) SHA256 5b586cb25b7de6bf8a0d670202e81ef58c22a95fb2e7da045ca871c3b50ef6cf，[raw 17425669821](https://github.com/maizifei/slam-cloud-lab/actions/runs/50771119701/artifacts/17425669821) SHA256 7ca1c177d6098ddd3e07805a4ade84831ebba08b68aa719e01fe60228d5a5733 均已校验，[durable ledger](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17427316052/manifest.json) compact_saved。完整归一化 3749/37490/75200/184225 条，4路源/读回 semantic SHA相同，reference隔离和本地 CAS冷发布/热恢复通过，key d461bb0908f9ecd4c78941395f1402f66b52834cd23304d5c0df041842b37e92。两臂准确600/6000回调，590 poses、58.896s，max_start/max_end路径50.548/50.240m，max step .162/.146m，max gap .118/.110s，耗时64.487/64.233s，589 numeric common position 平移对齐 RMS .114586m/P95 .162782m/max .204147m。不是 ATE、时钟原点或独立真值证明。通过 LIO 短窗，GNSS/benchmark未晋升。
- **C4-C [固定请求](data/fpv2/c4c-request.json)**：先核验实际 C4-B-R compact/raw 及600/6000 prefix、prior config SHA、4路 ordered semantic hashes，然后复用完全不修改的 C4-B-R normalizer 与 provider（无授权配置变化，无跨 Run 25GiB CAS；只重建一次 full view，不为每个 arm 下载）；再验证重建的 source、calibration、topic inventory、语义 hashes和历史短窗 prefix。两臂全长约375s原速，严格3749 lidar/37490 IMU、每帧 scan timestamp policy、pose≥95%、span≥365s、max gap≤1s、step≤2m、wall370–460s、norm<1000m，记录 full pair 与两臂历史60s对应差；私有位置参考在估计器退出后才由 evaluator读取（SHA锁），检查行数/四元数唯一性/数值路径，固定共同10Hz、前20s no-scale rigid位置拟合，留出位置残差及5s位移差，仅在假设参考单位为米且数值时钟关联、秩和覆盖满足时作条件诊断；不拟合时间偏移、不做独立 ATE/RPE、不默认赋予参考 frame/clock/独立性。C4-C后若仍缺乏参考元数据，保留 runtime-only 或专项查证，不接弱GNSS。
- 本地23 map、9 FPV2 transition、5旧语义共37测试通过；真实4个 ZIP 验证、A2-B1 prior pose/receipt/semantic lock、C4-C previous actual prefix/pose、full evaluator在真实600帧上准确确认 delivery/timing 通过但 full runtime gate false。既有 RTK data contract 346587d2767148ef991520b211aa0b89413064b9226d4ea6cce36656413a2543、parking 0fc02b6321014b06c1737cd80517fb7e62213193a134918037d72bffc59c4edd、transition d461bb0908f9ecd4c78941395f1402f66b52834cd23304d5c0df041842b37e92 均匹配；YAML/bash syntax、py_compile通过。PCL本地缺少，新增C++ matcher与完整回放实际验收待 Actions。

- 已自动启动 [A2-B1 50785734692](https://github.com/maizifei/slam-cloud-lab/actions/runs/50785734692)，[plan/冻结 source preflight](https://github.com/maizifei/slam-cloud-lab/actions/runs/50785734692/job/156723274440) 已通过，独立真实 matching job 已开始；[C4-C 50785734316](https://github.com/maizifei/slam-cloud-lab/actions/runs/50785734316) 已开始，[P0 CI 50785734727](https://github.com/maizifei/slam-cloud-lab/actions/runs/50785734727) 通过。固定工作提交 `a460b23f81a4ce71fd5df356233627885e1dcc05`。后续审查 C4-C 的 reference-audit.json 与 prior-input-lock.json 独立 compact 产物是否获 durable ledger allowlist 保存，未保存的合格紧凑摘要补录主计划/账本，不重传原始数据。两条任务线独立，未提前启动 HF。


### 2026-12-21 · A2-B1 / C4-C 实际结果及下一轮

- [A2-B1 50785734692](https://github.com/maizifei/slam-cloud-lab/actions/runs/50785734692) 成功执行，实际 [compact 17432238681](https://github.com/maizifei/slam-cloud-lab/actions/runs/50785734692/artifacts/17432238681) SHA256 c8b7b28e7931872f05b256777bd377561accb6c1ade9dab7b24e01c224de0eeb、[raw 17431987671](https://github.com/maizifei/slam-cloud-lab/actions/runs/50785734692/artifacts/17431987671) SHA256 e4871345c1aab791ac90f0de645e976f525a52f310c829c9616cac1e0b3a5161 校验通过，[审查快照](reviews/20261221-a2-b1.json) 持久化。589 lidar/11989 IMU 精确回调，581 paired LIO poses RMS 0，59 packets。nominal/gravity/accum/NDT accepted 0/2/1/1 of 59；median overlap .2106/.3436/.3423/.3501；fit median 168/169/295/424 ms。NDT 59/59 converged 但 geometry accepted 1/59；drop 强制10包，48 low_overlap、1 accepted。健康及 geometry gate false，不能进入 HF profile B；重力语义修正必要但不充分，累积/NDT 增益小，不降低原门槛。
- [A2-B1-D 请求](map/a2b1d-request.json)：同 60s/1×、同冻结地图/输入及先验配置，原始降采样及未降采样 scan-end IMU cloud 同步输出，匹配前写保护，各自单帧 gravity ICP 保持同一 .20m voxel/1m correspond/.45 overlap/.30m/2m/15deg 门槛。保留 nominal/drop transport 回归，复用 B1 真实 SHA/callback/pose receipt。两种点密度与两种候选位姿交叉计算固定 0.25/0.5/0.75/1.0/1.5m NN 支持曲线；同一 evaluator 单独计算历史 C 近邻时间(≤60ms)条件支持，仅作 map coverage/pose attribution，非真值，不反馈 matcher；记录匹配样本数与稠密点云哈希，未通过 A2-B2 门槛不启 HF。若历史位姿支持也低，优先检查地图来源/覆盖和观测定义；若历史支持明显更好，则转初值/匹配收敛域；若稠密支持和接受明显改善，再做可重复单独观察、退化与失配注入。禁止仅调整阈值。
- [C4-C 50785734316](https://github.com/maizifei/slam-cloud-lab/actions/runs/50785734316) 全量归一化完成，整体失败。[compact 17436490055](https://github.com/maizifei/slam-cloud-lab/actions/runs/50785734316/artifacts/17436490055) SHA256 94c814a97114ba1fdda7ebad70af2f951378a84d3ceb5e7224e5a227e0a5ddb4；[raw 17435796569](https://github.com/maizifei/slam-cloud-lab/actions/runs/50785734316/artifacts/17435796569) SHA256 94cc2c9cf46fb9b8af8b6e897a09891f4e6d832ff6ab7fcc58f035d91d92d589 均校验，[审查快照](reviews/20261221-c4-c.json)。max_end 全部 3749 lidar/37490 IMU、3739 poses，373.798s，gap .1134s，max step .262m，path359.314m，wall382.060s，runtime pass。max_start 3747/3749 lidar（仅末2条 ns 1686616367774283960、1686616367877320887 缺失，所有前缀严格一致；37490 IMU 全部），3738 poses/373.698s，gap .1277s，max step .294m，path362.984m，wall381.227s。两臂 timing_error_frames=0、正常退出、节点存活。未运行 reference gate；末尾 publisher teardown/未 ACK 是假设非已证根因。
- [C4-C-R 请求](data/fpv2/c4c-retry-request.json)：复用 C4-C 已通过 max_end 轨迹与 exact receipts，严格校验其 artifact SHA 和前缀、完整交付/配置/语义及失效事实；仅 max_start 原速重试，Jazzy rosbag2 --wait-for-all-acked 10000（先 --help 探测，有限 ACK wait），维持原 full gate，原 source & algorithm 不变。先验通过的 max_end 与成功 retry 在 evaluator 私有路径独立比较参考（固定20s rigid no-scale、后段 holdout，数值时钟/单位/独立性未确认）；即使 retry 门失败，已通过 max_end 的 reference diagnostic 仍尝试运行。无 GNSS/HF/catalog 晋升。不重复跑已通过 max_end，数据跨 runner 仍需归一化一次。
- 本地 23 map + 2 full unit tests、真实 B1/C4-C ZIP receipts、实际 pinned upstream 双 blob patch、真实 416818 点 binary PCD 与 voxel/support fixture、Python、YAML/shell 语法通过。ROS/PCL 编译、真实 dense packet 与 ACK 行为待 Actions。最新两轮 compact ledger manifest 尚未出现；本轮新增四个工作流名称的自动完成触发以及 narrow compact allowlist（参考诊断、prior/packet SHA receipts），在 main 持久化两份真实 qualification/ZIP 摘要防止历史缺失，保持原始数据与真值隔离。P1 两线并行，V2-08/09 保持待开始，未修改旧 baseline、数据合同或默认融合配置。

- 自动调度已确认：[A2-B1-D 50799315232](https://github.com/maizifei/slam-cloud-lab/actions/runs/50799315232) 的 [plan / upstream blob preflight](https://github.com/maizifei/slam-cloud-lab/actions/runs/50799315232/job/156769071565) 通过，实际 localization job 已启动；[C4-C-R 50799315428](https://github.com/maizifei/slam-cloud-lab/actions/runs/50799315428) 已启动；[P0 CI 50799315154](https://github.com/maizifei/slam-cloud-lab/actions/runs/50799315154) 已通过，[ledger reconcile 50799315155](https://github.com/maizifei/slam-cloud-lab/actions/runs/50799315155) 已启动。固定执行提交 `d0449f27b5a85247584656158be242c85989ea05`；无需人工触发。待真实回放结果与 compact ledger 门控。

- [ledger reconcile 50799315155](https://github.com/maizifei/slam-cloud-lab/actions/runs/50799315155) 已成功，实际确认 [B1 17432238681](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17432238681/manifest.json) compact_saved (26 files)、[C4-C 17436490055](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17436490055/manifest.json) compact_saved (23 files)。账本当时 312 runs / 320 artifacts / 270 compact_saved。原始 ZIP 仍按 Actions TTL；不将账本的紧凑保存等同于原始大产物永久保存。


### 2026-12-21 · A2-B1-D / C4-C-R 实证复盘与下一轮

- [A2-B1-D 50799315232](https://github.com/maizifei/slam-cloud-lab/actions/runs/50799315232) 两 job 全部成功。[compact 17438667785](https://github.com/maizifei/slam-cloud-lab/actions/runs/50799315232/artifacts/17438667785) SHA256 96f316e516a582ee243a3abfc55a15326538118fbbf550b9b40c423a4cd0fdf9，[raw 17439245759](https://github.com/maizifei/slam-cloud-lab/actions/runs/50799315232/artifacts/17439245759) SHA256 0f5d14d2aa5ffaddb417a700cfc082a067ff45d92ff8aed75e0f1154af84c1bf 实际下载验证，[审查快照](reviews/20261221-a2-b1-d.json)；[durable manifest](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17438667785/manifest.json) compact_saved 28 files。59 paired cloud packets、581 paired local pose RMS=0。DS/dense voxel points median1247/1880，geometry accept2/59(3.39%)/34/59(57.63%)、all overlaps median .343612/.474143、plane counts median362/756、fit_ms224.667/253.912；dense reject23 low_overlap+2 residual。历史 C 56 个同 timestamp 位姿在冻结独立 Seq1 map（map_manifest uses_query_data=false）上几何支持 median 0.25/0.5m: dense .99135/.99715、DS .98910/.99776；历史 C 非 truth、仅 evaluator 使用，不能以该支持率判独立精度。观测云需要独立密度配置，地图支持足够，剩余瓶颈重点调查初值/匹配收敛域，不再盲目降门槛或改 LIO/HF 权重。
- **[A2-B2-A 请求](map/a2b2a-request.json)**：复用 B1-D 全部 exact source/config/map、两种密度 same-scan 与旧 gravity ICP gate，前5包使用本地 odom 运动补偿、0.4m voxel、独立 0.2m target；从原同起点 prior 仅在 x/y ±2m、z ±1m、yaw ±15deg（coarse 1m/.5m/5deg，共875网格）搜索、至多3个相隔>=1m或>=10deg候选 basin 做细化（.25m/.25m/2.5deg，仍限制原范围），0.5m/0.25m支持及 clipped mean 评分，保持重力 roll/pitch。记录最佳、独立次佳与 margin；初筛 startup support>=.6 and margin>=.03，初始化前5包不计入 held-out 54包的 geometry gate，仍保持每包 .45 overlap/.30m RMSE/2m/15deg 和 plane_count>=100/ratio>=.001；候选留出geometry fraction>=.8且优于同捕获 dense baseline 才通过筛查。历史 C、B1-D旧pose和原始reference严格 evaluator-private。即使筛查通过也未完成误匹配、强退化、恢复、独立精度、协方差、在线契约或 HF 资格。搜索只是 offline 初始化候选，非在线全局重定位；评估时会报告耗时/候选歧义/held-out 结果。新增 <=128MiB、14天的 dense packet-only derived artifact（含清单及 compact SHA锁，不含真值/原始bag，ledger只登记元数据），便于未来离线重匹配不重复大型下载。当前 B1-D 未上传点云本体故本轮需要新捕获一次；源锁/回放精确不变。
- [C4-C-R 50799315428](https://github.com/maizifei/slam-cloud-lab/actions/runs/50799315428) workflow failure 仅因 reference step shell typo `python3 v2/data/fpv2/test -f ...`（应为 `test -f ...`），未执行参考 evaluator。实际归一化、全长重放和 evaluation 全部通过。[compact 17439329141](https://github.com/maizifei/slam-cloud-lab/actions/runs/50799315428/artifacts/17439329141) SHA256 3c7d5fa0a0f3a6d4c0343fc90f7a2f8117727418d1ebfbd5a82ec81ee2e7fe12，[raw 17440590464](https://github.com/maizifei/slam-cloud-lab/actions/runs/50799315428/artifacts/17440590464) SHA256 9992257259798df64475e7ea1758b57d3fd9edd5e2aab4d6df018ee9e024a25f 校验，[审查快照](reviews/20261221-c4-c-r.json)，[durable manifest](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17439329141/manifest.json) compact_saved 21 files。新增 bounded ACK wait 后 max_start 全3749 lidar/37490 IMU，3739 poses/373.798s；max gap .127742s/maxstep .294396m/path362.985m/wall380.248s，timing errors=0；保留 max_end 全长资格同前；两臂 translation aligned common numeric stamps 3738 samples RMS .174058/P95 .291883/max .404543m，非精度。运行资格明确通过，ACK wait 修复与尾帧丢失吻合，尚非严格因果证明。没有确认 scan header origin、独立真值、GNSS 或 HF。
- **[C4-D1 请求](data/fpv2/c4d1-request.json)**：工程 typo 在原 workflow 修正但不重触发。全新 15min CPU-only reference evaluator 既不下载11.46GB sensor archive，也不构建ROS/PCL、重放任何臂；四个真实 ZIP 校验，验证两臂原始回调清单、config/qos、ordered semantic SHA、locked input/参考 SHA、历史 max_end 轨迹 digest，再通过原 rclone provider 按 size/MD5/SHA 只取得 346543B 位置参考；源文件不会出现在产物中。以两臂共同数值时间 grid 10Hz、固定前20s rigid no-scale fit vs holdout，报告5s位移模长差，并显式 report预先固定40/60s敏感性（不是事后选择、若秩不足显示 unavailable），无时间偏移拟合、不假定真实单位坐标系、独立性或官方真值。仅条件位置诊断，不能据此正式确定 time origin。后续依据结果将 FPV2 区分 runtime-qualified / conditional accuracy / GNSS-qualified，确认参考元数据与时间/杆臂证据之前不登记可执行融合 benchmark。
- 本地 23 map + 4 reference tests、实际4个新ZIP SHA、B1-D历史 packet 与 cfg/semantic lock、C4-C-R/原 max_end 真 ZIP 数据和完整回调/两份3739点轨迹锁检查成功。用可控已知位姿合成云验证 coarse/fine search 正确选中 [1,-1,.5,10deg]；以复制的实际估计轨迹作为合成参考仅测试 evaluator 兼容，非真值。Python/YAML/shell 检查通过。A2-B2-A实证地图搜索和 C4-D1实际参考获取待 Actions；旧合同和默认融合配置不改，P2尚未开始。

- 自动调度已核实：[A2-B2-A 50811530033](https://github.com/maizifei/slam-cloud-lab/actions/runs/50811530033) 的 [plan/source preflight](https://github.com/maizifei/slam-cloud-lab/actions/runs/50811530033/job/156810653392) 全部步骤通过，重型 job 已排队；[C4-D1 50811530798](https://github.com/maizifei/slam-cloud-lab/actions/runs/50811530798) 已启动；[P0 CI 50811529990](https://github.com/maizifei/slam-cloud-lab/actions/runs/50811529990) contracts job 已通过；[ledger 50811530028](https://github.com/maizifei/slam-cloud-lab/actions/runs/50811530028) 已启动。固定工作提交 `19d58cc7b81362c67ff839ff23daf8e08a7e431e`，无需手工触发。真实 map seed/holdout、reference 诊断待验收。


### C4-D1 当轮已完成及 C5-A 数据层收口

- [C4-D1 50811530798](https://github.com/maizifei/slam-cloud-lab/actions/runs/50811530798) 全部成功；[compact 17442246814](https://github.com/maizifei/slam-cloud-lab/actions/runs/50811530798/artifacts/17442246814) SHA256 a4d11bddffc5e1f0eba5e0a87b9daef73ca809b6558b69602fb8b7f32cdb74fb actual ZIP verified，[durable manifest](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17442246814/manifest.json) compact_saved 5 files，[审查快照](reviews/20261221-c4-d1.json)。只取得锁定小 reference 346543B，未重放或构建。6245 reference rows、1种四元数、数值 path366.681、span395.390s；共同 grid3738 其中2954(79.03%)有效，20s fit200/holdout2754，max_start/max_end conditional held-out residual RMS .651993/.543551、P95 1.325835/1.135798m，5s displacement magnitude diff RMS .187643/.187058；预先40s sensitivity .683080/.647458, 60s .621375/.608975m，max_end略低但最短相对运动指标近同，20s fit rank ratio约.0146，参考的 clock/unit/frame/independence 未证，不以此选择正式时间原点或独立精度。C4 runtime+条件评价证据已收口；transition GNSS 与 independent accuracy 仍不合格，无 HF。
- **[C5-A request](data/fpv2/c5a-request.json)**：将停车和 transition 两条序列在候选数据层固化为 [candidate capability registry](data/fpv2/capability-registry-candidate.json)，独立于 provider、normalizer、算法；实际六个历史 compact ZIP 的SHA及真实资格/配置/语义锁/参考评价推导，与 Git 静态 registry 精确比较。通用 [capability_preview.py](data/capability_preview.py) 以 profile 必需 capabilities（LIO runtime、条件位置、独立精度、A/B/C）选择并返回显式缺失字段，未知 profile/重复 case/非 bool flag fail-closed；仅 preview，不可执行、不改旧 catalog、不允许 runtime qualification 推导独立 accuracy。真实六 ZIP 本地验收：两 sequence LIO runtime / conditional diagnostic eligible=2/2；独立 accuracy 与 A/B/C 分别0，明确未具GNSS、map、时钟、独立reference/fusion资格。4个通用单元测试成功；实际 CI 重新校验。C5-A 通过后 V2-06-C 以候选 runtime+条件评价资料收口；GNSS雷达时间、杆臂和独立参考待有足够证据再单独加入，不重复消耗大型数据计算。V2-07仍执行A2-B2-A；V2-08/09依合格配置推进。

- [C5-A 50812432642](https://github.com/maizifei/slam-cloud-lab/actions/runs/50812432642) 已实际完成，4项 capability preview fail-closed 单测、六个 ZIP SHA锁及静态 registry 精确比对全部通过。[compact 17443245365](https://github.com/maizifei/slam-cloud-lab/actions/runs/50812432642/artifacts/17443245365) SHA256 7c39b8815b9559d6cf551dc8ade7b10d2fc1c8c3858eafb338e7baee8e9ce637，[durable manifest](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17443245365/manifest.json) compact_saved 4 files，实际 [qualification](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17443245365/files/qualification.json) 2 runtime / 2 conditional / 0 independent accuracy / 0 fusion，promotion=false。固定执行提交 `e84e2ad6a8d28ab33b0da0853cee30fd598a4b6d`，[P0 CI 50812432628](https://github.com/maizifei/slam-cloud-lab/actions/runs/50812432628) contracts job 通过。V2-06-C 阶段性收口，暂不消耗大型数据重复验证，保留时钟、独立真值、GNSS及地图资格为明确未决子任务，V2-09之后依合格场景接入。A2-B2-A 正在实际归一化，本轮尚未验收。 账本快照：执行次数：327；产物数：327；已提取紧凑证据：276。


### 2026-12-21 A2-B2-A 验收及 A2-B2-B 推进

- [A2-B2-A 50811530033](https://github.com/maizifei/slam-cloud-lab/actions/runs/50811530033) 两个 job 成功；[compact 17443938149](https://github.com/maizifei/slam-cloud-lab/actions/runs/50811530033/artifacts/17443938149) SHA256 `74d8d7ff1698d5ed448c1a4fc072d032788a802a99500f34f700b871c5d31f40`，[ledger](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17443938149/manifest.json) compact_saved 30 files；raw 17443499748、dense packets 17444845049（1.64MB）三个 ZIP 均实际下载并校验 SHA256。完整条件和资格保存在 [review](reviews/20261221-a2-b2-a.json)。raw、dense 仍按 Actions 14d 策略，不向 Git 写入扫描或历史轨迹。
- 相同 59/59 稠密 scan SHA、581 个局部 pose RMS=0m；前5包之外54包，原 gravity 35/54=64.81%，有限初值搜索 52/54=96.30%，中位 overlap .49036→.561706，fit median 312.143→245.565ms。然而启动支持 .3754175<.60、独立次佳 margin .001336<.03，组合 screen=false，未晋升。后段历史 C 高支持不能解释早段错误；历史 C 仅 evaluator，非独立真值。
- 本地使用已锁定 map/五个独立 startup packet，保持位置范围、重力及评分，完整 360° coarse 15°、3 basin ±7.5° refine 2.5°，4362 candidates；最佳 offset [0,0,0,47.5°]，0.5m=1.0/0.25m=.990648，独立次佳 .811289，margin .188711，初筛通过（本地 ~32–35s，非实时指标）。取固定 T_map_odom 不再匹配更新，54 heldout 中位支持 .999369/.972903 (0.5/0.25m)；历史 C early heldout (25 packets) 0.5m 中位 .434486、late 29 packets 1.0，对应历史 T_map_odom yaw 中位 13.26°/47.90°。证据指向初始航向错误而非位置偏移，不能推广到任意场景或证明独立精度。真实五包输入再执行得相同 seed hash 与分数。未根据历史姿态设置搜索范围或修改阈值。
- **[A2-B2-B 请求](map/a2b2b-request.json)**：复用三 ZIP、原始 B/C frozen map checkpoint、原始 prior 与 bounded seed、精确同一 59 包时间/位姿和 SHA，零 ROS、零 GNSS、零 HF、零大型数据回放。搜索用户仅可见 startup 5包、地图、原始 prior；独立 matcher 用户可见全部包和三 seeds，无权读历史 C 或旧 CSV；evaluator-only 参考。固定 C++ matcher 源 SHA `9cbaca65a3442be23b1410155ba8718716ad68b045afc93c1c8228d4d8eba17c`，同构建运行 prior、bounded、full_yaw 三臂；保持旧 .45/.30m/2m/15deg、plane_count>=100/ratio>=.001 gate、rejection unchanged、startup .60/.03、heldout >=.8且优于 original prior、不得劣于 bounded arm。额外 evaluator 固定 transform 及分段历史 support，不参加决策。raw CSV 与 90d compact、自动 ledger。2 项新 wrap/全航向合成测试通过；真实 artifact prepare 和全航向搜索已验证，真实 PCL 构建/三臂仍待 CI。
- 下一阶段条件：B2-B 通过才推进 A2-B2-C 错初值、地图错配/遮挡退化、丢包后恢复和独立观测质量/时间/坐标语义；再推进 A2-C 在线 map pose adapter + HF B（禁用 GNSS），最后 V2-08 A/B/C、V2-09 能力驱动 benchmark。若 B2-B 不通过，在同包内核查 ICP 更新和可观测性，不重新下载/回放，更不降低门槛。V2-06-C 已阶段性关闭（FPV2 candidate runtime 与 conditional-only，非 fusion qualification）。

- A2-B2-B 自动触发原运行 50825104573；预检 ACL 发现严格 holdout 读权限也限制普通 runner evaluator，改为仅独立 evaluator 提权（搜索和 matcher 不提权），保持历史/holdout隔离不变。第二次 push 自动取代原运行，避免已知的评估读取失败；P0 CI 已通过。待新运行真实验收。

- 自动调度已核实：[修订后的 A2-B2-B 50825316570](https://github.com/maizifei/slam-cloud-lab/actions/runs/50825316570) in_progress，固定试验提交 `591404d9a8883e428eedeb967eb8439c4bad2044`；被替代运行 50825104573 cancelled；[P0 CI 50825316563](https://github.com/maizifei/slam-cloud-lab/actions/runs/50825316563) success。后续核查真实三臂 qualification 与 ledger，无需手动触发。


### 2026-12-21 A2-B2-B 执行复盘及 A2-B2-B-R

- [运行 50825316570](https://github.com/maizifei/slam-cloud-lab/actions/runs/50825316570) failure；[真实日志](https://github.com/maizifei/slam-cloud-lab/actions/runs/50825316570/job/156858410335) 显示安装 PCL 1.14.0、numpy 1.26.4/scipy 1.11.4，2项 yaw tests、原3历史ZIP/5与59 scan SHA锁、冻结 map/pose、固定 C++ 源及真实二进制编译、自测 gravity/planar degeneracy 全部成功。隔离步骤中，先 chown root:map-bench/chmod 0550，再由普通 runner 展开 restricted packets/*，glob 失败而 sudo 收到字面路径；日志 `chmod: cannot access '/tmp/v2-offline-yaw/input/packets/*': No such file or directory`。未执行真实 startup search 和 paired tracking，非算法失败，不生成 qualification，不改变 B2-B scientific request，不晋升。
- [compact 17448052708](https://github.com/maizifei/slam-cloud-lab/actions/runs/50825316570/artifacts/17448052708) SHA256 `04c143787e7e3278c143e29048ecad1e5fd0a6e53b00db87d3ee323df84a9a2d`、raw 17447294156 SHA256 `6a82b3cd6f066ae6b37467a9c98bf5a7f83459b99c6f89e6640e527bf1f98aed` 实际下载，ZIP 7 members payload 完全一致；[ledger compact_saved](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17448052708/manifest.json)，[失败复盘](reviews/20261221-a2-b2-b.json) 持久化，锁定 `prior-input-lock.json` SHA 9082c633c18ed16fee700c8c004822fcc23751f5a54a672d46ccc0404adde7d2（与上轮本地真实输入锁完全一致）。
- **A2-B2-B-R**：执行重试标签（qualification experiment_id 仍为 V2-P1-07-A2-B2-B），相同请求、搜索算法、C++ matcher、5+54 split、三臂和阈值。新增 [yaw_permissions.sh](map/yaw_permissions.sh) 把遍历与 chmod/chown 放在 root helper 内，显式验证 5/59 clouds/raw manifest、两个非特权账户读写/历史隔离；固定文件名收集失败前已生成 CSV/搜索 JSON，不再依赖调用方对受限目录 glob；seed 在独立目录完成后 root seal，再启动 map-bench。真实 GitHub runner 安装 PCL 前先执行 [权限 fixture](map/test_yaw_permissions.sh)，用真实独立 Unix users 复现 restricted glob 并测试 prepare/seal/collect，任一步失败立即停止（显式 bash pipefail）。本地已复现普通 caller glob 不展开和 root namespace find 可工作，两个 shell 脚本及所有 workflow run blocks bash -n/YAML 验证通过；本地无 sudo/多 UID 映射，完整真实 DAC fixture 由 CI 预检承担，不宣称本地通过。上轮输入锁 SHA 复核、执行 receipt、ACL selftest 纳入 90d compact/ledger；若通过，才进入 B2-B 三臂与原门槛判定。不重复重型 ROS/数据下载。在 B2-B-R 判定前 A2-B2-C 与 HF B 未解锁。

- 自动调度实际核实：[A2-B2-B-R 50830879195](https://github.com/maizifei/slam-cloud-lab/actions/runs/50830879195) in_progress；[真实 GitHub DAC fixture preflight](https://github.com/maizifei/slam-cloud-lab/actions/runs/50830879195/job/156877474956) success，已进入依赖/真三臂；固定执行提交 `837d907440815fc47506a3997007ea4736111c65`，[P0 CI 50830879086](https://github.com/maizifei/slam-cloud-lab/actions/runs/50830879086) 与 [ledger 50830879099](https://github.com/maizifei/slam-cloud-lab/actions/runs/50830879099) success。无需手动触发。配对结果及组合 gate 尚待真实验收。


### 2026-12-22 A2-B2-B-R 验收与 A2-B2-C1 观测可靠性验证

- [A2-B2-B-R 50830879195](https://github.com/maizifei/slam-cloud-lab/actions/runs/50830879195) success；真实 DAC fixture、PCL 构建、自测、隔离、三臂、evaluator 全部通过。 [compact 17449014357](https://github.com/maizifei/slam-cloud-lab/actions/runs/50830879195/artifacts/17449014357) SHA256 4bc16144fea597ece7f9c22d63bdb2890aa939c06b08929dc1129b62e9403e56；raw 17451765082 SHA256 69f59e3bbddf5b1e289f4dd509d4aea7517a0324f28f39422df3044641f0dc36；两ZIP实际下载校验，12个compact成员与raw完全一致；[ledger](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17449014357/manifest.json) compact_saved，[review](reviews/20261222-a2-b2-b-r.json) 保留全部指标及原始CSV派生 map_odom变化，输入锁 SHA仍为9082c633c18ed16fee700c8c004822fcc23751f5a54a672d46ccc0404adde7d2。
- 真实全航向搜索启动通过：最佳 offset [0,0,0,47.5°]、0.5m支持1.0/0.25m支持.990648、margin .188711、4362 candidates、33.699s；prior / bounded / full_yaw 全包接受35/55/59 of 59，留出35/52/54 of 54，overlap中位 .490361/.561706/.999617，接受RMSE中位 .230045/.204950/.105621m，留出fit中位270.780/211.886/150.931ms；raw CSV map_odom 单步最大 .98556/1.44752/.07560m、6.129/6.949/.2334°，端到端变化 9.9666/1.9214/.04048m，15.780/35.722/.16267°。B2-B screen=true，验证了当前同场景初始航向问题与高质量连续跟踪；同图对比非独立定位真值，非实时指标，B/HF不晋升。
- **[A2-B2-C1 请求](map/a2b2c1-request.json)**：基于本轮真实 seed hash 8954d210c14e6e8b841c102b650a3013e68253adc4e2bb07d3552510b0c2cd2c，复用冻结 map、59 packets、同 timestamp/pose 和 B2-B clean CSV（仅 evaluator）。旧 B2-B 的 plane_count>=100、ratio>=.001 是事后健康筛查，本轮 [实验专用 matcher](map/map_match_c1.cpp) 首次在接受状态更新前严格执行几何门限；其余 ICP 参数、SE3 guess、.45/.30m/2m/15 deg 门限完全不变。不修改旧的 matcher 源或默认融合代码；拒绝时保存旧 T_map_odom，只生成 T_map_odom*T_odom_imu 的传播状态，显式 observation_valid=false；丢失包完全不读取、不匹配，候选与可用观测区分。原始精确整数时间戳与局部 LIO pose 不变。
- 同一 C1 binary 运行 clean + 6 faults：drop 15..24 真正移除10包；sparse 16..20每帧80点；planar 16..20 固定RANSAC参数(.06m/192次/固定rng) 真实单平面子集，预检559–710点、点协方差min/max 4.3e-5~8.8e-5（非匹配Hessian ratio）；stale_near 14..18 / stale_far 25..29 都替换为真实首包扫描、保留当前局部位姿/时间戳，刻意错配；gross mismatch 20..24 右移[100,100,0]m，显式无覆盖。故障标签仅 evaluator，matcher按正常观测工作（缺失标记除外）。各变体冻结哈希，root role helper保证旧clean CSV/历史不被matcher读，PCL前重复真实DAC fixture；不再次下载大型数据或重新回放LIO，不跑HF/GNSS。验收：clean 59/59且与旧clean max delta<=1mm/.01°；真实几何拒绝必须被sparse触发；所有注入帧0 false accept、拒绝transform不变、恢复<=3个正常包、非故障接受>=95%、恢复后相对clean最大偏差<=.2m/2°。这些为诊断门限，不是GT精度。若 stale/planar 仍接受或无法恢复，先查门控/时序/观测原子性，不把诊断当通过。
- 本地两轮原始 ZIP、实际 59/5包、prior-input-lock、seed及全包CSV一致性复核，派生7组所有输入验证，无GNSS/HF。5项 evaluator契约测试（clean/geometry gate/拒绝不更新/missing/plane mask）通过，真实 prior CSV candidate-state组合检查通过，YAML和全部shell语法通过。本地无PCL，真实 matcher编译/七臂待CI。新增资格、故障输入锁、prior-b2b及派生 CSV 自动ledger/90d compact+14d raw，不提交scan数据。
- C1通过后推进 A2-B2-C2：错误位置/航向先验、搜索拒绝与歧义、真正在线观测 frame/time/质量/covariance 契约；若C1失败按故障类型收敛修复。随后 A2-C 将独立 map observation 接入 HF（禁用GNSS），V2-08/09统一A/B/C及能力驱动 benchmark。单序列健康验证不能替代跨场景与独立reference评估。

- 自动调度已核实：[A2-B2-C1 50929793189](https://github.com/maizifei/slam-cloud-lab/actions/runs/50929793189) in_progress，[真实DAC preflight](https://github.com/maizifei/slam-cloud-lab/actions/runs/50929793189/job/157218955159) success；执行提交 `7cb671a7344f47b1cf60b5f476b67fb350756529`，[P0 CI 50929793218](https://github.com/maizifei/slam-cloud-lab/actions/runs/50929793218) 与 [ledger 50929793199](https://github.com/maizifei/slam-cloud-lab/actions/runs/50929793199) success。真实七臂 matcher 及 fault/geometry gates 待验收，无需手动运行。


### 2026-12-22 A2-B2-C1 观测可靠性验收及 A2-B2-C2 推进

- [C1 50929793189](https://github.com/maizifei/slam-cloud-lab/actions/runs/50929793189) 全步骤 success，[compact 17494270116](https://github.com/maizifei/slam-cloud-lab/actions/runs/50929793189/artifacts/17494270116) SHA256 adecd6d5035ca0f2babd20b8545258929bdeae9aaeba89b80620a835d8476440、raw 17492602825 SHA256 a22b3cab20f162e17ef2a83c61a88d2af9f3585671450a9f191fb7e52872b575 实际下载校验，13个紧凑文件与raw内容完全一致，[ledger compact_saved](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17494270116/manifest.json)，[验收 review](reviews/20261222-a2-b2-c1.json) 持久化完整资格、原CSV派生指标、C2本地预检。
- 7/7 arms通过、35注入异常/零误接受，所有非故障帧100%接受，所有故障臂第1个正常包恢复；clean与B2-B轨迹最大差7.64e-15m/4.54e-14°。回归后相对clean最大偏差 drop .002860m/ .03269°、sparse与planar .003620m/.02940°、stale_near .006400m/.05070°、stale_far .002382m/.02941°、gross .004093m/.03820°。稀疏帧 overlap .9625–1.0 但仅60–67平面，单平面帧 overlap=1.0 且559–709平面、ratio 6.39e-5–2.923e-4，旧匹配门控原可接受10/10，新实际几何门控全部拒绝，未发生T_map_odom错误更新。stale_near/far overlap .321–.400/.312–.428，low_overlap拒绝，gross不收敛。非独立GT，1Hz derived packets，不声称真实机器人连续秒级恢复能力或跨场景精度。
- **[A2-B2-C2 请求](map/a2b2c2-request.json)**：复用 exact C1/B2B证据、同图/5 startup/54 holdout、原全航向搜索与门槛；不改 matcher/搜索算法。五真实先验（nominal字节重用、+137° yaw、+1/-1/.5m & +90° yaw、+8m X & -90° yaw超局部范围、+150/+150m无覆盖）；独立 synthetic 双相同支持 hypothesis fixture。启动用户看不到holdout、C1 raw、历史C或B2B baseline；[startup_guard.py](map/startup_guard.py) 校验实际 seed/manifest/map/hash、精确stamps、候选变换与评分/区分度、原.6/.03门限，失败不输出 approved-seed.txt，禁止下游把诊断 proposal 直接当可信seed。可接受三组与B2B seed delta<=.5m/2.5°且固定变换heldout median support>=.9；两负例和双解必须拒绝。独立 evaluator使用旧估计位姿作为对比，非GT，不读真值。
- 本地真实预检：nominal复用B2B真实结果100%、margin .188711；+137° 99.53%、margin .121910、相对seed .354m/.5°、54 heldout median .994281；组合 100%、margin .188711、相对seed 0m/~0°、heldout .999369；+8m最优 .437542/margin .016366拒绝；无覆盖0/margin0拒绝；双解fixture最佳与次佳均1.0、margin0拒绝。负例无批准文件。无覆盖搜索本地166.86s，日后需要有限距离查询/覆盖快速拒绝及搜索加速，本轮不改数值搜索，不能宣称在线实时能力。
- [map_observation_contract.py](map/map_observation_contract.py)：仅离线 schema map-observation-v0.1-offline，冻结地图产品 prior_map frame→imu child，精确state_stamp_ns decimal string (避免JSON/JS double丢int64)，source_cloud SHA，accepted真实匹配candidate（非传播state、高频TF、非GNSS/ENU）、拒绝只输出状态不携带pose。raw质量记录含overlap、RMSE、几何plane/count/normalized scale10m eigenvalues，不把Hessian spectrum直接当协方差。明确 covariance_6x6=null/status=unqualified，fusion_eligible=false。实际413记录、378有效、35仅拒绝状态、0 HF eligible，精确整数时间往返及frame、候选与局部pose不变性均通过；4项 guard/ambiguity/frame-time/covariance fail-closed 单元测试、YAML/bash、真实C1和B2B锁及本地5 case综合evaluator通过。CI正式隔离复验，Python-only，不重新计算LIO/PCL/HF或大型下载。
- C2通过后仍须完成**A2-C0**：地图观测时间/ROS topic atomic pose bridge、初值状态机、协方差或保守配置噪声的明确策略与验证（不以同图重叠率替代协方差标定），隔离GNSS，HF B短窗一臂对照；然后 A2-C 全window/C跨场景验证、V2-08 A/B/C、V2-09数据集能力矩阵。C2仅拒绝/审批与offline observation contract，不宣称在线或独立精度。若C2失败，按具体验收项修复。

- 自动调度已核实：[A2-B2-C2 50939101233](https://github.com/maizifei/slam-cloud-lab/actions/runs/50939101233) in_progress，试验提交 `8e5906eb570fe81937e1c2796e4f959c00cb3cad`；[P0 CI 50939101255](https://github.com/maizifei/slam-cloud-lab/actions/runs/50939101255) success，[ledger 50939101178](https://github.com/maizifei/slam-cloud-lab/actions/runs/50939101178) 已启动。C2实际CI资格待验收，无需手动触发。


### 2026-12-22 A2-B2-C2 正式验收及 A2-C0-A 推进

- [C2 50939101233](https://github.com/maizifei/slam-cloud-lab/actions/runs/50939101233) 全步骤 success；compact 17497672699 SHA256 6723fed209f3738655403b2bcb6b402ccd404fbf43adde54bb2da830cbfcf4cb、raw 17497428379 SHA256 8193c0114899f1a056d4c9f19bffe15f3815eb0e1e9e58b9d77014b9d43c69f9 均实际下载校验，11 compact 文件与 raw 完全一致，[ledger compact_saved](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17497672699/manifest.json)，[完整复盘](reviews/20261222-a2-b2-c2.json)。正式 nominal/+137°/combined 三接受，outside/no coverage/双解三拒绝；support 1/.995324/1/.437542/0，margin .188711/.121910/.188711/.016366/0；三批准 seed 留出支持中位 .999369/.994281/.999369。真实搜索 wall 27.45/27.78/27.91/25.45/194.43s，不能宣称实时初始化，后续需优化无覆盖快速拒绝和搜索。413离线观测、378有效、35拒绝纯状态、0 HF eligible；非独立GT，未晋升。
- 审查当前 main adapter 源（blob b69f0aac5e27b2d3046cd484ded1e4be543663b8）：LIO unary 使用 lio_world/hf_world；identity heading/position 初始化；GNSS callback 负责运动定航，global export 依赖 locked_ 并标注 enu。直接复用 GNSS lock 或将输出改名为 prior_map 不符合 B 的独立语义。故 A2-C0 拆分成两个门控子任务：[C0-A 请求](map/a2c0a-request.json) 与 [C0-B HF 联调方案](map/C0-HF-PLAN.md)。不更改旧算法基线、GNSS、数据集合同。
- **C0-A**：精确复用 C2 两 ZIP 与 A2-B2-A 原始小 ZIP，重新核对 map/seed/record/packet/local SHA；实际581个局部pose、59个精确同状态 scan stamp、413记录。本地纯 Python 综合验收期望 35 启动包 withheld（每臂5）、35异常 status only、343诊断 pose、0 HF eligible。模拟 ROS sensor clock +50ms 后才投递 pose，批准事件在第5包输入之后；仅模拟批准可用的下界，并不假设在线初值搜索只需50ms。不重放原始大包、不跑PCL/LIO/IMU/HF/GNSS，不把轨迹提交Git。明确 ROS topic 为实验命名空间，可靠 QoS、同时间 local odom/clock、同消息 pose+frame+covariance、拒绝仅 status。使用固定保守 smoke noise 0.5m/10deg 每轴（ROS variance .25m²/.0304617rad²，非标定、非 Hessian），默认桥禁用、显式诊断才能输出，仍不允许真实 HF 因子。年龄上限250ms仅诊断策略。7项纯门控测试、真实三 ZIP 本地输入 gate、Python/YAML/bash 已通过。本地没有ROS Jazzy，实际 DDS、ROS时间及接收端逐条对比交由 Actions，未提前宣称通过。
- **C0-B** 待 C0-A CI：pin HF API/构建，独立 B adapter，不订阅GNSS，不发布ENU，明确初始化 map gauge、gravity、map-odom关系、ROS covariance/HF tangent顺序、factor association；相同 LIO+IMU 输入下短窗 paired map-off/map-on；记实际 submitted/buffered/matched、优化轨迹与不连续性；使用明确试验噪声而非事后优化。实际在线 startup latency/跨场景独立GT仍待后续。A2-C 全窗 / V2-08 三配置 / V2-09 benchmark 顺序不变。所有候选保持 promotion=false。

- 自动调度已核实：[C0-A 50941717831](https://github.com/maizifei/slam-cloud-lab/actions/runs/50941717831) in_progress，container 已初始化；固定执行提交 9161a72c8d07f68e28268b649d3cec301a1b66b1，[P0 CI 50941717785](https://github.com/maizifei/slam-cloud-lab/actions/runs/50941717785) 与 [ledger 50941717851](https://github.com/maizifei/slam-cloud-lab/actions/runs/50941717851) success。无需人工触发，真实 ROS bridge qualification 待正式验收。


### 2026-12-22 A2-C0-A 失败归因及 A-R 运行重试

- [A2-C0-A 50941717831](https://github.com/maizifei/slam-cloud-lab/actions/runs/50941717831) failure；[实际 job 157259177459](https://github.com/maizifei/slam-cloud-lab/actions/runs/50941717831/job/157259177459) 显示容器初始化、apt依赖、checkout成功； checkout 在临时 HOME 中声明 safe.directory，后续容器普通 shell 中 git rev-parse HEAD 报 fatal: detected dubious ownership，exit 128；纯门控、真实输入准备及 ROS DDS 都未执行。compact 17497872037 SHA256 a71b9dd7b23fc3e03e39a6a3494ebda6791a730b407708091fdd764197cc1d03 实际下载校验，只有 400B cpu-environment.txt（Ubuntu 24.04.5）；[ledger compact_saved](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17497872037/manifest.json)。这不是科学门控失败，无 qualification，不解锁 C0-B。
- **C0-A-R**：仅修改 workflow，Git 使用单次调用的精确 safe.directory=$GITHUB_WORKSPACE，实际 checkout SHA 与 GITHUB_SHA 相等才继续，保留 UID/owner 诊断，不使用通配信任或全局关闭权限检查；新增该 workflow 自身 push 路径以自动重试，不变更 original request 或 scientific IDs、观测桥源码/噪声/输入/期望/验收标准。7项本地单测与三份历史ZIP综合预检重新通过（413/35 withheld/35 matcher rejected/343 diagnostic/0 HF）；YAML及 shell 语法通过。真实 ROS2 验收等待 Actions，未晋升。

- [第一次重试 A-R 50946469449](https://github.com/maizifei/slam-cloud-lab/actions/runs/50946469449) failure，Git scoped SHA 通过（容器 uid0、workspace owner1001），7项单测、真实 3 ZIP 完整校验与 413/35/35/343 本地 gate 全通过，P0 CI 50946469384 通过。实测 rclpy 7.1.13 Jazzy；实际 ROS 入口在 import qos_profile_clock 报 ImportError，未创建节点/未执行DDS。compact 17498934864 SHA256 8514f55b3f532d9a4d69a2ee356e8ceda9bd56c5982cac1b5cb7967365c5b08c 下载校验4文件，[ledger compact_saved](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17498934864/manifest.json)。无 qualification，非候选算法失败。
- **A-R2**：按照同版本 ROS2 rclpy TimeSource 源码（ros2/rclpy 7.1.13，time_source.py blob e72e206b64ce33a19a5401224901b9411e47819e）显式 QoSProfile(depth=1, reliability=BEST_EFFORT) 创建 /clock publisher，匹配 TimeSource subscriber；其它 local/state/record/pose/status/approval 通道仍为原可靠QoS。增加逐臂进度日志便于排查。不改 bridge gate/请求/先验、年龄、协方差、预期状态/数据来源。Python、workflow YAML/shell 语法通过，本地无 ROS，待真实运行。C0-B 未解锁。


### 2026-12-22 A2-C0-A-R2 验收与 A2-C0-B1 推进

- [C0-A-R2 50946797094](https://github.com/maizifei/slam-cloud-lab/actions/runs/50946797094) success，真实 Jazzy 7/7 gate tests、3历史ZIP锁、7臂DDS通过，413记录/35 startup withheld/35 matcher rejected/343诊断位姿全部接收，精确状态stamp、frame、ROS covariance roundtrip通过；0 HF factors、GNSS=false、promotion=false。P0 CI 50946797123 success。[compact 17499917949](https://github.com/maizifei/slam-cloud-lab/actions/runs/50946797094/artifacts/17499917949) SHA256 191295fa0c48858caffeb7ca75f0dacbcffc8adf8be2f9982df9ffbbb86e47d8，[ledger compact_saved](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17499917949/manifest.json)，[review](reviews/20261222-a2-c0-a-r2.json)。真实job日志/ledger qualification/ZIP digest receipt交叉核对，未在本轮单独下载ZIP。50ms模拟审批延迟并非在线搜索时延。

- **[C0-B1 请求](map/a2c0b1-request.json)**：C0-B 分为 native graph preflight 与真实短窗 paired replay。首次实装固定地图world语义，采用 HF pinned 6e2b3a8 + GTSAM 71a25ca；HF 源确认 initHeadingAndPosition 通过 gravity-aligned rotation+position 初始化，fixedFrame==worldFrame 不创建 reference alignment key；LIO仍在 lio_world 并调用 initWorldFrameToFixedFrameTransform，不复用GNSS锁，不发ENU。ROS covariance xyz/rxyz variance 转换为 HF/GTSAM rot/trans sigma（仅同方差对角块本测试旋转不改变）；不宣称协方差标定。隔离 C0-B 实验补丁复用旧严格绝对关联路径（MapAbsolute +25ms门限、拒绝future/stale），并记录固定地图因子是否只作用于X(k)、buffer结果和真实优化更新。原有GNSS/LIO生产代码及冻结评测不修改。

- Native job: 复用完全匹配 ABI/recipe 的历史 native cache，否则独立编译 pinned GTSAM；编译隔离 HF core，运行 upstream 4 tests 和 synthetic map-off/map-on 同源IMU+LIO，两个 arm 共用非零 yaw/translation map seed，不计初始化为地图因子；map-on 5 post-init map观测，另2 future/stale 尝试要求拒绝。要求真实 single-state fixed-map factors、实际 buffer 5/0、两拒绝、优化更新及有限状态、无GNSS。合成条件 smoke，非机器人定位精度。实际 C++ build/run 尚待CI。

- 并行 IMU tape job: C0-A 原 compact SHA/formal qualification锁、C2及LIO三个 ZIP复验；使用原Construction02 SQLite DB3固定revision、大小和SHA256。仅下载一次原始10.66GB（历史 runner-local CAS不具跨runner保证），不再次完整bag转换/LIO/地图匹配，不读GNSS或reference数据；只查询原始IMU stream，逐字段重建 frozen normalizer IMU 语义 hash，匹配119819条及完整历史 ordered SHA，检查静态SI单位、精确ns/顺序、末端覆盖；提取原始头/记录stamp与6轴数值覆盖581 LIO状态及末尾250ms，生成小短窗 sensor-only tape和SHA receipt，CSV作为有期限raw artifact，紧凑receipt进ledger。若语义不相等则停止、无替代IMU或改阈值。两个job独立并行，任一失败不解锁真实paired replay。

- C0-B2 待两job验收：使用 frozen IMU/LIO tape、模拟 approval 与 C2 actual candidate records，同 graph 设置下严格 map-off/map-on 短窗对照，明确批准时刻、初始化移动/重力约束、同一受控噪声、状态与实际因子；无GNSS、无独立精度结论、不晋升。随后 A2-C、V2-08 至 V2-09 既定顺序不变。

- 本地预检：实际 pinned HF 3个精确源文件上串行应用 frozen instrument、严格关联、C0-B补丁成功；Python编译、workflow YAML及所有shell run blocks bash -n通过。本地无ROS/GTSAM库，实际 native build、原始IMU抽取均由CI执行验证。
  合成 receipt evaluator 正/反例（固定地图因子错误地带额外key）本地通过；该测试仅验证审计逻辑，非真实图结果。

- 自动调度已验证：[C0-B1 50950550551](https://github.com/maizifei/slam-cloud-lab/actions/runs/50950550551) in_progress，两并行 jobs [native graph 157288578384](https://github.com/maizifei/slam-cloud-lab/actions/runs/50950550551/job/157288578384) 与 [IMU tape 157288578996](https://github.com/maizifei/slam-cloud-lab/actions/runs/50950550551/job/157288578996) 均已初始化容器并开始安装依赖。固定执行提交 `0e85315467b3765e61455e72e31b117d7a163897`；[P0 CI 50950550541](https://github.com/maizifei/slam-cloud-lab/actions/runs/50950550541) success，[ledger 50950550533](https://github.com/maizifei/slam-cloud-lab/actions/runs/50950550533) 已启动。无需手动触发；实际 native graph 与原始IMU tape资格待验收。


### C0-B1 验收与 C0-B2 实际传感器短窗 replay（2026-12-22）

- [C0-B1 run 50950550551](https://github.com/maizifei/slam-cloud-lab/actions/runs/50950550551) 两项任务均 success：上游4/4测试，实际固定地图X(k)因子5/0、两条非因果关联拒绝、19/20 native updates。合成轨迹末端差 0.016566 m 非精度结论。原始IMU完整119819条语义匹配，短窗12017条、约60.08s。实际ZIP SHA及原始receipt见 [C0-B2 review](map/C0-B2-REVIEW.md) 与 [input review](map/c0b2-input-review.json)。
- 自动进入 [C0-B2 request](map/a2c0b2-request.json)：原始IMU、冻结LIO与C2地图候选，四arm分别 map_off、clean、drop、clean_loose (0/54/44/54 map factor expected); 540 post-approval LIO states。使用同一冻结原生HF、GTSAM，原生严格25ms关联；50ms模拟交付；启动seed从第一帧匹配位姿推导T_map_odom，应用到第五帧批准对应状态；相同seed、1x paced sensor time、不读GNSS/reference、不修改正式适配器。
- 本地五ZIP预检成功：启动静态与重力一致性通过；Python语法、YAML与shell检查通过；原生实际编译/回放待CI。审计实际factor source timestamp/key、更新、轨迹连续性、候选一致性、paired差与drop恢复，不使用候选一致性作为独立精度；固定高斯noise假设、非标定，未实现在线ROS matcher→HF全链路；不晋升B/C。后续只有B2实际因子/连续性验收才进 C0-B3 实时 consumer 和独立交叉场景，A2-C/V2-08/V2-09计划保持。


### C0-B2 验收及 C0-B3-A ROS2 实际消息融合（2026-12-22）

- [C0-B2 50953765409](https://github.com/maizifei/slam-cloud-lab/actions/runs/50953765409) 成功。已实际下载并验证 compact/raw ZIP SHA 及相同qualification/source receipt；[正式结果](map/c0b2-result.json)。上游 4/4、四组 native 540 LIO 因子、540 优化更新、11041 propagated states；地图 0/54/44/54 fixed X(k) 因子；最大地图时间关联10.268ms。map_off/clean/drop/loose 候选一致性RMS 9.07/4.58/4.81/5.42cm；clean/drop 10个缺失观测、末端差0.30cm。所有连续性门控通过。非独立真值，不排名最终sigma，不晋升。
- [C0-B3-A计划](map/C0-B3-PLAN.md) 和 [锁定请求](map/a2c0b3-request.json)：实际ROS2 DDS IMU/LIO/既有C0-A bridge地图pose+status输入、独立C++ HF consumer，严格同源seed审批及静态/重力检查、native 25ms、地图0/54/44，原生输出ROS PoseStamped并逐样本核对。测试错误frame/covariance、future/stale、重复、不配对status 6类，拒绝无实际额外因子。B2原始输出仅供评估器，逐同ns传播/优化轨迹对比；传播差RMS门限0.1m/1deg、连续性同B2，工程诊断而非产品指标。无需原始bag重下载，无GNSS/ENU，不改生产adapter。
- 本地实际5个上游ZIP和B2 compact/raw重新验证并恢复原样sensor fixture；Python/YAML/bash语法通过；mock DDS receipt回归audit通过（非真实DDS执行）。CI待实际C++编译、DDS运行。后续B3-B实际在线地图匹配及启动时延，独立跨场景/全序列精度，之后A2-C及V2-P1-08/09保持。


### C0-B3-A 验收与 C0-B3-B1 在线匹配时延及实际启动因果诊断（2026-12-22）

- [C0-B3-A 50959364416](https://github.com/maizifei/slam-cloud-lab/actions/runs/50959364416) 成功；实下载compact/raw ZIP校验，qualification/source receipt字节相同，[完整资格](map/c0b3a-result.json)。上游4/4，三组实际DDS输入12017 IMU/581 LIO，各540 LIO因子、0/54/44地图 fixed X(k)因子，540/543/543 actual native updates，11041传播状态，6类异常0额外因子，ROS输出逐样本精确。B2同ns传播差 RMS 0.276/1.775/2.483mm与0.001325/0.008280/0.010099deg；clean/drop候选一致性4.589/4.815cm非GT。所有诊断门控通过，非live matcher/startup latency，不晋升。
- [C0-B3-B1计划](map/C0-B3B-PLAN.md) 与 [锁定请求](map/a2c0b3b-request.json)：两个实际并行job，精确恢复既有map+59真实PCD及local/原IMU短窗，不重算LIO或下载大raw bag。Tracking使用预先批准seed隔离稳态跟踪，C1 matcher仅换流式I/O并逐结果flush，实际1x因果释放PCD（worker无未来文件访问、历史/旧候选禁止），正常/缺失10包2臂保持59/49匹配、同C2候选<=1mm/.01deg。测实际 wall release/result/age/queue/load，250ms已有门限、95% post-startup age screen，保存真实时间标记候选及拒绝receipt供后续；仅评估gate，不声称已实际送ROS/HF。Startup独立用5包、先验和原搜索/approval guard，测真实耗时并计算第5帧到结果可用的source-time下界，仅用实际local/IMU判断静止初始化合法性，未启动HF。之前+50ms 静止；假设+28s时真实轨迹最大位移23.93m/旋转97.42deg，说明必须验证实际启动时序；不是本轮测得耗时。
- 本地实际B3-A双ZIP/C2与59点云 source hash、timestamps、drop masks 验证，stream C++差分IO-only、Python/YAML/bash通过，实际C++编译/PCL耗时与startup CI执行。若tracking age screen不足，先定位matcher/排队/历史时间关联；若startup时已运动，必须设计带速度的因果初始化或有界历史重放并禁止未追赶当前时钟前发布。后续B3-B2实际延迟ROS/HF接入、B3-C独立精度，再A2-C与V2-08/09。保持工程诊断/非GT/无GNSS/无promotion。


### C0-B3-B1 复盘与并行 B3-B1-R / B3-B2-S（2026-12-22）

- [C0-B3-B1 50963581994](https://github.com/maizifei/slam-cloud-lab/actions/runs/50963581994)：startup 成功，tracking 原 C2 候选回归断言失败。[完整复盘](map/C0-B3B1-REVIEW.md)、[实际 startup qualification](map/c0b3b1-startup-result.json)、[compact/raw SHA及逐成员验证](map/c0b3b1-review.json)。P0和ledger通过。实测第5帧后25.375510s才批准，首包至批准下界29.445463s；相对第5帧最大位移20.996m/旋转97.424deg，旧50ms静态启动假设无效，禁止迟到时重置到旧种子。tracking 缺失完整候选/时延证据，不放宽回归门限。
- 并行 **B3-B1-R** [请求](map/a2c0b3b-retry-request.json)：同runner原matcher batch、IO派生batch、实测1x因果流式 clean/drop，保存所有候选及时间再gate，同环境/历史差异分离；阈值仍1mm/.01deg，年龄250ms/95%独立报告。
- 并行 **B3-B2-S** [请求](map/a2c0b3late-request.json)：真实原IMU/LIO tape，独立静态局部启动（第五帧+50ms），固定HF内世界H，不等待全局map；实际批准下界才设 T_M_H，之后公开 map pose，并将30条后续地图候选逆转入H的原生fixed X(k) factor。对照map_off/clean，各540 LIO、12017 IMU，0/30地图因子，核对无提前发布/回溯/重置、连续性、相同gauge的B2 map_off。后续候选仍模拟50ms传输，真实C++运行CI待验证，不声称实际ROS或独立GT。已恢复实际fixture并通过Python/YAML/bash预检。根据两条结果合并为实际延迟B3-B2 ROS/HF，再B3-C独立精度，A2-C及V2-08/09保留，无GNSS、无晋升。


### C0-B3-B1-R / B3-B2-S 验收与 B3-B2-D 实测回执延迟 ROS/HF 集成（2026-12-22）

- [Tracking 50976718487](https://github.com/maizifei/slam-cloud-lab/actions/runs/50976718487) 与 [local-first 50976718496](https://github.com/maizifei/slam-cloud-lab/actions/runs/50976718496) 都通过。[完整复盘](map/C0-B3B2-REVIEW.md)、[实际tracking](map/c0b3b1-r-result.json)、[实际native](map/c0b3b2-s-result.json)、[四 ZIP SHA及成员验证](map/c0b3b2-review.json)。同runner原/派生batch与1x stream及历史C2一致（位置0m；角度数值舍入），59/49接受，启动后54/44，p95 171.772/172.478ms，max183.949/187.127ms，全部<250ms。旧失败未复现，原根因未知。
- native local-first 两组540 LIO/12017 IMU/540更新/11041局部/5976全局，0/30 fixed X(k) map。局部批准时相邻8.359mm/0.248516deg，单次外部gauge、无回填/重置。map_off vs B2 RMS0.286mm/0.001525deg；地图候选一致性8.621/5.341cm（非GT）；原生模拟50ms地图传输未做实际DDS。
- **B3-B2-D** [请求](map/a2c0b3delay-request.json)、[实际源恢复及逐帧时间预检](map/c0b3b2-d-input-review.json)。以实测 B1-R receipt clock 重新因果排程至IMU tick，实际ROS DDS bridge及C++ native consumer均检查250ms精确历史状态，不用latest substitute。局部先启动、实际批准下界后建立map↔HF变换，仅发布当时及后续全局；0/30/20 fixed X(k)，正常/postdrop各8非latest观测。原10帧缺失全部发生在批准前，另用同一clean时间/候选tape显式抑制批准后39..48十条有效地图观测，保证仅改变中断，恢复后比较连续性；8类异常拒绝，无额外因子。检查原生时间关联<=25ms、优化、等价、局部/全局DDS逐样本。实际源预检与Python/YAML/bash通过，C++/DDS待CI。注意实测时延回执回放非同runner实时匹配并发，后续整合实际startup+online matcher/HF并发，独立真值B3-C和A2-C/V2-08/09保留；无GNSS、无promotion。


### C0-B3-B2-D 验收与 B3-B2-L 同机实算并发（2026-12-22）

- [B3-B2-D 50987475498](https://github.com/maizifei/slam-cloud-lab/actions/runs/50987475498) 全部通过。[详细复盘](map/C0-B3B2-D-REVIEW.md)、[qualification](map/c0b3b2-d-result.json)、[ZIP验证](map/c0b3b2-d-review.json)。三臂实际DDS 12017 IMU/581 LIO、540 LIO因子、0/30/20 fixed X(k) map、540/542/541 native updates、11041局部/5976全局，8/8非最新历史状态因子，8类异常零额外因子，DDS输出逐sample exact。地图最大关联10.251/9.998ms；实测回执复用p95 165.966/166.625ms。批准后10条中断10.310s，正常/中断轨迹差RMS中断/恢复=.972/1.112cm、末端.947cm/.011431deg。map候选一致性8.621/5.341/5.677cm非GT；map_off vs S RMS .259mm/.001528deg。仍未同时运行matcher。
- **B3-B2-L** [请求](map/a2c0b3live-request.json)、[实际源预检](map/c0b3b2-l-input-review.json)：同runner 1x 实际IMU/LIO/59 PCD tape、同冻结地图与位置先验，HF局部先启动，第5包实际到达后异步真实yaw search+guard；实际wall批准转换sensor clock，不预设29s、不停IMU/LIO、不回溯全局。仅批准后strict fresh source点云，建立新鲜首帧的gravity seed，沿用锁定C1流式matcher；禁止读取完整master、旧候选或真值，单在途；记录wall release/receipt/publication/ack，超过250ms逻辑/实际wall门限不投递，严格历史状态/固定X(k)，实测门限>=10 postapproval包、>=80%有效匹配、>=95%有效候选及时送达。无前端实时重新建图，仅真实原始前端输出回放+实际搜索/matcher/DDS/HF并发。实际D ZIP及同源预检与fresh seed坐标计算通过，Python/YAML/bash通过，CI实际C++/DDS/PCL待验证。B3-C独立参考精度（非候选支持）、A2-C地图+ENU/GNSS和V2-08/09保持。完整无位置先验全局检索是独立研发项，不因当前地图融合通过而晋升。


### C0-B3-B2-L 实际并发复盘与 L-R 精确计算优化（2026-12-22）

- [L 50991029113](https://github.com/maizifei/slam-cloud-lab/actions/runs/50991029113) failure；P0 50991029134、ledger 50991029097 success；实际compact/raw ZIP SHA一致，22/38成员，全部compact成员逐字节一致。[复盘](map/C0-B3B2-L-REVIEW.md)、[原始结果统计](map/c0b3b2-l-review.json)。第5包后实搜索39.170s/审批39.178s；首包至注册43.301s，43包 withheld/16 fresh，16/16几何接受，但12 map因子、4 stale，及时75%<95%；540 LIO/542 updates。第一帧冷启动155.578ms、实际首包处置396.702ms；ICP p95 185.803ms。stream遗留batch 30包EOF断言未完成DDS finish及完整audit，不作独立精度或连续性结论。
- **L-R** [同源请求](map/a2c0b3live-request.json)：精确clipped最近距离查询上界1.5m、复用旋转，保持4362候选及所有排序/质量门限；map-only索引在源时钟前预热，阻断workspace及历史receipt访问，首个实际批准后新鲜帧才传seed；复用immutable ICP目标KD树，优化编译-O2，算法与几何门限不变；stream EOF仅需非空，batch仍>=30。保留>=10 postapproval、80%几何有效、95%及时、250ms双时钟、25ms native关联、原连续性/等价门控。实际live后同runner原始-O1 vs优化流式全部59帧 pose/map-transform/state/status回归（1mm/.01deg）及单帧EOF，完整原搜索对照历史和当前，clipped mean浮点容差1e-12、support/offset/rank/seed严格一致；仅联合qualification通过才验收。无GNSS/真值/晋升。
- [真实输入本地预检](map/c0b3b2-l-r-preflight.json)：map/5 PCD/manifest/prior hash通过，真实4362候选搜索最佳/次佳/basins/top-five/质量与seed bytes一致，clipped mean最大浮点差1.11e-16；200随机精确score和阈值边界通过。局部运行28.19s与之前CI并发不可直接比较速度；C++/PCL/ROS真实运行待Actions。下一步保持B3-C独立参考/跨场景，A2-C地图/ENU/GNSS及V2-08/09；无限位置先验检索单独研发。


### C0-B3-B2-L-R 实测回归、L-R2 环境修复及并行 B3-C0 独立参考准备（2026-12-22）

- [L-R 50996094809](https://github.com/maizifei/slam-cloud-lab/actions/runs/50996094809) failure，[复盘](map/C0-B3B2-L-R-REVIEW.md)、[实际统计](map/c0b3b2-l-r-review.json)。实下载compact/raw 17521390561/17520203948 SHA逐成员核验24/34。原/优化真实C1 59/59和single EOF回归成功，status0、position max0、angle max6.36e-15deg、geometry metrics全0差，wall7.759/1.519s (5.109x)，ICP p95 137.096/32.134ms (-76.56%)、max142.737/39.177ms。上游4/4、C1两个selftest、精确score selftest通过。实际live未运行：workspace isolation前置shell exit1且无driver.log/实时search receipt，疑似0700 checkout owner与worker UID相同，具体失效断言未记录；不可冒称数值不等价或已通过runtime。原search 25.654s，优化实时search无结果。
- **L-R2** ACL定向修复，显式保存checkout原owner/mode并短时chown root:root/0700，结束恢复；worker UID/目录owner/每项allow-deny均输出，实际matcher编译前预检，live再次验证。不修改任何算法/时延/几何/关联门限或输入，原/优化回归重复对照，区分search缺失与数值不等价。[请求](map/a2c0b3live-request.json)，实际root chmod/chown只能CI执行，本地Python/YAML/bash通过。只在C0-B3-B2-L-R2联合资格通过后进入完整replay。
- **B3-C0并行独立runner** [锁定参考请求](map/a2c0b3c-reference-request.json)、[实际本地参考预检](map/c0b3c-reference-local-preflight.json)。实际官方eval revision f2921a58，Seq1/Seq2官方控制点CSV SHA核对、原Seq1 map/7272 poses SHA及同源Seq2 581 states tape时间锁。官方IMU→base offset，预定Seq1偶数索引8点fit固定4DOF yaw+translation（不含尺度），奇数8点验证；Map→UTM grid evaluator-only，nearest association max50.067ms，fit3D RMS0.30705m，独立留出0.13131m（水平0.04781m/垂直0.12230m），仅地图标定残差，不是query精度；SE3只诊断。不读query pose位置/姿态，不用于map启动或GNSS/ENU。实际60s window仅GPS0004（map fit ID）1个控制点/0 indoor/0未fit ID，完整Seq2 16/11/9未fit，首室内+161.65s、末控制点+591.44s relative first LIO。故B3-C须完整query窗口，固定同一Seq1-derived T评估paired各arm及未参与标定的control ID子集，不按臂用query真值对齐绝对误差。参考CI独立于native runner，不在运行算法runner读取真值。A2-C/08/09及跨场景精度保持，no promotion。


### C0-B3-B2-L-R2 / B3-C0 完成验收，进入 B3-C1 完整序列源数据资格验证（2026-12-22）

- [实际 CI 51000264345](https://github.com/maizifei/slam-cloud-lab/actions/runs/51000264345) 联合门控通过，[L-R2资格](map/c0b3b2-l-r2-result.json)、[数值回归](map/c0b3b2-l-r2-regression.json)、[独立参考预检](map/c0b3c-reference-result.json)。39/39几何有效、及时和native factors；search15.901s、首帧至注册20.030s、ack P95 102.339ms；同runner ICP原/优化7.834/1.468s，几何状态/种子一致。ACL UID冲突已实际确认修复。短段HF前端是回放，非实时时间内运行Super-LIO，不是全地图无位置先验，也非独立绝对精度。
- C0独立参考已锁，Seq1留出8点3D/XY/Z RMS .13131/.04781/.12230m，Seq2全程16点、11室内、9未参与地图标定ID；短段只有一个标定ID控制点。不得将其作为query精度或使用query真值对齐。
- [B3-C1方案](map/C0-B3C1-PLAN.md)、[运行请求](map/a2c0b3c1-request.json)：一次完整数据规范化和1x LiDAR+IMU独立LIO回放，原始语义等价IMU完整tape、同帧dense PCD/Local pose、exact sensor callback、duration≥592s、SHA和短前缀一致性。锁定raw artifact供所有后续并行arm复用。此轮不运行HF、不作精度晋升。C2同源MAP-OFF vs live Map-HF，固定起始地图gauge和Seq1 evaluator transform，完整稀疏控制点/室内/未fit子集评估；A2-C/08/09保持。


### B3-C1 首次预检失败；B3-C1-R（2026-12-22）

[Run 51002599548](https://github.com/maizifei/slam-cloud-lab/actions/runs/51002599548) plan 34 项测试，31 成功，3 项模块导入错误，均缺 NumPy；完整回放下游 skipped，无源数据产物，不是算法/数据集失败。[实际失败回执](map/c0b3c1-first-attempt-result.json)、[复盘/重试](map/C0-B3C1-PLAN.md)。本地已有快照在有 NumPy/SciPy/PyYAML 环境中 41 项地图测试均通过，完整性测试 2 pass/1 ROS-only skip。C1-R 增加 Ubuntu runner 显式 OS Python 依赖与 import 检查、统一 /usr/bin/python3、失败日志和早期 evidence 目录；不改变任何源数据/算法/门限。请求自动 push 触发，C2 须等完整 source gate。


### B3-C1-R 历史恢复失败，B3-C1-R2 直接数据源（2026-12-22）

[Run 51003710587](https://github.com/maizifei/slam-cloud-lab/actions/runs/51003710587)：实际预检42地图 tests成功，数据3 pass/1 ROS-only skip；native/ROS缓存命中，诊断LIO编译成功；legacy A2-B1历史恢复的input provenance失败。新旧ZIP实际比较，仅generic contract_key 346587d2... vs d96c515f... 不同，原始semantic lock、map、decoder、算法、60s/stride相同。[实际结果](map/c0b3c1-r-result.json)。C1-R2 新独立source adapter直接恢复实际B2-A原始短轨迹artifact 17443499748，分别钉死两个contract key且独立精确验证原始raw源、完整语义锁、calibration、mapping.yaml、QoS、581 local/11989 IMU/589 LiDAR callback及前缀。真实本地[预检](map/c0b3c1-r2-local-prefix-preflight.json)及[C1-R二进制对应](map/c0b3c1-r2-build-preflight.json)通过；三负向变更拒绝。CI先验preflight direct artifact，后重用缓存及完整规范化；去除旧地图/历史C轨迹及多轮中间benchmark产物恢复，不修改算法/缩减精度门控，增exact prefix stamp check。全程采集仍未执行，C2待真实验收。[详细方案](map/C0-B3C1-PLAN.md)。

### 2026-12-22: A2-B3-C2 qualification and A2-C1/C2 joint factor isolation
- Native measured C2 full-sequence paired completed, all 16 held-out survey controls improved; 3D RMS 0.554435→0.119591m. Preserve startup and correction continuity limitations. [C2 review](map/C0-B3C2-REVIEW.md).
- Next gate: physical Map→ENU yaw and translation from independent Seq1 actual fixed RTK and lever; held-out Seq1 check; replay frozen measured C2 map delivery tape paired with/without qualified Seq2 GNSS fixed positions in native HF. [C1/C2 scope, limits and subsequent gates](map/C0-C1-PLAN.md).
- Do not promote until native results and recovery/continuity gates reviewed. After this, V2-08 independent map-free GNSS A / map B / joint C, then V2-09 cross-scene and light-map coverage benchmark.

### 2026-12-22: A2-C1/C2 actual completion; V2-P1-08 A/D/E
- [Run 51025274549](https://github.com/maizifei/slam-cloud-lab/actions/runs/51025274549) four CI jobs succeeded; actual clean vs joint 16-controls primary RMS .119598/.119916m, fixed recovery gap 461.4s, 1124/1124 native GNSS factors, recovery 5s max successive .015701/.015797m. Five archives verified locally, independent raw evaluator exact. [Review and evidence](map/C0-C1-C2-REVIEW.md). Full map dominates; outdoor XY improves, Z degrades; height datum sensitivity retained; no production qualification.
- [P08 A/D/E](map/P08-ADE-PLAN.md) plus [actual local preflight](map/p08-local-preflight.json): independent GNSS motion initialization at 21.884s; map-free base artifact; 1159 post-init fixed position factors each. A=no map, D=controlled outage+/-10s 457 map observations, E=full 547, parallel native; reuse B/C actual map-start results and compare all 5 in physical surveyed frame, A/D/E matched. No map seed in new init, no query survey fit, no real spatial coverage or live matcher claimed. Runtime reconstructs certificate from delivered prefix; local evaluator self-check only (surrogate tracks, not native P08). Next V2-P1-09 spatial tile coverage, GNSS hysteresis/recovery & cross-dataset capabilities after actual result review.

### 2026-12-22: P08 A/D/E actual completion; V2-P1-09-A GNSS recovery
- [Run 51033195260](https://github.com/maizifei/slam-cloud-lab/actions/runs/51033195260) all five jobs passed; all 7 ZIP hashes independently verified and raw A/D/E 16-control horizontal RMS reproduced exactly. A/B/C/D/E XY .148712/.060793/.060684/.060879/.060629m; 457 vs 547 D/E map observations, only .25mm XY RMS difference. Map time mask not spatial map. [Actual review](map/P08-ADE-REVIEW.md), [five-arm evidence](map/p08-paired-result.json).
- P08 A first recovery innovation .762613m (Z .734166m), actual 200Hz step .440875m at source+91.451ms, 5.7667ms tick; map D/E recovery 5s max .015797m. Coarse .5m historical screen insufficient. Physical height datum sensitivity retained; no production promotion.
- [P09-A plan](map/P09A-RECOVERY-PLAN.md) native full-duration no-map nominal/ramp3/ramp8 independent parallel profiles from same P08 base, causal fixed-gap confirmation, unchanged measurement and original Huber, sigma decay 6→1/3s and 15→1/8s. Actual C++ policy preflight compared 1159 inputs with independent Python decisions, 1157 accepted each ramp; exact per-fix witness and independent evaluation. Strict recovery screens .10m step/residual, settlement and terminal innovations; evaluator-only shadow causal LIO motion proxy and bounded corrections on actual raw P08 A .440875→.053815m step with .5→5.8s settling, .72075m transient raw deviation. Not native online output; no new HF profile result claimed. Next P09-B actual spatial tiles/quality state machine and P09-C capability-based cross dataset after recovery review.

- [P09-A native recovery review](map/P09A-RECOVERY-REVIEW.md): run 51040595516, all jobs passed. Raw 15s peak .440870/.088642/.029119m nominal/ramp3/ramp8; settle .5/3.2/6.6s; terminal .01067/.01037/.00861m. Both ramps meet strict native screening; retain rapid ramp3 and conservative ramp8. Shadow no native output; defer production smoothing until demonstrated need; no promotion.
- [P09-B1 spatial plan](map/P09B1-SPATIAL-PLAN.md): independent Seq1 non-fixed GNSS mapping retention on actual 10m tiles, full 164→light 48 tiles, 416818→272031 points, 566 same live-source scans with map-free causal ramp3 seed, light schedules 462 while fixed-good skips 104. Actual physical preflight and local schedule saved; three fresh native PCL jobs + paired no-truth evaluation; no online graph feedback or accuracy promotion. B2 gated live map-factor comparison, then P09-C cross dataset.

- [P09-B1 actual spatial review](map/P09B1-SPATIAL-REVIEW.md): run 51051673273 all 5 jobs success; full/tiled 552/566, light 448/462, exactly same eligible accepts, 14 identical low_plane_count failures; light vs full p95 0.02283m/0.1620deg, max 0.12832m; 34.61% PCD bytes saved. Cross-runner timings not qualified (Intel vs AMD); all diagnostic screens pass. No absolute accuracy/graph feedback promotion.
- [P09-B2 feedback plan](map/P09B2-FEEDBACK-PLAN.md): GNSS-only/full-map/light-map native graph matrix with frozen Ramp3 recovery. Actual 566 source scans and map fixtures, no B1 precomputed seeds in native job; actual same-run source-time HF pose, live PCL matcher, measured logical delay to next IMU tick, reject age >250ms; native audit and held-out 16-control comparison for both physical height conventions. Independent same-runner counterbalanced performance repeat, no hard realtime claim. Local physical fixture and stub protocol verification pass; native CI required. Next review continuity, accuracy and performance before cross-dataset P09-C.

- [P09-B2 review](map/P09B2-REVIEW.md): run 51062166572, native 3 arms failed link after GTSAM/HF compilation/4 tests pass; rclcpp 28.1.24 upgrade without corresponding rcl symbol `rcl_timer_set_on_schedule_change_callback`. No replay/accuracy evidence. Same-runner counterbalanced performance succeeded, full/tiled/light whole workload mean 32.867/36.625/33.323s, same 462 eligible mean 62.93/69.94/72.13ms, 1/46/35 target rebuilds. Dynamic light reduces storage/attempts but not observed cumulative compute; no promotion.
- [P09-B2-R plan](map/P09B2R-RETRY-PLAN.md): pin observed OCI image, coherent all-ROS upgrade, early real C++ link/timer + Python DDS smoke then repeated per-arm gate before builds; reuse exact standalone GTSAM cache only if pre-existing nonROS ABI unchanged. Immutable previous preflight artifacts, same native graph and parameters, no algorithm change. Parallel counterbalanced resident light vs dynamic light/full, same eligible scan and quality gate, only target lifetime change; local verified 462 attempts and one static target. Await original map feedback accuracy, continuity, performance before P09-C.

## P09-B2-R closure and P2 priority change (2026-12-22)

- [B2-R review](map/P09B2R-REVIEW.md): actual run 51068330665, all 7 jobs pass, three native arms same 1157 GNSS factors and 0/542/412 map factors, horizontal survey RMSE 14.87/6.11/6.26cm. Static-light isolated same-runner workload 28.51s, 35→1 rebuilds, zero eligible accepts lost; not closed-loop or real-time qualification. Two height datum hypotheses persist. No promotion, freeze map tuning.
- User priority: overall fusion and benchmark infrastructure first; then focus on LIO+GNSS+HF vs pure LIO, not map accuracy tuning. [P2 benchmark plan](benchmark_pair/PLAN.md), [C1 request](benchmark_pair/request.json), [actual locally recomputed evidence](benchmark_pair/c1-local-summary.json). C1 parallel immutable native-evidence paired evaluation: RTK 16 survey controls both physical heights same-time interpolation; i2Nav 11,539 held-out dense common samples, fixed initial 20s alignment, conditional reference; MSN explicit block until conditional reference export; FPV2 explicit unqualified. No new native replay or tuning; C2 end-to-end three dataset native system qualification and reference export; C3 frozen baseline and controlled optimization. No cross-dataset aggregate ranking or promotion.

### P2-09-C1 final review and C2-A submission

- [C1 actual run 51075616265](https://github.com/maizifei/slam-cloud-lab/actions/runs/51075616265) all five jobs success. Actual [summary 17554727093](https://github.com/maizifei/slam-cloud-lab/actions/runs/51075616265/artifacts/17554727093) ZIP SHA256 310d1398df116125907007cbb268fb7b1612d93a67b3bae9e03c9d04597749bb verified and [persisted](benchmark_pair/c1-ci-summary.json); local scores agree to float rounding. Paired RTK and i2Nav, MSN and FPV2 explicitly blocked, no native re-run or promotion.
- [C2-A plan](benchmark_pair/c2/PLAN.md), [request](benchmark_pair/c2/request.json): isolated native original 1x RTK/MSN B1 and i2Nav B2-R parallel, known pinned ROS image/coherent ABI smoke, source and algorithm locks, fresh same-epoch LIO vs HF reference evaluation; B1 pre-lock LIO->HF local startup gauge then native ENU registration, MSN conditional antenna reference exported evaluator-only, i2Nav raw canonical reference and held-out 20s fit. Old normalized i2Nav archive no longer listed; exact normalized/reduced cache fallback, then existing OneDrive provider with six historical payload SHA locks. No parameter or map accuracy tuning; local 2 synthetic tests plus historical RTK actual archive preflight pass. C2-A native CI required; local-only/degradation/recovery and frozen map regression remain C2-B before C3 optimization. Aggregate explicitly records failures; no promotion.

### P2-09-C2-A closure and C2-B submission (2026-12-23)

- Actual [C2-A run 51087814317](https://github.com/maizifei/slam-cloud-lab/actions/runs/51087814317), six jobs pass. Verified [native paired summary](benchmark_pair/c2/c2a-ci-summary.json), three paired result objects match. RTK 16/16 controls, MSN 559/559 conditional, i2Nav 11539 held-out. 3D LIO->HF RMSE 0.28387->0.13938 / 2.54578->2.05260 / 8.18142->2.22907 m respectively; MSN horizontal degrades. Conditional references and alternative RTK height hypothesis retained. No promotion.
- [C2-B plan](benchmark_pair/c2b/PLAN.md), [request](benchmark_pair/c2b/request.json), [local input preflight](benchmark_pair/c2b/local-input-preflight.json), [actual C2-A motion-proxy audit](benchmark_pair/c2b/c2a-jump-review.json). Four parallel representative P09B2R native DDS regressions: physically isolated local-only, first 30s GNSS withheld, controlled 20s outage, frozen light-map feedback. Pinned prior artifacts/ROS ABI/HF/GTSAM; no algorithm tuning. Separate C2A independent jump audit. Structural gate distinct from continuity/precision screens; C2-B native CI pending, representative fixture not a full production adapter or cross-dataset outage qualification. C3 focuses on LIO+GNSS+HF vs pure LIO after review.

## V2 Unified architecture extension and parallel track (2026-12-26)

[Unified PLAN](unified_fusion/PLAN.md) owns the current implementation schedule. The user-approved [map/GNSS/HF architectural review](unified_fusion/MAP_FUSION_ARCHITECTURE_REVIEW_20261226.md) and [Map-0 through Map-4 plan](unified_fusion/map0/README.md) are now tracked on the Unified branch. P2-D1-R1 unchanged-runtime paused-start replay runs in parallel with Map-0 preparation; the 17-case P2-E gate remains unchanged. Map runtime integration follows the frozen P2-E candidate. New map benchmark [contract](unified_fusion/map0/benchmark-contract.json) defines independent L/H/G/M/F/S arms, both startup orders, same source and reference masks. No main promotion.
