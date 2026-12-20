# slam-cloud-lab v2 任务计划

更新时间 2026-12-20（北京时间）。**P0 已完成并验收，P1 已启动，按 V2-04 → V2-05 → V2-06 → V2-07 顺序推进。**此表为 v2 研发主线。每项完成时记录提交、Actions Run、证据和未决事项。保留所有 v1 冻结分支，禁止自动晋升算法。

| ID | 优先级 | 任务 | 验收标准 | 状态 |
|---|---|---|---|---|
| V2-00 | P0 | 建立开发任务线 | v2 分支、计划表和明确的后续验收条件 | 已通过 |
| V2-01 | P0 | 历史证据收口 | 临期 Run12、Run14、B1/B2 原始 ZIP 校验及备份；历史 Run/Attempt/Artifact 索引；小型指标与参数持久化 | 已通过（紧凑证据及原始关键备份） |
| V2-02 | P0 | 每轮实验自动归档 | 成功、失败、取消、重复执行均有独立记录；缺失证据显式标记；可查询 SHA、指标及产物 | 已通过（真实回放自动归档） |
| V2-03 | P0 | 统一请求与可执行计划 | A 的 6 序列 24 案例等价；重复、未知变体、错误频率、无合格案例、未验证 SHA 下载前拒绝；请求驱动工作流选择；发出实际执行回执 | 已通过（计划、CI、真实调度与回执） |
| V2-04 | P1 | B2 兼容回放及共用 GNSS 模块 | 原基线与共享 Gate 的真实数据配对验证，检查因子关联、权重和轨迹；统一策略代码，兼容配置保留 | 进行中（迁移/预检通过；A-R 回放中；i2Nav 闭环重复性待治理） |
| V2-05 | P1 | Campus07 重复性 | 固定输入与配置的重复试验；定位关联和因子序列差异；i2Nav 单独 1× 验证 | 待开始 |
| V2-06 | P1 | 数据来源和标准化分离 | 抽取 provider、包转换和独立参考；新增同格式序列无须改算法或 YAML；冷恢复/缓存校验通过 | 待开始 |
| V2-07 | P1 | 地图链路修复 | 固定地图前端重复性及健康观测 HF 隔离检查；独立局部里程计和地图位姿接入；禁用 GNSS 的 B 合格 | 待开始 |
| V2-08 | P2 | 统一三种融合配置 | 单代码基座，A/B/C 明确观测语义、初始化与源可用性；C 地图-ENU 注册和切换测试 | 待开始 |
| V2-09 | P2 | 能力驱动 benchmark | 场景级注册、按配置生成矩阵、留出场景、跨配置配对消融；无合格案例显式拒绝 | 待开始 |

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

## P1 · V2-04-A 兼容回归（执行中）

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
