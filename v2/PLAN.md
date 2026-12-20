# slam-cloud-lab v2 任务计划

更新时间 2026-12-20（北京时间）。此表为 v2 研发主线。每项完成时记录提交、Actions Run、证据和未决事项。保留所有 v1 冻结分支，禁止自动晋升算法。

| ID | 优先级 | 任务 | 验收标准 | 状态 |
|---|---|---|---|---|
| V2-00 | P0 | 建立开发任务线 | v2 分支、计划表和明确的后续验收条件 | 已建立 |
| V2-01 | P0 | 历史证据收口 | 临期 Run12、Run14、B1/B2 原始 ZIP 校验及备份；历史 Run/Attempt/Artifact 索引；小型指标与参数持久化 | 已通过（紧凑证据及原始关键备份） |
| V2-02 | P0 | 每轮实验自动归档 | 成功、失败、取消、重复执行均有独立记录；缺失证据显式标记；可查询 SHA、指标及产物 | 自动归档已通过，等待真实回放收口 |
| V2-03 | P0 | 统一请求与可执行计划 | A 的 6 序列 24 案例等价；重复、未知变体、错误频率、无合格案例、未验证 SHA 下载前拒绝；请求驱动工作流选择；发出实际执行回执 | 计划/CI 已通过，执行验收中 |
| V2-04 | P1 | B2 兼容回放及共用 GNSS 模块 | 原基线与共享 Gate 的真实数据配对验证，检查因子关联、权重和轨迹；统一策略代码，兼容配置保留 | 待开始 |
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
- [P0 真实调度](https://github.com/maizifei/slam-cloud-lab/actions/runs/50588249667) 已启动，单独选择 i2Nav Building00 的四变体完整回放，实际 RTK-SLAM 和 MSN-DE 作业跳过。实验条件已写入请求 `V2-P0-EXEC-I2NAV.json`。等待完整回放、回执与归档，不自动晋升任何配置。
- [历史补录](https://github.com/maizifei/slam-cloud-lab/actions/runs/50588359513) 已通过，账本有 138 次执行记录、204 个产物，160 个 compact_saved。临期的三份早期 jazzy-build-evidence 已提取 51、27、19 份紧凑文件。无可归档成员、原始大包或未归类探测产物明确记录原因。
- [恢复包续存验收](https://github.com/maizifei/slam-cloud-lab/actions/runs/50588484091/artifacts/17350761449) 已通过，强制从前一个恢复包重建，四个原始 ZIP 均校验通过。每周检查，在距离到期不足 21 天时续存。
