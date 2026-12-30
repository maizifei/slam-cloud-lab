# Dataset Infrastructure / 数据集基础设施

当前入口（DS-0 / DS-1，2026-12-30）：本目录维护**跨分支、序列级数据集发现与资格索引**。本阶段只读，未修改历史执行 recipe、数据转换契约、算法和基线。

| 入口 | 作用 |
|---|---|
| [CATALOG.md](CATALOG.md) | 自动生成的所有已审计数据集、序列和轨道状态 |
| [catalog/registry.json](catalog/registry.json) | 新增统一机器可读发现索引 |
| [catalog/branch-audit.json](catalog/branch-audit.json) | 分支 HEAD、目录审计范围 |
| [ONBOARDING.md](ONBOARDING.md) | 新数据集接入与注册流程 |
| [CONTRACTS.md](CONTRACTS.md) | 物理语义、能力资格和执行边界 |
| [INFRASTRUCTURE_PLAN.md](INFRASTRUCTURE_PLAN.md) | 当前验收与后续迁移路线 |
| [README.v1.md](README.v1.md) | 历史三数据集基座说明（原文保留） |

## 查询（无需 ROS、网络或 Secrets）

```bash
python -m datasets.cli list
python -m datasets.cli inspect fpv2
python -m datasets.cli select --track lio_gnss_hf --strict-frozen-only
python -m datasets.cli resolve --dataset msn-de --sequence campus_06 --legacy-bundle
python -m datasets.cli validate --check-doc
python -m datasets.cli render
```

`select` 返回证据状态，不启动评测；`--strict-frozen-only` 仅选择 C3 冻结复现严格因子关联通过的样本，不等同独立真值或新算法晋级。无资格或无既有 bundle 路径的 resolve 请求 fail closed。所有跨分支证据使用 commit + path + blob SHA，不依赖分支 HEAD 或短期 Artifact。

## 现有执行实现（继续复用，不能改写 contract key）

- [v2/data/README.md](../v2/data/README.md)：数据层已有 Provider、Normalizer、Bundle、plan/acquire/recover-check/normalize/verify。
- [v2/data/catalog.json](../v2/data/catalog.json)：6 条既有 data bundle recipe（RTK 3、MSN 2、i2Nav 1），不是 17 条冻结评测的全集。
- [v2/catalog.json](../v2/catalog.json)：冻结 benchmark recipes 与 profile；[datasets/registry.json](registry.json) 为 V1 冻结历史来源/算法绑定。
- FPV2 C6 和 MAG4D 分支诊断证据、prior-map/GLoc 专项接入以新索引指向原始固定提交。不得把诊断候选加入现有执行 catalog。
- 统一 Provider/Adapter 的渐进迁移由 DS-2 推进。现有执行入口及历史文件仍为各自 recipe 的权威输入。

不提交原始数据、原始真值、私有代码、凭据或 OAuth 配置。
