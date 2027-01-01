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

## DS-2：来源预检与准备计划

```bash
python -m datasets.route --request datasets/requests/DS-2-B-legacy-plan.json --out /tmp/ds-plan.json
```

现支持由统一 canonical ID / alias 生成六条既有 data-only recipe 的 plan，直接调用原 v2 planner 计算 contract key，拒绝诊断候选、重复别名或不合格的 recover。该命令**只生成计划**，不会发起下载和执行。

`datasets/source_probe.py` 包装五个核心数据集的 remote metadata gate；HF/Kaggle/OneDrive 复用已验证历史探测，Google Drive 仅列举有明确锁的目录并比对 size / MD5 / 可用的 SHA256。metadata 不代表 payload verified，不自动重锁或晋级。执行由独立 DS-2 CI 矩阵负责。

## 现有执行实现（继续复用，不能改写 contract key）

- [v2/data/README.md](../v2/data/README.md)：数据层已有 Provider、Normalizer、Bundle、plan/acquire/recover-check/normalize/verify。
- [v2/data/catalog.json](../v2/data/catalog.json)：6 条既有 data bundle recipe（RTK 3、MSN 2、i2Nav 1），不是 17 条冻结评测的全集。
- [v2/catalog.json](../v2/catalog.json)：冻结 benchmark recipes 与 profile；[datasets/registry.json](registry.json) 为 V1 冻结历史来源/算法绑定。
- FPV2 C6 和 MAG4D 分支诊断证据、prior-map/GLoc 专项接入以新索引指向原始固定提交。不得把诊断候选加入现有执行 catalog。
- 统一 Provider/Adapter 的渐进迁移由 DS-2 推进。现有执行入口及历史文件仍为各自 recipe 的权威输入。

不提交原始数据、原始真值、私有代码、凭据或 OAuth 配置。

## Explicit data preparation (DS-3-A)
The reviewed request pair under `datasets/requests/` is checked by `python -m datasets.execute gate` before the legacy data-only reusable workflow runs. Three independent provider jobs normalize and verify full sensor bundles; `python -m datasets.execute audit` checks compact receipts downstream. No estimator build, no generic execution admission, no reference in estimator input. The original `route` command remains planning-only. See INFRASTRUCTURE_PLAN.md for status and qualification boundaries.

## DS-4 candidate preparation and map assets
See [DS4.md](DS4.md) for the reviewed retry, candidate receipt interface and map/query/reference separation. Existing execution routes and historical baselines are frozen. Candidate preparation does not authorize algorithm runs.

## DS-4 closeout / DS-5 consumer handoff

[DS5.md](DS5.md) records the verified five-dataset preparation receipts and current migration work. Query evidence independently from the discovery catalog:

```bash
python -m datasets.preparation list
python -m datasets.preparation resolve --dataset msn-de --sequence campus_07
```

Durable compact receipts: [preparation/DS4/lock.json](preparation/DS4/lock.json). Consumer handoff is explicit and data-only; no generic benchmarking authorization.


## DS-5 closeout / DS-6 runtime qualification

See [DS6.md](DS6.md) for the completed DS5 evidence and independent DS6 tasks. The unified evidence query now includes all six immutable legacy recipes plus two candidate cases.

```bash
python -m datasets.preparation verify-all
python -m datasets.preparation list
python -m datasets.preparation resolve --dataset rtk-slam --sequence stadtgarten_seq1
```

`verify` retains its historical DS4 result for existing callers; `verify-all` includes the DS5 closeout and four frozen asset handoff summaries. No entry is granted generic algorithm execution. Raw sensor/cache payloads are runner-local, not committed to Git.



## DS6 actual outcomes and DS7 reviewed Benchmark planning

```bash
python -m datasets.preparation_ds6 verify
python -m datasets.preparation_ds6 native
python -m datasets.benchmark list
python -m datasets.benchmark plan --request datasets/requests/DS-7-benchmark-reviewed-plan.json --out /tmp/ds7-plan.json
```

[DS7.md](DS7.md) explains numerical results, evidence boundaries and the next tranche. [preparation/DS6/lock.json](preparation/DS6/lock.json) archives compact outcomes from the actual DS6 workflows, including the failed FPV2 qualification. The planner resolves canonical IDs and identifies only explicit reviewed recipes; it does not dispatch jobs or change generic execution/admission policy. Existing fixed-scope workflows have no per-case dispatch inputs.



## DS7 actual outcomes / DS8 request-selected execution

```bash
python -m datasets.preparation_ds7 verify
python -m datasets.dispatch plan --request datasets/requests/DS-8-dispatch.json --out /tmp/ds8-plan.json
```

DS8 provides a bounded, reviewed matrix executor. The committed request selects any subset of five verified native replay routes or four sampled geometry consumers; it does not authorize arbitrary registered sequences, candidate fusion, or geometry registration accuracy. The original `benchmark.py` remains the historical DS7 plan-only interface. The committed workflow request triggers actual matrix execution, while running the local plan CLI does not launch jobs. See [DS8.md](DS8.md) and the fillable [dataset onboarding template](templates/DATASET-ONBOARDING.md).



## DS8 outcomes / DS9 consolidated reviewed execution

Start at [INDEX.md](INDEX.md) for the current entry points, status meanings, and onboarding steps.

```bash
python -m datasets.preparation_ds8 verify
python -m datasets.dispatch_v2 plan --request datasets/requests/DS-9-dispatch.json --out /tmp/ds9-plan.json
```

The new request combines separately reviewed native RTK/MSN, i2Nav cold-compatibility and sampled geometry routes. The DS8 i2Nav result is not historical B2 recovery. No candidate GNSS data is automatically admitted. See [DS9.md](DS9.md).

