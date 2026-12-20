# SLAM Cloud Lab v2

- [任务计划](PLAN.md)
- [可执行配方和融合能力](catalog.json)
- [P0 A 轮计划请求](requests/V2-P0-PLAN-A.json)
- [历史关键 ZIP 备份清单](historical-backup.json)
- [实验账本](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/INDEX.md)

## 启动方式

复制已有请求到 `v2/requests/<experiment_id>.json`，文件名与内部 experiment_id 一致。一次 push 新增一个请求，不覆盖历史请求。默认使用 plan_only 检查矩阵；只有明确填 execute 才会调度重型回放。可在主分支通过 workflow_dispatch 重跑旧请求，新的 run_id/attempt 独立保留。P0 的三个执行器来自冻结的 v1 配方，各自有固定案例集。未知候选或不一致的参数被拒绝。B/C 尚未通过资格验证，应拒绝执行请求。

计划与回执作为 Actions 产物，归档器定期将可公开的小型证据追加到 evidence/v2。计划完整性通过与算法非回归通过是不同状态。运行计划校验不访问数据源。

## 查询

账本 `v2-ledger/index.json` 按 Run ID、Attempt 和 Artifact ID 检索。具体作业及步骤状态位于 `runs/<run_id>/attempt-<attempt>.json`。每个产物的 `artifacts/<artifact_id>/manifest.json` 含原始摘要、到期信息、归档状态、紧凑证据文件的哈希与字节数。无产物、超过预算、校验失败或到期都会留痕。归档只读取定名的指标、参数、诊断和版本证据，原始文件及非白名单内容不进入公共 Git。由于 Actions 不保证长期保留完整数据，索引中 live 标记与永久保存的精简文件分别解释。

## 验收

```bash
python3 -m unittest discover -s v2/tests -v
python3 v2/resolve.py --request v2/requests/V2-P0-PLAN-A.json --out /tmp/resolved-plan.json
```

P0 支持按数据集选择完整冻结配方。进一步拆分构建、回放与评价脚本，移除数据集相关源码生成器，新增地图融合配置，以及实际候选 checkout 参数化属于 P1/P2。禁止仅改请求中的 SHA 就声称候选已执行。

也可用脚本快速查找，参数为证据分支检出的账本目录。

```bash
python3 v2/query.py /path/to/evidence/v2-ledger 'Campus07' --details
python3 v2/query.py /path/to/evidence/v2-ledger 'Run14' --status failure
```

每次 dispatch 的计划、回执使用 attempt 后缀。旧 v1 执行器自身的产物名未参数化，原有 run 上重试如遇上传冲突将失败并归档，推荐新增 ID 重新执行。回执不会用其他 attempt 的产物充当当轮结果。

Run14 的 `v2-map-recovery` 产物保存 90 天。周检在剩余期限不足 21 天时，从已验证的最近恢复包续存，校验每个原始 ZIP 的摘要。首次建立备份或最近包不可用时尝试原始 Artifact。归档和续存不写入公共 Git 中的地图或轨迹。若 Actions 的所有可用副本或定时任务失效，可以从私有备份按摘要恢复。

## P1-06 数据独立层

参见 [数据层契约](data/README.md)。P1-06-A 独立运行 provider 和 normalizer，不构建融合算法；后续 B 再接入实际融合 consumer。


- [V2-06-B1 native runner](runner/README.md)：独立数据包 consumer、runner-local CAS 和非特权 replay；RTK/MSN 原速真实验收待运行结果。i2Nav 及跨运行存储随后单独验证。

