# 数据集基础设施：从这里开始

此页是仓库数据集接入、注册、评测的导航入口。发现目录、数据准备凭证、执行资格、历史精度是四类不同信息，**不要通过某个目录中存在配置文件来推断已经注册或可正式评测**。

## 1. 先查现状

以下命令只读取仓库中的目录、锁定来源与已归档的验证凭证，不下载原始数据、不启动算法。

```bash
python -m datasets.status summary --format markdown
python -m datasets.status list --format markdown
python -m datasets.status list --dataset fpv2
python -m datasets.status inspect --dataset msn-de --sequence campus_07
python -m datasets.status list --format json --out /tmp/dataset-status.json
```

`status` 将完整发现目录与已验证 DS4–DS8 凭证按 canonical dataset/sequence ID 对齐。分别显示 discovery track、legacy bundle preparation、实际 native replay、geometry-only 和 GNSS candidate evidence。空项只表示该层尚无可核验凭证，不等于数据不可获得；一条序列可能在多层存在结果。该命令不将数据集局部误差汇总为统一精度，也不授予通用执行资格。

## 2. 目录职责

| 层 | 权威文件 / 入口 | 职责 |
|---|---|---|
| Discovery registry | [catalog/registry.json](catalog/registry.json)、[CATALOG.md](CATALOG.md)、[cli.py](cli.py) | 数据集 ID、序列/alias、来源、历史轨道、固定 provenance；只读索引 |
| Source / provider | [source_probe.py](source_probe.py)、[v2/data/README.md](../v2/data/README.md) | HF、Kaggle、OneDrive、GDrive 等访问预检、精确源锁和现有 provider 封装；metadata 不是 payload verification |
| Legacy recipes / normalizer | [v2/data/catalog.json](../v2/data/catalog.json)、[v2/data/cli.py](../v2/data/cli.py) | 六条既有 bundle recipe；冻结转换 snapshot、来源与 contract key、数据格式适配；不改算法配置 |
| 物理合同 / bundle | [CONTRACTS.md](CONTRACTS.md)、[v2/data/bundle.py](../v2/data/bundle.py)、[asset_contract.py](asset_contract.py) | topic/时间/单位/外参/参考语义、精确 payload hashes、consumer/evaluator 角色 |
| Preparation / receipts | [preparation.py](preparation.py)、[preparation_ds8.py](preparation_ds8.py)、[preparation/](preparation/) | 可复查的真实准备、失败、恢复、隔离及运行收据；归档 compact evidence 与哈希锁 |
| Runtime adapters | [runtime_native.py](runtime_native.py)、[runtime_extension.py](runtime_extension.py)、[asset_geometry.py](asset_geometry.py) | 已审核 native 及 geometry-only 运行适配；i2Nav cold compatibility 是独立 profile/route |
| Reviewed planning / dispatch | [benchmark.py](benchmark.py)、[dispatch_v2.py](dispatch_v2.py)、[requests/](requests/) | 解析 canonical ID、核对已验证资格、形成显式 operation-specific 矩阵；离线计划不启动任务 |
| 历史基线 | [registry.json](registry.json)、[v2/catalog.json](../v2/catalog.json)、[baselines/](baselines/)、[evidence/](evidence/) | 原 V1 及 V2 历史数据与算法绑定、冻结实验/精度证据；新 infrastructure 不覆盖 |

### 既有准备接口

```bash
python -m datasets.cli validate --check-doc
python -m datasets.preparation verify-all
python -m datasets.preparation_ds8 verify
python -m datasets.route --request datasets/requests/DS-2-B-legacy-plan.json --out /tmp/legacy-data-plan.json
```

`datasets.route` 只生成数据准备计划，实际获取、归一化和验证依赖对应审核 workflow 与现有 provider/normalizer。归一化输出以 sensor-only bag、calibration、evaluator-only reference、source/conversion receipt 和 bundle manifest 组成；缓存仅在实际可验证的 runner/storage scope 内有效。

## 3. 接入与注册新数据集

复制 [接入记录模板](templates/DATASET-ONBOARDING.md)，遵循 [ONBOARDING.md](ONBOARDING.md) 和 [CONTRACTS.md](CONTRACTS.md)。

1. **发现和库存**：官方来源、稳定 dataset/sequence ID、来源锁、许可证、资源预算与场景。
2. **物理语义**：独立记录时钟、点时间、IMU 单位、坐标/外参、GNSS 质量/杆臂、reference 独立性、map/query 配对。
3. **准备与隔离**：复用既有 provider，新增必要 normalizer，记录不可变源及转换 snapshot；验证每个 payload、消息类型/数量、真实只读 consumer 和 evaluator 隔离。
4. **注册审核**：补齐真实固定 commit/path/blob provenance，修改发现目录，生成 CATALOG.md 并运行检查。新来源不直接复用其他数据集的标定或执行配置。
5. **运行资格审核**：通过明确 recipe、profile/track、map/query 或 transport、实际 callback/association 与 reference/evaluator 证明；候选不自动晋级。

可先验证 discovery-only draft 的结构和 ID/provenance 冲突，不修改 registry：

```bash
python -m datasets.onboarding_draft --draft datasets/templates/onboarding-draft.example.json
```

该 JSON 样例是完全虚构的测试夹具，**不是实际数据集**，不得直接提交到 catalog。真实草稿应使用 [schema](schemas/onboarding-draft.schema.json) 所示字段并另行提供真实证据。此 dry run 不读取网络或验证源 payload、provenance 内容、物理语义和执行资格；不写任何注册或调度文件。

## 4. 评测时如何选择和提交请求

```bash
python -m datasets.benchmark list
python -m datasets.dispatch_v2 plan --request datasets/requests/DS-9-dispatch.json --out /tmp/ds9-plan.json
```

`benchmark` 保留 DS7 固定路由规划及失败重试的历史视图；当前显式动态 dispatcher 使用 `dispatch_v2`，以已验证 DS8 凭证审核以下限定操作：

- `frozen_native_replay`：五条经过冻结/兼容回放验证的 RTK-SLAM/MSN-DE legacy C00 recipe；仅其已审核 profile 与 transport。
- `i2nav_compat_replay`：Building00 独立 cold compatibility profile，`lio-gnss-hf-i2nav-ds4-cold-compat`；不声称复现不可用的历史 B2 完整 payload/recovery。
- `geometry_smoke`：四条冻结的 map/query 配对；真实只读点云几何消费，不是地图定位或全局重定位算法精度。

离线 plan 仍然不执行。只有明确版本化请求通过 gate 后，对应 Actions 使用其动态矩阵运行并在各 job 重新验明 case/profile/map/receipt；不运行未请求的组合。新的 sequence、参数 profile、map pairing 或任意算法扩展须先通过各自资格与审核。

FPV2 的 GNSS-only 与 MAG4D 的候选 bundle 证据不授予 HF runtime admission；物理时间/标定、参考语义等未闭合限制必须保留。Geometry-only 不授予算法精度或注册资格。所有发现、准备、运行结果都不自动晋级历史正式精度基线。

## 5. 阶段验收（DS9 已收口）

最终请求的 RTK Construction Seq2 原生回放及 i2Nav Building00 兼容回放均通过；未选 geometry 按设计跳过。详见 [DS9 验收记录](DS9.md) 与 [最终证据锁](preparation/DS9/lock.json)。框架进入常规维护阶段，仍只允许已审核的 operation-specific 调度；发现/候选不等于运行准入，历史精度基线不自动晋级。
