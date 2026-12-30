# 数据集接入与注册 SOP

## 数据集粒度
同一数据集只有一个稳定 ID；每个录制序列有一个 canonical ID。历史 alias 只能映射至已验证的唯一序列，不能仅凭文件名猜测。地图可属于独立采集 session，记录 map/query 关系及评测轨道，不等同另一套完整数据集。

## 接入门控
| 阶段 | 必要产出与验收 |
|---|---|
| Discovery | 官方来源、许可、传感器、参考/地图与使用场景；登记 discovered |
| Source | Provider、公开 URL／授权 Secret 名称、精确远程目录、文件实际读取；区分 metadata 与 downloaded content |
| Inventory | 全序列稳定 ID、原始文件清单（大小/hash/版本）、容积预算、场景标签 |
| Contract | topic/type、时间基准与点时间、单位、坐标、外参及来源、GNSS 杆臂、参考独立性、地图 query 独立性 |
| Normalize | 可复现转换版本、源锁、转换收据、标准化数据包、源/目标消息与点语义检查 |
| Qualify | 最小及全量回放、关联/覆盖/连续性、参考与地图评测资格；结果记录强制保留限制 |
| Register | 补充 registry provenance（固定 commit/path/blob SHA）；更新序列状态、各轨道及证据，生成 CATALOG.md，CI 通过后 review |
| Consume | 根据轨道和实际执行 admission 选数据；必须先验证有效 bundle 与算法输入隔离 |

同一 Provider 可复用，但绝不复用其他数据集的 remote 路径、标定、时间偏差或参考假设。GDrive/OneDrive 只向受限目录注入临时配置并清理，不写入凭据。
新数据集无法物理标定时只登记候选，不能通过调参或真值拟合替代独立资格证据。缺少资格不等同失败。

## 首轮提交要求
1. 新增或更新 `catalog/registry.json` 中数据集、序列、source、证据引用与明确限制。
2. 独立提交源锁/契约/转换收据；所有引用均固定不可变 Git commit 与 blob。
3. `python -m datasets.cli render`，`python -m datasets.cli validate --check-doc`，`python -m unittest discover -s datasets/tests -v`。
4. 新接入代码必须从已有 provider/normalizer/recipe 作可追溯封装；避免修改历史代码和运行请求。
5. 只有后续执行资格评审通过，才能更新独立 recipe admission；本阶段统一 registry 只读，不触发重型运行。
