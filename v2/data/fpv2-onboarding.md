# FusionPortableV2 数据获取、接入与 benchmark 资格计划

归属：P1 · **V2-06-C**；关联 V2-07 / V2-08 / V2-09。2026-12-20 纳入主计划。
状态：**C1/C2-A/C2-B/C3-A/C3-B-A/C3-B-B-R/C3-C 已通过各自工程审查；C3-D1 坐标诊断、C3-D2 新序列完整获取与索引通过；C4-A payload 语义审查通过；C4-B 规范化与候选 LIO 验证已启动；尚未注册可执行 benchmark。**

## 1. 已知来源和证据

- 用户已通过 Google Drive + rclone 方式将访问配置加入本仓库 Actions Secrets。用户已确认的 Secret 名 GOOGLEDRIVE_RCLONE_CONFIG、rclone remote gdrive 作为 C1-R 实际接口；授权范围与目标根目录由运行时检查逐项核对；仓库文档不保存凭据内容、OAuth token 或私有共享链接。数据发布目录已知为 FusionPortableV2_dataset_release，历史枚举传感器压缩包以及 traj、map；实际目录、文件数及每个 sequence 归属以新认证清单为准。
- [历史 FPV2-A-R1](https://github.com/maizifei/slam-cloud-lab/actions/runs/50457712093)：直接小文件探测成功，不代表传感器包完整下载。
- [历史 FPV2-B](https://github.com/maizifei/slam-cloud-lab/actions/runs/50458468006)、[FPV2-B-R1](https://github.com/maizifei/slam-cloud-lab/actions/runs/50459567502)：大文件下载/分段读取失败（旧访问路径有配额限制）。不能将列目录或部分字节当作完成。
- [历史 FPV2-B-R2](https://github.com/maizifei/slam-cloud-lab/actions/runs/50465329270)：参考与公开标定元数据探测成功，[原始元数据产物](https://github.com/maizifei/slam-cloud-lab/actions/runs/50465329270/artifacts/17300318717)；[账本 manifest](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17300318717/manifest.json) 记录摘要及到期，原始内容未抽取（no_allowed_members），下一次按权限与校验和恢复并提取必要的非敏感元数据。
- 新 rclone 路径的真实 Actions 认证、完整读取、消息格式、可用 GNSS/航向、参考精度和地图独立性均需单独验证。不得把用户完成 Secret 设置等同于已具备 benchmark 资格。

## 2. 任务表（每项独立 Run/Attempt 和验收记录）

| 子任务 | 工作内容 | 验收与交付物 | 当前状态 |
|---|---|---|---|
| V2-P1-06-C0 | 授权准备 | 用户已完成 Actions Secret 配置；不复制或读取明文 | 用户确认完成 |
| V2-P1-06-C1 | rclone Google Drive 获取资格 | 核对 Secret 名与 remote；只读认证枚举、下载小文件、实际完整下载一个合适的小型传感器包；源锁、大小/摘要、压缩包完整性；无算法构建 | 通过（C1-R3-R 同序列归档与参考完整校验） |
| V2-P1-06-C2 | 场景、存储格式和语义调查 | 真实包 topic/type/count、时间轴、标定、GNSS/地图及独立参考资格；逐场景能力清单，选定 smoke 和 full sequence；必要时补齐参考文件 | C2-A/C2-B 通过真实 payload/标定/语义审查；独立参考及 map 仍待资格 |
| V2-P1-06-C3 | 通用获取插件与 FPV2 数据适配 | Google Drive provider 与 FPV2 normalizer 独立接入 v2/data；归一化、精确验证、冷/热恢复、隔离与注册契约；回归三套旧数据源 | C3-A 归一化/隔离通过；C3-B-B-R 三臂原速精确接收及运行门槛通过；C3-C 条件参考/GNSS 审查完成但无融合资格；C3-D 两个独立 job 已提交 |
| V2-P1-06-C4 | 统一 runner 原速回放资格 | 30–120 s 可解释 smoke，再完整合格序列 1×；冻结 LIO-only 和符合能力的 A；独立 evaluator、有效轨迹、计数/关联及指标、归档 | 待 C3 通过 |
| V2-07 / 08 | 地图定位 B、三源融合 C 资格 | 经独立地图验证才接入 B；C 还需 GNSS、明确地图–ENU 注册、初始化和切换门控；不可用则明确跳过 | 条件任务 |
| V2-09 | 正式跨数据集 benchmark | 合格场景注册、按能力产生矩阵、相同输入配对、留出评测集、独立参考和重复性证据；不自动晋升 | 待执行 |

顺序 C1→C2→C3→C4；先收口已在运行的 B2。轻量 C1/C2 与不依赖 FPV2 的 V2-07 可独立并行。C3/C4 在通用数据和 runner 契约通过后实施。FPV2 不作为原三数据集 P1 收口或原地图链路的强制依赖；其自身资格必须独立通过。后续以新增唯一请求 ID 自动触发，不覆盖旧请求，不在本次计划提交启动计算。

## 3. 数据获取与适配隔离

```
Actions Secrets (runtime only)
  -> provider: Google Drive / rclone (read-only)
  -> source receipt + locked raw payload
  -> FPV2 normalizer (no credentials, no algorithm YAML)
  -> verified bundle + contract_key
       sensors/ + calibration -> common runner / frozen LIO & HF
       map input (qualified only) -> map consumer (V2-07/08)
       reference/ -> isolated evaluator (after replay)
  -> compact evidence + independent qualification status
```

### C1：认证获取和存储边界

- 只在数据获取 job 内使用现有 Secret 临时生成 rclone 配置（权限 0600、退出清理）；禁止打印配置/授权响应、禁止上传 credential 文件、禁止列举无关目录、禁止写入/删除/同步 Drive 内容。核对 remote 与实际目标目录后，只读枚举目标数据集；不改变已有 Secrets，不引入付费服务。
- 先小型 reference/calibration，再依据清单选择尺寸在 runner 容量和下载预算内的最小适用传感器归档。单归档完整读取、校验 size、供应端可信摘要（若提供）及本地 SHA256，逐成员/CRC 或相应归档校验；仅 range/列表成功不是通过。若需多个分卷，完整校验所需全部分卷后才可作为 sequence。通过一次真实冷下载才冻结 source spec。云盘限额、超时、空间不足采用有限重试和明确失败，不盲目重下全部序列。
- source-receipt.json 保存 provider 类型、非敏感对象标识/逻辑相对路径、尺寸、摘要、版本/修改信息（如可用）、获取模式、耗时和失败诊断；不保存 token、个人私有文件夹链接或精确凭据信息。完整原包/标准化包只在受控 runner 或已获授权的恢复机制内使用，不将数据镜像到公开 Git。

### C2：实际数据契约和场景能力

- 调查真实归档结构与 bag/container/message 版本（ROS1/ROS2、MCAP 等以检查为准）；话题、类型、消息数、频率、缺帧及持续时间；LiDAR 型号、每点时间、帧起/末语义；IMU 单位/轴向/重力 convention、时钟来源和同步；传感器外参、GNSS 天线杆臂与位姿参考点。
- GNSS：实际 topic、位置/状态/精度、时间与 ENU 原点，覆盖率及退化段；是否存在独立双天线航向或可验证运动定航分别登记，不从数据集名称或轨迹文件推定，缺失时不得伪造 fix/covariance/yaw。
- 地图与真值：检查 map、traj 及标定的实际来源、坐标系、时间范围、精度与独立性；GNSS 输入与 reference 区分，依赖同一 GNSS 的参考须标记 conditional，不能称独立 GT；真值不能用于估计器初始化/在线校准/调参泄漏。B/C 的先验地图来自独立采集或严格留出建图序列并记录地图生成版本/hash、坐标系、配准变换及独立注册依据，不将当前查询序列重建地图冒充独立 prior。
- 输出逐 sequence 的 inventory、时间语义和 calibration、capability/qualification 表（可用 / 不可用 / 未证实及原因），指定不同场景的开发集、资格验证集与留出候选；真实证据不足的字段保持 unknown。

### C3：复用现有契约而非新建专用算法分支

- 新增/扩展通用 Google Drive rclone provider（可与 OneDrive provider 共享 rclone 运行、回执、安全校验辅助层，但各自保留 provider/source-lock 策略），不在 HF/Super-LIO、融合 YAML 或 benchmark 中写 Drive 下载逻辑。provider 只负责 acquire(spec)，normalizer 只接收本地 raw 及 source receipt。新增同格式场景应仅增加已验证 source spec/registry 和请求；新来源或新格式按插件扩展。
- 遵守 [数据层契约](README.md)：plan/acquire/recover-check/normalize/verify；现有传感器 schema、标定和角色映射；只含 sensor topics 的 ROS2 bundle、独立 reference/、calibration.json、conversion.json、source-receipt.json、bundle-manifest.json；现有 runner 只读 sensor/calibration view。独立 map input 是 V2-07/08 单独扩展的有版本输入，不能将 reference 目录挂载给 consumer。
- contract_key 锁定源清单与摘要、normalizer 版本/依赖及语义/标定配置，不绑定估计器 SHA；校验全部 payload SHA256 和实际 topic/type/count、时间戳/内容摘要、传感器范围、参考边界，实际失败先阻止回放。验证同一契约的 cold normalize 与 warm recover，恢复包逐文件一致；若重转换的容器字节非确定，则另按精确消息/时间戳摘要验证逻辑等价，不声称字节一致。跨 Run 恢复遵守 B2 的授权、容量及有效期限制；缺失时可在数据层冷重建而非由算法 job 获取，避免挤出旧缓存。
- 测试：未知来源/序列、缺少或错误凭据、错误 remote/来源、摘要错误、坏包、缺少 topic/时间标定以及 reference 泄漏均 fail closed；三旧数据源 registry、CLI、runner 契约回归必须通过。C1/C2 未满足前不写 executable catalog，C3 仅登记通过数据层资格的场景；融合执行资格仍由 C4/V2-07/08 管理。

## 4. 算法评测使用与配对关系

| track | 准入条件（逐 sequence） | 最早执行阶段 |
|---|---|---|
| LIO-only | IMU+LiDAR 时间、外参、消息解码及独立/明确受限的评价参考已验证 | C4 |
| A · LIO+GNSS+HF | LIO 条件 + 合格 GNSS 观测、明确杆臂/坐标/质量和航向初始化方式；独立评价 | C4 |
| B · LIO+地图定位+HF | LIO 条件 + 先验地图/初值/地图定位观测、地图位置参考，明确禁用 GNSS | V2-07/08 |
| C · LIO+地图定位+GNSS+HF | A+B 条件同时满足，可信的地图–ENU 注册、两类绝对观测的时空及质量契约 | V2-08/09 |

若某 track 无合格序列，则计划阶段拒绝/显式 skip，而不是用真值替代缺失观测。参考缺失/非独立可用于标注过的工程回放诊断，但不能冒充正式独立精度 benchmark。C4 优先使用同一冻结 LIO、同一原速标准化输入、固定算法版本和配置，先 smoke 检查启动、覆盖率、时间/TF、计数、实际因子关联与可计算轨迹，再单个合格完整序列；若 GNSS 不符合资格则 A 不执行。后续以 capability-driven matrix 对相同序列做 LIO-only 与 A/B/C 合格子集的配对消融，非共同场景分开列示，不强行做跨配置排名。地图–ENU 注册必须独立并锁定；初值策略和对齐自由度按 track 预先固定，不使用评价 GT 优化融合。

指标按参考范围、参考点和预定对齐规则报告：轨迹覆盖、ATE/RPE、水平/垂直误差、航向（仅合法参考）、退化漂移及恢复/跳变、健康状态、因子计数/拒绝/时延、回放耗时和资源。保留 1× 基线，使用重复运行估计波动再做精度比较。单轮运行成功不代表精度改善、候选晋升或产品验收。

## 5. 实验持久化与快速定位

每个 C1–C4 和后续评测以独立 experiment ID、Run ID、Attempt、代码 SHA、provider/normalizer 版本、source lock、contract_key、runner/binary/config、有效观测配置及回放倍率关联。C1/C2 归档脱敏 inventory、source-receipt、qualification 与 calibration 语义；C3 归档 bundle manifest、conversion/verify、恢复及隔离回执；C4 归档可执行计划、实际执行回执、指标/诊断及门控判定。必要时先扩展现有紧凑证据白名单（不自动泄露大文件、私有路径或原始参考）；无产物、失败、到期/不可恢复均显式记录。用 [实验账本](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/INDEX.md) 与现有 query.py 按 experiment ID / sequence / Run 筛选；后续每次验收回填主计划及本表证据链接。原始包仅记录可恢复来源、摘要和可用期限，不声称 GitHub Actions 永久保存全部数据。

本次变更只规划任务：不修改算法、运行器、workflow、数据注册表、现有请求和 Secrets，不启动重型下载/回放，不自动晋升任何配置。


### C1 首次执行（2026-12-21）

[Run 50708105875](https://github.com/maizifei/slam-cloud-lab/actions/runs/50708105875) 预检及 rclone 安装成功，真实探测在 Secret 读取阶段停止；[脱敏回执](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17399048195/files/source-receipt.json) 表明 `expected RCLONE_CONFIG Secret not present`。没有访问 Google Drive，未下载文件。需要实际 Secret 名称及 remote 名称（不提供值）后才能提交 C1-R。新 workflow 状态已纳入自动 evidence ledger。


### C1-R 配置修正（2026-12-21）

用户确认 `GOOGLEDRIVE_RCLONE_CONFIG` / `gdrive`。纠正首次 C1 的错误 Secret 绑定，新增 [独立 C1-R 请求](fpv2/c1-retry.json)，原请求和失败证据不变。认证、枚举、完整下载和归档校验仍按原门槛执行；不修改 Secret 内容，不记录凭据，不注册可执行数据集。

[Run 50709820887](https://github.com/maizifei/slam-cloud-lab/actions/runs/50709820887) 已自动启动；测试通过，实际获取待验收。


### C1-R2 目录诊断

[Run 50709820887](https://github.com/maizifei/slam-cloud-lab/actions/runs/50709820887) 的实际结果 `auth_pass=true`，但 release structure not verified；没有下载文件。[C1-R2](fpv2/c1-r2-request.json) 在结构门控前记录限定目录脱敏 inventory；仅在用户确认范围的 root fingerprint 匹配时尝试根范围，识别唯一 traj/map release 父目录及安全相对路径。数据语义、完整 archive 及 source lock 门槛保持不变。

[C1-R2 Run 50710116796](https://github.com/maizifei/slam-cloud-lab/actions/runs/50710116796) 已自动排队，本地 4 项测试通过。


### V2-06-C1-R3 真实目录与固定同序列下载（2026-12-21）

[C1-R2 Run 50710116796](https://github.com/maizifei/slam-cloud-lab/actions/runs/50710116796) 认证成功（auth_pass=true，scoped_root_fingerprint_matches=true，listing_scope=named_release）。[已持久化 inventory](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17400430816/files/inventory.json) 共 481 项；[回执](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17400430816/files/source-receipt.json) 的失败为 no full sensor archive within budget：旧逻辑错误地将 groundtruth 作为完整发布目录，原始传感器归档实际在其同级 sensor_data/，参考在 groundtruth/traj/，地图在 groundtruth/map/。不是认证失败、归档过大或下载失败；此前未开始完整下载。

C1-R3 新增独立固定请求，基于真实清单选最小的完整 raw sensor archive 与同序列参考，排除 KITTI360 格式、地图与不匹配参考。

| 角色 | 相对路径 | bytes | remote MD5 |
|---|---|---:|---|
| raw sensor | `sensor_data/ugv_parking02.7z` | 1969161129 | `194c3d0896f276be5689dc200c5268e8` |
| reference | `groundtruth/traj/ugv_parking02.txt` | 264551 | `016c9a22b2599be80d03ecc57cda6420` |

先验证目录、同序列、锁定 size/MD5 和预算，再完整下载两文件、逐文件 size/MD5/SHA256、7z t 完整性验证，只持久化脱敏 inventory/source receipt；不保留原始包、不注册 executable catalog、不改变已有数据层或算法。C2 必须单独检查真实内容、时间语义及参考独立性，C3 才进行 provider/normalizer 集成。当前 C1 尚未通过。

- [独立请求](fpv2/c1-r3-request.json)。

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

- C2-A [固定请求](fpv2/c2a-request.json) 与 [调查程序](fpv2/inspect_source.py)；9 项本地契约/合成索引测试及 Python、workflow YAML/shell 语法通过。真实包结构尚待运行结果。自动 evidence workflow 已加入 FPV2 format discovery。

- [V2-P1-06-C2-A 自动运行](https://github.com/maizifei/slam-cloud-lab/actions/runs/50712608416)（提交 `92fc44dd428423bb0375b724825d3505d8ca7fab`），实际格式调查结果待验收。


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

C2-B [固定请求](fpv2/c2b-request.json) 锁定 C2-A 实际 bag SHA、四个已验证文件、13 个关键 topic 类型/count/MD5，以及官方 UGV 标定目录 README/body_imu/ouster00/ouster00_imu/3dm_imu 五个 Drive 文件的 inventory size+MD5。在独立 data job 对 ROS1 chunk 实际消息按内嵌 message definition 解码（保留 MD5/definition digest、字段/枚举），验证真实消息数量；记录 header 时间倒序/重复、record-header ns 差、跨 IMU/LiDAR 最近邻时间差；点云布局与每帧最多64个确定性抽样点时间字段统计（单位和 scan-end 仍需确认）；IMU 向量和协方差；NavSatFix 状态与协方差、fix_info、INS dual/heading/status、左右 fix 时间及有限坐标的 ECEF 距离诊断（非标定杆臂或实测航向）；/tf_static 边及变换一致性，标定 YAML 结构；参考与 INS odom 的时间匹配和未注册坐标差只作诊断。所有资格在人工/后续证据确认前保持候选、不晋升、不登记 executable catalog。原始包、解包、GT 轨迹、Secrets 不上传；compact qualification/bag_audit/resolved-plan 归档。14 项本地契约/合成消息测试、Python 与 YAML/shell 语法通过，真实 payload 待运行。

后续 C2-C 视本轮数据决定独立参考和 prior map track：官方 ugv_transition00/01 使用 laser tracker 的 3-DoF 参考，属于 GNSS-denied 候选，原始包分别约 14.78/11.46 GB，超过当前获取预算；不得直接扩大 runner 磁盘或冒充同序列独立真值，需独立 source lock/磁盘预算评估、覆盖与 GNSS 观测核验。其他场景按 capability-driven admission 处理。C3 provider/normalizer 和 C4 算法回放仅在各自数据语义确认后推进。

- [V2-P1-06-C2-B 自动运行 50715715882](https://github.com/maizifei/slam-cloud-lab/actions/runs/50715715882)（提交 `b9bb3244ebd95582f58990ba11dbb68715f0e5da`）；[P0 CI](https://github.com/maizifei/slam-cloud-lab/actions/runs/50715715821) 通过，真实 payload 调查仍待验收。

## C2-B 验收与 C3-A 候选转换
C2-B 真实数据语义审计通过。证据：[qualification](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17401978354/files/qualification.json)、[bag_audit](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17401978354/files/bag_audit.json)。组织化点云 OS1-128、1024×128、48 B/point，t 为 uint32，抽样帧内跨度约 99.90 ms（按 ns 解释）；仍须确认 FPV2 实际 header 原点。左 99 fixed / 61 float；右 160 float；NavSatFix.status=0 无法区分；左右 header 最近邻差平均 78.7 ms，不假定同步双天线。INS reference 2424 个时间匹配（最大 242 ns），坐标及 body frame 待注册，不作为独立 GNSS 真值。静态 TF ouster00 → ouster00_imu 平移 (0.006253,-0.011775,0.007645) m，旋转 identity；算法所需 T_I_L 方向依后续消费者契约明确。
C3-A [锁定请求](fpv2/c3a-request.json) 使用 C2-B 真实 SHA 锁定全部 9 文件；[通用 gdrive provider](plugins/gdrive.py) 按明确目录及 path/size/MD5/SHA256 获取，禁止个人盘枚举；[候选 normalizer](fpv2/normalize_candidate.py) 对 4 streams 保留原始 record/header stamp、frame_id、字段及点云 bytes/IMU cov，ROS1 seq 不存在 ROS2 对应字段；落盘反序列化后的按 topic 有序语义哈希必须等同于原始 ROS1。仅 runner-local CAS、只读 sensor view 和条件性参考隔离；不复制 GNSS/INS 输出/GT 至 sensor bag、未生成算法配置、不晋升。旧 catalog 及 legacy contract key 不动。C3-B 在真实通过后对时间域/帧/外参及 Super-LIO Ouster 支持试验，评估正式 registry 的版本化 selective key；C3-C GNSS quality join 和坐标/时间/杆臂验证。C4 按 capability admission 做原速算法评测。

- [V2-P1-06-C3-A 自动运行 50719845532](https://github.com/maizifei/slam-cloud-lab/actions/runs/50719845532)（提交 `79dd2dedd5cd4adbd7888323bf533fe11d979031`）；[P0 CI 50719845550](https://github.com/maizifei/slam-cloud-lab/actions/runs/50719845550) 通过，[ledger reconcile 50719845572](https://github.com/maizifei/slam-cloud-lab/actions/runs/50719845572) 已启动。真实候选转换、反序列化和隔离验收待结果。本地候选 2 tests passed / 1 ROS2 test deferred to Jazzy，地图 4 tests 和 logical SQLite 1 test passed，workflow shell/YAML 解析通过。

## C3-A 实际通过；C3-B-A 消费者前置诊断（2026-12-21）
[C3-A 50719845532](https://github.com/maizifei/slam-cloud-lab/actions/runs/50719845532) 消息准确转换 64063，4 路 ROS1/ROS2 ordered semantic digests 完全相等；[永久证据](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17403877398/files/qualification.json)。cold publish/warm restore 及 reference isolation 通过；不等于融合资格。
C3-B-A [locked request](fpv2/c3b-request.json) 与 [consumer audit](fpv2/consumer_audit.py) 在同一 C3-A 契约内容重建的隔离 view 上运行，要求全量 4 路 semantic hashes 与成功历史一致，不使用 raw/GT/INS online。固定 Super-LIO 源版本 c13c5de2b7c714f1a7242fb9867d41a9ead53c74 对照，Ouster type=7，注册字段 x/y/z/intensity/t/range，t 为 ns；算法取 header + t，采用最后 accepted 点的 offset 作为 end_time 而非最大值。以原生 NTU 配置的 stride3、2m<range<150m 全 800 帧诊断此差异；记录原始点时间范围、accepted 非单调/晚于 end 的点数量、header 与 record 时间差、候选 start/end header 下 IMU 前后覆盖。不能根据 record 时间 alone 推断硬同步或 header 原点。静态 TF 及官方 YAML 同向 T_L_I，消费者 p_I=R_I_L*p_L+t_I_L，需使用逆变换；当前候选 t_I_L=(-0.006253,0.011775,-0.007645)m，R=I。C3-B-B 再据实际证据做最小前端适配与原速回放；不提前启用 GNSS 或 catalog，INS 仅为 conditional reference。

- [V2-P1-06-C3-B-A 50722080851](https://github.com/maizifei/slam-cloud-lab/actions/runs/50722080851) 已自动触发（提交 `7d61490881bda74c28f11b74ea03b2123e94a4b2`），[P0 CI 50722080854](https://github.com/maizifei/slam-cloud-lab/actions/runs/50722080854) 通过，[ledger reconcile 50722080845](https://github.com/maizifei/slam-cloud-lab/actions/runs/50722080845) 已启动。3 项本地 consumer tests passed，Python/YAML/shell syntax checks passed；真实 800 帧验证仍待结果，未进入算法回放。与 A1-F-R2 并行。

### 2026-12-21 · C3-B-B-R 与 C3-C

- [C3-B-B-R](https://github.com/maizifei/slam-cloud-lab/actions/runs/50739378558) 三种 Ouster scan timing policy 的实际订阅回调完整一致：800 LiDAR/7999 IMU；轨迹 791/790/790，三臂 runtime pass。仅为 LIO 回放运输及运行资格；header origin、参考 frame、独立性及精度均未验收。
- [C3-C 请求](fpv2/c3c-request.json) 复用精确锁定的三个 Actions ZIP；不再构建或重放；使用现有 rclone provider 获取原始锁定输入，独立审查左右天线原始 fix 与 headerless fix_info 记录关联、状态/协方差/时间覆盖及杆臂线索，禁止以 fused nav/heading 替代原始 GNSS。仅离线比较条件 INS 参考：共同 10Hz 插值，前 20s rigid no-scale fit，后段残差与 5s 位移模长差；秩不足拒绝，不据此宣布精度提升或晋升。
- 详细结果与门控见 [主计划](../PLAN.md)；C4/A、B、C 正式 benchmark 仍需各自能力资格。

- [C3-C 自动运行 50748150175](https://github.com/maizifei/slam-cloud-lab/actions/runs/50748150175)，提交 `b3d49539bb8c2da68932916dc7222c727218ee81`。与原地图链路 A1-D1 并行，互不阻塞。

### 2026-12-21 · C3-C 实验结果与 C3-D
- [C3-C](https://github.com/maizifei/slam-cloud-lab/actions/runs/50748150175) [compact 17414199576](https://github.com/maizifei/slam-cloud-lab/actions/runs/50748150175/artifacts/17414199576) 两天线各160相互唯一关联，fixed 99/0、float 61/160、左固定最大间隔12.497s；无已证实杆臂、独立 heading 或独立参考。三时间策略公共留出条件位置 RMS 5.244/10.754/2.542m，5s 位移模长 RMS .883/1.162/1.492m，排序不同。2424 参考时间戳与原始 INS nearest ≤119ns，但 raw INS 未确认坐标单位的数值残差不是米制精度。
- [C3-D 固定请求](fpv2/c3d-request.json)：D1 对锁定 parking02 原始数据做 GNSS 邻近物理验证 LLH/ECEF 候选及 ENU 诊断；D2 对更适合独立参考的 ugv_transition01 候选做明确预算下的完整获取、源锁及 bag 索引审查。前次 runner 约 89GiB free，不更换机器；实际不满足存储保留量和解包预算则停止。两个 job 独立，均不运行估计器、不自动注册、不使用 reference 做算法输入。C4 仍按实际数据/时间、标定及参考资格推进。

- [C3-D 自动运行 50751505896](https://github.com/maizifei/slam-cloud-lab/actions/runs/50751505896)，提交 `240c3ce1c07754017ff949bcbadabd5811568e85`；两个并行 job：parking/D1 和 transition/D2。[P0 CI](https://github.com/maizifei/slam-cloud-lab/actions/runs/50751505389) 已通过。下一轮结果决定是否进入 C4 或继续做缺失的时间/地图/参考数据语义审查。

- [C3-D1 parking job](https://github.com/maizifei/slam-cloud-lab/actions/runs/50751505896/job/156609277039) 在本轮推进中已成功，[compact 17416831345](https://github.com/maizifei/slam-cloud-lab/actions/runs/50751505896/artifacts/17416831345) SHA256 c902546b59df42bb785ad5d60969c75f812882907928efb90afd44500e5666cf verified。唯一物理候选 `x_lon_y_lat_z_alt`：两天线各160 header pairs，nav-to-antenna distance P95 1.808/2.250m，frame 3dm_nav_wgs84 child 3dm_nav；WGS84→ECEF→ENU 后 path 241.544m，前20s位置残差 RMS .06947m、留出 RMS .12366m/P95 .17573m/max .18293m、5s位移模长 RMS .15032m。此前 raw INS 13.307 数值残差不可解释为米，已纠正；新结果支持 reference 和 fused INS 同源/紧密关联的诊断，不构成独立 GT 证明，不能当 GNSS 杆臂估计；GPS YAML 仅 frame_id/gps_topic/hz/type/vel_topic，无杆臂。C3-D2 transition 正在获取/审查；不改变 executable catalog、算法、GNSS/HF 或 header origin。


### 2026-12-21 · C3-D2 收口与 C4-A
- [C3-D2 完整证据](https://github.com/maizifei/slam-cloud-lab/actions/runs/50751505896/artifacts/17416832297)：完整获取 ugv_transition01 11.46GB archive、32.65GB ROS1 bag、6245 行参考；LiDAR/IMU 3749/37490 records，约375s，已锁单一 bag SHA。Google Drive provider 与原 parking02 相同，新增序列不需要修改算法。
- [C4-A request](fpv2/c4a-request.json)：从已锁 D2 artifact 获取序列和源锁，原 provider 获取数据、标定候选及 release metadata，按原始 13 topic schema/MD5 与计数逐条读取，输出 bag_audit/gnss_audit/calibration/evaluation/qualification。标定归属、时钟、参考独立性仍须审查，不默认复用 parking02 的配置；不创建 executable entry，不启动 LIO/HF。通过后 C4-B 候选规范化及原速 LIO 对照；仅合格观测及独立参考进入 C4 后续融合 benchmark。

- [C4-A 自动运行 50761433016](https://github.com/maizifei/slam-cloud-lab/actions/runs/50761433016) 已启动，提交 `61e195f857c91525a9b27423ac06dd04710ea2a6`，并行地图 D2。C3-D2 compact 已验证 [durable ledger](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17416832297/manifest.json)。


### C4-A 验收与 C4-B（2026-12-21）

- [C4-A compact](https://github.com/maizifei/slam-cloud-lab/actions/runs/50761433016/artifacts/17421615432) 13 topic schema 全部与 parking 一致，真实 TF 稳定且与 candidate YAML 相符，但 dataset_info.yaml 未确认 transition release assignment；left fixed 30/750，right fixed 0/750，INS/两天线邻近物理检验失败，参考四元数始终相同且位置参考独立性未证。明确仅开放候选 LIO 验证。
- [C4-B request](fpv2/c4b-request.json) 用 source/sequence-specific 锁，原 provider、转换、bundle API；完整 ROS1→ROS2 semantic readback，25GiB normalized output / 8GiB reserve；原始 timestamp、点字段和 IMU payload 不改，private reference 不在消费视图。两种 Ouster time hypothesis 各短窗60s原速 reliable exact callback；不注册 benchmark。不提前决定时间原点，不接入 GNSS/HF。
- 保留 parking 历史合同 key 0fc02b6321014b06c1737cd80517fb7e62213193a134918037d72bffc59c4edd：撤回 C4-A 对其 fingerprinted scanner 文件的可选 capture 修改，transition-specific dispatcher 复用原 wire decoder，新增序列锁独立。实际本地 key 核验通过。

- [C4-B 自动运行 50768548729](https://github.com/maizifei/slam-cloud-lab/actions/runs/50768548729) 已启动，固定提交 `a3cd10463824ae38ce73545e45e783062bf5117d`；P0 CI 已通过。C4-A [durable manifest](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17421615432/manifest.json) 已确认 compact_saved。

### C4-B 工程故障与 C4-B-R（2026-12-21）

- [C4-B 50768548729](https://github.com/maizifei/slam-cloud-lab/actions/runs/50768548729) 冻结 C++ 构建通过；共享 `map_checkpoint` import 路径缺陷导致 prior ZIP 阶段 ModuleNotFoundError，未下载 transition 或启动实际回放。[durable qualification](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17423941257/files/normalization/qualification.json)。不改 rclone 配置、Secret、校验、数据角色或算法。
- [C4-B-R](fpv2/c4b-retry-request.json) 显式 v2 helper import，独立 clean cwd/PYTHONPATH 测试、真实 C4-A artifact SHA/source/wire lock 预检先于编译和大数据获取；失败记录 phase/type。原始 C4-B 请求保留；继续同一 25GiB/8GiB 预算、全量 semantic readback、private reference、两臂60s 1×，只验收 LIO runtime，不确认 header 原点、独立精度、GNSS 或 HF。parking C3-A 历史合同 key 已复核不变。详见 [主计划](../PLAN.md)。

- [C4-B-R 50771119701](https://github.com/maizifei/slam-cloud-lab/actions/runs/50771119701) 已自动调度，提交 `1cfa6a773d4ed2ded816c37855e0bb254d9a5ca1`；[P0 CI 50771119312](https://github.com/maizifei/slam-cloud-lab/actions/runs/50771119312) 已通过。实际数据归一化和回放未验收。

### C4-B-R 验收与 C4-C 全序列（2026-12-21）

- [C4-B-R 50771119701](https://github.com/maizifei/slam-cloud-lab/actions/runs/50771119701) 整包转换、4路源/读回语义哈希、独立只读 view、local CAS冷/热、两臂 600 LiDAR/6000 IMU exact delivery+590 pose/58.896s 均通过。完整源 3749 lidar/37490 Ouster IMU/75200 STIM300/184225 3DM；两个假设相互位置 RMS .114586m、最大 .204147m，非独立精度。 [durable manifest](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17427316052/manifest.json) 已确认 compact_saved。
- [C4-C request](fpv2/c4c-request.json)：复用冻结 key d461bb0908f9ecd4c78941395f1402f66b52834cd23304d5c0df041842b37e92，C4-B-R实际 compact/raw 校验，重建一次、2个全长原速时间假设，精确回调及逐帧时间语义、持久化 full trajectories。仅 evaluator 读取 position-only reference，与 full LIO 做同 numeric timestamp、固定20s no-scale prefix fit 和留出条件比较；坐标单位、frame、lever arm、时钟及独立真值资格尚未确认。不选时间原点、不启用 GNSS/HF、不注册 executable catalog。跨 run 大型数据缓存未增加。parking C3-A key 保持不变。

- [C4-C 50785734316](https://github.com/maizifei/slam-cloud-lab/actions/runs/50785734316) 自动启动，提交 `a460b23f81a4ce71fd5df356233627885e1dcc05`；[P0 CI 50785734727](https://github.com/maizifei/slam-cloud-lab/actions/runs/50785734727) 通过。等待完整 runtime 和条件位置参考证据；新 reference-audit 紧凑日志需验证 durable ledger 成功归档，必要时补录。


### C4-C 结果与 C4-C-R（2026-12-21）

- [C4-C 50785734316](https://github.com/maizifei/slam-cloud-lab/actions/runs/50785734316) 全序列规范化通过，max_end 3749 lidar/37490 IMU exact、3739 pose/373.798s runtime pass；max_start 3747 lidar，仅缺末尾两条，37490 IMU exact、3738 pose/373.698s，runtime gate false；两臂 timing_error_frames=0、正常退出，不证明 header origin。原始 [审查快照](../reviews/20261221-c4-c.json)。未运行参考比较。
- [C4-C-R](fpv2/c4c-retry-request.json) 复用通过的 max_end 真实原始证据，重试 max_start 单臂，原速与门槛不变，增加 bounded reliable ACK wait（10000ms）并在下载前验证选项存在。退出后对 max_end 独立审查私有位置参考，对 retry 通过则追加条件比较；不将参考识别为独立 ATE/RPE，不晋升 GNSS/HF 或 executable catalog。同一 provider、序列 DB 语义和原有三合同保持不变。

- [C4-C-R 50799315428](https://github.com/maizifei/slam-cloud-lab/actions/runs/50799315428) 自动启动（提交 `d0449f27b5a85247584656158be242c85989ea05`）；[P0 CI 50799315154](https://github.com/maizifei/slam-cloud-lab/actions/runs/50799315154) 已通过。实际 ACK 和全长 runtime 待验收。


### C4-C-R 运行资格收口与 C4-D1（2026-12-21）
- [C4-C-R 50799315428](https://github.com/maizifei/slam-cloud-lab/actions/runs/50799315428) 实际全量归一化和 max_start 精确3749/37490回调、3739 poses/373.798s 通过，max_end 采用 C4-C 合格产物，双臂 qualification_pass=true；共同 numeric stamps 3738 residual RMS .174m，非独立精度。工作流失败仅因参考 step shell typo（未进入 Python evaluator）。[审查快照](../reviews/20261221-c4-c-r.json) 与 [ledger](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17439329141/manifest.json) 已持久化。
- [C4-D1 request](fpv2/c4d1-request.json) 只恢复四个锁定 ZIP、精确验证两份全长轨迹和输入回执，再用原 provider 获取 346543B reference，独立 CPU-only evaluator，无大型数据获取、ROS构建、重复回放。固定20s prefix no-scale位置拟合对留出段，40/60s预定敏感性；尚非独立 ATE/RPE，未确认真实坐标单位/参考点/时钟/独立性，不注册 fusion benchmark，不晋升 time policy、GNSS 或 HF。旧工作流 shell typo 已修正。

- [C4-D1 50811530798](https://github.com/maizifei/slam-cloud-lab/actions/runs/50811530798) 已自动启动（固定提交 `19d58cc7b81362c67ff839ff23daf8e08a7e431e`）；P0 CI contracts job 通过。实际参考评价待验收。


### C4-D1 已验收 / C5-A 候选能力准入
- [C4-D1 50811530798](https://github.com/maizifei/slam-cloud-lab/actions/runs/50811530798) 通过：真实参考 6245 rows（1种四元数），2954/3738共同有效10Hz grid，20s fit 后 held-out RMS max_start/max_end .651993/.543551m、5s位移 RMS .187643/.187058m；40s .683080/.647458m、60s .621375/.608975m。均为未注册参考的条件指标，非独立ATE/RPE，不确定 header origin。[快照](../reviews/20261221-c4-d1.json)。
- [C5-A request](fpv2/c5a-request.json)：六个真实 prior compact SHA锁推导 [候选能力登记](fpv2/capability-registry-candidate.json)，停车与 transition LIO runtime 和 conditional reference preview 可用，独立 accuracy 与 A/B/C 均不可用，保留各自合同。通用 [capability_preview.py](capability_preview.py) 支持按profile输出 eligible cases 和缺失能力，仅preview、不自动执行/晋升；后续与 V2-09 对接。无下载原始传感器数据、ROS构建或算法回放。正式 catalog 不变。

- [C5-A 50812432642](https://github.com/maizifei/slam-cloud-lab/actions/runs/50812432642) 已成功完成，固定提交 `e84e2ad6a8d28ab33b0da0853cee30fd598a4b6d`，[durable qualification](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/artifacts/17443245365/files/qualification.json) 两个序列仅 runtime/conditional preview 合格，独立accuracy和A/B/C=0。V2-06-C 候选接入及条件评价阶段收口；明确保留正式融合/独立reference/time origin的阻塞问题，后续待语义证据再推进，不重复消耗大数据回放。
