# 三数据集融合定位评测基座 v1（2026-12-19）

## 阶段边界

本目录是后续 Super-LIO + GNSS + Holistic Fusion 研发的统一入口。三套历史完整运行已验证；本次创建的 **新组合入口** 初始仅做静态和来源检查，完整重放须另行验证。为了不破坏各分支的既有实验，固定历史代码快照，不直接合并互不等价的 estimator/patch。它们共享上游 HF/Super-LIO revision，不等于已经统一了所有适配器、GNSS 策略和参数。保留原工作流、Run14/15 和 FusionPortableV2 独立探测，不将后者纳入已接入三组。

| ID | 原始来源 | 本期锁定的主评测序列 | 参考与边界 | 已有证据 |
| --- | --- | --- | --- | --- |
| rtk-slam | HF Willyzw/rtk-slam-dataset，公开下载，无 Secret | Construction1/2，Stadtgarten1；Stadtgarten2 另在 Run12 轨道 | 官方稀疏控制点 | [RP1-R](https://github.com/maizifei/slam-cloud-lab/actions/runs/50272214737) |
| msn-de | Kaggle lizhipro2025，Campus 三个 split archive | Campus06/07；Open-sky01/02 另有 B3 验证 | 条件 GNSS/INS ENU 天线参考，不是独立真值 | [RP2](https://github.com/maizifei/slam-cloud-lab/actions/runs/50297367483) |
| i2nav-robot | OneDrive OAuth + rclone | Building00 全序列 | ADIS 参考转换至内部 MID360 IMU ENU，初始 20 s 固定对齐 | [D](https://github.com/maizifei/slam-cloud-lab/actions/runs/50497642432)、[E](https://github.com/maizifei/slam-cloud-lab/actions/runs/50501904089) |

机器可读的完整版本、数据指纹、Secret 名称、入口、依赖文件及历史 run/artifact 见 [registry.json](registry.json)。历史结果见 [baselines](baselines/)。原始源代码永久锚定在 registry 的 Git SHA；不同任务不会互相覆盖。此处不长期镜像任何原始传感器包、RTK/GT sidecar 或 OAuth 凭据。

## 数据恢复与适配

### RTK-SLAM
Hugging Face 公开 API 查询锁定 revision 内的 ROS2 DB3 LFS SHA256/size；按序列下载 DB3，校验全部字节和 SHA256。评测仓库 Willyzw/rtk-slam-eval 固定 revision，获取 rtk.txt 与 checkpoints。留出至少 10 GiB，转换阶段按选中 SQLite blob 及余量单独检查；删除原始 DB3/回放数据以节约 runner。使用锁定分支的 experiments/run13e1/prepare.sh、scripts/convert_bag.py、config/rtk_slam、adapter/rtk_hf_adapter 及 RP1 receipts。保留 10 Hz GNSS 原生回调及关联检查；不以轨迹评分替代传感器完整性检查。Stadtgarten2 的终端空点云特殊检查保留在 Run12-R2，不能直接按前三序列处理。

### MSN-DE
Kaggle API 文件级访问，公开请求优先；如需要认证，使用已存在/可选的 KAGGLE_USERNAME、KAGGLE_KEY 两个 Secret（不得输出其值）。Campus 三个 slug 包含 z01..z33 加最终 z00；前 33 卷长度 2,097,152,000 bytes，z00 为 315,842,275 bytes。remote_split.py 校验文件清单、ZIP/ZIP64 central directory、local header 和 CRC；优先 HTTP Range 206，必要时最多保留两完整卷，**不得拼 69.5 GB 全集**。inventory.py 只生成清单及必要校准/RTK/GT sidecars；fetch_selected.py 按选定录制抽取 bag 与 UBX，验证 sidecar hash/CRC，保留至少 12 GiB 磁盘。prepare_input.py 根据真实 ROS1 metadata 在 CustomMsg/native PointCloud2 间选择已验证 decoder；原生扫描时序不得用 GT 合成。06/07 固定转换计数已在 registry 中记录。每组保留 1 Hz GNSS、因果时间关联、完整回调 receipt 和参考假设验证。Open-sky 的旧 split-reader 路径保留在原分支。

### i2Nav-Robot
匿名 HTTP/Playwright 探测、个人快捷方式 /children 不稳定；认证 Graph /shares/.../driveItem 与 expand children 有效，Graph Explorer content 受 CORS 限制。最终在 Actions 用本地 rclone OAuth 授权的配置作为 ONEDRIVE_RCLONE_CONFIG Secret，直接定位分享源的 drive_id 和 root_folder_id，而非用户的“我的文件/快捷方式/i2Nav-Robot”路径。用户明确允许公开该分享链接；**绝不提交 rclone.conf / access token / refresh token / 客户端密码。** Runner 每轮 umask 077、mktemp、退出删除，严禁 set -x、rclone config show 或上传临时文件。若 Secret 过期/授权撤回，重新本地 rclone authorize/config 后只更新同名 Secret。读取 metadata 成功不等于已经验证文件内容。

固定恢复链：完整 ROS2 data cache（hash 验证）→ 未过期同名 full artifact（hash 验证）→ reduced ROS1 cache（转换验证）→ OneDrive 原始清单 GitHub Actions hashFiles 指纹严格比对（该值并非原始文件 SHA256，另记录两者） → 精确 files-from 下载（容量预检和 size 校验）→ ROS1 原始转 reduced → ROS2 normalized bundle 每文件 SHA256。i2nav/recover_manifest.sh、recover_source.sh、prepare_ros2.py 已实际成功。原始 bag 不永久存放；完整 handoff 3 日，缓存会失效/驱逐，不能视为备份。正常恢复无需用户操作，只有 OAuth 授权失效或分享撤销才需要更新 Secret。原始来源及 upstream 版本见 registry。

Building00 记录 248858 IMU、12442 LiDAR、OEM7/F9P 各 1244；只融合 OEM7 1 Hz，F9P保留用于诊断。时间转换含 37 s 时间基差（不是调参估计）；FRD→FLU；参考 ADIS/NED→内部 MID360 IMU/ENU。名义 t_I_L [-0.011,-0.02329,0.04412] m，R_I_L=I；GNSS 杆臂 [-0.010551002630614,0.047601323343889,0.24981447889489145] m，详见唯一真源 converter/contract.json。status=2 不能直接称 RTK Fixed；reported covariance 不代表实际误差。prepare_hf_adapter.py 和 prepare_hf_quality_adapter.py 生成隔离 overlay（不覆盖原适配器），hf_short.py 虽历史命名 short，也支持 full。严格协方差/创新量门控/恢复策略均 opt-in；QR、因果运动定航、原噪声基线保留。官方学术使用约定及 GPLv3 声明见 upstream；引用论文，勿永久重发布数据。

### 下一批 OneDrive 数据
复用 OAuth remote，但不得沿用旧数据集的 drive/root ID 或时间/外参假设。获取新 share 对应真实 driveItem（Graph /shares 或已授权 metadata），建立 JSON provider 对象（provider=onedrive-rclone, remote, drive_id, root_folder_id, public_url 如获准）；将授权 config 仅从同名 Secret 注入 RCLONE_CONFIG_TEXT。运行：
`python3 datasets/onedrive_probe.py provider.json --output report.json --sample relative/small-file.ext`
默认只枚举；显式 sample 限 16 MiB，只记录本地下载内容 SHA256 不保存样本。通用 probe 的规范化指纹**不同于** i2nav/recover_manifest.sh 的历史指纹。固定新 manifest、体积预算、下载白名单、原始/转码数据 hash、校准/时钟/坐标系契约与最小回放门后再纳入 catalog。身份失效时 fail closed，不绕过认证。

## 并行运行

- [Dataset catalog - three source checks](../.github/workflows/dataset-catalog-check.yml)：修改 registry/检查器/三个 wrapper 时自动触发。三源目录/文件 metadata 验证可以并行，不下载整个序列。Pin checkout 后校验真实代码路径。
- [Benchmark - three datasets v1](../.github/workflows/benchmark-three-datasets.yml)：三个可复用工作流并行（内部再独立矩阵：RTK 3 序列、MSN 2 序列、i2nav 4 条 fusion 策略）。允许 workflow_dispatch；后续 Agent 也可只提交/更新 **datasets/run-request.json** 触发，不要求用户手点。初次收口不生成该文件，以免意外启动重型任务。请求文件写入唯一 experiment_id、目的、版本锁定、时间、预期运行范围。
- 新 wrapper 基于成功的 RP1-R、RP2、Access-07-E；所有 checkout 固定 SHA。RTK 用原始 LFS 固定 SHA 与当轮严格 receipt；MSN 同次运行生成 inventory、严格核对 Git 固化的原始 volume/central-directory 清单、核验 CRC/sidecar hash 和固定传感器计数；i2nav 同次运行生成 baseline + 三个候选，再比较，不依赖 D2 过期 artifact。MSN 的历史参考 parity、RTK 的历史 receipt parity 不再依赖过期 Artifact 且**不宣称已复现历史逐字节对等**；当轮四条件完整性门仍强制。新 wrapper 的实际回放尚未执行，须首轮跑完才可标记集成验收。重复运行可能因 GitHub runner 配额/磁盘/外部源变化失败。缓存不能跨不同 ABI/算法源码恢复；原工作流中 Livox SDK/driver 的部分获取仍是 HEAD，记录实际 revision，后续锁定实际版本才可声称完整位级重现。

## 跨数据集算法迭代契约
1. 每次候选设唯一 experiment_id，记录共享策略源码/patch SHA256、upstream revision、各 adapter SHA、参数 diff、数据 manifest/转换 SHA、序列及速度。当前两个 snapshot 不同，三套既有策略也不相同；**不能直接把现有 RTK/MSN Cxx 和 i2nav 质量门控当作同一算法候选。**
2. 新的共享变更先合成一个可审计核心 patch，分别适配两套 snapshot 的传感器边界，验证 1/10Hz 实际触发、座标、杆臂、因果性、IMU/LIO/GNSS receipt 和不读取真值，再更新 registry + wrapper pin。算法运行前所有 dataset source/recipe gate 必须通过。
3. 每个 dataset 在同样源、时间、评估点、对齐、回放速度下独立跑 baseline/candidate，报告 3D/XY/Z RMSE、P95/max（有对应真值才算）、GNSS gap/recovery、拒收/提交、连续性（位置步长与 correction transform 区分）、覆盖率、实际输入计数、耗时资源。分别记录失败类型：源、转换、构建、传输、评测、算法不达标。
4. 各数据集参考类型不同：稀疏控制点、条件参考、稠密参考不可简单合并 RMSE；比较相同数据集内部相对变化及非回归规则。2x i2nav 只筛选，最终 1x 验证，另扩展其他序列。负结果不是运行失败；不得自动升级默认策略。
5. 每轮保留数据指纹、参数、代码 SHA、运行链接与小型汇总 JSON 在 Git，较大日志/轨迹在限期 Artifact；不依赖历史 Artifact 作为新 pipeline 的必要输入。每次 checkout snapshot 由 registry/CI 核实。评测新策略需新增统一实现，不应仅改名模拟跨数据集验证。

## Access-07-E 收口
Baseline 8.210459 m → strict_cov 8.553577 m → innovation 1.283781 m（84.4% RMSE 下降）→ recovery 2.221233 m。创新量门控高程 0.472518 m、终点 3.046458 m，恢复策略最大步长 0.547586 m 且无 >1m，终点 0.269512 m。保留两种候选、原基线不变。记录见 baselines/access-07-e.json，历史 RP1-R/RP2 基线见 baselines/run13.json。下一阶段是通用创新/恢复策略在三个不同参考和观测频率上的因果验证，而非 Building00 单序列调参。

## 历史证据持久化
`dataset-evidence-freeze.yml` 只在本阶段初始化时自动触发，从未到期的原始 run artifact 复制白名单内的汇总指标、OneDrive 原始目录清单/转码契约/校验和、Kaggle 公开 archive 文件清单与 selection，写入 `datasets/evidence/2026-12-19/` 并生成 provenance.json；不提交 raw bag、GT、RTK、UBX、轨迹或 Secret，不强制覆盖 main。后续历史证据追加使用新 checkpoint 路径；完整运行不依赖短期历史 Artifact；MSN 新入口明确要求 Git 中的源清单归档存在，并将新清单逐项比对后才执行。
