# Three-dataset benchmark v1 checkpoint — 2026-12-19

## 已实际完成
- Access-07-E 50501904089：5/5 jobs success，Building00 2x 创新量候选 1.284m vs baseline 8.210m；恢复候选连续性更好但 2.221m，保留独立候选、不晋升默认。
- 基座提交 e7afae7a4705612001875a83b48702a650c91c02，修正来源指纹 b833062f4678d3cfe00b8537fbe264891229430f。
- 冻结分支 benchmark/frozen-run13-v1 (042ed37914c387ba1b189786db3a2f1afbf44b94)，benchmark/frozen-i2nav-v1 (b2e3378c238f8ba184e7be587a6ad7fe7a1e216f)。
- 来源校验 [50505638248](https://github.com/maizifei/slam-cloud-lab/actions/runs/50505638248)：registry + 三个 pinned checkout/远端 metadata job 全部 success；RTK 四个 DB3 LFS revision/hash/size；MSN 34 个分卷名称/长度；OneDrive 认证清单、原始内容 hash 与历史 cache hashFiles 完全一致。
- 证据归档 [50505638278](https://github.com/maizifei/slam-cloud-lab/actions/runs/50505638278) success，Git commit b3baba5821a6473a8be66b2dde6f20ad5c176f78，11 个允许列表输入文件（192993 bytes，不含 provenance 清单本身）。[证据](evidence/2026-12-19/provenance.json)。不依赖过期 Artifact 读取基线和源锁；MSN fresh inventory 强制验证持久化 volume/member 清单。
- Actions API 确认 benchmark-three-datasets.yml (460502450)、benchmark-v1-rtk-slam.yml (460502456)、benchmark-v1-msn-de.yml (460502455)、benchmark-v1-i2nav.yml (460502453) 均 active。静态 registry/Python/YAML/bash 检查通过。未在本阶段启动 3-source 重型回放；新 wrapper 的 end-to-end 行为须下一轮实际验证。

## OneDrive 来源完整性
初次检查 50505422168 中直接 sha256(file) 与历史 Actions hashFiles(file) 错误比较，检测失败；并非已证实的源文件改动。修正后，原始 source.json SHA256 = 648123c8728825579d1aa56febd3ebf6c3eb063c7af8a83923d3887df3e3021e，历史/current Actions hashFiles = 3af3cc3ac04e672a1c23a774efbac7f23d63586caf69a518a3d19a27122c248f。两者分别与原始 Access-06-A 证据吻合，不重新锁定或放宽检查。
原始共享目录 10 组序列（building00–02、parking00–02、playground00、street00–02），77 个文件/87 条递归条目。Building00 原 bag 38,025,394,101 bytes，8 个序列文件和全局 calibration.yaml（9 个选定对象）；完整 normalized bag 5,088,364,168 bytes，缓存/短期 artifact 不作永久镜像。
三源本次检验是 metadata，不是本轮重新全量下载；既有完整数据下载/转换/回放历史成功证据已固化。后续 OAuth refresh token 如失效，用户授权仍需要更新同一个 Secret，不能承诺永久不失效。

## 下轮启动办法
在主分支写入/更新 datasets/run-request.json（experiment_id、scope、candidate SHA、base SHA、预期参数），自动触发 [三数据集评测](../.github/workflows/benchmark-three-datasets.yml)。本期没有创建启动请求，避免重型预算消耗。首次组合验收先使用锁定 baseline/候选，检查 fresh route 的完整性及资源余量。共享新策略需明确做一套核心 patch、适配 10Hz/1Hz、同步更新快照与 wrapper，并保留三种参考语义；本 checkpoint 不声明三套适配器已同一实现，不自动修改此前 Run13、Run14、Run15 默认。
