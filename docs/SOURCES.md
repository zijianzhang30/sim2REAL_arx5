# 来源和版本

真机宿主和多方法适配集成在本仓 main 上。原工作台的接口沿用相对路径，在 station/ 下执行上游操作命令。

| 上游分支 | 快照 | 采用范围 |
|---|---|---|
| [aspire-real-system2](https://github.com/zijianzhang30/GPT6-ARX5/tree/2905ec240a63c59e4c8f9994215cb02d344f8cb6) | `2905ec240a63c59e4c8f9994215cb02d344f8cb6` | 原始 MCP 入口，L3-04 任务迁移 |
| [experiments/real-pyrua-lean](https://github.com/zijianzhang30/GPT6-ARX5/tree/1058db20bc0a08df8772b553528a3f93d5675ce9) | `1058db20bc0a08df8772b553528a3f93d5675ce9` | PyRUA-Lean 实机适配、单轮入口、测试与依赖 |
| [real-robot-experiments](https://github.com/zijianzhang30/GPT6-ARX5/tree/8772080aee108143698e024d686dde93af34ba51) | `8772080aee108143698e024d686dde93af34ba51` | 工作站、设备、原生控制、监督宿主、任务、ASPIRE 后续扩展和原有回归测试 |

后继工作台保留 ASPIRE，增加了物理臂交接和操控台修订，同时删除了 PyRUA-Lean 的单独试验入口。新仓从对应分支恢复 PyRUA 运行器，并将它的通用 v2 客户端提取到 `harnesses/review_client.py`。工作站的物理动作判定集中在宿主。回归中针对相机交接测试，显式把模拟执行结束时的反馈设为 None，匹配现场日志的 JSON 格式。

## 原厂与第三方源码

在仓库根目录执行其中一种恢复命令。脚本从上表固定工作站 commit 的 Git 索引恢复 vendor、kdl_local、kdl_parser-noetic-devel 源码及各自的授权文件。若检测到已有依赖目录，会停止并提示复核。重新安装请使用新的干净检出。

```bash
python3 scripts/prepare_station.py
# 或指定已有的、位于固定提交上的源码副本
python3 scripts/prepare_station.py --source /path/to/GPT6-ARX5
```

Linux 的 KDL 动态库、ARX 运动学 Python 扩展、SDK、相机驱动和站点标定要在部署机配置。详见 [SDK 核查](../station/docs/SDK_AUDIT.md)、[笛卡尔部署](../station/docs/R5_CARTESIAN_DEPLOYMENT.md)、[现场流程](../station/skills/arx-r5-tabletop-tasks/references/common-execution.md)。协议解析和模拟宿主测试可直接在开发机运行。历史环境、现场记录和上游文档中的归档链接见[旧工作台说明](../station/README.upstream.md)。

## 7803 仿真版本

7803 是开发服务器。表中路径按工程相对位置登记，运行器的本地绝对路径、私有会话和仿真资产由各自项目管理。后续在另一台机器调试时，可用 [接口源码指纹](7803.sha256) 核对 HexaShell 代理与 SimpleHarness 的观测依赖。

| 部分 | 核对文件 | 迁移判断 |
|---|---|---|
| PyRUA-Lean | `pyrua_lean/src/run_pyrualean_r5.py` | 继续用 Cells。真机选择上表中已经完成监督协议移植的版本。 |
| HexaShell | `llm4robot-three-task-acquisition-20261206/r5_binding.py`、`hexa/hexashell/benches/r5_proxy.py` | 保留 Robot 调用约定，切换真机状态、动作和独立评分。 |
| SimpleHarness | `simpleharness/tools/aligned/llm4robot.py`、`tools/aligned/episode.py`、`simpleharness/real_observations.py` | 复查 Cell 调用形式与只读同步观测。原仿真依赖的深度、特定相机标定和同步动作需逐项验证。 |

将对应上游包的父目录放在 PYTHONPATH，运行 `python -m pytest -q tests/test_7803_contracts.py`，可使用原版代理和真机观测类在模拟宿主上测试。缺少外部源码时这两项会标记为跳过。完整模型循环、提示、隔离执行器由各方法的上游工程提供。

## 工作站迁移差异

原版 `connect_can.sh` 曾把如今左臂的设备接到 can0，与双臂映射冲突。新仓将这个历史快捷入口设为拒绝执行，实际接线按[工作站映射](../station/skills/arx-r5-tabletop-tasks/references/can-mapping.md)和现场人员核验。原先包含持有者 ID 和旧终端信息的两份长日志改为指向固定提交的链接。两处写死旧工作路径的维护脚本从本文件推算工作台目录，恢复脚本会识别不同目录中的同名 worker。

## BiForge 分支

[7803 冻结模板及版本说明](../simulation/README.md)包含本分支实际使用的源码。可运行 `python -m harnesses.biforge.verify` 校验三个冻结清单。[核心包和五个 Skill 的子集指纹](biforge-7803.sha256)在仓库根目录下解析。上表中 SimpleHarness 条目保留为早期接口记录。
