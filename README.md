# sim2REAL_arx5

**L1-04 真机执行接口**　[现场检查、协议和限制](docs/BIFORGE_V5_BENCH.md) · [默认只读检查](biforge-v5-bench)

**五任务仿真适配**　[运行说明、对照条件及只读回放](docs/BIFORGE_V5.md) · [入口](biforge-v5)

**R5 真机标定**　[深度采集、拟合与验收](docs/R5_CALIBRATION.md) · [只读入口](biforge-calibrate)

用同一套 ARX5 工作站比较不同的机器人操作方法。每次由一种方法接管一个回合。实验员在工作站核对物理臂、画面、保持状态和任务初态，回合结束后从三路录像和现场结果独立判分。

**BiForge 分支**　[真机接入和离线导出](docs/BIFORGE.md) · [7803 完整仿真模板](simulation/README.md) · [真机源码](harnesses/biforge)

## 现在能用到哪一步

| 方法 | 真机侧入口 | 已接入的能力 | 尚需现场验证 |
| --- | --- | --- | --- |
| ASPIRE System 2 | [MCP 工具服务](station/tools/aspire_system2_mcp.py) | 任务卡、能力图、三路 RGB、位姿与夹爪复审，含 L2-01 有人值守交接 | 在当前站点配对 MCP 客户端与实际监督宿主 |
| PyRUA-Lean | [单回合 Runner](harnesses/pyrualean/runner.py) | 持久 Python Cell、模型入口、预算、动作回执、首末帧与用量 | 对照新宿主完成现场只读检查及有人监督验收 |
| HexaShell | [R5 Robot 回调](harnesses/hexashell.py) | 对接原版 Robot 的 state、image、look、move_to、gripper | 接入原 Episode、隔离 Cell 和模型循环，验证物理基座坐标 |
| BiForge（原 SimpleHarness） | [单回合 Runner](harnesses/biforge/runner.py) | 共用仿真核心、三路 RGB、隔离 Cell、静态 Skill、人工换臂 | 真机标定、动作复审和物理验收，L3-03 仅预检 |

HexaShell 的完整策略循环由外部仿真工程提供。每种方法保留自己的提示、工具语义和推理流程。BiForge 的八项指令从仿真协议加载。原有各方法共用[物理臂映射](station/workbench_arms.py)和 [v2 复审宿主](station/tools/held_policy_review.py)。

## 从离线检查开始

在仓库根目录使用 Python 3.11+ 和 Git。安装测试依赖会从固定的 PyRUA-Lean 提交取包。下面的命令使用本地临时 socket、生成的 RGB 和模拟执行器。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-test.txt
python -m pytest -q tests station/tests/test_aspire_system2.py
python -m harnesses --help
```

[源码和依赖](docs/SOURCES.md)说明了如何恢复工作站原有 vendor 和 KDL 源码。首次部署请先阅读[设备初始化流程](station/MACHINE_INITIALIZATION_RUNBOOK.md)、[物理臂及通道核对](station/skills/arx-r5-tabletop-tasks/references/can-mapping.md)及[现场执行流程](station/skills/arx-r5-tabletop-tasks/references/common-execution.md)。原工作台的 SDK 构造可能使能并回零。现场人员应按设备实况完成标定、检查工作区和物理急停，保持唯一控制宿主。

[离线回归、完整工作站检查与现场验收](docs/TESTING.md)

## 同一条预检命令

已有对应的、处于监督保持状态的 v2 宿主时，设置本机私有 socket 路径。以下示例选择 L3-04 扫方块和物理左臂。将方法名换成 `aspire`、`pyrualean`、`hexashell` 或 `biforge`，每次使用新目录。

```bash
python -m harnesses preflight biforge \
  --socket "${ARX_REVIEW_SOCKET:?set the local attended host socket}" \
  --task L3-04 --arm left --output runs/L3-04/biforge/check-01
```

预检只发出 `capabilities` 和 `observe`。打开 `preflight.json`、`initial/state.json` 和同一观测的三张 PNG，核对实物、工作臂、基座和相机方向。预检期间一次新观测会更新宿主的 observation_id，须在回合之间独占使用 socket。

| 目录 | 维护范围 |
| --- | --- |
| [station/](station/) | 设备服务、控制与保持、IK、CAN、相机、遥测、安全检查和原有工作台测试 |
| [harnesses/](harnesses/) | 各方法的模型接口、Cell 回调和 v2 客户端 |
| [experiments/](experiments/) | 同布局配对、独立打分与预算统计 |
| [tests/](tests/) | 模拟宿主、真实代理接口兼容性和评测口径回归 |

## 接入与比较

- ASPIRE 的 stdio 入口为 `python -m harnesses aspire --help`。按[系统二部署说明](station/docs/ASPIRE_SYSTEM2_REAL.md)设置工作站、任务和能力。模型运行器从外部连接 MCP。
- PyRUA-Lean 使用 `python -m harnesses pyrualean --help`，按[回合说明](harnesses/pyrualean/README.md)配置模型、预算和输出目录。Cells 依赖锁在[指定提交](harnesses/pyrualean/requirements.txt)。
- HexaShell 和 BiForge 使用[仿真到真机的接口映射](docs/PORTING.md)。BiForge 复用冻结的仿真执行循环，真机端接收白名单请求。
- 对比时按[评测协议](experiments/README.md)登记任务、预算和证据，用 `python -m experiments.compare <episodes.csv>` 汇总已配对的完整回合。

旧工作台目录内的运维命令以 `station/` 为工作目录。旧文档中的板卡编号、宿主路径和视觉参数属于历史配置。现场以当前宿主回读、物理接线、三路 RGB 和操作员确认的工作臂为准。
