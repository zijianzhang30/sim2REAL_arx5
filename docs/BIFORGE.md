# BiForge 真机接入

[仿真源码与入口对照](../simulation/README.md) · [真机实现](../harnesses/biforge) · [工作站准备](../station/MACHINE_INITIALIZATION_RUNBOOK.md)

本分支为另一台机器上的联调准备。以下离线命令不初始化 SDK、不启动模型、不接触硬件。用支持符号链接的 Git 在 Linux 或 macOS 上克隆，使用 Python 3.11+。

```bash
git clone --branch biforge --single-branch https://github.com/zijianzhang30/sim2REAL_arx5.git
cd sim2REAL_arx5
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m harnesses.biforge.verify
python -m harnesses.biforge.template --task L3-02 --skill-mode executable --output runs/nut-template
python -m harnesses biforge --help
```

## 与仿真对齐的范围

- 直接使用冻结的 shared-v1 循环、CodexPlanner、隔离 Cell 协议、R5 图片缩放和裁剪、Skill 加载器。选择 V5 Fast 配置中的 gpt-6.2-sol、high、priority，40 个模型回合、120 次动作提交、4800 秒。现场复审时间计入总预算，宿主可施加更低限制。提交计数和仿真原生步数分别记账。
- 默认 `--skill-mode none`。可选 procedure、physical、recovery、executable、physical_only、recovery_only、helpers_only。静态库有 L1-04、L2-01、L2-02、L3-02、L3-03。其余任务只能用 none。静态 Skill 包含开发经验，未经真机验证。V5 的多轮学习、策略选择与回退代码留在仿真目录，真机回合没有自动训练或读取测试轨迹。
- v2 提供双臂反馈，三路 RGB，归一化开度与下一动作边界。每个模型回合及确认动作后保存新观测。实测夹爪间距缺失时 gap 为 null、grip 为 unknown。深度、跟踪、同步双臂、carry、release 不开放。
- 默认使用各自物理基座，位姿按米和 WXYZ 传递。此时只启用局部方向计算。若已核验站点的关节序、TCP、夹具尺寸、左右基座和 R5 运动学，可传 `--world-calibration PATH`。JSON 须含 `r5_geometry_verified` 为 true 及 `world_from_base.left` 和 `world_from_base.right` 两个 4×4 刚体矩阵，列向量约定，平移单位米。共同坐标系按 R5 的桌面约定，基座连线为 X 轴，机器人朝 −Y，Z 向上。输入 TCP 变换到共同系，输出目标逆变换回物理臂基座再复审。该模式开放 Stage I 几何预览、约束旋转和换抓工具。矩阵形式检查无法验证物理标定。相机内外参及时间戳需在本站另外测量，仿真 overview_v2.json 只供仿真使用。

## 任务和工作臂

| 任务 | 工作方式 |
| --- | --- |
| L1-03 挂帽子、L2-05 抽屉、L3-04 扫方块 | 左臂 |
| L3-01 拧瓶盖 | 右臂 |
| L2-01 拔笔帽、L2-02 抽书、L3-02 拧螺母 | 右臂稳定工件，现场确认后切到左臂 |
| L3-03 双臂推书 | 仅预检。需要原生同步，禁止拆成两次单臂提交 |
| 额外任务 L1-04 套杯、L2-06 果冻 | 套杯由左切右，果冻只用左臂 |

原始八项从仿真 protocol.json 读取指令。真机独立验收时还须核对站点任务卡、干预与录像，尤其是[抽书](../station/docs/ASPIRE_L2_02_REAL_EVAL_PROMPT.md)、[拧螺母](../station/docs/ASPIRE_L3_02_REAL_EVAL_PROMPT.md)的保持和结束条件。

## 上位机接线

1. 先按站点流程确认标定、急停、CAN 映射和独占监督宿主。入口只连接既有 v2 socket。下列预检只获取能力和观测，新的观测会使旧 ID 失效。在两个回合之间运行。

```bash
python -m harnesses preflight biforge --socket "${ARX_REVIEW_SOCKET:?}" \
  --task L3-02 --arm right --output runs/nut-preflight
```

2. 动作回合需要可用的 Codex app-server 和本地 Docker。隔离解释器不挂载宿主目录、无网络、只读文件系统。可在站点构建并记录镜像 ID。

```bash
docker build -t biforge-cell:local harnesses/biforge
IMAGE_ID=$(docker image inspect biforge-cell:local --format '{{.Id}}')
```

3. 沿用原工作站的 [held_policy_review.py](../station/tools/held_policy_review.py) 启动流程。分阶段任务在已有参数上选择 `--prepare-idle`、`--aspire-socket`、`--aspire-allow-motion`、`--working-arm right` 和 `--biforge-handoff L3-02`，按实际任务调整任务号与第一只物理臂。与 ASPIRE 的 `--l2-01-handoff` 互斥。
4. 下例会请求模型并允许经逐次审批的真实动作，仅用于站点完成确认后。输出目录须全新。每次核对实际场景、快照和物理基座目标，在客户端输入本次接触或净空说明。空行或 STOP 拒绝。故障保持或动作结果未知时停止，不重发。

```bash
python -m harnesses biforge --socket "${ARX_REVIEW_SOCKET:?}" \
  --task L3-02 --arm right --confirm-frame right_base --enable-motion \
  --worker-image "${IMAGE_ID:?}" --skill-mode none --output runs/nut-01
```

5. 收到 HANDOFF 后，核查两臂静止、工件支撑、保持状态和路径净空。操作员在宿主终端输入 `confirm-biforge-handoff`，客户端确认下一物理基座名。模型没有切臂权限。切换后须重新观测，预算沿用。需要同时运动或无法保持时终止。

## 记录和判分

每次保留 settings.json、prompt.txt、obs-* 原始反馈和模型输入、cells.jsonl、turns.jsonl、reviews.jsonl、receipts.jsonl、result.json。按事件生成日志。上位机另存连续录像和宿主遥测。result.json 中的 core_sha256 和 adapter_sha256 标识仿真参考，real_adapter_sha256 和 worker_sha256 标识实际接入层与 Cell。token_usage 只记录服务返回的计数，缺测不估算。FINISH 表示结束请求，observer_success 初始为 pending，native_success 和 instruction_compliance 留空，等独立审核后填入[对比记录](../experiments/template.csv)。
