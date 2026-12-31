# BiForge 五任务仿真适配

套杯的独立受监督入口见 [L1-04 真机执行接口](BIFORGE_V5_BENCH.md)。

入口为仓库根目录的 `./biforge-v5`。默认仅在本地生成仿真配置、提示词和 Cell 程序。加 `--packet` 可回放历史真机观测，加 `--socket` 可读取一次正在运行的 v3 工作站观测。三个入口均不发送动作、初始化 SDK 或复位。

## 本机运行

在本副本根目录执行。每次输出到新目录。

```bash
./biforge-v5 --condition none --output runs/baseline
./biforge-v5 --condition executable --output runs/skill
./biforge-v5 --task L3-02 --condition executable --output runs/nut
```

从 Git 新建环境时使用 Python 3.11+，按根目录 requirements.txt 安装。静态导出不需要 GPU、Docker 或连接设备。本机副本已经配好 Python 3.12、NumPy、SciPy 和 Pillow。历史回放使用 Ubuntu x86-64 的系统 Python、NumPy wheel、Bubblewrap 和 systemd 用户会话。缺少隔离环境时停止，不在普通宿主进程中执行模型代码。

```bash
station="$HOME/llm4robot-v2/third-party/GPT6-ARX5"
packet="$station/analysis/hosts/20261230-224345-712193882/review_packet.json"
./biforge-v5 --station "$station" --packet "$packet" --condition executable --output runs/replay
```

示例使用一次曾经记录的双臂状态和三幅同一观测编号的 JPEG。程序在五项任务下分别用固定 Cell 读取三幅 RGB，检查局部裁剪，再以原位姿生成候选。该输入不代表五个任务的实际初始布局。双臂推书只生成一个含两个目标的候选，其他任务各生成一个单臂候选。默认不调用模型。只对单项附加 `--model` 时会将这一份状态和三张图送给 Codex，最多请求一次模型回复，所有候选仍然只写本地。

现场只读模式须在两次实验之间使用，确认宿主已由操作员接管并允许读取。一轮新观测会使旧动作引用的 ID 失效。程序只请求 capabilities 和 observe。

```bash
./biforge-v5 --task L3-03 --condition none --station "$station" \
  --socket "/run/user/$UID/r5-bench/host.sock" --output runs/paired-preview
```

## 与仿真对应的条件

| 任务 | 冻结布局来源 | 角色和独立验收重点 |
| --- | --- | --- |
| L1-04 套杯 | AH120 aligned3 | 左臂先放中间并松开，右臂套入再松开，检查直立、承托与稳定 |
| L2-01 拔笔帽 | AH120 aligned3 | 右臂持笔、左臂拔帽，核查分离时两端仍受控 |
| L2-02 抽中间的书 | AH120 aligned3 | 右臂稳顶书、左臂抽出中间书 5 cm，记录上层位移 |
| L3-02 拧螺母 | V5 Fast December | 右臂持杆、左臂逆时针旋出，仿真使用 grip_v1，初始啮合一圈 1.5 mm |
| L3-03 双臂推书 | V5 Fast December | 两本最终完整入框是 V5 位置指标。共同旋转一圈、同步推、堆叠和禁止抓举另记任务遵循情况 |

任务集取自 [五任务实验入口](../simulation/biforge/experiments/llm4robot_skill_trials.py)。套杯指令按本机 LLM4Robot-Bench 的原版 experiments.json 读取后固定，另四项来自 December protocol.json。前三项使用 [AH120](../simulation/simpleharness-ah120-20261228a/config.json) 的布局，后两项使用 [V5 Fast](../simulation/simpleharness-independent-v5-fast-20261230a/config.json) 的配置。前三项的 [AH120 评分脚本](../simulation/simpleharness-ah120-20261228a/score_physical_completion.py) 用 physical_completion_v1，直接采用仿真原生判定。后两项采用 physical_completion_v5。冻结仿真执行器共用 shared-v1、Stage I、gpt-6.2-sol、high、priority、40 个 Cell、120 次决策和 4800 秒。五个评测布局依次为 73006、73007、73008、73100、73101。25 个任务与布局组合仅用于配置配对，实物布局要另行记录。学习和验证布局不会混入这组导出。真机套杯单独将模型上限设为 120 轮，见[真机执行说明](BIFORGE_V5_BENCH.md)。

- `none` 为无 Skill 基线，`executable` 为仓库静态 Skill。另可选择 procedure、physical、recovery、physical_only、recovery_only、helpers_only。
- V5 后两项的演化起点另有哈希。仅当持有对应归档时，用 `--task L3-02` 或 `--task L3-03` 配合 `--condition root --archive 归档根目录`。从其 evolution 子目录读取指定哈希的 JSON，校验内容、仿真提示和 worker。仓库未附演化文件，缺失时明确失败。没有启动训练、选优或重建历史胜者。
- 每项的 simulation.json 记录指令、模型、五组启动参数和哈希。simulation.txt 和 simulation.py 为仿真输入，后者需要原始通信通道。回放另存 rgb.txt、planner_input.json、candidates.jsonl 和 result.json。判断是否执行看 dispatched_actions。physical_completion 留空，不能用 FINISH、候选条数或测试结果代替任务成功率。

## 接入原生仿真

[适配模块](../harnesses/biforge/v5_profile.py) 的 native_policy 与冻结版 run_model 回调同签名。由已完成场景初始化的原生仿真进程设置对应 simulation.json 中的 flags、原始 R5_OVERVIEW 和规划器通信管道，再将 native.run_model 绑定为 native_policy。该回调校验任务、原文、种子、静态 Skill 和预算后调用原始 policy.run_policy。调度端仍负责模型服务、GPU、仿真器及计分。归档 root 仅供指纹对照和 RGB 预览。完整 Isaac Sim 物理回合需要原生环境及资产。

## 坐标和边界

任务左臂对应工作台 left、can1、全局图右侧，右臂对应 right、can0、全局图左侧。依据 video_20261015 布局，世界系 X 沿基座连线，两座相距 470 mm，前方为 −Y。当前两个控制 profile 都以 link6 前方 80 mm、工具 +Z 向前报告 TCP。预览用齐次变换转为仿真 link6 前方 140 mm、+X 向前的虚拟 TCP，回转目标时使用目标姿态补偿偏移。

坐标往返验证只能证明数学一致性。两臂 profile 均未完成实物几何验收，仿真关节限位、夹指宽度和碰撞球不能作为真机安全保证。实机输入是 RGB，不补造深度、夹距、抓持或成功信号。路径预览有告警时查阅 result.json 的 path_warnings 和 candidates.jsonl 的 precheck.path。当前入口没有运动开关。原有 v2 真机流程保持不变。

## 未使能时记录 Base Harness 的第一步

在桌面仓库根目录运行。需要已经连接且处于 disabled 的现场工作台、原工作站录像模块和模型登录。只调用本机只读状态及三路相机，向配置中的模型发送一次图像和状态。不会启动 Host、使能或下发动作。输出必须是新目录。

```bash
station="$HOME/llm4robot-v2/third-party/GPT6-ARX5"
PYTHONPATH="$station" .venv/bin/python -m harnesses.biforge.v5_workbench \
  --station "$station" --task L1-04 --output "runs/cups-preview-$(date +%Y%m%d-%H%M%S)"
```

- 沿用仿真任务原文、shared-v1 和无 Skill 条件。输入为 RGB 与工作台反馈。预演提示词要求只提议一步，不能据此报正式试次或成功率。disabled 开头的观测编号仅用于本地关联，不能提交给 Host。
- 查看 episode_metrics.json 的模型请求耗时、策略耗时、token 和视频索引。服务端推理时间未知时留空。缓存 token 属于输入，推理 token 属于输出。模型计数以 model_calls 为准，框架在预演结束时会补一次 FINISH。
- 相机跟随任务臂，录像文件沿用原工作站命名。任务左腕对应录像 right_wrist.mp4 和 can1，任务右腕对应 left_wrist.mp4 和 can0。以 videos 映射为准。录像由工作站逐路校验。录制故障不能报成有效试次。
- 只读回放既有 v3 标定请求和回执时，用下面的命令。检查观测顺序、图像编号、手臂、开度、坐标往返和保持状态。原始反馈保留在采集记录中。仅在反馈与指令读回都接近同一端点且端点在允许范围时，对模型展示值按原工作站 2% 容差处理。发出的目标仍必须在实际允许区间内。

```bash
.venv/bin/python -m harnesses.biforge.v5_receipts --station "$station" runs/R5-*
```

回放依赖原工作站存档图像。历史回执验证无法确认新场景净空、物理接触或真实 TCP 精度。V5 的预演和回放均没有运动权限。
