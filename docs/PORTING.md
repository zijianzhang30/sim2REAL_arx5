# 7803 → ARX5 方法接入

## 用一次实物观测完成一次决策

工作站独占 CAN、相机、运动检查和保持线程。客户端连接 `station/tools/held_policy_review.py` 提供的本地 v2 Unix socket。宿主在同一队列接收现场操作员和模型客户端的请求。一次只接入一个运动客户端。

1. 用 `capabilities` 读取协议、工作臂、基座和动作开关。物理臂与历史配置名之间的映射由 [workbench_arms.py](../station/workbench_arms.py) 维护。
2. `observe` 返回同一组双臂实测状态、三张 RGB 和 observation_id。图像只能从同一宿主的已确认观测读取。每次调用都生成新 ID，人工操作也会让旧 ID 失效。
3. 复审宿主接受物理工作臂基座下的单次 TCP 目标，或在当前允许范围内的归一化夹爪开度。动作须携带观测 ID 和描述视觉依据的说明。客户端和宿主均需显式启用，现场人员按站点流程监督。只有 L2-01 的 ASPIRE 专用流程支持经操作员确认的工作臂切换。
4. 用新观测和回执决定下一步。被拒绝后重新观测。结果未知或故障保持时停止该回合，由操作员检查，禁止自动重发。操作员依据物体最终状态判分。

## 对齐单位和可见信息

| 字段 | 真机约定 | 适配要求 |
|---|---|---|
| 物理臂 | 当前映射为左 can1、右 can0，宿主实时验证 | 先核对现场接线、相机方向和工作臂。历史配置名可能与物理侧相反。 |
| 位姿 | 工作臂基座 left_base 或 right_base，米、WXYZ | 仿真的世界坐标需通过站点标定变换。两个物理臂有各自的基座。host 负责原生 XYZW 转换。 |
| 反馈 | 关节角以度入站，Cells 对外为弧度 | 按实际反馈更新。TCP 到位和目标物体成功需分别记录。 |
| 夹爪 | 0 关、1 开，实测开度与目标开度分别记录 | 开度只表示归一化反馈。米制间距需要单独实测，缺测传 None。 |
| 图像 | overview、left_wrist、right_wrist，RGB | 只暴露实际具备的能力。当前 v2 观测不提供深度、世界地图或同步双臂运动。 |

## Cell 宿主接线

在宿主控制侧创建客户端，模型代码由原方法的隔离执行器托管。把操作名和参数经现有 IPC 送入对应的 dispatch。避免直接在宿主里执行生成的 Python。下例使用已有的只读 socket，手工采一组反馈。每次运行选择一个方法。

```python
from pathlib import Path
from harnesses.review_client import ReviewClient
from harnesses.hexashell import HexaShell
from harnesses.simpleharness import SimpleHarness

client = ReviewClient(Path("/path/to/review.sock"), task="L3-04", arm="left")
bridge = HexaShell(client)
state = bridge.dispatch("state", (), {})
rgb = bridge.dispatch("image", ("overview",), {})
print(state["tcp"]["left"]["frame"], rgb.shape)

# SimpleHarness 的 R5 worker 使用 dispatch(op, args)
ours = SimpleHarness(client)
state = ours.dispatch("state", [])
rgb = ours.dispatch("image", ["left_wrist"])
```

**HexaShell** 的上游 `Robot(call)` 需要三参数回调。可信的离线进程可用 `bridge.bind_proxy()` 核对原版 Robot 的调用。在线集成应由隔离 Worker 保留 Robot，宿主绑定 `bridge.dispatch`。可通过 `attach` 回调把 look 的图像附到当前模型回合。move_to 和 gripper 返回执行状态与 reached。depth、segment、back_project、move_synchronized 暂未接入。

**SimpleHarness** 接受 state、image、move、gripper。为真机 Cell 更换仿真提示中的世界坐标、RGB-D 和同步能力描述，按当前物理基座生成动作。真实观测可调用 `calibrated_observations`。它要求逐相机标定和每帧采集时间，测量端将两个 TCP 都变换到共同坐标系，再送入 `RealObservations.read` 进行时间与夹持反馈检查。原仿真 Depth Frame、carry、release、sync 和 RGB-D 定位需要额外实测支持。

**动作复审** 默认是只读。HexaShell、SimpleHarness 的有人监督路径要求正动作预算、单调时钟截止时间、物理基座声明和宿主侧操作员复审回调。由回调读取当前 ID 与拟提交目标，并根据现场观察返回一次审批说明或拒绝。回调应在受信任界面运行。新的观测会作废先前的审批。排队、限位、IK、轨迹复核、运动跟踪、夹爪约束、故障保持沿用现有工作台。独立回合需新建客户端。

## 增加方法

先在 [harnesses](../harnesses/) 中实现入口。复用宿主协议、原版方法的模型循环和任务指令，注册方法名，补一组 mock host 契约测试。在独立回合登记真实传感器、提示和技能版本、模型、预算与人工干预。具体对照字段见[评分协议](../experiments/README.md)。
