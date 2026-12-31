# 验证范围

## 离线调试

在根目录安装 `requirements-test.txt`。测试从本地启动 Unix socket 和模拟执行器。PyRUA-Lean 测试用本地回包和 Codex stub 核对回合，分别检查模型完成、宿主执行结果、操作预算、动作锁和独立任务判定。

```bash
python -m pytest -q tests station/tests/test_aspire_system2.py
```

本分支已内置 BiForge 仿真包和对应契约测试。原版 HexaShell 契约测试另需 [7803 对应版本](SOURCES.md) 的外部包。更大范围的宿主离线回归可以用以下命令执行。

```bash
python -m pytest -q tests station/tests/test_aspire_system2.py \
  station/tests/test_motion_safety.py station/tests/test_review_telemetry.py \
  station/tests/test_r5_policy_supervisor.py station/tests/test_http.py \
  station/tests/test_camera_hold_recovery.py
```

## 完整工作站

完成源码依赖恢复、原厂 SDK 和 KDL 运动学绑定配置后，在 Linux 真机站准备与站点相同的 Python 解释器和驱动环境。完整回归命令为 `python -m pytest -q station/tests tests`。上游 CAN 恢复和交接测试使用 Linux pidfd 和 /proc。原生求解器和部分笛卡尔、双臂规划及回位测试加载站点动态库。离线开发机可独立验证新方法的协议与模拟回执。

## 现场验收

按工作站共用流程先做静态只读检查，记录已核对的三路图、关节、夹爪反馈、基座和当前控制宿主。下一阶段由现场操作员审批一次受监督的小动作，检查新反馈、运动回执、录像、故障保持与接管，再考虑正式任务。物体终态由独立观察者判定，程序收到的动作回执单独统计。

## 首次离线迁移记录

在 macOS 开发环境中，将 7803 的代理和观测源码加入临时 PYTHONPATH，按上面的扩展回归执行，101 项测试和 36 个子测试通过。真机方法测试模拟了传感器、模型回复与执行器。第一次运行全部旧宿主测试时，原厂运动学动态库、Linux pidfd 与 /proc 的平台差异导致多项失败，另发现相机交接用例的模拟反馈无法写入 JSON。后者已在测试夹具中修复并重跑。真实设备控制和完整上机回归仍需现场验收。
