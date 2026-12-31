# 方法与真机宿主

| 方法 | 接入文件 | 宿主侧调用 |
|---|---|---|
| ASPIRE System 2 | [工具与任务卡](../station/tools/aspire_system2_mcp.py) | MCP stdio，使用宿主现有协议 |
| PyRUA-Lean | [机器人](pyrualean/robot.py) · [运行器](pyrualean/runner.py) | 原版 ArmToolkit 的持久 Cells |
| HexaShell | [Robot 回调](hexashell.py) | `dispatch(name, args, kwargs)` |
| BiForge | [运行器](biforge/runner.py) · [接口说明](../docs/BIFORGE.md) | shared-v1、RGB Cell、监督动作与分阶段换臂 |

[公共客户端](review_client.py)保留协议 v2 的物理臂与通道校验、一次一组同步观测、回执复核和预算。ASPIRE 的工具层同时提供底层 socket 客户端和任务定义。两种 Cell 接口通过 [cells.py](cells.py) 处理工作臂、RGB、姿态和有人复审。ASPIRE 和 PyRUA-Lean 保留各自的模型交互方式。

[完整接线示例](../docs/PORTING.md) · [真机任务入口](../station/skills/arx-r5-tabletop-tasks/SKILL.md) · [PyRUA-Lean 部署](pyrualean/README.md)
