# 真机对照实验

一张表对应一组比较条件。先冻结任务指令、模型、推理强度、工作臂、预算、相机、站点版本、初态复位流程、Skill 条件和评分标准。每个 layout 与 repeat 组合为一个配对单位。按预先登记的顺序轮换四个方法，换方法前由操作员恢复同一布局。首次有效失败也要入表。样机异常和网络中断需保留原始回执。

从 [template.csv](template.csv) 复制一份到 `runs/` 下。每个方法每个配对只写一行。动作计数按提交宿主的请求计算，拒绝也消耗预算。多动作 Cell 逐次计数。模型轮数按模型实际回复计，ASPIRE 的工具调用次数、PyRUA-Lean 的 Cell 次数另行保留。

| 字段 | 记录方式 |
|---|---|
| task、working_arm、layout、repeat | 任务号、物理臂、初态布局版本和重复编号 |
| model、reasoning、skill_condition | 精确模型配置、推理档位、无 Skill 或已冻结的 Skill 条件 |
| budget_s、max_actions、max_model_turns | 相同的时长、动作和模型回复上限 |
| station_revision、camera_setup、rubric | 宿主提交、传感器配置、评分口径版本 |
| method、method_revision | 使用 CLI 的方法标识和实际运行版本 |
| evidence | 可定位原始视频、动作回执和本轮元数据的独立路径或 ID |
| observer_success、intervention | 独立判定 pass、fail 或 pending，人工干预 yes 或 no |
| actions、model_turns、elapsed_s | 实际提交动作数、模型回复轮数和回合耗时 |

运行 `python -m experiments.compare runs/episodes.csv`。汇总以四个方法都有独立判定的相同布局为分母，输出各方法现场成功数、无人工干预且预算内通过数、干预数、超预算数与耗时及动作中位数。缺失和 pending 会反映在已登记布局数与完整布局数之差。不同任务与 Skill 条件分表汇总。评测时保存原始记录，模型自报和运动完成回执单列，成功率使用人工验收列。
