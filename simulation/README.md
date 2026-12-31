# BiForge 仿真对照模板

这里保存 7803 上 12 月 28 日的两份冻结源码，以及 12 月 30 日的独立策略搜索和评测驱动。用于逐项对照真机实现。请用 Linux 或 macOS 的 Git 克隆，保留符号链接。仓库根目录的 `simpleharness` 和 `skills` 指向 [biforge](biforge) 中同名目录，真机调用和仿真参考共用一份代码。请将真机改动放在 [harnesses/biforge](../harnesses/biforge)。

## 建议阅读顺序

| 要核对的行为 | 仿真入口 | 真机入口 |
| --- | --- | --- |
| 任务、物理臂、布局 | [原始 8 项指令](llm4robot-continual-20261206/protocol.json) · [布局](llm4robot-continual-20261206/layouts) | [client.py](../harnesses/biforge/client.py) |
| 预算、模型、策略、验收规则 | [V5 Fast 配置](simpleharness-independent-v5-fast-20261230a/config.json) · [调度](simpleharness-independent-v5-fast-20261230a/schedule.py) | [runner.py](../harnesses/biforge/runner.py) 只执行指定条件 |
| 模型每轮看到的内容 | [batch.py](biforge/runs/llm4robot8-20261218/batch.py) · [V5 worker](simpleharness-independent-v5-fast-20261230a/worker.py) | [导出对照](../harnesses/biforge/template.py) |
| 模型流、Cell 循环、执行隔离 | [codex_stream.py](biforge/simpleharness/core/codex_stream.py) · [episode.py](biforge/simpleharness/core/episode.py) · [worker.py](biforge/simpleharness/core/worker.py) | 共用上述三个模块 |
| Stage I 工具、RGB-D、动作回执 | [policy.py](biforge/simpleharness/adapters/llm4robot/policy.py) · [R5 源码](biforge/simpleharness/adapters/llm4robot) | [RGB 控制器](../harnesses/biforge/controller.py) · [Cell 接口](../harnesses/biforge/worker.py) |
| Skill 注入与迭代 | [五个静态任务](biforge/skills) · [加载器](biforge/simpleharness/core/skills.py) · [V5 学习](simpleharness-independent-v5-fast-20261230a/learn.py) · [候选工具](simpleharness-independent-v5-fast-20261230a/multi_profile.py) | 指定静态条件，默认 none |
| 原生执行和评分 | [仿真入口](biforge/tools/llm4robot/run_pyrualean_r5.py) · [原生 R5](llm4robot-continual-20261206/native) · [物理完成度](simpleharness-independent-v5-fast-20261230a/score_physical_completion.py) | [v2 监督宿主](../station/aspire_review.py)，人工判分 |

## 对照版本

| 目录 | 冻结清单 | 说明 |
| --- | --- | --- |
| [biforge](biforge) | [337 项](biforge/source.sha256) | ACD30 源码。保留旧 Python 包名、测试、工具、几何描述、启动入口和文档。带 7803 后缀的 ACD30 目录链接到这里。 |
| [AH120](simpleharness-biforge-ah120-20261228a-7803) | [340 项](simpleharness-biforge-ah120-20261228a-7803/source.sha256) | 共用相同文件，保留不同的场景、配置和启动脚本。 |
| [independent-v5-fast](simpleharness-independent-v5-fast-20261230a) | [48 项](simpleharness-independent-v5-fast-20261230a/frozen.sha256) | L3-02 和 L3-03 分策略演化、回退、验收与留出测试。注册任务和每代 Skill 由驱动生成。 |

还有 [ACD30 队列](simpleharness-acd30-20261228a)、[AH120 队列](simpleharness-ah120-20261228a) 和 [EvoHarness 启动器](EvoHarness/runs/acquisition/physical-api-adoption-20261205/run_episode.sh)。目录名中的主机编号是原始脚本引用的一部分。核对时 V5 Fast 的 315 份 generation.json 中，core_sha256 和 adapter_sha256 两项一致。它们不代表 315 次成功，也不表示各次使用同一份 Skill 或完全相同的 worker。

在仓库根目录运行，依赖见 [真机接入说明](../docs/BIFORGE.md)。

```bash
python -m harnesses.biforge.verify
python -m harnesses.biforge.template --task L3-02 --skill-mode executable --output runs/compare-nut
diff -u runs/compare-nut/simulation.txt runs/compare-nut/arx5-world.txt
```

输出包含仿真、真机单臂基座、真机共同坐标系三版的提示词、Cell 程序以及 comparison.json。导出只重建静态条件，不选择历史胜者。导出的 Python 是隔离解释器接收的程序，依赖宿主协议，不能当成直接驱动电机的脚本。

原始启动器保留跑批时的工作区、环境路径、调度和服务校验，供查阅。不要在真机上直接运行仿真启动器。重新跑仿真还需要站外的 LLM4Robot-Bench 及资产、Isaac Sim、cuRobo、PyRUA-Lean、Codex、Docker 镜像、GPU 环境和场地配置。本仓库未打包账号凭据、服务隧道、历史实验目录、视频、模型权重或运行缓存。
