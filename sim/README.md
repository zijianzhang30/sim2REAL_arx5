# LLM4Robot-Bench · R5 仿真测评

在仓库根目录启动。每次运行只执行一个仿真回合，使用新的输出目录。这里没有设备控制入口。

| 入口 | 代码 | 适用场景 |
| --- | --- | --- |
| `python -m sim.pyrualean.legacy` | [原始接口](pyrualean/legacy.py) | 查看早期八题复测使用的接口。目标位姿调用顺序为 `move_to(arm, xyz, quat_wxyz)`。 |
| `python -m sim.pyrualean.run_pyrualean_r5` | [API v0](pyrualean/run_pyrualean_r5.py) | 后续仿真接口。支持 `move_to(xyz, arm, quat_wxyz)`、[几何反投影](pyrualean/r5_geometry.py)、[实测到位反馈](pyrualean/r5_motion_result.py)和可选 [SAM3](pyrualean/r5_sam3.py)。 |
| `python -m sim.hexashell` | [入口](hexashell/__main__.py) · [R5Session](hexashell/r5_binding.py) · [Robot](hexashell/r5_proxy.py) · [提示](hexashell/01_api.md) | 复用 API v0 的仿真后端，策略、对话、Cell 执行和记录由 HexaShell Episode 管理。 |
| `python -m sim.summarize` | [原生结果汇总](summarize.py) | 只读统计一个批次。仅需 Python 标准库。 |
| `python -m token_usage` | [Token 用量统计](../token_usage/README.md) | 分别统计 PyRUA-Lean 和 HexaShell 的单回合或整批用量。 |

## 依赖和离线测试

使用单独的仿真环境，Python 3.11+。先准备两个源码目录。已检出同一版本时可直接设置对应的环境变量。

```bash
mkdir -p sim/.cache
export BENCH="$PWD/sim/.cache/LLM4Robot-Bench"
export HEXA="$PWD/sim/.cache/HexaShell"
git clone https://github.com/LLM4Robot/LLM4Robot-Bench.git "$BENCH"
git -C "$BENCH" checkout be281d2487da98ab87f81478a5e59623b8bf8e30
git clone https://github.com/HexaFuture/HexaShell.git "$HEXA"
git -C "$HEXA" checkout e0190ddb757955131578e9f9071f4ee8e7113f7a
python -m pip install -r sim/requirements.txt
export PYTHONPATH="$BENCH/src:$HEXA${PYTHONPATH:+:$PYTHONPATH}"
python -m pytest -q sim/tests
```

保留完整的 Bench 源码和资源目录。仿真依赖该提交的 [R5Host](https://github.com/LLM4Robot/LLM4Robot-Bench/blob/be281d2487da98ab87f81478a5e59623b8bf8e30/src/harness_v1/aspire/r5_host.py) 和 `robot_tasks`。只安装 Bench 的 Python 包会缺少 `harness_v1`。回合计时和模型用量模块在仓库根目录的 [token_usage/](../token_usage/)。PyRUA-Lean 源码版本见 [requirements.txt](requirements.txt)。HexaShell 测试需能导入上游包。

CPU 测试使用合成 RGB-D、模拟动作回执和测试用 Cell 执行器，覆盖成功及错误分支。它们不启动物理仿真或模型。

## 在仿真机执行

先按 [Bench 安装文档](https://github.com/LLM4Robot/LLM4Robot-Bench/blob/be281d2487da98ab87f81478a5e59623b8bf8e30/docs/release/INSTALL.md) 准备 Isaac Sim 5.1、场景资产、cuRobo 规划器和环境变量。在同一个仿真解释器中安装上方依赖。HexaShell 使用上游 Linux 隔离执行器。模型评测需在独立的仿真环境运行。

**无模型检查**也需要 GPU。PyRUA-Lean 检查读图及夹爪反馈，HexaShell 通过脚本检查 Cell 的 RGB-D 和看图调用。

```bash
python -m sim.pyrualean.run_pyrualean_r5 --task L2-02 --seed 0 \
  --model smoke --smoke --output runs/smoke/py-01
python -m sim.hexashell --hexashell-source "$HEXA" --task L2-02 --seed 0 \
  --model smoke --smoke --output runs/smoke/hx-01
```

**在线回合**使用已有的授权模型环境。PyRUA-Lean 示例使用已配置的 Codex CLI，也可指定 `--runtime openai --base-url "$OPENAI_BASE_URL"`。HexaShell 示例使用上游 OpenAI 兼容网关，提前在环境中设置 `OPENAI_BASE_URL`、`OPENAI_API_KEY` 和可用的 `MODEL`。

```bash
python -m sim.pyrualean.legacy --task L2-02 --seed 0 --model "${MODEL:?}" \
  --runtime codex --reasoning xhigh --max-decisions 60 --budget-s 5400 \
  --output runs/py-legacy/L2-02_s0_r1

python -m sim.pyrualean.run_pyrualean_r5 --task L2-02 --seed 0 --model "$MODEL" \
  --runtime codex --reasoning high --max-decisions 60 --budget-s 5400 \
  --output runs/py-v0/L2-02_s0_r1

python -m sim.hexashell --hexashell-source "$HEXA" --task L2-02 --seed 0 \
  --model "$MODEL" --reasoning high --max-decisions 60 --budget-s 5400 \
  --output runs/hexa/L2-02_s0_r1
```

HexaShell 在临时目录装入项目的代理和提示，保留上游源码目录原状。策略限制为 40 次回复、最多 900 秒，外层预算含初始化。使用 `--sam3-python` 和 `--sam3-checkpoint` 同时指定可用的 SAM3 环境与权重才能启用分割。双臂同步目标仅对 L3-03 开放。

## 结果和版本边界

```bash
python -m sim.summarize runs/py-legacy
python -m sim.summarize runs/hexa
```

按方法和版本分开建批次。汇总只看每个回合根目录的 `result.json`。纳入条件为 `status=finished`、`evaluation_validity=valid`、已判分、存在执行动作且成功标志为布尔值。未完成、工程检查和无效回合单列。保留原始目录，不要在同一批次重复放入重试或回放。

- `metrics.json` 保存动作、拒绝、时间和可获取的用量，`generation.json` 保存模型与终止信息。HexaShell 的 `hexashell/<episode>/` 保存对话、Cell 和图片，内部结果不重复计入原生评分。
- 早期八题为 L1-03、L2-01、L2-02、L2-06、L3-01、L3-02、L3-03、L3-04。历史 PyRUA-Lean 复测固定 seed 0，每题三次。L2-01 使用过特定笔帽配置，L3-03 和 L3-04 的动作上限有差异。复核时按原回合配置选择 `--config`、`--max-decisions` 和 `--native-wall-s`。
- 这里保留两版项目接口和 HexaShell 的 R5 调用约定。共用宿主从固定的 Bench 提交导入，HexaShell 使用上游模型网关。历史 Codex 转发、私有登录、预登记布局、技能学习调度及历史回执均未打包。示例使用当前指定的布局和模型，不能直接视为历史数字的复现。
