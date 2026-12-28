# PyRUA-Lean 和 HexaShell 的 Token 用量

在仓库根目录运行，路径换成[仿真测评](../sim/README.md)时给 `--output` 的目录。离线统计只读本地文件，用 Python 3.11+ 标准库即可，无需启动仿真或调用模型。

## PyRUA-Lean

```bash
python3 -m token_usage pyrualean runs/py-v0/L2-02_s0_r1
```

- **Codex** 用 `generation.json` 的 `model_telemetry` 保存会话总量。若有 `codex_model_otel.jsonl`，工具会复核完成回执、排除预热和模型列表请求，并用覆盖完整的回执补齐缺失字段。一次失败后重试可能增加请求次数，不会按重试次数乘算 Token。
- **OpenAI 兼容接口** 优先读 `metrics.json`。没有汇总时，检查 `generation.json` 中的用量，再从 `metrics_events.jsonl` 的 `model_request_end` 累加成功响应的用量。
- 早期版本同样使用 `pyrualean`，把路径换成 `runs/py-legacy/L2-02_s0_r1`。

如果保留了原始 Codex 会话，可以显式指定当时的 Codex 目录重新核算。工具只读与该回合唯一线程 ID 匹配的 `sessions/**/rollout-*.jsonl`，使用最后一次递增的累计用量。找不到唯一匹配时会报错。

```bash
python3 -m token_usage pyrualean runs/py-v0/L2-02_s0_r1 --codex-home "$HOME/.codex"
```

## HexaShell

```bash
python3 -m token_usage hexashell runs/hexa/L2-02_s0_r1
```

- **当前仿真网关** 从 `generation.json` 的 `model_telemetry` 或 `metrics.json` 读取。也可直接传 `hexashell/<episode>/`，读取 `result.json` 的 `tokens.prompt` 和 `tokens.completion`。如果保留了 `events.jsonl`，工具会用每条 `reply.usage` 校验总量，缺少汇总时可直接累加这些回执。
- **历史 Codex 回合** 一轮对话可能包含多次模型调用。优先使用注明 HexaShell Codex 来源的会话汇总，其次取 `events.jsonl` 最后一条 `codex_usage.total`。可以传同时含 `offline-native/` 和 `executor/` 的回合目录，工具只计一次。不要把这两个子目录当作两个回合。

## 批量统计

```bash
python3 -m token_usage pyrualean --batch runs/py-v0
python3 -m token_usage hexashell --batch runs/hexa
```

每个直接子目录代表一个回合。不同方法、版本和重复拷贝请分开存放。输出 JSON 的 `episodes` 保留逐回合明细，`reported_tokens` 只加总有总量的回合。先对比 `runs_with_totals` 和 `runs`。空批次或有回合缺少总量时命令返回非零状态。统计按模型用量进行，不按任务是否成功筛选。

| 输出字段 | 读法 |
| --- | --- |
| `total_tokens` | `input_tokens + output_tokens`。例如输入 100、输出 20，总计 120。 |
| `cached_input_tokens`、`reasoning_output_tokens` | 分别是输入和输出的子项，已包含在总量中。 |
| `responses`、`attempts` | 有记录的成功响应数和请求尝试数。无法确定时为 `null`。 |
| `source` | 本回合采用的记录。会话累计快照、逐次回执、多个汇总文件不会重复相加。 |
| `usage_complete` | `true` 表示可核对的响应均有输入和输出，`null` 表示有报告值但覆盖范围未知，`false` 表示记录不完整或冲突。 |
| `total_tokens: null` | 该回合未计入批量总数。检查 `error`、缺失或冲突的回执，以及是否为无模型检查。 |

## 脚本来源

[episode_metrics.py](episode_metrics.py) 记录回合指标、读取 Codex 会话并汇总服务端用量。[codex_telemetry.py](codex_telemetry.py) 采集并解析 Codex 模型事件，增加了包内导入和离线线程校验。两者来自 [LLM4Robot-Bench 的 PyRUA-Lean 目录](https://github.com/LLM4Robot/LLM4Robot-Bench/tree/be281d2487da98ab87f81478a5e59623b8bf8e30/src/harness_v1/pyrua_lean)，见 [LICENSE](LICENSE) 和 [NOTICE](NOTICE)。两种方法共用的离线命令在 [__main__.py](__main__.py)。
