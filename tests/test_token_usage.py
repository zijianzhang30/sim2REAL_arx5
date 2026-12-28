import json
from pathlib import Path
import subprocess
import sys

import pytest

from token_usage.__main__ import report
from token_usage.episode_metrics import EpisodeMetrics


ROOT = Path(__file__).resolve().parents[1]


def save(path, *records):
    path.parent.mkdir(exist_ok=True, parents=True)
    path.write_text("".join(json.dumps(row) + "\n" for row in records), encoding="utf-8")


def cli(*args, status=0):
    process = subprocess.run([sys.executable, *args], cwd=ROOT, capture_output=True, text=True)
    assert process.returncode == status, process.stderr
    return json.loads(process.stdout)


def test_pyrua_otlp_excludes_warmup_and_counts_attempts(tmp_path):
    save(tmp_path / "codex_model_otel.jsonl",
         {"event.name": "codex.websocket_request", "websocket.warmup": True},
         {"event.kind": "response.completed", "input_token_count": 2, "output_token_count": 0},
         {"event.name": "codex.api_request", "endpoint": "/models"},
         {"event.name": "codex.api_request", "endpoint": "/responses", "http.status_code": 503},
         {"event.name": "codex.api_request", "endpoint": "/responses"},
         {"event.kind": "response.completed", "input_token_count": 100, "output_token_count": 20,
          "cached_token_count": 90, "reasoning_token_count": 8})
    row = report("pyrualean", tmp_path)
    assert (row["attempts"], row["responses"], row["total_tokens"]) == (2, 1, 120)
    assert (row["cached_input_tokens"], row["reasoning_output_tokens"]) == (90, 8)
    assert row["usage_complete"] is True


def test_pyrua_session_matches_one_thread_and_deduplicates_snapshots(tmp_path):
    run, home = tmp_path / "run", tmp_path / "home"
    save(run / "generation.json", {"thread_ids": ["abc"]})
    path = home / "sessions/2026/rollout-date-abc.jsonl"
    save(path, *[{"type": "event_msg", "payload": {"type": "token_count", "info": {
        "total_token_usage": {"input_tokens": n, "output_tokens": 2},
        "last_token_usage": {"input_tokens": 10}}}} for n in (10, 10, 20)])
    row = cli("-m", "token_usage", "pyrualean", run, "--codex-home", home)
    assert (row["responses"], row["total_tokens"]) == (2, 22)
    full = cli("token_usage/codex_telemetry.py", run, "--codex-home", home)
    assert full["input_tokens"] == 20
    assert cli("-m", "token_usage.codex_telemetry", run, "--codex-home", home) == full
    save(path.with_name("rollout-other-abc.jsonl"), {})
    assert report("pyrualean", run, home)["total_tokens"] is None


def test_pyrua_openai_records_are_not_added_to_metrics(tmp_path):
    metrics = EpisodeMetrics(tmp_path)
    transport = metrics.model_transport(lambda *_: (200, {"usage": {
        "prompt_tokens": 30, "completion_tokens": 9}}))
    transport("local", {}, 1)
    assert report("pyrualean", tmp_path)["total_tokens"] == 39
    save(tmp_path / "metrics.json", {"input_tokens": 30, "output_tokens": 9})
    assert report("pyrualean", tmp_path)["total_tokens"] == 39
    assert report("hexashell", tmp_path)["total_tokens"] is None


def test_hexa_archived_receipts_supersede_turns(tmp_path):
    folder = tmp_path / "executor"
    save(folder / "result.json", {"turns": 1, "tokens": {"prompt": 8, "completion": 1}})
    save(folder / "events.jsonl",
         {"kind": "codex_usage", "request_index_from_usage": 1, "total": {"inputTokens": 8, "outputTokens": 1}},
         {"kind": "reply", "usage": {"prompt": 8, "completion": 1}},
         {"kind": "codex_usage", "request_index_from_usage": 2, "total": {"inputTokens": 18, "outputTokens": 3}})
    row = report("hexashell", folder)
    assert (row["total_tokens"], row["responses"]) == (21, 2)
    save(tmp_path / "offline-native/generation.json", {"runtime": "hexashell", "model_telemetry": {
        "model_telemetry_source": "HexaShell Codex app-server usage", "input_tokens": 18, "output_tokens": 3}})
    assert report("hexashell", tmp_path)["total_tokens"] == 21


def test_hexa_current_gateway_checks_replies(tmp_path):
    folder = tmp_path / "hexashell/episode"
    usage = {"prompt": 10, "completion": 3, "cached": 5, "reasoning": 2}
    save(folder / "events.jsonl", {"kind": "reply", "usage": usage})
    assert report("hexashell", tmp_path)["total_tokens"] == 13
    save(folder / "result.json", {"turns": 1, "tokens": usage})
    assert report("hexashell", folder)["total_tokens"] == 13
    save(tmp_path / "generation.json", {"runtime": "hexashell", "model_telemetry": {
        "input_tokens": 10, "output_tokens": 3, "gpt_successful_responses": 1}})
    row = report("hexashell", tmp_path)
    assert row["total_tokens"] == 13 and row["usage_complete"] is True
    assert report("pyrualean", tmp_path)["total_tokens"] is None
    save(folder / "events.jsonl", {"kind": "reply", "usage": {"prompt": 0, "completion": 0}})
    assert report("hexashell", tmp_path)["total_tokens"] is None


@pytest.mark.parametrize("usage", [{}, {"input_tokens": 4}, {"input_tokens": True, "output_tokens": 2},
                                   {"input_tokens": 4, "output_tokens": 2, "usage_complete": False}])
def test_batch_excludes_missing_usage_and_smoke(tmp_path, usage):
    save(tmp_path / "good/metrics.json", {"input_tokens": 12, "output_tokens": 2})
    save(tmp_path / "missing/metrics.json", usage)
    save(tmp_path / "smoke/generation.json", {"status": "engineering_check"})
    row = cli("-m", "token_usage", "pyrualean", "--batch", tmp_path, status=1)
    assert (row["runs"], row["runs_with_totals"], row["reported_tokens"]) == (3, 1, 14)
