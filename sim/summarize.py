"""Summarize one batch of top-level R5 result files, without simulator dependencies."""
import argparse
from collections import Counter
import json
from pathlib import Path


def classify(run):
    try:
        record = json.loads((run / "result.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None, "missing_or_unreadable"
    if not isinstance(record, dict) or not isinstance(record.get("task_id"), str):
        return None, "not_native"
    if record.get("status") != "finished":
        return None, str(record.get("status", "unknown"))
    executed = record.get("executed_actions")
    if not (record.get("evaluation_validity") == "valid" and record.get("task_evaluated") is True
            and isinstance(record.get("success"), bool) and type(executed) is int and executed > 0):
        return None, "not_scored"
    return record["task_id"], record["success"]


def summarize(batch):
    # HexaShell also has a nested policy result. Only the native host can score the run.
    totals, wins, excluded = Counter(), Counter(), {}
    for run in sorted(batch.iterdir()):
        if not run.is_dir() or run.is_symlink():
            continue
        task, outcome = classify(run)
        if task is None:
            excluded[run.name] = outcome
        else:
            totals[task] += 1
            wins[task] += int(outcome)
    n = sum(totals.values())
    k = sum(wins.values())
    return {"valid": n, "successes": k, "success_rate": k / n if n else None,
            "tasks": {t: {"valid": totals[t], "successes": wins[t]} for t in sorted(totals)},
            "excluded": excluded}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch", type=Path, help="Directory containing one subdirectory per run")
    report = summarize(parser.parse_args().batch)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    raise SystemExit(0 if report["valid"] else 1)
