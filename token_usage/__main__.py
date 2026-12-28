"""Read token counts from one PyRUA-Lean or HexaShell run, or a batch of runs."""
import argparse
import json
from pathlib import Path

from . import codex_telemetry
from .episode_metrics import TOKEN_FIELDS, load_events, summarize_samples


def read(path):
    if not path.is_file():
        return {}
    value = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError(f"{path.name} must contain an object")
    return value


def count(value):
    return value if type(value) is int and value >= 0 else None


def has_pair(data):
    return isinstance(data, dict) and all(count(data.get(k)) is not None for k in TOKEN_FIELDS[:2])


def sum_receipts(receipts, keys):
    """Do not present a partial column as a complete count."""
    data = {"gpt_successful_responses": len(receipts)}
    for field, key in zip(TOKEN_FIELDS, keys):
        total, n = summarize_samples(count(row.get(key)) for row in receipts)
        data[field] = total if n == len(receipts) else None
    data["usage_complete"] = has_pair(data)
    return data


def pyrua(run, generation, metrics, home):
    saved = generation.get("model_telemetry") or {}
    if (generation.get("runtime") == "hexashell" or (run / "hexashell").is_dir()
            or any("hexashell" in str(d.get("model_telemetry_source", "")).lower()
                   for d in (metrics, saved))):
        raise ValueError("Select hexashell for a HexaShell run")
    if home or (run / "codex_model_otel.jsonl").is_file():
        data = codex_telemetry.read_run(run, home)
        if home or has_pair(data):
            sources = []
            if home:
                sources.append("Codex session rollout")
            elif saved:
                sources.append("generation.json/model_telemetry")
            if (run / "codex_model_otel.jsonl").is_file():
                sources.append("codex_model_otel.jsonl")
            return " + ".join(sources), data
    for source, data in (("metrics.json", metrics), ("generation.json/model_telemetry", saved),
                         ("generation.json", generation)):
        if has_pair(data):
            return source, data
    # The OpenAI-compatible runner records usage at the end of each attempt.
    rows = [e for e in load_events(run / "metrics_events.jsonl")
            if e.get("event") == "model_request_end"]
    if not rows:
        raise ValueError("No PyRUA-Lean usage found")
    ok = [r.get("usage") or {} for r in rows if r.get("status") == "completed"]
    return "metrics_events.jsonl", sum_receipts(ok, TOKEN_FIELDS)


def hexa(run, generation, metrics):
    if generation.get("runtime") in ("codex", "openai", "fixed_program"):
        raise ValueError("Select pyrualean for a PyRUA-Lean run")
    # Only follow known relative paths, never an absolute path stored in a log.
    records = [p for p in (run / "hexashell").glob("*")
               if (p / "result.json").is_file() or (p / "events.jsonl").is_file()]
    if (run / "executor").is_dir():
        records.append(run / "executor")
    if len(records) > 1:
        raise ValueError("Multiple HexaShell episodes. Select one episode directory")
    folder = records[0] if records else run
    result = read(folder / "result.json")
    if (result.get("settings") or {}).get("script"):
        raise ValueError("Scripted check without model usage")

    # One archived Codex policy turn can generate several model responses.
    # Prefer the saved session totals or the final cumulative usage receipt.
    summaries = []
    for name, data in (("generation.json/model_telemetry", generation.get("model_telemetry")),
                       ("metrics.json", metrics)):
        if not has_pair(data):
            continue
        source = str(data.get("model_telemetry_source", "")).lower()
        if generation.get("runtime") == "hexashell" or "hexashell" in source:
            if "codex" in source:
                return name, data
            summaries.append((name, data))
    last = None
    replies = []
    for event in load_events(folder / "events.jsonl"):
        if event.get("kind") == "codex_usage" and event.get("total"):
            last = event
        elif event.get("kind") == "reply":
            replies.append(event.get("usage") or {})
    if last:
        keys = ("inputTokens", "outputTokens", "cachedInputTokens", "reasoningOutputTokens")
        data = {k: last["total"].get(v) for k, v in zip(TOKEN_FIELDS, keys)}
        data["gpt_successful_responses"] = last.get("request_index_from_usage")
        return "events.jsonl/codex_usage.total", data

    # Current HexaShell gateway. result.json mirrors the sum of reply.usage.
    keys = ("prompt", "completion", "cached", "reasoning")
    values = result.get("tokens")
    if summaries:
        name, data = summaries[0]
    elif values:
        name = "result.json/tokens"
        data = {k: values.get(v) for k, v in zip(TOKEN_FIELDS, keys)}
        data["gpt_successful_responses"] = result.get("turns", len(replies) or None)
    elif replies:
        name, data = "events.jsonl/reply", sum_receipts(replies, keys)
    else:
        raise ValueError("No HexaShell usage found")
    if replies:
        # The gateway can substitute zero for missing usage. Check each reply.
        observed = sum_receipts(replies, keys)
        complete = (data.get("usage_complete") is not False and observed["usage_complete"]
                    and all(count(row.get("prompt")) for row in replies)
                    and data.get("gpt_successful_responses", len(replies)) == len(replies)
                    and all(observed[k] == data.get(k) for k in TOKEN_FIELDS[:2]))
        data = {**data, "usage_complete": complete}
    return name, data


def report(method, run, home=None):
    try:
        base = run
        if method == "hexashell" and (run / "offline-native").is_dir():
            base = run / "offline-native"
        gen, metrics = read(base / "generation.json"), read(base / "metrics.json")
        if gen.get("status") == "engineering_check" or metrics.get("status") == "engineering_check":
            raise ValueError("Engineering check without a model")
        if method == "pyrualean":
            source, data = pyrua(run, gen, metrics, home)
        else:
            source, data = hexa(run, gen, metrics)
    except (OSError, ValueError) as exc:
        return {"run": run.name, "total_tokens": None, "error": str(exc)}
    except (AttributeError, TypeError, KeyError):
        return {"run": run.name, "total_tokens": None, "error": "Malformed usage record"}
    tokens = {k: count(data.get(k)) for k in TOKEN_FIELDS}
    valid = has_pair(tokens) and data.get("usage_complete") is not False
    if method == "hexashell" and not tokens["input_tokens"]:
        valid = False
    return {"run": run.name, "source": source, **tokens,
            "total_tokens": tokens["input_tokens"] + tokens["output_tokens"] if valid else None,
            "responses": count(data.get("gpt_successful_responses")),
            "attempts": count(data.get("gpt_request_attempts")),
            "usage_complete": data.get("usage_complete") if valid else False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("method", choices=["pyrualean", "hexashell"])
    parser.add_argument("directory", type=Path, help="One run directory or, with --batch, its parent")
    parser.add_argument("--batch", action="store_true", help="Read one level of episode directories")
    parser.add_argument("--codex-home", type=Path, help="PyRUA-Lean only: re-read a matching session rollout")
    args = parser.parse_args()
    if not args.directory.is_dir():
        parser.error("Expected an existing directory")
    if args.codex_home and args.method != "pyrualean":
        parser.error("--codex-home is only used with pyrualean")
    if args.batch:
        if (args.directory / "executor").is_dir() and (args.directory / "offline-native").is_dir():
            parser.error("Pass this episode without --batch to avoid counting it twice")
        rows = [report(args.method, p, args.codex_home) for p in sorted(args.directory.iterdir())
                if p.is_dir() and not p.is_symlink() and not p.name.startswith(".")]
        total, n = summarize_samples(row["total_tokens"] for row in rows)
        result = {"runs": len(rows), "runs_with_totals": n, "reported_tokens": total, "episodes": rows}
        success = n > 0 and n == len(rows)
    else:
        result = report(args.method, args.directory, args.codex_home)
        success = result["total_tokens"] is not None
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0 if success else 1


if __name__ == "__main__":
    raise SystemExit(main())
