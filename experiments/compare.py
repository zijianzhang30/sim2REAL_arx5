"""Compare independently reviewed episodes with matched cases and experiment settings."""
import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path
from statistics import median

from harnesses.__main__ import METHODS, method_name

# One CSV is one registered comparison. A layout is a physical reset protocol.
PROTOCOL = ("task", "working_arm", "model", "reasoning", "skill_condition", "budget_s",
            "max_actions", "max_model_turns", "station_revision", "camera_setup", "rubric")
CASE = ("layout", "repeat")
FIELDS = (*PROTOCOL, *CASE, "method", "method_revision", "evidence",
          "observer_success", "intervention", "actions", "model_turns", "elapsed_s")


def summarize(rows):
    """Keep missing and unscored records visible. Score only complete matched groups."""
    settings = None
    pairs = defaultdict(dict)
    revisions = {}
    evidence = set()
    for line, row in enumerate(rows, 2):
        if set(row) != set(FIELDS) or any(not isinstance(v, str) or not v.strip() for v in row.values()):
            raise ValueError(f"Row {line} needs the complete schema")
        row = {k: v.strip() for k, v in row.items()}
        method = row["method"] = method_name(row["method"])
        if method not in METHODS or row["working_arm"] not in ("left", "right"):
            raise ValueError(f"Unknown method or arm at row {line}")
        if row["observer_success"] not in ("pass", "fail", "pending") or row["intervention"] not in ("yes", "no"):
            raise ValueError(f"Invalid verdict at row {line}")
        config = {k: row[k] for k in PROTOCOL}
        if settings is None:
            settings = config
        if settings != config:
            raise ValueError(f"Mixed conditions at row {line}. Submit separate comparisons.")
        if revisions.setdefault(method, row["method_revision"]) != row["method_revision"]:
            raise ValueError(f"Mixed {method} versions")
        key = tuple(row[k] for k in CASE)
        if method in pairs[key] or row["evidence"] in evidence:
            raise ValueError(f"Duplicate case or recording at row {line}")
        evidence.add(row["evidence"])
        if any(not row[key].isascii() or not row[key].isdecimal()
               for key in ("actions", "model_turns", "max_actions", "max_model_turns")):
            raise ValueError(f"Invalid count at row {line}")
        if min(int(row["max_actions"]), int(row["max_model_turns"])) <= 0:
            raise ValueError("Budget must be positive")
        elapsed, budget = float(row["elapsed_s"]), float(row["budget_s"])
        if not (0 < elapsed < float("inf") and 0 < budget < float("inf")):
            raise ValueError(f"Invalid duration at row {line}")
        row["within_budget"] = (int(row["actions"]) <= int(row["max_actions"])
                                and int(row["model_turns"]) <= int(row["max_model_turns"])
                                and elapsed <= budget)
        pairs[key][method] = row

    if not pairs:
        raise ValueError("Provide at least one episode")
    complete = [group for group in pairs.values() if set(group) == set(METHODS)
                and all(r["observer_success"] != "pending" for r in group.values())]
    report = {}
    for name in METHODS:
        episodes = [g[name] for g in complete]
        report[name] = {
            "revision": revisions.get(name),
            "observer_passes": sum(r["observer_success"] == "pass" for r in episodes),
            "autonomous_passes_within_budget": sum(r["observer_success"] == "pass"
                and r["intervention"] == "no" and r["within_budget"] for r in episodes),
            "interventions": sum(r["intervention"] == "yes" for r in episodes),
            "over_budget": sum(not r["within_budget"] for r in episodes),
            "median_actions": median(int(r["actions"]) for r in episodes) if episodes else None,
            "median_seconds": median(float(r["elapsed_s"]) for r in episodes) if episodes else None,
        }
    return {"protocol": settings, "registered_layout_repeats": len(pairs),
            "complete_layout_repeats": len(complete), "methods": report}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    args = parser.parse_args()
    with args.csv.open(encoding="utf-8-sig", newline="") as stream:
        print(json.dumps(summarize(csv.DictReader(stream)), indent=2, ensure_ascii=False))
