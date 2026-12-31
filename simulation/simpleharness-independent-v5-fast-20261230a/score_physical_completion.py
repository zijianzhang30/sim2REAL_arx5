"""LLM4Robot local study V5. Native receipts and V4 remain immutable."""
import hashlib
import json
import math
from pathlib import Path

if __package__:
    from . import physical_v4 as v4
else:
    import physical_v4 as v4

METRIC = "physical_completion_v5"
BOOKS = "L3-03"
NUT = v4.NUT
require, flag = v4.require, v4.v3.v1.flag
decide, last_controlled = v4.decide, v4.last_controlled
BOUNDARY_EPS_M = 1e-9   # Same numeric tolerance as the simulator
BOOK_RULE = "both_books_fully_inside_at_final_sample"


def book_placement(criteria):
    """Return placement only. Validate all three representations of containment."""
    c = criteria
    require(c["required_books"] == 2 and c["boundary_reference_book"] == "both_books"
            and flag(c, "upper_book_containment_required"), "Unexpected book region")
    margins = c["footprint_boundary_margin_m"]
    values = [margins[k] for k in ("lower_book", "upper_book")]
    require(all(type(x) in (float, int) and math.isfinite(x) for x in values),
            "Missing or invalid book margin")
    inside = [x >= -BOUNDARY_EPS_M for x in values]
    require(type(c["books_in_target"]) is int and sum(inside) == c["books_in_target"]
            and inside[0] == flag(c, "lower_book_in_target"), "Inconsistent book geometry")
    return dict(rule=BOOK_RULE, final_inside=all(inside), books_inside=sum(inside),
                lower_margin_mm=1000 * values[0], upper_margin_mm=1000 * values[1],
                common_deg=c.get("common_rotation_progress_deg"),
                joint_push=c.get("simultaneous_push_witness"),
                stacked=c.get("upper_book_supported_by_lower"))


def score_file(path, *, review=None):
    """Compare the V4 and placement endpoints on the same verified execution."""
    path = Path(path)
    out = v4.score_file(path, review=review)
    old = out["physical_completion"]
    out.update(metric=METRIC, physical_v4=old, evidence_v5={"rule": "same_as_v4"})
    if out["task"] != BOOKS:
        return out
    raw = path.read_bytes()
    require(hashlib.sha256(raw).hexdigest() == out["digest"], "Receipt changed during scoring")
    receipt = json.loads(raw)
    require(receipt["task_id"] == BOOKS, "Wrong task")
    ev = book_placement(receipt["assessment"]["metrics"]["criteria"])
    # The V4 reader already checks the final object states and hashes the trace.
    # Also compare the final containment evidence, including for reviewed records.
    info = {}
    for _ in v4.v3.v2.trajectory(path.parent / "episode.jsonl", info):
        pass
    require(info["episode_sha256"] == out["episode_sha256"], "Trajectory changed")
    last = book_placement(info["last"]["metrics"]["criteria"])
    require(ev == last, "Final placement disagrees with trajectory")
    if review is not None:
        require(review["episode_sha256"] == info["episode_sha256"], "Review trace mismatch")
    out.update(physical_completion=ev["final_inside"], evidence_v5=ev)
    return out


if __name__ == "__main__":
    import sys
    if len(sys.argv) < 2:
        raise SystemExit("Provide a path to a verified result.json")
    for name in sys.argv[1:]:
        print(json.dumps(score_file(name), allow_nan=False))

