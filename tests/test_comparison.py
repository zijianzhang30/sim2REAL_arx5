from experiments.compare import FIELDS, METHODS, summarize
import pytest


def rows():
    return [dict(dict.fromkeys(FIELDS, "fixture"), method=key, working_arm="left",
                 evidence=f"{key}/recording", observer_success="pass", intervention="no",
                 max_actions="10", max_model_turns="5", budget_s="30", elapsed_s="6.3",
                 actions="2", model_turns="3") for key in METHODS]


def test_comparison_counts_interventions_and_budget_separately():
    entries = rows()
    entries[0]["intervention"] = "yes"
    entries[1]["actions"] = "11"
    result = summarize(entries)
    assert result["complete_layout_repeats"] == 1
    assert sum(v["observer_passes"] for v in result["methods"].values()) == 4
    assert sum(v["autonomous_passes_within_budget"] for v in result["methods"].values()) == 2


def test_missing_or_pending_does_not_create_a_pass():
    entries = rows()
    assert summarize(entries[:-1])["complete_layout_repeats"] == 0
    entries[-1]["observer_success"] = "pending"
    assert summarize(entries)["complete_layout_repeats"] == 0


@pytest.mark.parametrize("key", ["model", "skill_condition", "budget_s", "camera_setup", "task"])
def test_protocol_mismatch_fails(key):
    entries = rows()
    entries[1][key] = "different"
    with pytest.raises(ValueError):
        summarize(entries)


def test_duplicate_attempt_is_visible():
    entries = rows()
    with pytest.raises(ValueError, match="Duplicate"):
        summarize(entries + [entries[0]])
