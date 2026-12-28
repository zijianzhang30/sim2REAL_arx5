import json
from sim.summarize import summarize


def test_report_counts_native_outcomes_only(tmp_path):
    assert summarize(tmp_path)["success_rate"] is None
    base = dict(task_id="L2-02", task_evaluated=True, status="finished",
                evaluation_validity="valid", executed_actions=1, success=True)
    for name, updates in [
        ("yes", {}), ("no", {"success": False}), ("empty", {"executed_actions": 0}),
        ("smoke", {"status": "engineering_check"}), ("false_text", {"success": "false"}),
        ("invalid", {"evaluation_validity": "invalid"}), ("not_evaluated", {"task_evaluated": False}),
        ("no/hexashell/episode", {}),
    ]:
        run = tmp_path / name
        run.mkdir(parents=True)
        (run / "result.json").write_text(json.dumps({**base, **updates}))
    (tmp_path / "running").mkdir()
    report = summarize(tmp_path)
    assert (report["successes"], report["valid"], report["success_rate"]) == (1, 2, .5)
    assert report["tasks"] == {"L2-02": {"valid": 2, "successes": 1}}
    assert len(report["excluded"]) == 6
