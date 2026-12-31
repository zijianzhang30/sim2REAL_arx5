"""Use the exact evaluation endpoint for verified development trajectories."""
from pathlib import Path
if __package__:
    from .score_physical_completion import METRIC, BOOKS, NUT, require, score_file
else:
    from score_physical_completion import METRIC, BOOKS, NUT, require, score_file


def guide_for(task, text):
    if task == BOOKS:
        note = ("For L3-03 the study success label measures final placement only. "
                "Both book footprints must be fully inside the target rectangle at the end. "
                "The recorded rotation and simultaneous push are diagnostics only. "
                "Preserve effective behavior. Treat a proposed change as a hypothesis until tested.")
    elif task == NUT:
        note = ("For L3-02 use the verified controlled unscrewing and detachment label. "
                "The detached nut may fall after it has cleared the threads. "
                "Preserve effective behavior. Treat a proposed change as a hypothesis until tested.")
    else:
        return text
    return text.replace("native success", "task success") + "\n" + note


def verified_feedback(result_path, record):
    result_path = Path(result_path)
    phase = record["phase"]
    require(phase.startswith("dev") and phase[3:].isdigit()
            and record["status"] == "verified", "Expected verified development data")
    require(record["run"] == result_path.parent.name, "Wrong source directory")
    score = score_file(result_path)
    require(score["task"] == record["task"] and score["digest"] == record["digest"]
            and score["episode_sha256"] == record["episode_sha256"], "Learning source mismatch")
    return dict(success=score["physical_completion"], metric=METRIC, native=score["native"],
                physical_v4=score["physical_v4"], run=record["run"], digest=score["digest"],
                episode_sha256=score["episode_sha256"], evidence=score["evidence_v5"])


def development_success(d, a):
    d = Path(d)
    require(d.name == a["run"], "Unexpected development source")
    return verified_feedback(Path(a.get("native_dir", d)) / "result.json", a)["success"]

