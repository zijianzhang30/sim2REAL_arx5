"""Exercise the R5 Session and the upstream Episode on synthetic camera frames."""
import json
from types import SimpleNamespace
from pathlib import Path
import time

import pytest

from sim.hexashell.__main__ import prepare_source
from sim.hexashell.r5_proxy import Robot
from sim.pyrualean.run_pyrualean_r5 import R5Backend, R5Robot
from sim.tests.test_r5_api import FakeHost, SyncSimulator

hexa = pytest.importorskip("hexashell")
from hexashell.kernel.host import CellResult
from hexashell.runtime import card, episode
from sim.hexashell.r5_binding import R5Session, run_policy


@pytest.fixture
def sample(tmp_path):
    host = FakeHost()
    backend = R5Backend(host, SyncSimulator(), host.config.instruction, "L2-02", 60)
    args = SimpleNamespace(task="L2-02", seed=0, layout="baseline", max_decisions=60,
                           model="offline", reasoning="high", smoke=True, output=tmp_path, base_url=None)
    return R5Session(args, R5Robot(backend), backend)


def test_r5_proxy(sample):
    pictures = []
    sample.open(None, None, lambda op, frame, key: pictures.append((op, key, frame.shape)))
    robot = Robot(sample.dispatch)
    assert "terminated" not in robot.state()
    assert robot.image().shape[:2] == robot.depth().shape
    assert len(robot.back_project(0, 1)["xyz"]) == 3
    robot.look("left_wrist")
    assert pictures == [("look", "left_wrist", (2, 3, 3))]
    rejected = robot.move_to("right", [-.1, 0, 0])
    assert not rejected["reached"]
    assert robot.move_to("right", [.1, 0, 0])["reached"]
    assert sample.step == 2 and not sample.verdict["success"]
    with pytest.raises(ValueError):
        robot.move_synchronized(None, None)
    with pytest.raises(ValueError):
        sample.dispatch("secret", (), {})


@pytest.mark.parametrize("fail", [False, True])
def test_episode_smoke(monkeypatch, sample, tmp_path, fail):
    # Preserve the real Episode, script gateway, proxy, session and records.
    # Avoid launching the Linux-only worker in this CPU test.
    source = Path(hexa.__file__).resolve().parents[1]
    tree = tmp_path / "staged"
    prepare_source(source, tree, sam3=False)
    assert (tree / "hexashell/benches/r5_proxy.py").is_file()
    monkeypatch.setattr(card, "PROMPTS", tree / "prompts")
    assert "robot.segment(" not in card.system_prompt("llm4robot")

    class Worker:
        def __init__(self, workspace, dispatch, **kw):
            self.robot = Robot(dispatch)

        def start(self):
            pass

        def run(self, code):
            assert "R5_RGBD_OK" in code
            self.robot.look()
            return CellResult("" if fail else "R5_RGBD_OK", "camera failed" if fail else None,
                              calls=[{"name": "look"}])

        def close(self):
            pass

    monkeypatch.setattr(episode, "Kernel", Worker)
    result = run_policy(sample.args, sample, sample.backend, tmp_path / "workspace",
                        None, [], time.perf_counter() + 20)
    assert result["status"] == ("error" if fail else "engineering_check"), result
    assert result["python_cells"] == 1
    record = json.loads((Path(result["hexashell_episode"]) / "result.json").read_text())
    assert record["bench"] == "llm4robot"
    assert sample.backend.host.actions == []
