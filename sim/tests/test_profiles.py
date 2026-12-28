from types import SimpleNamespace

import pytest

from sim.pyrualean import legacy, run_pyrualean_r5
from sim.tests.test_r5_api import FakeHost, SyncSimulator


@pytest.mark.parametrize("runner", [legacy, run_pyrualean_r5])
def test_eight_tasks(runner):
    for task in ("L1-03", "L2-01", "L2-02", "L2-06", "L3-01", "L3-02", "L3-03", "L3-04"):
        args = SimpleNamespace(task=task, layout="baseline", seed=0, native_wall_s=None)
        _, config = runner.configure(args)
        assert config.experiment_id == task and config.seed == 0


def test_legacy_arm_first():
    host = FakeHost()
    robot = legacy.R5Robot(legacy.R5Backend(host, SyncSimulator(), "Move", "L2-02", 60))
    assert robot.image("overview").shape == (2, 3, 3)
    assert robot.move_to("left", [.1, 0., 0.], [1., 0., 0., 0.]).ok
    assert host.actions[0].commands[0].arm == "left"
