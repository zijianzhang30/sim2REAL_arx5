"""No hardware, Docker or model. Run only the literal fixture Cells below."""
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest

from aspire_review import AspireRequest, AspireReview, BIFORGE_PHASES
from r5_sequential_trial import WorkingArmGate
from workbench_arms import WORKBENCH_PROFILE_ARM
from harnesses.biforge import runner
from harnesses.biforge.client import BiForgeClient, DECEMBER
from harnesses.biforge.controller import World
from harnesses.biforge.verify import verify
from harnesses.biforge.worker import program
from simpleharness.core.skills import load_skill, MODES
from test_real_pyrualean import mock_host


def test_source_and_worker_modes():
    assert sum(verify()["manifests"].values()) == 725
    assert set(DECEMBER) == {"L1-03", "L2-01", "L2-02", "L2-05", "L3-01", "L3-02", "L3-03", "L3-04"}
    for task in ("L1-04", "L2-01", "L2-02", "L3-02", "L3-03"):
        for mode in MODES:
            skill = load_skill(task, mode)
            compile(program(True, skill), "<frozen>", "exec")
    with pytest.raises(ValueError):
        load_skill("L2-05", "executable")


def calibration():
    transform = [[0, -1, 0, .4], [1, 0, 0, -.2], [0, 0, 1, .01], [0, 0, 0, 1]]
    return dict(r5_geometry_verified=True, world_from_base=dict(left=np.eye(4).tolist(), right=transform))


def test_poses_round_trip_and_bad_calibration():
    data = calibration()
    world = World(data)
    xyz, quat = world.convert("right", [.1, .2, .3], [1, 0, 0, 0])
    assert np.allclose(xyz, [.2, -.1, .31])
    assert np.allclose(quat, [2**-.5, 0, 0, 2**-.5])
    point, q = world.convert("right", xyz, quat, to_base=True)
    assert np.allclose(point, [.1, .2, .3]) and np.allclose(q, [1, 0, 0, 0])
    data["world_from_base"]["right"][0][1] = 1
    with pytest.raises(ValueError):
        World(data)


@pytest.mark.parametrize("task", BIFORGE_PHASES)
def test_phase_switch_only_on_local_host(task):
    host = AspireReview(True, biforge_handoff=task)
    first, second = BIFORGE_PHASES[task]
    gate = WorkingArmGate(WORKBENCH_PROFILE_ARM[first])
    held = dict(enabled=True, moving=False, control_state="holding", policy_trajectory_active=False)
    states = {"left": held, "right": held}
    actuate = Mock()

    def wire(sock, name, args):
        return host.dispatch(AspireRequest(name, args), Mock(), actuate, gate.side)

    with patch("harnesses.review_client.host_call", wire), patch("harnesses.biforge.client.host_call", wire):
        client = BiForgeClient(Path("mock"), task=task, arm=first, motion=True, max_actions=120)
        client.current, client.attempts = Mock(), 4
        with pytest.raises(PermissionError):
            client.accept_handoff(second+"_base")
        with pytest.raises(ValueError):
            wire(None, "confirm-biforge-handoff", {})
        with pytest.raises(ValueError):
            host.confirm_biforge_handoff(gate, dict(states, right=dict(held, moving=True)))
        host.confirm_biforge_handoff(gate, states)
        client.accept_handoff(second+"_base")
        assert client.current is None and client.attempts == 4 and client.arm == second
        with pytest.raises(ValueError):
            host.confirm_biforge_handoff(gate, states)
        actuate.assert_not_called()


def test_no_sync_or_wrong_arm():
    for task in ("L3-03", "L3-04", "L2-05"):
        with pytest.raises(ValueError):
            BiForgeClient(Path("unused"), task=task, arm="right", motion=True, max_actions=120)


def local_fixture(script, *, image):
    return subprocess.Popen([sys.executable, "-IBu", "-c", script], stdin=subprocess.PIPE,
                            stdout=subprocess.PIPE, bufsize=0)


class FixturePlanner:
    usage = None
    service_tier = "priority"

    def __init__(self, prompt, workspace, model, env, **kwargs):
        assert model == "gpt-6.2-sol" and kwargs["fast"] and kwargs["effort"] == "high"
        assert "4800" in prompt and "120" in prompt

    def __call__(self, snapshot, cancel, end):
        raw, images = snapshot
        packet = json.loads(raw)
        assert all(im.startswith(b"\x89PNG") for im in images)
        if packet["turn"] == 1:
            assert len(images) == 3
            yield """f=robo.observe()
assert f.rgb.shape==(8,8,3) and not hasattr(f,'depth')
assert not hasattr(robo,'sync')
s=robo.state()
if s['right']['frame']=='world':
    assert robo.pair().right is not None
robo.look('overview',crop=(0,0,3,3))
t=robo.move('right',s['right']['xyz'],s['right']['quat_wxyz'])
print(t.ok, t.steps_used, robo.state()['grip']['right'])
# END_CELL
raise Exception('must not run')"""
        else:
            assert len(images) == 4
            assert packet["output"].strip() == "True 1 unknown", packet["output"]
            assert packet["transitions"][-1]["status"] == "review_completed"
            yield "FINISH"

    def close(self):
        pass


@pytest.mark.parametrize("world,unknown", [(False, False), (True, False), (False, True)])
def test_full_mock_episode(socket_dir, world, unknown):
    cal = socket_dir / "world.json"
    cal.write_text(json.dumps(calibration()))
    with mock_host(socket_dir, unknown=unknown) as (socket, requests, actuate), \
            patch.object(runner, "Planner", FixturePlanner), patch.object(runner, "spawn", local_fixture), \
            patch.object(runner, "ask", return_value="Mock review only"):
        args = SimpleNamespace(socket=socket, output=socket_dir/"run", task="L3-01", arm="right",
                               enable_motion=True, confirm_frame="right_base", codex_bin="unused",
                               world_calibration=cal if world else None, skill_mode="none", worker_image="fixture")
        result = runner.run(args)
        assert result["stop_reason"] == ("outcome_unknown" if unknown else "finish")
        assert result["observer_success"] == "pending" and result["actions"] == 1
        assert actuate.call_count == 1
        motion = next(req for req in requests if req.tool.startswith("v2."))
        pose = motion.arguments["target_pose"]
        assert pose["frame"] == "right_base" and np.allclose(pose["position"], [.1, .2, .3])


def test_template_matches_fast_static_prompt(tmp_path):
    from harnesses.biforge.template import export
    from harnesses.biforge.verify import stage_i
    from simpleharness.core.episode import COMMON
    from simpleharness.adapters.llm4robot import policy
    from simpleharness.core.skills import digest

    out = tmp_path / "templates"
    meta = export("L3-02", "executable", out)
    skill = load_skill("L3-02", "executable")
    prompt = COMMON + policy.r5.r5_ablation.guide("I", policy.r5.BASE_PROMPT) + policy.EXTRA
    expected = skill.prompt(prompt.replace("60 motion", "120 motion").replace("900 seconds", "4800 seconds"))
    assert (out / "simulation.txt").read_text() == expected
    assert meta["hashes"]["simulation"]["worker_sha256"] == digest(skill.worker_program(stage_i()))
    for name in ("arx5-base", "arx5-world"):
        assert "## Task Skill" in (out / f"{name}.txt").read_text()
        assert "Control the simulated R5" not in (out / f"{name}.txt").read_text()
